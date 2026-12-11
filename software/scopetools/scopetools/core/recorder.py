#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Waveform history: the last waveforms in a memory-bounded ring, browsing, playback, save/load.

The frames are snapshots of the waveforms (raw codes as captured: int8, int16 in high resolution, and
the channel settings), so a frame of the history is the waveform that was displayed, bit for bit.

File format: one .npz (no pickle), with the conventions of export/numpy_export.py extended to several
frames (f: frame index, N: channel index):

    format, version                 "scopetools-history", 1
    n_frames
    sample_rate[f], timestamp[f], trigger_index[f] (-1: not triggered), trigger_fraction[f], mode[f]
    channels                        Channels present in at least one frame.
    ch<N>_raw                       Raw codes of all the frames, one after the other.
    ch<N>_len[f]                    Samples of the channel in each frame (0: channel absent).
    ch<N>_dtype[f]                  Type of the codes in each frame (ch<N>_raw has the widest one).
    ch<N>_range_v[f], ch<N>_resolution[f], ch<N>_offset_v[f], ch<N>_probe[f], ch<N>_coupling[f], ch<N>_bwl[f]
"""

import os
import threading
import dataclasses
from collections import deque

import numpy as np

from scopetools.core.waveform import Waveform, ChannelInfo

# Waveform History ---------------------------------------------------------------------------------

FILE_FORMAT    = "scopetools-history"
FILE_VERSION   = 1
FRAME_OVERHEAD = 1024   # Bytes counted per frame for the Python objects (Waveform, dicts, ChannelInfo).

def snapshot(waveform):
    """Copy of a waveform that nothing else references: own read-only arrays, own ChannelInfo."""
    raw_data = {}
    for ch, raw in waveform.raw_data.items():
        raw = np.array(raw, copy=True)
        raw.flags.writeable = False
        raw_data[ch] = raw
    channels = {ch: dataclasses.replace(info) for ch, info in waveform.channels.items()}
    return waveform.replace(raw_data, channels=channels)


def frame_nbytes(waveform):
    """Memory of a frame of the history (bytes)."""
    return sum(raw.nbytes for raw in waveform.raw_data.values()) + FRAME_OVERHEAD


class WaveformHistory:
    """Ring of the last waveforms, bounded in bytes (and optionally in frames).

    - append() while `recording`: O(size of the waveform) (one copy), the oldest frames are dropped
      when the budget is exceeded. A frame larger than the budget is kept alone.
    - Browsing (seek/step/play): `index` is the frame looked at, None when live. The history is frozen
      while browsing (append() ignored), so that the indexes stay the same.
    - Frames are numbered from 0 (oldest) to len - 1 (newest).

    The methods can be called from several threads (GUI callbacks and display loop).
    """
    def __init__(self, max_bytes=256*1024*1024, max_frames=None):
        self.max_bytes  = int(max_bytes)
        self.max_frames = max_frames
        self.recording  = False
        self.index      = None    # Frame browsed (None: live).
        self.playing    = False
        self.dropped    = 0       # Frames dropped to stay in the budget, since clear().
        self._frames    = deque()
        self._nbytes    = 0
        self._lock      = threading.RLock()
        self._play_fps  = 10.0
        self._play_time = 0.0

    # Storage.

    def __len__(self):
        return len(self._frames)

    @property
    def nbytes(self):
        """Memory used by the frames (bytes)."""
        return self._nbytes

    @property
    def browsing(self):
        return self.index is not None

    def clear(self):
        with self._lock:
            self._frames.clear()
            self._nbytes = 0
            self.dropped = 0
            self.index   = None
            self.playing = False

    def set_budget(self, max_bytes=None, max_frames=None):
        """Changes the limits; the oldest frames are dropped at once when they are exceeded."""
        with self._lock:
            if max_bytes is not None:
                self.max_bytes = int(max_bytes)
            self.max_frames = max_frames
            self._evict()

    def append(self, waveform):
        """Adds a waveform when recording (and not browsing). Returns True when it was stored."""
        if not self.recording or self.index is not None or waveform is None or not waveform.raw_data:
            return False
        frame = snapshot(waveform)
        with self._lock:
            self._push(frame)
        return True

    def _push(self, frame):
        self._frames.append(frame)
        self._nbytes += frame_nbytes(frame)
        self._evict()

    def _evict(self):
        while len(self._frames) > 1 and (self._nbytes > self.max_bytes or
            (self.max_frames is not None and len(self._frames) > max(self.max_frames, 1))):
            self._nbytes -= frame_nbytes(self._frames.popleft())
            self.dropped += 1
            if self.index is not None:
                self.index = max(self.index - 1, 0)

    def get(self, index):
        """Frame (Waveform with read-only arrays, not to be modified), None when out of range.
        Negative indexes are from the newest (-1: last)."""
        with self._lock:
            n = len(self._frames)
            if index < 0:
                index += n
            if not 0 <= index < n:
                return None
            return self._frames[index]

    # Browsing.

    def seek(self, index):
        """Looks at a frame (clamped to the history). Returns it, None when the history is empty."""
        with self._lock:
            if not self._frames:
                self.index, self.playing = None, False
                return None
            self.index = min(max(int(index), 0), len(self._frames) - 1)
            return self._frames[self.index]

    def step(self, delta):
        """Previous (-1)/next (+1) frame; from live, starts at the newest frame."""
        if self.index is None:
            return self.seek(len(self._frames) - 1)
        return self.seek(self.index + delta)

    def live(self):
        """Leaves the history."""
        self.index, self.playing = None, False

    def play(self, now, fps=10.0):
        """Plays from the current frame (from the oldest when live or at the end), at fps frames per
        second of the time given to tick(). Returns the first frame shown."""
        with self._lock:
            if not self._frames:
                return None
            if self.index is None or self.index >= len(self._frames) - 1:
                self.index = 0
            self.playing    = True
            self._play_fps  = max(float(fps), 0.1)
            self._play_time = now
            return self._frames[self.index]

    def pause(self):
        self.playing = False

    def tick(self, now):
        """Playback: returns the frame to show when it changed, else None. Stops on the newest frame.
        Frames are skipped when tick() is called less often than fps."""
        with self._lock:
            if not self.playing or self.index is None or not self._frames:
                self.playing = False
                return None
            frames = int((now - self._play_time)*self._play_fps + 1e-6)   # (Rounding of the time.)
            if frames <= 0:
                if now < self._play_time:
                    self._play_time = now
                return None
            self._play_time += frames/self._play_fps
            last = len(self._frames) - 1
            self.index = min(self.index + frames, last)
            if self.index >= last:
                self.playing = False
            return self._frames[self.index]

    # File.

    def save(self, path, compress=False):
        """Saves the history to one .npz file. Returns the number of frames.

        Not compressed by default (ADC noise compresses badly and it takes seconds per 100MB). Written
        to a temporary file then renamed: an error leaves the previous file. Needs about the size of
        the history in memory during the save.
        """
        with self._lock:
            frames = list(self._frames)   # (The frames themselves are never modified.)
        if not frames:
            raise ValueError("history is empty")
        n = len(frames)
        channels = sorted({ch for w in frames for ch in w.raw_data})
        data = {
            "format":           np.array(FILE_FORMAT),
            "version":          np.array(FILE_VERSION),
            "n_frames":         np.array(n),
            "sample_rate":      np.array([w.sample_rate for w in frames], dtype=np.float64),
            "timestamp":        np.array([w.timestamp for w in frames], dtype=np.float64),
            "trigger_index":    np.array([-1 if w.trigger_index is None else w.trigger_index for w in frames], dtype=np.int64),
            "trigger_fraction": np.array([w.trigger_fraction for w in frames], dtype=np.float64),
            "mode":             np.array([w.mode for w in frames], dtype=np.str_),
            "channels":         np.array(channels, dtype=np.int64),
        }
        for ch in channels:
            present = [w for w in frames if ch in w.raw_data]
            default = ChannelInfo(index=ch)
            infos   = [w.channels.get(ch, default) for w in frames]
            p = f"ch{ch}_"
            data[p + "raw"]   = np.concatenate([w.raw_data[ch] for w in present]).astype(
                np.result_type(*[w.raw_data[ch].dtype for w in present]), copy=False)
            data[p + "len"]   = np.array([len(w.raw_data[ch]) if ch in w.raw_data else 0 for w in frames], dtype=np.int64)
            data[p + "dtype"] = np.array([w.raw_data[ch].dtype.str if ch in w.raw_data else "" for w in frames], dtype=np.str_)
            for name in ("range_v", "resolution", "offset_v", "probe"):
                data[p + name] = np.array([getattr(i, name) for i in infos], dtype=np.float64)
            for name in ("coupling", "bwl"):
                data[p + name] = np.array([getattr(i, name) for i in infos], dtype=np.str_)

        tmp = f"{path}.tmp"
        try:
            with open(tmp, "wb") as f:   # (A file object: numpy does not add an extension.)
                (np.savez_compressed if compress else np.savez)(f, **data)
            os.replace(tmp, path)
        except BaseException:
            if os.path.exists(tmp):
                os.remove(tmp)
            raise
        return n

    def load(self, path):
        """Replaces the history by the content of a file saved by save(). Returns the number of frames
        kept (the newest ones that fit in the budget). Raises ValueError/OSError on a wrong file, in
        which case the history is unchanged. Recording is stopped and the display stays live."""
        frames = load_history(path)
        with self._lock:
            self.clear()
            self.recording = False
            for frame in frames:
                self._push(frame)
            return len(self._frames)


def load_history(path):
    """Frames (list of Waveform, oldest first) of a file saved by WaveformHistory.save()."""
    frames = []
    with np.load(path, allow_pickle=False) as data:
        if "format" not in data.files or str(data["format"]) != FILE_FORMAT:
            raise ValueError("not a waveform history file")
        if int(data["version"]) > FILE_VERSION:
            raise ValueError(f"history file version {int(data['version'])} not supported")
        n        = int(data["n_frames"])
        channels = [int(ch) for ch in data["channels"]]
        frame    = {k: data[k] for k in ("sample_rate", "timestamp", "trigger_index", "trigger_fraction", "mode")}
        per_ch   = {}
        for ch in channels:
            p = f"ch{ch}_"
            c = {k: data[p + k] for k in ("raw", "len", "dtype", "range_v", "resolution", "offset_v", "probe", "coupling", "bwl")}
            c["start"] = np.concatenate([[0], np.cumsum(c["len"])])
            if c["start"][-1] != len(c["raw"]) or len(c["len"]) != n:
                raise ValueError("history file is inconsistent")
            per_ch[ch] = c
        for f in range(n):
            infos, raw_data = {}, {}
            for ch, c in per_ch.items():
                if not c["dtype"][f]:
                    continue
                raw = c["raw"][c["start"][f]:c["start"][f + 1]].astype(np.dtype(str(c["dtype"][f])))   # (A copy.)
                raw.flags.writeable = False
                raw_data[ch] = raw
                infos[ch] = ChannelInfo(index=ch, coupling=str(c["coupling"][f]), range_v=float(c["range_v"][f]),
                    resolution=float(c["resolution"][f]), bwl=str(c["bwl"][f]), offset_v=float(c["offset_v"][f]),
                    probe=float(c["probe"][f]))
            trigger_index = int(frame["trigger_index"][f])
            frames.append(Waveform(channels=infos, raw_data=raw_data, sample_rate=float(frame["sample_rate"][f]),
                timestamp=float(frame["timestamp"][f]), trigger_index=None if trigger_index < 0 else trigger_index,
                trigger_fraction=float(frame["trigger_fraction"][f]), mode=str(frame["mode"][f])))
    return frames
