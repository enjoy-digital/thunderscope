#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np

# Waveform Recorder --------------------------------------------------------------------------------

class WaveformRecorder:
    """Records and plays back sequences of waveforms."""

    def __init__(self, max_frames=1000):
        self.max_frames = max_frames
        self.frames = []            # List of Waveform objects.
        self.recording = False
        self.playing = False
        self._play_index = 0
        self._play_speed = 1        # Frames per update.

    @property
    def frame_count(self):
        return len(self.frames)

    @property
    def play_index(self):
        return self._play_index

    @play_index.setter
    def play_index(self, value):
        if self.frames:
            self._play_index = max(0, min(value, len(self.frames) - 1))

    def start_recording(self):
        """Start recording waveforms."""
        self.frames.clear()
        self.recording = True
        self.playing = False
        self._play_index = 0

    def stop_recording(self):
        """Stop recording."""
        self.recording = False

    def record_frame(self, waveform):
        """Add a waveform frame to the recording."""
        if not self.recording:
            return
        if len(self.frames) < self.max_frames:
            self.frames.append(waveform)

    def start_playback(self):
        """Start playing back recorded waveforms."""
        if not self.frames:
            return
        self.recording = False
        self.playing = True
        self._play_index = 0

    def stop_playback(self):
        """Stop playback."""
        self.playing = False

    def get_playback_frame(self):
        """Get the next frame during playback.

        Returns:
            Waveform or None if playback is done.
        """
        if not self.playing or not self.frames:
            return None

        if self._play_index >= len(self.frames):
            self._play_index = 0  # Loop.

        frame = self.frames[self._play_index]
        self._play_index += self._play_speed
        return frame

    def get_frame(self, index):
        """Get a specific frame by index."""
        if 0 <= index < len(self.frames):
            return self.frames[index]
        return None

    def save(self, path):
        """Save recording to .npz file."""
        if not self.frames:
            return

        data = {"frame_count": np.array(len(self.frames))}
        data["sample_rate"] = np.array(self.frames[0].sample_rate)

        # Save channel list from first frame.
        channels = self.frames[0].channel_list
        data["channels"] = np.array(channels)

        # Save each frame's raw data.
        for i, frame in enumerate(self.frames):
            for ch in channels:
                if ch in frame.raw_data:
                    data[f"frame{i}_ch{ch}"] = frame.raw_data[ch]

        np.savez_compressed(path, **data)
        print(f"Recording saved to {path} ({len(self.frames)} frames)")

    def load(self, path):
        """Load recording from .npz file."""
        from scopetools.core.waveform import Waveform, ChannelInfo

        data = np.load(path, allow_pickle=True)
        frame_count = int(data["frame_count"])
        sample_rate = float(data["sample_rate"])
        channels = data["channels"].tolist()

        self.frames.clear()
        for i in range(frame_count):
            raw_data = {}
            ch_infos = {}
            for ch in channels:
                key = f"frame{i}_ch{ch}"
                if key in data:
                    raw_data[ch] = data[key]
                    ch_infos[ch] = ChannelInfo(index=ch)
            if raw_data:
                self.frames.append(Waveform(
                    channels=ch_infos,
                    raw_data=raw_data,
                    sample_rate=sample_rate,
                ))

        self._play_index = 0
        print(f"Recording loaded from {path} ({len(self.frames)} frames)")
