#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import os
import time

import dearpygui.dearpygui as dpg

from scopetools.core.recorder import WaveformHistory

# Recorder Panel -----------------------------------------------------------------------------------

MB = 1024*1024
PLAY_RATES      = {"1 fps": 1.0, "5 fps": 5.0, "10 fps": 10.0, "30 fps": 30.0}
DEFAULT_RATE    = "10 fps"
STATUS_INTERVAL = 0.2   # Seconds between updates of the status while recording.

class RecorderPanel:
    """Waveform history: the last waveforms in memory (bounded), browsing, playback, save/load.

    - update(waveform) must be called for every waveform displayed live.
    - When the user browses the history, the panel gives the frame to show_waveform(waveform) and
      `browsing` is True: the application does not display live waveforms in the meantime (waveforms
      given to update() while browsing are not recorded).
    - tick() must be called regularly (each GUI frame) for the playback when no waveform comes in.
    """
    def __init__(self, channel_colors, show_waveform=None, clock=time.time, max_bytes=256*MB):
        self.channel_colors = channel_colors
        self.show_waveform  = show_waveform if show_waveform else (lambda waveform: None)
        self.clock          = clock
        self.history        = WaveformHistory(max_bytes=max_bytes)
        self._fps           = PLAY_RATES[DEFAULT_RATE]
        self._last_status   = float("-inf")
        self._message       = ""    # Result of the last file operation (shown until the next action).

    @property
    def browsing(self):
        """True while a frame of the history is displayed (the live display is paused)."""
        return self.history.browsing

    def create(self, width=380, height=130):
        for tag, callback in (("recorder_save_dialog", self._on_save_file), ("recorder_load_dialog", self._on_load_file)):
            with dpg.file_dialog(directory_selector=False, show=False, callback=callback, tag=tag,
                default_filename="history", width=500, height=400):
                dpg.add_file_extension(".npz", color=(0, 200, 255, 255))

        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("History", color=(100, 180, 255))
                dpg.add_text("Off", tag="recorder_status", color=(150, 150, 150))
            dpg.add_separator()
            with dpg.group(horizontal=True):
                b = dpg.add_button(label="Rec", tag="recorder_rec", callback=self._on_record, width=42)
                with dpg.tooltip(b):
                    dpg.add_text("Keep the last waveforms in memory\n(the oldest are dropped when the memory is full)")
                dpg.add_button(label="|<", tag="recorder_first", callback=self._on_first, width=26)
                dpg.add_button(label="<",  tag="recorder_prev",  callback=self._on_prev,  width=26)
                dpg.add_button(label=">",  tag="recorder_next",  callback=self._on_next,  width=26)
                dpg.add_button(label=">|", tag="recorder_last",  callback=self._on_last,  width=26)
                dpg.add_button(label="Play", tag="recorder_play", callback=self._on_play, width=46)
                dpg.add_combo(list(PLAY_RATES), default_value=DEFAULT_RATE, tag="recorder_fps", callback=self._on_fps, width=68)
                b = dpg.add_button(label="Live", tag="recorder_live", callback=self._on_live, width=40)
                with dpg.tooltip(b):
                    dpg.add_text("Back to the live display")
            dpg.add_slider_int(tag="recorder_slider", default_value=1, min_value=1, max_value=1, width=-1,
                callback=self._on_slider, format="frame %d")
            with dpg.group(horizontal=True):
                dpg.add_button(label="Save...", tag="recorder_save", callback=lambda: dpg.show_item("recorder_save_dialog"))
                dpg.add_button(label="Load...", tag="recorder_load", callback=lambda: dpg.show_item("recorder_load_dialog"))
                dpg.add_button(label="Clear",   tag="recorder_clear", callback=self._on_clear)
                i = dpg.add_input_int(label="MB", tag="recorder_mb", default_value=self.history.max_bytes//MB, min_value=1,
                    max_value=65536, min_clamped=True, max_clamped=True, step=0, width=60, on_enter=True, callback=self._on_budget)
                with dpg.tooltip(i):
                    dpg.add_text("Memory of the history")

    # Callbacks.

    def _on_record(self, sender=None, value=None):
        self.set_recording(not self.history.recording)

    def _on_first(self, sender=None, value=None):
        self._show(self.history.seek(0))

    def _on_prev(self, sender=None, value=None):
        self._show(self.history.step(-1))

    def _on_next(self, sender=None, value=None):
        self._show(self.history.step(+1))

    def _on_last(self, sender=None, value=None):
        self._show(self.history.seek(len(self.history) - 1))

    def _on_slider(self, sender, value):
        self._show(self.history.seek(value - 1))

    def _on_play(self, sender=None, value=None):
        if self.history.playing:
            self.history.pause()
            self._refresh()
        else:
            self._show(self.history.play(self.clock(), self._fps))

    def _on_fps(self, sender, value):
        self._fps = PLAY_RATES.get(value, PLAY_RATES[DEFAULT_RATE])
        if self.history.playing:
            self.history.play(self.clock(), self._fps)

    def _on_live(self, sender=None, value=None):
        self.live()

    def _on_clear(self, sender=None, value=None):
        self.history.clear()
        self._message = ""
        self._refresh()

    def _on_budget(self, sender, value):
        self.history.set_budget(max_bytes=max(int(value), 1)*MB)
        self._refresh()

    def _on_save_file(self, sender, app_data):
        path = app_data.get("file_path_name", "")
        if path:
            self.save(path if path.endswith(".npz") else path + ".npz")

    def _on_load_file(self, sender, app_data):
        selections = app_data.get("selections", {})
        path = list(selections.values())[0] if selections else app_data.get("file_path_name", "")
        if path:
            self.load(path)

    # Actions (also for the application and the tests).

    def set_recording(self, recording):
        """Starts/stops the recording. Starting goes back to live; the frames already there are kept."""
        if recording:
            self.history.live()
        self.history.recording = bool(recording)
        self._message = ""
        self._refresh()

    def live(self):
        """Leaves the history: the application displays live waveforms again."""
        self.history.live()
        self._refresh()

    def save(self, path):
        """Saves the history to a .npz file. Returns True on success (the status shows the error)."""
        try:
            n = self.history.save(path)
            self._message = f"Saved {n} frames: {os.path.basename(path)}"
        except Exception as e:
            self._message = f"Save error: {e}"
        self._refresh()
        return self._message.startswith("Saved")

    def load(self, path):
        """Loads a history file and shows its first frame. Returns True on success."""
        try:
            n = self.history.load(path)
            self._message = f"Loaded {n} frames: {os.path.basename(path)}"
        except Exception as e:
            self._message = f"Load error: {e}"
            self._refresh()
            return False
        self._show(self.history.seek(0))
        return True

    def _show(self, frame):
        """Gives a frame of the history to the application."""
        if frame is not None:
            try:
                self.show_waveform(frame)
            except Exception as e:
                self._message = f"Display error: {e}"
        self._refresh()

    def _refresh(self):
        """Status, slider and labels from the state of the history."""
        h, n = self.history, len(self.history)
        dpg.configure_item("recorder_rec", label="Stop" if h.recording else "Rec")
        dpg.configure_item("recorder_play", label="Pause" if h.playing else "Play")
        dpg.configure_item("recorder_slider", max_value=max(n, 1))
        index = h.index
        if index is not None:
            dpg.set_value("recorder_slider", index + 1)
            frame, last = h.get(index), h.get(-1)
            age = f" ({frame.timestamp - last.timestamp:+.3f}s)" if frame is not None and last is not None else ""
            text = f"{'Playing' if h.playing else 'Frame'} {index + 1}/{n}{age}"
        else:
            dpg.set_value("recorder_slider", max(n, 1))
            text = f"{'REC' if h.recording else 'Off'} {n} frames, {h.nbytes/MB:.1f}MB"
        if self._message:
            text += " | " + self._message
        dpg.set_value("recorder_status", text)

    # Interface.

    def tick(self, now=None):
        """Advances the playback (to be called each GUI frame; cheap when not playing)."""
        if not self.history.playing:
            return
        try:
            frame = self.history.tick(self.clock() if now is None else now)
            if frame is not None or not self.history.playing:
                self._show(frame)
        except Exception as e:
            self.history.pause()
            dpg.set_value("recorder_status", f"Error: {e}")

    def update(self, waveform):
        """Records the waveform (one copy of its samples) when recording and not browsing."""
        h = self.history
        if not h.recording and not h.playing:
            return
        try:
            self.tick()
            if h.append(waveform):
                now = self.clock()
                if not 0 <= now - self._last_status < STATUS_INTERVAL:
                    self._last_status = now
                    self._refresh()
        except Exception as e:
            dpg.set_value("recorder_status", f"Error: {e}")

    # State (presets/session).

    def get_state(self):
        rate = {v: k for k, v in PLAY_RATES.items()}.get(self._fps, DEFAULT_RATE)
        return {"recording": self.history.recording, "max_mb": self.history.max_bytes//MB, "play_rate": rate}

    def set_state(self, state):
        rate   = state.get("play_rate", DEFAULT_RATE)
        rate   = rate if rate in PLAY_RATES else DEFAULT_RATE
        max_mb = min(max(int(state.get("max_mb", self.history.max_bytes//MB)), 1), 65536)
        self._fps = PLAY_RATES[rate]
        self.history.set_budget(max_bytes=max_mb*MB)
        dpg.set_value("recorder_fps", rate)
        dpg.set_value("recorder_mb",  max_mb)
        self.set_recording(bool(state.get("recording", self.history.recording)))
