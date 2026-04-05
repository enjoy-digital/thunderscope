#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.recorder import WaveformRecorder

# Recorder Panel -----------------------------------------------------------------------------------

class RecorderPanel:
    """Waveform record/playback controls."""
    def __init__(self):
        self.recorder = WaveformRecorder()

    def create(self, width=230, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Recorder", color=(100, 180, 255))
            dpg.add_separator()

            with dpg.group(horizontal=True):
                dpg.add_button(label="Rec",   callback=self._on_record, width=40,  tag="rec_btn")
                dpg.add_button(label="Stop",  callback=self._on_stop,   width=40)
                dpg.add_button(label="Play",  callback=self._on_play,   width=40)

            dpg.add_slider_int(
                label="Frame",
                default_value=0,
                min_value=0,
                max_value=0,
                tag="rec_slider",
                callback=self._on_slider,
                width=-1,
            )

            dpg.add_text("Frames: 0", tag="rec_frame_count")
            dpg.add_text("", tag="rec_status", color=(150, 150, 150))

    def _on_record(self):
        self.recorder.start_recording()
        dpg.set_value("rec_status", "Recording...")
        dpg.configure_item("rec_btn", label="REC")

    def _on_stop(self):
        self.recorder.stop_recording()
        self.recorder.stop_playback()
        dpg.set_value("rec_status", f"Stopped ({self.recorder.frame_count} frames)")
        dpg.configure_item("rec_slider", max_value=max(0, self.recorder.frame_count - 1))
        dpg.configure_item("rec_btn", label="Rec")

    def _on_play(self):
        self.recorder.start_playback()
        dpg.set_value("rec_status", "Playing...")

    def _on_slider(self, sender, value):
        self.recorder.stop_playback()
        self.recorder.play_index = value

    def update(self, waveform):
        """Called each frame. Records if recording, returns playback frame if playing.

        Returns:
            Waveform to display (playback frame), or None (use live).
        """
        if self.recorder.recording:
            self.recorder.record_frame(waveform)
            dpg.set_value("rec_frame_count", f"Frames: {self.recorder.frame_count}")
            dpg.configure_item("rec_slider", max_value=max(0, self.recorder.frame_count - 1))
            return None  # Use live waveform.

        if self.recorder.playing:
            frame = self.recorder.get_playback_frame()
            if frame is not None:
                dpg.set_value("rec_slider", self.recorder.play_index)
                dpg.set_value("rec_frame_count",
                              f"Frame: {self.recorder.play_index}/{self.recorder.frame_count}")
            return frame  # Use playback frame.

        # Manual scrub.
        idx = dpg.get_value("rec_slider")
        frame = self.recorder.get_frame(idx)
        return frame if frame is not None else None
