#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import json
import time
import os
import numpy as np

# Lab Notebook -------------------------------------------------------------------------------------

class NotebookEntry:
    """A single lab notebook entry with waveform + notes."""
    def __init__(self, waveform=None, note="", measurements=None):
        self.timestamp = time.time()
        self.waveform = waveform
        self.note = note
        self.measurements = measurements or {}

    def __repr__(self):
        t = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.timestamp))
        n = self.note[:50] + "..." if len(self.note) > 50 else self.note
        return f"[{t}] {n}"


class LabNotebook:
    """Annotated capture log with timestamps, notes, and waveforms.

    Stores a sequence of captures with user annotations for documentation.
    """
    def __init__(self):
        self.entries = []

    def add_entry(self, waveform, note="", measurements=None):
        """Add a new entry to the notebook."""
        entry = NotebookEntry(waveform=waveform, note=note, measurements=measurements)
        self.entries.append(entry)
        return entry

    def delete_entry(self, index):
        """Delete an entry by index."""
        if 0 <= index < len(self.entries):
            self.entries.pop(index)

    @property
    def count(self):
        return len(self.entries)

    def save(self, directory):
        """Save notebook to a directory with one .npz per entry + index.json."""
        os.makedirs(directory, exist_ok=True)

        index = []
        for i, entry in enumerate(self.entries):
            # Save waveform.
            wf_path = os.path.join(directory, f"entry_{i:04d}.npz")
            if entry.waveform is not None:
                from scopetools.export import export
                export(entry.waveform, wf_path)

            index.append({
                "index": i,
                "timestamp": entry.timestamp,
                "note": entry.note,
                "measurements": entry.measurements,
                "waveform_file": f"entry_{i:04d}.npz",
            })

        # Save index.
        index_path = os.path.join(directory, "notebook_index.json")
        with open(index_path, "w") as f:
            json.dump(index, f, indent=2)

        print(f"Notebook saved to {directory}/ ({len(index)} entries)")

    def load(self, directory):
        """Load notebook from a directory."""
        index_path = os.path.join(directory, "notebook_index.json")
        with open(index_path) as f:
            index = json.load(f)

        self.entries.clear()
        for item in index:
            wf_path = os.path.join(directory, item["waveform_file"])
            waveform = None
            if os.path.exists(wf_path):
                from scopetools.export import load
                try:
                    waveform = load(wf_path)
                except Exception:
                    pass

            entry = NotebookEntry(
                waveform=waveform,
                note=item.get("note", ""),
                measurements=item.get("measurements", {}),
            )
            entry.timestamp = item.get("timestamp", 0)
            self.entries.append(entry)

        print(f"Notebook loaded from {directory}/ ({len(self.entries)} entries)")
