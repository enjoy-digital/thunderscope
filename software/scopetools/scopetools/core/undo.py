#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import copy

# Undo/Redo System ---------------------------------------------------------------------------------

class UndoManager:
    """Simple undo/redo for scope settings.

    Saves snapshots of the scope state (as dicts from presets.get_state_from_gui).
    Ctrl+Z = undo, Ctrl+Y = redo.
    """
    def __init__(self, max_depth=50):
        self.max_depth = max_depth
        self._undo_stack = []
        self._redo_stack = []

    def save_state(self, state):
        """Save current state to undo stack."""
        self._undo_stack.append(copy.deepcopy(state))
        if len(self._undo_stack) > self.max_depth:
            self._undo_stack.pop(0)
        self._redo_stack.clear()

    def undo(self):
        """Pop and return the previous state, or None if nothing to undo."""
        if not self._undo_stack:
            return None
        state = self._undo_stack.pop()
        self._redo_stack.append(state)
        # Return the state BEFORE the one we just popped.
        if self._undo_stack:
            return copy.deepcopy(self._undo_stack[-1])
        return None

    def redo(self):
        """Return the next state, or None if nothing to redo."""
        if not self._redo_stack:
            return None
        state = self._redo_stack.pop()
        self._undo_stack.append(state)
        return copy.deepcopy(state)

    @property
    def can_undo(self):
        return len(self._undo_stack) > 1

    @property
    def can_redo(self):
        return len(self._redo_stack) > 0
