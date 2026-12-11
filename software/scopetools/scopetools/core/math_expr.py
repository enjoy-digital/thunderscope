#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np

# Custom Math Expressions --------------------------------------------------------------------------

def evaluate_math_expr(waveform, expr):
    """Evaluate a custom math expression on waveform channels.

    Supported variables: C1, C2, C3, C4 (channel voltages).
    Supported operators: +, -, *, /, **, abs(), sqrt(), sin(), cos(), log().
    Supported constants: pi, e.

    Examples:
        "C1 - C2"
        "C1 * 2 + 0.5"
        "abs(C1 - C2)"
        "sqrt(C1**2 + C2**2)"
        "20*log(abs(C1))"

    Returns:
        numpy array of computed values, or None on error.
    """
    if not expr or not expr.strip():
        return None

    # Build the safe namespace with channel data.
    namespace = {
        "np": np,
        "abs": np.abs,
        "sqrt": np.sqrt,
        "sin": np.sin,
        "cos": np.cos,
        "log": np.log10,
        "ln": np.log,
        "exp": np.exp,
        "pi": np.pi,
        "e": np.e,
    }

    # Map C1-C4 to channel voltage data.
    for ch in range(4):
        key = f"C{ch + 1}"
        if ch in waveform.raw_data:
            namespace[key] = waveform.voltage(ch)
        else:
            # Channel not available: use zeros.
            namespace[key] = np.zeros(waveform.n_samples)

    try:
        result = eval(expr, {"__builtins__": {}}, namespace)
        if isinstance(result, (int, float)):
            result = np.full(waveform.n_samples, result)
        return np.asarray(result, dtype=np.float64)
    except Exception:
        return None
