#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

# Reference models / helpers shared by the gateware tests.

import math
import random

from gateware.datapath import lane_to_wire
from gateware.trigger  import *

def s8(v):
    v &= 0xff
    return v - 256 if v & 0x80 else v

def frames_to_raw(frames, sh):
    """frames: list of [nch signed samples] -> list of 64-bit ADC lane words (offset binary)."""
    nch, F = 1 << sh, 8 >> sh
    assert len(frames) % F == 0
    words = []
    for w in range(len(frames)//F):
        wire = []
        for f in range(F):
            wire += frames[w*F + f]
        raw = 0
        for lane in range(8):
            raw |= ((wire[lane_to_wire(lane, sh)] ^ 0x80) & 0xff) << (8*lane)
        words.append(raw)
    return words

def gen_frames(kind, nframes, sh, seed=0):
    prng = random.Random(seed)
    nch  = 1 << sh
    frames = []
    for i in range(nframes):
        if kind == "random":
            frames.append([prng.randrange(-128, 128) for c in range(nch)])
        elif kind == "sine":
            frames.append([int(round(100*math.sin(2*math.pi*i/(97.3 + 31*c) + c))) for c in range(nch)])
        elif kind == "noisy":
            frames.append([max(-128, min(127, int(round(90*math.sin(2*math.pi*i/(301.7 + 31*c))) + prng.randrange(-12, 13))))
                for c in range(nch)])
        else:
            raise ValueError
    return frames

def trigger_hits(samples, type, lo, hi):
    """Indexes of the samples firing the trigger (sample-serial reference)."""
    hits = []
    armed_r = armed_f = seen = prev_in = False
    for i, s in enumerate(samples):
        below, above = s < lo, s >= hi
        inside = not below and not above
        rise  = armed_r and above
        fall  = armed_f and below
        enter = seen and inside and not prev_in
        exit  = seen and not inside and prev_in
        if {TRIGGER_RISING: rise, TRIGGER_FALLING: fall, TRIGGER_BOTH: rise or fall,
            TRIGGER_ENTER: enter, TRIGGER_EXIT: exit}[type]:
            hits.append(i)
        if below:
            armed_r, armed_f = True, False
        elif above:
            armed_r, armed_f = False, True
        seen, prev_in = True, inside
    return hits

def decimate(frames, sh, n, mode, hires_shift=0):
    """Reference decimation: returns the output byte stream (list of unsigned bytes)."""
    nch = 1 << sh
    out = []
    if mode == 0:
        for k in range(0, len(frames), n):
            out += [v & 0xff for v in frames[k]]
    else:
        for g in range(len(frames)//n):
            group = frames[g*n:(g + 1)*n]
            for c in range(nch):
                vals = [f[c] for f in group]
                if mode == 1:
                    out += [min(vals) & 0xff, max(vals) & 0xff]
                else:
                    v = ((sum(vals) << 8) >> hires_shift) & 0xffff
                    out += [v & 0xff, v >> 8]
    return out
