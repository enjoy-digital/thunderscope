"""Auto-setup algorithm — picks sensible V/div, timebase, coupling and
trigger by probing the active channels at multiple time-scales.

Pure-Python, no GUI imports. Both the CLI (``scope autosetup``) and the
GUI ("Auto" button / A key) call ``ScopeDriver.autosetup(...)`` which
returns an :class:`AutosetupResult` the caller can apply to its own
state.

Algorithm (v2):
  1. Iteratively pick a V/div range on each channel:
     * start at 10 V (safe), capture at full rate
     * if clipping (many samples at ±full-scale) → step up range
     * if under-range (pp < ~10 % of FS) → step down range
     * apply the new range and recapture for the next decision
  2. Run two probe captures per pass: one at full sample rate
     (catches high-frequency signals up to ~Nyquist) and one heavily
     downsampled (catches slow signals / DC drift that a short fast
     capture would miss). Pick whichever probe gives a stronger
     low-frequency-excluding FFT peak.
  3. If the captured signal has a large DC offset relative to its AC
     content, switch to AC coupling; otherwise stay DC.
  4. Pick timebase to fit ~3 periods of the dominant tone into the
     10-division window.
  5. Trigger: edge mode, source = channel with strongest fundamental,
     level = mean of its AC-coupled signal.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

from scopetools.core.scope_tables import (
    VDIV_STEPS, TIME_DIV_STEPS, AFE_DIVS_PER_SCREEN,
)


# Starting V/div index: 5 V/div (safe upper half of the ladder).
_DEFAULT_VDIV_INDEX = 9
# How far above min/max we consider clipped.
_CLIP_MARGIN = 3       # ADC codes
_CLIP_RATIO_LIMIT = 0.02   # > 2 % of samples at the rails = clipping
# Below this fraction of full-scale we consider the signal too small.
_UNDERRANGE_FRACTION = 0.10
# Max iterations of the range-search loop — 4 is enough to walk across
# the 1-2-5 ladder from either end.
_RANGE_MAX_ITERS = 4
# Ratio at which we switch to AC coupling (DC component vs AC Vpp).
_AC_SWITCH_RATIO = 0.5


@dataclass
class AutosetupResult:
    """Outcome of a single ``ScopeDriver.autosetup(...)`` run."""
    channels: List[int]
    vdiv_index: Dict[int, int] = field(default_factory=dict)
    vdiv_v: Dict[int, float] = field(default_factory=dict)
    coupling: Dict[int, str] = field(default_factory=dict)
    bwl: Dict[int, str] = field(default_factory=dict)
    timebase_index: int = 0
    timebase_s: float = 0.0
    trigger_source: int = 0
    trigger_level_v: float = 0.0
    dominant_freq_hz: float = 0.0

    def summary(self) -> str:
        """Human-readable one-liner used by the CLI + GUI status bar."""
        chs = " ".join(
            f"CH{ch+1}:{VDIV_STEPS[self.vdiv_index[ch]][0]}/div"
            for ch in self.channels if ch in self.vdiv_index
        )
        tb = TIME_DIV_STEPS[self.timebase_index][0]
        if self.dominant_freq_hz >= 1e6:
            f = f"{self.dominant_freq_hz/1e6:.3f} MHz"
        elif self.dominant_freq_hz >= 1e3:
            f = f"{self.dominant_freq_hz/1e3:.1f} kHz"
        else:
            f = f"{self.dominant_freq_hz:.0f} Hz"
        return f"Auto: {chs}, {tb}/div, trig CH{self.trigger_source+1}, f~{f}"


def _vdiv_index_for(range_v: float) -> int:
    """Find the ladder index whose V/div * 8 is closest to range_v (rounded up)."""
    target_vdiv = range_v / AFE_DIVS_PER_SCREEN
    for idx, (_, v) in enumerate(VDIV_STEPS):
        if v >= target_vdiv - 1e-9:
            return idx
    return len(VDIV_STEPS) - 1


def _pick_timebase_index(dominant_freq_hz: float) -> int:
    """Fit ~3 periods of the dominant tone into the 10-division window."""
    if dominant_freq_hz <= 0:
        return 15  # 100 us/div
    target_td = (3.0 / dominant_freq_hz) / 10.0
    for idx, (_, td) in enumerate(TIME_DIV_STEPS):
        if td >= target_td:
            return idx
    return len(TIME_DIV_STEPS) - 1


def _dominant_freq(probe, ch, ignore_below_hz=1e4):
    """Return (freq_hz, magnitude_db) of the strongest FFT bin above
    ``ignore_below_hz``. Returns (0, -inf) if the trace is empty.
    """
    raw = probe.raw_data.get(ch)
    if raw is None or len(raw) < 16:
        return 0.0, float("-inf")
    freqs, mag_db = probe.fft(ch)
    mask = freqs > ignore_below_hz
    if not mask.any():
        return 0.0, float("-inf")
    vals = mag_db[mask]
    fvals = freqs[mask]
    i = int(np.argmax(vals))
    return float(fvals[i]), float(vals[i])


def _raw_stats(probe, ch):
    """Return (pp_fraction, dc_fraction, clipped_fraction)."""
    raw = probe.raw_data[ch].astype(np.float64)
    pp = float(np.max(raw) - np.min(raw)) / 256.0
    dc = abs(float(np.mean(raw)) - 128.0) / 128.0
    rails = ((raw <= _CLIP_MARGIN) | (raw >= 255 - _CLIP_MARGIN)).sum()
    return pp, dc, rails / len(raw)


def _choose_range_for_channel(scope, ch, coupling="dc"):
    """Walk the V/div ladder a few steps until the signal is neither
    clipped nor tiny. Returns the settled vdiv_index.

    Each iteration re-centers the offset DAC because the AFE gain stages
    change when we change range — a stale offset from a previous call
    can otherwise park the ADC baseline at the rails and fake a clipped
    reading.
    """
    vdiv_idx = _DEFAULT_VDIV_INDEX
    for _ in range(_RANGE_MAX_ITERS):
        range_v = VDIV_STEPS[vdiv_idx][1] * AFE_DIVS_PER_SCREEN
        scope.configure_channel(ch, range_v=range_v, coupling=coupling, center=True)
        probe = scope.capture([ch], n_samples=2_000, downsampling=1)
        pp, _dc, clip = _raw_stats(probe, ch)
        if clip > _CLIP_RATIO_LIMIT and vdiv_idx < len(VDIV_STEPS) - 1:
            vdiv_idx += 1
            continue
        if pp < _UNDERRANGE_FRACTION and vdiv_idx > 0:
            vdiv_idx -= 1
            continue
        break
    return vdiv_idx


def _discover_channel(scope, ch):
    """Single-pass probe of one channel: config AC @ 2 V / centered,
    run fast + slow captures, return (vdiv_index, freq_hz, peak_db,
    trigger_level_v).
    """
    # Start at 2 V range with AC coupling — safe for almost any bench
    # signal (kills DC so a dead offset DAC can't saturate the input),
    # and sensitive enough to avoid under-range on a 0.5-5 Vpp signal.
    # Full BW lets HF tones through for the fast probe.
    scope.configure_channel(ch, range_v=2.0, coupling="ac", bwl="full", center=True)

    fast = scope.capture([ch], n_samples=50_000, downsampling=1)
    slow = scope.capture([ch], n_samples=10_000, downsampling=1000)

    # Pick V/div from the fast capture's amplitude — that's the only one
    # at the real signal bandwidth, so its pp is the true signal pp.
    # pp_fast is the observed peak-to-peak as a fraction of the ADC's
    # full-scale (0-1), *at the range we probed with (2 V)*. So the real
    # signal Vpp is pp_fast * 2.0 volts. We want that to fill ~0.7 of
    # the screen (7 divs), so V/div = signal_Vpp / (0.7 * 8).
    pp_fast, _dc, clip = _raw_stats(fast, ch)
    signal_vpp = pp_fast * 2.0  # we probed at range_v=2.0
    if signal_vpp < 0.01:
        # No signal detected — stay at 1 V/div default.
        target_vdiv = 1.0
    else:
        target_vdiv = signal_vpp / (0.7 * AFE_DIVS_PER_SCREEN)
    if clip > _CLIP_RATIO_LIMIT:
        # Very hot signal — bump up one decade of V/div.
        target_vdiv *= 4
    vdiv_idx = _vdiv_index_for(target_vdiv * AFE_DIVS_PER_SCREEN)

    # Two-scale peak discovery: fast probe for HF, slow for LF.
    f_fast, m_fast = _dominant_freq(fast, ch, ignore_below_hz=1e5)
    f_slow, m_slow = _dominant_freq(slow, ch, ignore_below_hz=10.0)
    # 6 dB bias toward fast probe: a real HF tone will come through
    # cleanly there, while the slow probe only sees LF aliases of it.
    if m_fast >= m_slow - 6.0:
        freq_hz, mag_db = f_fast, m_fast
    else:
        freq_hz, mag_db = f_slow, m_slow

    # Trigger level: midpoint of the fast capture.
    raw = fast.raw_data.get(ch)
    if raw is not None and len(raw):
        v = fast.voltage(ch)
        trig_level_v = float((np.min(v) + np.max(v)) / 2.0)
    else:
        trig_level_v = 0.0

    return vdiv_idx, freq_hz, mag_db, trig_level_v


def run_autosetup(scope, channels: Optional[List[int]] = None) -> AutosetupResult:
    """Probe + configure the scope for the given channels.

    Args:
        scope: a ``ScopeDriver`` (real or emulated).
        channels: list of channel indices to include (default: ``[0]``).

    Returns:
        ``AutosetupResult`` describing what was applied.
    """
    if not channels:
        channels = [0]

    result = AutosetupResult(channels=list(channels))
    best_peak_db = float("-inf")
    best_freq_hz = 0.0
    best_trig_ch = channels[0]
    best_trig_level_v = 0.0

    for ch in channels:
        vdiv_idx, freq_hz, mag_db, trig_level_v = _discover_channel(scope, ch)

        result.vdiv_index[ch] = vdiv_idx
        result.vdiv_v[ch] = VDIV_STEPS[vdiv_idx][1]
        # AC coupling is what we probed with and it's the right default
        # for anything that isn't explicitly a DC rail measurement. The
        # manual coupling combo and the Advanced RF panel let the user
        # override.
        result.coupling[ch] = "ac"
        result.bwl[ch] = "full"

        # Apply the chosen range so the next capture sees the right gain.
        scope.configure_channel(
            ch,
            range_v=VDIV_STEPS[vdiv_idx][1] * AFE_DIVS_PER_SCREEN,
            coupling="ac",
            bwl="full",
            center=True,
        )

        if mag_db > best_peak_db:
            best_peak_db = mag_db
            best_freq_hz = freq_hz
            best_trig_ch = ch
            best_trig_level_v = trig_level_v

    result.dominant_freq_hz = best_freq_hz
    result.trigger_source = best_trig_ch
    result.trigger_level_v = best_trig_level_v
    result.timebase_index = _pick_timebase_index(best_freq_hz)
    result.timebase_s = TIME_DIV_STEPS[result.timebase_index][1]
    return result
