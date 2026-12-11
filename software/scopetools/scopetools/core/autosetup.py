"""Auto-setup: picks V/div, timebase and trigger by probing the channels.

No GUI imports: the CLI (``scope autosetup``) and the GUI ("Auto" button / A key) call
``ScopeDevice.autosetup(...)``, which returns an :class:`AutosetupResult`.

Algorithm, for each channel (DC coupling, no offset):
  1. Largest range, capture at the full rate; then the V/div step where the signal (around 0V)
     fills ~70% of the 8 divisions; checked with a second capture (one step up when it clips).
  2. Dominant frequency from two captures: full rate (high frequencies) and decimated (low
     frequencies); the strongest spectral line wins. When the decimated capture holds less than
     _MIN_PERIODS periods (mains, slow signals), a third and longer capture (_SLOW_DECIMATION,
     1 s at 1 GSa/s) gives the frequency and the levels: the range is set again from it.
Then: timebase with ~3 periods of the strongest channel on the screen, edge trigger on this
channel at the middle of its signal.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

from scopetools.core.scope_tables import (
    VDIV_STEPS, TIME_DIV_STEPS, AFE_DIVS_PER_SCREEN,
)

# Part of the screen (8 divisions) the signal should fill.
_FILL = 0.7
# Below this amplitude (part of the largest range) the channel is considered without signal.
_NO_SIGNAL_CODES = 3
# Decimations of the captures for the low frequencies, and periods needed in a capture to trust its
# frequency and its extremes.
_DECIMATION      = 1000
_SLOW_DECIMATION = 100_000
_MIN_PERIODS     = 5

@dataclass
class AutosetupResult:
    """Outcome of a single ``ScopeDevice.autosetup(...)`` run."""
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
    f = float(fvals[i])
    if 0 < i < len(vals) - 1:
        # Parabolic interpolation of the peak (dB): a fraction of the bin width.
        a, b, c = vals[i - 1], vals[i], vals[i + 1]
        d = a - 2*b + c
        if d != 0:
            f += 0.5*(a - c)/d*(fvals[1] - fvals[0])
    return f, float(vals[i])


def _probe(scope, ch):
    """Two captures of a channel: full rate, and decimated (slow signals); returns (fast, slow,
    min, max) with the extremes of both in volts."""
    fast = scope.capture([ch], n_samples=50_000)
    slow = scope.capture([ch], n_samples=10_000, samplerate=fast.sample_rate/_DECIMATION, mode="peak")
    vf, vs = fast.voltage(ch), slow.voltage(ch)
    return fast, slow, float(min(vf.min(), vs.min())), float(max(vf.max(), vs.max()))

def _discover_channel(scope, ch):
    """Probes one channel: returns (vdiv_index, freq_hz, peak_db, trigger_level_v)."""
    largest = max(scope.ranges())
    scope.configure_channel(ch, range_v=largest, coupling="dc", bwl="full")
    fast, slow, vmin, vmax = _probe(scope, ch)
    if (vmax - vmin) < _NO_SIGNAL_CODES*fast.channels[ch].resolution:
        # No signal seen at the largest range: look closer before giving up.
        scope.configure_channel(ch, range_v=largest/20, coupling="dc", bwl="full")
        fast, slow, vmin, vmax = _probe(scope, ch)
    # Range around 0V showing the whole signal on _FILL of the screen.
    needed   = 2.0*max(abs(vmin), abs(vmax))/_FILL
    vdiv_idx = _vdiv_index_for(max(needed, 8*VDIV_STEPS[0][1]))
    for _ in range(3):
        range_v = VDIV_STEPS[vdiv_idx][1]*AFE_DIVS_PER_SCREEN
        scope.configure_channel(ch, range_v=range_v, coupling="dc", bwl="full")
        fast, slow, vmin, vmax = _probe(scope, ch)
        if not (fast.clipped(ch) or slow.clipped(ch)) or vdiv_idx == len(VDIV_STEPS) - 1:
            break
        vdiv_idx += 1

    # Frequency: the decimated capture (sample mode, for a clean spectrum) only sees aliases of a
    # fast signal: 6 dB bias toward the fast one.
    slow = scope.capture([ch], n_samples=10_000, samplerate=fast.sample_rate/_DECIMATION)
    f_fast, m_fast = _dominant_freq(fast, ch, ignore_below_hz=2.5*fast.sample_rate/fast.n_samples)
    f_slow, m_slow = _dominant_freq(slow, ch, ignore_below_hz=2.5*slow.sample_rate/slow.n_samples)
    freq_hz, mag_db = (f_fast, m_fast) if m_fast >= m_slow - 6.0 else (f_slow, m_slow)
    signal = (vmax - vmin) >= 4*fast.channels[ch].resolution
    if signal and freq_hz < _MIN_PERIODS*slow.sample_rate/slow.n_samples:
        # Less than a few periods in the longest capture: neither its spectrum nor its extremes
        # are those of the signal. Longer captures (extremes in peak detect mode, then spectrum).
        rate = fast.sample_rate/_SLOW_DECIMATION
        for _ in range(3):
            longer = scope.capture([ch], n_samples=10_000, samplerate=rate, mode="peak")
            if longer is None or longer.sample_rate >= slow.sample_rate:
                longer = None  # The device has no slower rate.
                break
            v = longer.voltage(ch)
            vmin, vmax = float(min(vmin, v.min())), float(max(vmax, v.max()))
            clipped = longer.clipped(ch) and vdiv_idx < len(VDIV_STEPS) - 1
            needed  = _vdiv_index_for(max(2.0*max(abs(vmin), abs(vmax))/_FILL, 8*VDIV_STEPS[0][1]))
            if not clipped and needed <= vdiv_idx:
                break
            # The whole signal is larger than what the short captures showed.
            vdiv_idx = max(needed, vdiv_idx + 1) if clipped else needed
            vdiv_idx = min(vdiv_idx, len(VDIV_STEPS) - 1)
            scope.configure_channel(ch, range_v=VDIV_STEPS[vdiv_idx][1]*AFE_DIVS_PER_SCREEN, coupling="dc", bwl="full")
            vmin, vmax = float("inf"), float("-inf")
        if longer is not None:
            if vmin > vmax:  # Range changed on the last pass: extremes at this range.
                v = scope.capture([ch], n_samples=10_000, samplerate=rate, mode="peak").voltage(ch)
                vmin, vmax = float(v.min()), float(v.max())
            longer = scope.capture([ch], n_samples=10_000, samplerate=rate)
            f_long, m_long = _dominant_freq(longer, ch, ignore_below_hz=2.5*longer.sample_rate/longer.n_samples)
            if m_long >= mag_db - 6.0:
                freq_hz, mag_db = f_long, m_long
    if not signal:
        freq_hz, mag_db = 0.0, float("-inf") # Noise only.
    return vdiv_idx, freq_hz, mag_db, (vmin + vmax)/2.0


def run_autosetup(scope, channels: Optional[List[int]] = None) -> AutosetupResult:
    """Probe + configure the scope for the given channels.

    Args:
        scope: a ``ScopeDevice``.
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
        result.vdiv_v[ch]     = VDIV_STEPS[vdiv_idx][1]
        result.coupling[ch]   = "dc"
        result.bwl[ch]        = "full"
        if mag_db > best_peak_db:
            best_peak_db      = mag_db
            best_freq_hz      = freq_hz
            best_trig_ch      = ch
            best_trig_level_v = trig_level_v

    result.dominant_freq_hz = best_freq_hz
    result.trigger_source   = best_trig_ch
    result.trigger_level_v  = best_trig_level_v
    result.timebase_index   = _pick_timebase_index(best_freq_hz)
    result.timebase_s       = TIME_DIV_STEPS[result.timebase_index][1]
    return result
