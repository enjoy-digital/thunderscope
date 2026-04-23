"""Auto-setup algorithm — picks sensible V/div and timebase for the active
channels by probing the signal.

Pure-Python, no GUI imports. Both the CLI (`scope autosetup`) and the GUI
("Auto" button / A key) call ``ScopeDriver.autosetup(...)`` which returns
an :class:`AutosetupResult` the caller can apply to its own state.

Current behavior mirrors the original GUI implementation: a conservative
single-pass probe at 4 V range, then V/div chosen from the raw ADC peak-
to-peak and timebase chosen to fit ~3 periods of the dominant FFT tone.
The algorithm is intentionally kept in one place so it can be upgraded
later (clipping-aware ranging, coupling/BWL decisions) without touching
every caller.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

from scopetools.core.scope_tables import VDIV_STEPS, TIME_DIV_STEPS, AFE_DIVS_PER_SCREEN


@dataclass
class AutosetupResult:
    """Outcome of a single ``ScopeDriver.autosetup(...)`` run."""
    channels: List[int]
    vdiv_index: Dict[int, int] = field(default_factory=dict)
    vdiv_v: Dict[int, float] = field(default_factory=dict)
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


def _pick_vdiv_index(signal_fraction: float) -> int:
    """Map observed raw-ADC peak-to-peak (as a fraction of full-scale) to
    a V/div index. Matches the heuristic from the original GUI version.
    """
    if signal_fraction > 0.6:
        return 6  # 500 mV/div
    if signal_fraction > 0.3:
        return 5  # 200 mV/div
    return 4      # 100 mV/div


def _pick_timebase_index(dominant_freq_hz: float) -> int:
    """Pick a timebase that fits ~3 periods of the dominant tone into the
    10-division-wide screen. Falls back to 100 us/div for DC-only captures.
    """
    if dominant_freq_hz <= 0:
        return 15  # 100 us/div
    target_td = (3.0 / dominant_freq_hz) / 10.0
    for idx, (_, td) in enumerate(TIME_DIV_STEPS):
        if td >= target_td:
            return idx
    return len(TIME_DIV_STEPS) - 1


def run_autosetup(scope, channels: Optional[List[int]] = None,
                  probe_samples: int = 10_000,
                  probe_downsampling: int = 1000) -> AutosetupResult:
    """Probe + configure the scope for the given channels, return the chosen config.

    Args:
        scope: a ``ScopeDriver`` (real or emulated).
        channels: list of channel indices to include (default: ``[0]``).
        probe_samples: samples per probe capture (default 10 000).
        probe_downsampling: decimation during probe (default 1000 → 1 MSa/s
            probe window, good for up to a few hundred kHz; the final
            capture uses the chosen timebase).

    Returns:
        ``AutosetupResult`` describing what was applied.
    """
    if not channels:
        channels = [0]

    # Phase 1: conservative probe at 4 V range, DC coupling, full BW.
    for ch in channels:
        scope.configure_channel(ch, range_v=4.0)

    probe = scope.capture(channels, n_samples=probe_samples,
                          downsampling=probe_downsampling)

    result = AutosetupResult(channels=list(channels))

    best_freq_hz = 0.0
    best_trig_ch = channels[0]
    for ch in channels:
        if ch not in probe.raw_data:
            continue
        raw = probe.raw_data[ch].astype(np.float64)
        raw_pp = float(np.max(raw) - np.min(raw))
        signal_fraction = raw_pp / 256.0
        vdiv_idx = _pick_vdiv_index(signal_fraction)
        result.vdiv_index[ch] = vdiv_idx
        vdiv_v = VDIV_STEPS[vdiv_idx][1]
        result.vdiv_v[ch] = vdiv_v

        # Apply the new range so subsequent captures see the correct AFE gain.
        scope.configure_channel(ch, range_v=vdiv_v * AFE_DIVS_PER_SCREEN)

        freqs, mag_db = probe.fft(ch)
        # Skip DC bin.
        peak_idx = 1 + int(np.argmax(mag_db[1:]))
        f = float(freqs[peak_idx])
        if f > best_freq_hz:
            best_freq_hz = f
            best_trig_ch = ch

    result.dominant_freq_hz = best_freq_hz
    result.trigger_source = best_trig_ch
    result.timebase_index = _pick_timebase_index(best_freq_hz)
    result.timebase_s = TIME_DIV_STEPS[result.timebase_index][1]
    result.trigger_level_v = 0.0
    return result
