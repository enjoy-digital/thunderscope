"""End-to-end hardware smoke tests.

Gated by the ``SCOPE_HW_IP`` environment variable (e.g.
``SCOPE_HW_IP=192.168.1.50 pytest tests/test_hardware.py``). If not set,
every test in this module is skipped.

Assumes a 10 MHz sine (~0.5 to 2 Vpp) from an OCXO reference is wired to
channel 1 of the scope.
"""

import os
import socket
import subprocess
import time
import unittest

import numpy as np


SCOPE_HW_IP = os.environ.get("SCOPE_HW_IP")
REF_FREQ_HZ = float(os.environ.get("SCOPE_HW_REF_FREQ_HZ", "10e6"))
# Tolerance on the reference frequency detection. The base ADC rate is
# measured statistically with the `count` CSR register and has ~0.5 %
# residual jitter between runs — at 10 MHz that's ~50 kHz. Add some
# slack for the OCXO's own stability and cheap cable pickup and 200 kHz
# is a safe "this is clearly the OCXO tone, not an alias" threshold.
FREQ_TOL_HZ = float(os.environ.get("SCOPE_HW_FREQ_TOL_HZ", "200e3"))


def _scope_reachable(ip, timeout=1.0):
    """Cheap ping alternative: check if we can resolve + (roughly) reach host.

    We don't want to skip tests just because ICMP is filtered, so we accept
    any non-network error (the bridge startup will catch real connectivity
    problems with a better error message).
    """
    try:
        socket.gethostbyname(ip)
        return True
    except socket.gaierror:
        return False


@unittest.skipUnless(SCOPE_HW_IP, "set SCOPE_HW_IP=<scope ip> to run hardware tests")
class HardwareSmokeTests(unittest.TestCase):
    """Smoke tests against real hardware."""

    @classmethod
    def setUpClass(cls):
        if not _scope_reachable(SCOPE_HW_IP):
            raise unittest.SkipTest(f"{SCOPE_HW_IP} not resolvable")
        from scopetools.core.scope_driver import ScopeDriver, create_bus
        cls.bus = create_bus("hardware", ip=SCOPE_HW_IP)
        cls.bus.open()
        cls.scope = ScopeDriver(cls.bus)
        cls.scope.init()

    @classmethod
    def tearDownClass(cls):
        try:
            cls.bus.close()
        except Exception:
            pass

    def test_01_identifier_csr(self):
        """FPGA bitstream responds to a CSR read (identifier_mem)."""
        # identifier_mem is an ASCII string of the SoC name.
        ident = bytes(
            self.bus.read(self.bus.bases.identifier_mem + 4 * i) & 0xFF
            for i in range(32)
        )
        ident = ident.split(b"\x00", 1)[0]
        self.assertGreater(len(ident), 0,
            "identifier_mem returned all zeros — bitstream may not be loaded")

    def test_02_configure_and_capture_channel0(self):
        """Configure CH0 and capture a short burst."""
        self.scope.configure_channel(0, range_v=5.0, coupling="ac", center=True)
        wf = self.scope.capture([0], n_samples=10_000, downsampling=1)
        raw = wf.raw_data[0]
        self.assertEqual(len(raw), 10_000)
        # A connected signal should never be rail-stuck.
        self.assertGreater(int(raw.max()) - int(raw.min()), 5,
            "raw dynamic < 5 codes — CH0 likely unconnected or AFE misconfigured")

    def test_03_reference_signal_fft_peak(self):
        """10 MHz reference on CH0 appears as the dominant FFT bin."""
        self.scope.configure_channel(0, range_v=2.0, coupling="ac", center=True)
        wf = self.scope.capture([0], n_samples=100_000, downsampling=1)

        freqs, mag_db = wf.fft(0)
        # Ignore DC and anything below 100 kHz (pickup / LF noise).
        lf_mask = freqs > 100e3
        peak_idx = int(np.argmax(mag_db[lf_mask]))
        peak_freq = float(freqs[lf_mask][peak_idx])
        peak_mag = float(mag_db[lf_mask][peak_idx])

        self.assertAlmostEqual(peak_freq, REF_FREQ_HZ,
            delta=FREQ_TOL_HZ,
            msg=f"peak at {peak_freq/1e6:.3f} MHz, expected "
                f"{REF_FREQ_HZ/1e6:.3f} MHz ± {FREQ_TOL_HZ/1e3:.0f} kHz")

        # Rough SNR: peak vs median of off-peak bins.
        off = mag_db[lf_mask].copy()
        off[peak_idx] = -200  # null the peak
        noise_floor = float(np.median(off))
        snr_db = peak_mag - noise_floor
        self.assertGreater(snr_db, 30.0,
            f"SNR {snr_db:.1f} dB at peak — expected > 30 dB for a clean OCXO reference")

        # Save capture artifact for the bringup log.
        _save_artifact(wf, peak_freq, snr_db)

    def test_04_statistics_sample_rate(self):
        """Channel statistics report a plausible sample rate."""
        stats = self.scope.get_statistics(0)
        self.assertGreater(stats["sample_rate"], 100e6,
            "sample rate should be at least 100 MSa/s on real hardware")
        self.assertLess(stats["sample_rate"], 2e9,
            "sample rate should be < 2 GSa/s (hw max is 1 GSa/s)")


def _save_artifact(waveform, peak_freq_hz, snr_db):
    """Save capture + PNG under docs/artifacts/ for offline review."""
    out_dir = os.path.join(os.path.dirname(__file__), "..", "docs", "artifacts")
    out_dir = os.path.abspath(out_dir)
    os.makedirs(out_dir, exist_ok=True)
    base = os.path.join(out_dir, f"ocxo_{int(REF_FREQ_HZ/1e6):d}mhz")

    # .npz for replay.
    raw = {f"ch{ch}": waveform.raw_data[ch] for ch in waveform.raw_data}
    np.savez(base + ".npz",
        sample_rate=waveform.sample_rate,
        peak_freq_hz=peak_freq_hz,
        snr_db=snr_db,
        **raw,
    )

    # Optional PNG plot.
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, (ax0, ax1) = plt.subplots(2, 1, figsize=(9, 6))
        t_us = waveform.time_axis * 1e6
        ax0.plot(t_us[:2000], waveform.voltage(0)[:2000])
        ax0.set(title=f"OCXO reference, first 2 us "
                      f"({waveform.sample_rate/1e6:.0f} MSa/s)",
                xlabel="Time (us)", ylabel="V")
        ax0.grid(True)
        freqs, mag = waveform.fft(0)
        ax1.plot(freqs / 1e6, mag)
        ax1.axvline(peak_freq_hz / 1e6, color="red", linestyle="--",
            label=f"peak: {peak_freq_hz/1e6:.3f} MHz, SNR~{snr_db:.1f} dB")
        ax1.set(xlabel="Frequency (MHz)", ylabel="dB",
                xlim=(0, min(waveform.sample_rate / 2 / 1e6, 50)))
        ax1.grid(True)
        ax1.legend()
        fig.tight_layout()
        fig.savefig(base + ".png", dpi=90)
        plt.close(fig)
    except ImportError:
        pass


if __name__ == "__main__":
    unittest.main()
