#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Accuracy of the measurements, of the spectrum and of the decoders on signals of known answer.

Each test is a defect that was found with such a signal; the tolerances are what the code achieves
(with margin), not what would be nice."""

from unittest import mock

import numpy as np
import pytest

from scopetools.core.waveform import Waveform, ChannelInfo, top_base, schmitt, hysteresis_edges
from scopetools.core.audio_measurements import measure_spectral, MIN_PERIODS
from scopetools.core.frequency_counter import FrequencyCounter
from scopetools.core.acquisition import AcquisitionProcessor
from scopetools.core.device import open_device
from scopetools.core.scope_tables import TIME_DIV_STEPS
from scopetools.decode.uart import decode_uart, auto_detect_baud
from scopetools.decode.spi import decode_spi
from scopetools.decode.can import decode_can
from scopetools.decode.pwm import decode_pwm, pwm_summary, format_pwm

FS = 1e9
N  = 10000
T  = np.arange(N)/FS

def wave(v, fs=FS, range_v=4.0, **kwargs):
    return Waveform.from_volts({0: v}, sample_rate=fs, range_v=range_v, **kwargs)

def trapezoid(n, period, edge, phase=0.0):
    """0..1 V, linear edges of `edge` samples (10-90%: 0.8*edge)."""
    x = (np.arange(n) + phase) % period
    return np.clip(np.minimum(x, period/2 + edge - x)/edge, 0, 1)

def peak_wave(v, fs, decimation, range_v=4.0):
    """Peak detect capture of a signal, as the devices return it: min,max pairs at twice the rate."""
    n   = len(v)//decimation
    c   = v[:n*decimation].reshape(n, decimation)
    res = range_v/256
    raw = np.stack([c.min(1), c.max(1)], 1).reshape(-1)
    raw = np.clip(np.round(raw/res), -128, 127).astype(np.int8)
    return Waveform(channels={0: ChannelInfo(index=0, range_v=range_v, resolution=res)}, raw_data={0: raw},
        sample_rate=2*fs/decimation, mode="peak")

# Waveform.measure() -------------------------------------------------------------------------------

class TestMeasure:
    def test_square(self):
        m = wave((((T*1e6) % 1) < 0.5).astype(float)).measure(0)
        assert m["Vtop"] == pytest.approx(1.0, abs=0.01) and m["Vbase"] == pytest.approx(0.0, abs=0.01)
        assert m["Overshoot"] == pytest.approx(0.0, abs=0.5)
        assert m["Freq"] == pytest.approx(1e6, rel=1e-6)
        assert m["Duty"] == pytest.approx(50.0, abs=0.01)
        assert m["+Width"] == pytest.approx(500e-9, rel=1e-3)

    @pytest.mark.parametrize("edge,phase", [(20, 0), (5, 0), (2.5, 0.3)])
    def test_rise_fall_interpolated(self, edge, phase):
        m = wave(trapezoid(N, 1000, edge, phase), range_v=2.2).measure(0)
        assert m["Rise"] == pytest.approx(0.8*edge*1e-9, abs=0.15e-9)  # Was +1 sample.
        assert m["Fall"] == pytest.approx(0.8*edge*1e-9, abs=0.15e-9)

    @pytest.mark.parametrize("noise", [0.02, 0.05])
    def test_rise_fall_with_noise(self, noise):
        # Was 65 ns and 408 ns: the noise of the base started "transitions".
        rng = np.random.default_rng(1)
        m = wave(trapezoid(N, 1000, 20) + noise*rng.standard_normal(N), range_v=2.6).measure(0)
        assert m["Rise"] == pytest.approx(16e-9, rel=0.1)
        assert m["Fall"] == pytest.approx(16e-9, rel=0.1)
        assert m["Freq"] == pytest.approx(1e6, rel=1e-3)
        assert m["Duty"] == pytest.approx(50.0, abs=0.5)

    @pytest.mark.parametrize("noise", [0.01, 0.03])
    def test_width_duty_of_noisy_sine(self, noise):
        # Was +Width 264 ns / 84 ns: every crossing of the noise around the middle was an edge.
        rng = np.random.default_rng(2)
        m = wave(np.sin(2*np.pi*1e6*T) + noise*rng.standard_normal(N), range_v=2.6).measure(0)
        assert m["+Width"] == pytest.approx(500e-9, rel=0.03)
        assert m["-Width"] == pytest.approx(500e-9, rel=0.03)
        assert m["Duty"] == pytest.approx(50.0, abs=1.5)
        assert m["Freq"] == pytest.approx(1e6, rel=2e-3)

    def test_top_base_without_flat_top(self):
        # Sawtooth: was Vtop 0.016 V, Overshoot 98%, Duty 74%.
        m = wave(((T*1e6) % 1)*2 - 1, range_v=2.6).measure(0)
        assert m["Vtop"] == pytest.approx(1.0, abs=0.02) and m["Vbase"] == pytest.approx(-1.0, abs=0.02)
        assert m["Overshoot"] == pytest.approx(0.0, abs=0.5)
        assert m["Duty"] == pytest.approx(50.0, abs=0.5)
        assert m["Rise"] == pytest.approx(800e-9, rel=0.01)

    def test_top_base_of_pulse_with_overshoot_and_offset(self):
        p = np.full(N, 0.5)
        for k in range(0, N, 1000):
            p[k:k + 20] = 1.5
            p[k:k + 3]  = 1.8
        m = wave(p).measure(0)
        assert m["Vtop"] == pytest.approx(1.5, abs=0.02) and m["Vbase"] == pytest.approx(0.5, abs=0.02)
        assert m["Overshoot"] == pytest.approx(30.0, abs=2.0)
        assert m["Duty"] == pytest.approx(2.0, abs=0.05)

    def test_frequency_with_few_periods(self):
        # 3.3 periods at 30 samples per period: was +0.1% (edges on whole samples).
        t = np.arange(100)/FS
        m = wave(np.sin(2*np.pi*33.3e6*t + 0.7), range_v=2.6).measure(0)
        assert m["Freq"] == pytest.approx(33.3e6, rel=5e-4)

    @pytest.mark.parametrize("f", [1e6, 100.3e6, 300e6, 410e6])
    def test_frequency_of_long_records(self, f):
        # Down to 2.4 samples per period, 100k samples, with noise.
        rng = np.random.default_rng(5)
        t = np.arange(100000)/FS
        w = wave(np.sin(2*np.pi*f*t + 1) + 0.01*rng.standard_normal(len(t)))
        assert w.measure(0)["Freq"] == pytest.approx(f, rel=5e-5)
        assert FrequencyCounter().measure(w).frequency == pytest.approx(f, rel=5e-5)

    def test_single_pulse_has_no_duty(self):
        p = np.zeros(N)
        p[4000:4500] = 1
        m = wave(p).measure(0)
        assert m["+Width"] == pytest.approx(500e-9, rel=1e-3)
        assert m["Freq"] == 0 and m["Period"] == 0 and m["Duty"] == 0  # Was Duty 100%.

    def test_not_measured_is_zero(self):
        m = wave(np.full(N, 0.3)).measure(0)
        for key in ("Freq", "Period", "Rise", "Fall", "+Width", "-Width", "Duty"):
            assert m[key] == 0 and np.isfinite(m[key])
        assert m["Vmean"] == pytest.approx(0.3, abs=0.01)

    def test_helpers(self):
        v = np.array([0, 0, 0.45, 0.55, 0.45, 0.55, 1, 1, 0.5, 0, 0], dtype=float)
        assert schmitt(v, 0.5, 0.1).tolist() == [False]*6 + [True]*3 + [False]*2
        rising, falling = hysteresis_edges(v, 0.5, 0.1)
        assert len(rising) == 1 and len(falling) == 1
        assert falling[0] == pytest.approx(8.0)
        assert top_base(np.array([0.0]*50 + [1.0]*50)) == (1.0, 0.0)

# Peak detect and high resolution waveforms -----------------------------------------------------------

class TestModes:
    def test_peak_mode_noisy_sine(self):
        # 1 kHz + noise, decimation 1000: was Freq 4000.8 Hz, counter 17314 Hz, a line at fs/2.
        rng = np.random.default_rng(0)
        t = np.arange(N*1000)/FS
        v = np.sin(2*np.pi*1e3*t) + 0.05*rng.standard_normal(len(t))
        w = peak_wave(v, FS, 1000)
        volts, rate = w.analysis_view(0)
        assert rate == pytest.approx(1e6) and len(volts) == N
        m = w.measure(0)
        assert m["Freq"] == pytest.approx(1e3, rel=2e-3)
        assert m["Vrms"] == pytest.approx(0.7071, rel=0.01)
        assert m["Vmax"] == pytest.approx(float(v.max()), abs=0.02)  # The true extremes.
        assert m["Vmin"] == pytest.approx(float(v.min()), abs=0.02)
        assert FrequencyCounter().measure(w).frequency == pytest.approx(1e3, rel=2e-3)
        freqs, mag = w.fft(0)
        assert freqs[-1] == pytest.approx(rate/2)
        assert freqs[np.argmax(mag[5:]) + 5] == pytest.approx(1e3, abs=rate/N)
        assert mag[-1] < -50  # No image of the min/max alternation.
        r = measure_spectral(volts, rate)
        assert r.fundamental_hz == pytest.approx(1e3, rel=1e-3)  # 10 periods: no other figure.

    def test_peak_mode_square(self):
        rng = np.random.default_rng(0)
        t = np.arange(N*1000)/FS
        w = peak_wave((np.sin(2*np.pi*1e3*t) > 0)*1.0 + 0.02*rng.standard_normal(len(t)), FS, 1000)
        m = w.measure(0)
        assert m["Freq"] == pytest.approx(1e3, rel=1e-3)  # Was 1894.7 Hz.
        assert m["Duty"] == pytest.approx(50.0, abs=0.5)

    def test_sample_mode_view_is_the_waveform(self):
        w = wave(np.sin(2*np.pi*1e6*T))
        volts, rate = w.analysis_view(0)
        assert rate == FS and np.array_equal(volts, w.voltage(0))

    def test_hires(self):
        res = 2/256/256
        v   = 0.5 + 0.3*np.sin(2*np.pi*10e6*T)
        w   = Waveform(channels={0: ChannelInfo(index=0, range_v=2, resolution=res)},
            raw_data={0: np.round(v/res).astype(np.int16)}, sample_rate=FS, mode="hires")
        m = w.measure(0)
        assert m["Vmax"] == pytest.approx(0.8, abs=1e-4) and m["Vmin"] == pytest.approx(0.2, abs=1e-4)
        assert m["Freq"] == pytest.approx(10e6, rel=1e-6)
        assert not w.clipped(0)

    def test_hires_clipping(self):
        res = 2/256/256
        for v in (np.clip(3*np.sin(2*np.pi*10e6*T), -1, 127/128), np.clip(3*np.sin(2*np.pi*10e6*T), -0.5, 127/128)):
            raw = np.clip(np.round(v/res), -32768, 127*256).astype(np.int16)
            w = Waveform(channels={0: ChannelInfo(index=0, range_v=2, resolution=res)}, raw_data={0: raw},
                sample_rate=FS, mode="hires")
            assert w.clipped(0)  # Was always False for 16-bit codes.

    def test_average_keeps_clipping(self):
        p = AcquisitionProcessor()
        p.mode = "average"
        base = np.sin(2*np.pi*10e6*T)
        out = p.process(wave(3*base))
        assert out.raw_data[0].dtype == np.float64 and out.clipped(0)  # Was False.
        assert out.replace(out.raw_data).clipped(0)
        p.reset()
        rng = np.random.default_rng(0)
        for _ in range(16):
            out = p.process(wave(base + 0.2*rng.standard_normal(N)))
        assert not out.clipped(0)
        assert np.std(out.voltage(0) - base) == pytest.approx(0.2/4, rel=0.1)

# Spectrum -----------------------------------------------------------------------------------------

class TestFFT:
    @pytest.mark.parametrize("window", ["rectangular", "hanning", "blackman"])
    def test_amplitude(self, window):
        # 1 V amplitude on a bin: was -6.03 dB (hanning), -7.54 dB (blackman).
        for n in (1000, 10000, 100000):
            t = np.arange(n)/FS
            freqs, mag = wave(np.sin(2*np.pi*10e6*t), range_v=2.2).fft(0, window=window)
            assert mag.max() == pytest.approx(0.0, abs=0.05)
            assert freqs[np.argmax(mag)] == pytest.approx(10e6)

    def test_dc(self):
        _, mag = wave(np.ones(N), range_v=2.2).fft(0)
        assert mag[0] == pytest.approx(0.0, abs=0.05)

class TestSpectral:
    F0 = 10.05e6  # Not on a bin (100.5 periods).

    def test_harmonic_distortion(self):
        # 1% of 2nd harmonic: was THD 0.8165%, SFDR 99.8 dB, fundamental +1.76 dB.
        v = np.sin(2*np.pi*self.F0*T) + 0.01*np.sin(2*np.pi*2*self.F0*T)
        r = measure_spectral(v, FS)
        assert r.valid
        assert r.thd == pytest.approx(1.0, rel=0.01) and r.thd_db == pytest.approx(-40.0, abs=0.1)
        assert r.sinad == pytest.approx(40.0, abs=0.1)
        assert r.sfdr == pytest.approx(40.0, abs=1.0)
        assert r.fundamental_db == pytest.approx(0.0, abs=0.05)
        assert r.fundamental_hz == pytest.approx(self.F0, rel=1e-5)
        v += 0.01*np.sin(2*np.pi*3*self.F0*T)
        assert measure_spectral(v, FS).thd == pytest.approx(1.4142, rel=0.01)

    def test_aliased_harmonic(self):
        f0 = 300.07e6
        v  = np.sin(2*np.pi*f0*T) + 0.01*np.sin(2*np.pi*2*f0*T)  # 2nd harmonic at 399.86 MHz.
        assert measure_spectral(v, FS).thd == pytest.approx(1.0, rel=0.01)  # Was 0.

    def test_snr(self):
        rng = np.random.default_rng(3)
        v = np.sin(2*np.pi*self.F0*T) + 0.01*rng.standard_normal(N)
        assert measure_spectral(v, FS).snr == pytest.approx(36.99, abs=0.5)

    def test_ideal_8_bit(self):
        # Was SINAD 43.1 dB, ENOB 6.87: the leakage of the window was counted as noise.
        w = wave(1.09*np.sin(2*np.pi*10.07e6*T + 1), range_v=2.2)
        r = measure_spectral(w.voltage(0), FS)
        assert r.sinad == pytest.approx(49.9, abs=0.5)
        assert r.enob == pytest.approx(8.0, abs=0.1)

    def test_dc_offset(self):
        # Was SNR 21.7 dB with 0.1 V of offset, and the "fundamental" at bin 1 with 1 V.
        rng = np.random.default_rng(4)
        v = 0.1 + np.sin(2*np.pi*10.07e6*T + 1) + 0.001*rng.standard_normal(N)
        assert measure_spectral(v, FS).snr == pytest.approx(57.0, abs=0.5)
        r = measure_spectral(1 + 0.1*np.sin(2*np.pi*10.07e6*T + 1), FS)
        assert r.fundamental_hz == pytest.approx(10.07e6, rel=1e-4)
        assert r.fundamental_db == pytest.approx(-20.0, abs=0.05)

    def test_few_periods_is_not_measured(self):
        # 3.3 periods: was THD 58.9%, ENOB 0.47 for an ideal sine.
        for periods in (3.3, 5.5, 10.4):
            w = wave(1.09*np.sin(2*np.pi*periods*FS/N*T + 1), range_v=2.2)
            r = measure_spectral(w.voltage(0), FS)
            assert not r.valid and r.reason and r.thd == 0 and r.enob == 0
        w = wave(1.09*np.sin(2*np.pi*(MIN_PERIODS + 1.3)*FS/N*T + 1), range_v=2.2)
        r = measure_spectral(w.voltage(0), FS)
        assert r.valid and r.enob == pytest.approx(8.0, abs=0.15)
        assert not measure_spectral(np.zeros(N), FS).valid
        assert not measure_spectral(np.zeros(10), FS).valid

# Frequency counter --------------------------------------------------------------------------------

class TestCounter:
    def test_clean(self):
        r = FrequencyCounter().measure(wave(np.sin(2*np.pi*1.003e6*T + 0.3)))
        assert r.frequency == pytest.approx(1.003e6, rel=1e-4)
        assert r.duty_cycle == pytest.approx(50.0, abs=0.5)

    def test_noise(self):
        # 50 mV RMS of noise on 1 V: was up to 1.115 MHz.
        rng = np.random.default_rng(0)
        for k in range(20):
            w = wave(np.sin(2*np.pi*1.003e6*T + k) + 0.05*rng.standard_normal(N))
            r = FrequencyCounter().measure(w)
            assert r.frequency == pytest.approx(1.003e6, rel=2e-3)
            assert r.duty_cycle == pytest.approx(50.0, abs=2.0)

    def test_glitch_does_not_move_the_threshold(self):
        p = np.zeros(N)
        for k in range(0, N, 1000):
            p[k + 100:k + 120] = 1
        p[5500:5503] = 2.0  # Was 1.111 MHz: threshold at (min + max)/2 = top of the pulses.
        r = FrequencyCounter().measure(wave(p, range_v=5))
        assert r.frequency == pytest.approx(1e6, rel=1e-6)
        assert r.duty_cycle == pytest.approx(2.0, abs=0.1)

    def test_no_signal(self):
        assert FrequencyCounter().measure(wave(np.full(N, 0.2))).frequency == 0

# Decoders -----------------------------------------------------------------------------------------

def nrz(bits, spb, t0=0.0, n=None, idle=1):
    """Ideal sampling of a bit stream that starts at t0 (samples), spb samples per bit."""
    total = int(t0 + len(bits)*spb + 3*spb) if n is None else n
    k   = np.floor((np.arange(total) - t0)/spb).astype(int)
    out = np.full(total, idle, float)
    ok  = (k >= 0) & (k < len(bits))
    out[ok] = np.array(bits)[k[ok]]
    return out

def uart_bits(data, gap=0):
    bits = []
    for d in data:
        bits += [0] + [(d >> i) & 1 for i in range(8)] + [1] + [1]*gap
    return bits

MESSAGE = list(b"Hello, UART 0123456789 \x00\xff\x55\xaa")

class TestUART:
    @pytest.mark.parametrize("spb", [10.0, 8.68, 4.34, 4.0, 3.26, 3.0])
    @pytest.mark.parametrize("gap", [0, 2])
    def test_stream(self, spb, gap):
        # Bytes without idle time between them: were lost (0/50), at every sampling ratio.
        rng = np.random.default_rng(0)
        for _ in range(20):
            v = 3.3*nrz(uart_bits(MESSAGE, gap), spb, t0=12*spb + rng.random()*spb,
                n=int(len(MESSAGE)*(10 + gap)*spb + 60*spb))
            frames = decode_uart(v, 1e6, 1e6/spb)
            assert [f.byte_value for f in frames] == MESSAGE
            assert all(f.framing_ok for f in frames)

    def test_capture_starting_inside_a_byte(self):
        # Without idle time: the alignment without framing error is the right one (was garbage).
        bits = uart_bits(MESSAGE)
        for cut in (35, 52, 78):
            v = 3.3*nrz(bits, 10, t0=-float(cut), n=len(bits)*10 - cut + 40)
            frames = decode_uart(v, 1e6, 1e5)
            assert [f.byte_value for f in frames] == MESSAGE[1:]

    def test_frame_cut_by_the_end(self):
        v = 3.3*nrz(uart_bits(list(b"AB"), gap=3), 10, t0=120, n=120 + 130 + 60)
        assert [f.byte_value for f in decode_uart(v, 1e6, 1e5)] == [0x41]
        v = 3.3*nrz(uart_bits(list(b"AB"), gap=3), 10, t0=120, n=120 + 130 + 96)
        frames = decode_uart(v, 1e6, 1e5)
        assert [f.byte_value for f in frames] == [0x41, 0x42]
        assert [f.timestamp for f in frames] == pytest.approx([120e-6, 250e-6])

    def test_auto_baud(self):
        for spb, baud in ((8.68, 115200), (4.34, 230400), (3.2552, 921600), (2.17, 460800)):
            v = 3.3*nrz(uart_bits(MESSAGE, gap=1), spb, t0=20.3)
            assert auto_detect_baud(v, baud*spb) == baud  # 921600 at 3 MSa/s was 1000000.

    def test_auto_baud_with_noise(self):
        rng = np.random.default_rng(0)
        v = 3.3*nrz(uart_bits(MESSAGE, gap=1), 86.8, t0=20.3)
        v += 0.5*rng.standard_normal(len(v))
        assert auto_detect_baud(v, 10e6) == 115200  # Was 3000000 (shortest glitch).
        assert [f.byte_value for f in decode_uart(v, 10e6, 115200)] == MESSAGE

def spi_lines(mosi, miso, spb, t0, cpol=0, cpha=0, lead=2):
    clk, mo, mi, cs = [cpol]*lead, [0]*lead, [0]*lead, [1] + [0]*(lead - 1)
    for a_byte, b_byte in zip(mosi, miso):
        for i in range(7, -1, -1):
            a, b = (a_byte >> i) & 1, (b_byte >> i) & 1
            clk += [cpol, 1 - cpol] if cpha == 0 else [1 - cpol, cpol]
            mo  += [a, a]
            mi  += [b, b]
            cs  += [0, 0]
    clk += [cpol]*lead
    mo  += [0]*lead
    mi  += [0]*lead
    cs  += [0] + [1]*(lead - 1)
    return [3.3*nrz(x, spb/2, t0, idle=idle) for x, idle in ((clk, cpol), (mo, 0), (mi, 0), (cs, 1))]

class TestSPI:
    MOSI = [0xA5, 0x3C, 0x00, 0xFF, 0x81]
    MISO = [0x12, 0x34, 0x56, 0x78, 0x9A]

    @pytest.mark.parametrize("spb", [20, 6, 4, 3.3])
    def test_modes(self, spb):
        rng = np.random.default_rng(0)
        for cpol, cpha in ((0, 0), (0, 1), (1, 0), (1, 1)):
            for _ in range(10):
                clk, mosi, miso, cs = spi_lines(self.MOSI, self.MISO, spb, 10 + rng.random()*spb, cpol, cpha)
                tr = decode_spi(clk, mosi, miso, cs, sample_rate=1e6, cpol=cpol, cpha=cpha)
                assert len(tr) == 1 and tr[0].mosi_data == self.MOSI and tr[0].miso_data == self.MISO

    def test_capture_starting_inside_a_transaction(self):
        # CS already low: was 0x94 0xF0 0x03 0xFE (shifted bits) given as a transaction.
        clk, mosi, miso, cs = spi_lines(self.MOSI, self.MISO, 20, 10.0)
        both = [np.concatenate((x[75:], x)) for x in (clk, mosi, miso, cs)]
        tr = decode_spi(*both, sample_rate=1e6)
        assert len(tr) == 1 and tr[0].mosi_data == self.MOSI

    def test_lines_with_different_levels(self):
        # 1.2 V data with a 3.3 V clock: was all 0x00 (one threshold for all the lines).
        clk, mosi, miso, cs = spi_lines(self.MOSI, self.MISO, 20, 10.0)
        tr = decode_spi(clk, mosi*1.2/3.3, miso*1.8/3.3, cs, sample_rate=1e6)
        assert tr[0].mosi_data == self.MOSI and tr[0].miso_data == self.MISO
        tr = decode_spi(clk, np.full(len(clk), 3.3), None, cs, sample_rate=1e6)  # Line that stays high.
        assert tr[0].mosi_data == [0xFF]*5

def can_crc15(bits):
    crc = 0
    for b in bits:
        feedback = b ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if feedback:
            crc ^= 0x4599
    return [(crc >> i) & 1 for i in range(14, -1, -1)]

def can_frame(ident, data, extended=False, bad_crc=False):
    """Bits of a CAN frame (ISO 11898: stuffed from SOF to CRC), with EOF and interframe space."""
    b = [0]
    if extended:
        b += [(ident >> i) & 1 for i in range(28, 17, -1)] + [1, 1] + [(ident >> i) & 1 for i in range(17, -1, -1)] + [0, 0, 0]
    else:
        b += [(ident >> i) & 1 for i in range(10, -1, -1)] + [0, 0, 0]
    b += [(len(data) >> i) & 1 for i in range(3, -1, -1)]
    for d in data:
        b += [(d >> i) & 1 for i in range(7, -1, -1)]
    crc = can_crc15(b)
    if bad_crc:
        crc[7] ^= 1
    b += crc
    out, run, last = [], 0, None
    for x in b:
        out.append(x)
        run, last = (run + 1, last) if x == last else (1, x)
        if run == 5:
            out.append(1 - x)
            run, last = 1, 1 - x
    return out + [1, 0, 1] + [1]*7 + [1]*3

def can_volts(frames, spb, t0=30.3):
    return 1.5 + nrz([b for f in frames for b in f], spb, t0=t0)

class TestCAN:
    @pytest.mark.parametrize("spb", [10, 4, 3.3])
    def test_frames_with_stuff_bits(self, spb):
        # Stuff bits were never removed: ID 0x123 [11 22 33] gave [88 91 19], ID 0 gave 0x041.
        for ident, data in ((0x123, [0x11, 0x22, 0x33]), (0x000, [0x00]), (0x7FF, [0xFF, 0xFF]), (0x555, [0xAA, 0x55]),
            (0x2AA, [])):
            frames = decode_can(can_volts([can_frame(ident, data)], spb), 1e6, 1e6/spb)
            assert len(frames) == 1
            f = frames[0]
            assert (f.arbitration_id, f.data, f.dlc, f.is_extended, f.crc_ok) == (ident, data, len(data), False, True)
            assert f.timestamp == pytest.approx(30.3e-6, abs=1e-6)

    def test_random_frames(self):
        rng = np.random.default_rng(1)
        for _ in range(200):
            extended = bool(rng.integers(2))
            ident = int(rng.integers(1 << 29 if extended else 1 << 11))
            data  = [int(x) for x in rng.integers(0, 256, rng.integers(0, 9))]
            spb   = float(rng.choice([3.3, 4, 5.7, 10]))
            v = can_volts([can_frame(ident, data, extended), can_frame(0x2AA, [1, 2])], spb, t0=20 + rng.random()*spb)
            frames = decode_can(v, 1e6, 1e6/spb)
            assert len(frames) == 2  # Only the first frame of a capture was decoded.
            f = frames[0]
            assert (f.arbitration_id, f.data, f.is_extended, f.crc_ok) == (ident, data, extended, True)
            assert frames[1].arbitration_id == 0x2AA and frames[1].data == [1, 2] and frames[1].crc_ok

    def test_crc_error(self):
        bad = can_frame(0x123, [0x12, 0x34, 0x56], bad_crc=True)
        frames = decode_can(can_volts([bad], 10, t0=100.3), 1e6, 1e5)
        assert len(frames) == 1 and not frames[0].crc_ok and frames[0].arbitration_id == 0x123
        # Less than 6 recessive bits before the first edge of the capture: it can be the middle of
        # a frame, what is decoded from it is only kept when its CRC is right.
        assert decode_can(can_volts([bad], 10, t0=30.3), 1e6, 1e5) == []

    def test_capture_starting_inside_a_frame(self):
        # Was one garbage frame (ID 0x089, 8 bytes), the complete frame after it lost.
        v = can_volts([can_frame(0x123, [0x11, 0x22]), can_frame(0x456, [0x22])], 10)[200:]
        frames = decode_can(v, 1e6, 1e5)
        assert [(f.arbitration_id, f.data) for f in frames] == [(0x456, [0x22])]

    def test_frame_cut_by_the_end(self):
        # Was returned with zeros for the missing bytes.
        v = can_volts([can_frame(0x123, [0x11, 0x22, 0x33, 0x44])], 10)[:430]
        assert decode_can(v, 1e6, 1e5) == []

    @pytest.mark.parametrize("spb", [9.8, 10.1, 10.2])
    def test_baud_rate_error(self, spb):
        # 1% of error on the bit time: the data was wrong from the 4th byte (no synchronization).
        data = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]
        frames = decode_can(can_volts([can_frame(0x123, data)], spb), 1e6, 1e5)
        assert len(frames) == 1 and frames[0].data == data and frames[0].crc_ok

class TestPWM:
    def test_slow_edges_with_noise(self):
        # 500 Hz, edges of 200 samples, 1% of noise: was 23 cycles, f = 177975 Hz.
        rng = np.random.default_rng(0)
        n, period = 20000, 2000
        t = np.arange(n)
        x = np.clip(((period/2 - np.abs((t % period) - period/2)) - 300)/200, 0, 1)  # High 60% of the time.
        pulses = decode_pwm(3.3*x + 0.03*rng.standard_normal(n), 1e6)
        assert len(pulses) == 9
        freq, duty = pwm_summary(pulses)
        assert freq == pytest.approx(500.0, rel=1e-3) and duty == pytest.approx(60.0, abs=0.3)
        assert "f=500Hz" in format_pwm(pulses)

    @pytest.mark.parametrize("period", [100, 10.5, 3.5])
    def test_frequency_of_the_summary(self, period):
        # Mean of the frequencies of the cycles: was +0.24% (10.5 samples), +2.1% (3.5 samples).
        x = ((np.arange(4000) + 0.3) % period) < period/2
        pulses = decode_pwm(3.3*x, 1e6)
        freq, _ = pwm_summary(pulses)
        assert freq == pytest.approx(1e6/period, rel=5e-4)

# Autosetup ----------------------------------------------------------------------------------------

class TestAutosetup:
    def test_mains_frequency(self):
        # 50 Hz, 2 Vpp: was 300 Hz, 1 ms/div, trigger at -0.45 V (10 ms of signal seen).
        scope = open_device("demo", signal_configs={0: {"type": "sine", "freq": 50.0, "amp": 0.5, "offset": 0.0}})
        r = scope.autosetup([0])
        scope.close()
        assert r.dominant_freq_hz == pytest.approx(50.0, rel=0.02)
        assert TIME_DIV_STEPS[r.timebase_index][0] == "10 ms"
        assert r.trigger_level_v == pytest.approx(0.0, abs=0.05)
        assert r.vdiv_v[0] == pytest.approx(0.5)

    @pytest.mark.parametrize("freq,timebase", [(1e3, "500 us"), (10e6, "50 ns")])
    def test_other_frequencies_unchanged(self, freq, timebase):
        scope = open_device("demo", signal_configs={0: {"type": "sine", "freq": freq, "amp": 0.5, "offset": 0.0}})
        r = scope.autosetup([0])
        scope.close()
        assert r.dominant_freq_hz == pytest.approx(freq, rel=1e-3)
        assert TIME_DIV_STEPS[r.timebase_index][0] == timebase

# GUI logic (Dear PyGui replaced by a mock: no display needed) ------------------------------------------

@pytest.fixture
def dpg(monkeypatch):
    values = {}
    fake = mock.MagicMock()
    fake.set_value.side_effect = values.__setitem__
    fake.values = values
    import scopetools.gui.fft_plot as fft_plot, scopetools.gui.measurements as measurements
    import scopetools.gui.decode_panel as decode_panel, scopetools.gui.spectral_panel as spectral_panel
    import scopetools.gui.counter_panel as counter_panel
    for module in (fft_plot, measurements, decode_panel, spectral_panel, counter_panel):
        monkeypatch.setattr(module, "dpg", fake)
    return fake

def fft_view():
    from scopetools.gui.fft_plot import FFTPlot
    p = FFTPlot({i: (255, 255, 255, 255) for i in range(4)})
    p.series_tags = {i: f"series{i}" for i in range(4)}
    p.span_mode = "fixed"
    return p

def sine(f, rate=FS, n=N, amp=1.0):
    t = np.arange(n)/rate
    return wave(amp*np.sin(2*np.pi*f*t + 0.3), fs=rate)

class TestFFTPlot:
    @pytest.mark.parametrize("n", [10000, 100000])
    def test_displayed_peak(self, dpg, n):
        # Line on an odd bin: the plot showed -12 dB (one bin out of `stride`), the marker -6 dB.
        p = fft_view()
        f = 10e6 + FS/n
        p.update(sine(f, n=n))
        x, y = dpg.values["series0"]
        assert len(x) <= 2600
        assert max(y) == pytest.approx(0.0, abs=0.1)
        assert x[int(np.argmax(y))]*1e6 == pytest.approx(f, abs=FS/n/2)
        assert p._smooth_peaks[0][0] == pytest.approx(f) and p._smooth_peaks[0][1] == pytest.approx(0.0, abs=0.1)

    @pytest.mark.parametrize("mode", ["none", "rms", "peak_hold"])
    def test_sample_rate_change_restarts_the_averages(self, dpg, mode):
        # 1 GSa/s -> 500 MSa/s, same number of points: a line stayed at 5 MHz (for ever in peak hold).
        p = fft_view()
        p.avg_mode = mode
        for _ in range(20):
            p.update(sine(10e6))
        p.update(sine(10e6, rate=5e8))
        x, y = (np.array(a) for a in dpg.values["series0"])
        assert x[int(np.argmax(y))] == pytest.approx(10.0, abs=0.06)
        assert y[np.abs(x - 5.0) < 1.0].max() < -40

    def test_marker_follows_the_signal(self, dpg):
        # 10 -> 12 MHz: the marker read 10 MHz for 10 captures, then 10.555, 11.113... MHz.
        p = fft_view()
        for _ in range(20):
            p.update(sine(10e6))
        for k in range(1, 20):
            p.update(sine(12e6))
            freqs = [f for f, m in p._smooth_peaks if m > -20]
            assert all(min(abs(f - 10e6), abs(f - 12e6)) < 1 for f in freqs)  # Only frequencies of the spectrum.
            if k > 16:  # Depth of the trace average: the old line is gone.
                assert p._smooth_peaks[0][0] == pytest.approx(12e6)

    def test_steady_averages(self, dpg):
        rng = np.random.default_rng(0)
        for mode in ("none", "rms", "peak_hold"):
            p = fft_view()
            p.avg_mode = mode
            for k in range(30):
                p.update(wave(np.sin(2*np.pi*10e6*T + k) + 0.05*rng.standard_normal(N)))
            assert max(dpg.values["series0"][1]) == pytest.approx(0.0, abs=0.1)

class TestPanels:
    def test_statistics_skip_missing_measurements(self, dpg):
        # 5 captures at 1 MHz, 5 without a period: was Mean 500.00k, Min "---", StdDev 500.00k, 10.
        from scopetools.gui.measurements import MeasurementsPanel
        panel = MeasurementsPanel({0: (1, 1, 1, 1)})
        for k in range(10):
            panel.update(wave(np.sin(2*np.pi*(1e6 if k % 2 == 0 else 0.9e5)*T)))
        row = panel.displayed.index("Freq")
        cells = [dpg.values[f"meas_cell_{row}_{c}"] for c in range(7)]
        assert cells == ["Freq", "---", "1000.00k", "1000.00k", "1000.00k", "0.0", "5"]

    def test_format(self):
        from scopetools.gui.measurements import _fmt
        assert _fmt("Vmean", 0.0) == "0.0mV"  # Was "---".
        assert _fmt("Freq", 0) == "---" and _fmt("Duty", 0.0) == "---" and _fmt("Rise", 0) == "---"
        assert _fmt("Freq", float("nan")) == "---" and _fmt("Vpp", None) == "---" and _fmt("Vpp", float("inf")) == "---"
        assert _fmt("Freq", 0.0, statistic=True) == "0.0" and _fmt("Freq", None, statistic=True) == "---"
        assert _fmt("Freq", 1.5e6) == "1.50M" and _fmt("Rise", 16e-9) == "16.0ns" and _fmt("Vpp", 1.25) == "1.250V"

    def test_decode_annotations_on_the_time_axis(self, dpg):
        # The plot is in time from the trigger: the labels were in time from the first sample.
        from scopetools.gui.decode_panel import DecodePanel
        panel = DecodePanel()
        panel.protocol, panel.baud = "UART", 100000
        w = wave(3.3*nrz(uart_bits(list(b"AB"), gap=3), 10, t0=120, n=500), fs=1e6, range_v=8)
        assert [a[0] for a in panel.decode(w)] == pytest.approx([120.0, 250.0])
        notes = panel.decode(w, t0=250e-6)
        assert [a[0] for a in notes] == pytest.approx([-130.0, 0.0])
        assert notes[0][2].startswith("0x41")
        panel.protocol = "PWM"
        w = wave(3.3*(((np.arange(4000) + 0.5) % 100) < 25), fs=1e6, range_v=8)
        notes = panel.decode(w, t0=1e-3)
        assert notes[0][0] == pytest.approx(100 - 0.5 - 0.5 - 1000, abs=0.6)
        assert dpg.values["decode_detail"] == "f=10000Hz duty=25.0%"
        panel.protocol = "Off"
        assert panel.decode(w, t0=1e-3) == []

    def test_spectral_panel_without_result(self, dpg):
        from scopetools.gui.spectral_panel import SpectralPanel
        panel = SpectralPanel({})
        panel.enabled = True
        panel.update(wave(np.sin(2*np.pi*3.3e5*T)))  # 3.3 periods.
        assert dpg.values["spectral_thd"].endswith("---") and dpg.values["spectral_enob"].endswith("---")
        panel.update(wave(1.9*np.sin(2*np.pi*10.07e6*T)))
        assert float(dpg.values["spectral_enob"].split()[1]) == pytest.approx(7.9, abs=0.15)
        assert "10.07MHz" in dpg.values["spectral_fund"]

    def test_counter_panel(self, dpg):
        from scopetools.gui.counter_panel import CounterPanel
        panel = CounterPanel()
        panel.update(wave(np.sin(2*np.pi*10e6*T)))
        assert dpg.values["cnt_freq"] == "10.000000 MHz"
        panel.update(wave(np.full(N, 0.1)))
        assert dpg.values["cnt_freq"] == "--- Hz" and dpg.values["cnt_detail"] == ""
