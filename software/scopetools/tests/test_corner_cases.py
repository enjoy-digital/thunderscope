#!/usr/bin/env python3

# Corner case tests: edge conditions, boundary values, empty inputs,
# extreme parameters, and degenerate scenarios for all features.

import os
import numpy as np
import pytest
from scopetools.core.waveform import Waveform, ChannelInfo


def _wf(freq=1e3, amp=0.8, n=10000, sr=100e3, noise=0.0, channels=None, offset=0.0):
    if channels is None:
        channels = [0]
    raw_data = {}
    ch_infos = {}
    for ch in channels:
        t = np.arange(n) / sr
        sig = amp * np.sin(2 * np.pi * freq * t) + offset + noise * np.random.randn(n)
        raw = np.clip(np.round(sig * 127), -128, 127).astype(np.int8)
        raw_data[ch] = raw
        ch_infos[ch] = ChannelInfo(index=ch, resolution=1.0 / 127)
    return Waveform(channels=ch_infos, raw_data=raw_data, sample_rate=sr)


# ==== Waveform corner cases ====

class TestWaveformCorner:
    def test_single_sample(self):
        raw = np.array([0], dtype=np.int8)
        wf = Waveform(channels={0: ChannelInfo(index=0)}, raw_data={0: raw}, sample_rate=1e6)
        assert wf.n_samples == 1
        assert wf.duration == pytest.approx(1e-6)
        v = wf.voltage(0)
        assert len(v) == 1

    def test_all_zeros(self):
        raw = np.full(1000, -128, dtype=np.int8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=1e6)
        v = wf.voltage(0)
        assert v.max() == pytest.approx(-128 / 127, abs=0.01)
        assert wf.clipped(0)

    def test_all_255(self):
        raw = np.full(1000, 127, dtype=np.int8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=1e6)
        v = wf.voltage(0)
        assert v.min() == pytest.approx(127 / 127, abs=0.01)

    def test_dc_signal(self):
        raw = np.zeros(1000, dtype=np.int8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=1e6)
        v = wf.voltage(0)
        assert np.std(v) == 0.0

    def test_very_high_sample_rate(self):
        wf = _wf(sr=100e9, n=100)
        assert wf.duration == pytest.approx(1e-9, rel=0.01)

    def test_very_low_sample_rate(self):
        wf = _wf(sr=1.0, n=100)
        assert wf.duration == pytest.approx(100.0)

    def test_voltage_with_offset(self):
        ci = ChannelInfo(index=0, resolution=0.01, offset_v=2.5)
        raw = np.zeros(10, dtype=np.int8)
        wf = Waveform(channels={0: ci}, raw_data={0: raw}, sample_rate=1e6)
        assert wf.voltage(0)[0] == pytest.approx(2.5)

    def test_fft_dc_signal(self):
        raw = np.full(1024, 72, dtype=np.int8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=1e6)
        freqs, mag = wf.fft(0, window="rectangular")  # No windowing for DC.
        # DC should be the strongest component.
        assert mag[0] > mag[len(mag) // 2]

    def test_fft_nyquist(self):
        """Signal at Nyquist frequency."""
        sr = 1e6
        n = 1000
        t = np.arange(n) / sr
        sig = np.sin(2 * np.pi * (sr / 2 - 100) * t)  # Just below Nyquist.
        raw = np.clip(np.round(sig * 60), -128, 127).astype(np.int8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=sr)
        freqs, mag = wf.fft(0)
        assert freqs[-1] == pytest.approx(sr / 2)

    def test_math_same_channel(self):
        wf = _wf(channels=[0])
        result = wf.math("a-b", 0, 0)
        assert np.allclose(result, 0, atol=1e-10)

    def test_measure_dc_signal(self):
        raw = np.full(1000, 72, dtype=np.int8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=1e6)
        m = wf.measure(0)
        assert m["Vpp"] == 0
        assert m["Freq"] == 0
        assert m["Duty"] == 0

    def test_measure_very_short(self):
        raw = np.array([-28, 72], dtype=np.int8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=1e6)
        m = wf.measure(0)
        assert isinstance(m, dict)


# ==== Signal Generator corner cases ====

class TestSignalGenCorner:
    def test_zero_frequency(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "sine", "freq": 0, "amp": 0.8, "offset": 0, "noise": 0}})
        data = sg.generate(0, 1000, 1e6)
        # freq=0 sine → constant 0 → raw all 0.
        assert np.std(data.astype(float)) < 2

    def test_very_high_frequency(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "sine", "freq": 1e9, "amp": 0.5, "offset": 0, "noise": 0}})
        data = sg.generate(0, 1000, 2e9)
        assert len(data) == 1000

    def test_zero_amplitude(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "sine", "freq": 1e3, "amp": 0, "offset": 0, "noise": 0}})
        data = sg.generate(0, 1000, 1e6)
        assert np.all(data == 0)

    def test_full_amplitude(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "sine", "freq": 1e3, "amp": 1.0, "offset": 0, "noise": 0}})
        data = sg.generate(0, 10000, 100e3)
        assert data.max() == 127
        assert data.min() == -127

    def test_clipping_with_offset(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "sine", "freq": 1e3, "amp": 0.8, "offset": 0.5, "noise": 0}})
        data = sg.generate(0, 10000, 100e3)
        assert data.max() == 127  # Should clip.

    def test_noise_only(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "noise", "freq": 0, "amp": 0.5, "offset": 0, "noise": 0}})
        data = sg.generate(0, 10000, 1e6)
        assert np.std(data.astype(float)) > 10

    def test_consecutive_captures_continuous(self):
        """Phase should be continuous across multiple captures."""
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "sine", "freq": 1e3, "amp": 0.8, "offset": 0, "noise": 0}})
        d1 = sg.generate(0, 1000, 100e3)
        d2 = sg.generate(0, 1000, 100e3)
        # Last sample of d1 should be close to first sample of d2 (continuous).
        assert abs(int(d1[-1]) - int(d2[0])) < 10

    def test_multitone_default_frequencies(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "multitone", "freq": 1e3, "amp": 0.5, "offset": 0, "noise": 0}})
        data = sg.generate(0, 10000, 100e3)
        pp = int(data.max()) - int(data.min())
        assert pp > 50



# ==== Acquisition corner cases ====

class TestAcquisitionCorner:
    def test_average_single_capture(self):
        from scopetools.core.acquisition import AcquisitionProcessor
        proc = AcquisitionProcessor()
        proc.mode = "average"
        proc.average_count = 16
        result = proc.process(_wf())
        assert result.n_samples > 0

    def test_peak_detect_identical_signals(self):
        from scopetools.core.acquisition import AcquisitionProcessor
        proc = AcquisitionProcessor()
        proc.mode = "peak"
        wf = _wf(noise=0)
        proc.process(wf)
        result = proc.process(wf)
        np.testing.assert_array_equal(result.raw_data[0], wf.raw_data[0])

    def test_different_length_resets(self):
        from scopetools.core.acquisition import AcquisitionProcessor
        proc = AcquisitionProcessor()
        proc.mode = "average"
        proc.process(_wf(n=1000))
        result = proc.process(_wf(n=2000))
        assert result.n_samples == 2000



# ==== Audio measurements corner cases ====

class TestAudioCorner:
    def test_dc_signal(self):
        from scopetools.core.audio_measurements import measure_spectral
        v = np.full(10000, 1.0)
        result = measure_spectral(v, 100e3)
        # DC signal: no meaningful fundamental.
        assert isinstance(result.thd, float)

    def test_very_short_signal(self):
        from scopetools.core.audio_measurements import measure_spectral
        v = np.array([0.0, 1.0])
        result = measure_spectral(v, 1e6)
        # Should return defaults without crashing.
        assert result.fundamental_hz == 0

    def test_pure_sine_low_thd(self):
        from scopetools.core.audio_measurements import measure_spectral
        sr = 100e3
        t = np.arange(100000) / sr
        v = np.sin(2 * np.pi * 1e3 * t)
        result = measure_spectral(v, sr)
        assert result.thd < 1.0  # Pure sine: THD should be < 1%.





# ==== Export corner cases ====

class TestExportCorner:
    def test_single_sample_csv(self, tmp_path):
        from scopetools.export.csv_export import export_csv
        raw = np.array([0], dtype=np.int8)
        wf = Waveform(channels={0: ChannelInfo(index=0)}, raw_data={0: raw}, sample_rate=1e6)
        path = str(tmp_path / "single.csv")
        export_csv(wf, path)
        assert os.path.exists(path)

    def test_single_channel_wav(self, tmp_path):
        import wave
        from scopetools.export.wav_export import export_wav
        raw = np.array([-128, -64, 0, 64, 127], dtype=np.int8)
        wf = Waveform(channels={0: ChannelInfo(index=0)}, raw_data={0: raw}, sample_rate=44100)
        path = str(tmp_path / "mono.wav")
        export_wav(wf, path)
        with wave.open(path) as w:
            assert w.getnchannels() == 1
            assert w.getnframes() == 5

    def test_npz_roundtrip_single_channel(self, tmp_path):
        from scopetools.export import export, load
        raw = np.arange(100, dtype=np.int8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=0.05)},
                       raw_data={0: raw}, sample_rate=44100)
        path = str(tmp_path / "rt.npz")
        export(wf, path)
        loaded = load(path)
        np.testing.assert_array_equal(loaded.raw_data[0], raw)

    def test_vcd_no_changes(self, tmp_path):
        """VCD with constant signal should have minimal output."""
        from scopetools.export.vcd_export import export_vcd
        raw = np.zeros(100, dtype=np.int8)
        wf = Waveform(channels={0: ChannelInfo(index=0)}, raw_data={0: raw}, sample_rate=1e6)
        path = str(tmp_path / "const.vcd")
        export_vcd(wf, path)
        with open(path) as f:
            content = f.read()
        # Constant signal: only initial value, no changes.
        assert content.count("#") <= 2  # Only #0 and maybe one more.


# ==== Decode corner cases ====

class TestDecodeCorner:
    def test_uart_single_byte(self):
        from scopetools.decode.uart import decode_uart
        from tests.test_decode import _make_uart_signal
        v = _make_uart_signal("X")
        frames = decode_uart(v, 10e6, 115200)
        assert len(frames) == 1
        assert frames[0].byte_value == ord('X')

    def test_uart_all_zeros(self):
        from scopetools.decode.uart import decode_uart
        from tests.test_decode import _make_uart_signal
        v = _make_uart_signal("\x00")
        frames = decode_uart(v, 10e6, 115200)
        assert len(frames) == 1
        assert frames[0].byte_value == 0

    def test_uart_all_ones(self):
        from scopetools.decode.uart import decode_uart
        from tests.test_decode import _make_uart_signal
        v = _make_uart_signal("\xFF")
        frames = decode_uart(v, 10e6, 115200)
        assert len(frames) == 1
        assert frames[0].byte_value == 0xFF

    def test_uart_format_both(self):
        from scopetools.decode.uart import decode_uart, format_decoded
        from tests.test_decode import _make_uart_signal
        v = _make_uart_signal("AB")
        frames = decode_uart(v, 10e6, 115200)
        result = format_decoded(frames, mode="both")
        assert "41" in result  # Hex for 'A'.
        assert "|AB|" in result

    def test_spi_no_data(self):
        from scopetools.decode.spi import decode_spi
        # CLK active but no MOSI transitions.
        n = 1000
        clk = np.zeros(n)
        mosi = np.zeros(n)
        transactions = decode_spi(clk, mosi, sample_rate=10e6)
        assert len(transactions) == 0

    def test_auto_baud_no_edges(self):
        from scopetools.decode.uart import auto_detect_baud
        v = np.full(10000, 3.3)  # Constant high.
        baud = auto_detect_baud(v, 10e6)
        assert baud == 0


# ==== Presets corner cases ====

class TestPresetsCorner:
    def test_load_nonexistent(self):
        from scopetools.core.presets import load_session, DEFAULT_SESSION
        result = load_session("/nonexistent/path.json")
        assert result == DEFAULT_SESSION

    def test_list_presets_empty_dir(self, tmp_path):
        from scopetools.core.presets import list_presets
        import scopetools.core.presets as p
        old_dir = p.PRESETS_DIR
        p.PRESETS_DIR = str(tmp_path / "empty_presets")
        os.makedirs(p.PRESETS_DIR, exist_ok=True)
        result = list_presets()
        p.PRESETS_DIR = old_dir
        assert result == []
