#!/usr/bin/env python3

# Long-running features: measurement trend/histogram, waveform history, data logger, power analysis.
# Core functions against signals with a known answer, then the views/panels in a bare Dear PyGui
# context (needs a display: skipped otherwise).

import os
import csv
import json
import datetime

import numpy as np
import pytest

from scopetools.core.waveform import Waveform, ChannelInfo
from scopetools.core.device import open_device, TriggerConfig
from scopetools.core.trending import (UNITS, RunningStats, Trend, MeasurementTrend, auto_histogram,
    measurement_value, format_value)
from scopetools.core.recorder import WaveformHistory, load_history, frame_nbytes
from scopetools.core.data_logger import DataLogger, column_name
from scopetools.core.power_analysis import analyze_power, analyze_waveform, find_periods, instantaneous_power
from scopetools.export.numpy_export import export_numpy

# Helpers ------------------------------------------------------------------------------------------

FS = 1e9

def sine_wave(freq=1e6, amplitude=1.0, n=10000, channels=(0,), phase=0.0, offset=0.0, **kwargs):
    t = np.arange(n)/FS
    return Waveform.from_volts({ch: offset + amplitude*np.sin(2*np.pi*freq*t + phase) for ch in channels},
        sample_rate=FS, range_v=4.0, **kwargs)


def hires_wave(freq=1e6, amplitude=1.0, n=10000):
    """High-resolution waveform: int16 codes, 1/256 of the 8-bit step."""
    res = 4.0/65536
    v   = amplitude*np.sin(2*np.pi*freq*np.arange(n)/FS)
    return Waveform(channels={0: ChannelInfo(index=0, range_v=4.0, resolution=res)},
        raw_data={0: np.round(v/res).astype(np.int16)}, sample_rate=FS, mode="hires", trigger_index=5000, trigger_fraction=0.25)


def assert_same_waveform(a, b):
    assert a.channel_list == b.channel_list
    for ch in a.channel_list:
        assert a.raw_data[ch].dtype == b.raw_data[ch].dtype
        assert np.array_equal(a.raw_data[ch], b.raw_data[ch])
        assert a.channels[ch] == b.channels[ch]
    assert a.sample_rate == b.sample_rate
    assert a.trigger_index == b.trigger_index and a.trigger_fraction == b.trigger_fraction
    assert a.trigger_time == b.trigger_time
    assert a.mode == b.mode and a.timestamp == b.timestamp

# Trending -----------------------------------------------------------------------------------------

def test_units_cover_measurements():
    assert set(UNITS) == set(sine_wave().measure(0))


def test_running_stats_match_numpy():
    rng    = np.random.default_rng(1)
    # A 10MHz frequency with 1Hz of noise: the case where a naive sum of squares loses the sigma.
    values = 10e6 + rng.normal(0, 1.0, 20000)
    stats  = RunningStats()
    for v in values:
        stats.add(float(v))
    assert stats.count == len(values)
    assert stats.mean == pytest.approx(values.mean(), rel=1e-12)
    assert stats.sigma == pytest.approx(values.std(ddof=1), rel=1e-6)
    assert (stats.min, stats.max, stats.last) == (values.min(), values.max(), values[-1])
    stats.reset()
    assert stats.count == 0 and stats.sigma == 0.0


def test_trend_ring_is_bounded_and_ordered():
    trend  = Trend(capacity=100)
    nbytes = trend.nbytes
    assert nbytes == 1600
    for i in range(250):
        trend.add(1000.0 + i, float(i))
    assert trend.add(0.0, float("nan")) is False and trend.add(0.0, None) is False
    t, v = trend.data()
    assert len(trend) == 100 and trend.nbytes == nbytes
    assert np.array_equal(v, np.arange(150, 250)) and np.array_equal(t, 1000.0 + np.arange(150, 250))
    s = trend.stats   # Statistics of all the points, also the ones that left the ring.
    assert (s.count, s.min, s.max, s.last, s.invalid) == (250, 0.0, 249.0, 249.0, 2)
    assert s.mean == pytest.approx(124.5) and s.sigma == pytest.approx(np.std(np.arange(250), ddof=1))
    trend.reset()
    assert len(trend) == 0 and trend.stats.count == 0 and trend.stats.invalid == 0 and len(trend.data()[0]) == 0


def test_trend_decimation_keeps_outliers():
    trend  = Trend(capacity=50000)
    values = np.sin(np.arange(60000)/500.0)
    values[41234] = 25.0
    values[30001] = -25.0
    for i, v in enumerate(values):
        trend.add(i*0.01, float(v))
    t, v = trend.decimated(2000)
    assert 1000 <= len(v) <= 2100
    assert v.max() == 25.0 and v.min() == -25.0
    assert np.all(np.diff(t) > 0)
    assert t[0] == pytest.approx(100.0) and t[-1] == pytest.approx(599.99)
    t, v = Trend(capacity=10).decimated()
    assert len(t) == 0 and len(v) == 0


def test_auto_histogram():
    # Constant: one bin with everything.
    edges, counts = auto_histogram(np.full(100, 3.3))
    assert list(counts) == [100] and edges[0] < 3.3 < edges[1]
    # Empty.
    edges, counts = auto_histogram([])
    assert counts.sum() == 0 and len(edges) == len(counts) + 1
    # Quantized (ADC steps): one bin per step centered on the values, no empty bin in between.
    step   = 4.0/256
    rng    = np.random.default_rng(2)
    values = step*rng.integers(60, 65, 5000)
    edges, counts = auto_histogram(values)
    assert len(counts) == 5 and counts.sum() == 5000 and np.all(counts > 0)
    assert np.allclose((edges[:-1] + edges[1:])/2, step*np.arange(60, 65))
    # Continuous: Freedman-Diaconis, bounded, centered on the mean.
    values = rng.normal(10.0, 0.5, 20000)
    edges, counts = auto_histogram(values)
    assert 8 <= len(counts) <= 128 and counts.sum() == 20000
    assert abs((edges[np.argmax(counts)] + edges[np.argmax(counts) + 1])/2 - 10.0) < 0.2
    # Few continuous values: at least 8 bins.
    edges, counts = auto_histogram([1.0, 2.5, 2.7, 9.0])
    assert len(counts) >= 8 and counts.sum() == 4


def test_measurement_trend_known_signals():
    trend = MeasurementTrend(channel=0, key="Freq")
    for i in range(5):
        assert trend.update(sine_wave(1e6), now=100.0 + i) is not None
    s = trend.stats
    assert s.count == 5 and s.mean == pytest.approx(1e6, rel=2e-3) and s.sigma == pytest.approx(0, abs=1.0)
    assert trend.unit == "Hz"
    t, v = trend.data()
    assert list(t) == [100.0, 101.0, 102.0, 103.0, 104.0]

    # Another measurement: reset. Amplitude 1V on a 4V range: Vpp within 2 steps, Vrms within 0.5%.
    trend.select(0, "Vpp")
    assert len(trend) == 0 and trend.unit == "V"
    trend.update(sine_wave(1e6), now=0.0)
    assert trend.stats.last == pytest.approx(2.0, abs=2*4.0/256)
    trend.select(0, "Vrms")
    trend.update(sine_wave(1e6), now=0.0)
    trend.update(hires_wave(1e6), now=1.0)      # int16 codes.
    t, v = trend.data()
    assert v[0] == pytest.approx(1/np.sqrt(2), rel=5e-3) and v[1] == pytest.approx(1/np.sqrt(2), rel=1e-4)


def test_measurement_trend_edge_cases():
    trend = MeasurementTrend(channel=1, key="Freq")
    # Channel not captured: nothing, not even an invalid point.
    assert trend.update(sine_wave(channels=(0,)), now=0.0) is None and trend.stats.invalid == 0
    assert trend.update(None, now=0.0) is None
    # DC (no edges): counted as "no value", not as 0Hz.
    dc = Waveform.from_volts({1: np.full(1000, 0.5)}, sample_rate=FS, range_v=4.0)
    assert trend.update(dc, now=1.0) is None
    assert trend.stats.count == 0 and trend.stats.invalid == 1
    # Too few samples.
    assert trend.update(Waveform.from_volts({1: np.zeros(2)}, sample_rate=FS), now=2.0) is None
    # 4 channels, clipped signal: still a frequency.
    clipped = sine_wave(1e6, amplitude=3.0, channels=(0, 1, 2, 3))
    assert clipped.clipped(1)
    assert trend.update(clipped, now=3.0) == pytest.approx(1e6, rel=2e-3)
    # 0V is a value for voltages.
    assert measurement_value({"Vmean": 0.0}, "Vmean") == 0.0 and measurement_value({"Freq": 0}, "Freq") is None
    assert measurement_value({}, "Freq") is None


def test_measurement_trend_rate_limit_and_shared_measurements():
    trend = MeasurementTrend(channel=0, key="Freq", min_interval=0.1)
    wave  = sine_wave()
    added = [trend.update(wave, now=i*0.01, measurements={"Freq": 5.0}) for i in range(100)]   # 1s at 100/s.
    assert sum(a is not None for a in added) == 10
    assert trend.stats.mean == 5.0     # The measurements given are used (no second measure()).
    # A clock going backwards does not block the trend.
    assert trend.update(wave, now=-50.0, measurements={"Freq": 5.0}) == 5.0


def test_format_value():
    assert format_value(9.99987e6, "Hz", 6) == "9.99987 MHz"
    assert format_value(1.5e-9, "s") == "1.5 ns"
    assert format_value(-0.0325, "V") == "-32.5 mV"
    assert format_value(49.5, "%") == "49.5 %"
    assert format_value(0.0, "V") == "0 V"
    assert format_value(None, "V") == "---" and format_value(float("nan"), "V") == "---"


def test_trend_on_devices():
    for name in ("demo", "sim"):
        try:
            scope = open_device(name)
        except (ImportError, OSError) as e:
            if name == "sim":
                continue
            pytest.skip(f"device not available: {e}")
        try:
            trend = MeasurementTrend(channel=0, key="Vpp")
            for i in range(5):
                trend.update(scope.capture([0], 10000), now=float(i))
            s = trend.stats
            assert s.count == 5 and s.min > 0 and s.max >= s.mean >= s.min
            edges, counts = trend.histogram()
            assert counts.sum() == 5
        finally:
            scope.close()

# Waveform history ---------------------------------------------------------------------------------

def _mixed_frames():
    """Frames with all that can change during a recording."""
    frames = [
        sine_wave(1e6, channels=(0,), trigger_index=5000, trigger_fraction=0.375, timestamp=1000.0),
        sine_wave(2e6, channels=(0, 1, 2, 3), n=5000, timestamp=1000.5),                # Not triggered, 4 channels.
        hires_wave(),                                                                     # int16.
        sine_wave(3e6, channels=(1, 3), n=2000, trigger_index=0, timestamp=1002.0),
    ]
    frames[1].channels[2] = ChannelInfo(index=2, coupling="ac", range_v=0.8, resolution=0.8/256, bwl="20mhz",
        offset_v=-0.123456789, probe=10.0)
    frames[1].sample_rate = 250e6
    frames[3].mode = "peak"
    # Averaged waveform: float codes.
    frames.append(frames[0].replace({0: frames[0].raw_data[0].astype(np.float64) + 0.25}, timestamp=1003.0))
    return frames


def test_history_frames_are_identical_snapshots():
    history = WaveformHistory()
    history.recording = True
    frames = _mixed_frames()
    for w in frames:
        assert history.append(w)
    assert len(history) == len(frames)
    for i, w in enumerate(frames):
        assert_same_waveform(history.get(i), w)
    assert_same_waveform(history.get(-1), frames[-1])
    assert history.get(len(frames)) is None and history.get(-len(frames) - 1) is None

    # Snapshots: changing the source afterwards does not change the history, and frames are read-only.
    source   = sine_wave()
    expected = source.raw_data[0].copy()
    history.append(source)
    source.raw_data[0][:] = 0
    source.channels[0].range_v = 99.0
    frame = history.get(-1)
    assert np.array_equal(frame.raw_data[0], expected) and frame.channels[0].range_v == 4.0
    with pytest.raises(ValueError):
        frame.raw_data[0][0] = 1


def test_history_memory_budget():
    wave  = sine_wave(n=10000)                  # 10000 bytes + overhead per frame.
    size  = frame_nbytes(wave)
    assert 10000 < size < 12000
    history = WaveformHistory(max_bytes=10*size)
    assert not history.append(wave) and len(history) == 0     # Not recording.
    history.recording = True
    for i in range(1000):
        history.append(wave.replace(wave.raw_data, timestamp=float(i)))
        assert history.nbytes <= history.max_bytes
    assert len(history) == 10 and history.nbytes == 10*size and history.dropped == 990
    assert [history.get(i).timestamp for i in range(10)] == [float(i) for i in range(990, 1000)]

    history.set_budget(max_bytes=3*size)
    assert len(history) == 3 and history.get(0).timestamp == 997.0
    history.set_budget(max_frames=2)
    assert len(history) == 2
    # A waveform larger than the budget is kept alone rather than lost.
    big = sine_wave(n=100000)
    history.append(big)
    assert len(history) == 1 and history.get(0).n_samples == 100000
    assert not history.append(None)
    history.clear()
    assert len(history) == 0 and history.nbytes == 0 and history.dropped == 0


def test_history_browse_and_play():
    history = WaveformHistory()
    assert history.step(-1) is None and history.seek(3) is None and history.play(0.0) is None
    assert not history.browsing
    history.recording = True
    for i in range(6):
        history.append(sine_wave(n=100, timestamp=float(i)))

    assert history.step(-1).timestamp == 5.0 and history.browsing       # From live: newest frame.
    assert history.step(-1).timestamp == 4.0
    assert history.step(+1).timestamp == 5.0
    assert history.step(+1).timestamp == 5.0 and history.index == 5      # Clamped.
    assert history.seek(-10).timestamp == 0.0 and history.step(-1).timestamp == 0.0
    # Frozen while browsing: the frame numbers do not move under the user.
    assert not history.append(sine_wave(n=100)) and len(history) == 6
    history.live()
    assert not history.browsing and history.index is None

    # Playback at 10 frames/s from the oldest frame, with the time given by the caller.
    assert history.play(now=100.0, fps=10.0).timestamp == 0.0 and history.playing and history.browsing
    assert history.tick(100.05) is None
    assert history.tick(100.10).timestamp == 1.0
    assert history.tick(100.19) is None
    assert history.tick(100.41).timestamp == 4.0                          # Late tick: frames skipped.
    assert history.tick(100.50).timestamp == 5.0 and not history.playing  # Stops on the newest frame.
    assert history.tick(101.0) is None and history.index == 5
    history.seek(2)
    assert history.play(now=0.0, fps=5.0).timestamp == 2.0                 # From the frame looked at.
    history.pause()
    assert history.tick(10.0) is None and history.index == 2


def test_history_save_load_roundtrip(tmp_path):
    history = WaveformHistory()
    history.recording = True
    frames = _mixed_frames()
    for w in frames:
        history.append(w)
    path = str(tmp_path / "history.npz")
    assert history.save(path) == len(frames)
    assert os.listdir(tmp_path) == ["history.npz"]            # One file, no temporary file left.
    with np.load(path, allow_pickle=False) as data:           # Plain arrays, conventions of the .npz export.
        assert str(data["format"]) == "scopetools-history" and int(data["n_frames"]) == len(frames)
        assert data["ch0_raw"].dtype == np.float64 and data["ch1_raw"].dtype == np.int8
        assert list(data["trigger_index"]) == [5000, -1, 5000, 0, 5000]

    for compress in (False, True):
        history.save(path, compress=compress)
        loaded = WaveformHistory()
        assert loaded.load(path) == len(frames) and not loaded.recording and not loaded.browsing
        for i, w in enumerate(frames):
            assert_same_waveform(loaded.get(i), w)
            assert np.array_equal(loaded.get(i).voltage(w.channel_list[0]), w.voltage(w.channel_list[0]))
    assert [w.timestamp for w in load_history(path)] == [w.timestamp for w in frames]

    # Loading in a smaller budget keeps the newest frames.
    small = WaveformHistory(max_bytes=frame_nbytes(frames[-1]) + frame_nbytes(frames[-2]))
    assert small.load(path) == 2
    assert_same_waveform(small.get(1), frames[-1])


def test_history_file_errors(tmp_path):
    history = WaveformHistory()
    with pytest.raises(ValueError):
        history.save(str(tmp_path / "empty.npz"))
    assert os.listdir(tmp_path) == []
    history.recording = True
    history.append(sine_wave())
    # Not a history: a single-waveform export, a text file, a missing file. The history is unchanged.
    single = str(tmp_path / "single.npz")
    export_numpy(sine_wave(), single)
    text = tmp_path / "text.npz"
    text.write_text("not a npz")
    for path in (single, str(text)):
        with pytest.raises(ValueError):
            history.load(path)
    with pytest.raises(OSError):
        history.load(str(tmp_path / "missing.npz"))
    assert len(history) == 1 and history.recording
    # Save in a directory that does not exist: error, nothing left behind.
    with pytest.raises(OSError):
        history.save(str(tmp_path / "nowhere" / "history.npz"))


def test_history_on_devices(tmp_path):
    for name in ("demo", "sim"):
        try:
            scope = open_device(name)
        except (ImportError, OSError) as e:
            if name == "sim":
                continue
            pytest.skip(f"device not available: {e}")
        try:
            history = WaveformHistory()
            history.recording = True
            frames = [
                scope.capture([0], 10000),
                scope.capture([0, 1], 5000, samplerate=125e6, mode="hires"),
                scope.capture([0], 10000, trigger=TriggerConfig(source=0, level=0.0, position=0.5)),
            ]
            frames = [w for w in frames if w is not None]
            assert len(frames) >= 2
            for w in frames:
                history.append(w)
            path = str(tmp_path / f"{name}.npz")
            history.save(path)
            loaded = WaveformHistory()
            loaded.load(path)
            for i, w in enumerate(frames):
                assert_same_waveform(loaded.get(i), w)
        finally:
            scope.close()

# Data logger --------------------------------------------------------------------------------------

def _read(path):
    with open(path, newline="") as f:
        return list(csv.reader(f))


def test_logger_file_content(tmp_path):
    path   = str(tmp_path / "log.csv")
    logger = DataLogger()
    wave   = sine_wave(1e6, channels=(0, 1))
    t0     = 1_800_000_000.0
    logger.start(path, [(0, "Vpp"), (0, "Freq"), (1, "Duty"), (2, "Vrms")], interval=1.0, now=t0)
    assert logger.running
    written = [logger.log(wave, now=t0 + i*0.05) for i in range(62)]    # 3.05s at 20 waveforms/s.
    assert sum(written) == 4 and logger.rows == 4

    # Flushed while running: another program (or a crash) sees the rows.
    rows = _read(path)
    assert rows[0] == ["time_iso", "elapsed_s", "CH1_Vpp_V", "CH1_Freq_Hz", "CH2_Duty_pct", "CH3_Vrms_V"]
    assert len(rows) == 5
    assert [r[1] for r in rows[1:]] == ["0.000", "1.000", "2.000", "3.000"]
    for i, r in enumerate(rows[1:]):
        when = datetime.datetime.fromisoformat(r[0])
        assert when.utcoffset() is not None and when.timestamp() == pytest.approx(t0 + i, abs=1e-3)
        assert float(r[2]) == pytest.approx(2.0, abs=2*4.0/256)       # Vpp within 2 steps.
        assert float(r[3]) == pytest.approx(1e6, rel=2e-3)            # Frequency within 0.2%.
        assert float(r[3]) == pytest.approx(wave.measure(0)["Freq"], rel=1e-8)   # 9 digits written.
        assert float(r[4]) == pytest.approx(50.0, abs=1.0)            # Duty cycle (%).
        assert r[5] == ""                                             # Channel not captured.
    logger.stop()
    assert not logger.running and logger._file is None and logger.error is None
    assert not logger.log(wave, now=t0 + 100)
    assert _read(path) == rows
    logger.stop()   # Twice: fine.


def test_logger_interval_and_missing_values(tmp_path):
    path   = str(tmp_path / "log.csv")
    logger = DataLogger()
    dc     = Waveform.from_volts({0: np.full(1000, 0.5)}, sample_rate=FS, range_v=4.0)
    # Interval 0: every waveform. No edges: empty frequency, the DC level is there.
    logger.start(path, [(0, "Freq"), (0, "Vmean")], interval=0.0, now=10.0)
    assert all(logger.log(dc, now=10.0 + i*0.001) for i in range(50))
    assert not logger.log(None, now=11.0)
    logger.stop()
    rows = _read(path)
    assert len(rows) == 51 and all(r[2] == "" for r in rows[1:])
    assert float(rows[1][3]) == pytest.approx(0.5, abs=4.0/256)

    # Rows missed (stopped acquisition): the next one is written at once, then the interval again.
    path = str(tmp_path / "gaps.csv")
    logger.start(path, [(0, "Vmean")], interval=1.0, now=0.0)
    times = [0.0, 0.5, 1.0, 5.3, 5.9, 6.2, 6.3, 7.31]
    assert [logger.log(dc, now=t) for t in times] == [True, False, True, True, False, False, True, True]
    logger.stop()
    assert [r[1] for r in _read(path)[1:]] == ["0.000", "1.000", "5.300", "6.300", "7.310"]


def test_logger_existing_files_and_errors(tmp_path):
    path   = str(tmp_path / "log.csv")
    logger = DataLogger()
    wave   = sine_wave()
    logger.start(path, [(0, "Vpp")], interval=1.0, now=0.0)
    logger.log(wave, now=0.0)
    # Restart on the same file with the same columns: continued, one header.
    logger.start(path, [(0, "Vpp")], interval=1.0, now=50.0)
    logger.log(wave, now=50.0)
    logger.stop()
    rows = _read(path)
    assert len(rows) == 3 and rows[0][0] == "time_iso" and rows[2][1] == "0.000"
    # Other columns: refused, the file is not overwritten.
    with pytest.raises(ValueError):
        logger.start(path, [(0, "Freq")], now=0.0)
    assert not logger.running and _read(path) == rows
    with pytest.raises(ValueError):
        logger.start(str(tmp_path / "a.csv"), [], now=0.0)
    with pytest.raises(ValueError):
        logger.start(str(tmp_path / "a.csv"), [(0, "Nothing")], now=0.0)
    with pytest.raises(OSError):
        logger.start(str(tmp_path / "nowhere" / "a.csv"), [(0, "Vpp")], now=0.0)
    assert not os.path.exists(tmp_path / "a.csv") and not logger.running
    assert column_name(3, "+Width") == "CH4_+Width_s"

    # Write error while logging (disk full): the logger stops and says why, without raising.
    class Full:
        def writerow(self, row):
            raise OSError("No space left on device")
    logger.start(str(tmp_path / "full.csv"), [(0, "Vpp")], now=0.0)
    logger._writer = Full()
    assert logger.log(wave, now=0.0) is False
    assert not logger.running and "No space" in logger.error and logger._file is None


def test_logger_long_run_is_cheap_between_rows(tmp_path):
    # One hour at 200 waveforms/s with a row per minute: 61 rows, and the waveform is only measured for them.
    class Counting(Waveform):
        measured = 0
        def measure(self, ch):
            Counting.measured += 1
            return Waveform.measure(self, ch)
    base   = sine_wave(n=1000)
    wave   = Counting(channels=base.channels, raw_data=base.raw_data, sample_rate=FS)
    logger = DataLogger()
    logger.start(str(tmp_path / "hour.csv"), [(0, "Vpp"), (0, "Freq")], interval=60.0, now=0.0)
    for i in range(3600*200 + 1):
        logger.log(wave, now=i/200)
    logger.stop()
    assert logger.rows == 61 and Counting.measured == 61
    assert len(_read(str(tmp_path / "hour.csv"))) == 62

# Power analysis -----------------------------------------------------------------------------------

def _vi(phase_deg, periods=10.37, n=10000, v_peak=10.0, i_peak=2.0, bits=8):
    """Sine voltage and current lagging by phase_deg, quantized like the ADC (range 1.25x the peak)."""
    x = 2*np.pi*periods*np.arange(n)/n
    v = v_peak*np.sin(x + 0.3)
    i = i_peak*np.sin(x + 0.3 - np.radians(phase_deg))
    v_step, i_step = 2.5*v_peak/2**bits, 2.5*i_peak/2**bits
    return np.round(v/v_step)*v_step, np.round(i/i_step)*i_step


@pytest.mark.parametrize("phase_deg", [0, 30, 60, 90, 120, 180, -60])
def test_power_phase_shift(phase_deg):
    # 10.37 periods in the capture, 8 bits: PF = cos(phase) within 0.01, P/S/RMS within 1%, phase within 1 degree.
    v, i = _vi(phase_deg)
    r    = analyze_power(v, i, FS)
    s    = 10.0*2.0/2
    assert r.valid and r.periodic and r.reference == "voltage" and r.note == ""
    assert r.periods in (9, 10)     # Whole periods between the first and the last rising crossing.
    assert r.frequency_hz == pytest.approx(10.37*FS/10000, rel=1e-3)
    assert r.window_s == pytest.approx(r.periods/(10.37*FS/10000), rel=1e-3)
    assert r.power_factor == pytest.approx(np.cos(np.radians(phase_deg)), abs=0.01)
    assert r.p_avg_w == pytest.approx(s*np.cos(np.radians(phase_deg)), abs=0.01*s)
    assert r.s_va == pytest.approx(s, rel=0.01)
    assert r.q_var == pytest.approx(s*abs(np.sin(np.radians(phase_deg))), abs=0.02*s)
    assert r.v_rms == pytest.approx(10/np.sqrt(2), rel=5e-3) and r.i_rms == pytest.approx(2/np.sqrt(2), rel=5e-3)
    assert abs(r.v_mean) < 0.05 and abs(r.i_mean) < 0.01
    assert abs((r.phase_deg - phase_deg + 180) % 360 - 180) < 1.0
    assert r.duration_s == pytest.approx(10000/FS)
    assert r.energy_j == pytest.approx(np.sum(v*i)/FS)


@pytest.mark.parametrize("periods", [1.2, 2.5, 3.37, 7.77, 100.5, 1000.25])
def test_power_non_integer_periods(periods):
    # Whatever the part of a period at the ends (and down to 10 samples per period): within 1%.
    v, i = _vi(60, periods=periods)
    r    = analyze_power(v, i, FS)
    assert r.periodic and r.periods >= 1 and r.periods in (int(periods) - 1, int(periods))
    assert r.frequency_hz == pytest.approx(periods*FS/10000, rel=2e-3)
    assert r.power_factor == pytest.approx(0.5, abs=0.01)
    assert r.p_avg_w == pytest.approx(5.0, rel=0.02)
    assert r.v_rms == pytest.approx(10/np.sqrt(2), rel=0.01)
    # The plain mean over the capture would be wrong by more than that for a few periods.
    if periods == 3.37:
        assert abs(np.mean(v*i) - 5.0) > 0.1


def test_power_dc():
    r = analyze_power(np.full(1000, 5.0), np.full(1000, 2.0), 1e6)
    assert r.valid and not r.periodic and r.periods == 0 and r.frequency_hz == 0.0 and r.phase_deg is None
    assert "not periodic" in r.note
    assert r.p_avg_w == pytest.approx(10.0) and r.s_va == pytest.approx(10.0) and r.power_factor == pytest.approx(1.0)
    assert r.q_var == pytest.approx(0.0, abs=1e-6)
    assert (r.v_rms, r.i_rms, r.v_mean, r.i_mean) == pytest.approx((5.0, 2.0, 5.0, 2.0))
    assert r.energy_j == pytest.approx(10.0*1e-3) and r.duration_s == pytest.approx(1e-3)
    assert (r.p_max_w, r.p_min_w) == pytest.approx((10.0, 10.0))
    # No signal at all: zero power, power factor 0 (not nan).
    r = analyze_power(np.zeros(1000), np.zeros(1000), 1e6)
    assert r.valid and r.p_avg_w == 0.0 and r.s_va == 0.0 and r.power_factor == 0.0
    # Power flowing back: negative P and PF.
    r = analyze_power(np.full(1000, 5.0), np.full(1000, -2.0), 1e6)
    assert r.p_avg_w == pytest.approx(-10.0) and r.power_factor == pytest.approx(-1.0)


def test_power_not_periodic_says_so():
    # Less than one period in the capture.
    v, i = _vi(60, periods=0.6)
    r    = analyze_power(v, i, FS)
    assert r.valid and not r.periodic and r.periods == 0 and "not periodic" in r.note and r.phase_deg is None
    assert r.window_s == pytest.approx(9999/FS)
    # Noise on DC: crossings at irregular intervals are not periods.
    rng = np.random.default_rng(3)
    r   = analyze_power(5.0 + rng.normal(0, 0.02, 10000), 1.0 + rng.normal(0, 0.01, 10000), FS)
    assert not r.periodic and r.p_avg_w == pytest.approx(5.0, rel=1e-3)
    assert find_periods(rng.normal(0, 1, 10000)) is None
    assert find_periods(np.zeros(100)) is None and find_periods(np.zeros(2)) is None
    # Too few samples, different lengths.
    assert not analyze_power(np.ones(3), np.ones(3), FS).valid
    assert analyze_power(np.ones(100), np.ones(50), 1e3).duration_s == pytest.approx(0.05)
    assert len(instantaneous_power(np.ones(100), 2*np.ones(50))) == 50


def test_power_dc_supply_pulsed_load():
    # 5V supply, load switching between 0 and 1A with a 25% duty cycle, 12.4 periods: periods from the current.
    n = 10000
    i = ((np.arange(n)*12.4/n) % 1.0 < 0.25).astype(np.float64)
    r = analyze_power(np.full(n, 5.0), i, 1e6)
    assert r.periodic and r.reference == "current" and r.periods == 11
    assert r.frequency_hz == pytest.approx(12.4*1e6/n, rel=1e-3)
    assert r.p_avg_w == pytest.approx(1.25, rel=0.01)
    assert r.i_rms == pytest.approx(0.5, rel=0.01) and r.i_mean == pytest.approx(0.25, rel=0.01)
    assert r.power_factor == pytest.approx(0.5, abs=0.01)     # P/(Vrms*Irms) = 1.25/(5*0.5).
    assert (r.p_max_w, r.p_min_w) == pytest.approx((5.0, 0.0))
    # Energy over the whole capture (not only the whole periods): 5V * 1A * time on.
    assert r.energy_j == pytest.approx(5.0*np.sum(i)/1e6)


def test_power_from_waveforms():
    # Voltage on CH1, 0.1 ohm shunt on CH3 (10 A/V): 2V and 0.5V peak, 60 degrees.
    n = 10000
    x = 2*np.pi*10.37*np.arange(n)/n
    volts = {0: 2.0*np.sin(x), 2: 0.5*np.sin(x - np.pi/3)}
    wave  = Waveform.from_volts(volts, sample_rate=FS, range_v=5.0)
    r     = analyze_waveform(wave, 0, 2, scale_a_per_v=10.0)
    assert r.valid and r.note == ""
    assert r.i_rms == pytest.approx(5.0/np.sqrt(2), rel=0.01)
    assert r.p_avg_w == pytest.approx(2.0*5.0/2*0.5, rel=0.02) and r.power_factor == pytest.approx(0.5, abs=0.01)
    # Inverted probe: negative scale.
    assert analyze_waveform(wave, 0, 2, scale_a_per_v=-10.0).power_factor == pytest.approx(-0.5, abs=0.01)
    # Same channel for both: PF 1.
    assert analyze_waveform(wave, 0, 0).power_factor == pytest.approx(1.0, abs=1e-6)

    # High resolution (int16 codes) with offsets.
    res  = 8.0/65536
    info = {ch: ChannelInfo(index=ch, range_v=8.0, resolution=res, offset_v=1.0) for ch in (0, 1)}
    raw  = {ch: np.round((v - 1.0)/res).astype(np.int16) for ch, v in ((0, 1.0 + volts[0]), (1, 1.0 + volts[2]))}
    r    = analyze_waveform(Waveform(channels=info, raw_data=raw, sample_rate=FS, mode="hires"), 0, 1)
    assert r.v_mean == pytest.approx(1.0, abs=1e-3) and r.i_mean == pytest.approx(1.0, abs=1e-3)
    assert r.p_avg_w == pytest.approx(1.0 + 2.0*0.5/2*0.5, rel=1e-3)     # DC power + AC power.

    # Limits said in the note.
    assert analyze_waveform(wave, 0, 1).note == "channel not captured" and not analyze_waveform(None, 0, 1).valid
    peak = wave.replace(wave.raw_data, mode="peak")
    assert not analyze_waveform(peak, 0, 2).valid and "peak" in analyze_waveform(peak, 0, 2).note
    clipped = Waveform.from_volts({0: 3.0*np.sin(x), 1: np.sin(x)}, sample_rate=FS, range_v=4.0)
    r = analyze_waveform(clipped, 0, 1)
    assert r.valid and r.note == "CH1 clipped"


def test_power_on_demo_device():
    try:
        scope = open_device("demo")
    except (ImportError, OSError) as e:
        pytest.skip(f"device not available: {e}")
    try:
        wave = scope.capture([0, 1], 10000)
        r    = analyze_waveform(wave, 0, 1, scale_a_per_v=2.0)
        assert r.valid and r.duration_s == pytest.approx(wave.duration)
        # Against the direct computation when the capture is used whole, bounded by S in any case.
        assert abs(r.p_avg_w) <= r.s_va*(1 + 1e-9) and -1.0 <= r.power_factor <= 1.0
        assert r.energy_j == pytest.approx(float(np.sum(wave.voltage(0)*wave.voltage(1)*2.0))/wave.sample_rate)
        # Same channel twice: P = Vrms^2, PF 1.
        r = analyze_waveform(wave, 0, 0)
        assert r.p_avg_w == pytest.approx(r.v_rms**2, rel=1e-9) and r.power_factor == pytest.approx(1.0)
    finally:
        scope.close()

# GUI ----------------------------------------------------------------------------------------------

COLORS = {0: (255, 220, 50, 255), 1: (50, 220, 255, 255), 2: (255, 80, 220, 255), 3: (80, 255, 120, 255)}

class Clock:
    """Time injected in the panels."""
    def __init__(self):
        self.now = 1_800_000_000.0

    def __call__(self):
        return self.now


@pytest.fixture
def gui():
    dpg = pytest.importorskip("dearpygui.dearpygui")
    if not os.environ.get("DISPLAY"):
        pytest.skip("no display")
    dpg.create_context()
    dpg.create_viewport(title="test", width=1400, height=900)
    dpg.setup_dearpygui()
    dpg.show_viewport()
    yield dpg
    dpg.destroy_context()


def _frames(dpg, n=3):
    for _ in range(n):
        dpg.render_dearpygui_frame()


def _waves():
    """What a view can receive: 1 to 4 channels, hires, not triggered, DC, clipped, peak, tiny."""
    return [
        sine_wave(1e6, channels=(0,), trigger_index=5000),
        sine_wave(2e6, channels=(0, 1, 2, 3)),
        hires_wave(),
        sine_wave(1e6, channels=(1, 2)),
        Waveform.from_volts({0: np.full(1000, 0.5), 1: np.zeros(1000)}, sample_rate=FS, range_v=4.0),
        sine_wave(1e6, amplitude=3.0, channels=(0, 1)),
        sine_wave(1e6, channels=(0, 1)).replace({0: np.zeros(2000, dtype=np.int8), 1: np.zeros(2000, dtype=np.int8)}, mode="peak"),
        Waveform.from_volts({0: np.zeros(2), 1: np.zeros(2)}, sample_rate=FS),
        Waveform(channels={}, raw_data={}),
    ]


def test_gui_trend_plot(gui):
    from scopetools.gui.trend_plot import TrendPlot
    dpg, clock = gui, Clock()
    view = TrendPlot(COLORS, clock=clock)
    with dpg.window(tag="main"):
        view.create(height=560)
    _frames(dpg)
    view.update(sine_wave())                       # Disabled: nothing.
    assert len(view.trend) == 0
    view.set_state({"enabled": True, "channel": 0, "key": "Freq", "rate": "Max"})
    for i in range(30):
        clock.now += 0.125
        view.update(sine_wave(1e6 + 1e3*i))
        _frames(dpg, 1)
    assert view.trend.stats.count == 30
    x, y = dpg.get_value("trend_series")[:2]
    assert len(x) == 30 and x[0] == 0.0 and x[-1] == pytest.approx(0.125*29, abs=1e-3)
    assert np.mean(y) == pytest.approx(1.0145e6, rel=5e-3)
    centers, counts = dpg.get_value("trend_hist_bars")[:2]
    assert len(centers) >= 1 and 0 < sum(counts) <= 30
    text = dpg.get_value("trend_stats")
    assert "MHz" in text and "sigma" in text and "n 30" in text

    # Every kind of waveform, None, the measurements given by the application.
    for w in _waves() + [None]:
        clock.now += 0.2
        view.update(w)
        _frames(dpg, 1)
    clock.now += 0.2
    view.update(sine_wave(), measurements={"Freq": 123.0})
    assert view.trend.stats.last == 123.0
    assert not dpg.get_value("trend_stats").startswith("Error")

    # State (JSON), selection through the widgets, reset.
    state = json.loads(json.dumps(view.get_state()))
    assert state == {"enabled": True, "channel": 0, "key": "Freq", "rate": "Max"}
    dpg.set_value("trend_channel", "CH2")
    dpg.set_value("trend_key", "Vpp")
    view._on_select()
    assert (view.trend.channel, view.trend.key) == (1, "Vpp") and len(view.trend) == 0
    assert dpg.get_value("trend_series")[0] == [] and "CH2 Vpp (V)" in dpg.get_item_label("trend_y_axis")
    clock.now += 1
    view.update(sine_wave(channels=(0, 1)))
    assert view.trend.stats.last == pytest.approx(2.0, abs=0.05)
    view.reset()
    assert view.trend.stats.count == 0 and dpg.get_value("trend_stats") == ""
    view.set_state({"channel": 9, "key": "Nothing", "rate": "?"})      # Wrong state: clamped/ignored.
    assert view.trend.channel == 3 and view.trend.key == "Vpp"
    view.set_state(state)
    assert view.get_state() == state
    _frames(dpg)


def test_gui_recorder_panel(gui, tmp_path):
    from scopetools.gui.recorder_panel import RecorderPanel
    dpg, clock, shown = gui, Clock(), []
    panel = RecorderPanel(COLORS, show_waveform=shown.append, clock=clock, max_bytes=64*1024*1024)
    with dpg.window(tag="main"):
        panel.create(width=380, height=130)
    _frames(dpg)
    panel.update(sine_wave())                      # Not recording: nothing.
    assert len(panel.history) == 0 and not panel.browsing
    panel._on_prev()                               # Empty history: nothing shown, still live.
    assert shown == [] and not panel.browsing

    panel._on_record()
    waves = [w for w in _waves() if w.raw_data]
    for i, w in enumerate(waves + [None]):
        clock.now += 0.3
        panel.update(w)
        _frames(dpg, 1)
    assert len(panel.history) == len(waves)
    assert dpg.get_value("recorder_status").startswith(f"REC {len(waves)} frames")
    assert dpg.get_item_label("recorder_rec") == "Stop"

    # Browsing hands the frames to the application and pauses the live display.
    panel._on_prev()
    assert panel.browsing and len(shown) == 1
    assert_same_waveform(shown[-1], waves[-1])
    panel.update(sine_wave())                      # Live waveforms while browsing: not recorded.
    assert len(panel.history) == len(waves)
    panel._on_prev()
    assert_same_waveform(shown[-1], waves[-2])
    panel._on_first()
    assert_same_waveform(shown[-1], waves[0])
    assert dpg.get_value("recorder_status").startswith(f"Frame 1/{len(waves)}")
    panel._on_next()
    assert_same_waveform(shown[-1], waves[1]) and dpg.get_value("recorder_slider") == 2
    panel._on_slider(None, 3)
    assert_same_waveform(shown[-1], waves[2])
    panel._on_last()
    assert_same_waveform(shown[-1], waves[-1])

    # Playback from the oldest frame, driven by tick() (no waveform comes in).
    count = len(shown)
    panel._on_play()
    assert_same_waveform(shown[-1], waves[0])
    assert dpg.get_item_label("recorder_play") == "Pause"
    for _ in range(100):
        clock.now += 0.05
        panel.tick()
        _frames(dpg, 1)
    assert len(shown) - count == len(waves)        # Each frame shown once, at 10 frames/s.
    assert_same_waveform(shown[-1], waves[-1])
    assert not panel.history.playing and dpg.get_item_label("recorder_play") == "Play" and panel.browsing
    panel._on_live()
    assert not panel.browsing

    # Save, clear, load: the frames come back and the first one is shown.
    path = str(tmp_path / "history.npz")
    assert panel.save(path) and "Saved" in dpg.get_value("recorder_status")
    panel._on_clear()
    assert len(panel.history) == 0
    assert panel.load(path) and panel.browsing and len(panel.history) == len(waves)
    assert_same_waveform(shown[-1], waves[0])
    assert not panel.load(str(tmp_path / "missing.npz")) and "Load error" in dpg.get_value("recorder_status")
    assert len(panel.history) == len(waves)
    panel._on_clear()
    assert not panel.save(path) and "Save error" in dpg.get_value("recorder_status")

    # A failing application callback is reported, not raised.
    panel.show_waveform = lambda waveform: 1/0
    panel.set_recording(True)
    panel.update(sine_wave())
    panel._on_prev()
    assert "Display error" in dpg.get_value("recorder_status")

    state = json.loads(json.dumps(panel.get_state()))
    assert state == {"recording": True, "max_mb": 64, "play_rate": "10 fps"}
    panel.set_state({"recording": False, "max_mb": 8, "play_rate": "30 fps"})
    assert panel.history.max_bytes == 8*1024*1024 and not panel.history.recording
    panel.live()
    assert not panel.browsing
    _frames(dpg)


def test_gui_logger_panel(gui, tmp_path):
    from scopetools.gui.logger_panel import LoggerPanel
    dpg, clock = gui, Clock()
    panel = LoggerPanel(COLORS, clock=clock)
    with dpg.window(tag="main"):
        panel.create(width=380, height=130)
    _frames(dpg)
    panel.update(sine_wave())                      # Stopped: nothing.
    path = str(tmp_path / "log.csv")
    panel.set_state({"path": path, "interval": 0.5, "channels": [0, 1], "keys": ["Vpp", "Freq"]})
    assert json.loads(json.dumps(panel.get_state())) == {"path": path, "interval": 0.5, "channels": [0, 1], "keys": ["Vpp", "Freq"]}
    assert panel.start() and dpg.get_item_label("logger_start") == "Stop"
    for w in (_waves() + [None])*3:
        clock.now += 0.125
        panel.update(w)
        _frames(dpg, 1)
    assert dpg.get_value("logger_status") == "Logging: 8 rows"
    panel._on_start()                              # Stop.
    assert not panel.logger.running and dpg.get_value("logger_status") == "Stopped (8 rows)"
    rows = _read(path)
    assert rows[0] == ["time_iso", "elapsed_s", "CH1_Vpp_V", "CH1_Freq_Hz", "CH2_Vpp_V", "CH2_Freq_Hz"]
    assert len(rows) == 9 and all(len(r) == 6 for r in rows)
    assert [float(r[1]) for r in rows[1:]] == [0.125, 0.5, 1.0, 1.5, 2.0, 2.625, 3.0, 3.5]   # (No waveform at 2.5s.)

    # Errors are shown in the status: other columns in an existing file, nothing selected, bad path.
    dpg.set_value("logger_ch1", False)
    panel._on_selection()
    assert not panel.start() and dpg.get_value("logger_status").startswith("Error")
    panel.set_state({"channels": []})
    assert not panel.start()
    panel.set_state({"channels": [0], "path": str(tmp_path / "nowhere" / "log.csv")})
    assert not panel.start() and not panel.logger.running
    panel.stop()
    _frames(dpg)


def test_gui_power_panel(gui):
    from scopetools.gui.power_panel import PowerPanel
    dpg, clock = gui, Clock()
    panel = PowerPanel(COLORS, clock=clock)
    with dpg.window(tag="main"):
        panel.create(width=480, height=130)
    _frames(dpg)
    n = 10000
    x = 2*np.pi*10.37*np.arange(n)/n
    wave = Waveform.from_volts({0: 2.0*np.sin(x), 1: 0.5*np.sin(x - np.pi/3)}, sample_rate=FS, range_v=5.0)
    panel.update(wave)                             # Disabled: nothing.
    assert not panel.result.valid and dpg.get_value("power_p") == "P:  ---"
    panel.set_state({"enabled": True, "v_channel": 0, "i_channel": 1, "scale": 10.0})
    panel.update(wave)
    _frames(dpg)
    assert panel.result.power_factor == pytest.approx(0.5, abs=0.01)
    assert dpg.get_value("power_pf").startswith("PF: 0.50") and "(+60." in dpg.get_value("power_pf")
    assert dpg.get_value("power_p").startswith("P:  2.5") and dpg.get_value("power_p").rstrip().endswith(" W")
    assert dpg.get_value("power_window") in ("9 periods at 1.037 MHz", "10 periods at 1.037 MHz")
    assert dpg.get_value("power_note") == ""
    # At most 10 analyses per second.
    clock.now += 0.01
    panel.update(None)
    panel.update(Waveform.from_volts({0: np.ones(100), 1: np.ones(100)}, sample_rate=FS))
    assert panel.result.periodic
    for w in _waves() + [None]:
        clock.now += 0.2
        panel.update(w)
        _frames(dpg, 1)
        assert not dpg.get_value("power_note").startswith("Error")
    assert dpg.get_value("power_note") == "channel not captured" and dpg.get_value("power_p") == "P:  ---"
    clock.now += 0.2
    panel.update(Waveform.from_volts({0: np.full(1000, 5.0), 1: np.full(1000, 0.2)}, sample_rate=1e6, range_v=12.0))
    assert "not periodic" in dpg.get_value("power_window") and dpg.get_value("power_pf").rstrip() == "PF: 1.000"
    dpg.set_value("power_i_channel", "CH1")
    panel._on_channel()
    assert panel.i_channel == 0
    state = json.loads(json.dumps(panel.get_state()))
    assert state == {"enabled": True, "v_channel": 0, "i_channel": 0, "scale": 10.0}
    _frames(dpg)


def test_gui_all_together(gui):
    # The four in one window as in the application (unique tags), fed by the emulator.
    from scopetools.gui.trend_plot import TrendPlot
    from scopetools.gui.recorder_panel import RecorderPanel
    from scopetools.gui.logger_panel import LoggerPanel
    from scopetools.gui.power_panel import PowerPanel
    dpg, shown = gui, []
    trend, recorder, logger, power = TrendPlot(COLORS), RecorderPanel(COLORS, shown.append), LoggerPanel(COLORS), PowerPanel(COLORS)
    with dpg.window(tag="main"):
        trend.create(height=560)
        with dpg.group(horizontal=True):
            recorder.create(width=380, height=130)
            logger.create(width=380, height=130)
            power.create(width=480, height=130)
    trend.set_state({"enabled": True, "rate": "Max", "key": "Vpp"})
    power.set_state({"enabled": True})
    recorder.set_recording(True)
    scope = open_device("demo")
    try:
        for _ in range(10):
            wave = scope.capture([0, 1], 10000)
            for item in (trend, recorder, logger, power):
                item.update(wave)
            recorder.tick()
            _frames(dpg, 1)
    finally:
        scope.close()
    assert trend.trend.stats.count == 10 and len(recorder.history) == 10 and power.result.valid
    recorder._on_prev()
    assert recorder.browsing and len(shown) == 1
