#!/usr/bin/env python3

# Tests for scopetools.export (all formats + load roundtrip)

import os
import tempfile
import numpy as np
import pytest
from scopetools.core.waveform import Waveform, ChannelInfo
from scopetools.export import export, load
from scopetools.export.csv_export import export_csv
from scopetools.export.numpy_export import export_numpy
from scopetools.export.numpy_import import load_numpy
from scopetools.export.vcd_export import export_vcd
from scopetools.export.sigrok_export import export_sigrok
from scopetools.export.wav_export import export_wav


@pytest.fixture
def sample_waveform():
    """Two-channel waveform for testing."""
    n = 1000
    sr = 1e6
    raw0 = np.clip(np.round(0.8 * np.sin(2*np.pi*1e3*np.arange(n)/sr) * 127), -128, 127).astype(np.int8)
    raw1 = np.clip(np.round(0.5 * np.sign(np.sin(2*np.pi*1e3*np.arange(n)/sr)) * 127), -128, 127).astype(np.int8)
    return Waveform(
        channels={0: ChannelInfo(index=0, range_v=4.0, resolution=4.0/256),
                  1: ChannelInfo(index=1, range_v=2.0, resolution=2.0/256)},
        raw_data={0: raw0, 1: raw1},
        sample_rate=sr,
    )


class TestCSVExport:
    def test_export(self, sample_waveform, tmp_path):
        path = str(tmp_path / "test.csv")
        export_csv(sample_waveform, path)
        assert os.path.exists(path)
        with open(path) as f:
            lines = f.readlines()
        assert len(lines) > sample_waveform.n_samples  # Header + data.
        # Find the CSV header row (after comment lines).
        header_found = False
        for line in lines:
            if "CH0" in line:
                header_found = True
                break
        assert header_found


class TestNumpyExportImport:
    def test_roundtrip(self, sample_waveform, tmp_path):
        path = str(tmp_path / "test.npz")
        export_numpy(sample_waveform, path)
        loaded = load_numpy(path)
        assert loaded.sample_rate == sample_waveform.sample_rate
        assert loaded.channel_list == sample_waveform.channel_list
        for ch in sample_waveform.channel_list:
            np.testing.assert_array_equal(loaded.raw_data[ch], sample_waveform.raw_data[ch])

    def test_channel_info_preserved(self, sample_waveform, tmp_path):
        path = str(tmp_path / "test.npz")
        export_numpy(sample_waveform, path)
        loaded = load_numpy(path)
        assert loaded.channels[0].range_v == sample_waveform.channels[0].range_v


class TestVCDExport:
    def test_export(self, sample_waveform, tmp_path):
        path = str(tmp_path / "test.vcd")
        export_vcd(sample_waveform, path)
        assert os.path.exists(path)
        with open(path) as f:
            content = f.read()
        assert "$timescale" in content
        assert "CH1" in content
        assert "$var real" in content


class TestSigrokExport:
    def test_export(self, sample_waveform, tmp_path):
        import zipfile
        path = str(tmp_path / "test.sr")
        export_sigrok(sample_waveform, path)
        assert os.path.exists(path)
        with zipfile.ZipFile(path) as zf:
            assert "metadata" in zf.namelist()
            assert "version" in zf.namelist()


class TestWAVExport:
    def test_export(self, sample_waveform, tmp_path):
        import wave
        path = str(tmp_path / "test.wav")
        export_wav(sample_waveform, path)
        with wave.open(path) as wf:
            assert wf.getnchannels() == 2
            assert wf.getnframes() == sample_waveform.n_samples


class TestAutoFormatDetection:
    def test_csv(self, sample_waveform, tmp_path):
        path = str(tmp_path / "out.csv")
        export(sample_waveform, path)
        assert os.path.exists(path)

    def test_npz(self, sample_waveform, tmp_path):
        path = str(tmp_path / "out.npz")
        export(sample_waveform, path)
        assert os.path.exists(path)

    def test_unknown_format(self, sample_waveform, tmp_path):
        with pytest.raises(ValueError):
            export(sample_waveform, str(tmp_path / "out.xyz"))


class TestLoad:
    def test_load_npz(self, sample_waveform, tmp_path):
        path = str(tmp_path / "data.npz")
        export(sample_waveform, path)
        loaded = load(path)
        assert isinstance(loaded, Waveform)

    def test_load_unknown(self, tmp_path):
        with pytest.raises(ValueError):
            load(str(tmp_path / "data.xyz"))
