#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

# Host software on the simulated device: C library/tools tests (make check) and Python bindings.

import os
import subprocess

import numpy as np
import pytest

USER_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "software", "user")

@pytest.fixture(scope="module")
def built():
    subprocess.run(["make", "-s", "-C", USER_DIR, "all"], check=True)

def test_c_library_and_tools(built):
    subprocess.run(["make", "-s", "-C", USER_DIR, "check"], check=True)

@pytest.fixture
def scope(built):
    from thunderscope import Thunderscope
    with Thunderscope("sim:signal=sine,freq=1e6,amp=0.3") as scope:
        yield scope

def test_python_info(scope):
    info = scope.info()
    assert info["backend"] == "sim"
    assert scope.samplerates(1)[0] == 1e9
    assert scope.samplerates(4)[0] == 250e6
    assert len(scope.ranges()) > 20

def test_python_acquire(scope):
    ci = scope.channel(1, range=1.0)
    assert 1.0 <= ci["range"] < 1.3
    scope.channel(2, range=1.0)
    wave = scope.acquire(samples=4000, samplerate=100e6, trigger="rising", level=0.1, pretrigger=1000)
    assert wave.triggered and not wave.forced
    assert wave.samplerate == 100e6
    assert wave.trigger_index == 1000
    assert sorted(wave.volts) == [1, 2]
    v = wave.volts[1]
    assert len(v) == 4000 and len(wave.time) == 4000
    assert v[999] < 0.11 and v[1000] >= 0.09
    assert abs(wave.time[1000]) < 1e-8
    # 1MHz sine, 0.3V.
    assert 0.27 < v.max() < 0.33 and -0.33 < v.min() < -0.27
    spectrum = np.abs(np.fft.rfft(v*np.hanning(len(v))))
    assert abs(np.argmax(spectrum)*100e6/len(v) - 1e6) < 50e3

def test_python_modes(scope):
    scope.channel(1)
    wave = scope.acquire(samples=1000, samplerate=500e3, mode="peak")
    assert wave.volts[1].shape == (1000, 2)
    assert (wave.volts[1][:, 0] < -0.25).all() and (wave.volts[1][:, 1] > 0.25).all()
    wave = scope.acquire(samples=1000, samplerate=500e3, mode="hires")
    assert wave.raw[1].dtype == np.dtype("<i2")
    assert np.abs(wave.volts[1]).max() < 0.08

def test_python_timeout_and_auto(scope):
    scope.channel(1)
    assert scope.acquire(samples=1000, samplerate=100e6, trigger="rising", level=0.45, timeout=0.1) is None
    wave = scope.acquire(samples=1000, samplerate=100e6, trigger="rising", level=0.45, auto_ms=20)
    assert wave.forced

def test_python_stream(scope):
    scope.channel(1)
    total = 0
    for frames in scope.stream(samplerate=250e6, source="ramp", chunk=4096):
        assert frames.shape[1] == 1
        expected = ((np.arange(total, total + len(frames))*4) & 0xff).astype(np.uint8)
        assert (frames[:, 0].astype(np.uint8) == expected).all()
        total += len(frames)
        if total > 50000:
            break

def test_python_errors(built):
    from thunderscope import Thunderscope, ThunderscopeError
    with pytest.raises(ThunderscopeError):
        Thunderscope("/dev/does-not-exist")
