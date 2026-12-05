#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

# Generated Verilog of the datapath simulated with Verilator against the reference models:
# checks what the Migen simulator cannot (Verilog signedness/width rules of the generated code).

import os
import shutil
import subprocess

import pytest

from migen import *
from migen.fhdl import verilog

from gateware.datapath   import *
from gateware.decimation import *
from gateware.trigger    import *

from common import *

pytestmark = pytest.mark.skipif(shutil.which("verilator") is None, reason="verilator not installed")

TB = """
`timescale 1ns/1ps
module tb;
    reg clk = 0, rst = 1;
    always #4 clk = ~clk;
    reg enable = 0;
    reg  [63:0]  raw = 0;
    wire         valid;
    wire [127:0] data;
    wire         trig;
    wire [3:0]   trig_off;
    wire [23:0]  trig_phase;
    reg  [63:0]  stimulus [0:65535];
    integer nwords, source, sh, n, mode, hires_shift, trig_type, trig_channel, lo, hi;
    integer i, f;
    datapath dut(
        .sys_clk(clk), .sys_rst(rst),
        .enable(enable), .raw(raw),
        .source_sel(source[1:0]), .sh(sh[1:0]), .decimation(n[23:0]), .mode(mode[1:0]),
        .hires_shift(hires_shift[4:0]), .trig_type(trig_type[2:0]), .trig_channel(trig_channel[1:0]),
        .trig_lo(lo[7:0]), .trig_hi(hi[7:0]), .stat_rst(1'b0),
        .source_valid(valid), .source_ready(1'b1), .source_payload_data(data),
        .source_payload_trig(trig), .source_payload_trig_off(trig_off), .source_payload_trig_phase(trig_phase)
    );
    always @(posedge clk) if (valid) $fdisplay(f, "%032x %d %d %d", data, trig, trig_off, trig_phase);
    initial begin
        if (!$value$plusargs("nwords=%d", nwords)) $finish;
        if (!$value$plusargs("source=%d", source)) $finish;
        if (!$value$plusargs("sh=%d", sh)) $finish;
        if (!$value$plusargs("n=%d", n)) $finish;
        if (!$value$plusargs("mode=%d", mode)) $finish;
        if (!$value$plusargs("hires_shift=%d", hires_shift)) $finish;
        if (!$value$plusargs("trig_type=%d", trig_type)) $finish;
        if (!$value$plusargs("trig_channel=%d", trig_channel)) $finish;
        if (!$value$plusargs("lo=%d", lo)) $finish;
        if (!$value$plusargs("hi=%d", hi)) $finish;
        $readmemh("stimulus.hex", stimulus);
        f = $fopen("output.txt", "w");
        repeat (4) @(posedge clk);
        rst <= 0;
        repeat (4) @(posedge clk);
        enable <= 1;
        for (i = 0; i < nwords; i = i + 1) begin
            raw <= stimulus[i];
            @(posedge clk);
        end
        repeat (16) @(posedge clk);
        $fclose(f);
        $finish;
    end
endmodule
"""

@pytest.fixture(scope="module")
def sim(tmp_path_factory):
    """Datapath converted to Verilog and compiled once with Verilator."""
    path = tmp_path_factory.mktemp("verilog")
    dut  = Datapath()
    ios  = {dut.enable, dut.raw, dut.source_sel, dut.sh, dut.decimation, dut.mode, dut.hires_shift,
        dut.trig_type, dut.trig_channel, dut.trig_lo, dut.trig_hi, dut.stat_rst,
        dut.source.valid, dut.source.ready, dut.source.data, dut.source.trig, dut.source.trig_off,
        dut.source.trig_phase}
    (path / "datapath.v").write_text(str(verilog.convert(dut, ios, name="datapath")))
    (path / "tb.v").write_text(TB)
    subprocess.run(["verilator", "--binary", "--timing", "-Wno-fatal", "-Wno-lint", "-Wno-style", "-O1",
        "--top-module", "tb", "-o", "sim", "tb.v", "datapath.v"], cwd=path, check=True,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return path

def run_verilog(path, raw_words, sh=0, n=1, mode=DECIMATION_SAMPLE, hires_shift=0, source=SOURCE_ADC,
    trig_type=TRIGGER_RISING, trig_channel=0, lo=-10, hi=10):
    assert len(raw_words) <= 65536
    (path / "stimulus.hex").write_text("\n".join(f"{w:016x}" for w in raw_words) + "\n")
    subprocess.run(["obj_dir/sim", f"+nwords={len(raw_words)}", f"+source={source}", f"+sh={sh}", f"+n={n}",
        f"+mode={mode}", f"+hires_shift={hires_shift}", f"+trig_type={trig_type}",
        f"+trig_channel={trig_channel}", f"+lo={lo & 0xff}", f"+hi={hi & 0xff}"],
        cwd=path, check=True, stdout=subprocess.DEVNULL)
    data, marks = [], []
    for i, line in enumerate((path / "output.txt").read_text().split("\n")):
        if not line:
            continue
        d, trig, off, phase = line.split()
        assert "x" not in d
        data += list(int(d, 16).to_bytes(16, "little"))
        if int(trig):
            marks.append((16*i + int(off), int(phase)))
    return data, marks

def check(sim, sh, n, mode, signal, trig_type=TRIGGER_RISING, lo=-10, hi=10):
    nch    = 1 << sh
    fbytes = nch if mode == DECIMATION_SAMPLE else 2*nch
    shift  = log2_int(n) if mode == DECIMATION_HIRES else 0
    frames = gen_frames(signal, (8 >> sh)*max(400, 40*n), sh, seed=n)
    data, marks = run_verilog(sim, frames_to_raw(frames, sh), sh=sh, n=n, mode=mode, hires_shift=shift,
        trig_type=trig_type, trig_channel=nch - 1, lo=lo, hi=hi)
    ref  = decimate(frames, sh, n, mode, shift)
    size = min(len(data), len(ref)//16*16)
    assert size >= len(ref) - 32
    assert data[:size] == ref[:size]
    hits  = trigger_hits([f[nch - 1] for f in frames], trig_type, lo, hi)
    marks = [(pos, phase) for pos, phase in marks if pos < size]
    assert len(hits) > 0 and len(marks) > 0
    for pos, phase in marks:
        assert (pos//fbytes)*n - phase in hits
    assert (marks[0][0]//fbytes)*n - marks[0][1] == hits[0]

@pytest.mark.parametrize("sh", [0, 1, 2])
@pytest.mark.parametrize("n",  [1, 3, 8, 37])
def test_sample(sim, sh, n):
    check(sim, sh, n, DECIMATION_SAMPLE, ["random", "sine", "noisy"][n % 3])

@pytest.mark.parametrize("sh",   [0, 1, 2])
@pytest.mark.parametrize("mode", [DECIMATION_PEAK, DECIMATION_HIRES])
@pytest.mark.parametrize("mult", [1, 4])
def test_groups(sim, sh, mode, mult):
    check(sim, sh, (8 >> sh)*mult, mode, "random" if mult == 1 else "sine")

@pytest.mark.parametrize("trig_type", [TRIGGER_FALLING, TRIGGER_BOTH, TRIGGER_ENTER, TRIGGER_EXIT])
def test_trigger_types(sim, trig_type):
    # Negative thresholds: signed comparisons.
    check(sim, 1, 1, DECIMATION_SAMPLE, "noisy", trig_type=trig_type, lo=-60, hi=-20)

def test_hires_large(sim):
    # Large decimation: the sum exceeds 24 bits before scaling (width of the intermediate results).
    n      = 1 << 16
    frames = [[100 if (i//n) % 2 == 0 else -128] for i in range(8*n)]
    data, marks = run_verilog(sim, frames_to_raw(frames, 0), n=n, mode=DECIMATION_HIRES, hires_shift=16, lo=-10, hi=10)
    assert data[:16] == [0x00, 100, 0x00, 0x80]*4
