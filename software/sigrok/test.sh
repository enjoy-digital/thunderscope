#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause
#
# Tests of the litex-thunderscope libsigrok driver with the locally built sigrok-cli (./build.sh)
# and the simulated device of libthunderscope (no hardware needed).
#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
#
# Usage: ./test.sh [-v]     Exit code: 0 when all the tests pass.
#
# The simulated device outputs (amplitude 0.3V): CH1 1MHz sine, CH2 2MHz square, CH3 3MHz triangle,
# CH4 4MHz sawtooth. The captures are saved to .sr files (srzip) and checked by check_sr.py.

HERE=$(cd "$(dirname "$0")" && pwd)
PREFIX=$HERE/build/install
CLI=$PREFIX/bin/sigrok-cli
CHECK="python3 $HERE/check_sr.py"
DRIVER=litex-thunderscope
VERBOSE=
[ "$1" = "-v" ] && VERBOSE=1

if [ ! -x "$CLI" ]; then
    echo "error: $CLI not found, run ./build.sh first." >&2
    exit 1
fi
LD_LIBRARY_PATH="$PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export LD_LIBRARY_PATH
unset THUNDERSCOPE_DEVICE

TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

pass=0
fail=0

ok() { pass=$((pass + 1)); echo "PASS: $1"; }
ko() {
    fail=$((fail + 1)); echo "FAIL: $1"
    [ -f "$TMP/out" ] && sed 's/^/    /' "$TMP/out"
}

# check <name> <command...>: passes when the command succeeds (output: $TMP/out).
check() {
    name=$1; shift
    if "$@" > "$TMP/out" 2>&1; then
        ok "$name"
        [ -n "$VERBOSE" ] && sed 's/^/    /' "$TMP/out"
    else
        ko "$name"
    fi
    return 0
}

# expect <name> <pattern>...: all the patterns are in the output of the previous command ($TMP/log).
expect() {
    name=$1; shift
    for pattern in "$@"; do
        if ! grep -q -e "$pattern" "$TMP/log"; then
            echo "missing: $pattern" > "$TMP/out"; cat "$TMP/log" >> "$TMP/out"
            ko "$name"
            return 0
        fi
    done
    ok "$name"
}

# capture <conn> <sigrok-cli arguments...>: capture to $TMP/capture.sr (log: $TMP/log).
capture() {
    conn=$1; shift
    rm -f "$TMP/capture.sr"
    timeout 60 "$CLI" -d "$DRIVER:conn=$conn" "$@" -o "$TMP/capture.sr" > "$TMP/log" 2>&1
}

# capture_check <name> <check_sr.py arguments> -- <conn> <sigrok-cli arguments...>
capture_check() {
    name=$1; shift
    args=
    while [ "$1" != "--" ]; do args="$args $1"; shift; done
    shift
    if ! capture "$@"; then
        cp "$TMP/log" "$TMP/out"; ko "$name (sigrok-cli failed)"
        return 0
    fi
    # shellcheck disable=SC2086
    check "$name" $CHECK "$TMP/capture.sr" $args
}

echo "== Driver/device"

"$CLI" -L > "$TMP/log" 2>&1
expect "driver registered (-L)" "$DRIVER"

"$CLI" -d "$DRIVER:conn=sim" --scan > "$TMP/log" 2>&1
expect "scan (conn=sim)" "$DRIVER:conn=sim - LiteX Thunderscope" "with 4 channels: CH1 CH2 CH3 CH4"

THUNDERSCOPE_DEVICE=sim "$CLI" -d "$DRIVER" --scan > "$TMP/log" 2>&1
expect "scan (THUNDERSCOPE_DEVICE=sim)" "LiteX Thunderscope"

"$CLI" -d "$DRIVER:conn=/dev/does-not-exist" --scan > "$TMP/log" 2>&1
if grep -q "LiteX Thunderscope" "$TMP/log"; then
    cp "$TMP/log" "$TMP/out"; ko "scan (no device)"
else
    ok "scan (no device)"
fi

"$CLI" -d "$DRIVER:conn=sim" --show > "$TMP/log" 2>&1
expect "show (device options)" "Oscilloscope" "continuous" "samplerate" "250 MHz" "limit_samples" "limit_time" \
    "limit_frames" "triggersource: OFF (current), CH1, CH2, CH3, CH4" "triggerslope: r (current), f, e" \
    "triggerlevel" "captureratio" "peakdetection" "averaging" "num_vdiv"

"$CLI" -d "$DRIVER:conn=sim" --channels CH1 --show > "$TMP/log" 2>&1
expect "show (1 channel: 1GS/s)" "1 GHz"

"$CLI" -d "$DRIVER:conn=sim" -g CH3 --show > "$TMP/log" 2>&1
expect "show (channel group options)" "vdiv" "100 mV (current)" "1 V" "coupling: DC (current), AC" "offset" "probe_factor"

"$CLI" -d "$DRIVER:conn=sim" --get num_vdiv > "$TMP/log" 2>&1
expect "get num_vdiv" "^8$"

echo "== Captures"

capture_check "1 channel, 10000 samples, 100MS/s" --channels CH1 --samples 10000 --samplerate 100000000 --signals -- \
    sim --channels CH1 --samples 10000 --config samplerate=100m
capture_check "1 channel, 1GS/s" --channels CH1 --samples 100000 --samplerate 1000000000 --signals -- \
    sim --channels CH1 --samples 100000 --config samplerate=1g
capture_check "2 channels, 10000 samples" --channels CH1,CH2 --samples 10000 --samplerate 50000000 --signals -- \
    sim --channels CH1,CH2 --samples 10000 --config samplerate=50m
capture_check "2 channels (CH2,CH4)" --channels CH2,CH4 --samples 10000 --samplerate 50000000 --signals -- \
    sim --channels CH2,CH4 --samples 10000 --config samplerate=50m
capture_check "3 channels (CH1,CH2,CH4)" --channels CH1,CH2,CH4 --samples 10000 --samplerate 50000000 --signals -- \
    sim --channels CH1,CH2,CH4 --samples 10000 --config samplerate=50m
capture_check "4 channels, 10000 samples" --channels CH1,CH2,CH3,CH4 --samples 10000 --samplerate 50000000 --signals -- \
    sim --samples 10000 --config samplerate=50m
capture_check "4 channels, 3000000 samples (several reads)" --channels CH1,CH2,CH3,CH4 --samples 3000000 \
    --samplerate 250000000 --signals -- \
    sim --samples 3000000 --config samplerate=250m
capture_check "limit_time (2ms at 5MS/s)" --channels CH1 --samples 10000 --samplerate 5000000 -- \
    sim --channels CH1 --time 2 --config samplerate=5m
capture_check "unavailable sample rate (100MS/s, 4 channels -> 125MS/s)" --channels CH1,CH2,CH3,CH4 --samples 10000 \
    --samplerate 125000000 --signals -- \
    sim --samples 10000 --config samplerate=100m
capture_check "sim options (conn=sim/freq=2e6,amp=0.1)" --channels CH1 --samples 10000 --freq 2e6 --amp 0.1 -- \
    sim/freq=2e6,amp=0.1 --channels CH1 --samples 10000 --config samplerate=100m

echo "== Channel settings"

# 20mV/div: 160mV requested, the 0.3V sine is clipped at about +/-90mV.
capture_check "vdiv (20mV/div: clipped)" --channels CH1 --samples 10000 --max 0.06:0.13 --min=-0.13:-0.06 -- \
    sim --channels CH1 --samples 10000 --config samplerate=100m --config channel_group=CH1:vdiv=20mV
capture_check "vdiv (1V/div)" --channels CH1 --samples 10000 --amp 0.3 --freq 1e6 -- \
    sim --channels CH1 --samples 10000 --config samplerate=100m --config channel_group=CH1:vdiv=1V
capture_check "coupling DC (0.2V DC + 0.1V sine)" --channels CH1 --samples 10000 --mean 0.17:0.23 -- \
    sim/dc=0.2,amp=0.1 --channels CH1 --samples 10000 --config samplerate=100m --config channel_group=CH1:coupling=DC
capture_check "coupling AC (0.2V DC + 0.1V sine)" --channels CH1 --samples 10000 --mean=-0.03:0.03 -- \
    sim/dc=0.2,amp=0.1 --channels CH1 --samples 10000 --config samplerate=100m --config channel_group=CH1:coupling=AC
# The offset moves the window of the ADC, not the voltages: 20mV/div around 0.25V.
capture_check "offset (20mV/div around 0.25V)" --channels CH1 --samples 10000 --max 0.3:0.36 --min 0.12:0.19 -- \
    sim --channels CH1 --samples 10000 --config samplerate=100m --config channel_group=CH1:vdiv=20mV:offset=0.25
capture_check "probe_factor (x10, 1V/div)" --channels CH1 --samples 10000 --amp 3.0 -- \
    sim --channels CH1 --samples 10000 --config samplerate=100m --config channel_group=CH1:probe_factor=10:vdiv=1V

echo "== Modes"

capture_check "peak detection (min/max pairs)" --channels CH1 --samples 10000 --samplerate 50000000 --amp 0.3 --peak -- \
    sim --channels CH1 --samples 10000 --config samplerate=50m:peakdetection=on
capture_check "averaging (hires)" --channels CH1,CH2 --samples 10000 --samplerate 31250000 --signals -- \
    sim --channels CH1,CH2 --samples 10000 --config samplerate=31250000:averaging=on

echo "== Trigger"

capture_check "trigger rising, CH1, 0.1V, 30% pre-trigger" --channels CH1 --samples 1000 --trigger 300:r:0.1 -- \
    sim --channels CH1 --samples 1000 -l 4 \
    --config samplerate=100m:triggersource=CH1:triggerslope=r:triggerlevel=0.1:captureratio=30
expect "trigger rising: SR_DF_TRIGGER packet" "Received SR_DF_TRIGGER"
capture_check "trigger falling, CH1, -0.1V, 50% pre-trigger" --channels CH1 --samples 1000 --trigger 500:f:-0.1 -- \
    sim --channels CH1 --samples 1000 -l 4 \
    --config samplerate=100m:triggersource=CH1:triggerslope=f:triggerlevel=-0.1:captureratio=50
expect "trigger falling: SR_DF_TRIGGER packet" "Received SR_DF_TRIGGER"
capture_check "trigger on CH3 (4 channels), 10% pre-trigger" --channels CH1,CH2,CH3,CH4 --samples 2000 \
    --trigger 200:r:0.0:CH3 --signals -- \
    sim --samples 2000 -l 4 \
    --config samplerate=125m:triggersource=CH3:triggerslope=r:triggerlevel=0:captureratio=10
expect "trigger on CH3: SR_DF_TRIGGER packet" "Received SR_DF_TRIGGER"
capture_check "trigger, no pre-trigger" --channels CH1 --samples 1000 --trigger 0:r:0.1 -- \
    sim --channels CH1 --samples 1000 --config samplerate=100m:triggersource=CH1:triggerlevel=0.1
capture_check "trigger, 3 frames" --channels CH1 --samples 3000 --trigger 500:r:0.1 --trigger 1500:r:0.1 \
    --trigger 2500:r:0.1 -- \
    sim --channels CH1 --samples 1000 --frames 3 \
    --config samplerate=100m:triggersource=CH1:triggerlevel=0.1:captureratio=50
capture_check "untriggered capture: no SR_DF_TRIGGER" --channels CH1 --samples 1000 -- \
    sim --channels CH1 --samples 1000 -l 4
if grep -q "Received SR_DF_TRIGGER" "$TMP/log"; then
    cp "$TMP/log" "$TMP/out"; ko "untriggered capture: no trigger packet"
else
    ok "untriggered capture: no trigger packet"
fi

capture sim --channels CH2 --samples 1000 --config triggersource=CH1
if [ $? -ne 0 ] || grep -q "not enabled" "$TMP/log"; then
    ok "trigger source not enabled: rejected"
else
    cp "$TMP/log" "$TMP/out"; ko "trigger source not enabled: rejected"
fi

echo "== Continuous/stop"

# Real-time simulated device, stopped by SIGINT after 2s: about 2s of samples.
# (stdin: a pipe that stays open, sigrok-cli stops a continuous acquisition on any key/end of file).
rm -f "$TMP/capture.sr"
sleep 3 | timeout -s INT 2 "$CLI" -d "$DRIVER:conn=sim/realtime=1" --channels CH1 --continuous --config samplerate=5k \
    -o "$TMP/capture.sr" > "$TMP/log" 2>&1
check "continuous capture, stopped after 2s (5kS/s)" $CHECK "$TMP/capture.sr" --channels CH1 --samples 5000:11000 \
    --samplerate 5000

# Trigger that never fires (level out of the signal): the acquisition waits and can be stopped.
start=$(date +%s)
timeout -s INT 2 "$CLI" -d "$DRIVER:conn=sim/realtime=1" --channels CH1 --samples 1000 \
    --config samplerate=1m:triggersource=CH1:triggerlevel=0.4 -O analog > "$TMP/log" 2>&1
ret=$?
elapsed=$(($(date +%s) - start))
if [ $ret -eq 124 ] && [ $elapsed -le 4 ] && ! grep -q "CH1:" "$TMP/log"; then
    ok "trigger not fired: waits, stops on SIGINT"
else
    echo "ret=$ret elapsed=${elapsed}s" > "$TMP/out"; cat "$TMP/log" >> "$TMP/out"
    ko "trigger not fired: waits, stops on SIGINT"
fi

echo
echo "$pass passed, $fail failed."
[ $fail -eq 0 ]
