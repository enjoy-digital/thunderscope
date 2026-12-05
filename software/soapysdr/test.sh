#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause
#
# Tests of the Thunderscope SoapySDR module (built by build.sh) on the simulated device:
# SoapySDRUtil --find/--probe/--rate, test_soapy.py (SoapySDR Python bindings) and test_gnuradio.py
# (GNU Radio Soapy source, when installed).
#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>

HERE=$(cd "$(dirname "$0")" && pwd)
LOG=$(mktemp)
trap 'rm -f "$LOG"' EXIT

export SOAPY_SDR_PLUGIN_PATH="$HERE/build"
failures=0

result() { # name status
    if [ "$2" -eq 0 ]; then
        printf '%-44s ok\n' "$1"
    else
        printf '%-44s FAILED\n' "$1"
        sed 's/^/    | /' "$LOG" | tr '\r' '\n' | tail -n 30
        failures=$((failures + 1))
    fi
}

# Runs a command with its output in $LOG (SoapySDRUtil always exits with 0: the output is checked).
run() { "$@" > "$LOG" 2>&1; }

if [ ! -f "$HERE/build/libSoapyThunderscope.so" ]; then
    echo "Module not built: run ./build.sh first."
    exit 1
fi

# Module -------------------------------------------------------------------------------------------

run SoapySDRUtil --info
grep -q "$HERE/build/libSoapyThunderscope.so" "$LOG" && grep -q "Available factories.*thunderscope" "$LOG"
result "module loaded (--info)" $?

run SoapySDRUtil --check=thunderscope
grep -q "PRESENT" "$LOG"
result "driver present (--check)" $?

# Discovery ----------------------------------------------------------------------------------------

run SoapySDRUtil --find="driver=thunderscope,device=sim"
grep -q "driver = thunderscope" "$LOG" && grep -q "device = sim" "$LOG" && grep -q "serial = " "$LOG"
result "find device=sim" $?

# Options of the simulated device: separated by ';' (',' separates the SoapySDR arguments).
run SoapySDRUtil --find="driver=thunderscope,device=sim:signal=square;freq=2e6"
grep -q "device = sim:signal=square;freq=2e6" "$LOG"
result "find device=sim:signal=square;freq=2e6" $?

run SoapySDRUtil --find="driver=thunderscope,device=sim:bogus=1"
grep -q "No devices found" "$LOG"
result "find invalid simulated device: nothing" $?

# The simulated device is only found when explicitly requested (a board can be found here).
run SoapySDRUtil --find="driver=thunderscope"
! grep -q "device = sim" "$LOG"
result "find without device: no simulated device" $?

run SoapySDRUtil --find="driver=thunderscope,device=/dev/does-not-exist"
grep -q "No devices found" "$LOG"
result "find missing device: nothing" $?

# Probe --------------------------------------------------------------------------------------------

run SoapySDRUtil --probe="driver=thunderscope,device=sim"
status=0
for pattern in "driver=thunderscope" "hardware=Thunderscope" "ident=Thunderscope" "dna=" \
    "Channels: 4 Rx, 0 Tx" "RX Channel 3" "Native format: S8 \[full-scale=128\]" \
    "Stream formats: S8, S16, F32, CS8, CS16, CF32" "Antennas: DC, AC" "RANGE gain range: \[0, 60\] dB" \
    "Sample rates: \[0.0002, 1000\] MSps" "Filter bandwidths: 20, 100, 200, 350, 650, 750, 900 MHz" "key=range" "key=offset" \
    "key=coupling" "key=probe" "fpga_temp" "adc_power_good"; do
    if ! grep -q -- "$pattern" "$LOG"; then
        echo "    probe: '$pattern' not found"
        status=1
    fi
done
result "probe device=sim" $status

# Rate (real-time simulated device) ----------------------------------------------------------------

# SoapySDRUtil --rate runs until interrupted and prints the measured rate every 5s.
rate_test() { # name channels rate(S/s) expected(Msps)
    (timeout -s INT 7 SoapySDRUtil --args="driver=thunderscope,device=sim:realtime=1" --rate="$3" \
        --channels="$2" --direction=RX > "$LOG" 2>&1)
    measured=$(tr '\r' '\n' < "$LOG" | sed -n 's/.*[^0-9.]\([0-9.]*\) Msps.*/\1/p' | tail -n 1)
    echo "$measured $4" | awk '{ exit !($1 > 0.97 * $2 && $1 < 1.03 * $2) }' &&
        ! grep -q -i -e "error" -e "overflow" -e "timeout" "$LOG"
    result "$1 (measured: ${measured:-none} Msps)" $?
}
rate_test "rate 10MS/s, 1 channel"   "0"          10e6 10
rate_test "rate 5MS/s, 4 channels"   "0, 1, 2, 3" 5e6  5

# Streaming/configuration (Python) -----------------------------------------------------------------

if ! python3 -c "import SoapySDR, numpy" 2> /dev/null; then
    echo "SoapySDR Python bindings (python3-soapysdr) and numpy are required for the streaming tests."
    failures=$((failures + 1))
else
    SOAPY_SDR_LOG_LEVEL=WARNING python3 "$HERE/test_soapy.py" > "$LOG" 2>&1
    status=$?
    sed 's/^/  /' "$LOG" | cut -c1-140
    [ $status -ne 0 ] && : > "$LOG"
    result "python streaming tests" $status
fi

# GNU Radio Soapy source (when gr-soapy is installed) ---------------------------------------------

if python3 -c "from gnuradio import soapy" 2> /dev/null; then
    SOAPY_SDR_LOG_LEVEL=WARNING python3 "$HERE/test_gnuradio.py" > "$LOG" 2>&1
    status=$?
    sed 's/^/  /' "$LOG" | cut -c1-140
    [ $status -ne 0 ] && : > "$LOG"
    result "GNU Radio soapy source tests" $status
else
    printf '%-44s skipped (gr-soapy not installed)\n' "GNU Radio soapy source tests"
fi

echo
if [ $failures -ne 0 ]; then
    echo "$failures test(s) FAILED"
    exit 1
fi
echo "All tests passed"
