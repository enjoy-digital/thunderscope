#!/bin/sh
#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause
#
# Build here (Vivado), test on the machine that hosts the board.
#
#   scripts/remote.sh sync            Copy the software and the bitstream to the test machine.
#   scripts/remote.sh build           Build the kernel driver and the tools there.
#   scripts/remote.sh detect          Show the JTAG chain and the PCIe device.
#   scripts/remote.sh load            Load the bitstream over JTAG (volatile), then rescan PCIe (root; if the
#                                     device does not come back: warm reboot, see doc/HARDWARE.md).
#   scripts/remote.sh init            Load the kernel driver (root).
#   scripts/remote.sh test            Board checks: info, clock, lanes, self-check, bench, levels, freq.
#   scripts/remote.sh run <command>   Run a command in software/user there.
#
# Environment: TS_HOST (test machine, required), TS_DIR (default: thunderscope-litex), TS_FPGA_PART,
#              TS_SUDO_INI/TS_SUDO_INI_HOST/TS_SUDO_SECTION (see root() below),
#              TS_BIT (bitstream), TS_CABLE (openFPGALoader cable, default: digilent_hs2), TS_FPGA_ID (expected JTAG
#              IDCODE, default: 0x3631093: XC7A100T).

set -e

HOST=${TS_HOST:?set TS_HOST to the machine hosting the board}
DIR=${TS_DIR:-thunderscope-litex}
CABLE=${TS_CABLE:-digilent_hs2}
FPGA_ID=${TS_FPGA_ID:-0x3631093}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
BIT=${TS_BIT:-$ROOT/build/gateware/thunderscope.bit}

# Root on the test machine: asked by sudo, or, when TS_SUDO_INI is set, password read from this ini
# file ([$TS_SUDO_SECTION] sudo_password), on this machine or on $TS_SUDO_INI_HOST (ssh). The
# password is piped to sudo, never printed.
sudo_password() {
    [ -n "$TS_SUDO_INI" ] || return 0
    READ='import configparser, os, sys
ini = configparser.ConfigParser(); ini.read(os.path.expanduser(sys.argv[1]))
print(ini.get(sys.argv[2], "sudo_password", fallback=""))'
    if [ -n "$TS_SUDO_INI_HOST" ]; then
        ssh "$TS_SUDO_INI_HOST" "python3 -c '$READ' '$TS_SUDO_INI' '${TS_SUDO_SECTION:-default}'"
    else
        python3 -c "$READ" "$TS_SUDO_INI" "${TS_SUDO_SECTION:-default}"
    fi
}

root() {
    PW=$(sudo_password)
    if [ -n "$PW" ]; then
        printf '%s\n' "$PW" | ssh "$HOST" "sudo -S -p '' $1"
    else
        ssh -t "$HOST" "sudo $1"
    fi
}

cmd=$1
[ -n "$cmd" ] || { sed -n '8,18p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }
shift

case $cmd in
sync)
    ssh "$HOST" "mkdir -p $DIR/build/gateware"
    rsync -a --delete --exclude '*.o' --exclude '*.d' --exclude '*.a' --exclude '*.so' --exclude '*.ko' \
        --exclude 'build/' --exclude '__pycache__/' "$ROOT/software" "$HOST:$DIR/"
    [ ! -f "$BIT" ] || rsync -a "$BIT" "$HOST:$DIR/build/gateware/"
    ;;
build)
    # Clean build of the tools: the two machines clocks may differ (make would skip changed files).
    ssh "$HOST" "make -s -C $DIR/software/kernel && make -s -C $DIR/software/user clean && make -s -C $DIR/software/user"
    ;;
detect)
    ssh "$HOST" "openFPGALoader -c $CABLE --detect; lspci -d 10ee: -vv | grep -E '^[0-9a-f]|LnkSta:|Kernel driver'"
    ;;
load)
    # Only load when the cable is on the expected FPGA (other boards share the test machine).
    ID=$(ssh "$HOST" "openFPGALoader -c $CABLE --detect" | sed -n "s/^[[:space:]]*idcode *\\(0x[0-9a-f]*\\).*/\\1/p" | head -1)
    if [ "$(printf '%d' "$ID" 2> /dev/null)" != "$(printf '%d' "$FPGA_ID")" ]; then
        echo "JTAG chain: found '$ID', expected $FPGA_ID: not loading (set TS_FPGA_ID if the board has another FPGA)."
        exit 1
    fi
    ssh "$HOST" "openFPGALoader -c $CABLE ${TS_FPGA_PART:+--fpga-part $TS_FPGA_PART} $DIR/build/gateware/thunderscope.bit"
    root "python3 $DIR/software/rescan.py"
    ;;
rescan)
    root "python3 $DIR/software/rescan.py"
    ;;
init)
    root "sh -c 'cd $DIR/software/kernel && ./init.sh'"
    ;;
test)
    ssh "$HOST" "cd $DIR/software/user && ./thunderscope_util info && ./thunderscope_util clock && ./thunderscope_util adc_align &&
        ./thunderscope_util check && ./thunderscope_util bench 5 && ./thunderscope_util levels &&
        ./thunderscope_util freq"
    ;;
run)
    ssh "$HOST" "cd $DIR/software/user && $*"
    ;;
*)
    echo "Unknown command: $cmd"
    exit 1
    ;;
esac
