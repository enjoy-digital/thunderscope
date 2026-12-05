#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause
#
# Builds libsigrok (with the litex-thunderscope driver) and sigrok-cli to a local prefix:
#   software/sigrok/build/install
#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
#
# Usage: ./build.sh            Only the litex-thunderscope and demo drivers (fast).
#        ALL_DRIVERS=1 ./build.sh   All the libsigrok drivers the installed libraries allow.
#        ./build.sh clean      Removes the build directory.
#
# Nothing is installed to the system. Needs: git, gcc, make, autoconf, automake, libtool,
# pkg-config, libglib2.0-dev, libzip-dev.

set -e

# Pinned versions. libsigrok 0.5.2: the libsigrok.so.4 of the distributions, so that a packaged
# PulseView can load this build (see README.md). The driver and the patch are written for this
# release (they do not apply as is to libsigrok master).
LIBSIGROK_URL=${LIBSIGROK_URL:-https://github.com/sigrokproject/libsigrok}
LIBSIGROK_REF=${LIBSIGROK_REF:-libsigrok-0.5.2}
LIBSIGROK_COMMIT=a6b07d7e28fe445afccf36922ef7d20e63e54fe6
SIGROK_CLI_URL=${SIGROK_CLI_URL:-https://github.com/sigrokproject/sigrok-cli}
# sigrok-cli: master of 2026-12 (after 0.7.2: several --config options, each one with its own
# channel_group=<name>, needed to set device and channel options in the same command).
SIGROK_CLI_COMMIT=f44dd91347e7ac797cefc23162b9fcf0b7329f1f
SIGROK_CLI_REF=${SIGROK_CLI_REF:-$SIGROK_CLI_COMMIT}

HERE=$(cd "$(dirname "$0")" && pwd)
USER_DIR=$HERE/../user
BUILD=$HERE/build
PREFIX=$BUILD/install
PATCH=$HERE/libsigrok-litex-thunderscope.patch
DRIVER=litex-thunderscope
JOBS=${JOBS:-$(nproc 2>/dev/null || echo 2)}

if [ "$1" = "clean" ]; then
    rm -rf "$BUILD"
    exit 0
fi

step() { printf '\n== %s\n' "$*"; }

# clone <url> <ref> <expected commit ("" to skip the check)> <directory>
clone() {
    if [ ! -d "$4/.git" ]; then
        git clone "$1" "$4" || {
            echo "error: could not clone $1 (network?)." >&2
            exit 1
        }
    fi
    git -C "$4" checkout -q "$2"
    commit=$(git -C "$4" rev-parse HEAD)
    if [ -n "$3" ] && [ "$commit" != "$3" ]; then
        echo "error: $4: $2 is $commit, expected $3." >&2
        exit 1
    fi
}

mkdir -p "$PREFIX/lib/pkgconfig" "$PREFIX/include"

# libthunderscope ---------------------------------------------------------------------------------
# Only the static library is installed to the prefix: it is linked into libsigrok.so, which then
# has no run-time dependency on libthunderscope.

step "libthunderscope"
make -C "$USER_DIR" libthunderscope/libthunderscope.a libthunderscope/libthunderscope.so
install -m 644 "$USER_DIR/libthunderscope/libthunderscope.a" "$PREFIX/lib"
install -m 644 "$USER_DIR/libthunderscope/thunderscope.h"    "$PREFIX/include"
sed "s|@PREFIX@|$PREFIX|" "$USER_DIR/libthunderscope/thunderscope.pc.in" > "$PREFIX/lib/pkgconfig/thunderscope.pc"

export PKG_CONFIG_PATH="$PREFIX/lib/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"

# libsigrok ---------------------------------------------------------------------------------------

step "libsigrok ($LIBSIGROK_REF)"
[ "$LIBSIGROK_REF" = "libsigrok-0.5.2" ] || LIBSIGROK_COMMIT=
clone "$LIBSIGROK_URL" "$LIBSIGROK_REF" "$LIBSIGROK_COMMIT" "$BUILD/libsigrok"
cd "$BUILD/libsigrok"

# Driver: build system patch (once) + sources (always: follows the edits of the driver).
if git apply --reverse --check "$PATCH" 2>/dev/null; then
    echo "Patch already applied."
else
    git apply "$PATCH"
    rm -f configure
fi
mkdir -p "src/hardware/$DRIVER"
for f in api.c protocol.c protocol.h; do
    cmp -s "$HERE/$DRIVER/$f" "src/hardware/$DRIVER/$f" || cp "$HERE/$DRIVER/$f" "src/hardware/$DRIVER/$f"
done

if [ -n "$ALL_DRIVERS" ]; then
    DRIVERS="--enable-all-drivers=yes"
else
    DRIVERS="--enable-all-drivers=no --enable-demo --enable-$DRIVER"
fi
CONFIG="--prefix=$PREFIX --disable-bindings $DRIVERS"
if [ ! -f configure ]; then
    ./autogen.sh
fi
if [ ! -f Makefile ] || [ "$(cat .ts_config 2>/dev/null)" != "$CONFIG" ]; then
    # shellcheck disable=SC2086
    ./configure $CONFIG
    echo "$CONFIG" > .ts_config
fi
grep -q '^#define HAVE_HW_LITEX_THUNDERSCOPE 1' config.h || {
    echo "error: the $DRIVER driver is not enabled (libthunderscope not found by pkg-config?)." >&2
    exit 1
}
make -j"$JOBS"
make install

# sigrok-cli --------------------------------------------------------------------------------------

step "sigrok-cli ($SIGROK_CLI_REF)"
[ "$SIGROK_CLI_REF" = "$SIGROK_CLI_COMMIT" ] || SIGROK_CLI_COMMIT=
clone "$SIGROK_CLI_URL" "$SIGROK_CLI_REF" "$SIGROK_CLI_COMMIT" "$BUILD/sigrok-cli"
cd "$BUILD/sigrok-cli"
if [ ! -f configure ]; then
    ./autogen.sh
fi
if [ ! -f Makefile ]; then
    # Protocol decoders are not needed for an oscilloscope (and need libsigrokdecode).
    ./configure --prefix="$PREFIX" --without-libsigrokdecode
fi
make -j"$JOBS"
make install

step "Done"
echo "sigrok-cli: LD_LIBRARY_PATH=$PREFIX/lib $PREFIX/bin/sigrok-cli -d $DRIVER:conn=sim --show"
