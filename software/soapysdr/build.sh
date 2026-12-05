#!/bin/sh
# SPDX-License-Identifier: BSD-2-Clause
#
# Builds the Thunderscope SoapySDR module to build/ (no install, no root).
#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>

set -e

HERE=$(cd "$(dirname "$0")" && pwd)

# libthunderscope (static, -fPIC: linked in the module).
make -C "$HERE/../user" libthunderscope/libthunderscope.a libthunderscope/libthunderscope.so

cmake -S "$HERE" -B "$HERE/build" -DCMAKE_BUILD_TYPE=Release "$@"
cmake --build "$HERE/build" -j"$(nproc 2>/dev/null || echo 2)"

echo
echo "Module: $HERE/build/libSoapyThunderscope.so"
echo "Use   : export SOAPY_SDR_PLUGIN_PATH=$HERE/build"
