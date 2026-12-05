#!/bin/sh
# Tools on the simulated device.
set -e
cd "$(dirname "$0")/.."
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT

echo "== thunderscope_util"
./thunderscope_util -d sim info  | grep -q "simulation"
./thunderscope_util -d sim check | tail -1 | grep -q "^OK"
./thunderscope_util -d sim bench 0.5 | tail -1 | grep -q " 0 errors"
./thunderscope_util -d sim:freq=10e6 freq | grep "CH1" | grep -q "10.00"
./thunderscope_util -d sim:signal=dc,errors=1 cal "$T/cal.txt" | grep -q "Calibration saved"
grep -q "^channel 3 gain" "$T/cal.txt"

echo "== thunderscope_record"
./thunderscope_record -d sim -n 100000 --source ramp "$T/ramp.bin" 2> /dev/null
python3 -c "
import sys
d = open('$T/ramp.bin', 'rb').read()
assert len(d) == 100000 and d == bytes(i & 0xff for i in range(100000))"
./thunderscope_record -d sim -c 1,2 -r 50M -n 2000 -t rising --level 0.1 --pre 500 "$T/a.csv" 2> /dev/null
python3 -c "
rows = [l.split(',') for l in open('$T/a.csv').read().split()]
assert rows[0] == ['time', 'ch1', 'ch2'] and len(rows) == 2001
assert abs(float(rows[501][0])) < 2e-8 and float(rows[500][1]) < 0.11 <= float(rows[501][1]) + 0.01"
./thunderscope_record -d sim -r 1M -n 10000 -m hires "$T/a.wav" 2> /dev/null
test "$(stat -c %s "$T/a.wav")" = 20044
./thunderscope_record -d sim -c 1-4 -r 10M -n 5000 -t falling "$T/b.sigmf" 2> /dev/null
test "$(stat -c %s "$T/b.sigmf-data")" = 20000
python3 -c "
import json
m = json.load(open('$T/b.sigmf-meta'))
assert m['global']['core:num_channels'] == 4 and m['global']['core:datatype'] == 'ri8'"

echo "== thunderscope_scpi"
PORT=$((20000 + $$ % 20000))
./thunderscope_scpi -d sim -p $PORT 2> /dev/null &
PID=$!
sleep 0.3
python3 - $PORT <<'PY'
import socket, struct, sys
s = socket.create_connection(("127.0.0.1", int(sys.argv[1]))); f = s.makefile("rwb", buffering=0)
def cmd(c): f.write((c + "\n").encode())
def ask(c): cmd(c); return f.readline().decode().strip()
assert "Thunderscope" in ask("*IDN?")
for c in [":CHAN2:DISP ON", ":ACQ:SRAT 50M", ":ACQ:POIN 2000", ":TRIG:MODE NORM", ":TRIG:SLOP POS",
          ":TRIG:LEV 0.1", ":TRIG:POS 500", ":SING", ":WAV:FORM REAL"]:
    cmd(c)
assert ask(":ACQ:STAT?") == "1,0,2000"
pre = [float(v) for v in ask(":WAV:PRE?").split(",")]
assert pre[0] == 2000 and abs(pre[1] - 2e-8) < 1e-12 and abs(pre[2] + 1e-5) < 1e-7
cmd(":WAV:DATA?")
n = int(f.read(int(f.read(2)[1:2]))); d = b""
while len(d) < n: d += f.read(n - len(d))
f.readline()
v = struct.unpack("<%df" % (n // 4), d)
assert len(v) == 2000 and v[499] < 0.11 and v[500] >= 0.09
assert ask(":SYST:ERR?").startswith("0,")
cmd(":BOGUS"); assert ask(":SYST:ERR?").startswith("-113")
PY
kill $PID
echo "Tools: OK"
