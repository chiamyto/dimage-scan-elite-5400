#!/bin/bash
# Differential tests:
# 1. Protocol trace: scenario.txt against DS116E PowerPC MFSBaseLib (Unicorn)
#    and libdse5400 -> must produce IDENTICAL 0-byte diff traces.
# 2. AE/LUT kernels (when ORIGINAL_MFS is set): ae_diff.py and lut_diff.py
#    against DS116E CFMSupport/MFSLib.
#
#   ORIGINAL_BASE=/path/to/MFSBaseLib ORIGINAL_MFS=/path/to/MFSLib \
#       DSE5400_FIRMWARE=/path/to/DS_Elite5400.BIN tests/run_diff.sh
set -eu
abspath() { [ -n "$1" ] && echo "$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"; }
BASE=${ORIGINAL_BASE:-${ORIGINAL_LIB:-}}
LIB=$(abspath "${BASE:?set ORIGINAL_BASE to the extracted DS116E CFMSupport/MFSBaseLib}")
MFS=${ORIGINAL_MFS:-}
[ -n "$MFS" ] && MFS=$(abspath "$MFS")
FW=${DSE5400_FIRMWARE:-}
[ -n "$FW" ] && FW=$(abspath "$FW")
PY=${PYTHON:-python3}
cd "$(dirname "$0")/.."
"$PY" -c "import unicorn" 2>/dev/null || { echo "skipped: pip install unicorn"; exit 0; }

UNAME_S=$(uname -s)
if [ "$UNAME_S" = "Darwin" ]; then
    CC=${CC:-clang}
    SIMEXT=dylib
    EXTRA_LD="-framework IOKit -framework CoreFoundation -framework CoreGraphics -framework ApplicationServices -framework ImageIO -framework Accelerate -pthread -lm"
else
    CC=${CC:-gcc}
    SIMEXT=so
    EXTRA_LD="-D_GNU_SOURCE -pthread -lm"
fi

make -s build/libdse5400.a
"$CC" -O1 -ffp-contract=off -Iinclude -Isrc tests/diff/port_runner.c build/libdse5400.a $EXTRA_LD -o build/port_runner
"$CC" -shared -fPIC -O1 -Iinclude -Isrc -D_GNU_SOURCE src/sim.c tests/diff/simlib.c -lm -o "build/libsimx.$SIMEXT"

export DSE5400_SIM_FW_PENDING=1 DSE5400_TIME_SCALE=0.001 DSE5400_SIM_BUTTON=1
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
(cd tests/diff && ../../build/port_runner scenario.txt "$FW" > "$T/port.trace")
(cd tests/diff && "$PY" ppc_runner.py "$LIB" scenario.txt "$FW" > "$T/ppc.trace")
if diff -q "$T/port.trace" "$T/ppc.trace" >/dev/null; then
    echo "IDENTICAL: $(grep -c '^CMD' "$T/port.trace") scanner commands and $(grep -c '^IMG' "$T/port.trace") image reads match DS116E MFSBaseLib"
else
    diff -u "$T/ppc.trace" "$T/port.trace" | cut -c1-200 | head -80
    echo "MISMATCH"
    exit 1
fi

if [ -n "$MFS" ]; then
    CC="$CC" "$PY" tests/diff/ae_diff.py "$MFS"
    CC="$CC" "$PY" tests/diff/lut_diff.py "$MFS"
fi
