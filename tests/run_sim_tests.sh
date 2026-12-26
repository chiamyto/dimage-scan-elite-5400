#!/bin/bash
# End-to-end tests of dse5400 CLI against the built-in FS-V4 simulator.
set -u
cd "$(dirname "$0")/.."
BIN=./build/dse5400
OUT=$(mktemp -d)
trap 'rm -rf "$OUT"' EXIT
export DSE5400_TIME_SCALE=0.002 DSE5400_NO_CACHE=1
FW=${DSE5400_FIRMWARE:-}
PY=${PYTHON:-python3}
IC="$PY tests/imgcheck.py"
HAS_SIPS=0
command -v sips >/dev/null 2>&1 && HAS_SIPS=1
pass=0; failn=0

run() { # name expected-size command...
    local name=$1 size=$2; shift 2
    local trace=$OUT/$name.trace
    if DSE5400_SIM_TRACE=$trace "$BIN" --sim ${FW:+--firmware "$FW"} -q "$@" >"$OUT/$name.log" 2>&1; then
        local v; v=$(grep -c VIOLATION "$trace" || true)
        if [ "$v" != 0 ]; then
            echo "FAIL $name: $v protocol violations"
            grep VIOLATION "$trace" | head -5 | sed 's/^/     /'
            failn=$((failn+1))
            return
        fi
        if [ "$size" != - ]; then
            local f; f=$(ls "$OUT"/$name*.tiff "$OUT"/$name*.dng 2>/dev/null | head -1)
            local got; got=$($IC size "$f" 2>/dev/null || echo "")
            if [ "$got" != "$size" ]; then echo "FAIL $name: size '$got', expected '$size'"; failn=$((failn+1)); return; fi
        fi
        echo "ok   $name"; pass=$((pass+1))
    else
        echo "FAIL $name (exit $?):"; sed 's/^/     /' "$OUT/$name.log"; failn=$((failn+1))
    fi
}

check() { # name condition-command...
    local name=$1; shift
    if "$@"; then echo "ok   $name"; pass=$((pass+1)); else echo "FAIL $name"; failn=$((failn+1)); fi
}
gt() { awk -v a="$1" -v b="$2" 'BEGIN { exit !(a > b) }'; }

# --- Core FS-V4 bring-up & geometry (5400 dpi, 675 dpi preview, 35mm only)
run info        -          info
run init        -          init
run preview     652x975    preview --focus 0 -o "$OUT/preview.tiff"
run crop5400    512x512    scan --dpi 5400 --focus 37 --area 1000,1000,512,512 -o "$OUT/crop5400.tiff"
run crop2700    640x480    scan --dpi 2700 --focus 37 --area 100,100,640,480 -o "$OUT/crop2700.tiff"
run dpi1350     1308x1950  scan --dpi 1350 --focus 37 -o "$OUT/dpi1350.tiff"
run dpi675      652x975    scan --dpi 675 --focus 37 -o "$OUT/dpi675.tiff"
run nega-def    652x975    -v scan --dpi 675 --film nega --focus 37 -o "$OUT/nega-def.tiff"
check nega-default-minolta grep -q "Minolta processing" "$OUT/nega-def.log"
run nega-raw    652x975    scan --dpi 675 --film nega --raw --bits 8 --focus 37 -o "$OUT/nega-raw.tiff"
check nega-raw-8bit eval '[ "$($IC bps "$OUT/nega-raw.tiff")" = 8 ]'
run nega-inv    652x975    scan --dpi 675 --film nega --invert --focus 37 -o "$OUT/nega-inv.tiff"
run bw675       652x975    scan --dpi 675 --film bw-nega --raw --focus 37 -o "$OUT/bw675.tiff"
run ms4         320x240    scan --dpi 2700 --samples 4 --focus 37 --area 100,100,320,240 -o "$OUT/ms4.tiff"
run rotate      975x652    scan --dpi 675 --focus 37 --rotate 90 -o "$OUT/rotate.tiff"
run frame3      652x975    scan --frame 3 --dpi 675 --focus 37 -o "$OUT/frame3.tiff"
run focus-keep  256x256    scan --dpi 2700 --focus keep --area 100,100,256,256 -o "$OUT/focus-keep.tiff"
run autofocus   -          autofocus --frame 2
run scanall     652x975    scan-all --dpi 675 --focus keep --frames 2 -o "$OUT/scanall"
check scanall-frames eval '[ -f "$OUT/scanall-2.tiff" ] && [ ! -e "$OUT/scanall-3.tiff" ]'
run eject       -          eject

DSE5400_SIM_SLIDE=1 run slide675 652x975 scan --dpi 675 --focus 37 -o "$OUT/slide675.tiff"
if DSE5400_SIM_TRACE=/dev/null "$BIN" --sim -q scan --dpi 675 --focus 37 --area=-8,0,40,40 -o "$OUT/neg.tiff" >/dev/null 2>&1; then
    echo "FAIL negative-area accepted"; failn=$((failn+1)); else echo "ok   negative-area-rejected"; pass=$((pass+1)); fi
if DSE5400_SIM_TRACE=/dev/null "$BIN" --sim -q scan --dpi 675 --focus 37 --area 1,0,1073741823,1 -o "$OUT/big.tiff" >/dev/null 2>&1; then
    echo "FAIL oversized-area accepted"; failn=$((failn+1)); else echo "ok   oversized-area-rejected"; pass=$((pass+1)); fi
if DSE5400_SIM_TRACE=/dev/null "$BIN" --sim -q scan-all --frames 7 -o "$OUT/x" >/dev/null 2>&1; then
    echo "FAIL frames-7 accepted"; failn=$((failn+1)); else echo "ok   frames-7-rejected"; pass=$((pass+1)); fi

# --- Grain Dissolver (auto/on/off) & IR cleaning + 4-ch RGBI + clean-ir + silver guard
run gd-on       256x256    -v scan --dpi 2700 --focus 37 --gd on --area 100,100,256,256 -o "$OUT/gd-on.tiff"
check gd-on-reported grep -q "gd on" "$OUT/gd-on.log"
run gd-off      256x256    -v scan --dpi 2700 --focus 37 --gd off --area 100,100,256,256 -o "$OUT/gd-off.tiff"
check gd-off-reported grep -q "gd off" "$OUT/gd-off.log"

DSE5400_SIM_DUST=1 run ir-norm 256x256 -v scan --dpi 5400 --focus 37 --ir normal --area 500,500,256,256 --save-mask "$OUT/ir-mask.tiff" --save-ir "$OUT/ir-side.tiff" -o "$OUT/ir-norm.tiff"
check ir-norm-gd-auto grep -q "gd on" "$OUT/ir-norm.log"
check ir-mask-written eval '[ "$($IC size "$OUT/ir-mask.tiff")" = 256x256 ] && [ "$($IC spp "$OUT/ir-mask.tiff")" = 1 ]'
check ir-side-written eval '[ "$($IC size "$OUT/ir-side.tiff")" = 256x256 ] && [ "$($IC bps "$OUT/ir-side.tiff")" = 16 ]'

DSE5400_SIM_DUST=1 run ir-rgbi 256x256 scan --dpi 5400 --focus 37 --rgbi --area 500,500,256,256 -o "$OUT/ir-rgbi.tiff"
check ir-rgbi-4ch eval '[ "$($IC spp "$OUT/ir-rgbi.tiff")" = 4 ] && [ "$($IC extrasamples "$OUT/ir-rgbi.tiff")" = 0 ]'
if "$BIN" -q clean-ir "$OUT/ir-rgbi.tiff" -o "$OUT/ir-cleaned.tiff" --ir strong --save-mask "$OUT/ir-clean-mask.tiff" >"$OUT/clean-ir.log" 2>&1; then
    check clean-ir-output eval '[ "$($IC size "$OUT/ir-cleaned.tiff")" = 256x256 ] && [ "$($IC spp "$OUT/ir-cleaned.tiff")" = 3 ] && [ "$($IC spp "$OUT/ir-clean-mask.tiff")" = 1 ]'
else
    echo "FAIL clean-ir:"; sed 's/^/     /' "$OUT/clean-ir.log"; failn=$((failn+1))
fi

DSE5400_SIM_SILVER=1 DSE5400_SIM_DUST=1 run ir-silver 256x256 -v scan --dpi 2700 --focus 37 --ir normal --area 100,100,256,256 -o "$OUT/ir-silver.tiff"
check ir-silver-guard grep -qi "silver" "$OUT/ir-silver.log"

# --- ICC profile embedding (MLTF5400p / MLTF5400n)
if [ -f profiles/MLTF5400p.icc ]; then
    check icc-posi-embedded eval '$IC profile "$OUT/crop5400.tiff" | grep -q "Posi Linear"'
    check icc-nega-embedded eval '$IC profile "$OUT/nega-def.tiff" | grep -q "Nega Input"'
    check icc-raw-linear    eval '$IC profile "$OUT/nega-inv.tiff" | grep -q "Linear"'
fi

# --- Offline Minolta convert (uses calibration cache in private DSE5400_SUPPORT_DIR)
mkdir -p "$OUT/support"
if DSE5400_SUPPORT_DIR="$OUT/support" DSE5400_NO_CACHE= "$BIN" --sim -q init >/dev/null 2>&1 &&
   DSE5400_SUPPORT_DIR="$OUT/support" "$BIN" -q convert "$OUT/bw675.tiff" --film bw-nega -o "$OUT/converted.tiff" >/dev/null 2>&1 &&
   [ "$($IC size "$OUT/converted.tiff")" = 652x975 ]; then
    echo "ok   offline-convert"; pass=$((pass+1))
else echo "FAIL offline-convert"; failn=$((failn+1)); fi

# --- Raw Linear DNG, multi-sample float, HDR, and Minolta DNG
run dng-raw     652x975    scan --dpi 675 --focus 37 --format dng -o "$OUT/dng-raw.dng"
info=$($IC dng "$OUT/dng-raw.dng"); echo "     $info"
check dng-structure grep -q "DNGVersion 1.4.0.0 photometric 34892 652x975 spp 3 bps 16 sampleformat 1 colormatrix yes" <<< "$info"
run dng-nega-raw 652x975   scan --dpi 675 --film nega --focus 37 --format dng -o "$OUT/dng-nega-raw.dng"
check dng-nega-default-raw grep -q "photometric 34892 652x975 spp 3 bps 16 sampleformat 1 colormatrix yes" <<< "$($IC dng "$OUT/dng-nega-raw.dng")"

DSE5400_SIM_NOISE=0.01 run dng-noisy 652x975 scan --dpi 675 --focus 37 --format dng -o "$OUT/dng-noisy.dng"
DSE5400_SIM_NOISE=0.01 run dng-ms4   320x240 scan --dpi 2700 --focus 37 --samples 4 --format dng --area 100,100,320,240 -o "$OUT/dng-ms4.dng"
check dng-float-format grep -q "bps 16 sampleformat 3" <<< "$($IC dng "$OUT/dng-ms4.dng")"

DSE5400_SIM_NOISE=0.01 DSE5400_SIM_SHIFT=0.5 run dng-hdr-shift 652x975 -v scan --dpi 675 --focus 37 --format dng --hdr -o "$OUT/dng-hdr-shift.dng"
sh=$(sed -n 's/.*offset \(-*[0-9.]*\) lines.*/\1/p' "$OUT/dng-hdr-shift.log")
echo "     HDR pass offset found $sh lines (simulated 0.5)"
check hdr-alignment eval "awk -v s=\"$sh\" 'BEGIN { s = s < 0 ? -s : s; exit !(s > 0.4 && s < 0.6) }'"

DSE5400_SIM_NOISE=0.01 run dng-hdr 652x975 -v scan --dpi 675 --focus 37 --format dng --hdr -o "$OUT/dng-hdr.dng"
nh=$($IC noise "$OUT/dng-raw.dng" "$OUT/dng-hdr.dng" 0.2 | cut -d' ' -f1)
nd=$($IC noise "$OUT/dng-raw.dng" "$OUT/dng-noisy.dng" 0.2 | cut -d' ' -f1)
echo "     HDR shadow noise $nd -> $nh"
check hdr-shadow-noise gt "$nd" "$(awk -v a="$nh" 'BEGIN{print a*2.5}')"

DSE5400_SIM_FILM=nega run mdng-nega 652x975 -v scan --film nega --minolta --dpi 675 --focus 37 --format dng -o "$OUT/mdng-nega.dng"
check mdng-profile grep -q "Minolta DNG" "$OUT/mdng-nega.log"
check deblur-cmd "$BIN" -q deblur "$OUT/mdng-nega.dng" --level low -o "$OUT/mdng-deblur.dng"

# --- Optional macOS sips decode checks
if [ "$HAS_SIPS" = 1 ]; then
    for f in dng-raw dng-hdr; do
        m=-1
        if sips -s format bmp "$OUT/$f.dng" --out "$OUT/$f.bmp" >/dev/null 2>&1; then
            m=$($IC mean "$OUT/$f.bmp")
        fi
        check "$f-decodes-on-macos" gt "$m" 0.2
    done
fi

# --- Quick Scan button (READ/SEND 0xA1)
if DSE5400_SIM_BUTTON=1 DSE5400_SIM_TRACE="$OUT/btn.trace" "$BIN" watch-button --sim --once >"$OUT/btn.log" 2>&1; then
    check watch-button-pressed grep -q "Quick Scan button pressed" "$OUT/btn.log"
    check watch-button-cleared grep -q "^CDB 2a 00 a1" "$OUT/btn.trace"
else
    echo "FAIL watch-button"; failn=$((failn+1))
fi

# --- Staged probe (--stage 1..5 --sim --yes)
for st in 1 2 3 4; do
    run "probe-s$st" - probe --sim --stage "$st" --yes --log "$OUT/probe-s$st.proto.log"
done
run probe-s5 512x512 probe --sim --stage 5 --yes --area 1000,1000,512,512 -o "$OUT/probe-s5.tiff" --rgbi --save-mask "$OUT/probe-s5-mask.tiff" --log "$OUT/probe-s5.proto.log"
check probe-s5-reg-stats grep -q "IR registration:" "$OUT/probe-s5.log"

# --- AirScan/eSCL server smoke check (--watch-button startup + capabilities)
DSE5400_SUPPORT_DIR="$OUT/escl-sup" "$BIN" --sim -q serve --port 18099 --local --watch-button >"$OUT/escl.log" 2>&1 &
SPID=$!
if $PY - <<'PYEOF'
import time, urllib.request
last = None
for _ in range(20):
    try:
        body = urllib.request.urlopen('http://localhost:18099/eSCL/ScannerCapabilities', timeout=2).read().decode()
        assert '5400' in body and 'ScannerCapabilities' in body, body[:200]
        raise SystemExit(0)
    except Exception as e:
        last = e
        time.sleep(0.25)
raise last
PYEOF
then
    echo "ok   escl-serve-smoke"; pass=$((pass+1))
else
    echo "FAIL escl-serve-smoke"; sed 's/^/     /' "$OUT/escl.log"; failn=$((failn+1))
fi
kill -TERM "$SPID" 2>/dev/null || true
wait "$SPID" 2>/dev/null || true

# --- Minolta preview cache reuse test
if [ -x ./build/minolta_cache ]; then
    if ./build/minolta_cache >/dev/null 2>&1; then
        echo "ok   minolta-cache"; pass=$((pass+1))
    else
        echo "FAIL minolta-cache"; failn=$((failn+1))
    fi
fi

# --- Autofocus convergence
if grep -q "best focus position:" "$OUT/autofocus.log"; then
    echo "ok   autofocus-converges"; pass=$((pass+1))
else
    echo "FAIL autofocus-converges:"; cat "$OUT/autofocus.log"; failn=$((failn+1))
fi

echo "$pass passed, $failn failed"
[ "$failn" = 0 ]
