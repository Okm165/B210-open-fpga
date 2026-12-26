#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Every tool and example on a real board, each step with the output it must show.
#
#   scripts/usage.sh [--tx]            # the board loaded and running (`just load`)
#
# Receive only, unless --tx: then also rf_tone, which drives the AD9361's
# transmitter at 2.45 GHz (licence-exempt) with the image holding the board's
# TX amplifiers off. Logs go to $OUT (default build/usage/<UTC>/), one per step;
# the last lines printed are a table, and the exit status is the number of
# failed steps. Nothing here writes outside $OUT except the radio's state: the
# last configuration applied stays on the chip.
#
# Environment: BIN (directory of b210, b210-radio, b210-live, b210-plot;
# default host/target/release), OUT, SECONDS_LIVE (default 2).
set -u
ROOT=$(cd "$(dirname "$0")/.." && pwd)
BIN=${BIN:-$ROOT/host/target/release}
OUT=${OUT:-$ROOT/build/usage/$(date -u +%Y%m%dT%H%M%SZ)}
SECONDS_LIVE=${SECONDS_LIVE:-2}
TX=0
[ "${1:-}" = "--tx" ] && TX=1
EX=$ROOT/host/b210/examples
PATH=$BIN:$PATH
mkdir -p "$OUT"
n=0 failed=0
TABLE=$OUT/table.txt
: > "$TABLE"

# step NAME PATTERN CMD...: run CMD (stdout+stderr to $OUT/NN-NAME.log); PASS when
# it exits 0 and its output matches the extended regex PATTERN.
step() {
    name=$1 want=$2
    shift 2
    n=$((n + 1))
    log=$OUT/$(printf %02d "$n")-$name.log
    "$@" > "$log" 2>&1
    rc=$?
    if [ $rc -eq 0 ] && grep -Eq -- "$want" "$log"; then
        verdict=PASS
    else
        verdict=FAIL failed=$((failed + 1))
    fi
    last=$(grep -Ev '^\s*$' "$log" | tail -n 1 | cut -c1-90)
    printf '%-4s %-26s exit %-3s %s\n' "$verdict" "$name" "$rc" "$last" | tee -a "$TABLE"
}

for b in b210 b210-radio b210-live b210-plot; do
    [ -x "$BIN/$b" ] || { echo "usage.sh: $BIN/$b missing (cargo build --release in host/)"; exit 64; }
done
b210 state 2>/dev/null | grep -q '^4:' || { echo "usage.sh: the board is not running an image (just load)"; exit 64; }

# the bus and the FPGA, on one channel then two
step apply-b20            'every poll succeeded'           b210-radio apply "$EX/cellular/b20.toml"
step rx-test-1ch-sc12     'rx-test PASSED'                 b210 rx-test --channels 1 --seconds 3
step rx-test-1ch-sc16     'rx-test PASSED'                 b210 rx-test --channels 1 --seconds 3 --format sc16
step loop-test-1ch        'loop-test PASSED'               b210 loop-test --channels 1 --seconds 3
step apply-reference      'every poll succeeded'           b210-radio apply "$EX/config.toml"
step rx-test-2ch          'rx-test PASSED'                 b210 rx-test --channels 2 --seconds 3
step capture-pattern-2ch  'rx lost 0, bad values 0'        b210 capture --source pattern --channels 2 --seconds 1 --out "$OUT/pattern.raw"
step capture-loopback-2ch 'rx lost 0, bad values 0'        b210 capture --source loopback --channels 2 --seconds 1 --out "$OUT/loopback.raw"
step register-read        '^42323130$'                     b210 read 0x000

# the AD9361's own test modes at its data port
step id                   'product id'                     b210-radio id
step test-tone            'ENOB 1[12]\.'                   sh -c "b210-radio test '$EX/cellular/b20.toml' tone && b210 capture --channels 1 --seconds 0.5 --out '$OUT/tone.raw'"
step test-prbs            '0 mismatches'                   sh -c "b210-radio test '$EX/cellular/b20.toml' prbs && b210 capture --channels 1 --seconds 1 --prbs --out '$OUT/prbs.raw'"

# the antenna: a capture, its analysis in every view, and every example configuration live
step capture-b20          'rx lost 0, bad values 0'        sh -c "b210-radio apply '$EX/cellular/b20.toml' > /dev/null && b210 capture --channels 1 --seconds 1 --out '$OUT/b20.raw'"
step sigmf-b20            '^SigMF valid'                   sh -c "python3 -I '$ROOT/host/b210/tests/sigmf/validate.py' '$ROOT/host/b210/tests/sigmf/sigmf-schema.json' '$OUT/b20_ch0.sigmf-meta' && echo 'SigMF valid (schema v1.2.6)'"
for v in report:REPORT spectrum:SPECTRUM waterfall:WATERFALL time:TIME hist:HISTOGRAM iq:I/Q; do
    step "plot-${v%%:*}"  "^${v#*:} "                       b210-plot "$OUT/b20_ch0.raw" --view "${v%%:*}"
done
for c in "$EX"/config.toml "$EX"/amateur/*.toml "$EX"/cellular/*.toml; do
    step "live-$(basename "$(dirname "$c")")-$(basename "$c" .toml)" ' 0 lost' b210-live "$c" --seconds "$SECONDS_LIVE"
done
step apply-from           'every poll succeeded'           b210-radio apply "$EX/cellular/b28.toml" --from "$EX/cellular/b20.toml"

# the Rust examples
step example-stream       ' lost 0, bad values 0'          sh -c "cd '$ROOT/host' && cargo run -q --release --example stream -- b210/examples/config.toml 3"
if [ $TX = 1 ]; then
    # the README's command: the reference config, ch1 left off by rf_tone
    step example-rf_tone  'dB per dB of gain'              sh -c "cd '$ROOT/host' && cargo run -q --release --example rf_tone -- b210/examples/config.toml"
fi
rm -f "$OUT"/*.raw

echo "$n steps, $failed failed; logs in $OUT"
exit "$failed"
