#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# build.sh - the FPGA (fpga/rtl, fpga/b210.xdc) -> FX3-loadable .bin.
#
#   scripts/build.sh                       build/fpga/b210.bin + b210.txt (`just build`)
#   NAME=try PARAMS="K=V" scripts/build.sh build/fpga/try.bin + try.txt
#
#   NAME     output name (default b210) -> build/fpga/$NAME.bin
#   PARAMS   "K=V ..." top-level parameter overrides.  BUILD_COMMIT defaults
#            to the first 8 hex digits of HEAD (as a decimal number)
#   ALLOW_TIMING_FAIL=1  still produce the image when a clock misses its
#            constraint; the build record says so.  For measurements only.
#   PNR_EXTRA="..."  extra nextpnr arguments, e.g. PNR_EXTRA="-o timing-opt=15".
#   Tools, paths and the container runtime: scripts/env.sh.
#
# Outputs of an earlier run under the same NAME are removed first, so a .bin
# that exists afterwards came from this run; what it was built from is
# recorded beside it in $NAME.txt.
#
# Flow: yosys (container image from container/Dockerfile) -> nextpnr-himbaechel
# (scripts/toolchain.sh, on the host) -> scripts/assemble.sh (frames/bit/bin).
# The host needs only the container runtime and the engine: every Python step
# runs in the image.
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/env.sh"
case "${1:-}" in -h|--help) sed -n '3,23p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;; esac
TOP=b210
XDC=fpga/b210.xdc
NAME="${NAME:-b210}"
OUT=build/fpga
LOGS=build/fpga/logs
cd "$ROOT"
SRCS="$(echo fpga/rtl/*.v)"
# What this image is built from is fixed now, before the first tool reads a
# file: the build takes hours and the repository moves on meanwhile.
HEAD="$(git rev-parse HEAD)"
SOURCE="$HEAD$([[ -z "$(git status --porcelain -- fpga scripts container)" ]] || echo ' + uncommitted changes')"
# The commit register: from git, never typed by hand.
[[ " ${PARAMS:-} " == *" BUILD_COMMIT="* ]] || PARAMS="BUILD_COMMIT=$((16#${HEAD:0:8}))${PARAMS:+ $PARAMS}"
for tool in "$NEXTPNR" "$CHIPDB"; do
  [[ -s "$tool" ]] || { echo "build: missing $tool (scripts/toolchain.sh engine builds it)" >&2; exit 2; }
done
[[ -d "$PRJXRAY_DB/kintex7" ]] || { echo "build: no prjxray database at $PRJXRAY_DB (scripts/toolchain.sh engine)" >&2; exit 2; }
"$CONTAINER" image inspect "$FPGA_IMAGE" > /dev/null 2>&1 \
  || { echo "build: no image $FPGA_IMAGE (scripts/toolchain.sh image)" >&2; exit 2; }
mkdir -p $OUT/synth $OUT/pnr $LOGS
rm -f $OUT/synth/$NAME.json $OUT/pnr/$NAME.fasm $OUT/$NAME.bin $OUT/$NAME.txt
CHP=""; for kv in $PARAMS; do CHP+="chparam -set ${kv%%=*} ${kv#*=} $TOP; "; done

fpga_run -- bash -c \
  "yosys -p 'read_verilog -I fpga/rtl $SRCS; $CHP synth_xilinx -flatten -abc9 -family xc7 -top $TOP; write_json $OUT/synth/$NAME.json' > $LOGS/$NAME-synth.log 2>&1" \
  || { tail -20 $LOGS/$NAME-synth.log; exit 1; }

# A fixed thread count: the router splits the device by it, so the routed
# result is a function of this number and must not follow the host.
THREADS=16
TFAIL=""; [[ "${ALLOW_TIMING_FAIL:-0}" == 1 ]] && TFAIL="--timing-allow-fail"
# shellcheck disable=SC2086  # PNR_EXTRA is a list of arguments
"$NEXTPNR" --device $PART --chipdb "$CHIPDB" --json $OUT/synth/$NAME.json --threads $THREADS \
  -o xdc=$XDC -o fasm=$OUT/pnr/$NAME.fasm $TFAIL ${PNR_EXTRA:-} > $LOGS/$NAME-pnr.log 2>&1 \
  || { grep -E "^ERROR|FAIL at" $LOGS/$NAME-pnr.log | tail -10; exit 1; }
# the routed result: the last report of each clock in the log
TIMING=$(grep -E "Max frequency for clock" $LOGS/$NAME-pnr.log | sed -E "s/^[A-Za-z]+: Max frequency for clock +//" \
  | awk -F"'" '{last[$2]=$0} END {for (c in last) print "timing   " last[c]}' | sort)
# Clock-domain crossings: nextpnr has no set_max_delay, it only reports the
# longest path of each.  The bounds are the set_max_delay lines of the XDC;
# a reported crossing without one is an error.  Runs in the image (its
# python3), so the host needs no Python for a build.
CROSSINGS=$(fpga_run -- python3 - "$XDC" "$LOGS/$NAME-pnr.log" <<'PY'
import re, sys
bounds = []                                  # (from edge or None, from clock, to clock, ns)
for line in open(sys.argv[1]):
    m = re.match(r'\s*set_max_delay\b.*?-(fall_|rise_)?from\s+\[get_clocks\s+(\S+?)\]'
                 r'.*?-to\s+\[get_clocks\s+(\S+?)\]\s+([0-9.]+)\s*$', line)
    if m:
        edge = {'fall_': 'negedge', 'rise_': 'posedge', None: None}[m.group(1)]
        bounds.append((edge, m.group(2), m.group(3), float(m.group(4))))
last = {}                                    # the routed report is the last one in the log
for line in open(sys.argv[2], errors='replace'):
    m = re.match(r'\w+: Max delay (posedge|negedge) (\S+)\s+-> (posedge|negedge) (\S+)\s*: +([0-9.]+) ns', line)
    if m:
        last[m.group(1, 2, 3, 4)] = float(m.group(5))
for (e1, c1, e2, c2), ns in sorted(last.items()):
    limit = [b[3] for b in bounds if b[1] == c1 and b[2] == c2 and b[0] in (None, e1)]
    verdict = 'FAIL: no set_max_delay for this crossing' if not limit else \
              ('PASS' if ns <= min(limit) else 'FAIL') + ' at %.2f ns' % min(limit)
    print("timing   crossing %s %s -> %s %s: %.2f ns (%s)" % (e1, c1, e2, c2, ns, verdict))
PY
)
[[ -z "$CROSSINGS" ]] || TIMING+=$'\n'"$CROSSINGS"
echo "$TIMING" | sed 's/^timing /  /'
if grep -q "crossing.*FAIL" <<< "$TIMING" && [[ "${ALLOW_TIMING_FAIL:-0}" != 1 ]]; then
  echo "build: a clock-domain crossing misses its bound" >&2; exit 1
fi

scripts/assemble.sh $OUT/pnr/$NAME.fasm $OUT/$NAME.bin
# The inputs another builder can compare: sources, pins, tool hashes.
{ echo "image    $(sha256sum $OUT/$NAME.bin | cut -d' ' -f1)"
  echo "design   $TOP ${PARAMS:-}"
  echo "xdc      $XDC"
  echo "source   $SOURCE"
  echo "nextpnr  $NEXTPNR_REV $(sha256sum "$NEXTPNR" | cut -c1-16) chipdb $(sha256sum "$CHIPDB" | cut -c1-16) threads $THREADS"
  echo "database $(git -C "$PRJXRAY_DB" rev-parse HEAD) patch $(git -C "$PRJXRAY_DB" diff | sha256sum | cut -c1-16)"
  echo "yosys    $(fpga_run -- yosys -V)"
  echo "tools    $FPGA_IMAGE $("$CONTAINER" image inspect -f '{{.Id}}' "$FPGA_IMAGE" | cut -c1-16)"
  echo "env      $(sha256sum scripts/env.sh | cut -c1-16)"
  [[ -z "${PNR_EXTRA:-}" ]] || echo "pnr opts $PNR_EXTRA"
  echo "$TIMING"
  echo "built    $(date -u +%Y-%m-%dT%H:%M:%SZ)"
} > $OUT/$NAME.txt
echo "built: $OUT/$NAME.bin  (record: $OUT/$NAME.txt)"
