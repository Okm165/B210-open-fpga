#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
#
# scripts/formal.sh [NAME ...] - the SymbiYosys proofs in fpga/formal
# (default: all of them: gray_sync cdc_fifo packet_fifo). Each NAME.sby
# lists its tasks; every task must end PASS (a prove or a cover reached).
# Then each NAME's negative control: one deliberate error, put into a copy
# of the sources under build/formal/neg/NAME, which the same proof must
# FAIL (a proof that cannot fail proves nothing):
#   gray_sync    the property claimed at latency 3 (it is 4), task w16
#   cdc_fifo     w_full by the binary rule on Gray pointers (the top bit
#                alone inverted), task prove (no trace written: sby's
#                trace replay does not handle this multiclock design)
#   packet_fifo  the ROOM rule this tree replaced ((DEPTH - MAX) > MAX ?
#                DEPTH - MAX : MAX), task depth_eq_max as a BMC of depth 12
# NEG=0 skips the controls.
#
# Tools: yosys with yosys-abc (the `abc pdr` engine needs no other solver),
# SymbiYosys (`sby`), and for the bmc/cover tasks an SMT solver for
# yosys-smtbmc (yices-smt2, smtbmc's default).
#   - if `sby` is on PATH, it runs here;
#   - else, with FORMAL_IMAGE set, inside that container image, the
#     repository mounted at /work as scripts/build.sh mounts it.
# The synthesis image (container/Dockerfile) has yosys and yosys-abc but
# neither sby nor an SMT solver. SBY is Python (github.com/YosysHQ/sby, the
# tag matching the image's Yosys, `make install PREFIX=/opt/fpga`), yices 2
# builds with autoconf + gperf + libgmp: put both in a separate image stage
# or tag, so the image recorded with every bitstream does not change.
# Any YosysHQ OSS CAD Suite release has all of it: the proofs in
# docs/DESIGN.md were run as PATH=<suite>/bin:$PATH scripts/formal.sh with
# the 2026-12-26 release (Yosys 0.72+120).
# The .sby files name their files from the repository root, where this
# script runs them. Outputs go to build/formal/NAME_TASK/ (sby's own
# layout, one directory per task), the log to build/formal/NAME.log.
set -eu
cd "$(dirname "$0")/.."
NAMES=${*:-gray_sync cdc_fifo packet_fifo}
OUT=build/formal
mkdir -p "$OUT"

run() {   # name
  if command -v sby > /dev/null 2>&1; then
    sby -f --prefix "$OUT/$1" "fpga/formal/$1.sby"
  elif [ -n "${FORMAL_IMAGE:-}" ]; then
    "${CONTAINER:-podman}" run --rm -i --network=none --userns=keep-id -v "$PWD:/work:z" -w /work -e HOME=/work/build "$FORMAL_IMAGE" \
      sby -f --prefix "$OUT/$1" "fpga/formal/$1.sby"
  else
    echo "formal: no sby on PATH and no FORMAL_IMAGE (see this script's header)" >&2
    exit 2
  fi
}

# control NAME TASK FILE OLD NEW [SBY-SED]: FILE (under fpga/) with the
# one line OLD replaced by NEW, in a copy of fpga/rtl and fpga/formal; the
# .sby edited by SBY-SED; NAME's TASK must FAIL there
control() {
  dir=$OUT/neg/$1
  rm -rf "$dir"; mkdir -p "$dir/fpga"
  cp -r fpga/rtl fpga/formal "$dir/fpga/"
  python3 - "$dir/fpga/$3" "$4" "$5" <<'PY' || { echo "BAD   $1 control: not applied" ; return 1; }
import sys
p, old, new = sys.argv[1:]
s = open(p).read()
if s.count(old) != 1:
    sys.exit("control: %r found %d times in %s" % (old, s.count(old), p))
open(p, "w").write(s.replace(old, new))
PY
  [ -z "${6:-}" ] || sed -i "$6" "$dir/fpga/formal/$1.sby"
  if command -v sby > /dev/null 2>&1; then
    (cd "$dir" && sby -f --prefix out/"$1" "fpga/formal/$1.sby" "$2") > "$OUT/neg_$1.log" 2>&1 || true
  else
    "${CONTAINER:-podman}" run --rm -i --network=none --userns=keep-id -v "$PWD:/work:z" -w "/work/$dir" -e HOME=/work/build "$FORMAL_IMAGE" \
      sby -f --prefix out/"$1" "fpga/formal/$1.sby" "$2" > "$OUT/neg_$1.log" 2>&1 || true
  fi
  if grep -q "DONE (FAIL" "$OUT/neg_$1.log"; then
    echo "FAIL  $1 control, as it must  ($OUT/neg_$1.log)"
  else
    echo "BAD   $1 control did not fail  ($OUT/neg_$1.log)"; return 1
  fi
  grep -E "Assert failed|was asserted in frame|returned FAIL" "$OUT/neg_$1.log" | head -n 2 | sed 's/^/      /' || true
}

bad=0
for n in $NAMES; do
  [ -f "fpga/formal/$n.sby" ] || { echo "formal: no fpga/formal/$n.sby" >&2; exit 2; }
  if run "$n" > "$OUT/$n.log" 2>&1; then echo "PASS  $n"; else echo "FAIL  $n  ($OUT/$n.log)"; bad=1; fi
  grep -E "DONE \((PASS|FAIL|ERROR|UNKNOWN)" "$OUT/$n.log" | sed 's/^/      /' || true
done

[ "${NEG:-1}" = 0 ] && exit $bad
for n in $NAMES; do
  case $n in
    gray_sync) control gray_sync w16 formal/gray_sync_props.sv \
      "assert (b == g2b(h4));" "assert (b == g2b(h3));" || bad=1 ;;
    cdc_fifo) control cdc_fifo prove rtl/cdc_fifo.v \
      "assign w_full = wp_g == {~rp_g2[AW:AW-1], rp_g2[AW-2:0]};" \
      "assign w_full = wp_g == {~rp_g2[AW], rp_g2[AW-1:0]};" \
      "s/^multiclock on\$/multiclock on\nvcd off/" || bad=1 ;;
    packet_fifo) control packet_fifo depth_eq_max rtl/packet_fifo.v \
      "localparam ROOM  = (DEPTH - MAX) >= MAX ? (DEPTH - MAX) : (DEPTH - MAX + 1);" \
      "localparam ROOM  = (DEPTH - MAX) > MAX ? (DEPTH - MAX) : MAX;" \
      "s/^depth_eq_max: mode prove\$/depth_eq_max: mode bmc\ndepth_eq_max: depth 12/; s/^depth_eq_max: abc pdr\$/depth_eq_max: smtbmc yices/" || bad=1 ;;
  esac
done
exit $bad
