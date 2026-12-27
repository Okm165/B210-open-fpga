#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
#
# scripts/mutate.sh [JOBS] [FILTER] - how much of the RTL the benches hold
# down. Each mutant (scripts/mutate.py list) is one small textual change;
# it is applied to a copy of fpga/rtl and the benches that read that file
# are run against the copy. A mutant the benches still pass is a gap in
# them or an equivalent change; the run prints every survivor so it can be
# classified (a gap gets a test, an equivalent gets a note).
#
# JOBS defaults to the CPU count; FILTER is a grep pattern on the manifest
# line (file name, line number, operator class, ...) to run a subset; SAMPLE=K
# runs every K-th mutant of those (a cheap estimate); EXCLUDE is a grep
# pattern of manifest lines to leave out (EXCLUDE=b210.v skips the mutants
# whose only bench is the 15-minute end-to-end one). Cases run as
# fpga/tests/run.sh does, so LIMIT applies; each mutant's cases run one at
# a time (run.sh with JOBS=1), so at most JOBS simulations run at once.
#
# Verdicts: KILLED only when a bench gave a definite result (PASS or FAIL)
# other than the one its case states; a bench that printed a FAIL line and
# then ran out of time counts as FAIL (fpga/tests/run.sh), since it found an
# error. A mutant the simulator cannot build (NOBUILD) or that runs out of
# time without any FAIL line (TIMEOUT) proves nothing about the benches and
# is counted apart, neither killed nor survived; ERROR is any other run
# without a result. The last column of results.tsv is the mutant's wall
# time in seconds (every bench fails fast, so a kill costs only the time to
# the first error). RESUME=1 continues an interrupted run in build/mut:
# a mutant whose verdict file exists is not run again.
set -u
# sort as in the C locale: the same order of results on every host
LC_ALL=C; export LC_ALL
cd "$(dirname "$0")/.."
MUT=build/mut

# The bench(es) that read a file. A mutant is killed when any of them gives a
# result other than the one it states (run.sh's exit status).
benches() {
  case $1 in
    ad9361_io.v)   echo ad9361_io ;;
    b210.v)        echo b210 ;;
    cdc_fifo.v)    echo cdc_fifo ;;
    command.v)     echo command ;;
    events.v)      echo events ;;
    fx3_master.v|fx3_pads.v) echo fx3_master ;;
    gray_sync.v)   echo "sample_domain gray_sync" ;;
    packet_fifo.v) echo packet_fifo ;;
    packet_mux.v)  echo events ;;
    regs.v)        echo regs ;;
    rx_framer.v)   echo rx_framer ;;
    sample_domain.v) echo sample_domain ;;
    spi_master.v)  echo command ;;
    tx_deframer.v) echo tx_deframer ;;
    *)             echo "" ;;   # protocol.vh, unlisted files: not mutated here
  esac
}

# `mutate.sh --one ID FILE LINE OLD NEW` runs one mutant; the main path below
# feeds it through xargs, one process per mutant.
one() {
  id=$1 file=$2 line=$3 old=$4 new=$5
  dir=$MUT/$id
  if [ -s "$dir/verdict" ]; then cat "$dir/verdict"; return; fi   # done before (RESUME=1)
  rm -rf "$dir"; mkdir -p "$dir"
  python3 scripts/mutate.py apply "$id" "$dir/rtl" || { echo "ERROR apply" > "$dir/log"; printf 'ERROR\t%s\t%s\t%s\t%s\t%s\n' "$id" "$file" "$line" "$old" "$new"; return; }
  ok=1 t0=$(date +%s)
  for b in $(benches "$file"); do
    [ -n "$b" ] || continue
    RTL=$dir/rtl JOBS=1 LIMIT=${LIMIT:-1500} sh fpga/tests/run.sh "^$b " >> "$dir/log" 2>&1 || ok=0
  done
  # killed only by a definite wrong result; a build failure or a timeout
  # proves nothing and is classified on its own (run.sh prints got=)
  if ! grep -q 'cases,' "$dir/log" 2>/dev/null; then
    verdict=ERROR
  elif [ "$ok" -eq 1 ]; then
    verdict=SURVIVED   # every case gave the result it states
  elif grep -qE '^WRONG .* got=(PASS|FAIL)$' "$dir/log"; then
    verdict=KILLED
  elif grep -qE '^WRONG .* got=BUILD$' "$dir/log"; then
    verdict=NOBUILD
  elif grep -qE '^WRONG .* got=TIMEOUT$' "$dir/log"; then
    verdict=TIMEOUT
  else
    verdict=ERROR
  fi
  # the verdict is kept with the mutant, so an interrupted run can resume
  printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "$verdict" "$id" "$file" "$line" "$old" "$new" "$(($(date +%s) - t0))" \
    | tee "$dir/verdict"
}

if [ "${1:-}" = --one ]; then
  # one manifest line: fields are tab separated (a swap may contain spaces)
  line=$2
  one "$(printf '%s' "$line" | cut -f1)" "$(printf '%s' "$line" | cut -f2)" \
      "$(printf '%s' "$line" | cut -f3)" "$(printf '%s' "$line" | cut -f4)" \
      "$(printf '%s' "$line" | cut -f5)"
  exit
fi

JOBS=${1:-$(nproc)}
FILTER=${2:-.}
if [ "${RESUME:-0}" = 1 ] && [ -s "$MUT/manifest.tsv" ]; then
  # an interrupted run: the mutants must be the same ones (same RTL)
  python3 scripts/mutate.py list | cmp -s - "$MUT/manifest.tsv" \
    || { echo "mutate: RESUME=1, but the RTL's mutants differ from $MUT/manifest.tsv" >&2; exit 2; }
  echo "resuming: $(cat "$MUT"/*/verdict 2>/dev/null | wc -l) mutants already have a verdict"
else
  rm -rf "$MUT"
  mkdir -p "$MUT"
  python3 scripts/mutate.py list > "$MUT/manifest.tsv"
fi
echo "mutants: $(wc -l < "$MUT/manifest.tsv"), jobs: $JOBS, filter: $FILTER, exclude: ${EXCLUDE:-}, sample: every ${SAMPLE:-1}"

grep -- "$FILTER" "$MUT/manifest.tsv" | grep -v -- "${EXCLUDE:-^\$}" | awk -v k="${SAMPLE:-1}" '(NR - 1) % k == 0' | \
  xargs -d '\n' -I{} -P "$JOBS" sh scripts/mutate.sh --one {} | sort > "$MUT/results.tsv"

k=$(grep -c '^KILLED' "$MUT/results.tsv" || true)
s=$(grep -c '^SURVIVED' "$MUT/results.tsv" || true)
b=$(grep -c '^NOBUILD' "$MUT/results.tsv" || true)
t=$(grep -c '^TIMEOUT' "$MUT/results.tsv" || true)
e=$(grep -c '^ERROR' "$MUT/results.tsv" || true)
n=$((k + s))
printf 'killed %s, survived %s (%s%% of the %s that ran to a result); not built %s, timed out %s, error %s\n' \
  "$k" "$s" "$(awk -v k="$k" -v n="$n" 'BEGIN { if (n) printf "%.1f", 100 * k / n; else print 0 }')" "$n" "$b" "$t" "$e"
grep -v '^KILLED' "$MUT/results.tsv" || true
[ "$s" -eq 0 ] && [ "$b" -eq 0 ] && [ "$t" -eq 0 ] && [ "$e" -eq 0 ]
