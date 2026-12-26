#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# toolchain.sh - fetch and build every tool of this flow from pinned sources.
#
#   scripts/toolchain.sh             all four steps below, in order (`just setup`)
#   scripts/toolchain.sh STEP ...    only those steps
#   scripts/toolchain.sh --help      this text
#
# Steps and what they leave ($TOOLS and every pin: scripts/env.sh):
#
#   image     the container image $FPGA_IMAGE (container/Dockerfile: Yosys,
#             Project X-Ray), built with podman or docker
#   engine    $TOOLS/nextpnr-himbaechel and $TOOLS/chipdb-xc7k325t.bin, built
#             on the host, and the device database in $TOOLS/prjxray-db.
#             Needs the image (its DSP48E1 self-test synthesises with Yosys).
#   uhd       $TOOLS/src/uhd: UHD's AD9361 driver sources, which only
#             host/b210/tests/ad9361_golden/generate.sh reads; nothing is built
#   firmware  $TOOLS/fx3/usrp_b200_fw.hex: Ettus's stock FX3 firmware,
#             unmodified, checked against both SHA-256 of scripts/env.sh
#
# Sources and the local fixes:
#
#   openXC7/nextpnr              NEXTPNR_REV
#     + container/patches/nextpnr-rioi-zinv-t1.patch
#         HP-bank tristates were inverted: OLOGIC ZINV_T1 was never written
#         for RIOI tiles.
#     + container/patches/nextpnr-bufrclk-enable.patch
#         a BUFR output routed to a BUFG carried no clock: the buffer enables
#         of that line in the clock row and the CMT column were never written.
#     + container/patches/nextpnr-dsp48e1-timing.patch
#         the Kintex-7 chipdb has no timing for DSP48E1, and a cell without
#         timing is ignored: no path into or out of a multiplier was checked.
#         The arcs are worked out from each cell's register parameters with
#         the data sheet's figures (DS182 table 35, speed grade -1).
#   openXC7/nextpnr-xilinx-meta  META_REV
#     + kintex7/site_type_BUFR.json copied from artix7
#         the Kintex-7 metadata lacks the BUFR site type, so the chipdb had
#         no placeable BUFR although the device and the database have them.
#   openXC7/prjxray-db           PRJXRAY_DB_REV
#     + container/patches/prjxray-db-kintex7-hclk-ioi-bufr-ppips.patch
#         the HP-bank HCLK_IOI tile lacks the 24 always-on pseudo pips of
#         the BUFR datapath (CE, CLR, output to the clock row) that the
#         HR-bank HCLK_IOI3 tile lists, which left every BUFR in an HP bank
#         unroutable.  scripts/assemble.sh reads the same patched database.
#   EttusResearch/uhd            UHD_REV (3.15), three directories of it
#     + container/patches/uhd-ad9361-golden.patch
#         the BIST and interface-delay hooks the golden-trace harness calls.
#   the FX3 firmware archive     FX3_FW_URL (UHD 4.9.0.1's b2xx images)
#
# The engine links against the host's boost, and the image's nextpnr predates
# these revisions, so it builds on the host: it needs git, cmake, a C++20
# compiler, boost, eigen3 and python3 there; the firmware step needs curl and
# python3.  JOBS (default: the CPU count) compiles in parallel.
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/env.sh"
LOGS="$TOOLS/logs"

# pin <dir> <url> <rev> [sparse paths ...]: leave <dir> a pristine checkout
# of exactly <rev> (only the given paths, if any), so a rerun starts from the
# same tree as the first run.  Untracked 'build' trees survive, so a rerun's
# cmake is incremental.
pin() {
  local dir=$1 url=$2 rev=$3; shift 3
  mkdir -p "$dir" && cd "$dir"
  if [[ ! -e .git ]]; then git init -q . && git remote add origin "$url"; fi
  git remote set-url origin "$url"
  if [[ $# -gt 0 ]]; then git sparse-checkout set "$@"; fi
  if [[ "$(git rev-parse -q --verify HEAD 2>/dev/null || true)" != "$rev" ]]; then
    local try                       # connections to the source host drop now and then
    for try in 1 2 3 4 5 fail; do
      [[ $try != fail ]] || { echo "toolchain: cannot fetch $rev from $url" >&2; exit 1; }
      git fetch -q --depth 1 origin "$rev" && break
      sleep $((try * 10))
    done
    git checkout -q -f --detach FETCH_HEAD
  fi
  git checkout -q -f -- .
  git clean -qfd -e build           # patch runs leave new files behind
  # a file outside the sparse paths that was modified stays until reapplied
  if [[ $# -gt 0 ]]; then git sparse-checkout reapply; fi
}

# The container image: Yosys and Project X-Ray (container/Dockerfile).
image() {
  command -v "$CONTAINER" > /dev/null || { echo "toolchain: no container runtime ($CONTAINER); set CONTAINER" >&2; exit 2; }
  fpga_image_build
  echo "image: $FPGA_IMAGE"
}

# The place-and-route engine and the device database, from pinned sources.
engine() {
  local src="$TOOLS/src/nextpnr" chk="$ROOT/build/toolchain" patch
  mkdir -p "$TOOLS/tmp" "$LOGS"
  pin "$PRJXRAY_DB" "$PRJXRAY_DB_URL" "$PRJXRAY_DB_REV"
  git apply "$ROOT/container/patches/prjxray-db-kintex7-hclk-ioi-bufr-ppips.patch"

  pin "$src" "$NEXTPNR_URL" "$NEXTPNR_REV"
  for patch in "$ROOT"/container/patches/nextpnr-*.patch; do git apply "$patch"; done
  pin "$src/himbaechel/uarch/xilinx/meta" "$META_URL" "$META_REV"
  cp artix7/site_type_BUFR.json kintex7/
  cd "$src"

  cmake -S . -B build \
    -DARCH=himbaechel -DHIMBAECHEL_UARCH=xilinx \
    -DHIMBAECHEL_PRJXRAY_DB="$PRJXRAY_DB" -DHIMBAECHEL_XILINX_DEVICES=xc7k325t \
    -DBUILD_GUI=OFF -DBUILD_PYTHON=OFF -DCMAKE_BUILD_TYPE=Release > "$LOGS/nextpnr-cmake.log" 2>&1 \
    || { tail -20 "$LOGS/nextpnr-cmake.log" >&2; exit 1; }
  # The chipdb is generated from the database and the metadata; cmake does not
  # track either, so it is always regenerated.
  rm -f build/himbaechel/uarch/xilinx/chipdb-xc7k325t.* build/share/himbaechel/xilinx/chipdb-xc7k325t.bin
  # The LTO link writes gigabytes of temporaries; keep them off a tmpfs /tmp.
  TMPDIR="$TOOLS/tmp" cmake --build build --parallel "$JOBS" > "$LOGS/nextpnr-build.log" 2>&1 \
    || { tail -20 "$LOGS/nextpnr-build.log" >&2; exit 1; }

  # An engine is installed only if it times DSP48E1 paths: scripts/dsp_timing.v
  # has a multiplier without registers between flip-flops, 4.39 ns that must
  # show as the critical path and miss the 5 ns clock.  An engine that ignores
  # the cell reports over 1 GHz and passes.  Logs stay in build/toolchain/.
  cd "$ROOT"
  mkdir -p "$chk"
  fpga_run -- yosys -q -p "read_verilog scripts/dsp_timing.v;
      synth_xilinx -flatten -abc9 -family xc7 -nodsp -top dsp_timing; write_json build/toolchain/dsp_timing.json" \
    > "$chk/dsp_timing-synth.log" 2>&1 || { tail -5 "$chk/dsp_timing-synth.log" >&2; exit 1; }
  "$src/build/nextpnr-himbaechel" --device "$PART" --chipdb "$src/build/share/himbaechel/xilinx/chipdb-xc7k325t.bin" \
    --json "$chk/dsp_timing.json" -o xdc=scripts/dsp_timing.xdc --timing-allow-fail > "$chk/dsp_timing-pnr.log" 2>&1 \
    || { tail -5 "$chk/dsp_timing-pnr.log" >&2; exit 1; }
  grep -Eq "Source u_comb\.P[0-9]+" "$chk/dsp_timing-pnr.log" && grep -q "(FAIL at 200.00 MHz)" "$chk/dsp_timing-pnr.log" \
    || { echo "toolchain: this engine does not time DSP48E1 paths; see $chk/dsp_timing-pnr.log" >&2; exit 1; }
  echo "engine times DSP48E1 paths: $(grep 'Max frequency' "$chk/dsp_timing-pnr.log" | tail -1 | sed 's/^[A-Za-z]*: //')"

  install -m755 "$src/build/nextpnr-himbaechel" "$NEXTPNR"
  install -m644 "$src/build/share/himbaechel/xilinx/chipdb-xc7k325t.bin" "$CHIPDB"
  rm -rf "$TOOLS/tmp"
  echo "engine: $NEXTPNR ($NEXTPNR_REV)"
  sha256sum "$NEXTPNR" "$CHIPDB"
}

# UHD's AD9361 driver sources for the golden traces; nothing is built.
uhd() {
  pin "$UHD_SRC" "$UHD_URL" "$UHD_REV" \
    host/lib/usrp/common/ad9361_driver host/lib/types host/include
  git apply "$ROOT/container/patches/uhd-ad9361-golden.patch"
  echo "uhd: $UHD_SRC ($UHD_REV, the AD9361 driver)"
}

# The stock FX3 firmware, checked against the archive's and the file's SHA-256.
firmware() {
  local dir
  dir="$(dirname "$B210_FIRMWARE")"
  mkdir -p "$dir"
  curl -fsSL --retry 5 --retry-all-errors -o "$dir/fw.zip" "$FX3_FW_URL"
  python3 -I - "$dir/fw.zip" "$B210_FIRMWARE" "$FX3_FW_ZIP_SHA256" "$FX3_FW_SHA256" <<'PY'
import hashlib, sys, zipfile
archive, out, zip_sha, fw_sha = sys.argv[1:]
assert hashlib.sha256(open(archive, 'rb').read()).hexdigest() == zip_sha, 'archive SHA-256'
fw = zipfile.ZipFile(archive).read('usrp_b200_fw.hex')
assert hashlib.sha256(fw).hexdigest() == fw_sha, 'firmware SHA-256'
open(out, 'wb').write(fw)
PY
  rm "$dir/fw.zip"
  echo "firmware: $B210_FIRMWARE"
}

usage() { sed -n '3,8p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

steps=("$@")
[[ ${#steps[@]} -gt 0 ]] || steps=(image engine uhd firmware)
for step in "${steps[@]}"; do
  case "$step" in
    -h|--help) usage; exit 0 ;;
    image|engine|uhd|firmware) ;;
    *) echo "toolchain: unknown step '$step'" >&2; usage >&2; exit 2 ;;
  esac
done
for step in "${steps[@]}"; do (cd "$ROOT" && "$step"); done
