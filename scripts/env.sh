#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# env.sh - the flow's settings, in one place. Every script of scripts/ and
# the justfile source it; run on its own it prints the settings in effect:
#
#   scripts/env.sh
#
# Every variable below can be set in the environment instead (a mirror, a
# fork, another pin, another container runtime, a shared tools directory).
# Paths default to this checkout; nothing here depends on the machine.

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# Sorting and number formats as in the C locale, so a build record and a
# test summary list their lines in the same order on every host.
export LC_ALL=C

# -- Where things go -----------------------------------------------------------------------

# Everything scripts/toolchain.sh fetches or builds; deleting it is a full reset.
TOOLS="${TOOLS:-$ROOT/.tools}"
# Parallel jobs for compiling the tools and for the mutation campaign.
JOBS="${JOBS:-$(nproc)}"

NEXTPNR="${NEXTPNR:-$TOOLS/nextpnr-himbaechel}"   # place and route (built on the host)
CHIPDB="${CHIPDB:-$TOOLS/chipdb-xc7k325t.bin}"    # its device database
PRJXRAY_DB="${PRJXRAY_DB:-$TOOLS/prjxray-db}"     # Project X-Ray database (bitstream assembly)
UHD_SRC="${UHD_SRC:-$TOOLS/src/uhd}"              # UHD's AD9361 driver sources (golden traces only)
# Ettus's stock FX3 firmware, which `b210 load` downloads to the FX3 after
# a power-up (`b210 load --firmware`; the justfile passes this path).
B210_FIRMWARE="${B210_FIRMWARE:-$TOOLS/fx3/usrp_b200_fw.hex}"

# The device: the board has one, so this is not a setting.
PART=xc7k325tffg676-1

# -- Pinned sources (URL, commit; archives by SHA-256) ---------------------------------------

# openXC7's nextpnr (himbaechel/xilinx) and its device metadata
NEXTPNR_URL="${NEXTPNR_URL:-https://github.com/openXC7/nextpnr.git}"
NEXTPNR_REV="${NEXTPNR_REV:-be38ec6ff1233c0eb01022e17b0e332510118522}"
META_URL="${META_URL:-https://github.com/openXC7/nextpnr-xilinx-meta.git}"
META_REV="${META_REV:-0acd2cf0361009c24efee6af9851a92ae9afc0e7}"
# openXC7's Project X-Ray database
PRJXRAY_DB_URL="${PRJXRAY_DB_URL:-https://github.com/openXC7/prjxray-db.git}"
PRJXRAY_DB_REV="${PRJXRAY_DB_REV:-0c3504f26f5cf77b6a7605c7bc83ebe1ac67b26f}"
# UHD 3.15: the AD9361 driver the Rust one is a translation of
UHD_URL="${UHD_URL:-https://github.com/EttusResearch/uhd.git}"
UHD_REV="${UHD_REV:-ea137aa3f0800311de56c54598bb8a9253d65c02}"
# The FX3 firmware: Ettus's b2xx_common_fw_default archive of UHD 4.9.0.1,
# with the SHA-256 that release's images/manifest.txt lists for it, and the
# SHA-256 of the firmware file inside (the loader, host/b210/src/usb.rs
# FIRMWARE_SHA256, checks the same value before every download to the FX3).
FX3_FW_URL="${FX3_FW_URL:-https://files.ettus.com/binaries/cache/b2xx/uhd-7f7d016/b2xx_common_fw_default-g7f7d016.zip}"
FX3_FW_ZIP_SHA256=22ac0e54cc90d53d8494d481439447a0c89b9bbaced6fabe24df260eda3ce3a3
FX3_FW_SHA256=cc8e4bc968d91d1a67c63871ce5b2c1613c49676fe363bf2f6e336059899ae5c

# The container image (container/Dockerfile: Yosys, Project X-Ray). Its
# build arguments; the Dockerfile has no defaults of its own.
UBUNTU_IMAGE="${UBUNTU_IMAGE:-ubuntu:24.04@sha256:73b999393d07f2bf65a40373778a44dc9a6d54ad7718d29247d8ff9413c4d6a8}"
YOSYS_URL="${YOSYS_URL:-https://github.com/YosysHQ/yosys.git}"
YOSYS_TAG="${YOSYS_TAG:-v0.69}"                    # cloned by tag, then checked against:
YOSYS_REV="${YOSYS_REV:-9f75ca1f9834a39a863915b5dae0c7b1e33533bc}"
PRJXRAY_URL="${PRJXRAY_URL:-https://github.com/openXC7/prjxray.git}"
PRJXRAY_REV="${PRJXRAY_REV:-6dabf706681c604ce7cc4f6f8e99fe8a15c0a91d}"
IMAGE_ARGS=(
  "UBUNTU=$UBUNTU_IMAGE"
  "YOSYS_URL=$YOSYS_URL" "YOSYS_TAG=$YOSYS_TAG" "YOSYS_REV=$YOSYS_REV"
  "PRJXRAY_URL=$PRJXRAY_URL" "PRJXRAY_REV=$PRJXRAY_REV"
)
# The tag is a hash of the recipe and its arguments: a changed Dockerfile or
# pin names a new image, never new contents under an old name.
FPGA_IMAGE="${FPGA_IMAGE:-b210-open-fpga:$( { cat "$ROOT/container/Dockerfile"; printf '%s\n' "${IMAGE_ARGS[@]}"; } \
  | sha256sum | cut -c1-12)}"

# -- The container runtime ------------------------------------------------------------------

# podman if installed, else docker; CONTAINER=docker (or a path) chooses.
if [[ -z "${CONTAINER:-}" ]]; then
  if command -v podman > /dev/null; then CONTAINER=podman
  elif command -v docker > /dev/null; then CONTAINER=docker
  else CONTAINER=podman                             # named in the error when it is first needed
  fi
fi
# Files the tools write into the checkout must belong to the caller: rootless
# podman maps the caller's id into the container; docker runs as it.
if [[ -z "${CONTAINER_USER:-}" ]]; then
  case "$(basename "$CONTAINER")" in
    podman*) CONTAINER_USER="--userns=keep-id" ;;
    *)       CONTAINER_USER="--user=$(id -u):$(id -g)" ;;
  esac
fi

# fpga_run [run options ...] -- COMMAND ...: COMMAND in the tool image, the
# checkout mounted at /work (the working directory), no network: a build
# reads only what is already here. stdin is passed through.
fpga_run() {
  local opts=()
  while [[ $# -gt 0 && "$1" != -- ]]; do opts+=("$1"); shift; done
  [[ "${1:-}" == -- ]] && shift
  # shellcheck disable=SC2086  # CONTAINER_USER is one option or none
  "$CONTAINER" run --rm -i --network=none $CONTAINER_USER \
    -v "$ROOT:/work:z" -w /work -e HOME=/work/build "${opts[@]}" "$FPGA_IMAGE" "$@"
}

# fpga_image_build: build the tool image from container/Dockerfile.
fpga_image_build() {
  local args=() kv
  for kv in "${IMAGE_ARGS[@]}" "JOBS=$JOBS"; do args+=(--build-arg "$kv"); done
  "$CONTAINER" build "${args[@]}" -t "$FPGA_IMAGE" -f "$ROOT/container/Dockerfile" "$ROOT/container"
}

# Run on its own: print the settings in effect.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  set -u
  for v in ROOT TOOLS JOBS CONTAINER CONTAINER_USER FPGA_IMAGE NEXTPNR CHIPDB PRJXRAY_DB UHD_SRC \
           B210_FIRMWARE PART NEXTPNR_URL NEXTPNR_REV META_URL META_REV PRJXRAY_DB_URL PRJXRAY_DB_REV \
           UHD_URL UHD_REV FX3_FW_URL FX3_FW_ZIP_SHA256 FX3_FW_SHA256 UBUNTU_IMAGE YOSYS_URL YOSYS_TAG \
           YOSYS_REV PRJXRAY_URL PRJXRAY_REV; do
    printf '%-18s %s\n' "$v" "${!v}"
  done
fi
