# SPDX-License-Identifier: GPL-3.0-or-later
# B210 open FPGA. `just` lists the commands; scripts/ holds the flow they
# call, scripts/env.sh every setting (`just env` prints them).

set shell := ["bash", "-euo", "pipefail", "-c"]

[private]
default:
    just --list --unsorted

# The settings in effect (scripts/env.sh; each can be set in the environment)
env:
    scripts/env.sh

# Fetch and build every tool from pinned sources: container image, place and route, UHD driver sources, FX3 firmware
setup:
    scripts/toolchain.sh

# USB access to the board, once (a udev rule, with sudo): `just udev` for the user at the seat; `just udev GROUP` for GROUP's members where no login seat grants it
udev group="":
    # 2500:0020 the board running its FX3 firmware; 04b4:00f3 the FX3's ROM
    # bootloader after power-up, which `b210 load` downloads the firmware to.
    # uaccess: systemd-logind grants the logged-in user access, nobody else;
    # a group: its members, read and write (mode 0660).
    access='TAG+="uaccess"'; [ -z '{{ group }}' ] || access='GROUP="{{ group }}", MODE="0660"'; \
    printf 'SUBSYSTEMS=="usb", ATTRS{idVendor}=="%s", ATTRS{idProduct}=="%s", %s\n' \
      2500 0020 "$access" 04b4 00f3 "$access" \
      | sudo tee /etc/udev/rules.d/10-b210.rules > /dev/null
    sudo udevadm control --reload-rules && sudo udevadm trigger

# fpga/rtl -> build/fpga/b210.bin and its build record build/fpga/b210.txt
build:
    scripts/build.sh

# FPGA benches (fpga/tests/run.sh), optionally filtered by text
test-fpga filter='':
    sh fpga/tests/run.sh '{{ filter }}'

# Host crate: tests, then clippy with warnings as errors
test-host:
    cd host && cargo test --locked && cargo clippy --locked --all-targets -- -D warnings

# The FX3 firmware at scripts/env.sh's B210_FIRMWARE: the pinned SHA-256, a valid image (after `just setup`)
test-firmware:
    source scripts/env.sh && cd host && B210_FIRMWARE="$B210_FIRMWARE" cargo test --locked --lib stock_firmware

# Both test suites; needs no board and no `just setup`
check: test-fpga test-host

# Mutation campaign: one small RTL change each, the benches must notice (JOBS in parallel)
mutate filter='.':
    source scripts/env.sh && sh scripts/mutate.sh "$JOBS" '{{ filter }}'

# Regenerate the AD9361 golden traces from UHD's driver (after `just setup`; needs g++ and boost)
golden:
    source scripts/env.sh && UHD_SRC="$UHD_SRC" bash host/b210/tests/ad9361_golden/generate.sh

# Load an image into the FPGA: `just load [IMAGE]`, IMAGE by position (default build/fpga/b210.bin); after a power-up the FX3 firmware first
load image="build/fpga/b210.bin":
    source scripts/env.sh && cargo run --manifest-path host/Cargo.toml --release --locked --bin b210 -- \
      load --firmware "$B210_FIRMWARE" '{{ image }}'

# Every tool and example on the board, each step against the output it must show (scripts/usage.sh; `just usage --tx` also transmits)
usage *args:
    cargo build --manifest-path host/Cargo.toml --release --locked --bins --examples
    scripts/usage.sh {{ args }}
