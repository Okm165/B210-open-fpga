# B210 open FPGA

An independent, open FPGA image and Rust host for the
[OpenSourceSDRLab B210-Kintex-7](https://opensourcesdrlab.com/products/b210-kintex-7)
software-defined radio - a USRP B210-compatible board pairing the Analog
Devices AD9361 RF transceiver (70 MHz .. 6 GHz, 2 x 2) with a Xilinx
Kintex-7 `xc7k325t-ffg676` and a Cypress FX3 USB 3.0 controller.

The board ships with a Vivado-based, UHD-compatible FPGA image
([OpenSourceSDRLab/B210-Kintex-7](https://github.com/OpenSourceSDRLab/B210-Kintex-7)
holds its schematic, mechanical files and that image). This repository is a
different route to the same hardware:

- **The FPGA is built with open tools only**: Yosys, nextpnr-himbaechel and
  Project X-Ray, each from a pinned source revision. No Vivado, no vendor IP.
- **The protocol is designed here.** The USB wire format, the register map
  and the host are this project's own (`docs/PROTOCOL.md`); the host is one
  Rust crate (`b210`) and does not use UHD. The vendor's image and this one
  are alternatives for the same board: each speaks its own protocol, so UHD
  and GNU Radio's UHD blocks do not work with this image.

## Status

**Receive only.** The image streams 2 rx channels at up to 30.72 MS/s each
or 1 at 61.44 MS/s. Tx samples reach the AD9361 (the digital loopback,
`b210 loop-test`, checks them), but the FPGA holds the board's TX amplifier
enables low and the RF switches in their off state (`fpga/rtl/b210.v`), so
nothing is transmitted from the antenna ports.

Not built: transmission over the air, per-burst antenna switching (ATR), an
external 10 MHz reference (the ADF4001 is set up as UHD sets it for the
internal reference; the 40 MHz TCXO runs free), PPS. The host has been run on Linux only. The board must be on a
USB 3 (SuperSpeed) port: on USB 2 the FX3 firmware's buffers are too small
for this protocol.

What is checked, and how:

- **Without hardware** (`just check`): the FPGA bench cases under Icarus
  Verilog, including injected faults that must be caught; the host's unit
  tests; the Rust AD9361 driver compared write for write with
  traces of UHD 3.15's C++ driver. This shows the translation matches UHD,
  not that UHD's sequence is right for the chip.
- **On one board** (`docs/DESIGN.md`, "Measured on the board"): lossless
  streaming, the AD9361 data-port timing (BIST tone and PRBS), the gains,
  the capture path. These are measurements on one board at room
  temperature, not guarantees. `just usage` runs every tool and example on
  a connected board, each step against the output it must show
  (`just usage --tx` also transmits).
- **Timing** comes from nextpnr's report, which does not time the I/O
  registers (IDDR/ODDR/IDELAY) or honour set_max_delay. `scripts/build.sh`
  checks the clock-domain crossings separately; the margins of the pin
  interfaces come from the board measurements.

## Requirements

| For | You need |
| --- | --- |
| the tests (`just check`) | [just](https://github.com/casey/just), Rust (stable, edition 2024) with clippy, Icarus Verilog (`iverilog`, `vvp`; last run with 13.0), GNU coreutils (`timeout`, `nproc`) |
| the toolchain (`just setup`) | podman or docker; for nextpnr on the host: git, cmake, a C++20 compiler, boost, eigen3, python3; curl. About 2 GB in `.tools/` |
| the FPGA build (`just build`) | the toolchain above. A build takes hours |
| the board | Linux, a USB 3 port, and USB access (`just udev`, which needs sudo and systemd-logind) |
| the mutation campaign (`just mutate`) | python3, besides the test requirements |
| regenerating the golden traces (`just golden`) | g++ and the boost headers, after `just setup` |

Without systemd-logind, give the board to a group instead: `just udev GROUP`
(for example `just udev plugdev`) writes the rule with `GROUP="GROUP",
MODE="0660"` in place of `TAG+="uaccess"`.

## Without a board: the tests

```sh
just check              # fpga/tests/run.sh (every bench case) + cargo test + clippy -D warnings
just test-fpga regs     # the bench cases whose line matches "regs"
cd host && cargo test   # the host tests alone
```

None of these needs the container, `just setup` or the board. The test that
parses the FX3 firmware is skipped when the firmware has not been fetched.

## The FPGA image and the host tools

```sh
just setup              # container image, nextpnr + chipdb, prjxray-db, UHD driver sources, FX3 firmware
just build              # fpga/rtl -> build/fpga/b210.bin and its build record build/fpga/b210.txt (hours)
(cd host && cargo build --release --locked)   # b210, b210-radio, b210-live, b210-plot in host/target/release
just udev               # once: USB access to the board
just load               # b210 load build/fpga/b210.bin, with the FX3 firmware from `just setup`
```

`just setup` runs `scripts/toolchain.sh`, whose steps (`image`, `engine`,
`uhd`, `firmware`) can also run one at a time; its header lists every
source and local patch. After `just setup` and one `cargo fetch` (in `host/`),
building and testing need no network: the containers run with `--network=none`.

The build record (`build/fpga/b210.txt`) states what the image was built
from: the image's SHA-256, the commit (and whether the tree was dirty), the
nextpnr revision and hashes, the database revision and its patch, the Yosys
version, the settings file's hash, the timing per clock and crossing, and the
identity the image reports (protocol, build, commit;
`scripts/build.sh --identity` prints those lines for the tree without
building). `b210 load` reads the record beside the image (`NAME.txt` for
`NAME.bin`): an image whose SHA-256 is not the record's, or built for another
protocol, is refused before the board is touched, and a loaded image that
reports another identity than the record's is refused after. An image with
no record is loaded unchecked.

After a power-up the FX3 is in its ROM bootloader (04b4:00f3); `b210 load`
then first loads Ettus's stock FX3 firmware (`--firmware FILE.hex`, which
`just load` sets to `$B210_FIRMWARE`; the file must match the SHA-256 in
`scripts/env.sh`), waits for 2500:0020 and loads the image.

## Settings

`scripts/env.sh` holds every setting of the flow; `just env` prints the
values in effect. Each can be set in the environment instead:

| Variable | Default | What |
| --- | --- | --- |
| `TOOLS` | `.tools` in the checkout | everything `just setup` fetches and builds; delete it to start over |
| `CONTAINER` | `podman` if installed, else `docker` | the container runtime |
| `CONTAINER_USER` | `--userns=keep-id` (podman), `--user=UID:GID` (docker) | how the container writes files as you |
| `FPGA_IMAGE` | `b210-open-fpga:` + a hash of the Dockerfile and its pins | the tool image's tag |
| `JOBS` | the CPU count | parallel compile jobs and mutants |
| `NEXTPNR`, `CHIPDB`, `PRJXRAY_DB` | under `$TOOLS` | place and route, its device database, the Project X-Ray database |
| `UHD_SRC` | `$TOOLS/src/uhd` | UHD's AD9361 driver sources (golden traces) |
| `B210_FIRMWARE` | `$TOOLS/fx3/usrp_b200_fw.hex` | the stock FX3 firmware |
| `*_URL`, `*_REV`, `YOSYS_TAG`, `UBUNTU_IMAGE`, `FX3_FW_URL` | the pins | a mirror, a fork, another revision |

One build (`scripts/build.sh --help`): `NAME` (output name, default
`b210`), `PARAMS` (top-level parameter overrides), `ALLOW_TIMING_FAIL=1`
(produce an image that misses timing, for measurements), `PNR_EXTRA`
(extra nextpnr arguments). The benches (`fpga/tests/run.sh`): `LIMIT`
(seconds per case, default 1500), `KEEP=1` (keep the simulation directory).

## Command line

```sh
b210 load <IMAGE> --firmware FILE.hex    # FX3 firmware if needed, then the FPGA image; start the bus
b210 state | monitor                     # FX3 state; live status, event counters, USB events
b210 read <ADDR> | write <ADDR> <VALUE>  # registers (hex 0x..)
b210 rx-test [STREAM]                    # stream the FPGA's pattern; every sample checked
b210 loop-test [STREAM]                  # a timed tx burst through the FPGA loopback, back on rx
b210 capture [STREAM] [--out F] [--source radio|loopback|pattern] [--prbs]
b210-radio id | apply CONFIG.toml | peek REGS | reset | test CONFIG.toml MODE | scan CONFIG.toml
b210-live CONFIG.toml [--center-hz HZ] [--span-hz HZ] [--fft N]   # live spectrum and waterfall; keys for the rest
b210-plot FILE [--view ...] [--fft N] [--lo HZ] [--hi HZ] [--png PREFIX [--sheet]]
```

`--help` on any command gives the full options. The essentials:

- The sample clock is the AD9361's: apply a configuration first
  (`b210-radio apply host/b210/examples/config.toml`, a TOML of radio state:
  rate, LO, bandwidth, gains), or a stream stops with "no sample clock".
- `capture` writes exactly `--seconds` x rate sample times as interleaved
  i16 I/Q, one file per channel, each with its SigMF metadata
  (`.sigmf-meta`; the `b210` namespace is `host/b210/sigmf/b210.sigmf-ext.md`).
  It refuses a radio stream whose ADC saturated and refuses to analyse a
  stream that lost sample times (a splice); a digital source (`pattern`,
  `loopback`) is checked bit for bit instead.
- `b210-plot` prints a report (level, DC, I/Q balance, tone, floor, spurs,
  findings with causes) and draws the spectrum, waterfall, time, histogram
  and constellation in the terminal; `--png PREFIX [--sheet]` writes the
  same views as grayscale PNG files, `--sheet` composing them into one image.
- The tools that open the board take `--device serial=NUMBER` or
  `--device port=BUS-PORT.PORT..` (as /sys/bus/usb/devices names it): with
  two boards on USB and none named, they refuse rather than take one.
  `--depth-ms` sets the host buffering, `--profile` the board's data port
  delays (the line `b210-radio scan` prints for it). Each flag falls back to
  `B210_DEVICE`, `B210_DEPTH_MS`, `B210_PROFILE`, then its default;
  `--verbose` prints the setup in effect and where each value came from.

The RX inputs' absolute maximum is +2.5 dBm peak (AD9361 data sheet Rev. F,
p. 15), whatever the gain: no setting protects the receiver from a stronger
signal at the port, which must be attenuated before it.

## Is the antenna receiving?

Apply a configuration, capture, and read the report. A real signal answers
the LO test: move the LO by 100 kHz and capture again; a station moves by
100 kHz in baseband, an internal spur does not.

```sh
b210-radio apply host/b210/examples/config.toml     # 2.45 GHz ISM, 2 x 2
b210 capture --seconds 2 --out /tmp/cap.raw
b210-plot /tmp/cap_ch0.raw --view report
b210-plot /tmp/cap_ch0.raw --png /tmp/cap_ch0 --sheet   # images to browse, plus one sheet
```

Or watch it live (2 m band, 61.44 MS/s, every sample analysed). The image
holds the antenna switches on the RX2 port of both sides; TX/RX does not receive:

```sh
b210-live host/b210/examples/amateur/2m.toml                                         # the whole window
b210-live host/b210/examples/amateur/2m.toml --center-hz 145e6 --span-hz 2e6         # 144 .. 146 MHz
```

Starting over: `b210-radio reset` holds the AD9361 in reset, `just load`
reloads the FPGA, and `b210-live` (or `b210-radio apply`) configures the chip
from nothing.

The same stream from your own Rust code, in the order the hardware
requires (open, bring up, apply, set the rx source, stream):

```sh
cd host && cargo run --release --example stream -- b210/examples/config.toml 5
```

`host/b210/examples/stream.rs` is the minimal client: its callback gets each
packet's I/Q and its `Check` reports lost samples, bad values and bad
headers; it exits 1 if the stream was not clean.
`host/b210/examples/rf_tone.rs` drives the AD9361's transmitter with a
+1 MHz tone while receiving and prints the level rx sees at each gain. With
this image the TX amplifiers are off, so its result is not a measurement
of a transmitted signal.

## Repository layout

- `fpga/rtl/`, `fpga/b210.xdc`: the FPGA; `fpga/tests/`: its benches, one
  per block (a few small blocks are tested through their neighbour's)
  and one of the whole top, each case stating the result it must give
- `host/b210/`: the Rust crate and its four binaries; `host/b210/examples/`:
  the two clients above, the configuration reference (`config.toml`) and
  ready-made receive windows: `amateur/` (the 2 m band, the ISS on 2 m and
  70 cm) and `cellular/` (mobile-network downlinks band by band, with how
  to watch, capture and decode them); its README.md is the index
- `scripts/`: `env.sh` (the settings), `toolchain.sh`, the build flow
  (`build.sh`, `assemble.sh`, `bit2bin.py`), the place-and-route self-test
  (`dsp_timing.v`) and the mutation campaign (`mutate.sh`, `mutate.py`)
- `container/`: the Yosys / Project X-Ray image and the patches to the tools
  and to UHD's driver sources
- `docs/PROTOCOL.md`: the USB protocol and register map
- `docs/DESIGN.md`: the design decisions and the measurements behind them

## Licence

Copyright (C) 2026 the authors of this repository. GPL-3.0-or-later (see
`LICENSE`); source files carry an SPDX identifier in their first lines
(after the shebang, where there is one). The AD9361 driver is a translation
of UHD's and keeps Ettus Research's copyright lines.
The Ettus FX3 firmware and the UHD sources the toolchain downloads keep
their own licences; they are pinned by hash or commit and not committed here.
