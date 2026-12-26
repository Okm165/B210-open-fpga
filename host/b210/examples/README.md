# Examples

Two Rust clients and ready-made radio configurations. Commands are written
as in the top-level README: from the repository root, with the binaries of
`host/target/release` called by name.

| Path | What it is |
| --- | --- |
| `config.toml` | the configuration reference: every key, its unit and its range |
| `stream.rs` | the minimal client: open, bring up, apply, stream, check every packet |
| `rf_tone.rs` | the duplex client: a tone into the AD9361's transmitter, its level on rx at each gain |
| `amateur/` | `2m.toml`: the 2 m band in the widest window; `iss-2m.toml`, `iss-70cm.toml`: the ISS's frequencies, a band each |
| `cellular/` | mobile-network downlinks, a band per file, and how to watch, capture and decode them: [cellular/README.md](cellular/README.md) |

The clients run through cargo, from `host/`:

```sh
cargo run --release --example stream  -- b210/examples/config.toml 5     # 5 s of the antenna, audited
cargo run --release --example rf_tone -- b210/examples/config.toml       # tx chain on, TX amplifiers held off
```

The image holds the board's TX amplifiers off and its RF switches in
their off state (`fpga/rtl/b210.v`): tx samples reach the AD9361, nothing
is transmitted from the antenna ports, and what `rf_tone` reads on rx is
not a measurement of a transmitted signal. An image that transmits would
need a load or an attenuator on the TX port, and its user is responsible
for the local radio rules.

A configuration file is the radio's whole state, and every tool takes it
the same way:

```sh
b210-live host/b210/examples/amateur/2m.toml            # watch; the keys change it, quitting prints it
b210-radio apply host/b210/examples/amateur/2m.toml     # set it, then:
b210 capture --channels 1 --seconds 2 --out /tmp/2m.raw
```

Every file under `amateur/` and `cellular/` is receive-only (no `[tx]`
section), and `cargo test` parses them all. For a band of your own, copy
the nearest file and change `lo_hz`; or tune `b210-live` there
(`--center-hz`) and keep what it prints on quitting.
