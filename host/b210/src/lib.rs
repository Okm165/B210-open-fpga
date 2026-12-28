// SPDX-License-Identifier: GPL-3.0-or-later

//! Driver for the B210 board running this repository's FPGA image.
//! The wire format is defined in docs/PROTOCOL.md; `proto` implements it,
//! `usb` carries it, `regs` names the registers. `board` is the way in: the
//! board's life as types (open, bring-up, apply, streams), each closing
//! what it opened (docs/DESIGN.md, Lifecycle).
//!
//! The lifecycle, on the crate's fake board (the `testing` feature; a real
//! one opens with `Board::open_unidentified` or `Board::open`):
//!
//! ```
//! use b210::board::Board;
//! use b210::config::RadioConfig;
//! use b210::{fake, regs};
//!
//! let (link, _model) = fake::link(fake::Faults::default(), 4);
//! // the link checked: raw registers only
//! let mut board = Board::unidentified(link)?;
//! assert_eq!(board.raw().read(regs::ID)?, regs::ID_VALUE);
//! // this project's image, this host's protocol: streams, probes, bring-up
//! let board = board.identify().map_err(|(e, _unidentified)| e)?;
//! assert_eq!(board.image().protocol, regs::PROTOCOL_VERSION);
//! // the chip reset, identified, initialised and configured, or the
//! // board back with the error
//! let cfg = RadioConfig::parse(include_str!("../examples/config.toml"))?;
//! let mut radio = board.bring_up(&cfg).map_err(|(e, _identified)| e)?;
//! assert_eq!(radio.config(), Some(&cfg));
//! // only the differences
//! radio.apply(&cfg.receive_only())?;
//! // the transmitter muted (or the chip held in reset), a failure said
//! radio.close()?;
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

// A library prints nothing: what it has to say goes to its caller, as an
// error, a warning or a value, for the caller to say.
#![deny(clippy::print_stdout, clippy::print_stderr)]

pub mod config;
pub mod ad9361;
pub mod board;
pub mod device;
pub mod dsp;
pub mod image;
pub mod capture;
pub mod quality;
pub mod prbs;
pub mod proto;
pub mod regs;
pub mod sample;
pub mod setup;
pub mod stream;
pub mod units;
pub mod usb;
/// A fake board for tests, public with `testing` for the lifecycle
/// example above and the crate's own integration tests.
#[cfg(any(test, feature = "testing"))]
#[doc(hidden)]
pub mod fake;

/// What every binary prints with `--version`: the crate's version, then
/// `build` and the tree it was built from (scripts/build-id.sh: the commit,
/// and "-dirty-" with a hash of host/'s content when that differed from
/// it). scripts/usage.sh refuses a binary whose tree is not its own.
pub const VERSION: &str = concat!(env!("CARGO_PKG_VERSION"), " build ", env!("B210_BUILD_ID"));

/// The property tests' settings: `cases` generated cases from a fixed seed
/// (a run, and a failure, reproduces), and no regression files written
/// into the tree (a failure prints its shrunk case instead).
#[cfg(test)]
pub(crate) fn laws(cases: u32) -> proptest::test_runner::Config {
    proptest::test_runner::Config {
        cases,
        failure_persistence: None,
        rng_seed: proptest::test_runner::RngSeed::Fixed(0x5EED_B210),
        ..proptest::test_runner::Config::default()
    }
}
