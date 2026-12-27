// SPDX-License-Identifier: GPL-3.0-or-later

//! Driver for the B210 board running this repository's FPGA image.
//! The wire format is defined in docs/PROTOCOL.md; `proto` implements it,
//! `usb` carries it, `regs` names the registers. `board` is the way in: the
//! board's life as types (open, bring-up, apply, streams), each closing
//! what it opened (docs/DESIGN.md, Lifecycle).
pub mod config;
pub mod ad9361;
pub mod board;
pub mod device;
pub mod dsp;
pub mod capture;
pub mod quality;
pub mod prbs;
pub mod proto;
pub mod regs;
pub mod sample;
pub mod stream;
pub mod units;
pub mod usb;
#[cfg(test)]
mod fake;

/// What every binary prints with `--version`: the crate's version, then
/// `build` and the tree it was built from (scripts/build-id.sh: the commit,
/// and "-dirty-" with a hash of host/'s content when that differed from
/// it). scripts/usage.sh refuses a binary whose tree is not its own.
pub const VERSION: &str = concat!(env!("CARGO_PKG_VERSION"), " build ", env!("B210_BUILD_ID"));
