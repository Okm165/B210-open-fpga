// SPDX-License-Identifier: GPL-3.0-or-later

//! The setup flags of every tool that opens the board (`b210::setup`):
//! which board, the depth, the board's profile, and `--verbose`, which
//! prints the setup in effect.

use b210::setup::{BoardProfile, DeviceSelector, Flags, Setup};
use std::path::PathBuf;

#[derive(clap::Args, Clone, Debug, Default)]
pub(crate) struct SetupArgs {
    /// the board to open: serial=NUMBER or port=BUS-PORT.PORT.. (as
    /// /sys/bus/usb/devices names it, e.g. port=3-1.2) [else B210_DEVICE;
    /// else the only board on USB: two are refused]
    #[arg(long, global = true)]
    pub(crate) device: Option<DeviceSelector>,
    /// host buffering per data direction, ms of the 400 MB/s bus limit
    /// (1..100) [else B210_DEPTH_MS; else 20]
    #[arg(long, global = true)]
    pub(crate) depth_ms: Option<f64>,
    /// the board's data port delays as `b210-radio scan` prints them,
    /// e.g. 'rx_delays=0x09 tx_delays=0x0f' [else B210_PROFILE; else the
    /// delays measured on the board this project was built on]
    #[arg(long, global = true)]
    pub(crate) profile: Option<BoardProfile>,
    /// also print the setup in effect, each value with where it came from
    /// (`b210-radio apply`: also its plan, every change with its time, and
    /// every poll of the bring-up and the calibrations)
    #[arg(short, long, global = true)]
    pub(crate) verbose: bool,
}

impl SetupArgs {
    /// These flags (and `firmware`, a tool's own), else the environment,
    /// else the defaults; said on stderr with `--verbose`.
    pub(crate) fn setup(&self, firmware: Option<PathBuf>) -> anyhow::Result<Setup> {
        let flags = Flags { device: self.device.clone(), depth_ms: self.depth_ms, profile: self.profile, firmware };
        let setup = Setup::resolve(flags, |name| std::env::var_os(name))?;
        if self.verbose {
            eprintln!("{setup}");
        }
        Ok(setup)
    }
}
