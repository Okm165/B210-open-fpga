// SPDX-License-Identifier: GPL-3.0-or-later

//! One cfg, for one test: `b210_firmware` when B210_FIRMWARE is set, so
//! usb.rs's `stock_firmware_parses` runs (and fails on a missing file)
//! exactly when the environment says where the firmware is, and is
//! ignored otherwise. The path itself is read at run time, never compiled
//! in.
fn main() {
    println!("cargo::rustc-check-cfg=cfg(b210_firmware)");
    println!("cargo::rerun-if-env-changed=B210_FIRMWARE");
    if std::env::var_os("B210_FIRMWARE").is_some() {
        println!("cargo::rustc-cfg=b210_firmware");
    }
}
