// SPDX-License-Identifier: GPL-3.0-or-later

//! Two things for the compiler:
//!
//! `B210_BUILD_ID`, the tree the crate is built from (scripts/build-id.sh:
//! the commit, and a hash of host/'s content when it differs from it),
//! which every binary prints with `--version` (`b210::VERSION`) and
//! scripts/usage.sh compares with the tree it runs from. The script runs
//! again whenever what it reads can change: host/'s files, HEAD and the
//! branch it names.
//!
//! One cfg, for one test: `b210_firmware` when B210_FIRMWARE is set, so
//! usb.rs's `stock_firmware_parses` runs (and fails on a missing file)
//! exactly when the environment says where the firmware is, and is
//! ignored otherwise. The path itself is read at run time, never compiled
//! in.
use std::path::{Path, PathBuf};
use std::process::Command;

fn main() {
    println!("cargo::rustc-check-cfg=cfg(b210_firmware)");
    println!("cargo::rerun-if-env-changed=B210_FIRMWARE");
    if std::env::var_os("B210_FIRMWARE").is_some() {
        println!("cargo::rustc-cfg=b210_firmware");
    }

    let crate_dir = PathBuf::from(std::env::var_os("CARGO_MANIFEST_DIR").expect("cargo sets it"));
    let root = crate_dir.join("../..");
    let script = root.join("scripts/build-id.sh");
    let id = Command::new("sh").arg(&script).output().ok().filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok()).map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty()).unwrap_or_else(|| "unknown".into());
    println!("cargo::rustc-env=B210_BUILD_ID={id}");
    // host/'s files: this crate's directory (scanned whole) and the
    // workspace's two (not host/ itself: it holds target/)
    for p in [script, crate_dir.clone(), root.join("host/Cargo.toml"), root.join("host/Cargo.lock")] {
        println!("cargo::rerun-if-changed={}", p.display());
    }
    // HEAD (a commit when detached), the branch it names, packed refs
    let git = |args: &[&str]| Command::new("git").current_dir(&crate_dir).args(args).output().ok()
        .filter(|o| o.status.success()).and_then(|o| String::from_utf8(o.stdout).ok()).map(|s| s.trim().to_string());
    let mut watch = vec!["HEAD".to_string(), "packed-refs".to_string()];
    if let Some(branch) = git(&["symbolic-ref", "-q", "HEAD"]) {
        watch.push(branch);
    }
    for w in watch {
        if let Some(p) = git(&["rev-parse", "--git-path", &w]) {
            let p = if Path::new(&p).is_absolute() { PathBuf::from(p) } else { crate_dir.join(p) };
            // a path that does not exist would rerun this on every build
            if p.exists() {
                println!("cargo::rerun-if-changed={}", p.display());
            }
        }
    }
}
