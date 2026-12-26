// SPDX-License-Identifier: GPL-3.0-or-later

//! scripts/usage.sh runs only binaries built from the tree it runs from.
//! In the board round two suite runs used binaries older than the commit
//! they were reported for (one started while the build was still writing
//! them), so their evidence described other code. usage.sh now compares
//! each binary's build identity (`--version`, scripts/build-id.sh at build
//! time) with the tree's, before it touches the board.

use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::process::Command;

const BINS: [&str; 4] = ["b210", "b210-radio", "b210-live", "b210-plot"];

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// The tree's identity, as usage.sh computes it.
fn tree_id() -> String {
    let out = Command::new("sh").arg(root().join("scripts/build-id.sh")).output().expect("sh runs");
    String::from_utf8(out.stdout).expect("text").trim().to_string()
}

/// A directory of fake binaries: each prints `version` (None: nothing, as
/// one built before --version carried an identity) and fails otherwise.
fn fakes(dir: &Path, version: impl Fn(&str) -> Option<String>) -> PathBuf {
    let _ = std::fs::remove_dir_all(dir);
    std::fs::create_dir_all(dir).unwrap();
    for b in BINS {
        let say = version(b).map_or(String::new(), |v| format!("echo '{v}'; exit 0"));
        let p = dir.join(b);
        std::fs::write(&p, format!("#!/bin/sh\nif [ \"${{1:-}}\" = --version ]; then {say}; fi\nexit 1\n")).unwrap();
        std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o755)).unwrap();
    }
    dir.to_path_buf()
}

/// usage.sh with BIN = `bin`: its exit status and everything it printed.
fn usage(bin: &Path, out: &Path) -> (i32, String) {
    let o = Command::new("sh").arg(root().join("scripts/usage.sh")).env("BIN", bin).env("OUT", out).output().unwrap();
    (o.status.code().unwrap_or(-1), format!("{}{}", String::from_utf8_lossy(&o.stdout), String::from_utf8_lossy(&o.stderr)))
}

#[test]
fn usage_refuses_a_binary_built_from_another_tree() {
    let tmp = Path::new(env!("CARGO_TARGET_TMPDIR")).join("usage-identity");
    let id = tree_id();
    assert!(id.len() >= 40 && id != "unknown", "{id}");
    let out = tmp.join("out");
    // b210-plot from another commit; another dirty content; no identity
    let stale = ["0000000000000000000000000000000000000000".to_string(), format!("{}-dirty-000000000000", &id[..40])];
    for other in stale.iter().map(|s| Some(s.clone())).chain([None]) {
        let bin = fakes(&tmp.join("stale"), |b| {
            if b == "b210-plot" { other.clone().map(|o| format!("{b} 0.1.0 build {o}")) } else { Some(format!("{b} 0.1.0 build {id}")) }
        });
        let (rc, text) = usage(&bin, &out);
        assert_eq!(rc, 2, "{other:?}: {text}");
        assert_eq!(text.lines().count(), 1, "{other:?}: one line: {text}");
        assert!(text.contains(&bin.join("b210-plot").display().to_string()), "{other:?}: the binary named: {text}");
        if let Some(o) = &other {
            assert!(text.contains(o.as_str()) && text.contains(&id), "{other:?}: both identities: {text}");
        }
    }
    // negative control: all of this tree pass the check, and the next one
    // (the board, which the fake b210 does not answer) stops the run
    let bin = fakes(&tmp.join("fresh"), |b| Some(format!("{b} 0.1.0 build {id}")));
    let (rc, text) = usage(&bin, &out);
    assert_eq!(rc, 64, "{text}");
    assert!(text.contains("the board is not running"), "{text}");
}

/// Every binary prints the identity it was built from, which is this
/// tree's when the build is current.
#[test]
fn every_binary_says_what_it_was_built_from() {
    assert_eq!(b210::VERSION, concat!(env!("CARGO_PKG_VERSION"), " build ", env!("B210_BUILD_ID")));
    assert_eq!(env!("B210_BUILD_ID"), tree_id(), "this test binary is current");
    // each under its own name (clap's default is the crate's: b210)
    for (name, exe) in [("b210", env!("CARGO_BIN_EXE_b210")), ("b210-radio", env!("CARGO_BIN_EXE_b210-radio")),
                        ("b210-live", env!("CARGO_BIN_EXE_b210-live")), ("b210-plot", env!("CARGO_BIN_EXE_b210-plot"))] {
        let out = Command::new(exe).arg("--version").output().unwrap();
        assert_eq!(String::from_utf8_lossy(&out.stdout).trim(), format!("{name} {}", b210::VERSION));
    }
}
