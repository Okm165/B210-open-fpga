// SPDX-License-Identifier: GPL-3.0-or-later

//! The crate states the oldest Rust it builds with, so an older toolchain
//! says so instead of failing on a library call it lacks (outsider review:
//! no rust-version; the code uses as_chunks, stable since 1.88).

/// The oldest toolchain the whole suite was run green on (1.95.0; 1.88 .. 1.94
/// not tried: none installed here).
const VERIFIED: &str = "1.95";

#[test]
fn the_oldest_rust_it_builds_with_is_stated() {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let workspace = std::fs::read_to_string(p.join("../Cargo.toml")).unwrap();
    let package = std::fs::read_to_string(p.join("Cargo.toml")).unwrap();
    assert!(workspace.lines().any(|l| l.trim() == format!("rust-version = \"{VERIFIED}\"")), "{workspace}");
    assert!(package.lines().any(|l| l.trim() == "rust-version.workspace = true"), "{package}");
    assert_eq!(env!("CARGO_PKG_RUST_VERSION"), VERIFIED);
}
