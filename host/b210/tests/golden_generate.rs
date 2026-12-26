// SPDX-License-Identifier: GPL-3.0-or-later

//! ad9361_golden/generate.sh without UHD's sources (outsider review F13):
//! it took its own default, ignoring TOOLS from scripts/env.sh, and its
//! error said "(set UHD_SRC)" without naming what fetches them.

use std::process::Command;

#[test]
fn without_uhd_the_generator_names_what_fetches_it() {
    let script = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/ad9361_golden/generate.sh");
    let tools = std::env::temp_dir().join(format!("b210-no-tools-{}", std::process::id()));
    let out = Command::new("bash").arg(&script).env_remove("UHD_SRC").env("TOOLS", &tools).output().unwrap();
    let err = String::from_utf8_lossy(&out.stderr);
    assert_eq!(out.status.code(), Some(1), "{err}");
    // env.sh's default, from TOOLS, and the remedy
    assert!(err.contains(&format!("{}/src/uhd", tools.display())), "{err}");
    assert!(err.contains("scripts/toolchain.sh uhd"), "{err}");
}
