// SPDX-License-Identifier: GPL-3.0-or-later

//! The justfile's board recipes, as `just --list` shows them (U34, U35).

use std::path::Path;

fn justfile() -> String {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../justfile");
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{}: {e}", p.display()))
}

/// A recipe's doc line (the comment above it) and its body.
fn recipe(text: &str, name: &str) -> Option<(String, String)> {
    let lines: Vec<&str> = text.lines().collect();
    let at = lines.iter().position(|l| l.split_whitespace().next().is_some_and(|w| w.trim_end_matches(':') == name)
                                       && !l.starts_with(' ') && l.contains(':'))?;
    let doc = lines[..at].iter().rev().take_while(|l| l.starts_with('#')).map(|l| l.to_string()).collect::<Vec<_>>().join("\n");
    let body = lines[at + 1..].iter().take_while(|l| l.starts_with(' ') || l.is_empty()).map(|l| l.to_string()).collect::<Vec<_>>().join("\n");
    Some((doc, body))
}

/// U34: `just --list` showed `load img="build/fpga/b210.bin"`, inviting
/// `just load img=PATH`, which just passes as the file name (its
/// parameters are positional). The doc line says how to call it.
#[test]
fn load_says_its_image_is_given_by_position() {
    let (doc, _) = recipe(&justfile(), "load").expect("a load recipe");
    assert!(doc.contains("just load [IMAGE]"), "{doc}");
}

/// U35: the README's board section is one command: `just usage`.
#[test]
fn usage_runs_the_suite_on_fresh_binaries() {
    let (doc, body) = recipe(&justfile(), "usage").expect("a usage recipe");
    assert!(body.contains("cargo build") && body.contains("--release") && body.contains("scripts/usage.sh"), "{body}");
    assert!(doc.contains("--tx"), "{doc}");
}

/// F14: without systemd-logind (no seat), access goes by a group; the
/// README said to edit the rule in the justfile. It is a parameter:
/// `just udev GROUP`.
#[test]
fn udev_takes_a_group_instead_of_an_edit() {
    let text = justfile();
    let line = text.lines().find(|l| l.starts_with("udev")).expect("a udev recipe");
    assert!(line.contains("group="), "{line}");
    let (doc, body) = recipe(&text, "udev").unwrap();
    assert!(body.contains("{{ group }}") && body.contains("uaccess") && doc.contains("just udev GROUP"), "{doc}\n{body}");
}
