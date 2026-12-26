// SPDX-License-Identifier: GPL-3.0-or-later

//! What the tools print is English, not the code's identifiers (U37: the
//! messages and help said "sample_times" where they mean sample times) or
//! its syntax (U24: ranges as "70000000 ..= 6000000000 Hz").
//! Read here: every string literal of the crate, the examples and the
//! binaries, and the `///` lines of the binaries (clap prints them as
//! help). An identifier in backticks in a doc line names code and is
//! allowed.

use std::path::{Path, PathBuf};

/// Identifiers that must not reach a reader as words.
const IDENTIFIERS: [&str; 1] = ["sample_times"];

fn rust_files(dir: &Path, out: &mut Vec<PathBuf>) {
    for e in std::fs::read_dir(dir).unwrap_or_else(|e| panic!("{}: {e}", dir.display())) {
        let p = e.unwrap().path();
        if p.is_dir() {
            rust_files(&p, out);
        } else if p.extension().is_some_and(|x| x == "rs") {
            out.push(p);
        }
    }
}

/// The string literals of one line of Rust, roughly: the text between
/// unescaped double quotes, outside `//` comments. Enough for this crate's
/// sources (no raw strings hold user text).
fn literals(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur: Option<String> = None;
    let mut chars = line.chars().peekable();
    while let Some(c) = chars.next() {
        match (&mut cur, c) {
            (None, '/') if chars.peek() == Some(&'/') => break,
            (None, '\'') => {
                // a char literal ('"' among them) or a lifetime: skip it
                let rest: String = chars.clone().take(3).collect();
                if rest.starts_with("\\") { chars.nth(2); } else if rest.chars().nth(1) == Some('\'') { chars.nth(1); }
            }
            (None, '"') => cur = Some(String::new()),
            (Some(s), '\\') => { s.push('\\'); if let Some(n) = chars.next() { s.push(n); } }
            (Some(_), '"') => out.push(cur.take().unwrap()),
            (Some(s), c) => s.push(c),
            _ => {}
        }
    }
    // a literal continued on the next line (a trailing backslash) is still text
    if let Some(s) = cur { out.push(s); }
    out
}

/// A doc line's text outside `backticks`.
fn prose(doc: &str) -> String {
    doc.split('`').step_by(2).collect::<Vec<_>>().join(" ")
}

#[test]
fn no_identifier_reaches_a_reader() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let mut files = Vec::new();
    rust_files(&root.join("src"), &mut files);
    rust_files(&root.join("examples"), &mut files);
    let mut found = Vec::new();
    for f in &files {
        let text = std::fs::read_to_string(f).unwrap();
        let help = f.components().any(|c| c.as_os_str() == "bin");
        let mut continued = false;
        for (k, line) in text.lines().enumerate() {
            let t = line.trim_start();
            let mut texts = Vec::new();
            if continued {
                // the rest of a literal broken with a trailing backslash
                texts.push(t.split('"').next().unwrap_or("").to_string());
            }
            if t.starts_with("///") || t.starts_with("//!") {
                if help { texts.push(prose(&t[3..])); }
            } else if !t.starts_with("//") {
                texts.extend(literals(t));
            }
            continued = !t.starts_with("//") && t.ends_with('\\') && t.matches('"').count() % 2 == 1 || continued && !t.contains('"');
            for s in texts {
                for id in IDENTIFIERS.iter().chain(&[" ..= "]) {
                    if s.contains(id) {
                        found.push(format!("{}:{}: {}", f.strip_prefix(root).unwrap().display(), k + 1, line.trim()));
                    }
                }
            }
        }
    }
    assert!(found.is_empty(), "identifiers in user text:\n{}", found.join("\n"));
}
