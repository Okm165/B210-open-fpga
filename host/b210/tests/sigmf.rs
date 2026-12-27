// SPDX-License-Identifier: GPL-3.0-or-later

//! What `b210 capture` writes beside each channel's file is SigMF (U31, H4):
//! valid against SigMF's own schema (tests/sigmf/, vendored with its URL and
//! hash), its namespace declared (U57), and read back by `capture::read_meta`.

use b210::capture::{self, B210, Meta};
use std::path::{Path, PathBuf};
use std::process::Command;

fn dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("b210-sigmf-{name}-{}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// What a radio capture of channel 1 records.
fn radio() -> Meta {
    Meta { rate_hz: Some(30.72e6), lo_hz: Some(2_449_999_998.807_907), start_unix_s: Some(1_766_745_600.123_456),
           hw: Some("Ettus Research USRP B210 (AD9361), open FPGA image".into()),
           b210: Some(B210 { channel: 1, source: "radio".into(), chip_test: None, format: "sc16".into(),
                             adc_bits: b210::sample::ADC_BITS, lost: 0, gain_db: Some(60.0), bandwidth_hz: Some(19_984_375.0) }) }
}

fn schema_errors(meta: &Path) -> String {
    let here = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/sigmf");
    let out = Command::new("python3").arg("-I").arg(here.join("validate.py")).arg(here.join("sigmf-schema.json")).arg(meta)
        .output().expect("python3: the SigMF schema check runs tests/sigmf/validate.py");
    assert!(out.status.code().is_some_and(|c| c <= 1), "validate.py: {}", String::from_utf8_lossy(&out.stderr));
    String::from_utf8_lossy(&out.stdout).into_owned()
}

#[test]
fn a_capture_writes_sigmf_valid_against_the_schema() {
    let d = dir("valid");
    let data = d.join("x_ch1.raw");
    // every 12-bit code once, as I and Q, left-justified as capture writes it
    let codes: Vec<i16> = (-2048..2048).flat_map(|c| [c, -1 - c]).collect();
    std::fs::write(&data, codes.iter().flat_map(|c| capture::to_file(*c).to_le_bytes()).collect::<Vec<u8>>()).unwrap();
    capture::write_meta(&data, &radio()).unwrap();
    let meta = d.join("x_ch1.sigmf-meta");
    assert!(meta.exists(), "no {}", meta.display());
    assert_eq!(schema_errors(&meta), "");
    let text = std::fs::read_to_string(&meta).unwrap();
    for want in ["\"core:datatype\": \"ci16_le\"", "\"core:sample_rate\": 30720000", "\"core:dataset\": \"x_ch1.raw\"",
                 "\"name\": \"b210\"", "\"b210:channel\": 1", "\"b210:adc_bits\": 12",
                 "\"core:datetime\": \"2025-12-26T10:40:00.123456Z\""] {
        assert!(text.contains(want), "{want}: {text}");
    }
    assert!(!d.join("x_ch1.toml").exists(), "the private sidecar is gone");
    let back = capture::read_meta(&data).unwrap();
    assert_eq!(back, Some(radio()));
    // the reader returns the codes written, exactly
    assert_eq!(capture::read_range(&data, 0, 4096, capture::shift_of(back.as_ref())).unwrap().into_vec(), codes);
    // B210_SIGMF_KEEP=DIR keeps the recording, for sigmf-python (evidence)
    if let Ok(keep) = std::env::var("B210_SIGMF_KEEP") {
        for f in ["x_ch1.raw", "x_ch1.sigmf-meta"] { std::fs::copy(d.join(f), Path::new(&keep).join(f)).unwrap(); }
    }
    std::fs::remove_dir_all(&d).unwrap();
}

/// The validator itself rejects what the schema forbids (a guard of the
/// guard): no core:version, a datatype outside the pattern, a bad datetime.
#[test]
fn the_schema_check_rejects_invalid_metadata() {
    let d = dir("invalid");
    for (bad, want) in [
        (r#"{"global": {"core:datatype": "ci16_le"}, "captures": [], "annotations": []}"#, "'core:version' is required"),
        (r#"{"global": {"core:datatype": "x16", "core:version": "1.2.6"}, "captures": [], "annotations": []}"#, "does not match"),
        (r#"{"global": {"core:datatype": "ci16_le", "core:version": "1.2.6"}, "captures": [{"core:sample_start": 0,
             "core:datetime": "26 Dec 2026"}], "annotations": []}"#, "does not match"),
    ] {
        let p = d.join("bad.sigmf-meta");
        std::fs::write(&p, bad).unwrap();
        let e = schema_errors(&p);
        assert!(e.contains(want), "{bad}: {e:?}");
    }
    std::fs::remove_dir_all(&d).unwrap();
}

/// U57: every b210: key the writer can produce is described in the
/// extension's file, and the file describes no key that is never written.
#[test]
fn the_namespace_is_declared_and_every_field_described() {
    let d = dir("ext");
    let data = d.join("x_ch0.raw");
    let mut m = radio();
    if let Some(b) = m.b210.as_mut() { b.chip_test = Some("tone".into()); }
    capture::write_meta(&data, &m).unwrap();
    let text = std::fs::read_to_string(d.join("x_ch0.sigmf-meta")).unwrap();
    std::fs::remove_dir_all(&d).unwrap();
    let written: std::collections::BTreeSet<String> = text.split('"').filter_map(|w| w.strip_prefix("b210:"))
        .map(str::to_string).collect();
    let doc = std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("sigmf/b210.sigmf-ext.md")).unwrap();
    let described: std::collections::BTreeSet<String> = doc.lines().filter(|l| l.starts_with("| `"))
        .filter_map(|l| l.split('`').nth(1)).map(str::to_string).collect();
    assert_eq!(written, described);
    assert!(doc.contains(&format!("Version {}", capture::EXTENSION_VERSION)), "the doc's version");
}
