// SPDX-License-Identifier: GPL-3.0-or-later

//! One channel of I/Q samples on disk, and the arithmetic every view of it
//! needs.
//!
//! File format: little-endian signed 16-bit interleaved I, Q, I, Q, ...,
//! each 12-bit code left-justified (code << 4: SigMF's ci16_le at full
//! scale, as UHD writes a B2xx's sc16). One file per channel: `capture`
//! writes `<prefix>_ch0.raw`, `<prefix>_ch1.raw`, so any tool (and any
//! number of them) can read one channel without knowing the stream's
//! channel mask; beside each its SigMF metadata, `<prefix>_chN.sigmf-meta`
//! (`Meta`). The file name, not the length, identifies the channel.

// The casts here read and write recorded files: one that could lose a bit or
// a sign, or that `From` would write, is refused; each deliberate one is
// allowed where it is made, with the reason.
#![deny(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_possible_wrap, clippy::cast_lossless)]

use std::fs::File;
use std::io::{self, Read};
use std::path::{Path, PathBuf};

use crate::sample::{Codes, ADC_BITS};

/// A code as the file holds it: left-justified, full scale +-32768.
pub fn to_file(code: i16) -> i16 {
    code << (16 - ADC_BITS)
}

/// The SigMF version the metadata is written against (tests/sigmf/).
pub const SIGMF_VERSION: &str = "1.2.6";
/// This crate's SigMF extension: its fields, units and meanings are
/// host/b210/sigmf/b210.sigmf-ext.md.
pub const EXTENSION: &str = "b210";
pub const EXTENSION_VERSION: &str = "1.0.0";

/// A recording's metadata (`<file stem>.sigmf-meta`, SigMF 1.2: the core
/// fields this crate uses, and its own namespace's), so a tool reading the
/// file needs no flags to interpret it.
#[derive(Clone, Debug, PartialEq)]
pub struct Meta {
    /// core:sample_rate, sample times per second; None: not stated
    pub rate_hz: Option<f64>,
    /// the first capture segment's core:frequency: the rx LO, Hz
    pub lo_hz: Option<f64>,
    /// the first segment's core:datetime as UTC POSIX seconds: when the
    /// file's first sample time was received, by the host clock (taken
    /// from the first packet's arrival and the rate, so late by the
    /// transfer latency - the FPGA's ring and one USB transfer:
    /// milliseconds - and off by the host clock's own error)
    pub start_unix_s: Option<f64>,
    /// core:hw
    pub hw: Option<String>,
    /// the b210 namespace; None: a file from elsewhere
    pub b210: Option<B210>,
}

/// The `b210:` fields (host/b210/sigmf/b210.sigmf-ext.md).
#[derive(Clone, Debug, PartialEq)]
pub struct B210 {
    /// the board's rx channel
    pub channel: usize,
    /// the FPGA's rx source: radio, pattern, loopback
    pub source: String,
    /// the AD9361's data-port test mode during a radio capture (tone, prbs,
    /// loopback): the values never passed the ADC (`quality::Origin::of`).
    /// None: the ADC.
    pub chip_test: Option<String>,
    /// the wire format streamed: sc12 or sc16
    pub format: String,
    /// significant bits of each value, left-justified (`ADC_BITS`)
    pub adc_bits: u32,
    /// sample times the stream lost while writing this file (0: a continuous
    /// record). A file with `lost > 0` is a splice of two or more stretches:
    /// its spectrum is a diagnostic, not a measurement.
    pub lost: u64,
    /// radio: the channel's rx gain, read back from the chip, dB
    pub gain_db: Option<f64>,
    /// radio: the rx baseband filter's bandwidth, read back, Hz
    pub bandwidth_hz: Option<f64>,
}

impl Meta {
    /// The source and test mode by which `quality::Origin::of` tells an
    /// ADC's values from a digital source's: a file from elsewhere is
    /// taken as a radio's.
    pub fn source(&self) -> (&str, Option<&str>) {
        self.b210.as_ref().map_or(("radio", None), |b| (b.source.as_str(), b.chip_test.as_deref()))
    }

    /// Sample times lost while writing (0 for a file from elsewhere).
    pub fn lost(&self) -> u64 {
        self.b210.as_ref().map_or(0, |b| b.lost)
    }

    /// The right shift that turns the file's values into 12-bit codes: a
    /// ci16 file is at full scale +-32768, so 4 always. Exact when its
    /// low 4 bits are 0 (`lossless`: b210:adc_bits 12); of another file
    /// the top 12 bits are kept.
    pub fn shift(&self) -> u32 {
        16 - ADC_BITS
    }

    /// Whether `shift` loses nothing: the file states 12 significant bits.
    pub fn lossless(&self) -> bool {
        self.b210.as_ref().is_some_and(|b| b.adc_bits <= ADC_BITS)
    }
}

/// The right shift of a file with metadata `meta`, or of a bare file (no
/// .sigmf-meta: 12-bit codes as they are, the raw path for any i16 file).
pub fn shift_of(meta: Option<&Meta>) -> u32 {
    meta.map_or(0, Meta::shift)
}

/// The UTC of sample time `at`, from one observation: sample time `seen`
/// had arrived by host time `wall`, at `rate` sample times per second.
pub fn unix_time_of(at: u64, seen: u64, wall: std::time::SystemTime, rate: f64) -> Option<f64> {
    let wall = wall.duration_since(std::time::UNIX_EPOCH).ok()?.as_secs_f64();
    Some(wall - (seen as f64 - at as f64) / rate)
}

/// The metadata of a capture file: same path, extension `.sigmf-meta`.
pub fn meta_path(file: &Path) -> PathBuf {
    file.with_extension("sigmf-meta")
}

/// Write `m` as the SigMF metadata of `file` (whose name becomes
/// core:dataset: the `.raw` name every command uses is kept).
pub fn write_meta(file: &Path, m: &Meta) -> io::Result<()> {
    use serde_json::{Map, Value, json};
    let mut global = Map::new();
    global.insert("core:datatype".into(), json!("ci16_le"));
    global.insert("core:version".into(), json!(SIGMF_VERSION));
    global.insert("core:num_channels".into(), json!(1));
    global.insert("core:recorder".into(), json!(concat!("b210 capture ", env!("CARGO_PKG_VERSION"))));
    if let Some(name) = file.file_name().and_then(|n| n.to_str()) {
        global.insert("core:dataset".into(), json!(name));
    }
    if let Some(r) = m.rate_hz { global.insert("core:sample_rate".into(), json!(r)); }
    if let Some(hw) = &m.hw { global.insert("core:hw".into(), json!(hw)); }
    let mut segment = Map::new();
    segment.insert("core:sample_start".into(), json!(0));
    if let Some(f) = m.lo_hz { segment.insert("core:frequency".into(), json!(f)); }
    if let Some(t) = m.start_unix_s {
        segment.insert("core:datetime".into(), json!(iso_utc(t)));
    }
    if let Some(b) = &m.b210 {
        global.insert("core:extensions".into(),
                      json!([{ "name": EXTENSION, "version": EXTENSION_VERSION, "optional": true }]));
        global.insert("b210:channel".into(), json!(b.channel));
        global.insert("b210:source".into(), json!(b.source));
        if let Some(t) = &b.chip_test { global.insert("b210:chip_test".into(), json!(t)); }
        global.insert("b210:format".into(), json!(b.format));
        global.insert("b210:adc_bits".into(), json!(b.adc_bits));
        global.insert("b210:lost".into(), json!(b.lost));
        if let Some(g) = b.gain_db { global.insert("b210:rx_gain_db".into(), json!(g)); }
        if let Some(w) = b.bandwidth_hz { global.insert("b210:rx_bandwidth_hz".into(), json!(w)); }
        if m.start_unix_s.is_some() {
            segment.insert("b210:start_source".into(), json!(START_SOURCE));
        }
    }
    let doc = json!({ "global": Value::Object(global), "captures": [Value::Object(segment)], "annotations": [] });
    let text = serde_json::to_string_pretty(&doc).map_err(io::Error::other)?;
    std::fs::write(meta_path(file), text + "\n")
}

/// b210:start_source: how core:datetime was obtained.
pub const START_SOURCE: &str = "host clock at the first packet's arrival";

/// The metadata, or None when there is none (a bare file). A file from
/// elsewhere is read for the core fields; one whose datatype is not
/// ci16_le is refused (every reader here takes 16-bit I/Q pairs).
pub fn read_meta(file: &Path) -> io::Result<Option<Meta>> {
    let text = match std::fs::read_to_string(meta_path(file)) {
        Ok(t) => t,
        Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(None),
        Err(e) => return Err(e),
    };
    let bad = |what: String| io::Error::new(io::ErrorKind::InvalidData, what);
    let doc: serde_json::Value = serde_json::from_str(&text).map_err(|e| bad(format!("not JSON: {e}")))?;
    let global = doc.get("global").ok_or_else(|| bad("no \"global\" object: not SigMF".into()))?;
    let datatype = global.get("core:datatype").and_then(|v| v.as_str()).unwrap_or("none");
    if datatype != "ci16_le" {
        return Err(bad(format!("core:datatype {datatype}: these tools read ci16_le (16-bit I/Q pairs) only")));
    }
    let segment = doc.get("captures").and_then(|c| c.get(0));
    let f64_of = |o: Option<&serde_json::Value>, k: &str| o.and_then(|o| o.get(k)).and_then(|v| v.as_f64());
    let str_of = |k: &str| global.get(k).and_then(|v| v.as_str()).map(str::to_string);
    let declared = global.get("core:extensions").and_then(|e| e.as_array())
        .is_some_and(|a| a.iter().any(|x| x.get("name").and_then(|n| n.as_str()) == Some(EXTENSION)));
    let b210 = if declared {
        let need = |k: &str| global.get(k).ok_or_else(|| bad(format!("{k} missing (the b210 extension declared)")));
        let int = |k: &str| need(k).and_then(|v| v.as_u64().ok_or_else(|| bad(format!("{k}: not a count"))));
        let text = |k: &str| need(k).and_then(|v| v.as_str().map(str::to_string).ok_or_else(|| bad(format!("{k}: not text"))));
        Some(B210 {
            channel: usize::try_from(int("b210:channel")?).map_err(|_| bad("b210:channel: not a channel".into()))?,
            source: text("b210:source")?,
            chip_test: str_of("b210:chip_test"),
            format: text("b210:format")?,
            adc_bits: u32::try_from(int("b210:adc_bits")?).map_err(|_| bad("b210:adc_bits: not a bit count".into()))?,
            lost: int("b210:lost")?,
            gain_db: f64_of(Some(global), "b210:rx_gain_db"),
            bandwidth_hz: f64_of(Some(global), "b210:rx_bandwidth_hz"),
        })
    } else {
        None
    };
    Ok(Some(Meta {
        rate_hz: f64_of(Some(global), "core:sample_rate"),
        lo_hz: f64_of(segment, "core:frequency"),
        start_unix_s: segment.and_then(|s| s.get("core:datetime")).and_then(|v| v.as_str()).and_then(parse_iso_utc),
        hw: str_of("core:hw"),
        b210,
    }))
}

/// Days from 1970-01-01 to a civil date (proleptic Gregorian; H. Hinnant).
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let doy = (153 * (m + if m > 2 { -3 } else { 9 }) + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

/// The civil date of a day count from 1970-01-01.
fn civil_from_days(z: i64) -> (i64, i64, i64) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (yoe + era * 400 + i64::from(m <= 2), m, d)
}

/// POSIX seconds as ISO 8601 UTC to the microsecond: "2025-12-26T10:40:00.123456Z".
// microseconds of a time a capture records: rounded, within i64 for any
// date a host clock gives
#[allow(clippy::cast_possible_truncation)]
pub fn iso_utc(t: f64) -> String {
    let us = (t * 1e6).round() as i64;
    let (s, us) = (us.div_euclid(1_000_000), us.rem_euclid(1_000_000));
    let (days, sod) = (s.div_euclid(86_400), s.rem_euclid(86_400));
    let (y, m, d) = civil_from_days(days);
    format!("{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}.{us:06}Z", sod / 3600, sod / 60 % 60, sod % 60)
}

/// "YYYY-MM-DDThh:mm:ss[.f]Z" as POSIX seconds; another form: None.
pub fn parse_iso_utc(s: &str) -> Option<f64> {
    let s = s.strip_suffix('Z').or_else(|| s.strip_suffix('z'))?;
    let (date, time) = s.split_once(['T', 't'])?;
    let mut d = date.splitn(3, '-').map(|x| x.parse::<i64>().ok());
    let (y, mo, da) = (d.next()??, d.next()??, d.next()??);
    let (hms, frac) = time.split_once('.').unwrap_or((time, ""));
    let mut t = hms.splitn(3, ':').map(|x| x.parse::<i64>().ok());
    let (h, mi, se) = (t.next()??, t.next()??, t.next()??);
    let frac: f64 = if frac.is_empty() { 0.0 } else { format!("0.{frac}").parse().ok()? };
    Some((days_from_civil(y, mo, da) * 86_400 + h * 3600 + mi * 60 + se) as f64 + frac)
}

/// The file of channel `c` for a capture prefix `prefix`: `prefix_ch<c>.raw`
/// with a trailing `.raw` of the prefix replaced, so `cap.raw` gives
/// `cap_ch0.raw` rather than `cap.raw_ch0.raw`.
pub fn channel_path(prefix: &Path, c: usize) -> PathBuf {
    let stem = prefix.file_stem().map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "capture".into());
    prefix.with_file_name(format!("{stem}_ch{c}.raw"))
}

/// `count` sample times of the channel starting at `first`, read in place
/// and shifted right by `shift` (`shift_of`) into 12-bit codes: `b210-plot`
/// needs only its selected interval, not the whole channel. The range and
/// the codes are checked here, once: a bare file (shift 0) of
/// values that are no codes is an error, not a panic in a histogram.
pub fn read_range(path: &Path, first: usize, count: usize, shift: u32) -> io::Result<Codes> {
    use std::io::{Seek, SeekFrom};
    let mut f = File::open(path)?;
    let len = f.metadata()?.len();
    if !len.is_multiple_of(4) {
        return Err(io::Error::new(io::ErrorKind::InvalidData,
            format!("{}: {len} bytes is not a whole number of I/Q pairs", path.display())));
    }
    let frames = (len / 4) as usize;
    if first.saturating_add(count) > frames {
        return Err(io::Error::new(io::ErrorKind::InvalidInput,
            format!("{}: sample times {first} .. {} of {frames}", path.display(), first + count)));
    }
    let mut bytes = vec![0u8; 4 * count];
    f.seek(SeekFrom::Start(4 * first as u64))?;
    f.read_exact(&mut bytes)?;
    let values = bytes.as_chunks::<2>().0.iter().map(|b| i16::from_le_bytes(*b) >> shift).collect();
    Codes::new(values).map_err(|e| io::Error::new(io::ErrorKind::InvalidData,
        format!("{}: sample time {}: {e}", path.display(), first + e.index / 2)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_range_reads_the_same_values_as_the_whole_file() {
        let path = std::env::temp_dir().join(format!("b210-iq-range-{}.raw", std::process::id()));
        let vals: Vec<i16> = (-1000..1000).collect();
        let mut bytes = Vec::new();
        for v in &vals { bytes.extend_from_slice(&v.to_le_bytes()); }
        std::fs::write(&path, &bytes).unwrap();
        // vals are (i, q) pairs: 1000 sample times
        assert_eq!(*read_range(&path, 0, 1000, 0).unwrap(), vals);
        assert_eq!(*read_range(&path, 400, 100, 0).unwrap(), vals[800..1000]);
        assert!(read_range(&path, 999, 2, 0).is_err());
        // left-justified codes come back exactly
        let bytes: Vec<u8> = vals.iter().flat_map(|v| to_file(*v).to_le_bytes()).collect();
        std::fs::write(&path, &bytes).unwrap();
        assert_eq!(*read_range(&path, 0, 1000, 4).unwrap(), vals);
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn channel_path_replaces_raw_and_keeps_other_extensions() {
        assert_eq!(channel_path(Path::new("/tmp/cap.raw"), 0), Path::new("/tmp/cap_ch0.raw"));
        assert_eq!(channel_path(Path::new("/tmp/cap.raw"), 1), Path::new("/tmp/cap_ch1.raw"));
        assert_eq!(channel_path(Path::new("/tmp/a.b.c"), 2), Path::new("/tmp/a.b_ch2.raw"));
        assert_eq!(channel_path(Path::new("/tmp/cap"), 1), Path::new("/tmp/cap_ch1.raw"));
    }

    #[test]
    fn round_trip_and_a_truncated_file_is_an_error() {
        let dir = std::env::temp_dir().join(format!("b210-iq-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("x_ch0.raw");
        std::fs::write(&p, [1i16, -2, 300, -4000].iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>()).unwrap();
        assert_eq!(*read_range(&p, 0, 1, 0).unwrap(), [1, -2]);
        // a bare file's value that is no code is refused where it is read
        let e = read_range(&p, 0, 2, 0).unwrap_err();
        assert_eq!(e.kind(), io::ErrorKind::InvalidData);
        assert!(e.to_string().ends_with("sample time 1: value -4000 at index 3 is no 12-bit code, expected -2048 to 2047"), "{e}");
        // the same file left-justified is codes: -4000 >> 4 = -250
        assert_eq!(*read_range(&p, 1, 1, 4).unwrap(), [300 >> 4, -250]);
        std::fs::write(&p, [0u8; 6]).unwrap();
        assert!(read_range(&p, 0, 1, 0).is_err(), "6 bytes is not whole I/Q pairs");
        let b210 = B210 { channel: 1, source: "pattern".into(), chip_test: Some("prbs".into()), format: "sc16".into(),
                          adc_bits: ADC_BITS, lost: 0, gain_db: Some(60.0), bandwidth_hz: Some(19_984_375.0) };
        let m = Meta { rate_hz: Some(30.72e6), lo_hz: Some(2.45e9), start_unix_s: Some(1_766_745_600.123_456),
                       hw: Some("B210".into()), b210: Some(b210.clone()) };
        write_meta(&p, &m).unwrap();
        assert_eq!(read_meta(&p).unwrap(), Some(m));
        // 1 s of samples before the one seen at wall time 100 s began at 99 s
        let wall = std::time::UNIX_EPOCH + std::time::Duration::from_secs(100);
        assert_eq!(unix_time_of(1000, 1000 + 30_720_000, wall, 30.72e6), Some(99.0));
        assert_eq!(unix_time_of(5, 5, wall, 1.0), Some(100.0));
        // a splice has to be written and read back
        let m = Meta { rate_hz: Some(30.72e6), lo_hz: None, start_unix_s: None, hw: None,
                       b210: Some(B210 { lost: 602_888, chip_test: None, gain_db: None, bandwidth_hz: None, ..b210 }) };
        write_meta(&p, &m).unwrap();
        assert_eq!(read_meta(&p).unwrap(), Some(m.clone()));
        assert_eq!((m.lost(), m.shift()), (602_888, 4));
        assert_eq!(read_meta(&dir.join("none.raw")).unwrap(), None);
        // a file from elsewhere: its core fields, 16 significant bits
        std::fs::write(meta_path(&p), r#"{"global": {"core:datatype": "ci16_le", "core:version": "1.0.0",
            "core:sample_rate": 2e6}, "captures": [{"core:sample_start": 0, "core:frequency": 1e9,
            "core:datetime": "2020-01-02T03:04:05Z"}], "annotations": []}"#).unwrap();
        let m = read_meta(&p).unwrap().unwrap();
        assert_eq!((m.rate_hz, m.lo_hz, m.start_unix_s, m.b210.is_none()), (Some(2e6), Some(1e9), Some(1_577_934_245.0), true));
        assert_eq!((m.shift(), m.lost(), m.source()), (4, 0, ("radio", None)));
        assert_eq!(shift_of(None), 0, "a bare file: codes as they are");
        std::fs::write(meta_path(&p), r#"{"global": {"core:datatype": "cf32_le", "core:version": "1.2.0"}}"#).unwrap();
        assert!(read_meta(&p).unwrap_err().to_string().contains("ci16_le"));
        std::fs::write(meta_path(&p), "rate_hz = 1\n").unwrap();
        assert!(read_meta(&p).is_err(), "the old sidecar's text is no SigMF");
        std::fs::remove_dir_all(&dir).ok();
    }

    /// ISO 8601 UTC both ways, across a leap day, a year's end and a
    /// microsecond carry.
    #[test]
    fn utc_text_round_trips() {
        for (t, text) in [(0.0, "1970-01-01T00:00:00.000000Z"), (951_782_400.5, "2000-02-29T00:00:00.500000Z"),
                          (1_767_225_599.999_999_6, "2026-01-01T00:00:00.000000Z"),
                          (1_766_745_600.123_456, "2025-12-26T10:40:00.123456Z")] {
            assert_eq!(iso_utc(t), text);
            assert!((parse_iso_utc(text).unwrap() - t).abs() < 1e-6, "{text}");
        }
        assert_eq!(parse_iso_utc("2025-12-26 10:40"), None);
    }
}
