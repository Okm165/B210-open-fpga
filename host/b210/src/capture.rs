// SPDX-License-Identifier: GPL-3.0-or-later

//! One channel of I/Q samples on disk, and the arithmetic every view of it
//! needs.
//!
//! File format: little-endian signed 16-bit interleaved I, Q, I, Q, ... -
//! the natural output of the codecs (sc12 codes sign-extended into i16, or
//! the full 16 bits of sc16). One file per channel: `capture` writes
//! `<prefix>_ch0.raw`, `<prefix>_ch1.raw`, so any tool (and any number of
//! them) can read one channel without knowing the stream's channel mask.
//! The file name, not the length, identifies the channel.

use serde::{Deserialize, Serialize};
use std::fs::File;
use std::io::{self, Read};
use std::path::{Path, PathBuf};

/// Full scale of the codes: 12-bit two's complement, -2048 ..= 2047. Both
/// wire formats carry 12-bit codes (sc16 has them in its top 12 bits), so a
/// capture file always holds codes in this range.
pub const FULL_SCALE: f64 = 2048.0;

/// What a capture file holds, kept beside it as `<file stem>.toml` so a
/// tool reading the file needs no flags to interpret it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Meta {
    /// sample times per second
    pub rate_hz: f64,
    /// channel number on the board
    pub channel: usize,
    /// rx source register setting the capture was taken with
    pub source: String,
    /// sample times the stream lost while writing this file (0: a continuous
    /// record). A file with `lost > 0` is a splice of two or more stretches:
    /// its spectrum is a diagnostic, not a measurement.
    #[serde(default)]
    pub lost: u64,
    /// When the file's first sample time was received: UTC, POSIX seconds,
    /// by the host clock. Taken from the first packet's arrival and the
    /// rate, so it is late by the transfer latency (the FPGA's ring and one
    /// USB transfer: milliseconds) and off by the host clock's own error.
    /// None: the writer did not know (a file from elsewhere).
    #[serde(default)]
    pub start_unix_s: Option<f64>,
    /// The AD9361's data-port test mode during a "radio" capture, as
    /// `b210-radio test CONFIG MODE` names it (tone, prbs, loopback): the
    /// values never passed the ADC (`quality::Origin::of`). None: the ADC.
    #[serde(default)]
    pub chip_test: Option<String>,
}

/// The UTC of sample time `at`, from one observation: sample time `seen`
/// had arrived by host time `wall`, at `rate` sample times per second.
pub fn unix_time_of(at: u64, seen: u64, wall: std::time::SystemTime, rate: f64) -> Option<f64> {
    let wall = wall.duration_since(std::time::UNIX_EPOCH).ok()?.as_secs_f64();
    Some(wall - (seen as f64 - at as f64) / rate)
}

/// The sidecar of a capture file: same path, extension `.toml`.
pub fn meta_path(file: &Path) -> PathBuf {
    file.with_extension("toml")
}

pub fn write_meta(file: &Path, m: &Meta) -> io::Result<()> {
    let text = toml::to_string(m).map_err(io::Error::other)?;
    std::fs::write(meta_path(file), text)
}

/// The sidecar, or None when there is none (a file from elsewhere).
pub fn read_meta(file: &Path) -> io::Result<Option<Meta>> {
    match std::fs::read_to_string(meta_path(file)) {
        Ok(t) => toml::from_str(&t).map(Some).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e)),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(e),
    }
}

/// The file of channel `c` for a capture prefix `prefix`: `prefix_ch<c>.raw`
/// with a trailing `.raw` of the prefix replaced, so `cap.raw` gives
/// `cap_ch0.raw` rather than `cap.raw_ch0.raw`.
pub fn channel_path(prefix: &Path, c: usize) -> PathBuf {
    let stem = prefix.file_stem().map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "capture".into());
    prefix.with_file_name(format!("{stem}_ch{c}.raw"))
}

/// `count` sample times of the channel starting at `first`, read in place:
/// `b210-plot` needs only its selected interval, not the whole channel.
pub fn read_range(path: &Path, first: usize, count: usize) -> io::Result<Vec<i16>> {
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
    Ok(bytes.as_chunks::<2>().0.iter().map(|b| i16::from_le_bytes(*b)).collect())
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
        assert_eq!(read_range(&path, 0, 1000).unwrap(), vals);
        assert_eq!(read_range(&path, 400, 100).unwrap(), vals[800..1000]);
        assert!(read_range(&path, 999, 2).is_err());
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
        assert_eq!(read_range(&p, 0, 2).unwrap(), vec![1, -2, 300, -4000]);
        std::fs::write(&p, [0u8; 6]).unwrap();
        assert!(read_range(&p, 0, 1).is_err(), "6 bytes is not whole I/Q pairs");
        let m = Meta { rate_hz: 30.72e6, channel: 1, source: "pattern".into(), lost: 0,
                       start_unix_s: Some(1_766_745_600.123_456), chip_test: Some("prbs".into()) };
        write_meta(&p, &m).unwrap();
        assert_eq!(read_meta(&p).unwrap(), Some(m));
        // 1 s of samples before the one seen at wall time 100 s began at 99 s
        let wall = std::time::UNIX_EPOCH + std::time::Duration::from_secs(100);
        assert_eq!(unix_time_of(1000, 1000 + 30_720_000, wall, 30.72e6), Some(99.0));
        assert_eq!(unix_time_of(5, 5, wall, 1.0), Some(100.0));
        // a sidecar from before `lost` existed is still a continuous record
        std::fs::write(meta_path(&p), "rate_hz = 1.0\nchannel = 0\nsource = \"radio\"\n").unwrap();
        assert_eq!(read_meta(&p).unwrap().map(|m| m.lost), Some(0));
        // a splice has to be written and read back
        let m = Meta { rate_hz: 30.72e6, channel: 0, source: "radio".into(), lost: 602_888, start_unix_s: None, chip_test: None };
        write_meta(&p, &m).unwrap();
        assert_eq!(read_meta(&p).unwrap(), Some(m));
        assert_eq!(read_meta(&dir.join("none.raw")).unwrap(), None);
        std::fs::write(meta_path(&p), "rate_hz = 1\nbogus = 2\n").unwrap();
        assert!(read_meta(&p).is_err(), "unknown keys are rejected");
        std::fs::remove_dir_all(&dir).ok();
    }
}
