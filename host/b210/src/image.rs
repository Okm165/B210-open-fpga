// SPDX-License-Identifier: GPL-3.0-or-later

//! An FPGA image and its build record: the `.bin` scripts/build.sh writes
//! and the `.txt` it writes beside it (docs/DESIGN.md, the build's record).
//!
//! [`FpgaImage::open`] reads both and, before the board is touched,
//! refuses an image whose SHA-256 is not its record's `image` line, or
//! whose record says it speaks another protocol than this host's.
//! `board::Board::load` then refuses a loaded image whose identity
//! (protocol, build, commit, as its registers report them) is not the
//! record's. An image with no record beside it is loaded unchecked: the
//! board still refuses another protocol once it runs (`Board::identify`).
//! A record older than its `build` and `commit` lines is checked for what
//! it has.

use crate::board::Image;
use crate::regs;
use std::path::{Path, PathBuf};

/// The bytes of an FPGA image and what its record says of them.
#[derive(Clone, Debug)]
pub struct FpgaImage {
    path: PathBuf,
    bytes: Vec<u8>,
    record: Option<Record>,
}

/// An image's build record, as far as the host checks it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Record {
    /// Where it was read from: the image's path with the extension `txt`.
    pub path: PathBuf,
    /// The `image` line: the SHA-256 of the image, lowercase hex.
    pub sha256: String,
    /// The `protocol`, `build` and `commit` lines.
    pub identity: Recorded,
}

/// The identity a record gives its image; a line the record does not
/// have is `None` (a record written before the line was).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Recorded {
    pub protocol: Option<u16>,
    pub build: Option<u16>,
    pub commit: Option<u32>,
}

impl Recorded {
    /// Every field the record has is the loaded image's.
    pub fn agrees(&self, image: &Image) -> bool {
        self.protocol.is_none_or(|p| p == image.protocol)
            && self.build.is_none_or(|b| b == image.build)
            && self.commit.is_none_or(|c| c == image.commit)
    }
}

/// As [`Image`] prints, the fields the record has; then the lines it does
/// not have.
impl std::fmt::Display for Recorded {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        let mut have = Vec::new();
        let mut missing = Vec::new();
        match self.protocol { Some(p) => have.push(format!("protocol {p}")), None => missing.push("protocol") }
        match self.build { Some(b) => have.push(format!("build {b}")), None => missing.push("build") }
        match self.commit { Some(c) => have.push(format!("commit {c:08x}")), None => missing.push("commit") }
        write!(f, "{}", have.join(", "))?;
        if !missing.is_empty() {
            let lines = match missing.as_slice() {
                [one] => format!("no {one} line"),
                [a, b] => format!("no {a} or {b} line"),
                _ => "no protocol, build or commit line".into(),
            };
            write!(f, "{}{lines}", if have.is_empty() { "" } else { "; " })?;
        }
        Ok(())
    }
}

/// Why an image is not loaded.
#[derive(Debug, thiserror::Error)]
pub enum ImageError {
    #[error("no FPGA image at {}: `just build` makes build/fpga/b210.bin from fpga/rtl; to load another, give its \
             path (`just load PATH`, `b210 load PATH`)", .0.display())]
    NotFound(PathBuf),
    #[error("{}: {source}", path.display())]
    Read { path: PathBuf, source: std::io::Error },
    #[error("{} line {line}: {what}", path.display())]
    Record { path: PathBuf, line: usize, what: String },
    #[error("{}: SHA-256 {got}, but its record {} says {want}: not the image the record describes",
            image.display(), record.display())]
    Hash { image: PathBuf, record: PathBuf, got: String, want: String },
    #[error("{}: built for protocol {protocol} (its record {}), this host speaks {host}: load an image of this \
             host's protocol", image.display(), record.display(), host = regs::PROTOCOL_VERSION)]
    Protocol { image: PathBuf, record: PathBuf, protocol: u16 },
}

impl FpgaImage {
    /// Read the image at `path` and its record beside it (the extension
    /// `txt`), and check the image against the record: its SHA-256, and
    /// the protocol it was built for. No record is no check
    /// ([`FpgaImage::record`] is `None`); a record that cannot be read, or
    /// whose `image`, `protocol`, `build` or `commit` line is malformed or
    /// repeated, or that has no `image` line, is refused.
    pub fn open(path: &Path) -> Result<FpgaImage, ImageError> {
        let bytes = std::fs::read(path).map_err(|source| match source.kind() {
            std::io::ErrorKind::NotFound => ImageError::NotFound(path.to_path_buf()),
            _ => ImageError::Read { path: path.to_path_buf(), source },
        })?;
        let record_path = path.with_extension("txt");
        let record = match std::fs::read_to_string(&record_path) {
            Ok(text) => Some((record_path, text)),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
            Err(source) => return Err(ImageError::Read { path: record_path, source }),
        };
        FpgaImage::checked(path.to_path_buf(), bytes, record)
    }

    /// The checks of [`FpgaImage::open`] on what it read.
    pub(crate) fn checked(path: PathBuf, bytes: Vec<u8>, record: Option<(PathBuf, String)>) -> Result<FpgaImage, ImageError> {
        let record = match record {
            None => None,
            Some((record_path, text)) => {
                let r = Record::parse(record_path, &text)?;
                let got = crate::usb::sha256_hex(&bytes);
                if got != r.sha256 {
                    return Err(ImageError::Hash { image: path, record: r.path, got, want: r.sha256 });
                }
                if let Some(protocol) = r.identity.protocol.filter(|&p| p != regs::PROTOCOL_VERSION) {
                    return Err(ImageError::Protocol { image: path, record: r.path, protocol });
                }
                Some(r)
            }
        };
        Ok(FpgaImage { path, bytes, record })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    /// The record the image was checked against; `None`: there was none.
    pub fn record(&self) -> Option<&Record> {
        self.record.as_ref()
    }
}

impl Record {
    /// The lines the host checks, each `key value...` (the key, then
    /// spaces): `image` the SHA-256 (64 lowercase hex digits), `protocol`
    /// and `build` decimal, `commit` 8 hex digits; the value's first word.
    /// Every other line is the build's and not read here.
    fn parse(path: PathBuf, text: &str) -> Result<Record, ImageError> {
        let mut sha256 = None;
        let mut identity = Recorded::default();
        for (i, line) in text.lines().enumerate() {
            let (key, rest) = line.split_once(' ').unwrap_or((line, ""));
            let value = rest.split_whitespace().next().unwrap_or("");
            let bad = |what: &str| ImageError::Record { path: path.clone(), line: i + 1, what: format!("{key} {value:?}: {what}") };
            let once = |seen: bool| if seen { Err(bad("a second such line")) } else { Ok(()) };
            match key {
                "image" => {
                    once(sha256.is_some())?;
                    if value.len() != 64 || !value.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b)) {
                        return Err(bad("not a SHA-256 (64 lowercase hex digits)"));
                    }
                    sha256 = Some(value.to_owned());
                }
                "protocol" => {
                    once(identity.protocol.is_some())?;
                    identity.protocol = Some(decimal(value).ok_or_else(|| bad("not a decimal number below 2^16"))?);
                }
                "build" => {
                    once(identity.build.is_some())?;
                    identity.build = Some(decimal(value).ok_or_else(|| bad("not a decimal number below 2^16"))?);
                }
                "commit" => {
                    once(identity.commit.is_some())?;
                    let hex = value.len() == 8 && value.bytes().all(|b| b.is_ascii_hexdigit());
                    identity.commit = Some(hex.then(|| u32::from_str_radix(value, 16).ok()).flatten()
                        .ok_or_else(|| bad("not 8 hex digits"))?);
                }
                _ => {}
            }
        }
        let sha256 = sha256.ok_or_else(|| ImageError::Record { path: path.clone(), line: 0, what: "no image line \
                                                                 (the image's SHA-256)".into() })?;
        Ok(Record { path, sha256, identity })
    }
}

/// Digits only (no sign, no space), in range.
fn decimal(s: &str) -> Option<u16> {
    if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    s.parse().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    const BYTES: &[u8] = b"an image";
    /// sha256 of BYTES
    fn sha() -> String {
        crate::usb::sha256_hex(BYTES)
    }

    fn check(record: &str) -> Result<FpgaImage, ImageError> {
        FpgaImage::checked("x.bin".into(), BYTES.to_vec(), Some(("x.txt".into(), record.to_owned())))
    }

    /// A record as scripts/build.sh writes it now, its lines in its order.
    fn written(protocol: u16) -> String {
        format!("image    {}\ndesign   b210 BUILD_NUMBER=43546 BUILD_COMMIT=1811276571\nxdc      fpga/b210.xdc\n\
                 source   6bf5e31b3fcc2c655c48bdaf05ffb2243de813f1 + uncommitted changes\n\
                 protocol {protocol} (fpga/rtl/protocol.vh PROTOCOL_VERSION, register 0x001 [31:16])\n\
                 build    43546 (BUILD_NUMBER, register 0x001 [15:0])\n\
                 commit   6bf5e31b (BUILD_COMMIT, register 0x002)\n\
                 timing   'bus_clk': 105.31 MHz (PASS at 100.00 MHz)\n", sha())
    }

    #[test]
    fn a_record_gives_the_hash_and_the_identity() {
        let i = check(&written(regs::PROTOCOL_VERSION)).unwrap();
        let r = i.record().unwrap();
        assert_eq!((r.path.as_path(), r.sha256.as_str()), (Path::new("x.txt"), sha().as_str()));
        assert_eq!(r.identity, Recorded { protocol: Some(2), build: Some(43546), commit: Some(0x6bf5_e31b) });
        assert_eq!(r.identity.to_string(), "protocol 2, build 43546, commit 6bf5e31b");
        assert_eq!(i.bytes(), BYTES);
        let loaded = Image { protocol: 2, build: 43546, commit: 0x6bf5_e31b };
        assert!(r.identity.agrees(&loaded));
        for other in [Image { build: 43547, ..loaded }, Image { commit: 0x6bf5_e31c, ..loaded }, Image { protocol: 3, ..loaded }] {
            assert!(!r.identity.agrees(&other), "{other}");
        }
    }

    /// The records written before the build and commit lines: checked for
    /// what they have; a record with no identity at all agrees with any.
    #[test]
    fn an_older_record_is_checked_for_what_it_has() {
        let old = format!("image    {}\nprotocol 2 (fpga/rtl/protocol.vh PROTOCOL_VERSION, register 0x001 [31:16])\n", sha());
        let r = check(&old).unwrap().record().unwrap().identity;
        assert_eq!(r, Recorded { protocol: Some(2), build: None, commit: None });
        assert_eq!(r.to_string(), "protocol 2; no build or commit line");
        assert!(r.agrees(&Image { protocol: 2, build: 1, commit: 2 }));
        let none = check(&format!("image    {}\n", sha())).unwrap().record().unwrap().identity;
        assert_eq!(none.to_string(), "no protocol, build or commit line");
        assert!(none.agrees(&Image { protocol: 7, build: 1, commit: 2 }));
        let one = Recorded { protocol: Some(2), build: Some(1), commit: None };
        assert_eq!(one.to_string(), "protocol 2, build 1; no commit line");
    }

    /// Refused before the board is touched: another image's record, a
    /// record of another protocol, and a record the host cannot read.
    #[test]
    fn an_image_its_record_does_not_describe_is_refused() {
        let other = written(regs::PROTOCOL_VERSION).replacen(&sha(), &"0".repeat(64), 1);
        let e = check(&other).unwrap_err();
        assert!(matches!(&e, ImageError::Hash { got, .. } if *got == sha()), "{e:?}");
        assert_eq!(e.to_string(), format!("x.bin: SHA-256 {}, but its record x.txt says {}: not the image the record \
                                           describes", sha(), "0".repeat(64)));
        let e = check(&written(1)).unwrap_err();
        assert_eq!(e.to_string(), "x.bin: built for protocol 1 (its record x.txt), this host speaks 2: load an image \
                                   of this host's protocol");
        for (record, line, what) in [
            ("design b210\n".to_owned(), 0, "no image line"),
            (format!("image    {}\nimage    {}\n", sha(), sha()), 2, "a second such line"),
            ("image    ABC\n".to_owned(), 1, "not a SHA-256"),
            (format!("image    {}\nprotocol two\n", sha()), 2, "not a decimal number"),
            (format!("image    {}\nbuild    65536 (BUILD_NUMBER)\n", sha()), 2, "not a decimal number below 2^16"),
            (format!("image    {}\nbuild    -1\n", sha()), 2, "not a decimal number"),
            (format!("image    {}\ncommit   6bf5e31\n", sha()), 2, "not 8 hex digits"),
            (format!("image    {}\ncommit   +bf5e31b\n", sha()), 2, "not 8 hex digits"),
            (format!("image    {}\ncommit   6bf5e31b\ncommit   6bf5e31b\n", sha()), 3, "a second such line"),
        ] {
            let e = check(&record).unwrap_err();
            assert!(matches!(&e, ImageError::Record { line: l, what: w, .. } if *l == line && w.contains(what)),
                    "{record:?}: {e:?}");
        }
    }

    /// From files: the record beside the image, no record, no image.
    #[test]
    fn open_reads_the_record_beside_the_image() {
        let dir = std::env::temp_dir().join(format!("b210-image-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let bin = dir.join("try.bin");
        std::fs::write(&bin, BYTES).unwrap();
        let unchecked = FpgaImage::open(&bin).unwrap();
        assert_eq!((unchecked.path(), unchecked.record()), (bin.as_path(), None));
        std::fs::write(dir.join("try.txt"), written(regs::PROTOCOL_VERSION)).unwrap();
        let r = FpgaImage::open(&bin).unwrap().record().cloned().unwrap();
        assert_eq!((r.path, r.identity.build), (dir.join("try.txt"), Some(43546)));
        std::fs::write(dir.join("try.txt"), written(1)).unwrap();
        assert!(matches!(FpgaImage::open(&bin), Err(ImageError::Protocol { protocol: 1, .. })));
        let e = FpgaImage::open(&dir.join("none.bin")).unwrap_err().to_string();
        assert!(e.contains("none.bin") && e.contains("just build") && e.contains("just load PATH"), "{e}");
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
