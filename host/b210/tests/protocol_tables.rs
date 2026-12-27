// SPDX-License-Identifier: GPL-3.0-or-later

//! The packet header has three definitions: docs/PROTOCOL.md section 2 (the
//! table), fpga/rtl/protocol.vh (the RTL's constants and its header
//! comment) and `b210::proto` (the host's types and `field` table). Each is
//! read here from its file and compared with the others: a change to one
//! alone fails.

use b210::proto::field::{self, Field};
use b210::proto::{self, Channels, Flags, Format, Header, Kind, Length};
use std::path::Path;

fn read(rel: &str) -> String {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join(rel);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{}: {e}", p.display()))
}

/// The table of PROTOCOL.md section 2: (word, bits hi, bits lo, field text).
fn table() -> Vec<(usize, u32, u32, String)> {
    let doc = read("../../docs/PROTOCOL.md");
    let section = doc.split("\n## ").find(|s| s.starts_with("2. Packet header")).expect("PROTOCOL.md section 2");
    let rows: Vec<_> = section
        .lines()
        .filter(|l| l.starts_with('|'))
        .skip(2) // the column names and the separator
        .map(|l| {
            let cells: Vec<&str> = l.trim_matches('|').split('|').map(str::trim).collect();
            assert_eq!(cells.len(), 3, "{l}");
            let word = cells[0].parse().unwrap_or_else(|_| panic!("word: {l}"));
            let (hi, lo) = bits(cells[1]).unwrap_or_else(|| panic!("bits: {l}"));
            (word, hi, lo, cells[2].to_string())
        })
        .collect();
    assert!(rows.len() >= 10, "section 2's table not found: {rows:?}");
    rows
}

/// "15:0" or "16" as (hi, lo).
fn bits(s: &str) -> Option<(u32, u32)> {
    match s.split_once(':') {
        Some((h, l)) => Some((h.trim().parse().ok()?, l.trim().parse().ok()?)),
        None => s.trim().parse().ok().map(|b| (b, b)),
    }
}

/// A row's field name: the first `quoted` word, else the first word ("zero").
fn name(text: &str) -> &str {
    match text.strip_prefix('`') {
        Some(rest) => rest.split('`').next().unwrap(),
        None => text.split_whitespace().next().unwrap(),
    }
}

/// The `proto::field` a field name of PROTOCOL.md or protocol.vh means.
fn rust_field(word: usize, name: &str) -> Option<Field> {
    Some(match (word, name) {
        (0, "length") => field::LENGTH,
        (0, "type") => field::KIND,
        (0, "format") => field::FORMAT,
        (0, "channels") => field::CHANNELS,
        (0, "zero") => field::RESERVED0,
        (0, "version") => field::VERSION,
        (1, "sequence") => field::SEQUENCE,
        (1, "flags") => field::FLAGS,
        (1, "zero") => field::RESERVED1,
        _ => return None,
    })
}

fn from_bits(word: usize, hi: u32, lo: u32) -> Field {
    assert!(hi >= lo);
    Field { word, lo, width: hi - lo + 1 }
}

const FLAGS: [(&str, Flags); 4] = [
    ("HAS_TIME", Flags::HAS_TIME),
    ("START_OF_BURST", Flags::START_OF_BURST),
    ("END_OF_BURST", Flags::END_OF_BURST),
    ("OVERFLOW", Flags::OVERFLOW),
];

/// Word 1's bit of a flag.
fn flag_bit(f: Flags) -> u32 {
    assert_eq!(f.bits().count_ones(), 1, "{f:?}");
    field::FLAGS.lo + f.bits().trailing_zeros()
}

/// The name PROTOCOL.md gives a type, and protocol.vh's constant for it.
fn kind_names(k: Kind) -> (&'static str, &'static str) {
    match k {
        Kind::Rx => ("rx", "T_RX"),
        Kind::Tx => ("tx", "T_TX"),
        Kind::Command => ("command", "T_COMMAND"),
        Kind::Result => ("result", "T_RESULT"),
        Kind::Event => ("event", "T_EVENT"),
    }
}

/// "`type`: 0 rx, 1 tx" as [(0, "rx"), (1, "tx")].
fn codes(text: &str) -> Vec<(u8, String)> {
    let (_, list) = text.split_once(':').unwrap_or_else(|| panic!("no code list: {text}"));
    list.split(',')
        .map(|c| {
            let mut w = c.split_whitespace();
            let code = w.next().and_then(|c| c.parse().ok()).unwrap_or_else(|| panic!("code: {c}"));
            (code, w.next().unwrap_or_else(|| panic!("name: {c}")).to_string())
        })
        .collect()
}

#[test]
fn protocol_md_section_2_is_proto() {
    let mut seen = Vec::new();
    let mut flag_bits = Vec::new();
    for (word, hi, lo, text) in table() {
        let name = name(&text);
        let row = format!("word {word} [{hi}:{lo}] {text}");
        if let Some((_, f)) = FLAGS.iter().find(|(n, _)| *n == name) {
            assert_eq!((word, hi), (1, lo), "{row}: a flag is one bit of word 1");
            assert_eq!(flag_bit(*f), lo, "{row}: proto's {name}");
            flag_bits.push(lo);
            continue;
        }
        if name == "time" {
            // words 2-3, low word first
            let (want_hi, want_lo) = [(31, 0), (63, 32)][word - 2];
            assert_eq!((hi, lo), (31, 0), "{row}");
            assert!(text.contains(&format!("bits {want_hi}:{want_lo}")), "{row}");
            let h = Header {
                length: Length::MIN, kind: Kind::Rx, format: None, channels: Channels::NONE,
                sequence: 0, flags: Flags::empty(), time: 0x0123_4567_89AB_CDEF,
            };
            let b = h.encode();
            let w = u32::from_le_bytes(b[4 * word..4 * word + 4].try_into().unwrap());
            assert_eq!(w as u64, h.time >> want_lo & 0xFFFF_FFFF, "{row}");
            seen.push(Field { word, lo: want_lo, width: 32 });
            continue;
        }
        let f = rust_field(word, name).unwrap_or_else(|| panic!("{row}: no such field in proto"));
        assert_eq!(f, from_bits(word, hi, lo), "{row}: proto::field");
        seen.push(f);
        match name {
            "length" => {
                let (_, range) = text.split_once('(').expect("length's range");
                let n: Vec<usize> = range.split(|c: char| !c.is_ascii_digit()).filter_map(|s| s.parse().ok()).collect();
                assert_eq!(n, [Length::MIN.get(), Length::MAX.get()], "{row}");
                assert_eq!((Length::new(n[0] - 1), Length::new(n[1] + 1)), (None, None));
            }
            "type" => {
                let listed = codes(&text);
                for code in 0..1u16 << f.width {
                    let doc = listed.iter().find(|(c, _)| *c as u16 == code).map(|(_, n)| n.as_str());
                    let rust = Kind::from_code(code as u8).map(|k| kind_names(k).0);
                    assert_eq!(rust, doc, "{row}: type {code}");
                    if let Some(k) = Kind::from_code(code as u8) {
                        assert_eq!(k as u16, code);
                    }
                }
            }
            "format" => {
                let listed = codes(&text);
                assert!(listed.contains(&(0, "none".into())), "{row}: format 0 is a packet without samples");
                for code in 1..1u16 << f.width {
                    let doc = listed.iter().find(|(c, _)| *c as u16 == code).map(|(_, n)| n.clone());
                    let rust = Format::from_code(code as u8).map(|f| f.to_string());
                    assert_eq!(rust, doc, "{row}: format {code}");
                    if let Some(f) = Format::from_code(code as u8) {
                        assert_eq!(f as u16, code);
                    }
                }
            }
            "channels" => {
                // bit c = channel c: the field holds every set, nothing more
                assert_eq!(Channels::BOTH.bits() as u32, (1 << f.width) - 1, "{row}");
                assert_eq!(Channels::new(1 << f.width), None, "{row}");
            }
            "version" => {
                let v: u8 = text.rsplit(' ').next().unwrap().parse().expect("version number");
                assert_eq!(v, proto::HEADER_VERSION, "{row}");
            }
            _ => {}
        }
    }
    // the flags: word 1 field FLAGS exactly, every proto flag in the table
    flag_bits.sort();
    let want: Vec<u32> = (field::FLAGS.lo..field::FLAGS.lo + field::FLAGS.width).collect();
    assert_eq!(flag_bits, want, "flags in the table vs proto::field::FLAGS");
    assert_eq!(FLAGS.iter().fold(0, |a, (_, f)| a | f.bits()), (1 << field::FLAGS.width) - 1);
    // every proto field is a row, every row a proto field (FLAGS by its bits)
    let mut rows: Vec<Field> = seen.into_iter().filter(|f| f.word < 2).collect();
    rows.push(field::FLAGS);
    let key = |f: &Field| (f.word, f.lo);
    rows.sort_by_key(key);
    let mut all = field::ALL.to_vec();
    all.sort_by_key(key);
    assert_eq!(rows, all, "PROTOCOL.md section 2 vs proto::field::ALL");
}

/// protocol.vh's `localparam NAME = value;` lines, with the comment line
/// above each.
fn localparams(vh: &str) -> Vec<(String, u32, String)> {
    let mut out = Vec::new();
    let mut comment = String::new();
    for line in vh.lines() {
        let line = line.trim();
        if let Some(c) = line.strip_prefix("//") {
            comment = c.trim().to_string();
        } else if let Some(rest) = line.strip_prefix("localparam") {
            let (lhs, rhs) = rest.split_once('=').unwrap_or_else(|| panic!("{line}"));
            let name = lhs.split_whitespace().last().unwrap().to_string();
            let value = rhs.split(';').next().unwrap().trim();
            let value = value.rsplit_once("'d").map_or(value, |(_, v)| v);
            let value = value.parse().unwrap_or_else(|_| panic!("{line}"));
            out.push((name, value, comment.clone()));
        }
    }
    out
}

/// "header word 0 bits 19:16" in a comment, as the field it names.
fn comment_field(comment: &str) -> Option<Field> {
    let (_, rest) = comment.split_once("header word ")?;
    let mut w = rest.split_whitespace();
    let word = w.next()?.parse().ok()?;
    if w.next()? != "bits" {
        return None;
    }
    let (hi, lo) = bits(w.next()?)?;
    Some(from_bits(word, hi, lo))
}

#[test]
fn protocol_vh_is_proto() {
    let vh = read("../../fpga/rtl/protocol.vh");
    let params = localparams(&vh);
    let get = |name: &str| params.iter().find(|(n, ..)| n == name).unwrap_or_else(|| panic!("protocol.vh has no {name}"));

    let (_, version, comment) = get("VERSION");
    assert_eq!(*version, proto::HEADER_VERSION as u32, "VERSION");
    assert_eq!(comment_field(comment), Some(field::VERSION), "VERSION's comment: {comment}");

    // every T_* is a Kind and every Kind a T_*
    let types: Vec<_> = params.iter().filter(|(n, ..)| n.starts_with("T_")).collect();
    for (name, code, comment) in &types {
        let k = Kind::from_code(*code as u8).unwrap_or_else(|| panic!("{name} = {code}: no proto::Kind"));
        assert_eq!(kind_names(k).1, name.as_str(), "{name} = {code}: proto says {k:?}");
        assert_eq!(comment_field(comment), Some(field::KIND), "{name}'s comment: {comment}");
    }
    assert_eq!(types.len(), (0..=255).filter_map(Kind::from_code).count(), "T_* vs proto::Kind");

    for (name, f) in FLAGS {
        assert_eq!(get(name).1, flag_bit(f), "{name}: protocol.vh vs proto");
    }
}

/// protocol.vh's header comment ("Header word 0: version [31:28], ...")
/// names every field of words 0 and 1 at proto's bits.
#[test]
fn protocol_vh_header_comment_is_proto() {
    let vh = read("../../fpga/rtl/protocol.vh");
    let text: String = vh
        .lines()
        .map_while(|l| l.strip_prefix("//"))
        .map(|l| l.trim())
        .collect::<Vec<_>>()
        .join(" ");
    let (_, words) = text.split_once("Header word 0:").expect("protocol.vh: Header word 0");
    let (w0, w1) = words.split_once("Header word 1:").expect("protocol.vh: Header word 1");
    for (word, part) in [(0, w0), (1, w1)] {
        let mut named: Vec<Field> = part
            .split(',')
            .map(|piece| {
                let piece = piece.trim().trim_end_matches('.');
                let open = piece.find('[').unwrap_or_else(|| panic!("no bits: {piece}"));
                let close = piece.find(']').unwrap_or_else(|| panic!("no bits: {piece}"));
                let (hi, lo) = bits(&piece[open + 1..close]).unwrap_or_else(|| panic!("bits: {piece}"));
                let name = format!("{}{}", &piece[..open], &piece[close + 1..]);
                let f = rust_field(word, name.trim()).unwrap_or_else(|| panic!("word {word}: {piece}: no such field"));
                assert_eq!(f, from_bits(word, hi, lo), "protocol.vh's comment, word {word}: {piece}");
                f
            })
            .collect();
        let mut want: Vec<Field> = field::ALL.iter().copied().filter(|f| f.word == word).collect();
        let key = |f: &Field| f.lo;
        named.sort_by_key(key);
        want.sort_by_key(key);
        assert_eq!(named, want, "protocol.vh's comment names every field of word {word}");
    }
}

/// The protocol version: PROTOCOL.md section 6's version row states the
/// one the image reports, and `regs::PROTOCOL_VERSION` is the one the host accepts
/// (and nothing else: `Board::open` refuses another). Version 2: rx_ctrl
/// bit 2 (a refused start) and its refusal rules.
#[test]
fn protocol_md_version_row_is_the_hosts_protocol() {
    let doc = read("../../docs/PROTOCOL.md");
    let row = doc.lines().find(|l| l.starts_with("| 0x001 | version |")).expect("PROTOCOL.md version row");
    let v: u16 = row.split("[31:16] (").nth(1).and_then(|r| r.split(')').next()).and_then(|n| n.parse().ok())
        .unwrap_or_else(|| panic!("no '[31:16] (N)' in {row}"));
    assert_eq!(v, b210::regs::PROTOCOL_VERSION, "{row}");
    assert_eq!(b210::regs::PROTOCOL_VERSION, 2);
    // version 2's content is in the rx_ctrl row
    assert!(doc.contains("[2] = the last start was refused"));
}

/// The register protocol version has two definitions: protocol.vh's
/// `PROTOCOL_VERSION` (what regs.v reports at 0x001 [31:16]) and
/// `regs::PROTOCOL_VERSION` (the only one `Board::open` accepts). A change
/// to one alone fails here. The packet header's version is another
/// constant (`VERSION` / `proto::HEADER_VERSION`, `protocol_vh_is_proto`).
#[test]
fn protocol_vh_protocol_version_is_the_hosts() {
    let vh = read("../../fpga/rtl/protocol.vh");
    let params = localparams(&vh);
    let get = |name: &str| params.iter().find(|(n, ..)| n == name).unwrap_or_else(|| panic!("protocol.vh has no {name}")).1;
    assert_eq!(get("PROTOCOL_VERSION"), b210::regs::PROTOCOL_VERSION as u32, "protocol.vh vs regs::PROTOCOL_VERSION");
    // regs.v reports protocol.vh's, not a value of its own
    let regs_v = read("../../fpga/rtl/regs.v");
    assert!(regs_v.contains("`include \"protocol.vh\""), "regs.v includes protocol.vh");
    assert!(regs_v.contains("16'h001: reg_rdata <= {PROTOCOL_VERSION, BUILD_NUMBER};"));
    assert!(!regs_v.contains("localparam [15:0] PROTOCOL_VERSION"), "regs.v defines its own PROTOCOL_VERSION");
    // the two versions are distinct constants
    assert_eq!(get("VERSION"), proto::HEADER_VERSION as u32);
}

/// PROTOCOL.md section 6's register table, one row per address: "0x012 /
/// 0x013" and "time_set_lo / hi" are two rows, "0x080 + k - 1" six
/// ("events k"); "w / r" is both.
fn register_rows() -> Vec<(u16, String, b210::regs::Access)> {
    use b210::regs::Access;
    let doc = read("../../docs/PROTOCOL.md");
    let section = doc.split("\n## ").find(|s| s.starts_with("6. Registers")).expect("PROTOCOL.md section 6");
    let hex = |s: &str| u16::from_str_radix(s.trim().trim_start_matches("0x"), 16).unwrap_or_else(|_| panic!("address {s}"));
    let mut rows = Vec::new();
    for l in section.lines().filter(|l| l.starts_with("| 0x")) {
        let cells: Vec<&str> = l.trim_matches('|').split('|').map(str::trim).collect();
        let access = match cells[2] { "r" => Access::Read, "rw" | "w / r" => Access::ReadWrite, a => panic!("access {a}: {l}") };
        if let Some(base) = cells[0].strip_suffix(" + k - 1") {
            for k in 1..=6u16 {
                rows.push((hex(base) + k - 1, format!("{} {k}", cells[1]), access));
            }
        } else if let Some((a, b)) = cells[0].split_once(" / ") {
            let (lo, hi) = cells[1].split_once(" / ").unwrap_or_else(|| panic!("two names: {l}"));
            let stem = lo.strip_suffix("lo").unwrap_or_else(|| panic!("lo / hi: {l}"));
            rows.push((hex(a), lo.to_string(), access));
            rows.push((hex(b), format!("{stem}{hi}"), access));
        } else {
            rows.push((hex(cells[0]), cells[1].to_string(), access));
        }
    }
    assert!(rows.len() >= 25, "section 6's table not found: {rows:?}");
    rows
}

/// U21: regs::MAP, the table `b210 read/write` check addresses against,
/// is PROTOCOL.md section 6's, row for row.
#[test]
fn protocol_md_section_6_is_regs_map() {
    let doc = register_rows();
    let map: Vec<(u16, String, b210::regs::Access)> = b210::regs::MAP.iter().map(|(a, n, x)| (a.addr(), n.to_string(), *x)).collect();
    assert_eq!(map, doc);
}

// -- H6 C3: the crate's tables against regs.v and PROTOCOL.md 4 and 5, both ways --

/// The addresses of one `case (reg_addr)` block of regs.v: the one after
/// `start`, to its `endcase` (every `16'hXXX` in it).
fn case_block(v: &str, start: &str) -> std::collections::BTreeSet<u16> {
    let from = v.find(start).unwrap_or_else(|| panic!("{start} in regs.v"));
    let block = &v[from..from + v[from..].find("endcase").expect("endcase")];
    block.match_indices("16'h").map(|(i, _)| u16::from_str_radix(&block[i + 4..i + 7], 16).expect("16'hXXX")).collect()
}

/// STR-S6 / I20 (host part): `regs::MAP` is regs.v's decoder, both ways:
/// every readable row is in its read case and nothing else is; every
/// writable row in its write case and nothing else is. (U21 binds MAP to
/// PROTOCOL.md 6; this binds it to the RTL itself.)
#[test]
fn regs_map_is_regs_v_both_ways() {
    use b210::regs::{Access, MAP};
    let v = read("../../fpga/rtl/regs.v");
    let written = case_block(&v, "if (reg_we) case (reg_addr)");
    let readable = case_block(&v, "if (reg_re) case (reg_addr)");
    let map_read: std::collections::BTreeSet<u16> = MAP.iter().map(|(r, _, _)| r.addr()).collect();
    let map_write: std::collections::BTreeSet<u16> =
        MAP.iter().filter(|(_, _, a)| *a == Access::ReadWrite).map(|(r, _, _)| r.addr()).collect();
    assert_eq!(map_read, readable, "readable: MAP vs regs.v");
    assert_eq!(map_write, written, "writable: MAP vs regs.v");
    assert_eq!(map_read.len(), MAP.len(), "one row per address");
}

/// PROTOCOL.md 4's opcode table: (code, name) of each row.
fn opcode_rows() -> Vec<(u8, String)> {
    let md = read("../../docs/PROTOCOL.md");
    let from = md.find("| Opcode | Name |").expect("the opcode table");
    md[from..].lines().skip(2).take_while(|l| l.starts_with('|'))
        .map(|l| {
            let cells: Vec<&str> = l.split('|').map(str::trim).collect();
            (cells[1].parse().unwrap_or_else(|_| panic!("opcode: {l}")), cells[2].to_string())
        })
        .collect()
}

/// TYP-B4c / I20: PROTOCOL.md 4 is `proto::Op`, both ways: every operation
/// encodes to its row's opcode and every row is an operation, except the
/// one marked reserved, which nothing encodes and nothing decodes; the SPI
/// devices are `SpiDevice`'s; the result statuses are `replies`' decoding.
#[test]
fn protocol_md_section_4_is_proto_op() {
    use b210::proto::{Op, Spi24, SpiDevice, Status};
    use b210::units::{Micros, PollMs};
    let md = read("../../docs/PROTOCOL.md");
    let ops = [
        ("WRITE", Op::Write { addr: b210::regs::SCRATCH, data: 0 }),
        ("READ", Op::Read { addr: b210::regs::ID }),
        ("SPI", Op::Spi { device: SpiDevice::Ad9361, word: Spi24::MAX }),
        ("WAIT", Op::Wait { us: Micros(1) }),
        ("POLL", Op::Poll { mask: 1, value: 1, ms: PollMs(1) }),
    ];
    let encoded: Vec<(u8, String)> = ops.iter().map(|(n, op)| (op.encode()[3], n.to_string())).collect();
    let rows = opcode_rows();
    let (reserved, built): (Vec<_>, Vec<_>) = rows.into_iter().partition(|(_, n)| {
        md.contains(&format!("| {n} | reserved, not implemented"))
    });
    assert_eq!(built, encoded, "PROTOCOL.md 4's operations vs proto::Op");
    assert_eq!(reserved.iter().map(|(_, n)| n.as_str()).collect::<Vec<_>>(), ["AT"]);
    for (code, _) in &reserved {
        assert_eq!(Op::decode(&[0, 0, 0, *code, 0, 0, 0, 0]), None, "reserved opcode {code}");
    }
    // devices: "to device `arg`: 0 AD9361, 1 ADF4001"
    assert!(md.contains("to device `arg`: 0 AD9361, 1 ADF4001 (another `arg`: status 3)"));
    assert_eq!([SpiDevice::Ad9361 as u8, SpiDevice::Adf4001 as u8], [0, 1]);
    assert!((0..=u8::MAX).filter(|c| SpiDevice::from_code(*c).is_some()).eq([0, 1]));
    // statuses: "Status: 0 ok, 1 timeout (POLL), 2 reserved, not implemented, 3 unknown opcode"
    let from = md.find("Status: 0 ok").expect("the status list");
    let list: String = md[from..from + md[from..].find(" (and every").expect("end of list")].split_whitespace()
        .collect::<Vec<_>>().join(" ");
    assert_eq!(list, "Status: 0 ok, 1 timeout (POLL), 2 reserved, not implemented, 3 unknown opcode");
    let status = |s: u8| proto::replies(&[0, 0, s, 1, 0, 0, 0, 0])[0].status;
    assert_eq!([0, 1, 3].map(status), [Status::Ok, Status::Timeout, Status::UnknownOp]);
    assert_eq!(status(2), Status::Other(2), "2 is reserved: no name of its own");
    assert!((4..=u8::MAX).all(|s| status(s) == Status::Other(s)));
}

/// PROTOCOL.md 5's event code table: (code, name).
fn event_rows() -> Vec<(u8, String)> {
    let md = read("../../docs/PROTOCOL.md");
    let from = md.find("| Code | Name | Counts |").expect("the event code table");
    md[from..].lines().skip(2).take_while(|l| l.starts_with('|'))
        .map(|l| {
            let cells: Vec<&str> = l.split('|').map(str::trim).collect();
            (cells[1].parse().unwrap_or_else(|_| panic!("code: {l}")), cells[2].to_string())
        })
        .collect()
}

/// I20: PROTOCOL.md 5's event codes are `proto::EventCode`'s, both ways
/// (each code of the table decodes to its name, and no other code has a
/// name), and their counters are `regs::EVENTS`, "readable at 0x080 ..
/// 0x085" in code order.
#[test]
fn protocol_md_section_5_is_proto_events() {
    use b210::proto::EventCode;
    let decode = |code: u8| {
        let mut rec = vec![code, 0, 0, 0];
        rec.extend_from_slice(&[0; 12]);
        proto::events(&rec).unwrap()[0].code
    };
    let named: Vec<(u8, String)> = (0..=u8::MAX)
        .filter(|c| !matches!(decode(*c), EventCode::Other(_)))
        .map(|c| (c, decode(c).to_string()))
        .collect();
    assert_eq!(named, event_rows());
    let md = read("../../docs/PROTOCOL.md");
    assert!(md.contains("readable at\n0x080 .. 0x085") || md.contains("readable at 0x080 .. 0x085"));
    assert_eq!(b210::regs::EVENTS.map(|r| r.addr()), [0x080, 0x081, 0x082, 0x083, 0x084, 0x085]);
    assert_eq!(b210::regs::EVENTS.len(), event_rows().len());
}
