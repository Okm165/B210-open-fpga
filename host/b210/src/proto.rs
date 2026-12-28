// SPDX-License-Identifier: GPL-3.0-or-later

//! The wire format of docs/PROTOCOL.md, both directions.
//!
//! Units throughout: lengths in bytes; `time` in ticks (sample periods at
//! the configured rate); sample values are the AD9361's 12-bit
//! two's-complement codes c in [-2048, 2047], held in `i16`.
//!
//! A [`Header`] holds only what the wire can carry: its fields are typed
//! ([`Length`], [`Channels`], [`Flags`]), so every value of it encodes and
//! `Header::decode(&h.encode()) == Ok(h)`. Decoding is strict: an undefined
//! code, a length outside 16 ..= 16384 or a reserved bit set (word 0
//! [27:26], word 1 [31:20]) is an error, as the FPGA's tx deframer treats
//! it. The bit positions are [`field`]'s, the one table both directions
//! use; tests/protocol_tables.rs checks it, the type and flag codes against
//! PROTOCOL.md section 2 and fpga/rtl/protocol.vh.

// The casts here pack and unpack the wire format: one that could lose a bit
// or a sign, or that `From` would write, is refused; each deliberate one is
// allowed where it is made, with the reason.
#![deny(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_possible_wrap, clippy::cast_lossless)]

use std::ops::{BitAnd, BitOr, BitOrAssign, Range};
use crate::regs::FpgaReg;
use crate::units::{Micros, PollMs};

/// FX3 DMA buffer of a data endpoint (EP2, EP6), bytes.
pub const DATA_BUFFER: usize = 16_384;
/// FX3 DMA buffer of a control endpoint (EP4, EP8) at SuperSpeed, bytes.
pub const CONTROL_BUFFER: usize = 1_024;
/// Every packet starts with this many header bytes.
pub const HEADER: usize = 16;
/// Payload of a full data packet: 16 368 = 2^4 x 3 x 11 x 31, so a whole
/// number of sample times for 3, 4, 6 and 8 bytes per sample time.
pub const PAYLOAD: usize = DATA_BUFFER - HEADER;
/// Operations per command packet: (1024 - 16) / 8.
pub const MAX_OPS: usize = (CONTROL_BUFFER - HEADER) / 8;
/// The packet header's version: word 0 [31:28] of every packet, the packet
/// layout (PROTOCOL.md 2, protocol.vh `VERSION`). Not the protocol version
/// an image reports in register 0x001, which covers registers and rules
/// too: that is `regs::PROTOCOL_VERSION`.
pub const HEADER_VERSION: u8 = 1;
/// The bus's data ceiling, bytes/s (section 3: 32 bits x 100 MHz): the
/// stream rate x bytes per sample time, rx and tx summed, must stay below it.
pub const BUS_BYTES_PER_SEC: f64 = 4.0 * 100e6;

/// A packet's type (word 0 [19:16]); the discriminant is its code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Rx = 0,
    Tx = 1,
    Command = 2,
    Result = 3,
    Event = 4,
}

impl Kind {
    /// The type of code `code`; None for a code PROTOCOL.md does not define.
    pub fn from_code(code: u8) -> Option<Kind> {
        Some(match code {
            0 => Kind::Rx,
            1 => Kind::Tx,
            2 => Kind::Command,
            3 => Kind::Result,
            4 => Kind::Event,
            _ => return None,
        })
    }
}

/// Samples on the wire (section 3); a header's format 0 (no samples) is
/// `Header::format == None`. A stream's setting, chosen on the command
/// line: "sc16", "sc12" (`--format`; its text is `Display` and `FromStr`,
/// the binaries' parser is theirs).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Format {
    /// Each value c << 4 in 16 bits: 4 bytes per complex sample.
    Sc16 = 1,
    /// Each value in 12 bits: 3 bytes per complex sample.
    Sc12 = 2,
}

impl std::fmt::Display for Format {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Format::Sc16 => "sc16",
            Format::Sc12 => "sc12",
        })
    }
}

impl std::str::FromStr for Format {
    type Err = String;

    fn from_str(s: &str) -> Result<Format, String> {
        Format::ALL.into_iter().find(|f| f.to_string() == s).ok_or_else(|| format!("{s:?}: expected sc16 or sc12"))
    }
}

impl Format {
    /// Every format, in code order.
    pub const ALL: [Format; 2] = [Format::Sc16, Format::Sc12];

    /// The format of code `code` (word 0 [23:20]); None for 0 (no samples:
    /// `Header::format == None`) and for a code PROTOCOL.md does not define.
    pub fn from_code(code: u8) -> Option<Format> {
        match code {
            1 => Some(Format::Sc16),
            2 => Some(Format::Sc12),
            _ => None,
        }
    }

    /// Bytes per sample time of `count` channels (I and Q each).
    pub fn bytes_per_time(self, count: usize) -> usize {
        match self {
            Format::Sc16 => 4 * count,
            Format::Sc12 => 3 * count,
        }
    }

    /// Sample times in a full data packet of a stream of `channels`:
    /// total, a stream has one channel or two.
    pub fn full_spp(self, channels: StreamChannels) -> usize {
        PAYLOAD / self.bytes_per_time(channels.count())
    }
}

/// The header's fields in words 0 and 1 (PROTOCOL.md 2); words 2-3 are
/// the time. `Header::encode` and `Header::decode` place and read every
/// field through these and nothing else.
pub mod field {
    /// Bits [lo, lo + width) of header word `word`.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub struct Field {
        pub word: usize,
        pub lo: u32,
        pub width: u32,
    }

    impl Field {
        /// The field's bits within its word.
        pub const fn mask(self) -> u32 {
            ((1u32 << self.width) - 1) << self.lo
        }

        /// The field's value in word `w`.
        pub const fn get(self, w: u32) -> u32 {
            (w & self.mask()) >> self.lo
        }

        /// `v` in the field's bits; bits of `v` above the field's width are
        /// not kept (the header's types never have any).
        pub const fn put(self, v: u32) -> u32 {
            (v << self.lo) & self.mask()
        }
    }

    pub const LENGTH: Field = Field { word: 0, lo: 0, width: 16 };
    pub const KIND: Field = Field { word: 0, lo: 16, width: 4 };
    pub const FORMAT: Field = Field { word: 0, lo: 20, width: 4 };
    pub const CHANNELS: Field = Field { word: 0, lo: 24, width: 2 };
    /// Zero.
    pub const RESERVED0: Field = Field { word: 0, lo: 26, width: 2 };
    pub const VERSION: Field = Field { word: 0, lo: 28, width: 4 };
    pub const SEQUENCE: Field = Field { word: 1, lo: 0, width: 16 };
    pub const FLAGS: Field = Field { word: 1, lo: 16, width: 4 };
    /// Zero.
    pub const RESERVED1: Field = Field { word: 1, lo: 20, width: 12 };
    /// Every field, words 0 and 1: together they cover both words once.
    pub const ALL: [Field; 9] = [LENGTH, KIND, FORMAT, CHANNELS, RESERVED0, VERSION, SEQUENCE, FLAGS, RESERVED1];
}

/// A header's `length`: meaningful bytes, header included, in
/// `HEADER ..= DATA_BUFFER`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Length(u16);

// the sizes are constants below 2^16 (PROTOCOL.md 2), or checked so
#[allow(clippy::cast_possible_truncation)]
impl Length {
    /// A header-only packet.
    pub const MIN: Length = Length(HEADER as u16);
    /// A full data packet.
    pub const MAX: Length = Length(DATA_BUFFER as u16);

    /// `bytes` as a length; None outside `HEADER ..= DATA_BUFFER`.
    pub const fn new(bytes: usize) -> Option<Length> {
        if HEADER <= bytes && bytes <= DATA_BUFFER { Some(Length(bytes as u16)) } else { None }
    }

    /// Bytes.
    pub const fn get(self) -> usize {
        self.0 as usize
    }
}

/// A set of channels, bit c = channel c present: the header's `channels`
/// (word 0 [25:24]), rx_ctrl's [9:8], a direction's enabled chains, a
/// stream's channels. The board has two, so a set is one of four.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Channels(u8);

impl Channels {
    pub const NONE: Channels = Channels(0b00);
    pub const CH0: Channels = Channels(0b01);
    pub const CH1: Channels = Channels(0b10);
    pub const BOTH: Channels = Channels(0b11);

    /// The set of mask `bits`; None if a bit above channel 1 is set.
    pub const fn new(bits: u8) -> Option<Channels> {
        if bits <= Channels::BOTH.0 { Some(Channels(bits)) } else { None }
    }

    /// The first `n` channels: one channel of a stream or a direction is
    /// channel 0. None for n > 2.
    pub const fn first(n: usize) -> Option<Channels> {
        match n {
            0 => Some(Channels::NONE),
            1 => Some(Channels::CH0),
            2 => Some(Channels::BOTH),
            _ => None,
        }
    }

    /// The mask: bit c = channel c.
    pub const fn bits(self) -> u8 {
        self.0
    }

    /// The number of channels in the set.
    pub const fn count(self) -> usize {
        self.0.count_ones() as usize
    }

    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Whether channel `c` is in the set (false for c >= 2).
    pub const fn contains(self, c: usize) -> bool {
        c < 2 && self.0 >> c & 1 != 0
    }

    /// Whether every channel of `self` is in `other`.
    pub const fn is_subset(self, other: Channels) -> bool {
        self.0 & !other.0 == 0
    }
}

impl BitAnd for Channels {
    type Output = Channels;
    fn bitand(self, o: Channels) -> Channels {
        Channels(self.0 & o.0)
    }
}

impl BitOr for Channels {
    type Output = Channels;
    fn bitor(self, o: Channels) -> Channels {
        Channels(self.0 | o.0)
    }
}

/// A set of the header's four flags (word 1 [19:16]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Flags(u8);

impl Flags {
    /// Words 2-3 are valid.
    pub const HAS_TIME: Flags = Flags(1 << 0);
    pub const START_OF_BURST: Flags = Flags(1 << 1);
    pub const END_OF_BURST: Flags = Flags(1 << 2);
    /// rx samples were dropped before this packet (ignored on tx).
    pub const OVERFLOW: Flags = Flags(1 << 3);

    pub const fn empty() -> Flags {
        Flags(0)
    }

    /// The set of `bits` (bit k = word 1 bit 16 + k); None if a bit above
    /// OVERFLOW is set.
    pub const fn new(bits: u8) -> Option<Flags> {
        if bits <= 0xF { Some(Flags(bits)) } else { None }
    }

    pub const fn bits(self) -> u8 {
        self.0
    }

    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Whether every flag of `f` is set.
    pub const fn contains(self, f: Flags) -> bool {
        self.0 & f.0 == f.0
    }
}

impl BitOr for Flags {
    type Output = Flags;
    fn bitor(self, o: Flags) -> Flags {
        Flags(self.0 | o.0)
    }
}

impl BitOrAssign for Flags {
    fn bitor_assign(&mut self, o: Flags) {
        self.0 |= o.0;
    }
}

/// A packet header (PROTOCOL.md 2). Every value is a valid header:
/// `encode` is total and `Header::decode(&h.encode()) == Ok(h)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Meaningful bytes, header included.
    pub length: Length,
    pub kind: Kind,
    /// None: format 0, a packet without samples.
    pub format: Option<Format>,
    pub channels: Channels,
    pub sequence: u16,
    pub flags: Flags,
    /// Tick of the first sample time (valid with `Flags::HAS_TIME`).
    pub time: u64,
}

/// What was wrong with a packet, and what PROTOCOL.md expects instead.
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum Error {
    /// Fewer than `HEADER` bytes: how many.
    #[error("{0} bytes, shorter than the {HEADER}-byte header")]
    Short(usize),
    /// Word 0 [31:28] is not `HEADER_VERSION`.
    #[error("header version {0} (word 0 bits 31:28), expected {HEADER_VERSION}")]
    Version(u8),
    /// Word 0 [19:16] is no type code.
    #[error("header type {0} (word 0 bits 19:16), expected 0 rx, 1 tx, 2 command, 3 result or 4 event")]
    Kind(u8),
    /// Word 0 [23:20] is no format code.
    #[error("header format {0} (word 0 bits 23:20), expected 0 none, 1 sc16 or 2 sc12")]
    Format(u8),
    /// Word 0 [15:0] is outside `HEADER ..= DATA_BUFFER`, or (`packets`)
    /// its transfer does not fit the endpoint's buffer.
    #[error("header length {0} (word 0 bits 15:0), expected {HEADER} to {DATA_BUFFER} bytes whose transfer fits the endpoint's buffer")]
    Length(u16),
    /// A packet whose wire size S(L) runs past the transfer (`packets`):
    /// its length L, S(L), the bytes the transfer holds from its header on.
    #[error("header length {length} (word 0 bits 15:0) needs {size} bytes, the transfer holds {have}")]
    Truncated { length: u16, size: usize, have: usize },
    /// Word 0 [27:26], reserved, is not zero: its value.
    #[error("reserved word 0 bits 27:26 = {0}, expected 0")]
    Reserved0(u8),
    /// Word 1 [31:20], reserved, is not zero: its value.
    #[error("reserved word 1 bits 31:20 = {0:#x}, expected 0")]
    Reserved1(u16),
    /// A command of more operations than one packet carries.
    #[error("{0} operations in one command, expected at most {MAX_OPS}")]
    TooManyOps(usize),
    /// Bytes that are not whole groups of the format (3 bytes per value
    /// pair in sc12, 2 per value in sc16).
    #[error("{bytes} bytes of {format} are not whole values, expected a multiple of {group}")]
    PartialValues { bytes: usize, format: Format, group: usize },
    /// A data packet's header without a format.
    #[error("a data packet's header has no format, expected sc12 or sc16")]
    NoFormat,
    /// A data packet's header without a channel.
    #[error("a data packet's header has no channel, expected one or two")]
    NoChannels,
    /// Values that are not whole sample times.
    #[error("{values} values are not whole sample times of {per_time} values (I/Q per channel)")]
    PartialTime { values: usize, per_time: usize },
    /// Values that do not fit one data buffer.
    #[error("a packet of {bytes} bytes, expected at most {DATA_BUFFER} (one data buffer)")]
    TooLong { bytes: usize },
    /// A value that is no 12-bit code: the first, and its index.
    #[error(transparent)]
    NotACode(#[from] OutOfRange),
    /// An event record whose channel byte is no channel mask (bits above 1).
    #[error("event record channel byte {0:#04x}, expected a channel mask (0 to 3)")]
    EventChannels(u8),
}

impl Header {
    /// The 16 bytes: words 0 and 1 by [`field`], reserved bits zero, the
    /// time in words 2-3; little-endian.
    pub fn encode(&self) -> [u8; HEADER] {
        let w0 = field::LENGTH.put(u32::from(self.length.0))
            | field::KIND.put(self.kind as u32)
            | field::FORMAT.put(self.format.map_or(0, |f| f as u32))
            | field::CHANNELS.put(u32::from(self.channels.0))
            | field::VERSION.put(u32::from(HEADER_VERSION));
        let w1 = field::SEQUENCE.put(u32::from(self.sequence)) | field::FLAGS.put(u32::from(self.flags.0));
        let mut b = [0; HEADER];
        b[0..4].copy_from_slice(&w0.to_le_bytes());
        b[4..8].copy_from_slice(&w1.to_le_bytes());
        b[8..16].copy_from_slice(&self.time.to_le_bytes());
        b
    }

    /// The header in the first 16 bytes of `b`. Errors, in this order: too
    /// short, version, type, format, length, word 0's reserved bits, word
    /// 1's reserved bits.
    // each field is read through its mask, no wider than the type it
    // becomes: the casts are exact
    #[allow(clippy::cast_possible_truncation)]
    pub fn decode(b: &[u8]) -> Result<Header, Error> {
        let Some(b) = b.first_chunk::<HEADER>() else {
            return Err(Error::Short(b.len()));
        };
        let word = |i: usize| u32::from_le_bytes([b[4 * i], b[4 * i + 1], b[4 * i + 2], b[4 * i + 3]]);
        let (w0, w1) = (word(0), word(1));
        let version = field::VERSION.get(w0) as u8;
        if version != HEADER_VERSION {
            return Err(Error::Version(version));
        }
        let code = field::KIND.get(w0) as u8;
        let kind = Kind::from_code(code).ok_or(Error::Kind(code))?;
        let format = match field::FORMAT.get(w0) as u8 {
            0 => None,
            code => Some(Format::from_code(code).ok_or(Error::Format(code))?),
        };
        let bytes = field::LENGTH.get(w0) as u16;
        let length = Length::new(bytes as usize).ok_or(Error::Length(bytes))?;
        let reserved = field::RESERVED0.get(w0);
        if reserved != 0 {
            return Err(Error::Reserved0(reserved as u8));
        }
        let reserved = field::RESERVED1.get(w1);
        if reserved != 0 {
            return Err(Error::Reserved1(reserved as u16));
        }
        Ok(Header {
            length,
            kind,
            format,
            // 2- and 4-bit fields: every value is a set
            channels: Channels(field::CHANNELS.get(w0) as u8),
            sequence: field::SEQUENCE.get(w1) as u16,
            flags: Flags(field::FLAGS.get(w1) as u8),
            time: u64::from(word(2)) | u64::from(word(3)) << 32,
        })
    }
}

/// Bytes actually transferred for a packet of `length` meaningful bytes on
/// an endpoint with DMA buffer `buffer` (PROTOCOL.md section 1):
/// `buffer` if the packet fills it, else the length rounded up to 4 bytes,
/// plus 4 more if that is a multiple of 1024 (the FX3 sends no zero-length
/// packet, so such a transfer would not end).
pub fn transfer_size(length: usize, buffer: usize) -> usize {
    if length == buffer {
        return buffer;
    }
    let words = length.div_ceil(4) * 4;
    words + if words.is_multiple_of(1024) { 4 } else { 0 }
}

/// How one transfer from an endpoint with DMA buffer `buffer` frames.
///
/// PROTOCOL.md section 1: one FX3 buffer is one packet, sent as S(L)
/// bytes, so that it ends the host's transfer (a short USB packet, or the
/// buffer full). A transfer therefore starts with a header, and holds that
/// packet and nothing else. Its packets are walked from its start by their
/// headers' lengths (two would be framed, should a transfer ever hold two);
/// anything else in it is `bad`, from the end of the last whole packet on.
/// Nothing is carried to the next transfer: it starts a packet again,
/// which is how a reader finds its footing after a bad transfer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Framing {
    /// The whole packets, each S(L) bytes of its header's L, in order.
    pub packets: Vec<Range<usize>>,
    /// Why the rest of the transfer is no packet: a header that does not
    /// decode (`Short` for fewer than 16 bytes left), a length whose S(L)
    /// does not fit the buffer (`Length`), or a packet the transfer does
    /// not hold whole (`Truncated`).
    pub bad: Option<Error>,
}

/// The packets of one transfer (`Framing`). Pure, and bounded by the
/// transfer: every range lies inside it.
pub fn packets(transfer: &[u8], buffer: usize) -> Framing {
    let mut packets = Vec::new();
    let mut at = 0;
    while at < transfer.len() {
        let rest = &transfer[at..];
        let h = match Header::decode(rest) {
            Ok(h) => h,
            Err(e) => return Framing { packets, bad: Some(e) },
        };
        let size = transfer_size(h.length.get(), buffer);
        if size > buffer {
            // a length just below the buffer that rounds up to a multiple of
            // 1024 is padded by 4 and no longer fits the buffer: no packet
            // can have such a length
            return Framing { packets, bad: Some(Error::Length(h.length.0)) };
        }
        if size > rest.len() {
            return Framing { packets, bad: Some(Error::Truncated { length: h.length.0, size, have: rest.len() }) };
        }
        packets.push(at..at + size);
        at += size;
    }
    Framing { packets, bad: None }
}

/// Samples lost between two consecutive packets of one stream:
/// `time - (previous time + sample times in the previous packet)`.
// the difference of two times modulo 2^64, read as signed: a stream's
// times are far closer than 2^63 ticks
#[allow(clippy::cast_possible_wrap)]
pub fn lost(previous_time: u64, previous_times: usize, time: u64) -> i64 {
    time.wrapping_sub(previous_time.wrapping_add(previous_times as u64)) as i64
}

// -- samples ------------------------------------------------------------------

// The AD9361's sample codes (`sample::CODES`): what both formats carry
// (sc16 in its top 12 bits) and all `tx_packet` takes.
use crate::sample::{self, OutOfRange, StreamChannels};

/// The 12-bit two's-complement code in the low 12 bits of `x`, sign-extended.
// the 12-bit code moved to the top and back: the cast keeps the bits
#[allow(clippy::cast_possible_wrap)]
pub fn sext12(x: u16) -> i16 {
    ((x << 4) as i16) >> 4
}

/// sc12: value v occupies bits [12 v, 12 v + 12) of the little-endian
/// byte stream, low bit first; two values make three bytes. Whole pairs
/// while both sides last (`tx_packet` sizes them); every value in `sample::CODES`
/// (`tx_packet` checks: the mask would turn any other into another code).
// two's complement codes to 12-bit fields, a byte at a time: each cast
// keeps exactly the bits the masks and shifts leave
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn pack_sc12(values: &[i16], out: &mut [u8]) {
    for (pair, b) in values.as_chunks::<2>().0.iter().zip(out.as_chunks_mut::<3>().0) {
        let (a, c) = (pair[0] as u16 & 0xFFF, pair[1] as u16 & 0xFFF);
        b[0] = a as u8;
        b[1] = (a >> 8) as u8 | (c << 4) as u8;
        b[2] = (c >> 4) as u8;
    }
}

/// Inverse of `pack_sc12`; each 12-bit field is sign-extended. Whole
/// groups while both sides last (`unpack` sizes them).
fn unpack_sc12(bytes: &[u8], out: &mut [i16]) {
    for (b, pair) in bytes.as_chunks::<3>().0.iter().zip(out.as_chunks_mut::<2>().0) {
        pair[0] = sext12(u16::from(b[0]) | (u16::from(b[1]) & 0xF) << 8);
        pair[1] = sext12(u16::from(b[1]) >> 4 | u16::from(b[2]) << 4);
    }
}

/// sc16: each value the 16-bit word c << 4 (full scale 32768); every value
/// in `sample::CODES` (`tx_packet` checks: the shift would wrap any other).
fn pack_sc16(values: &[i16], out: &mut [u8]) {
    for (v, b) in values.iter().zip(out.as_chunks_mut::<2>().0) {
        b.copy_from_slice(&(v << 4).to_le_bytes());
    }
}

/// Inverse of `pack_sc16`: c = word >> 4 (arithmetic shift).
fn unpack_sc16(bytes: &[u8], out: &mut [i16]) {
    for (b, v) in bytes.as_chunks::<2>().0.iter().zip(out.iter_mut()) {
        *v = i16::from_le_bytes(*b) >> 4;
    }
}

/// The values in `bytes` of `format` (sc16 or sc12, sign-extended codes),
/// in `out`, which takes their number. Bytes that are not whole values are
/// an error, and `out` is then left empty.
pub fn unpack(format: Format, bytes: &[u8], out: &mut Vec<i16>) -> Result<(), Error> {
    out.clear();
    let group = match format {
        Format::Sc16 => 2,
        Format::Sc12 => 3,
    };
    if !bytes.len().is_multiple_of(group) {
        return Err(Error::PartialValues { bytes: bytes.len(), format, group });
    }
    // sc16: one value per 2 bytes; sc12: two per 3
    out.resize(bytes.len() / group * (group - 1), 0);
    match format {
        Format::Sc16 => unpack_sc16(bytes, out),
        Format::Sc12 => unpack_sc12(bytes, out),
    }
    Ok(())
}

/// A data packet in `out`: the header `h` (its length and kind are set
/// here: kind Tx) and the values of whole sample times (I0 Q0, or I0 Q0 I1
/// Q1 per time), packed in `h.format`, zero-padded to the transfer size,
/// which is returned. A header without a format or a channel, values that
/// are not whole sample times, are no 12-bit codes (`sample::CODES`) or do not fit
/// one buffer are errors.
pub fn tx_packet(mut h: Header, values: &[i16], out: &mut [u8; DATA_BUFFER]) -> Result<usize, Error> {
    let format = h.format.ok_or(Error::NoFormat)?;
    let per_time = 2 * h.channels.count();
    if per_time == 0 {
        return Err(Error::NoChannels);
    }
    if !values.len().is_multiple_of(per_time) {
        return Err(Error::PartialTime { values: values.len(), per_time });
    }
    sample::check(values)?;
    let length = HEADER + values.len() / 2 * format.bytes_per_time(1);
    h.length = Length::new(length).ok_or(Error::TooLong { bytes: length })?;
    h.kind = Kind::Tx;
    out[..HEADER].copy_from_slice(&h.encode());
    match format {
        Format::Sc16 => pack_sc16(values, &mut out[HEADER..length]),
        Format::Sc12 => pack_sc12(values, &mut out[HEADER..length]),
    }
    let size = transfer_size(length, DATA_BUFFER);
    out[length..size].fill(0);
    Ok(size)
}

// -- commands, results, events --------------------------------------------------

/// The SPI operation's device (its `arg`, PROTOCOL.md 4).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SpiDevice {
    /// The AD9361: 24-bit frames, the last 8 bits read back.
    Ad9361 = 0,
    /// The ADF4001 reference PLL: shifted out, nothing read (0).
    Adf4001 = 1,
}

impl SpiDevice {
    pub fn from_code(code: u8) -> Option<SpiDevice> {
        match code {
            0 => Some(SpiDevice::Ad9361),
            1 => Some(SpiDevice::Adf4001),
            _ => None,
        }
    }
}

/// A 24-bit SPI frame: the SPI operation shifts out bits 23:0, MSB first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Spi24(u32);

impl Spi24 {
    pub const MAX: Spi24 = Spi24((1 << 24) - 1);

    /// `word` if it fits 24 bits (no silent truncation).
    pub const fn new(word: u32) -> Option<Spi24> {
        if word <= Self::MAX.0 { Some(Spi24(word)) } else { None }
    }

    pub const fn get(self) -> u32 {
        self.0
    }
}

/// One control operation (PROTOCOL.md 4). Every field is its wire field's
/// type: an FPGA register is one of the map's (`regs::FpgaReg`), a frame
/// fits 24 bits, a device is one the image drives, a POLL's limit is its
/// 8-bit argument.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    /// Register `addr` := `data`.
    Write { addr: FpgaReg, data: u32 },
    /// Value of register `addr`.
    Read { addr: FpgaReg },
    /// Shift `word` out to `device`, MSB first; result: 8 bits read back.
    Spi { device: SpiDevice, word: Spi24 },
    /// Wait `us` microseconds.
    Wait { us: Micros },
    /// Repeat the last Read or Spi the FPGA executed (in this packet or an
    /// earlier one) until `(result[15:0] & mask) == value`, for at most `ms`
    /// milliseconds (0: one try).
    Poll { mask: u16, value: u16, ms: PollMs },
}

impl Op {
    /// The operation's 8 bytes: word 0 = opcode << 24 | arg << 16 | addr,
    /// word 1 = data, little-endian.
    pub fn encode(&self) -> [u8; 8] {
        let (opcode, arg, addr, data): (u32, u32, u32, u32) = match *self {
            Op::Write { addr, data } => (1, 0, u32::from(addr.addr()), data),
            Op::Read { addr } => (2, 0, u32::from(addr.addr()), 0),
            Op::Spi { device, word } => (3, device as u32, 0, word.get()),
            Op::Wait { us } => (4, 0, 0, us.0),
            Op::Poll { mask, value, ms } => (5, u32::from(ms.0), 0, u32::from(mask) << 16 | u32::from(value)),
        };
        let a = opcode << 24 | arg << 16 | addr;
        let mut b = [0; 8];
        b[0..4].copy_from_slice(&a.to_le_bytes());
        b[4..8].copy_from_slice(&data.to_le_bytes());
        b
    }

    /// The operation of 8 bytes, None for anything `encode` does not
    /// write: an unknown opcode, an unmapped register, an unknown device, a
    /// frame above 24 bits, or a field the opcode does not use set.
    // the fields of the two words, by shift: each no wider than its type
    #[allow(clippy::cast_possible_truncation)]
    pub fn decode(b: &[u8; 8]) -> Option<Op> {
        let a = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        let data = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
        let (opcode, arg, addr) = ((a >> 24) as u8, (a >> 16) as u8, a as u16);
        match (opcode, arg, addr) {
            (1, 0, _) => Some(Op::Write { addr: FpgaReg::mapped(addr)?, data }),
            (2, 0, _) if data == 0 => Some(Op::Read { addr: FpgaReg::mapped(addr)? }),
            (3, _, 0) => Some(Op::Spi { device: SpiDevice::from_code(arg)?, word: Spi24::new(data)? }),
            (4, 0, 0) => Some(Op::Wait { us: Micros(data) }),
            (5, ms, 0) => Some(Op::Poll { mask: (data >> 16) as u16, value: data as u16, ms: PollMs(ms) }),
            _ => None,
        }
    }
}

/// A command packet, padded to its transfer size.
pub fn command(sequence: u16, ops: &[Op]) -> Result<Vec<u8>, Error> {
    if ops.len() > MAX_OPS {
        return Err(Error::TooManyOps(ops.len()));
    }
    let length = HEADER + 8 * ops.len();
    let header = Header {
        length: Length::new(length).ok_or(Error::TooManyOps(ops.len()))?,
        kind: Kind::Command,
        format: None,
        channels: Channels::NONE,
        sequence,
        flags: Flags::empty(),
        time: 0,
    };
    let mut p = Vec::with_capacity(transfer_size(length, CONTROL_BUFFER));
    p.extend_from_slice(&header.encode());
    for op in ops {
        p.extend_from_slice(&op.encode());
    }
    p.resize(transfer_size(length, CONTROL_BUFFER), 0);
    Ok(p)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    Ok,
    Timeout,
    UnknownOp,
    Other(u8),
}

impl Status {
    /// Status 0 only. Status 1 is a legitimate result of a POLL (the value
    /// never matched within the time limit), which `usb::Ctrl::exec` exposes
    /// to the caller; only `read` and `write`, whose operations have no
    /// timeout result, turn any non-zero status into an error.
    pub fn is_ok(self) -> bool {
        matches!(self, Status::Ok)
    }
}

impl std::fmt::Display for Status {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Status::Ok => f.write_str("ok"),
            Status::Timeout => f.write_str("timeout (poll)"),
            Status::UnknownOp => f.write_str("unknown opcode/argument"),
            Status::Other(code) => write!(f, "unknown status {code}"),
        }
    }
}

/// One operation's result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply {
    pub opcode: u8,
    pub status: Status,
    pub addr: u16,
    pub data: u32,
}

/// The results in a result packet's payload.
// the fields of a result word, by shift: each no wider than its type
#[allow(clippy::cast_possible_truncation)]
pub fn replies(payload: &[u8]) -> Vec<Reply> {
    payload
        .as_chunks::<8>()
        .0
        .iter()
        .map(|b| {
            let a = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
            Reply {
                opcode: (a >> 24) as u8,
                status: match (a >> 16) as u8 {
                    0 => Status::Ok,
                    1 => Status::Timeout,
                    3 => Status::UnknownOp,
                    s => Status::Other(s),
                },
                addr: a as u16,
                data: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            }
        })
        .collect()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EventCode {
    Overflow,
    Underflow,
    Late,
    SeqError,
    BurstAck,
    BadPacket,
    Other(u8),
}

/// PROTOCOL.md section 5's names: OVERFLOW, ..., BAD_PACKET; another code
/// as its number.
impl std::fmt::Display for EventCode {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            EventCode::Overflow => write!(f, "OVERFLOW"),
            EventCode::Underflow => write!(f, "UNDERFLOW"),
            EventCode::Late => write!(f, "LATE"),
            EventCode::SeqError => write!(f, "SEQ_ERROR"),
            EventCode::BurstAck => write!(f, "BURST_ACK"),
            EventCode::BadPacket => write!(f, "BAD_PACKET"),
            EventCode::Other(n) => write!(f, "code {n}"),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Event {
    pub code: EventCode,
    /// The record's channels (section 5: none in this build).
    pub mask: Channels,
    /// Samples dropped, bursts or packets, by code.
    pub count: u32,
    pub time: u64,
}

/// The events in an event packet's payload; a record whose channel byte is
/// no channel mask makes the packet an error (it is not what section 5
/// sends).
pub fn events(payload: &[u8]) -> Result<Vec<Event>, Error> {
    payload
        .as_chunks::<16>()
        .0
        .iter()
        .map(|b| Ok(Event {
            code: match b[0] {
                1 => EventCode::Overflow,
                2 => EventCode::Underflow,
                3 => EventCode::Late,
                4 => EventCode::SeqError,
                5 => EventCode::BurstAck,
                6 => EventCode::BadPacket,
                c => EventCode::Other(c),
            },
            mask: Channels::new(b[1]).ok_or(Error::EventChannels(b[1]))?,
            count: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            time: u64::from_le_bytes([b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]]),
        }))
        .collect()
}

#[cfg(test)]
// test signals and packets are made with plain casts: the lints above
// are for the code that reads and writes the format
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_possible_wrap, clippy::cast_lossless)]
mod tests {
    use super::*;
    use crate::regs;

    #[test]
    fn payload_holds_whole_sample_times() {
        assert_eq!(PAYLOAD, 16 * 3 * 11 * 31);
        for f in [Format::Sc16, Format::Sc12] {
            for ch in [1, 2] {
                assert_eq!(PAYLOAD % f.bytes_per_time(ch), 0, "{f:?} x {ch}");
            }
        }
        use crate::sample::StreamChannels::{Both, Ch0};
        assert_eq!(Format::Sc16.full_spp(Ch0), 4092);
        assert_eq!(Format::Sc16.full_spp(Both), 2046);
        assert_eq!(Format::Sc12.full_spp(Ch0), 5456);
        assert_eq!(Format::Sc12.full_spp(Both), 2728);
        assert_eq!(MAX_OPS, 126);
    }

    #[test]
    fn arbitrary_and_corrupted_bytes_never_panic() {
        // xorshift: a fixed stream, so a failure is reproducible
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut next = || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        // every length 0 ..= 64, arbitrary bytes: decode and scan must
        // return a verdict, never panic and never fail to terminate
        for len in 0..=64 {
            for _ in 0..50 {
                let b: Vec<u8> = (0..len).map(|_| next() as u8).collect();
                let _ = Header::decode(&b);
                let _ = packets(&b, 4096);
            }
        }
        // bit flips of a valid stream: the header's fields are all checked
        let valid = command(7, &[Op::Spi { device: SpiDevice::Ad9361, word: Spi24::new(0x80_37_00).unwrap() }, Op::Read { addr: regs::SCRATCH }]).unwrap();
        for i in 0..valid.len() * 8 {
            let mut b = valid.clone();
            b[i / 8] ^= 1 << (i % 8);
            let _ = Header::decode(&b);
            // whatever the bytes say, a packet list is inside the buffer
            let ranges = packets(&b, 4096).packets;
            assert!(ranges.iter().all(|r| r.end <= b.len() && r.start < r.end), "bit {i}: {ranges:?} of {}", b.len());
        }
    }

    #[test]
    fn header_round_trip_and_rejects() {
        let h = Header {
            length: Length::MAX,
            kind: Kind::Rx,
            format: Some(Format::Sc12),
            channels: Channels::BOTH,
            sequence: 0xBEEF,
            flags: Flags::HAS_TIME | Flags::OVERFLOW,
            time: 0x0123_4567_89AB_CDEF,
        };
        assert_eq!(Header::decode(&h.encode()), Ok(h));
        let mut b = h.encode();
        b[3] = 0x20 | (b[3] & 0x0F); // version 2
        assert_eq!(Header::decode(&b), Err(Error::Version(2)));
        let mut b = h.encode();
        b[2] = 0x07 | (b[2] & 0xF0); // kind 7
        assert_eq!(Header::decode(&b), Err(Error::Kind(7)));
        let mut b = h.encode();
        b[7] |= 0x80; // word 1 bit 31, reserved
        assert_eq!(Header::decode(&b), Err(Error::Reserved1(0x800)));
        let mut b = h.encode();
        b[6] |= 0x10; // word 1 bit 20: a fifth flag, reserved
        assert_eq!(Header::decode(&b), Err(Error::Reserved1(0x001)));
        let mut b = h.encode();
        b[3] |= 0x04; // word 0 bit 26: a third channel bit, reserved
        assert_eq!(Header::decode(&b), Err(Error::Reserved0(1)));
        assert_eq!(Header::decode(&b[..8]), Err(Error::Short(8)));
        let mut b = h.encode();
        b[2] = 0x30 | (b[2] & 0x0F); // format 3
        assert_eq!(Header::decode(&b), Err(Error::Format(3)));
        // format 0 is a packet without samples
        let none = Header { format: None, ..h };
        assert_eq!(Header::decode(&none.encode()), Ok(none));
        assert_eq!(none.encode()[2] >> 4, 0);
        // lengths below the header and above the data buffer
        for (length, ok) in [(0u16, false), (15, false), (16, true), (16_384, true), (16_385, false), (0xFFFF, false)] {
            let mut b = h.encode();
            b[0..2].copy_from_slice(&length.to_le_bytes());
            let r = Header::decode(&b);
            assert_eq!(r.is_ok(), ok, "{length}");
            assert_eq!(Length::new(length as usize).is_some(), ok, "{length}");
            if !ok {
                assert_eq!(r, Err(Error::Length(length)));
            }
        }
    }

    // -- header laws: exhaustive over the small fields --------------------------

    const KINDS: [Kind; 5] = [Kind::Rx, Kind::Tx, Kind::Command, Kind::Result, Kind::Event];
    const FORMATS: [Option<Format>; 3] = [None, Some(Format::Sc16), Some(Format::Sc12)];
    /// The boundaries, both sides of the 1024-byte transfer rule, and one
    /// with every bit of [13:0] set.
    const LENGTHS: [usize; 9] = [16, 17, 20, 1020, 1024, 1028, 0x3FFF, 16_383, 16_384];
    const SEQUENCES: [u16; 5] = [0, 1, 0x7FFF, 0x8000, 0xFFFF];
    const TIMES: [u64; 6] = [0, 1, 0xFFFF_FFFF, 1 << 32, 0x0123_4567_89AB_CDEF, u64::MAX];

    fn all_channels() -> impl Iterator<Item = Channels> {
        (0..=3).map(|b| Channels::new(b).unwrap())
    }

    fn all_flags() -> impl Iterator<Item = Flags> {
        (0..=0xF).map(|b| Flags::new(b).unwrap())
    }

    /// Every header built from the values above: every kind, format,
    /// channel set and flag set, with representative lengths, sequences
    /// and times.
    fn headers() -> impl Iterator<Item = Header> {
        LENGTHS.into_iter().flat_map(|l| {
            let length = Length::new(l).unwrap();
            KINDS.into_iter().flat_map(move |kind| {
                FORMATS.into_iter().flat_map(move |format| {
                    all_channels().flat_map(move |channels| {
                        all_flags().flat_map(move |flags| {
                            SEQUENCES.into_iter().flat_map(move |sequence| {
                                TIMES.into_iter().map(move |time| Header { length, kind, format, channels, sequence, flags, time })
                            })
                        })
                    })
                })
            })
        })
    }

    fn words(b: &[u8; HEADER]) -> [u32; 4] {
        std::array::from_fn(|i| u32::from_le_bytes([b[4 * i], b[4 * i + 1], b[4 * i + 2], b[4 * i + 3]]))
    }

    fn bytes(w: [u32; 4]) -> [u8; HEADER] {
        std::array::from_fn(|i| w[i / 4].to_le_bytes()[i % 4])
    }

    #[test]
    fn small_types_hold_exactly_the_wire_values() {
        assert_eq!((0..=255).filter_map(Channels::new).count(), 4);
        assert_eq!((0..=255).filter_map(Flags::new).count(), 16);
        assert_eq!((0..=0xFFFF).filter_map(Length::new).count(), DATA_BUFFER - HEADER + 1);
        assert_eq!([Channels::NONE, Channels::CH0, Channels::CH1, Channels::BOTH].map(Channels::bits), [0, 1, 2, 3]);
        assert_eq!([Channels::NONE, Channels::CH0, Channels::CH1, Channels::BOTH].map(Channels::count), [0, 1, 1, 2]);
        assert!(Channels::CH1.contains(1) && !Channels::CH1.contains(0) && !Channels::BOTH.contains(2));
        assert_eq!((0..4).map(Channels::first).collect::<Vec<_>>(),
                   [Some(Channels::NONE), Some(Channels::CH0), Some(Channels::BOTH), None]);
        let f = [Flags::HAS_TIME, Flags::START_OF_BURST, Flags::END_OF_BURST, Flags::OVERFLOW];
        assert_eq!(f.map(Flags::bits), [1, 2, 4, 8]);
        let all = f.into_iter().fold(Flags::empty(), |a, b| a | b);
        assert!(f.iter().all(|&x| all.contains(x)) && all.bits() == 0xF && Flags::empty().is_empty());
        // code tables: from_code inverts the discriminant, nothing else decodes
        for code in 0..=255u8 {
            assert_eq!(Kind::from_code(code).map(|k| k as u8), KINDS.iter().map(|&k| k as u8).find(|&k| k == code));
            assert_eq!(Format::from_code(code).map(|f| f as u8), (1..=2).find(|&f| f == code));
        }
    }

    /// decode(encode(h)) == Ok(h) for every header (the law the typed
    /// fields make true), and encode(decode(b)) == b.
    #[test]
    fn every_header_round_trips() {
        let mut n = 0;
        for h in headers() {
            let b = h.encode();
            assert_eq!(Header::decode(&b), Ok(h));
            assert_eq!(Header::decode(&b).unwrap().encode(), b);
            n += 1;
        }
        assert_eq!(n, LENGTHS.len() * 5 * 3 * 4 * 16 * SEQUENCES.len() * TIMES.len());
    }

    /// Words 0 and 1 built by hand from PROTOCOL.md 2's table, not from
    /// `field`: length [15:0], type [19:16], format [23:20], channels
    /// [25:24], [27:26] zero, version [31:28]; sequence [15:0], HAS_TIME 16,
    /// START_OF_BURST 17, END_OF_BURST 18, OVERFLOW 19, [31:20] zero; time
    /// words 2-3, low word first.
    #[test]
    fn encode_places_every_field_where_the_table_says() {
        let flag_bit = |f: Flags| {
            [(Flags::HAS_TIME, 16), (Flags::START_OF_BURST, 17), (Flags::END_OF_BURST, 18), (Flags::OVERFLOW, 19)]
                .into_iter()
                .filter(|&(x, _)| f.contains(x))
                .fold(0u32, |w, (_, bit)| w | 1 << bit)
        };
        for h in headers() {
            let format = match h.format { None => 0, Some(Format::Sc16) => 1, Some(Format::Sc12) => 2 };
            let kind = match h.kind { Kind::Rx => 0, Kind::Tx => 1, Kind::Command => 2, Kind::Result => 3, Kind::Event => 4 };
            let w0 = h.length.get() as u32 | kind << 16 | format << 20 | (h.channels.bits() as u32) << 24 | 1 << 28;
            let w1 = h.sequence as u32 | flag_bit(h.flags);
            let want = [w0, w1, h.time as u32, (h.time >> 32) as u32];
            assert_eq!(words(&h.encode()), want, "{h:?}");
        }
        // the field table: disjoint, and together exactly words 0 and 1
        for word in 0..2 {
            let fields: Vec<_> = field::ALL.iter().filter(|f| f.word == word).collect();
            assert_eq!(fields.iter().map(|f| f.mask()).fold(0u32, |a, m| { assert_eq!(a & m, 0); a | m }), u32::MAX);
        }
    }

    /// Any reserved bit set (word 0 [27:26], word 1 [31:20]), alone or with
    /// others, is an error naming the field, whatever the rest holds.
    #[test]
    fn every_reserved_bit_is_rejected() {
        let reject = |h: &Header, reserved: &mut dyn Iterator<Item = u32>| {
            let w = words(&h.encode());
            for r in reserved {
                let (r0, r1) = (r & 3, r >> 2);
                let b = bytes([w[0] | r0 << 26, w[1] | r1 << 20, w[2], w[3]]);
                let want = if r0 != 0 { Error::Reserved0(r0 as u8) } else { Error::Reserved1(r1 as u16) };
                assert_eq!(Header::decode(&b), Err(want), "{h:?} reserved {r0:#x} {r1:#x}");
            }
        };
        // each of the 14 bits alone, in a header of every kind, format,
        // channel set and flag set (and the lengths, sequences and times
        // the stride passes)
        for h in headers().step_by(7) {
            reject(&h, &mut (0..14).map(|k| 1 << k));
        }
        // every nonzero value of both fields together, in a few headers
        for h in headers().step_by(4051) {
            reject(&h, &mut (1..1 << 14));
        }
    }

    /// The top half of word 0 and of word 1, every value: decode accepts
    /// exactly the defined codes with zero reserved bits (by the table, not
    /// by `field`), and what it accepts encodes back to the same bytes.
    #[test]
    fn decode_accepts_exactly_the_defined_words() {
        for length in [16u32, 1024, 16_384] {
            for top in 0..=0xFFFFu32 {
                let w0 = top << 16 | length;
                let (kind, format, reserved, version) = (top & 0xF, top >> 4 & 0xF, top >> 10 & 3, top >> 12);
                let valid = kind <= 4 && format <= 2 && reserved == 0 && version == 1;
                let b = bytes([w0, 0x0001_0005, 7, 9]);
                let r = Header::decode(&b);
                assert_eq!(r.is_ok(), valid, "word 0 {w0:#010x}: {r:?}");
                if let Ok(h) = r {
                    assert_eq!(h.encode(), b);
                    assert_eq!(h.channels.bits() as u32, top >> 8 & 3);
                }
            }
        }
        let w0 = words(&command(0, &[]).unwrap()[..HEADER].try_into().unwrap())[0];
        for top in 0..=0xFFFFu32 {
            let b = bytes([w0, top << 16 | 0xABCD, 1, 2]);
            let r = Header::decode(&b);
            assert_eq!(r.is_ok(), top >> 4 == 0, "word 1 {:#010x}: {r:?}", top << 16);
            if let Ok(h) = r {
                assert_eq!((h.encode(), h.flags.bits() as u32, h.sequence), (b, top, 0xABCD));
            }
        }
    }

    #[test]
    fn operations_encode_as_section_4() {
        // word 0: opcode << 24 | arg << 16 | addr; word 1: data (little-endian)
        let words = |op: Op| {
            let b = op.encode();
            (u32::from_le_bytes(b[0..4].try_into().unwrap()), u32::from_le_bytes(b[4..8].try_into().unwrap()))
        };
        assert_eq!(words(Op::Write { addr: regs::RX_SOURCE, data: 0xDEAD_BEEF }), (0x0100_00F0, 0xDEAD_BEEF));
        assert_eq!(words(Op::Read { addr: regs::RX_CDC_LOST }), (0x0200_0086, 0));
        assert_eq!(words(Op::Spi { device: SpiDevice::Adf4001, word: Spi24::new(0x12_3456).unwrap() }), (0x0301_0000, 0x12_3456));
        assert_eq!(words(Op::Spi { device: SpiDevice::Ad9361, word: Spi24::MAX }), (0x0300_0000, 0xFF_FFFF));
        assert_eq!(words(Op::Wait { us: Micros(20_000) }), (0x0400_0000, 20_000));
        assert_eq!(words(Op::Poll { mask: 0x80, value: 0x40, ms: PollMs(255) }), (0x05FF_0000, 0x0080_0040));
    }

    /// A frame above 24 bits was truncated silently (`word &
    /// 0xFF_FFFF`) and any device 0 .. 255 was taken; neither can be
    /// written now, and the decoder refuses both.
    #[test]
    fn spi_frames_and_devices_are_what_the_wire_carries() {
        assert_eq!(Spi24::new(0xFF_FFFF), Some(Spi24::MAX));
        assert_eq!(Spi24::new(0x100_0000), None);
        assert_eq!(Spi24::new(0xFF12_3456), None);
        assert_eq!((SpiDevice::from_code(0), SpiDevice::from_code(1)), (Some(SpiDevice::Ad9361), Some(SpiDevice::Adf4001)));
        assert!((2..=u8::MAX).all(|c| SpiDevice::from_code(c).is_none()));
        let spi = |arg: u32, data: u32| {
            let mut b = [0; 8];
            b[0..4].copy_from_slice(&(3 << 24 | arg << 16).to_le_bytes());
            b[4..8].copy_from_slice(&data.to_le_bytes());
            Op::decode(&b)
        };
        assert_eq!(spi(1, 0xFF_FFFF), Some(Op::Spi { device: SpiDevice::Adf4001, word: Spi24::MAX }));
        assert_eq!(spi(1, 0x100_0000), None);
        assert_eq!(spi(2, 0), None);
    }

    /// Every operation decodes to itself (on the edges), and what encode never writes does not decode.
    #[test]
    fn operations_round_trip_and_nothing_else_decodes() {
        let mut ops = vec![
            Op::Spi { device: SpiDevice::Ad9361, word: Spi24::MAX },
            Op::Spi { device: SpiDevice::Adf4001, word: Spi24::new(0).unwrap() },
            Op::Wait { us: Micros(0) }, Op::Wait { us: Micros(u32::MAX) },
            Op::Poll { mask: 0xFFFF, value: 0, ms: PollMs(0) }, Op::Poll { mask: 0, value: 0xFFFF, ms: PollMs(255) },
        ];
        for (reg, _, _) in regs::MAP {
            ops.push(Op::Read { addr: reg });
            ops.push(Op::Write { addr: reg, data: u32::MAX });
        }
        for op in ops {
            assert_eq!(Op::decode(&op.encode()), Some(op), "{op:?}");
        }
        let raw = |a: u32, data: u32| {
            let mut b = [0; 8];
            b[0..4].copy_from_slice(&a.to_le_bytes());
            b[4..8].copy_from_slice(&data.to_le_bytes());
            Op::decode(&b)
        };
        assert_eq!(raw(0x0100_03FF, 0), None, "an unmapped register");
        assert_eq!(raw(0x0100_0100, 0), None, "an unmapped register whose low byte is id's");
        assert_eq!(raw(0x0600_0000, 0), None, "an unknown opcode");
        assert_eq!(raw(0x0201_0003, 0), None, "a read with an argument");
        assert_eq!(raw(0x0400_0001, 0), None, "a wait with an address");
    }

    #[test]
    fn events_decode_as_section_5() {
        // code, mask, 2 reserved bytes, count, time; codes 1 .. 6 and one unknown
        let mut payload = Vec::new();
        for (code, count) in [(1u8, 7u32), (2, 1), (3, 2), (4, 3), (5, 1), (6, 9), (9, 4)] {
            payload.extend_from_slice(&[code, 0b10, 0, 0]);
            payload.extend_from_slice(&count.to_le_bytes());
            payload.extend_from_slice(&(0x1_0000_0000u64 + code as u64).to_le_bytes());
        }
        let e = events(&payload).unwrap();
        let codes: Vec<EventCode> = e.iter().map(|e| e.code).collect();
        assert_eq!(codes, [EventCode::Overflow, EventCode::Underflow, EventCode::Late, EventCode::SeqError,
                           EventCode::BurstAck, EventCode::BadPacket, EventCode::Other(9)]);
        assert_eq!(e[0], Event { code: EventCode::Overflow, mask: Channels::CH1, count: 7, time: 0x1_0000_0001 });
        assert_eq!(e[5].count, 9);
        // a trailing partial record is not an event
        assert_eq!(events(&payload[..16 + 15]).unwrap().len(), 1);
        // a channel byte that is no mask was kept raw; it is an error
        payload[1] = 0x04;
        assert_eq!(events(&payload), Err(Error::EventChannels(0x04)));
    }

    #[test]
    fn transfer_size_never_a_short_multiple_of_1024() {
        for buffer in [DATA_BUFFER, CONTROL_BUFFER] {
            for length in HEADER..=buffer {
                let s = transfer_size(length, buffer);
                assert!(s >= length && s - length < 8 && s.is_multiple_of(4));
                assert!(s == buffer || !s.is_multiple_of(1024), "length {length}: {s}");
            }
        }
    }

    #[test]
    fn sc12_bit_layout() {
        // value 0 = 0x123 in bits 0..12, value 1 = 0x456 in bits 12..24
        let mut b = [0; 3];
        pack_sc12(&[0x123, 0x456], &mut b);
        assert_eq!(b, [0x23, 0x61, 0x45]);
    }

    #[test]
    fn sc12_round_trip_every_code() {
        let codes: Vec<i16> = (-2048..=2047).collect();
        for shift in [0, 1] {
            // every code in both positions of a pair
            let vals: Vec<i16> = codes.iter().flat_map(|&c| if shift == 0 { [c, -c.max(-2047)] } else { [7, c] }).collect();
            let mut bytes = vec![0; vals.len() / 2 * 3];
            pack_sc12(&vals, &mut bytes);
            let mut back = vec![0; vals.len()];
            unpack_sc12(&bytes, &mut back);
            assert_eq!(back, vals);
        }
    }

    #[test]
    fn sc16_round_trip_every_code() {
        let vals: Vec<i16> = (-2048..=2047).collect();
        let mut bytes = vec![0; 2 * vals.len()];
        pack_sc16(&vals, &mut bytes);
        assert_eq!(i16::from_le_bytes([bytes[0], bytes[1]]), -32768); // -2048 << 4: full scale
        let mut back = vec![0; vals.len()];
        unpack_sc16(&bytes, &mut back);
        assert_eq!(back, vals);
    }

    #[test]
    fn command_packets_fit_one_control_buffer() {
        let ops = vec![Op::Read { addr: regs::SCRATCH }; MAX_OPS];
        assert_eq!(command(1, &ops).unwrap().len(), CONTROL_BUFFER);
        assert_eq!(command(1, &[Op::Read { addr: regs::SCRATCH }; MAX_OPS + 1]), Err(Error::TooManyOps(MAX_OPS + 1)));
        let p = command(7, &[Op::Spi { device: SpiDevice::Ad9361, word: Spi24::new(0x80_37_00).unwrap() }]).unwrap();
        let h = Header::decode(&p).unwrap();
        assert_eq!((h.kind, h.sequence, h.length.get()), (Kind::Command, 7, 24));
        assert_eq!(&p[16..24], &[0x00, 0x00, 0x00, 0x03, 0x00, 0x37, 0x80, 0x00]);
    }

    #[test]
    fn status_mapping_is_protocol_section_4() {
        // one result per status code; 2 (reserved) is no status of its own
        let mut payload = Vec::new();
        for status in [0u8, 1, 2, 3, 7] {
            let a = 2u32 << 24 | (status as u32) << 16 | 3;
            payload.extend_from_slice(&a.to_le_bytes());
            payload.extend_from_slice(&0x11u32.to_le_bytes());
        }
        let r: Vec<Status> = replies(&payload).iter().map(|r| r.status).collect();
        assert_eq!(r, [Status::Ok, Status::Timeout, Status::Other(2), Status::UnknownOp, Status::Other(7)]);
        // only status 0 counts as ok; a POLL timeout is a legitimate non-ok reply
        assert!(r[0].is_ok() && r[1..].iter().all(|s| !s.is_ok()));
    }

    #[test]
    fn tx_packet_full_and_short() {
        let mut out = [0xAA; DATA_BUFFER];
        for (format, ch, times) in [(Format::Sc12, Channels::BOTH, 2728), (Format::Sc16, Channels::CH0, 4092),
                                    (Format::Sc16, Channels::BOTH, 128)] {
            let nv = 2 * ch.count() * times;
            let values: Vec<i16> = (0..nv).map(|i| ((i * 2654435761) >> 7) as i16 >> 4).collect();
            let h = Header { length: Length::MIN, kind: Kind::Rx, format: Some(format), channels: ch, sequence: 9,
                             flags: Flags::START_OF_BURST | Flags::HAS_TIME, time: 77 };
            let size = tx_packet(h, &values, &mut out).unwrap();
            let d = Header::decode(&out).unwrap();
            assert_eq!((d.kind, d.format, d.channels, d.sequence, d.time), (Kind::Tx, Some(format), ch, 9, 77));
            assert_eq!(size, transfer_size(d.length.get(), DATA_BUFFER));
            let mut back = Vec::new();
            let body = &out[HEADER..d.length.get()];
            unpack(format, body, &mut back).unwrap();
            assert_eq!(back, values);
            assert!(out[d.length.get()..size].iter().all(|&b| b == 0));
        }
    }

    fn header(length: usize, kind: Kind, sequence: u16) -> Header {
        Header {
            length: Length::new(length).unwrap(),
            kind,
            format: None,
            channels: Channels::NONE,
            sequence,
            flags: if kind == Kind::Event { Flags::HAS_TIME } else { Flags::empty() },
            time: 0,
        }
    }

    /// A packet padded to its wire size S(L).
    fn packet(length: usize, kind: Kind, sequence: u16) -> Vec<u8> {
        let size = transfer_size(length, CONTROL_BUFFER);
        let mut p = vec![0u8; size];
        p[..HEADER].copy_from_slice(&header(length, kind, sequence).encode());
        p
    }

    /// Awkward lengths for a control endpoint: full 1024-byte packets,
    /// header-only ones, lengths on both sides of 1024 (1021 ..= 1023 have
    /// no S(L) that fits: see below).
    const AWKWARD: [usize; 10] = [16usize, 20, 24, 1008, 1016, 1024, 16, 1024, 1008, 24];

    /// Each packet in its own transfer, as the firmware sends them: the
    /// transfer is exactly that packet.
    #[test]
    fn a_transfer_frames_as_its_one_packet() {
        for (i, &len) in AWKWARD.iter().enumerate() {
            let p = packet(len, if i % 2 == 0 { Kind::Result } else { Kind::Event }, i as u16);
            assert_eq!(packets(&p, CONTROL_BUFFER), Framing { packets: std::iter::once(0..p.len()).collect(), bad: None }, "{len}");
        }
        // an empty transfer holds nothing, and nothing wrong
        assert_eq!(packets(&[], CONTROL_BUFFER), Framing { packets: vec![], bad: None });
        // two packets in one transfer (not what the firmware sends): both, by length
        let (a, b) = (packet(24, Kind::Result, 1), packet(16, Kind::Event, 2));
        let both = [a.clone(), b.clone()].concat();
        assert_eq!(packets(&both, CONTROL_BUFFER).packets, vec![0..a.len(), a.len()..a.len() + b.len()]);
    }

    /// A transfer that is not whole packets: the whole ones before the
    /// fault, and the fault; nothing is kept for the next transfer.
    #[test]
    fn a_transfer_cut_short_or_with_a_bad_header_is_bad_from_there() {
        let p = packet(1008, Kind::Result, 7);
        // cut: inside the header, after it, one word short
        for cut in [8, 15, 16, 100, p.len() - 4] {
            let f = packets(&p[..cut], CONTROL_BUFFER);
            assert!(f.packets.is_empty(), "{cut}");
            let want = if cut < HEADER { Error::Short(cut) } else { Error::Truncated { length: 1008, size: p.len(), have: cut } };
            assert_eq!(f.bad, Some(want), "{cut}");
        }
        // a whole packet, then the start of another
        let q = packet(24, Kind::Event, 8);
        let f = packets(&[q.clone(), p[..20].to_vec()].concat(), CONTROL_BUFFER);
        assert_eq!(f.packets, std::iter::once(0..q.len()).collect::<Vec<_>>());
        assert!(matches!(f.bad, Some(Error::Truncated { .. })));
        // a header that does not decode
        let mut v2 = p.clone();
        v2[3] = 0x20 | v2[3] & 0x0F;
        assert_eq!(packets(&v2, CONTROL_BUFFER), Framing { packets: vec![], bad: Some(Error::Version(2)) });
    }

    #[test]
    fn a_length_that_cannot_fit_the_control_buffer_is_bad() {
        // L = 1021 rounds to 1024 and the rule adds 4, so S(L) = 1028 > 1024.
        let mut buf = vec![0u8; 1028];
        buf[..HEADER].copy_from_slice(&header(1021, Kind::Result, 1).encode());
        assert_eq!(packets(&buf, CONTROL_BUFFER).bad, Some(Error::Length(1021)));
        // Negative control: the largest valid non-full length is 1016.
        let mut ok = vec![0u8; 1016];
        ok[..HEADER].copy_from_slice(&header(1016, Kind::Result, 1).encode());
        assert_eq!(packets(&ok, CONTROL_BUFFER).packets.len(), 1);
    }

    /// The law over random corruption: a sequence of packets of random
    /// lengths, each its own transfer, some transfers corrupted (a bit
    /// flipped anywhere, cut at a random point, split in two transfers,
    /// merged with the next, replaced by random bytes). Framing each
    /// transfer alone: every range lies inside its transfer and is S(L) of
    /// its header's L; every untouched transfer gives exactly its packet;
    /// a merged one gives both; a cut, split or random one gives no packet
    /// that is not whole and valid. Corruption never reaches another
    /// transfer, because nothing is carried across.
    #[test]
    fn framing_is_per_transfer_whatever_the_corruption() {
        let mut seed = 0x9E37_79B9_7F4A_7C15u64;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        for buffer in [CONTROL_BUFFER, DATA_BUFFER] {
            for _ in 0..300 {
                let n = 1 + (next() % 12) as usize;
                let lengths: Vec<usize> = (0..n).map(|_| loop {
                    let l = HEADER + (next() as usize % (buffer - HEADER + 1));
                    if transfer_size(l, buffer) <= buffer { break l }
                }).collect();
                let originals: Vec<Vec<u8>> = lengths.iter().enumerate().map(|(i, &l)| {
                    let mut p = vec![0u8; transfer_size(l, buffer)];
                    p[..HEADER].copy_from_slice(&header(l, Kind::Event, i as u16).encode());
                    // a payload that is no header: a version nibble of 0 in every word
                    for (k, b) in p[HEADER..l].iter_mut().enumerate() { *b = if k % 4 == 3 { 0x0F } else { next() as u8 } }
                    p
                }).collect();
                // the transfers, each with what it should give
                let mut transfers: Vec<(Vec<u8>, Vec<usize>, bool)> = Vec::new(); // bytes, packets it holds whole, touched
                let mut i = 0;
                while i < n {
                    let p = &originals[i];
                    match next() % 8 {
                        0 => {
                            let mut b = p.clone();
                            let bit = next() as usize % (b.len() * 8);
                            b[bit / 8] ^= 1 << (bit % 8);
                            transfers.push((b, vec![], true));
                        }
                        1 => {
                            let cut = next() as usize % p.len();
                            transfers.push((p[..cut].to_vec(), vec![], true));
                        }
                        2 if p.len() > 4 => {
                            let cut = 4 * (1 + next() as usize % (p.len() / 4 - 1).max(1));
                            transfers.push((p[..cut.min(p.len() - 4)].to_vec(), vec![], true));
                            transfers.push((p[cut.min(p.len() - 4)..].to_vec(), vec![], true));
                        }
                        3 if i + 1 < n => {
                            transfers.push(([p.clone(), originals[i + 1].clone()].concat(), vec![i, i + 1], false));
                            i += 1;
                        }
                        4 => transfers.push(((0..p.len()).map(|_| next() as u8).collect(), vec![], true)),
                        _ => transfers.push((p.clone(), vec![i], false)),
                    }
                    i += 1;
                }
                for (t, whole, touched) in &transfers {
                    let f = packets(t, buffer);
                    for r in &f.packets {
                        assert!(r.start < r.end && r.end <= t.len(), "{r:?} of {}", t.len());
                        let h = Header::decode(&t[r.clone()]).unwrap();
                        assert_eq!(r.len(), transfer_size(h.length.get(), buffer));
                    }
                    if !touched {
                        let want: Vec<Vec<u8>> = whole.iter().map(|&k| originals[k].clone()).collect();
                        let got: Vec<Vec<u8>> = f.packets.iter().map(|r| t[r.clone()].to_vec()).collect();
                        assert_eq!((got, f.bad), (want, None));
                    }
                }
            }
        }
    }

    #[test]
    fn lost_samples_from_time_gap() {
        assert_eq!(lost(1000, 2728, 3728), 0);
        assert_eq!(lost(1000, 2728, 3728 + 2728 * 3), 8184);
    }

    /// Every i16 a caller can pass, both formats: a 12-bit code
    /// (-2048 ..= 2047) packs and comes back as itself, anything else is
    /// an error, never a different code on the wire (3000 went out as
    /// -1096). The value sits in either half of an sc12 pair.
    #[test]
    fn every_i16_is_packed_exactly_or_refused() {
        let mut out = [0; DATA_BUFFER];
        let mut back = Vec::new();
        let mut bad = Vec::new();
        for format in [Format::Sc12, Format::Sc16] {
            let h = Header { length: Length::MIN, kind: Kind::Tx, format: Some(format), channels: Channels::CH0,
                             sequence: 0, flags: Flags::empty(), time: 0 };
            for v in i16::MIN..=i16::MAX {
                let code = (-2048..=2047).contains(&v);
                for values in [[v, -1], [1, v]] {
                    match tx_packet(h, &values, &mut out) {
                        Ok(_) if code => {
                            let d = Header::decode(&out).unwrap();
                            unpack(format, &out[HEADER..d.length.get()], &mut back).unwrap();
                            if back != values {
                                bad.push(format!("{format} {values:?} came back {back:?}"));
                            }
                        }
                        Err(_) if !code => {}
                        r => bad.push(format!("{format} {values:?}: {r:?}")),
                    }
                }
            }
        }
        assert!(bad.is_empty(), "{} of {} cases, the first: {:?}", bad.len(), 4 * 65536, &bad[..bad.len().min(4)]);
    }

    /// Caller input that cannot make a packet or values is an error that
    /// says what was wrong, never a panic.
    #[test]
    fn bad_input_is_an_error_not_a_panic() {
        let mut out = [0; DATA_BUFFER];
        let h = Header { length: Length::MIN, kind: Kind::Tx, format: Some(Format::Sc12), channels: Channels::BOTH,
                         sequence: 0, flags: Flags::empty(), time: 0 };
        assert_eq!(tx_packet(Header { format: None, ..h }, &[0; 4], &mut out), Err(Error::NoFormat));
        assert_eq!(tx_packet(Header { channels: Channels::NONE, ..h }, &[0; 4], &mut out), Err(Error::NoChannels));
        assert_eq!(tx_packet(h, &[0; 6], &mut out), Err(Error::PartialTime { values: 6, per_time: 4 }));
        let e = tx_packet(h, &[0, 0, 3000, 0], &mut out).unwrap_err();
        assert_eq!(e, Error::NotACode(OutOfRange { index: 2, value: 3000 }));
        assert_eq!(e.to_string(), "value 3000 at index 2 is no 12-bit code, expected -2048 to 2047");
        let e = tx_packet(h, &[0; 4 * 2729], &mut out).unwrap_err();
        assert_eq!(e, Error::TooLong { bytes: HEADER + 2729 * 6 });
        assert!(e.to_string().contains("expected at most 16384"), "{e}");
        let mut v = vec![1, 2, 3];
        let e = unpack(Format::Sc12, &[0; 4], &mut v).unwrap_err();
        assert_eq!(e.to_string(), "4 bytes of sc12 are not whole values, expected a multiple of 3");
        assert!(v.is_empty());
        assert!(unpack(Format::Sc16, &[0; 3], &mut v).is_err());
        assert!(command(0, &[Op::Read { addr: regs::ID }; MAX_OPS + 1]).is_err());
        // negative control: whole input packs and unpacks
        assert!(tx_packet(h, &[0; 8], &mut out).is_ok());
        unpack(Format::Sc12, &[0; 6], &mut v).unwrap();
        assert_eq!(v, [0; 4]);
    }

    // -- the operation codec over generated operations ---------------------

    use proptest::prelude::*;

    fn any_op() -> impl Strategy<Value = Op> {
        let mapped: Vec<FpgaReg> = (0..=u16::MAX).filter_map(FpgaReg::mapped).collect();
        let reg = proptest::sample::select(mapped);
        prop_oneof![
            (reg.clone(), any::<u32>()).prop_map(|(addr, data)| Op::Write { addr, data }),
            reg.prop_map(|addr| Op::Read { addr }),
            (prop_oneof![Just(SpiDevice::Ad9361), Just(SpiDevice::Adf4001)], 0..=Spi24::MAX.get())
                .prop_map(|(device, w)| Op::Spi { device, word: Spi24::new(w).unwrap() }),
            any::<u32>().prop_map(|us| Op::Wait { us: Micros(us) }),
            (any::<u16>(), any::<u16>(), any::<u8>()).prop_map(|(mask, value, ms)| Op::Poll { mask, value, ms: PollMs(ms) }),
        ]
    }

    /// Eight bytes, often of a known opcode with the fields it does not
    /// use clear, so that many decode.
    fn any_bytes() -> impl Strategy<Value = [u8; 8]> {
        (any::<[u8; 8]>(), 0..7u8, any::<bool>()).prop_map(|(mut b, opcode, plain)| {
            b[3] = opcode;
            if plain { b[2] = 0 }
            b
        })
    }

    proptest! {
        #![proptest_config(crate::laws(2048))]

        /// Every operation decodes from its encoding to itself.
        #[test]
        fn an_operation_decodes_from_its_encoding(op in any_op()) {
            prop_assert_eq!(Op::decode(&op.encode()), Some(op));
        }

        /// What decodes encodes to the same bytes: no two encodings of one
        /// operation, nothing dropped by the decoder.
        #[test]
        fn what_decodes_encodes_to_the_same_bytes(b in any_bytes()) {
            if let Some(op) = Op::decode(&b) {
                prop_assert_eq!(op.encode(), b);
            }
        }
    }

    /// The codec's edges: the widest SPI frame, one over it, and the last
    /// mapped register.
    #[test]
    fn the_operation_codec_at_its_edges() {
        let last = (0..=u16::MAX).rev().find_map(FpgaReg::mapped).unwrap();
        for op in [Op::Spi { device: SpiDevice::Ad9361, word: Spi24::MAX }, Op::Read { addr: last }, Op::Write { addr: last, data: u32::MAX }] {
            assert_eq!(Op::decode(&op.encode()), Some(op));
        }
        let mut over = Op::Spi { device: SpiDevice::Ad9361, word: Spi24::MAX }.encode();
        over[7] = 1; // bit 24 of the frame
        assert_eq!(Op::decode(&over), None);
    }

}
