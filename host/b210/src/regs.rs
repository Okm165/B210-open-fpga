// SPDX-License-Identifier: GPL-3.0-or-later

//! Register addresses (docs/PROTOCOL.md section 6, fpga/rtl/regs.v).
//!
//! The register map and the values of its registers: pure, a word to a
//! value and back; reading them is `board`'s. The map is complete, not
//! just the part the commands drive: SCRATCH is
//! for `b210 read/write` sanity checks, and the timed-start registers
//! (time_set_lo/hi, time_ctrl, rx_at_lo/hi) are implemented by the image
//! but no command sets them - a stream starts when START is written. They
//! are here so the map matches the RTL and PROTOCOL.md; none is a hint that
//! the CLI has a timed mode.

/// An FPGA register: one of `MAP`'s addresses, the only ones the image
/// decodes (an address not in it reads 0 and takes no write). The
/// constructor is private: a register is a constant below or
/// `FpgaReg::mapped`, so an operation never names an address the image
/// ignores.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct FpgaReg(u16);

impl FpgaReg {
    /// The register at `addr`, if the map has one there.
    pub fn mapped(addr: u16) -> Option<FpgaReg> {
        MAP.iter().find(|(r, _, _)| r.0 == addr).map(|(r, _, _)| *r)
    }

    /// Its address (PROTOCOL.md 6).
    pub const fn addr(self) -> u16 {
        self.0
    }

    /// Its name and access, as `MAP` lists them.
    pub fn row(self) -> (&'static str, Access) {
        MAP.iter().find(|(r, _, _)| *r == self).map(|(_, n, x)| (*n, *x)).expect("every FpgaReg is in MAP")
    }
}

impl std::fmt::LowerHex for FpgaReg {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        std::fmt::LowerHex::fmt(&self.0, f)
    }
}

pub const ID: FpgaReg = FpgaReg(0x000);
pub const VERSION: FpgaReg = FpgaReg(0x001);
pub const BUILD: FpgaReg = FpgaReg(0x002);
pub const SCRATCH: FpgaReg = FpgaReg(0x003);
pub const STATUS: FpgaReg = FpgaReg(0x004);
/// Sample strobes counted in the last 1 ms of the bus clock: the sample
/// rate in kS/s.
pub const SAMPLE_RATE: FpgaReg = FpgaReg(0x005);
pub const TIME_LO: FpgaReg = FpgaReg(0x010);
pub const TIME_HI: FpgaReg = FpgaReg(0x011);
pub const TIME_SET_LO: FpgaReg = FpgaReg(0x012);
pub const TIME_SET_HI: FpgaReg = FpgaReg(0x013);
pub const TIME_CTRL: FpgaReg = FpgaReg(0x014);
pub const RX_CTRL: FpgaReg = FpgaReg(0x020);
pub const RX_COUNT: FpgaReg = FpgaReg(0x021);
pub const RX_AT_LO: FpgaReg = FpgaReg(0x022);
pub const RX_AT_HI: FpgaReg = FpgaReg(0x023);
pub const RX_SPP: FpgaReg = FpgaReg(0x024);
/// Radio control: bit 0 drives the AD9361 RESETB pin, 0 = held in reset
/// (the value after the FPGA loads), 1 = released.
pub const RADIO: FpgaReg = FpgaReg(0x030);
/// The front end's band-select switches (`bands`). Not in FPGA images up
/// to build 8, which ignore a write to it and read 0.
pub const BANDS: FpgaReg = FpgaReg(0x031);
/// The event counters of codes 1 .. 6 (PROTOCOL.md 5), 0x080 .. 0x085:
/// code k at index k - 1.
pub const EVENTS: [FpgaReg; 6] = [FpgaReg(0x080), FpgaReg(0x081), FpgaReg(0x082), FpgaReg(0x083), FpgaReg(0x084), FpgaReg(0x085)];
/// Sample times lost crossing from the sample clock to the bus clock (a
/// design error if ever nonzero); also counted in event 1, OVERFLOW.
pub const RX_CDC_LOST: FpgaReg = FpgaReg(0x086);
pub const CMD_DROPPED: FpgaReg = FpgaReg(0x087);
/// Words (4 bytes) in the rx ring now, and the most since the last clear
/// (write any value). Depth 2^17 words = 512 KiB.
pub const RX_USED: FpgaReg = FpgaReg(0x088);
pub const RX_HWM: FpgaReg = FpgaReg(0x089);
/// The same for the tx ring, depth 2^16 words = 256 KiB.
pub const TX_USED: FpgaReg = FpgaReg(0x08A);
pub const TX_HWM: FpgaReg = FpgaReg(0x08B);
pub const RX_RING_WORDS: u32 = 1 << 17;
pub const TX_RING_WORDS: u32 = 1 << 16;
pub const RX_SOURCE: FpgaReg = FpgaReg(0x0F0);

/// Whether the host may read and write a register (PROTOCOL.md 6,
/// Access: r, rw; time_ctrl's "w / r" is both).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    Read,
    ReadWrite,
}

/// The register map, one row per address the image decodes, as
/// PROTOCOL.md section 6 lists them (tests/protocol_tables.rs holds the
/// two equal). The one table: an address not in it reads 0 and takes no
/// write on the image, so `b210 read/write` refuse it.
pub const MAP: [(FpgaReg, &str, Access); 31] = {
    use Access::{Read as R, ReadWrite as RW};
    [
        (ID, "id", R), (VERSION, "version", R), (BUILD, "build", R), (SCRATCH, "scratch", RW),
        (STATUS, "status", R), (SAMPLE_RATE, "sample_rate", R),
        (TIME_LO, "time_lo", R), (TIME_HI, "time_hi", R), (TIME_SET_LO, "time_set_lo", RW),
        (TIME_SET_HI, "time_set_hi", RW), (TIME_CTRL, "time_ctrl", RW),
        (RX_CTRL, "rx_ctrl", RW), (RX_COUNT, "rx_count", RW), (RX_AT_LO, "rx_at_lo", RW), (RX_AT_HI, "rx_at_hi", RW),
        (RX_SPP, "rx_spp", RW), (RADIO, "radio", RW), (BANDS, "bands", RW),
        (EVENTS[0], "events 1", R), (EVENTS[1], "events 2", R), (EVENTS[2], "events 3", R),
        (EVENTS[3], "events 4", R), (EVENTS[4], "events 5", R), (EVENTS[5], "events 6", R),
        (RX_CDC_LOST, "rx_cdc_lost", R), (CMD_DROPPED, "cmd_dropped", R), (RX_USED, "rx_used", R),
        (RX_HWM, "rx_hwm", RW), (TX_USED, "tx_used", R), (TX_HWM, "tx_hwm", RW), (RX_SOURCE, "rx_source", RW),
    ]
};

/// The row of `MAP` at `addr`: its register, name and access.
pub fn register(addr: u16) -> Option<(FpgaReg, &'static str, Access)> {
    FpgaReg::mapped(addr).map(|r| (r, r.row().0, r.row().1))
}

/// `id`: "B210".
use crate::sample::StreamChannels;
use crate::units::MeasuredKsps;

pub const ID_VALUE: u32 = 0x4232_3130;

/// The protocol version this host speaks, and the only one `Board::open`
/// accepts: register `VERSION` (0x001) [31:16] (PROTOCOL.md 6, protocol.vh
/// `PROTOCOL_VERSION`). 2: rx_ctrl bit 2 (a refused start) and its
/// refusal rules. Not the packet header's version (`proto::HEADER_VERSION`).
pub const PROTOCOL_VERSION: u16 = 2;

/// rx_ctrl bits.
pub mod rx {
    pub const START: u32 = 1 << 0;
    pub const STOP: u32 = 1 << 1;
    pub const TIMED: u32 = 1 << 3;
    /// Read: a stream runs.
    pub const RUNNING: u32 = 1 << 0;
    /// Read: the last start was refused (its configuration invalid:
    /// PROTOCOL.md 6, rx_ctrl); cleared by a start that runs.
    pub const REFUSED: u32 = 1 << 2;

    /// Why rx_framer refuses a start of this configuration word (`config`)
    /// with the data port in 2R2T (`two_r2t`) or 1R1T, as PROTOCOL.md 6's
    /// rx_ctrl row states the rules (rx_framer.v cfg_ok); None: it takes
    /// it.
    pub fn refusal(config: u32, two_r2t: bool) -> Option<&'static str> {
        let (format, channels) = (config >> 4 & 0xF, config >> 8 & 0x3);
        if format != 1 && format != 2 {
            Some("format: not 1 (sc16) or 2 (sc12)")
        } else if channels == 0 {
            Some("channels: none")
        } else if format == 1 && channels == 3 && !two_r2t {
            Some("rate: sc16 with both channels in 1R1T is 2 words per sample time at up to 61.44 MS/s, \
                  over the FPGA's 100 M words/s; use 2R2T or sc12")
        } else {
            None
        }
    }
}

/// What a stream start writes to rx_ctrl besides `rx::START`: the
/// configuration word, format [7:4] (its wire code, 1 sc16, 2 sc12) and
/// channels [9:8], built only from a format and a stream's channels, so
/// "no format" and "no channel" cannot be written (`rx::refusal` judges
/// every word; these are the ones the host writes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RxCtrl {
    pub format: crate::proto::Format,
    pub channels: StreamChannels,
}

impl RxCtrl {
    pub fn config(self) -> u32 {
        (self.format as u32) << 4 | (self.channels.wire().bits() as u32) << 8
    }
}

#[cfg(test)]
mod refusal_tests {
    use super::rx;

    /// rx::refusal is PROTOCOL.md's rx_ctrl row, exhaustively: every
    /// format code, channel mask and port; with the causes named.
    #[test]
    fn the_refusal_rules_are_the_protocols() {
        let doc = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../docs/PROTOCOL.md")).unwrap();
        assert!(doc.contains("[2] = the last start was refused"), "PROTOCOL.md's rx_ctrl row");
        assert!(doc.contains("A start with format not 1 or 2, or channels 0, or sc16 with both channels in 1R1T"));
        for format in 0..16u32 {
            for channels in 0..4u32 {
                for two in [false, true] {
                    let ok = (format == 1 || format == 2) && channels != 0 && !(format == 1 && channels == 3 && !two);
                    let r = rx::refusal(format << 4 | channels << 8, two);
                    assert_eq!(r.is_none(), ok, "format {format} channels {channels} 2R2T {two}");
                    if let Some(cause) = r {
                        let want = if format != 1 && format != 2 { "format" } else if channels == 0 { "channels" } else { "rate" };
                        assert!(cause.starts_with(want), "{cause}");
                    }
                }
            }
        }
    }

    /// The words the host writes (`RxCtrl`): every format and stream's
    /// channels, at their bits; the only one refused is the one
    /// PROTOCOL.md refuses, sc16 with both channels in 1R1T.
    #[test]
    fn the_host_writes_only_formats_and_streams_channels() {
        use super::RxCtrl;
        use crate::proto::Format::{Sc12, Sc16};
        use crate::sample::StreamChannels::{Both, Ch0};
        let w = |format, channels| RxCtrl { format, channels }.config();
        assert_eq!([w(Sc16, Ch0), w(Sc16, Both), w(Sc12, Ch0), w(Sc12, Both)], [0x110, 0x310, 0x120, 0x320]);
        for f in [Sc16, Sc12] {
            for c in [Ch0, Both] {
                for two in [false, true] {
                    assert_eq!(rx::refusal(w(f, c), two).is_some(), f == Sc16 && c == Both && !two, "{f:?} {c:?} 2R2T {two}");
                }
            }
        }
    }
}

/// `BANDS` bits, and the bits for a band. The band is the AD9361's port
/// (`Ad9361::rx_band`, `tx_band`), decided once from the LO reached: the
/// switches never choose a band of their own (UHD b200_impl.cpp
/// update_bandsel has the same edges, ad9361 RX_PORT_*_FROM).
pub mod bands {
    use crate::ad9361::{RxBand, TxBand};

    pub const RX_A: u32 = 1 << 0;
    pub const RX_B: u32 = 1 << 1;
    pub const RX_C: u32 = 1 << 2;
    pub const TX_A: u32 = 1 << 3;
    pub const TX_B: u32 = 1 << 4;
    pub const RX: u32 = RX_A | RX_B | RX_C;
    pub const TX: u32 = TX_A | TX_B;

    /// The rx bits for the rx band.
    pub fn rx(band: RxBand) -> u32 {
        match band {
            RxBand::A => RX_A,
            RxBand::B => RX_B,
            RxBand::C => RX_C,
        }
    }

    /// The tx bits for the tx band.
    pub fn tx(band: TxBand) -> u32 {
        match band {
            TxBand::A => TX_A,
            TxBand::B => TX_B,
        }
    }
}

/// The pattern source (`RxSource::Pattern`).
pub mod rx_source {
    /// The pattern value k (I0, Q0, I1, Q1) of sample time t, as a 12-bit
    /// two's-complement code: I0 = t, Q0 = !t, I1 = 7 t, Q1 = 13 t + 5,
    /// each modulo 2^12 (fpga/rtl/sample_domain.v).
    pub fn pattern(t: u64, k: usize) -> i16 {
        let v = match k {
            0 => t,
            1 => !t,
            2 => t.wrapping_mul(7),
            _ => t.wrapping_mul(13).wrapping_add(5),
        } as u16;
        crate::proto::sext12(v)
    }
}

// -- values of registers ------------------------------------------------------------
//
// Pure: a register's word to a value and back. Reading and waiting are
// `board`'s (its `Registers`, `sample_rate`, `settled_rate`, `wait_until`).

/// The AD9361 data port's mode: one channel per direction on every DATA_CLK
/// period (1R1T), or two alternating (2R2T). `RADIO` bit 1; the AD9361's own
/// port needs no write (0x010 = 0xC8 serves both, UG-570 p. 104).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PortMode {
    OneROneT,
    TwoRTwoT,
}

impl PortMode {
    /// The mode whose port carries two channels of a direction (`two`) or one.
    pub fn for_channels(two: bool) -> PortMode {
        if two { PortMode::TwoRTwoT } else { PortMode::OneROneT }
    }

    /// The channels a stream of this mode carries: both in 2R2T, channel 0
    /// in 1R1T.
    pub fn channels(self) -> StreamChannels {
        match self {
            PortMode::OneROneT => StreamChannels::Ch0,
            PortMode::TwoRTwoT => StreamChannels::Both,
        }
    }

    /// As PROTOCOL.md and the errors name it.
    pub fn name(self) -> &'static str {
        match self {
            PortMode::OneROneT => "1R1T",
            PortMode::TwoRTwoT => "2R2T",
        }
    }
}

/// `RADIO` (0x030): bit 0 drives the AD9361's RESETB pin (false: held in
/// reset, the value after the FPGA loads), bit 1 the data port's mode. The
/// mode may change only while no stream runs (PROTOCOL.md 6).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct RadioReg {
    pub resetb: bool,
    pub port: PortMode,
}

impl RadioReg {
    /// The chip held in reset: 0.
    pub const HELD: RadioReg = RadioReg { resetb: false, port: PortMode::OneROneT };
    /// Out of reset with the port in 2R2T: what every release from reset writes.
    pub const RUN: RadioReg = RadioReg { resetb: true, port: PortMode::TwoRTwoT };

    pub fn encode(self) -> u32 {
        self.resetb as u32 | ((self.port == PortMode::TwoRTwoT) as u32) << 1
    }

    /// The register's word; bits above 1 are not the radio's (regs.v reads 0).
    pub fn decode(word: u32) -> RadioReg {
        RadioReg { resetb: word & 1 != 0, port: PortMode::for_channels(word & 2 != 0) }
    }
}

/// `STATUS` (0x004), bit by bit (regs.v: {28'd0, sample_ready, delay_ready,
/// sample_running, locked}).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Status(pub u32);

impl Status {
    /// Bit 0: the bus clock's PLL is locked.
    pub fn locked(self) -> bool {
        self.0 & 1 != 0
    }

    /// Bit 1: the sample clock (the AD9361's DATA_CLK) runs.
    pub fn sample_running(self) -> bool {
        self.0 & 2 != 0
    }

    /// Bit 2: the data-port input delays are calibrated.
    pub fn delay_ready(self) -> bool {
        self.0 & 4 != 0
    }

    /// Bit 3: the sample path is out of reset: streams can run.
    pub fn sample_ready(self) -> bool {
        self.0 & 8 != 0
    }
}

/// `BANDS` (0x031): one band-select switch per direction. The band is the
/// AD9361's port (`Ad9361::rx_band`, `tx_band`), decided once from the LO
/// reached: the switches never choose a band of their own.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Bands {
    pub rx: crate::ad9361::RxBand,
    pub tx: crate::ad9361::TxBand,
}

impl Bands {
    pub fn encode(self) -> u32 {
        bands::rx(self.rx) | bands::tx(self.tx)
    }

    /// The register's word; None unless exactly one switch per direction
    /// is on (what `encode` writes).
    pub fn decode(word: u32) -> Option<Bands> {
        use crate::ad9361::{RxBand, TxBand};
        let rx = match word & bands::RX {
            bands::RX_A => RxBand::A,
            bands::RX_B => RxBand::B,
            bands::RX_C => RxBand::C,
            _ => return None,
        };
        let tx = match word & bands::TX {
            bands::TX_A => TxBand::A,
            bands::TX_B => TxBand::B,
            _ => return None,
        };
        Some(Bands { rx, tx })
    }
}

/// `RX_SOURCE` (0x0F0): what the rx stream carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RxSource {
    /// The AD9361's samples.
    Radio = 0,
    /// The FPGA's f(t) (`rx_source::pattern`).
    Pattern = 1,
    /// The FPGA's tx path, returned on rx.
    Loopback = 2,
}

impl RxSource {
    pub const ALL: [RxSource; 3] = [RxSource::Radio, RxSource::Pattern, RxSource::Loopback];

    pub fn encode(self) -> u32 {
        self as u32
    }
}

impl std::fmt::Display for RxSource {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.write_str(match self {
            RxSource::Radio => "radio",
            RxSource::Pattern => "pattern",
            RxSource::Loopback => "loopback",
        })
    }
}

impl std::str::FromStr for RxSource {
    type Err = String;

    fn from_str(s: &str) -> std::result::Result<RxSource, String> {
        RxSource::ALL.into_iter().find(|r| r.to_string() == s).ok_or_else(|| format!("{s:?}: expected radio, pattern or loopback"))
    }
}

/// The event counters (codes 1 .. 6, PROTOCOL.md 5: `EVENTS`) and
/// rx_cdc_lost, by name. Each runs mod 2^32: `since` is the rise between
/// two readings.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Counters {
    pub overflow: u32,
    pub underflow: u32,
    pub late: u32,
    pub seq_error: u32,
    pub burst_ack: u32,
    pub bad_packet: u32,
    pub rx_cdc_lost: u32,
}

impl Counters {
    /// The registers, in `from_words` order.
    pub const REGS: [FpgaReg; 7] = [EVENTS[0], EVENTS[1], EVENTS[2], EVENTS[3], EVENTS[4], EVENTS[5], RX_CDC_LOST];
    /// Their names: PROTOCOL.md 5's codes, then the register's.
    pub const NAMES: [&str; 7] = ["OVERFLOW", "UNDERFLOW", "LATE", "SEQ_ERROR", "BURST_ACK", "BAD_PACKET", "rx_cdc_lost"];

    /// From the words of `REGS`, in order.
    pub fn from_words(w: [u32; 7]) -> Counters {
        let [overflow, underflow, late, seq_error, burst_ack, bad_packet, rx_cdc_lost] = w;
        Counters { overflow, underflow, late, seq_error, burst_ack, bad_packet, rx_cdc_lost }
    }

    /// In `REGS` order.
    pub fn words(self) -> [u32; 7] {
        [self.overflow, self.underflow, self.late, self.seq_error, self.burst_ack, self.bad_packet, self.rx_cdc_lost]
    }

    /// The rise from `earlier` to this reading, each counter mod 2^32.
    pub fn since(self, earlier: Counters) -> Counters {
        let (a, b) = (self.words(), earlier.words());
        Counters::from_words(std::array::from_fn(|i| a[i].wrapping_sub(b[i])))
    }

    /// (name, value) in `REGS` order.
    pub fn named(self) -> impl Iterator<Item = (&'static str, u32)> {
        Self::NAMES.into_iter().zip(self.words())
    }
}

/// One reading of the board's health, every register in one command
/// packet (`HEALTH_REGS`), so they describe the same moment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Health {
    pub status: Status,
    pub rx_running: bool,
    pub sample_ksps: MeasuredKsps,
    pub counters: Counters,
    pub cmd_dropped: u32,
    pub rx_used: u32,
    pub rx_hwm: u32,
    pub tx_used: u32,
    pub tx_hwm: u32,
    pub time: u64,
}

/// `Health`'s registers, in `Health::decode`'s order.
pub const HEALTH_REGS: [FpgaReg; 17] = [
    STATUS, RX_CTRL, SAMPLE_RATE, EVENTS[0], EVENTS[1], EVENTS[2], EVENTS[3], EVENTS[4], EVENTS[5], RX_CDC_LOST,
    CMD_DROPPED, RX_USED, RX_HWM, TX_USED, TX_HWM, TIME_LO, TIME_HI,
];

impl Health {
    /// From the words of `HEALTH_REGS`, in order.
    pub fn decode(r: [u32; 17]) -> Health {
        Health {
            status: Status(r[0]),
            rx_running: r[1] & rx::RUNNING != 0,
            sample_ksps: MeasuredKsps(r[2]),
            counters: Counters::from_words(std::array::from_fn(|i| r[3 + i])),
            cmd_dropped: r[10],
            rx_used: r[11],
            rx_hwm: r[12],
            tx_used: r[13],
            tx_hwm: r[14],
            time: time(r[15], r[16]),
        }
    }
}

/// The time from `TIME_LO` and `TIME_HI` read in that order (reading
/// time_lo latches time_hi).
pub fn time(lo: u32, hi: u32) -> u64 {
    lo as u64 | (hi as u64) << 32
}

/// The median of readings of the rate register: one 1 ms window is off by
/// one when its edges fall between strobes (measured: 61441 for 61.44 MS/s)
/// and far off while the AD9361 relocks; the median of several is exact for
/// a rate of whole kS/s.
pub fn median<const N: usize>(mut v: [MeasuredKsps; N]) -> MeasuredKsps {
    v.sort_unstable();
    v[N / 2]
}

/// Whether a measured rate is the configured `want` (Hz): within 2 counts
/// (1 kS/s each, the window's edges) and 100 ppm (the two crystals).
/// `board::settled_rate` waits for it (the settle predicate alone).
pub fn rate_agrees(got: MeasuredKsps, want: f64) -> bool {
    (got.0 as f64 * 1e3 - want).abs() <= 2e3 + 1e-4 * want
}

#[cfg(test)]
mod tests {
    use super::rx_source::pattern;

    #[test]
    fn band_bits_are_one_switch_per_band() {
        use super::bands::*;
        use crate::ad9361::{RxBand, TxBand};
        // PROTOCOL.md 6 row 0x031: rx A/B/C bits 0..2, tx A/B bits 3..4
        assert_eq!([RxBand::A, RxBand::B, RxBand::C].map(rx), [1, 2, 4]);
        assert_eq!([TxBand::A, TxBand::B].map(tx), [8, 16]);
        // one switch per direction, and the directions apart
        assert_eq!(RX & TX, 0);
        assert_eq!((RX_A | RX_B | RX_C | TX_A | TX_B).count_ones(), 5);
    }

    #[test]
    fn the_rate_is_the_median_window() {
        use super::median;
        use crate::units::MeasuredKsps as K;
        // one window off by one, one in a relock: neither moves the rate
        assert_eq!(median([61440, 61441, 61440, 114_689, 61440, 61439, 61440].map(K)), K(61440));
        // negative control: a single window is what the register says
        assert_eq!(median([K(61441)]), K(61441));
    }

    /// The settle predicate, at its edges: 2 counts plus 100 ppm.
    #[test]
    fn a_rate_agrees_within_two_counts_and_100_ppm() {
        use super::rate_agrees;
        use crate::units::MeasuredKsps as K;
        // 30.72 MS/s: 2e3 + 3072 = 5072 Hz either side, so 5 counts agree, 6 do not
        assert!(rate_agrees(K(30_720), 30.72e6));
        assert!(rate_agrees(K(30_725), 30.72e6) && rate_agrees(K(30_715), 30.72e6));
        assert!(!rate_agrees(K(30_726), 30.72e6) && !rate_agrees(K(30_714), 30.72e6));
        // 1 MS/s: 2e3 + 100 Hz: 2 counts agree, 3 do not
        assert!(rate_agrees(K(1_002), 1e6) && !rate_agrees(K(1_003), 1e6));
        // the relock reading (measured) and a stopped clock never do
        assert!(!rate_agrees(K(114_689), 61.44e6) && !rate_agrees(K(0), 61.44e6));
    }

    /// RADIO's bits by name (PROTOCOL.md 6 row 0x030; regs.v
    /// `resetb <= reg_wdata[0]; two <= reg_wdata[1]`).
    #[test]
    fn the_radio_register_is_resetb_and_the_port_mode() {
        use super::{PortMode, RadioReg};
        use crate::sample::StreamChannels;
        assert_eq!((RadioReg::HELD.encode(), RadioReg::RUN.encode()), (0, 3));
        assert_eq!(RadioReg { resetb: true, port: PortMode::OneROneT }.encode(), 1);
        assert_eq!(RadioReg { resetb: false, port: PortMode::TwoRTwoT }.encode(), 2);
        for w in 0..4 {
            assert_eq!(RadioReg::decode(w).encode(), w);
        }
        assert_eq!(RadioReg::decode(0xFFFF_FFFC), RadioReg::HELD, "bits above 1 are not the radio's");
        assert_eq!((PortMode::OneROneT.channels(), PortMode::TwoRTwoT.channels()), (StreamChannels::Ch0, StreamChannels::Both));
        let v = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../fpga/rtl/regs.v")).unwrap();
        assert!(v.contains("16'h030: begin resetb <= reg_wdata[0]; two <= reg_wdata[1]; end"));
    }

    /// STATUS's bits by name, as regs.v reads them.
    #[test]
    fn the_status_bits_are_regs_v_s() {
        use super::Status;
        let v = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../fpga/rtl/regs.v")).unwrap();
        assert!(v.contains("16'h004: reg_rdata <= {28'd0, sample_ready, delay_ready, sample_running, locked};"));
        let bits = |s: Status| [s.locked(), s.sample_running(), s.delay_ready(), s.sample_ready()];
        for k in 0..4 {
            let mut want = [false; 4];
            want[k] = true;
            assert_eq!(bits(Status(1 << k)), want, "bit {k}");
        }
        assert_eq!(bits(Status(0xFFFF_FFF0)), [false; 4]);
    }

    /// The rx sources are PROTOCOL.md 6's rx_source codes, by name.
    #[test]
    fn rx_sources_are_the_registers_codes() {
        use super::RxSource;
        assert_eq!(RxSource::ALL.map(RxSource::encode), [0, 1, 2]);
        assert_eq!(RxSource::ALL.map(|r| r.to_string()), ["radio", "pattern", "loopback"]);
        for r in RxSource::ALL {
            assert_eq!(r.to_string().parse::<RxSource>(), Ok(r));
        }
        assert!("tone".parse::<RxSource>().is_err());
        let v = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../fpga/rtl/regs.v")).unwrap();
        assert!(v.contains("rx_source <= reg_wdata[1:0]"));
    }

    /// The counters by name; a rise across the wrap is the rise.
    #[test]
    fn counters_rise_mod_2_32() {
        use super::{Counters, EVENTS, RX_CDC_LOST};
        let a = Counters::from_words([u32::MAX, 5, 0, 0, 7, 0, 1]);
        let b = Counters::from_words([1, 5, 0, 0, 8, 0, 1]);
        assert_eq!(b.since(a).words(), [2, 0, 0, 0, 1, 0, 0]);
        assert_eq!(b.since(a), Counters { overflow: 2, burst_ack: 1, ..Counters::default() });
        assert_eq!(b.since(b), Counters::default());
        assert_eq!(Counters::REGS[..6], EVENTS);
        assert_eq!(Counters::REGS[6], RX_CDC_LOST);
        assert_eq!(b.named().nth(4), Some(("BURST_ACK", 8)));
        assert_eq!(Counters::from_words(b.words()), b);
        // the link to PROTOCOL.md 5's event codes: counter k counts code k + 1
        for k in 0..6 {
            let mut record = [0u8; 16];
            record[0] = k as u8 + 1;
            let event = crate::proto::events(&record).unwrap()[0];
            assert_eq!(event.code.to_string(), Counters::NAMES[k], "code {}", k + 1);
        }
    }

    /// Health from its 17 registers, each at its place.
    #[test]
    fn health_decodes_each_register_at_its_place() {
        use super::{Health, Status, HEALTH_REGS, STATUS, RX_CTRL, TIME_HI, TIME_LO, CMD_DROPPED};
        use crate::units::MeasuredKsps;
        let h = Health::decode(std::array::from_fn(|i| 100 + i as u32));
        assert_eq!(h.status, Status(100));
        assert_eq!(h.sample_ksps, MeasuredKsps(102));
        assert_eq!(h.counters.words(), [103, 104, 105, 106, 107, 108, 109]);
        assert_eq!((h.cmd_dropped, h.rx_used, h.rx_hwm, h.tx_used, h.tx_hwm), (110, 111, 112, 113, 114));
        assert_eq!(h.time, 115 | 116 << 32);
        assert_eq!((HEALTH_REGS[0], HEALTH_REGS[1], HEALTH_REGS[10], HEALTH_REGS[15], HEALTH_REGS[16]),
                   (STATUS, RX_CTRL, CMD_DROPPED, TIME_LO, TIME_HI));
        // rx_ctrl bit 0 is RUNNING (TFo-run: it was tested with START, the same bit)
        assert!(Health::decode(std::array::from_fn(|i| if i == 1 { 1 } else { 0 })).rx_running);
        assert!(!Health::decode(std::array::from_fn(|i| if i == 1 { 0b110 } else { 0 })).rx_running);
    }

    /// The register map is pure, a word to a value and back: no
    /// sleeping, no clock, no bus (reading is `board`'s). And the stream
    /// knows the port mode from here, not from the device.
    #[test]
    fn the_register_map_is_pure() {
        let code = |file: &str| {
            let s = std::fs::read_to_string(format!("{}/src/{file}", env!("CARGO_MANIFEST_DIR"))).unwrap();
            s[..s.find("#[cfg(test)]\nmod tests").unwrap_or(s.len())].to_string()
        };
        let regs = code("regs.rs");
        for io in ["thread::sleep", "Instant", "Duration", "crate::usb", "crate::board", "crate::device"] {
            assert!(!regs.contains(io), "regs.rs names {io}");
        }
        assert!(!code("stream.rs").contains("crate::device"), "stream.rs reaches into device");
    }

    #[test]
    fn bands_encode_one_switch_per_direction() {
        use super::Bands;
        use crate::ad9361::{RxBand, TxBand};
        assert_eq!(Bands { rx: RxBand::A, tx: TxBand::A }.encode(), 1 | 8);
        assert_eq!(Bands { rx: RxBand::C, tx: TxBand::B }.encode(), 4 | 16);
        for rx in [RxBand::A, RxBand::B, RxBand::C] {
            for tx in [TxBand::A, TxBand::B] {
                let b = Bands { rx, tx };
                assert_eq!(Bands::decode(b.encode()), Some(b));
            }
        }
        for word in [0, 1, 8, 1 | 2 | 8, 4 | 8 | 16, 0x1F] {
            assert_eq!(Bands::decode(word), None, "{word:#x}");
        }
    }

    #[test]
    fn pattern_is_sample_domain_s() {
        // computed independently (12-bit arithmetic, two's complement)
        assert_eq!([0, 1, 2, 3].map(|k| pattern(0x123, k)), [291, -292, 2037, -308]);
        assert_eq!([0, 1, 2, 3].map(|k| pattern((1 << 40) + 4095, k)), [-1, 0, -7, -8]);
    }

    // -- counter differences over generated readings ------------------------

    use super::Counters;
    use proptest::prelude::*;

    fn any_counters() -> impl Strategy<Value = Counters> {
        any::<[u32; 7]>().prop_map(Counters::from_words)
    }

    proptest! {
        #![proptest_config(crate::laws(1024))]

        /// Differences of the free-running counters (each wraps at 2^32)
        /// add up: nothing since itself, `a` since zero is `a`, and the rise
        /// from `a` to `c` is the rise to `b` plus the rise from `b` on.
        #[test]
        fn counter_differences_add_up(a in any_counters(), b in any_counters(), c in any_counters()) {
            prop_assert_eq!(a.since(a), Counters::default());
            prop_assert_eq!(a.since(Counters::default()), a);
            let (cb, ba) = (c.since(b).words(), b.since(a).words());
            prop_assert_eq!(c.since(a), Counters::from_words(std::array::from_fn(|i| cb[i].wrapping_add(ba[i]))));
        }
    }

    /// The edge: a counter that wrapped between two readings rose by the
    /// steps it took, not by minus most of 2^32.
    #[test]
    fn a_counter_that_wrapped_rose_by_its_steps() {
        let before = Counters::from_words([u32::MAX; 7]);
        let after = Counters::from_words([1; 7]);
        assert_eq!(after.since(before), Counters::from_words([2; 7]));
    }

}
