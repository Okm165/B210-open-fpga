// SPDX-License-Identifier: GPL-3.0-or-later

//! Register addresses (docs/PROTOCOL.md section 6, fpga/rtl/regs.v).
//!
//! The map is complete, not just the part the commands drive: SCRATCH is
//! for `b210 read/write` sanity checks, and the timed-start registers
//! (time_set_lo/hi, time_ctrl, rx_at_lo/hi) are implemented by the image
//! but no command sets them - a stream starts when START is written. They
//! are here so the map matches the RTL and PROTOCOL.md; none is a hint that
//! the CLI has a timed mode.

/// An FPGA register: one of `MAP`'s addresses, the only ones the image
/// decodes (an address not in it reads 0 and takes no write). The
/// constructor is private: a register is a constant below or
/// `FpgaReg::mapped`, so an operation never names an address the image
/// ignores (h6-design.md 1.5).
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
    /// The configuration word: format [7:4] (its wire code, 1 sc16, 2
    /// sc12) and channels [9:8].
    pub fn config(format: crate::proto::Format, channels: crate::proto::Channels) -> u32 {
        (format as u32) << 4 | (channels.bits() as u32) << 8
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

/// rx_source: what the rx stream carries.
pub mod rx_source {
    pub const RADIO: u32 = 0;
    pub const PATTERN: u32 = 1;
    pub const LOOPBACK: u32 = 2;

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

// -- typed reads ------------------------------------------------------------------

use crate::usb::{Ctrl, Error, Result, Transport};

/// Register reads in one command packet each call: what the typed reads
/// below need. `usb::Ctrl` has them, and `board::Rx`, the stream side of a
/// board, which may read the FPGA's registers but writes only its own.
pub trait Registers {
    /// Registers in one command packet, so they describe the same moment.
    fn read_all(&mut self, addrs: &[FpgaReg]) -> Result<Vec<u32>>;

    fn read(&mut self, addr: FpgaReg) -> Result<u32> {
        Ok(self.read_all(&[addr])?[0])
    }
}

impl<T: Transport> Registers for Ctrl<T> {
    fn read_all(&mut self, addrs: &[FpgaReg]) -> Result<Vec<u32>> {
        Ctrl::read_all(self, addrs)
    }

    fn read(&mut self, addr: FpgaReg) -> Result<u32> {
        Ctrl::read(self, addr)
    }
}

/// The event counters by code 1 .. 6 (index code - 1), then rx_cdc_lost.
pub type Counters = [u32; 7];
/// The counters' addresses, in `Counters` order.
pub const COUNTER_ADDRS: [FpgaReg; 7] = [EVENTS[0], EVENTS[1], EVENTS[2], EVENTS[3], EVENTS[4], EVENTS[5], RX_CDC_LOST];
pub const COUNTER_NAMES: [&str; 7] = ["OVERFLOW", "UNDERFLOW", "LATE", "SEQ_ERROR", "BURST_ACK", "BAD_PACKET", "rx_cdc_lost"];

/// The time now (reading time_lo latches time_hi: both in one command).
pub fn now(ctrl: &mut impl Registers) -> Result<u64> {
    let r = ctrl.read_all(&[TIME_LO, TIME_HI])?;
    Ok(r[0] as u64 | (r[1] as u64) << 32)
}

/// Wait until the sample time has reached `tick`, the sample domain's
/// clock running at `rate`: what was scheduled before it has played. A
/// burst is handed over (`Tx::send` returns) while its last samples are
/// still in the FPGA's and the FX3's buffers; it is acknowledged (BURST_ACK)
/// only when they have played, and a reset of the sample path before that
/// (an AD9361 restart) cuts it off with none. So a burst's counts are read
/// after its end tick. Sleeps the time left, then reads again; an error if
/// the time stops or goes back (the sample clock stopped, or a reset set it
/// to 0), which no wait would end.
pub fn wait_until(ctrl: &mut impl Registers, tick: u64, rate: f64) -> Result<()> {
    const STALLS: usize = 3;
    let mut last = now(ctrl)?;
    let mut stalls = 0;
    while last < tick {
        let s = (tick - last) as f64 / rate;
        std::thread::sleep(std::time::Duration::from_secs_f64(if s.is_finite() { s.clamp(0.0, 0.1) } else { 0.1 }));
        let t = now(ctrl)?;
        stalls = if t <= last { stalls + 1 } else { 0 };
        if t < last || stalls >= STALLS {
            return Err(Error::TimeStopped { at: t, want: tick });
        }
        last = t;
    }
    Ok(())
}

pub fn counters(ctrl: &mut impl Registers) -> Result<Counters> {
    let r = ctrl.read_all(&COUNTER_ADDRS)?;
    Ok(std::array::from_fn(|i| r[i]))
}

/// Windows `sample_rate` reads.
const RATE_WINDOWS: usize = 7;

/// The sample rate the sample domain sees, from the bus side's count of
/// strobes per 1 ms window (0x005, kS/s): the median of `RATE_WINDOWS`
/// windows read 1.1 ms apart. One window is off by one when its edges fall
/// between strobes (measured: 61441 for 61.44 MS/s, a 16 ppm wrong rate in
/// a capture's metadata) and far off while the AD9361 relocks
/// (`settled_rate`); the median is exact for a rate of whole kS/s. A stopped
/// sample clock is an error: the AD9361 must be running before any stream.
pub fn sample_rate(ctrl: &mut impl Registers) -> Result<f64> {
    let mut ksps = [0u32; RATE_WINDOWS];
    for (i, k) in ksps.iter_mut().enumerate() {
        if i > 0 {
            std::thread::sleep(std::time::Duration::from_micros(1100));
        }
        *k = ctrl.read(SAMPLE_RATE)?;
    }
    match median(ksps) {
        0 => Err(Error::NoSampleClock),
        k => Ok(k as f64 * 1e3),
    }
}

fn median<const N: usize>(mut v: [u32; N]) -> u32 {
    v.sort_unstable();
    v[N / 2]
}

/// `sample_rate` once it agrees with the configured `want`, Hz: for a stream
/// right after an apply. The register counts one 1 ms window, and one that the
/// AD9361's relocking falls into reads wrong (measured: 114.689 and 49.152
/// MS/s just after a 61.44 MS/s apply), or 0 while the sample path restarts.
/// Agreement is within 2 counts (1 kS/s each) and 100 ppm for the two
/// crystals; 100 readings, 2 ms apart, bound it. A clock that reads 0 for
/// the whole bound is no clock (`Error::NoSampleClock`); any other rate, a
/// wrong one (`Error::Rate`).
pub fn settled_rate(ctrl: &mut impl Registers, want: f64) -> Result<f64> {
    let mut got = 0.0;
    for _ in 0..100 {
        got = match sample_rate(ctrl) {
            Ok(rate) => rate,
            // not yet running: unsettled, like a wrong window
            Err(Error::NoSampleClock) => 0.0,
            Err(e) => return Err(e),
        };
        if (got - want).abs() <= 2e3 + 1e-4 * want {
            return Ok(got);
        }
        std::thread::sleep(std::time::Duration::from_millis(2));
    }
    Err(if got == 0.0 { Error::NoSampleClock } else { Error::Rate { got, want } })
}

/// One reading of the board's health, every register in one command
/// packet, so they describe the same moment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Health {
    pub status: u32,
    pub rx_running: bool,
    pub sample_ksps: u32,
    /// Event codes 1 .. 6, rx_cdc_lost, cmd_dropped.
    pub counts: [u32; 8],
    pub rx_used: u32,
    pub rx_hwm: u32,
    pub tx_used: u32,
    pub tx_hwm: u32,
    pub time: u64,
}

pub fn health(ctrl: &mut impl Registers) -> Result<Health> {
    let r = ctrl.read_all(&[
        STATUS, RX_CTRL, SAMPLE_RATE, EVENTS[0], EVENTS[1], EVENTS[2], EVENTS[3], EVENTS[4], EVENTS[5], RX_CDC_LOST,
        CMD_DROPPED, RX_USED, RX_HWM, TX_USED, TX_HWM, TIME_LO, TIME_HI,
    ])?;
    Ok(Health {
        status: r[0],
        rx_running: r[1] & rx::START != 0,
        sample_ksps: r[2],
        counts: std::array::from_fn(|i| r[3 + i]),
        rx_used: r[11],
        rx_hwm: r[12],
        tx_used: r[13],
        tx_hwm: r[14],
        time: r[15] as u64 | (r[16] as u64) << 32,
    })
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
        // one window off by one, one in a relock: neither moves the rate
        assert_eq!(median([61440, 61441, 61440, 114_689, 61440, 61439, 61440]), 61440);
        // negative control: a single window is what the register says
        assert_eq!(median([61441]), 61441);
    }

    #[test]
    fn pattern_is_sample_domain_s() {
        // computed independently (12-bit arithmetic, two's complement)
        assert_eq!([0, 1, 2, 3].map(|k| pattern(0x123, k)), [291, -292, 2037, -308]);
        assert_eq!([0, 1, 2, 3].map(|k| pattern((1 << 40) + 4095, k)), [-1, 0, -7, -8]);
    }
}
