// SPDX-License-Identifier: GPL-3.0-or-later
//
// Copyright 2014 Ettus Research
// Copyright 2018 Ettus Research, a National Instruments Company
//
// Derived from UHD's ad9361_driver (ad9361_device.cpp, ad9361_device.h,
// ad9361_client.h), UHD 3.15
// (.tools/src/uhd/host/lib/usrp/common/ad9361_driver/), with the B210's
// client settings from b200_impl.cpp and the SPI word of ad9361_ctrl.cpp.
// Rewritten for the B210 alone; the SPI sequence is UHD's, write for write,
// except the documented changes (module doc, "Changes from UHD").
// tests/ad9361_golden.rs compares it with traces of UHD's own C++ (a
// translation check: where UHD 3.15 is wrong, ours differs on purpose).

//! AD9361 configuration: bring-up, rate, LO frequencies, gains, analog
//! bandwidths, calibrations and the digital test modes, for the B210.
//!
//! The driver knows nothing about USB: it talks to the chip through a [`Bus`]
//! whose operations are those of docs/PROTOCOL.md section 4 (SPI, WAIT,
//! POLL). Writes, waits and polls are queued; the queue runs when the driver
//! needs a value read back to decide what to write next, and at the end of
//! every public call. Calibrations wait in POLL operations on the FPGA, not
//! in host round trips.
//!
//! The driver holds no bus: [`Ad9361`] is the chip's state (the register
//! shadows, the LOs, the requests) and [`Ad9361::on`] a [`Session`] that
//! borrows a bus for a call or a few, so whatever fails, the caller still
//! holds its bus.
//!
//! # Units
//!
//! Frequencies, rates and bandwidths in Hz (f64), gains in dB, waits in us,
//! poll limits in ms. "bandwidth" is the RF (two-sided) bandwidth UHD takes;
//! the analog filters are set from the baseband (one-sided) bandwidth
//! bbbw = bandwidth / 2.
//!
//! # Clocks and rate
//!
//! The chip's baseband PLL (BBPLL) runs from the 40 MHz reference:
//!
//!   f_bbpll = 40 MHz x (N_int + N_frac / 2 088 960),  the nearest words,
//!   715 MHz <= f_bbpll <= 1430 MHz,  f_adc = f_bbpll / 2^k,  k = 1 .. 6.
//!
//! The receive chain decimates the ADC clock by D_rx = (1, 2 or 3) x (1 or 2)
//! x (1 or 2) x (FIR 2 or 4) (stages HB3/DEC3, HB2, HB1, FIR; register 0x003),
//! chosen by rate band, so f_adc = rate x D_rx. The DAC runs at f_adc, or
//! f_adc / 2 above 320 MHz, where the transmit interpolation D_tx is D_rx / 2
//! (register 0x002); both directions run the same rate. The rate set is the
//! one the PLL reaches: f_adc / D_rx (returned by `set_rate`). The bands keep
//! every clock within ADI's limits (no-OS ad9361.h, MIN_BBPLL_FREQ ..
//! MAX_TX_HB1): BBPLL 715 .. 1430 MHz, ADC 25 .. 640 MHz, DAC <= 320 MHz, rx
//! half-band outputs HB3 <= 640, HB2 <= 320, HB1 <= 245.76 MHz, tx half-band
//! inputs HB3 <= 320, HB2 <= 320, HB1 <= 160 MHz (test
//! rate_bands_keep_adis_clock_limits). ADI's Linux driver (ad9361_regs.h)
//! has a stricter table (rx HB3 out <= 320, HB2 <= 245.76, HB1 <= 122.88
//! MHz): the band above 58 MS/s breaks it on purpose, HB3 bypassed and HB2
//! fed 491.52 MHz, UHD's choice for a ~20 dB lower noise floor (UHD
//! 412a7053cc, issue 1542). Every rate in [MIN_RATE, 61.44 MHz]
//! has a k (the [715, 1430] MHz windows of successive k meet).
//!
//! # LO frequencies
//!
//! Each RF synthesizer runs from REFCLK x 2 = 80 MHz:
//!
//!   f_lo = 80 MHz x (N_int + N_frac / 8 388 593) / 2^(k + 1),  the nearest words,
//!   6 GHz <= f_vco <= 12 GHz,  k = 0 .. 6,
//!
//! so f_lo in [46.875 MHz, 6 GHz]; the B210 takes [70 MHz, 6 GHz].
//!
//! # Analog filters (UG-570 "baseband filters")
//!
//! With bbbw clamped to rate / 2 and to each filter's range:
//! rx baseband LPF corner 1.4 bbbw, rx TIA 2.5 bbbw, tx baseband LPF 1.6 bbbw,
//! tx secondary LPF 5 bbbw. A filter is tuned by a calibration clocked at
//! f_bbpll / div with div = ceil(f_bbpll ln 2 / (2 pi x corner)), at most 511.
//!
//! # Gains
//!
//! rx: gain index g in 0 .. 76, a row of the band's gain table (about 1 dB
//! per step; the table changes at 1.3 GHz and 4 GHz). tx: attenuation word
//! a = 4 (89.75 - gain) in 0.25 dB steps; gain 0 dB is the maximum
//! attenuation, 89.75 dB.
//!
//! # Invariants
//!
//! - The register shadows (`inputsel`, `rxfilt`, `txfilt`, `vcodivs`,
//!   `bbpll`, `bbftune_*`) hold what the chip's registers hold: only this
//!   driver writes them.
//! - A request is remembered (`Requests`: the LOs, the rate and ADC clock
//!   that UHD's "nearly equal" skips compare against, the test registers)
//!   only once the queue that carried it has run with every poll passed,
//!   that is once the lock bits were read back. Any error forgets every
//!   request: the chip is then in some state between the two, and the
//!   next request of any value does the whole change.
//! - Between public calls the chip is in FDD (state 0x0A) with the chains of
//!   `set_channels` enabled, and every queued operation has run.
//! - 2 channels at most 30.72 MS/s: the CMOS dual-port data clock is at most
//!   61.44 MHz with one sample time per clock per channel (I and Q on the two
//!   edges, UG-570 "CMOS dual port full duplex"), and 2R2T takes two clocks.
//!
//! # Changes from UHD
//!
//! tests/ad9361_golden.rs compares this driver with UHD's C++ access for
//! access and allows exactly these differences, each an entry of its
//! exception table naming the accesses, the reason and the reference.
//!
//! *TX attenuation latched.* The attenuation word is 9 bits in two
//! registers; UHD 3.15 sets "Immediately Update TPC Atten" (0x07C bit 6,
//! and 0x077 bit 6 so that it stays set) and writes the low byte, then bit
//! 8, each applied as written: 0x0EF -> 0x100 passes 0x000, 0 dB, full
//! power for one SPI write (every mute from a gain under 64 dB passed less
//! attenuation than it started from). Here: 0x077 := 0, 0x07C := 0 (the
//! writes only latch), the two bytes, 0x07C := 0x40 (applied together), as
//! ADI's ad9361_set_tx_atten and UHD after 3.15 (6c8f24a9ca) do (UG-570
//! p. 55). Law: tx_attenuation_changes_are_monotone_safe.
//!
//! *Calibrations with their chains on.* The TX quadrature calibration runs
//! with all four chains on, and tune()'s RF DC calibration with both rx
//! chains on (0x002 / 0x003 bits 7:6, only those off are written, restored
//! afterwards; `with_chains_on`): a chain that is off calibrates nothing.
//! UHD's init and rate change calibrate with every chain on, UHD after 3.15
//! enables the rx chains for tune()'s (2e56d3f858); UHD 3.15 ran init's TX
//! quadrature calibration with the rx chains off, and the plan in config.rs
//! retunes with chains off.
//!
//! *TX quadrature convergence.* After each TX quadrature calibration
//! 0x0A7 / 0x0A8 bits 1:0 (LO leakage, sideband converged; UG-671 via
//! ADI's ad9361_regs.h) are read; the done bit only says it finished. On a
//! failure, ADI's search (ad9361_tx_quad_phase_search): a calibration at
//! each of the 32 RX NCO phases, then one at the middle of the longest
//! converging run; none converging is `Error::TxQuadCal`. (ADI's driver
//! goes on at phase 0 then; a calibration that did not converge is an
//! error here.) Judged, and searched, is only what transmits: the output
//! port in use at the tx LO (0x004 bit 6; B below 2.5 GHz), on the tx
//! channels a configuration turns on. The other port (UHD calibrates
//! both), and every calibration with no tx channel on (the one at
//! bring-up, as UHD runs it, with the transmitter muted: on the board it
//! never converges), is UHD's single calibration, its miss recorded
//! (`Ad9361::tx_quadrature_miss`) for the caller to report. A tx retune
//! across 2.5 GHz with a tx channel on calibrates, under 100 MHz too.
//!
//! *PLL words nearest.* Both fractional-N synthesizers get the words
//! nearest to the request, in exact integer arithmetic on the f64's binary
//! value (`frac_n`). UHD 3.15 truncates the RF fraction (the LO up to one
//! step low; UHD f24a30333c rounds) and rounds the BBPLL's in floating
//! point. Laws: rf_pll_words_are_the_nearest_to_the_request,
//! bbpll_words_are_the_nearest_to_the_request.
//!
//! *Port by the LO reached.* The rx input and tx output ports (0x004) are
//! chosen by the LO the words reach, decided exactly (`RfWords::reaches`),
//! not by the request as UHD's tune() does; UHD's update_bandsel sets the
//! board's band switches from the LO reached, so a request within half a
//! step below an edge (2199999999 Hz reaches 2.2 GHz) put the chip on one
//! band and the front end on the other. The switches (`regs::bands`) now
//! follow the chip's port (`rx_band`, `tx_band`). No golden request lies
//! within a step of an edge, so no access changes. Law:
//! device::tests::the_chips_port_and_the_band_switches_agree_at_the_edges.
//!
//! *RF DC on a port or gain table change.* tune() reruns the RF DC
//! calibration when the rx port (C, B, A at 2.2 and 4 GHz) or the gain
//! table (1.3 and 4 GHz) differs from the last calibration's, not only
//! after a move of 100 MHz: its results are per gain table row and per
//! port group, and a B <-> C switch may need a rerun (UG-570 p. 12).
//!
//! *ADC setup after an rx bandwidth change.* `set_bandwidth(Dir::Rx)` sets
//! the ADC up again for the new filter (ADI's
//! __ad9361_update_rf_bandwidth); UHD does only at a rate change.
//!
//! *TX attenuation at bring-up.* UHD's initialize() writes TX attenuation
//! 0 dB (registers 0x073 .. 0x076 := 0, under a comment saying 10 dB) and then enters FDD with TX1 on: full
//! output power until the first gain is set, and a chip state that
//! contradicts the driver's own "tx gain 0" (= 89.75 dB attenuation). Here the
//! same four writes carry the maximum attenuation, 4 x 89.75 = 359 = 0x167
//! (0x073 := 0x67, 0x074 := 0x01, 0x075 := 0x67, 0x076 := 0x01), at the same
//! place, before FDD. The TX quadrature calibration that follows in
//! `set_channels` then runs at maximum attenuation, as every later one does
//! in UHD (its tune() rewrites the stored gains, 0 dB by default, first).
//!
//! *RX data port delay.* 0x006 := `RX_DELAYS` (0x09, the midpoint of data
//! line 0's measured eye), not UHD's 0x0F.
//!
//! *Rate bands within ADI's clock limits* (Clocks and rate). UHD's bands
//! run the ADC above ADI's 640 MHz from 40 MS/s (decimation 16 below 41
//! MS/s: 656 MHz; decimation 12 up to 58 MS/s: 696 MHz) and below its
//! 25 MHz under 1.5625 MS/s (16 MHz at 1 MS/s), and UHD's minimum rate
//! 220 kHz needs a BBPLL below ADI's 715 MHz. Here: decimation 48 below
//! 781.25 kS/s, 32 below 1.5625 MS/s, 16 up to 40 MS/s, 12 up to
//! 53.33 MS/s, 8 above; the DAC halves above 320 MHz (UHD: 336 MHz, which
//! no band reaches between 320 and 336 MHz, so no access changes); the
//! minimum rate is 25 MHz / 48 = 520.833 kHz. Rates in [1.5625, 40] and
//! (41, 53.33] and (58, 61.44] MS/s, init's 50 MS/s among them, keep UHD's
//! bands access for access.
//!
//! *RF PLL lock.* UHD waits 2 ms after a synthesizer write and reads the
//! lock bit once; ADI polls it until set (no-OS ad9361_check_cal_done).
//! Here: the same 2 ms wait, then a POLL of the lock bit for up to
//! `PLL_LOCK_MS`. A POLL is recorded as its first read, so a chip that is
//! locked at once (the golden traces' `settled` rule) gives UHD's accesses.
//!
//! # Conversions
//!
//! UHD converts doubles to uint8_t/uint16_t with C casts; `c_u8` keeps the
//! C behaviour (truncation toward zero; gcc on x86-64 then keeps the low
//! bits) so that the port stays exact even where a value leaves [0, 256).

mod tables;
pub mod target;
/// A register-file AD9361 for tests: this crate's, and the golden test's
/// through the `testing` feature; not part of the driver.
#[cfg(any(test, feature = "testing"))]
pub mod mock;

use std::convert::Infallible;
use std::f64::consts::{LN_2, PI};
use tables::GainTable;

use crate::proto::{Channels, Spi24};
use crate::units::{Ch, LoHz, RateHz, Reached, RxGainIndex, TxAtten};
pub use target::{Readback, Target};

/// A method of the UHD-parity layer (f64 in, f64 out, pinned by the golden
/// traces): `pub` with the `testing` feature, through which the golden test
/// drives it, and `pub(crate)` without. Outside the crate the typed methods
/// are the driver (`set_lo`, `set_rate`, `set_rx_gain`), each the same
/// sequence on its exact f64 (the test `typed_calls_are_the_uhd_calls`).
macro_rules! parity {
    ($(#[$a:meta])* fn $name:ident $($rest:tt)*) => {
        $(#[$a])* #[cfg(feature = "testing")] pub fn $name $($rest)*
        $(#[$a])* #[cfg(not(feature = "testing"))] pub(crate) fn $name $($rest)*
    };
}

/// A result of the driver on a bus whose errors are `B` (none: a check
/// that needs no bus).
pub type Result<T, B = Infallible> = std::result::Result<T, Error<B>>;

/// The driver's errors: the bus's own (`B`, `Bus::Error`: matched without
/// a downcast), or what the chip answered. `Error` alone (no bus)
/// is a check that needs none (`ProductId::parse`, the parity layer's
/// ranges); `on` makes it any bus's error.
#[derive(Debug, thiserror::Error)]
pub enum Error<B = Infallible> {
    #[error("bus: {0}")]
    Bus(B),
    #[error("AD9361 register {reg:#05x} = {value:#04x}: (value & {mask:#04x}) != {want:#04x} within the time limit")]
    Poll { reg: u16, mask: u8, want: u8, value: u8 },
    #[error("AD9361 product id register 0x037 & 0xf8 = {0:#04x}, expected product 0x08 in bits 7:3")]
    ProductId(u8),
    #[error("AD9361 state machine in state {0:#x}, expected ALERT (0x5) or FDD (0xa)")]
    State(u8),
    #[error("{what} = {value} outside [{min}, {max}]")]
    Range { what: &'static str, value: f64, min: f64, max: f64 },
    #[error("tx quadrature calibration tone at {tone} Hz beyond the rx filter ({bandwidth} Hz)")]
    CalTone { tone: f64, bandwidth: f64 },
    #[error("tx quadrature calibration of TX port {port} did not converge at any of the 32 RX NCO phases: status 0x0A7 = {:#04x}, 0x0A8 = {:#04x} (bits 1:0 LO leakage, sideband converged)", status[0], status[1])]
    TxQuadCal { port: char, status: [u8; 2] },
}

impl Error {
    /// The same error, as the error of a driver on a bus whose errors are
    /// `B`.
    pub fn on<B>(self) -> Error<B> {
        match self {
            Error::Bus(never) => match never {},
            Error::Poll { reg, mask, want, value } => Error::Poll { reg, mask, want, value },
            Error::ProductId(p) => Error::ProductId(p),
            Error::State(s) => Error::State(s),
            Error::Range { what, value, min, max } => Error::Range { what, value, min, max },
            Error::CalTone { tone, bandwidth } => Error::CalTone { tone, bandwidth },
            Error::TxQuadCal { port, status } => Error::TxQuadCal { port, status },
        }
    }
}

impl<B> Error<B> {
    /// The bus's error, or the chip's error with no bus in it.
    pub fn split(self) -> std::result::Result<Error, B> {
        Ok(match self {
            Error::Bus(b) => return Err(b),
            Error::Poll { reg, mask, want, value } => Error::Poll { reg, mask, want, value },
            Error::ProductId(p) => Error::ProductId(p),
            Error::State(s) => Error::State(s),
            Error::Range { what, value, min, max } => Error::Range { what, value, min, max },
            Error::CalTone { tone, bandwidth } => Error::CalTone { tone, bandwidth },
            Error::TxQuadCal { port, status } => Error::TxQuadCal { port, status },
        })
    }
}

/// The AD9361's product id register.
pub const PRODUCT_ID: AdReg = AdReg::new(0x037);

/// The product id register as read: product 0x08 in bits 7:3, the silicon
/// revision in bits 2:0. Any revision is an AD9361 (this board reads
/// 0x0A, revision 2; another board's chip may be another revision). The one
/// check of the id: the driver's init and `device::reset`'s caller parse it
/// here.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProductId {
    revision: u8,
}

impl ProductId {
    /// The register's value; `Error::ProductId` (the product bits) for
    /// another chip.
    pub fn parse(value: u8) -> Result<ProductId> {
        match value & 0xF8 {
            0x08 => Ok(ProductId { revision: value & 0x07 }),
            product => Err(Error::ProductId(product)),
        }
    }

    /// The silicon revision, bits 2:0.
    pub fn revision(self) -> u8 {
        self.revision
    }
}

/// The AD9361's register bus, as the FPGA's control operations reach it
/// (docs/PROTOCOL.md section 4: SPI to device 0, WAIT, POLL).
///
/// `write`, `wait` and `poll` queue operations; `read` and `flush` run the
/// queue (in order) and report the first POLL that timed out as
/// [`Error::Poll`]. Nothing the driver decides depends on a queued
/// operation's outcome, so a whole configuration step is one command packet
/// or a few.
///
/// A binding on `usb::Ctrl::exec(&[Op]) -> Vec<Reply>`:
/// - `write(reg, v)`: `Op::Spi { device: SPI_AD9361, word: spi_write(reg, v) }`;
/// - `wait(us)`: `Op::Wait { us }`;
/// - `poll(reg, m, w, ms)`: `Op::Spi { word: spi_read(reg) }`, then
///   `Op::Poll { mask: m, value: w, ms }` with ms = 0 a single try; a limit
///   above 255 ms becomes consecutive POLLs of at most 255 ms (each repeats
///   the same read), the outcome being the last one's status;
/// - `read(regs)`: one `Op::Spi { word: spi_read(reg) }` per register after
///   the queue, one `exec`, the low 8 bits of the last N results;
/// - a queue reaching 126 operations (`proto::MAX_OPS`) is executed first.
pub trait Bus {
    /// What the bus itself can fail with (the chip's answers are
    /// `Error`'s other variants).
    type Error: std::error::Error + Send + Sync + 'static;
    /// Queue a write of `value` to register `reg`.
    fn write(&mut self, reg: AdReg, value: u8) -> Result<(), Self::Error>;
    /// Queue a wait of `us` microseconds.
    fn wait(&mut self, us: u32) -> Result<(), Self::Error>;
    /// Queue a read of `reg` repeated until `value & mask == want`, for at
    /// most `ms` milliseconds (0: one read).
    fn poll(&mut self, reg: AdReg, mask: u8, want: u8, ms: u32) -> Result<(), Self::Error>;
    /// Run the queue, then read `regs` in order.
    fn read<const N: usize>(&mut self, regs: [AdReg; N]) -> Result<[u8; N], Self::Error>;
    /// Run the queue.
    fn flush(&mut self) -> Result<(), Self::Error>;
}

impl<B: Bus> Bus for &mut B {
    type Error = B::Error;
    fn write(&mut self, reg: AdReg, value: u8) -> Result<(), B::Error> {
        (**self).write(reg, value)
    }
    fn wait(&mut self, us: u32) -> Result<(), B::Error> {
        (**self).wait(us)
    }
    fn poll(&mut self, reg: AdReg, mask: u8, want: u8, ms: u32) -> Result<(), B::Error> {
        (**self).poll(reg, mask, want, ms)
    }
    fn read<const N: usize>(&mut self, regs: [AdReg; N]) -> Result<[u8; N], B::Error> {
        (**self).read(regs)
    }
    fn flush(&mut self) -> Result<(), B::Error> {
        (**self).flush()
    }
}

/// An AD9361 register address: 10 bits (the SPI word's bits 17:8). `new`
/// is a `const fn`, so a constant out of range does not build; at run time
/// it panics (a programming error), never masks: an address above 0x3FF
/// used to be cut to its low 10 bits in release builds, a write to another
/// register.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct AdReg(u16);

impl AdReg {
    #[track_caller]
    pub const fn new(reg: u16) -> AdReg {
        assert!(reg < 0x400, "an AD9361 register address has 10 bits");
        AdReg(reg)
    }

    /// `reg` if it is an address (below 0x400): for one a user typed.
    pub const fn try_new(reg: u16) -> Option<AdReg> {
        if reg < 0x400 { Some(AdReg(reg)) } else { None }
    }

    pub const fn get(self) -> u16 {
        self.0
    }
}

/// As the bare address, so that `{:#05x}` and `{:03x?}` print it as before.
impl std::fmt::Debug for AdReg {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        std::fmt::Debug::fmt(&self.0, f)
    }
}

impl std::fmt::LowerHex for AdReg {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        std::fmt::LowerHex::fmt(&self.0, f)
    }
}

/// The 24-bit SPI word writing `value` to `reg` (MSB first): bit 23 write,
/// bits 22:20 byte count - 1 = 0, bits 17:8 the 10-bit address, bits 7:0 the
/// data (AD9361 SPI instruction word; UHD ad9361_ctrl.cpp).
pub fn spi_write(reg: AdReg, value: u8) -> Spi24 {
    Spi24::new(1 << 23 | spi_read(reg).get() | value as u32).expect("24 bits")
}

/// The 24-bit SPI word reading `reg`: bit 23 clear; the chip returns the
/// value in the last 8 bits shifted.
pub fn spi_read(reg: AdReg) -> Spi24 {
    Spi24::new((reg.0 as u32) << 8).expect("24 bits")
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Dir {
    Rx = 0,
    Tx = 1,
}

/// Digital test modes for proving the data path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Test {
    None,
    /// BIST tone at fs/32, -6 dBFS, injected at the receive data port.
    Tone,
    /// BIST pseudo-random sequence at the receive data port.
    Prbs,
    /// The transmit data port looped onto the receive data port.
    Loopback,
}

impl Test {
    /// The name `b210-radio test CONFIG MODE` takes and a capture's metadata
    /// records (`capture::Meta::chip_test`); None for no test mode.
    pub fn name(self) -> Option<&'static str> {
        match self {
            Test::None => None,
            Test::Tone => Some("tone"),
            Test::Prbs => Some("prbs"),
            Test::Loopback => Some("loopback"),
        }
    }
}

// -- the B210 (b200_impl.cpp b200_ad9361_client_t) -------------------------------

/// The board's data-port delays, `(clock << 4) | data` in the chip's 0.24 ns
/// steps. Ours, not UHD's 0x0F: the measured eye of data line 0 (`b210-radio
/// scan`, BIST PRBS at every clock/data delay, 0.2 s a point; the PRBS is
/// checked on bit 0 of each word only) is data 4 .. 15 at clock 0
/// in both modes, so UHD's 15 sits one step from the failing edge and 9 is
/// the window's midpoint (ADI AN-1441: take the middle of the passing
/// range), 1.44 ns to the near edge and 1.68 ns to the far one. Transmit
/// keeps UHD's 0x0F: at 61.44 MHz the nearest data transition lay 14 steps
/// (3.4 ns) from it, by the chip's digital loopback run over all 31 x 31
/// clock / data delays on this board.
/// Another unit's eye can differ: its delays go in its
/// `setup::BoardProfile`, and these are the default.
pub const RX_DELAYS: DataPortDelays = DataPortDelays::of_register(0x09);
pub const TX_DELAYS: DataPortDelays = DataPortDelays::of_register(0x0F);

/// One data port's delays, the clock's and the data's, each 0 ..= 15 steps
/// of 0.24 ns: register 0x006 (rx) or 0x007 (tx) holds `clock << 4 | data`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct DataPortDelays {
    clock: u8,
    data: u8,
}

impl DataPortDelays {
    /// None for a delay above 15 steps.
    pub const fn new(clock: u8, data: u8) -> Option<DataPortDelays> {
        if clock < 16 && data < 16 { Some(DataPortDelays { clock, data }) } else { None }
    }

    /// The delays a register value holds: every value is a pair.
    pub const fn of_register(value: u8) -> DataPortDelays {
        DataPortDelays { clock: value >> 4, data: value & 0xF }
    }

    /// The register value, `clock << 4 | data`.
    pub const fn register(self) -> u8 {
        self.clock << 4 | self.data
    }

    pub const fn clock(self) -> u8 {
        self.clock
    }

    pub const fn data(self) -> u8 {
        self.data
    }
}
/// Receive port by LO: C below 2.2 GHz, B below 4 GHz, A up to 6 GHz (Hz).
/// The one table of band edges: the chip's ports and the board's
/// band-select switches (`regs::bands`, UHD b200_impl.cpp update_bandsel,
/// which has the same edges) both follow `RxBand` / `TxBand`.
const RX_PORT_B_FROM: u64 = 2_200_000_000;
const RX_PORT_A_FROM: u64 = 4_000_000_000;
/// Transmit port: B below 2.5 GHz, A from there (Hz).
const TX_PORT_A_FROM: u64 = 2_500_000_000;

/// The receive band of an LO: the AD9361's input port and the B210's
/// front-end path that feeds it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RxBand {
    /// 4 .. 6 GHz.
    A,
    /// 2.2 .. 4 GHz.
    B,
    /// Below 2.2 GHz.
    C,
}

/// The transmit band of an LO: the AD9361's output port and the B210's
/// path from it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TxBand {
    /// 2.5 .. 6 GHz.
    A,
    /// Below 2.5 GHz.
    B,
}

/// The rx gain table of an rx LO: ADI's three, by band (UHD
/// _program_gain_table). The gain index means a different gain in each.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum GainBand {
    /// Below 1.3 GHz.
    Below1300M,
    /// 1.3 .. 4 GHz.
    To4G,
    /// 4 .. 6 GHz.
    Above4G,
}

impl GainBand {
    /// The table for the rx LO reached (Hz).
    pub fn of(rx_lo: f64) -> GainBand {
        if rx_lo < 1300e6 {
            GainBand::Below1300M
        } else if rx_lo < 4e9 {
            GainBand::To4G
        } else {
            GainBand::Above4G
        }
    }

    fn table(self) -> &'static GainTable {
        match self {
            GainBand::Below1300M => &tables::GAIN_SUB_1300MHZ,
            GainBand::To4G => &tables::GAIN_1300MHZ_TO_4000MHZ,
            GainBand::Above4G => &tables::GAIN_4000MHZ_TO_6000MHZ,
        }
    }
}

/// The FIR's rate change of a rate band (0x002/0x003 bits 1:0): 2, a
/// half-band, or 4, a low-pass at fs / 4.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Fir {
    X2,
    X4,
}

impl Fir {
    fn factor(self) -> u32 {
        match self {
            Fir::X2 => 2,
            Fir::X4 => 4,
        }
    }
}

/// The BBPLL words: BBPLL = BB_REF (nint + nfrac / BB_MOD), ADC clock =
/// BBPLL / 2^k. Registers: nint 0x044, nfrac 0x041 (bits 23:16) .. 0x043,
/// k 0x00A bits 2:0.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BbWords {
    nint: u8,
    nfrac: u32,
    k: u8,
}

impl BbWords {
    /// The words for the ADC clock `f` (Hz), as `adc_clock` writes them: the
    /// least k in 1..=6 that puts the BBPLL in its range, then the nearest
    /// words (`frac_n`). None: no k does.
    fn for_adc(f: f64) -> Option<BbWords> {
        let k = (1..=6).find(|&k| (BB_VCO_MIN..=BB_VCO_MAX).contains(&(f * (1 << k) as f64)))?;
        let (nint, nfrac) = frac_n(f, 1 << k, BB_REF as u64, BB_MOD as u32);
        Some(BbWords { nint: nint as u8, nfrac: nfrac as u32, k })
    }

    pub fn nint(self) -> u8 {
        self.nint
    }

    pub fn nfrac(self) -> u32 {
        self.nfrac
    }

    pub fn k(self) -> u8 {
        self.k
    }

    /// The register values: 0x041, 0x042, 0x043, 0x044, and k for 0x00A
    /// bits 2:0.
    pub fn encode(self) -> ([u8; 4], u8) {
        ([(self.nfrac >> 16) as u8, (self.nfrac >> 8) as u8, self.nfrac as u8, self.nint], self.k)
    }

    /// Words from register values; None for words this driver never writes
    /// (nint 0, as a chip in reset reads; nfrac >= BB_MOD; k outside 1..=6).
    pub fn decode([f2, f1, f0, nint]: [u8; 4], k: u8) -> Option<BbWords> {
        let nfrac = (f2 as u32) << 16 | (f1 as u32) << 8 | f0 as u32;
        (nint != 0 && nfrac < BB_MOD as u32 && (1..=6).contains(&k)).then_some(BbWords { nint, nfrac, k })
    }

    /// The ADC clock these words make, exactly: BB_REF (nint + nfrac /
    /// BB_MOD) / 2^k.
    pub fn adc(self) -> Reached {
        let n = self.nint as u128 * BB_MOD as u128 + self.nfrac as u128;
        Reached::new(BB_REF as u128 * n, BB_MOD as u64 * (1u64 << self.k))
    }

    /// The rx sample rate with the rx filter stages `rxfilt` (0x003):
    /// the ADC clock over their decimation, exactly.
    pub fn rate(self, rxfilt: u8) -> Reached {
        let adc = self.adc();
        Reached::new(adc.num(), adc.den() * rate_change(rxfilt) as u64)
    }
}

/// The RF synthesizer words: VCO = RF_REF (nint + nfrac / RF_MOD), LO = VCO
/// / 2^(k + 1). Registers (rx; tx at + 0x40): nint 0x231 and 0x232 bits
/// 2:0, nfrac 0x233 .. 0x235 (bits 23:16), k 0x005 bits 3:0 (tx 7:4).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct RfWords {
    nint: u16,
    nfrac: u32,
    k: u8,
}

impl RfWords {
    /// The words for the LO `f` (Hz), as `tune_lo` writes them: the k in
    /// 0..=6 that puts the VCO in 6 .. 12 GHz, then the nearest words
    /// (`frac_n`, ties up). None: below the least LO a divider reaches.
    fn for_lo(f: f64) -> Option<RfWords> {
        let k = (0..=6).find(|&k| (RF_VCO_MIN..=RF_VCO_MAX).contains(&(f * (2 << k) as f64)))?;
        let (nint, nfrac) = frac_n(f, 2 << k, RF_REF as u64, RF_MOD as u32);
        Some(RfWords { nint: nint as u16, nfrac: nfrac as u32, k })
    }

    pub fn nint(self) -> u16 {
        self.nint
    }

    pub fn nfrac(self) -> u32 {
        self.nfrac
    }

    pub fn k(self) -> u8 {
        self.k
    }

    /// The register values: 0x231 .. 0x235 (tx: 0x271 ..), and k for the
    /// direction's nibble of 0x005.
    pub fn encode(self) -> ([u8; 5], u8) {
        ([self.nint as u8, (self.nint >> 8) as u8, self.nfrac as u8, (self.nfrac >> 8) as u8, (self.nfrac >> 16) as u8], self.k)
    }

    /// Words from register values; None for words this driver never writes
    /// (nint 0, as a chip in reset reads; nfrac >= RF_MOD; k above 6).
    pub fn decode([i0, i1, f0, f1, f2]: [u8; 5], k: u8) -> Option<RfWords> {
        let nint = i0 as u16 | ((i1 & 0x07) as u16) << 8;
        let nfrac = f0 as u32 | (f1 as u32) << 8 | (f2 as u32) << 16;
        (nint != 0 && k <= 6 && nfrac < RF_MOD as u32).then_some(RfWords { nint, nfrac, k })
    }

    /// The LO these words reach, exactly: RF_REF (nint + nfrac / RF_MOD) /
    /// 2^(k + 1).
    pub fn reached(self) -> Reached {
        let n = self.nint as u128 * RF_MOD as u128 + self.nfrac as u128;
        Reached::new(RF_REF as u128 * n, RF_MOD as u64 * (2u64 << self.k))
    }

    /// The LO these words reach is at or above `edge` Hz, decided exactly
    /// (integers: no f64 rounding at the edge). Below 2^75: fits u128.
    fn reaches(self, edge: u64) -> bool {
        let n = self.nint as u128 * RF_MOD as u128 + self.nfrac as u128;
        RF_REF as u128 * n >= edge as u128 * (2u128 << self.k) * RF_MOD as u128
    }

    /// The receive band of the LO reached: the chip's input port and the
    /// board's switches.
    pub fn rx_band(self) -> RxBand {
        if !self.reaches(RX_PORT_B_FROM) {
            RxBand::C
        } else if !self.reaches(RX_PORT_A_FROM) {
            RxBand::B
        } else {
            RxBand::A
        }
    }

    /// The transmit band of the LO reached.
    pub fn tx_band(self) -> TxBand {
        if self.reaches(TX_PORT_A_FROM) { TxBand::A } else { TxBand::B }
    }
}

// -- ranges -------------------------------------------------------------------

// The chip's limits, the one source for config.rs's validation too.

/// Rates. Lower: ADI's least ADC clock over the largest decimation, 25 MHz /
/// 48 = 520 833.3 Hz, rounded up (no-OS ad9361.h MIN_ADC_CLK; UHD's
/// AD9361_MIN_CLOCK_RATE 220 kHz runs the ADC at 10.6 MHz). Upper: UHD
/// AD9361_MAX_CLOCK_RATE, ADI MAX_BASEBAND_RATE.
pub const MIN_RATE: f64 = 520_834.0;
pub const MAX_RATE: f64 = 61.44e6;
/// Two channels in a direction: the data port carries both (Invariants).
pub const MAX_RATE_2CH: f64 = MAX_RATE / 2.0;
/// LO frequencies: the AD9361's and the B210's specified tuning range
/// (UHD's get_rf_freq_range accepts down to 50 MHz, unspecified).
pub const MIN_LO: f64 = 70e6;
pub const MAX_LO: f64 = 6e9;
/// Bandwidths `set_bandwidth` takes: UHD AD9361_MIN/MAX_BW (the analog
/// filters' roll-off). Each filter then clamps its one-sided bandwidth to
/// its own range (below), so not every bandwidth in here is set as asked.
pub const MIN_BANDWIDTH: f64 = 200e3;
pub const MAX_BANDWIDTH: f64 = 56e6;
/// The one-sided bandwidth ranges of the analog filters, (min, max) Hz:
/// UHD's clamps, from each filter's corner range over its corner factor
/// (see the calibrate_* functions).
const RX_BB_BBBW: (f64, f64) = (0.143e6, 28e6);
const RX_TIA_BBBW: (f64, f64) = (0.40e6, 28e6);
const TX_BB_BBBW: (f64, f64) = (0.391e6, 20e6);
const TX_SECONDARY_BBBW: (f64, f64) = (0.54e6, 20e6);
/// The RF bandwidths that every filter of a direction is set to exactly:
/// twice the intersection of its filters' one-sided ranges, given a rate
/// of at least the bandwidth (`bbbw` clips to rate / 2). rx: 800 kHz ..=
/// 56 MHz; tx: 1.08 MHz ..= 40 MHz.
pub const MIN_RX_BANDWIDTH: f64 = 2.0 * RX_BB_BBBW.0.max(RX_TIA_BBBW.0);
pub const MAX_RX_BANDWIDTH: f64 = 2.0 * RX_BB_BBBW.1.min(RX_TIA_BBBW.1);
pub const MIN_TX_BANDWIDTH: f64 = 2.0 * TX_BB_BBBW.0.max(TX_SECONDARY_BBBW.0);
pub const MAX_TX_BANDWIDTH: f64 = 2.0 * TX_BB_BBBW.1.min(TX_SECONDARY_BBBW.1);
/// rx gain: the gain table index, 1 dB per step (fractions truncated);
/// tx gain: 89.75 dB minus the attenuation word's 0.25 dB steps.
pub const MAX_RX_GAIN: f64 = 76.0;
pub const RX_GAIN_STEP: f64 = 1.0;
pub const MAX_TX_GAIN: f64 = 89.75;
pub const TX_GAIN_STEP: f64 = 0.25;

// -- clocks ---------------------------------------------------------------------

/// BBPLL: reference (REFCLK / 1, register 0x045 = 0), fractional modulus
/// (UHD _tune_bbvco), VCO range: ADI's MIN_BBPLL_FREQ, MAX_BBPLL_FREQ
/// (no-OS ad9361.h; UHD's minimum is 672 MHz).
const BB_REF: f64 = 40e6;
const BB_MOD: i32 = 2_088_960;
const BB_VCO_MIN: f64 = 715e6;
const BB_VCO_MAX: f64 = 1430e6;
/// ADI's ADC clock range and DAC maximum (no-OS ad9361.h MIN_ADC_CLK,
/// MAX_ADC_CLK, MAX_DAC_CLK).
const MIN_ADC_CLK: f64 = 25e6;
const MAX_ADC_CLK: f64 = 640e6;
const MAX_DAC_CLK: f64 = MAX_ADC_CLK / 2.0;
/// Above this ADC clock the DAC runs at half of it: ADI's DAC maximum
/// (UHD: 336 MHz, above it).
const DAC_MAX: f64 = MAX_DAC_CLK;
/// Limit of the POLL for an RF synthesizer's lock bit, after UHD's 2 ms
/// wait (module header, changes from UHD): 5x that wait, far beyond a
/// lock that takes microseconds once the VCO is calibrated.
const PLL_LOCK_MS: u32 = 10;
/// RF PLLs: reference REFCLK x 2 (registers 0x2AB/0x2AC), modulus, VCO range
/// (UHD _tune_helper).
const RF_REF: f64 = 80e6;
const RF_MOD: i32 = 8_388_593;
const RF_VCO_MIN: f64 = 6e9;
const RF_VCO_MAX: f64 = 12e9;
/// Calibrations are redone after a retune by more than this (UHD
/// AD9361_CAL_VALID_WINDOW).
const CAL_WINDOW: f64 = 100e6;
/// Initial LO frequencies (UHD DEFAULT_RX_FREQ, DEFAULT_TX_FREQ).
const INIT_LO: [f64; 2] = [800e6, 850e6];

// -- registers --------------------------------------------------------------------

/// ENSM state (register 0x017 bits 3:0).
const ENSM_STATE: u16 = 0x017;
const STATE_ALERT: u8 = 0x5;
const STATE_FDD: u8 = 0xA;
const STATE_FLUSH: u8 = 0xB;
/// ENSM control (register 0x014; bits as ADI's driver names them: 0 to
/// ALERT, 2 force ALERT, 5 force TX on, which in FDD mode is the FDD state).
/// UHD's three values: to ALERT; force ALERT | to ALERT; force TX on | to ALERT.
const ENSM_CTRL: u16 = 0x014;
const TO_ALERT: u8 = 0x01;
const FORCE_ALERT: u8 = 0x05;
const TO_FDD: u8 = 0x21;
/// Calibration control (register 0x016): a calibration runs while its bit
/// is set.
const CAL_CTRL: u16 = 0x016;
const CAL_TX_QUAD: u8 = 0x10;
const CAL_RX_QUAD: u8 = 0x20;
const CAL_TX_BB: u8 = 0x40;
const CAL_RX_BB: u8 = 0x80;
const CAL_BB_DC: u8 = 0x01;
const CAL_RF_DC: u8 = 0x02;

/// Filter stage settings of registers 0x002 (tx) and 0x003 (rx): bits 7:6
/// chain 2, chain 1 enabled; bits 5:4 stage 3 (1: HB3 x2, 2: x3); bit 3
/// HB2 x2; bit 2 HB1 x2; bits 1:0 FIR (2: x2, 3: x4).
const CHAIN1: u8 = 1 << 6;
const CHAIN2: u8 = 1 << 7;
const HB3: u8 = 1 << 4;
const X3: u8 = 2 << 4;
const HB2: u8 = 1 << 3;
const HB1: u8 = 1 << 2;
const FIR_X2: u8 = 2;
const FIR_X4: u8 = 3;

/// BIST configuration (register 0x3F4), fields as ADI's driver names them:
/// bit 0 enable, bit 1 tone (else PRBS), bits 3:2 injection point (2: the
/// receive data port), bits 5:4 tone level in -6 dB steps, bits 7:6 tone
/// frequency in fs/32 steps.
const BIST: u16 = 0x3F4;
const BIST_ENABLE: u8 = 1 << 0;
const BIST_TONE: u8 = 1 << 1;
const BIST_AT_RX_PORT: u8 = 2 << 2;
const BIST_MINUS_6DB: u8 = 1 << 4;
/// Data port loopback (register 0x3F5 bit 0): tx port onto rx port.
const LOOPBACK: u16 = 0x3F5;
/// The registers of the data-port test mode, for `test_from_registers`.
pub const TEST_REGS: [AdReg; 2] = [AdReg::new(BIST), AdReg::new(LOOPBACK)];

/// The test mode the values of `TEST_REGS` select at the receive data
/// port, as `set_test` writes them; a BIST injected elsewhere (the tx
/// side) leaves the receive port the ADC's. For a process that captures
/// from a chip another one set (`b210 capture`).
pub fn test_from_registers([bist, loopback]: [u8; 2]) -> Test {
    if loopback & 1 != 0 {
        Test::Loopback
    } else if bist & BIST_ENABLE != 0 && bist & (3 << 2) == BIST_AT_RX_PORT {
        if bist & BIST_TONE != 0 { Test::Tone } else { Test::Prbs }
    } else {
        Test::None
    }
}

/// POLL limit for a UHD wait loop of `checks` failed checks `sleep_ms`
/// apart: UHD gives up when the count exceeds its limit L, after L + 1
/// sleeps, so `checks` = L + 1.
const fn uhd_limit(checks: u32, sleep_ms: u32) -> u32 {
    checks * sleep_ms
}

/// UHD's double -> uint8_t conversion (gcc, x86-64): truncate toward zero to
/// 32 bits, keep the low 8.
fn c_u8(x: f64) -> u8 {
    x as i32 as u8
}

/// UHD's double -> uint16_t conversion, the same way.
fn c_u16(x: f64) -> u16 {
    x as i32 as u16
}

/// UHD freq_is_nearly_equal: requests closer than 1 Hz are the same; an
/// unknown one equals none.
fn nearly_equal(a: f64, b: Option<f64>) -> bool {
    b.is_some_and(|b| (a - b).abs() < 1.0)
}

/// The registers that set the rx sample rate, for `rate_from_registers`:
/// the rx filter stages (0x003), the BBPLL divider (0x00A bits 2:0), the
/// BBPLL words (0x041-0x044) and its reference scaler (0x045).
pub const RATE_REGS: [AdReg; 7] = [AdReg(0x003), AdReg(0x00A), AdReg(0x041), AdReg(0x042), AdReg(0x043), AdReg(0x044), AdReg(0x045)];

/// The rx sample rate the chip runs at, Hz, from the values of `RATE_REGS`
/// read back: BB_REF (nint + nfrac / BB_MOD) / 2^k over the decimation, as
/// `setup_rates` and `adc_clock` set it; computed from integers, so the
/// only rounding is the final division's. For a process that streams from
/// a chip another one configured (`b210 capture`): the FPGA's rate
/// register counts whole kS/s. None: no rate set there (a chip held in
/// reset reads 0, or a reference scaler this driver never writes).
pub fn rate_from_registers(v: [u8; 7]) -> Option<f64> {
    let [rxfilt, bbpll, f2, f1, f0, nint, scaler] = v;
    if scaler != 0 {
        return None;
    }
    let w = BbWords::decode([f2, f1, f0, nint], bbpll & 0x07)?;
    let n = w.nint as u64 * BB_MOD as u64 + w.nfrac as u64;
    let num = BB_REF as u64 * n;
    let den = BB_MOD as u64 * (1 << w.k) * rate_change(rxfilt) as u64;
    Some(num as f64 / den as f64)
}

/// What a recording says the rx side ran at, read back from the chip's
/// registers (SigMF, `capture`): the registers, in this order, of
/// `rx_from_registers`.
pub const RX_REGS: [AdReg; 10] = [
    AdReg(0x231), AdReg(0x232), AdReg(0x233), AdReg(0x234), AdReg(0x235), AdReg(0x005), AdReg(0x109), AdReg(0x10C),
    AdReg(0x1FB), AdReg(0x1FC),
];

/// The rx side as the chip holds it: the LO the RF PLL's words reach, each
/// channel's gain, the bandwidth its baseband filter was calibrated to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RxReadback {
    /// 80 MHz x (N + fraction / 8388593) / 2^(k + 1): 0x231..0x235 and the
    /// rx VCO divider k (0x005 bits 3:0), as `tune_lo` writes them.
    pub lo_hz: f64,
    /// The full gain table's index of rx1 and rx2 (0x109, 0x10C): dB.
    pub gain_db: [f64; 2],
    /// Twice the baseband filter's half-bandwidth (0x1FB whole MHz, 0x1FC
    /// 7.8125 kHz steps, as `calibrate_rx_bb_filter` writes them).
    pub bandwidth_hz: f64,
}

/// `RxReadback` from the values of `RX_REGS`; None when the synthesizer
/// holds no words this driver writes (a chip in reset reads 0).
pub fn rx_from_registers(v: [u8; 10]) -> Option<RxReadback> {
    let [i0, i1, f0, f1, f2, divs, g1, g2, mhz, steps] = v;
    let w = RfWords::decode([i0, i1, f0, f1, f2], divs & 0x0F)?;
    let vco = RF_REF * (w.nint as f64 + w.nfrac as f64 / RF_MOD as f64);
    Some(RxReadback {
        lo_hz: vco / (2u64 << w.k) as f64,
        gain_db: [g1 & 0x7F, g2 & 0x7F].map(f64::from),
        bandwidth_hz: 2.0 * (mhz as f64 * 1e6 + (steps & 0x7F) as f64 * 7812.5),
    })
}

/// Decimation (or interpolation) of a 0x002/0x003 filter setting: the
/// product of the enabled stages.
fn rate_change(filt: u8) -> u32 {
    let stage3 = [1, 2, 3, 1][(filt >> 4 & 3) as usize];
    let hb = |bit: u8| if filt & bit != 0 { 2 } else { 1 };
    let fir = [1, 1, 2, 4][(filt & 3) as usize];
    stage3 * hb(HB2) * hb(HB1) * fir
}

/// What the chip was asked for, for the skips of an equal request (UHD
/// `freq_is_nearly_equal`) and the test registers' writes of a change only.
/// None is unknown: equal to no request.
#[derive(Clone, Copy, Debug)]
struct Requests {
    /// The LO requested, per `Dir` (Hz).
    lo: [Option<f64>; 2],
    rate: Option<f64>,
    adc: Option<f64>,
    bist: Option<u8>,
    loopback: Option<u8>,
}

impl Requests {
    const UNKNOWN: Requests = Requests { lo: [None; 2], rate: None, adc: None, bist: None, loopback: None };
}

/// The AD9361 of one B210, configured.
pub struct Ad9361 {
    // register shadows (UHD chip_regs_t), and the test registers
    vcodivs: u8,
    inputsel: u8,
    rxfilt: u8,
    txfilt: u8,
    bbpll: u8,
    bbftune_config: u8,
    bbftune_mode: u8,
    /// Per `Dir`: the LO reached and the LO at the last calibration (Hz),
    /// and the words that reached it (None before the first tune).
    lo: [f64; 2],
    rf_words: [Option<RfWords>; 2],
    cal_lo: [f64; 2],
    /// Per `Dir`, per channel: the gain last set (dB).
    gain: [[f64; 2]; 2],
    /// The channels of `set_channels`, rx and tx.
    channels: [Channels; 2],
    /// The rate (UHD _baseband_bw), the BBPLL and ADC clocks (Hz).
    rate: f64,
    bbpll_freq: f64,
    adc_freq: f64,
    /// The BBPLL words of the current ADC clock (None before the first).
    bb_words: Option<BbWords>,
    /// The requests the chip confirmed, and those of the public call in
    /// progress (`op`), which become confirmed when it succeeds.
    req: Requests,
    staged: Requests,
    /// The FIR rate change of the current rate (None before the first).
    fir: Option<Fir>,
    /// rx baseband filter: its bandwidth (one-sided, Hz) and tune divider.
    rx_bb_bw: f64,
    rx_tune_div: u16,
    /// The gain table loaded (None: none yet).
    gain_table: Option<GainBand>,
    /// What the last RF DC offset calibration ran for: the rx port (0x004
    /// bits 5:0) and the gain table (its results are per port group and per
    /// gain table row, UG-570 p. 12).
    rf_dc_at: Option<(u8, GainBand)>,
    /// `tx_quadrature_miss`.
    tx_quad_miss: Option<TxQuadMiss>,
    /// The output port (0x004 bit 6) the last judged TX quadrature
    /// calibration was for: a tx retune onto the other one calibrates.
    tx_quad_port: Option<u8>,
}

/// Whether a TX quadrature calibration must converge: for a configuration
/// that transmits, or only be reported (`Ad9361::tx_quadrature_miss`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Need {
    Converge,
    Report,
}

impl Ad9361 {
    /// Reset and bring up the chip over `bus` (UHD initialize()): rate
    /// about 50 MS/s, rx LO 800 MHz, tx LO 850 MHz, every calibration run,
    /// TX1 enabled at maximum attenuation, FDD. The driver holds no bus:
    /// each call borrows one (`on`), so whatever fails, the caller still
    /// has it. The data port delays are this board's (`RX_DELAYS`,
    /// `TX_DELAYS`); another unit's: `init_with`.
    pub fn init<B: Bus>(bus: &mut B) -> Result<Ad9361, B::Error> {
        Ad9361::init_with(bus, RX_DELAYS, TX_DELAYS)
    }

    /// `init` with the data port delays of the unit at hand.
    pub fn init_with<B: Bus>(bus: &mut B, rx: DataPortDelays, tx: DataPortDelays) -> Result<Ad9361, B::Error> {
        let mut st = Ad9361 {
            vcodivs: 0x00,
            inputsel: 0x30,
            rxfilt: 0x00,
            txfilt: 0x00,
            bbpll: 0x02,
            bbftune_config: 0x1E,
            bbftune_mode: 0x1E,
            lo: INIT_LO,
            rf_words: [None; 2],
            cal_lo: [0.0; 2],
            gain: [[0.0; 2]; 2],
            channels: [Channels::NONE; 2],
            rate: 0.0,
            bbpll_freq: 0.0,
            adc_freq: 0.0,
            bb_words: None,
            req: Requests::UNKNOWN,
            // the test registers' reset value, which init leaves
            staged: Requests { bist: Some(0), loopback: Some(0), ..Requests::UNKNOWN },
            fir: None,
            rx_bb_bw: 0.0,
            rx_tune_div: 0,
            gain_table: None,
            rf_dc_at: None,
            tx_quad_miss: None,
            tx_quad_port: None,
        };
        {
            let mut d = st.on(bus);
            d.initialize(rx, tx)?;
            d.bus.flush()?;
            d.st.req = d.st.staged;
        }
        Ok(st)
    }

    /// The driver at work on `bus` for one call or a few.
    pub fn on<'a, B: Bus>(&'a mut self, bus: &'a mut B) -> Session<'a, B> {
        Session { st: self, bus }
    }

    /// The LO of `dir` as reached (Hz).
    pub fn lo(&self, dir: Dir) -> f64 {
        self.lo[dir as usize]
    }

    /// The receive band of the input port set (0x004 bits 5:0): what the
    /// LO reached decided (`tune_lo`); the board's switches follow it.
    pub fn rx_band(&self) -> RxBand {
        match self.inputsel & 0x3F {
            0x0C => RxBand::B,
            0x03 => RxBand::A,
            // 0x30: the shadow's initial value and the only other one written
            _ => RxBand::C,
        }
    }

    /// The transmit band of the output port set (0x004 bit 6: 1 B, 0 A).
    pub fn tx_band(&self) -> TxBand {
        if self.inputsel & 0x40 != 0 { TxBand::B } else { TxBand::A }
    }

    /// The last TX quadrature calibration, if it did not converge: one run
    /// when nothing transmitted (at bring-up, or a tx LO moved with no tx
    /// channel on), recorded for the caller to report. A transmitting
    /// configuration's calibration that does not converge is an error
    /// instead (`Error::TxQuadCal`). None after one that converged.
    pub fn tx_quadrature_miss(&self) -> Option<TxQuadMiss> {
        self.tx_quad_miss
    }
}

/// The driver's state and the bus it borrows (`Ad9361::on`): every
/// operation of the chip. Every public call ends with the queue run, so
/// nothing is left queued on the bus between calls.
pub struct Session<'a, B: Bus> {
    st: &'a mut Ad9361,
    bus: &'a mut B,
}

impl<B: Bus> Session<'_, B> {
    /// The driver's state (its LOs, bands, the last TX quadrature miss).
    pub fn state(&self) -> &Ad9361 {
        self.st
    }

    /// Run one public call's operations and the queue: its requests are
    /// remembered only if every operation and poll passed; any error
    /// forgets every request (module doc, Invariants).
    fn op<T>(&mut self, f: impl FnOnce(&mut Self) -> Result<T, B::Error>) -> Result<T, B::Error> {
        self.st.staged = self.st.req;
        let r = f(self).and_then(|v| self.bus.flush().map(|()| v));
        self.st.req = if r.is_ok() { self.st.staged } else { Requests::UNKNOWN };
        r
    }

    /// Set the rate (samples per second per channel); the rate the BBPLL's
    /// words and the decimation reach, exactly. All calibrations run again
    /// (UHD set_clock_rate). The sequence of `uhd_set_rate` on the same
    /// value.
    pub fn set_rate(&mut self, rate: RateHz) -> Result<Reached, B::Error> {
        self.uhd_set_rate(rate.as_f64())?;
        Ok(self.st.bb_words.expect("a rate set has BBPLL words").rate(self.st.rxfilt))
    }

    parity! {
        /// Set the rate (samples per second per channel); the rate reached.
        /// All calibrations run again (UHD set_clock_rate).
        fn uhd_set_rate(&mut self, rate: f64) -> Result<f64, B::Error> {
            let n = self.st.channels.iter().map(|c| c.count()).max().unwrap_or(1).max(1);
            check("rate", rate, MIN_RATE, MAX_RATE / n as f64).map_err(Error::on)?;
            self.op(|d| d.clock_rate(rate))
        }
    }

    parity! {
        /// Enable the channels `rx` and `tx`, and run the TX quadrature
        /// calibration if a tx channel is on (UHD set_active_chains). Two
        /// channels on a side need rate <= 30.72 MS/s. Crate-visible: tx
        /// chains change only through `Device::change` running a plan.
        fn set_channels(&mut self, rx: Channels, tx: Channels) -> Result<(), B::Error> {
            if rx == Channels::BOTH || tx == Channels::BOTH {
                // the rate as requested: the one reached is off by a fraction of a
                // BBPLL step (30.72 MS/s comes out 0.02 Hz high)
                // an unknown rate is in no range (NaN only in the message)
                check("rate for 2 channels", self.st.req.rate.unwrap_or(f64::NAN), MIN_RATE, MAX_RATE_2CH).map_err(Error::on)?;
            }
            self.op(|d| d.chains(rx, tx))
        }
    }

    /// Re-enable the RX IQ tracking that a TX quadrature calibration turns
    /// off (0x169 = 0xC0). UHD does this in tune(), after the recalibration;
    /// our plan switches the chains on after the LOs, so `Device::apply`
    /// calls it where UHD's tune() would have. Measured on the board: off
    /// gave image rejection 49.3 dB where on gave 78.9 dB (same station,
    /// 30.72 MS/s, 50 dB gain).
    pub fn enable_rx_iq_tracking(&mut self) -> Result<(), B::Error> {
        self.op(|d| d.w(0x169, 0xCF))
    }

    /// Tune the rx or tx LO; the LO the synthesizer's words reach, exactly
    /// (within half a step of the request: 80 MHz / 8 388 593 / 2^(k + 1)).
    /// The sequence of `uhd_set_lo` on the same value.
    pub fn set_lo(&mut self, dir: Dir, lo: LoHz) -> Result<Reached, B::Error> {
        self.uhd_set_lo(dir, lo.as_f64())?;
        Ok(self.st.rf_words[dir as usize].expect("a tuned LO has words").reached())
    }

    parity! {
        /// Tune the rx or tx LO; the frequency reached (UHD tune()).
        fn uhd_set_lo(&mut self, dir: Dir, lo: f64) -> Result<f64, B::Error> {
            check(["rx LO", "tx LO"][dir as usize], lo, MIN_LO, MAX_LO).map_err(Error::on)?;
            self.op(|d| d.tune(dir, lo))
        }
    }

    /// Set an rx channel's gain index (its gain in dB in the table of the
    /// rx LO's band, `GainBand`). The sequence of `uhd_set_gain`.
    pub fn set_rx_gain(&mut self, ch: Ch, gain: RxGainIndex) -> Result<(), B::Error> {
        self.uhd_set_gain(Dir::Rx, ch.index(), gain.gain_db()).map(drop)
    }

    /// Set a tx channel's attenuation. Crate-visible: the tx side changes
    /// only through `Device::change` running a plan. The
    /// sequence of `uhd_set_gain` with 89.75 dB - the attenuation.
    pub(crate) fn set_tx_atten(&mut self, ch: Ch, atten: TxAtten) -> Result<(), B::Error> {
        self.uhd_set_gain(Dir::Tx, ch.index(), atten.gain_db()).map(drop)
    }

    parity! {
        /// Set the gain of a channel: rx the gain index (dB, 0 .. 76, fractions
        /// truncated), tx in dB (0 .. 89.75, 0 = maximum attenuation); the gain
        /// set (UHD set_gain).
        fn uhd_set_gain(&mut self, dir: Dir, channel: usize, gain: f64) -> Result<f64, B::Error> {
            check("channel", channel as f64, 0.0, 1.0).map_err(Error::on)?;
            let max = [MAX_RX_GAIN, MAX_TX_GAIN][dir as usize];
            check(["rx gain", "tx gain"][dir as usize], gain, 0.0, max).map_err(Error::on)?;
            self.op(|d| d.gain(dir, channel, gain))
        }
    }

    parity! {
        /// Set the analog filters for an RF bandwidth (UHD set_bw_filter); the
        /// bandwidth taken. Each filter is limited to the rate and its range.
        /// After an rx filter the ADC is set up for it (ADI; module header,
        /// changes from UHD).
        fn set_bandwidth(&mut self, dir: Dir, bandwidth: f64) -> Result<f64, B::Error> {
            check(["rx bandwidth", "tx bandwidth"][dir as usize], bandwidth, MIN_BANDWIDTH, MAX_BANDWIDTH).map_err(Error::on)?;
            self.op(|d| {
                let bw = d.bw_filter(dir, bandwidth)?;
                if dir == Dir::Rx {
                    d.setup_adc()?;
                }
                Ok(bw)
            })
        }
    }

    /// Select a digital test mode; only registers that change are written.
    pub fn set_test(&mut self, test: Test) -> Result<(), B::Error> {
        let (bist, loopback) = match test {
            Test::None => (0, 0),
            Test::Tone => (BIST_ENABLE | BIST_TONE | BIST_AT_RX_PORT | BIST_MINUS_6DB, 0),
            Test::Prbs => (BIST_ENABLE | BIST_AT_RX_PORT, 0),
            Test::Loopback => (0, 1),
        };
        self.op(|d| {
            if d.st.staged.bist != Some(bist) {
                d.st.staged.bist = Some(bist);
                d.w(BIST, bist)?;
            }
            if d.st.staged.loopback != Some(loopback) {
                d.st.staged.loopback = Some(loopback);
                d.w(LOOPBACK, loopback)?;
            }
            Ok(())
        })
    }

    /// Set the data port delays (registers 0x006, 0x007), for an eye scan;
    /// `init` sets the board's (UHD set_interface_delays).
    pub fn set_delays(&mut self, rx: DataPortDelays, tx: DataPortDelays) -> Result<(), B::Error> {
        self.op(|d| d.writes(&[(0x006, rx.register()), (0x007, tx.register())]))
    }

    // -- the sequence -------------------------------------------------------------

    fn w(&mut self, reg: u16, value: u8) -> Result<(), B::Error> {
        self.bus.write(AdReg::new(reg), value)
    }

    fn poll_reg(&mut self, reg: u16, mask: u8, want: u8, ms: u32) -> Result<(), B::Error> {
        self.bus.poll(AdReg::new(reg), mask, want, ms)
    }

    fn read_regs<const N: usize>(&mut self, regs: [u16; N]) -> Result<[u8; N], B::Error> {
        self.bus.read(regs.map(AdReg::new))
    }

    fn writes(&mut self, list: &[(u16, u8)]) -> Result<(), B::Error> {
        list.iter().try_for_each(|&(reg, value)| self.w(reg, value))
    }

    fn wait_ms(&mut self, ms: u32) -> Result<(), B::Error> {
        self.bus.wait(ms * 1000)
    }

    /// Fail unless `reg & mask == want` now (a single-try POLL).
    fn check(&mut self, reg: u16, mask: u8, want: u8) -> Result<(), B::Error> {
        self.poll_reg(reg, mask, want, 0)
    }

    /// Start a calibration and wait for its bit in 0x016 to clear.
    fn calibrate(&mut self, bit: u8, limit_ms: u32) -> Result<(), B::Error> {
        self.w(CAL_CTRL, bit)?;
        self.poll_reg(CAL_CTRL, bit, 0, limit_ms)
    }

    fn ensm_state(&mut self) -> Result<u8, B::Error> {
        Ok(self.read_regs([ENSM_STATE])?[0] & 0x0F)
    }

    /// UHD initialize(), from the reset on.
    fn initialize(&mut self, rx: DataPortDelays, tx: DataPortDelays) -> Result<(), B::Error> {
        // soft reset (0x000 bit 0), UHD's; kept for the golden traces, the
        // RESETB pulse before init (device::reset) being the reset that
        // counts: ADI's driver writes 0x81 here (bits 7 and 0, mirrored) and
        // only without a RESETB pin, warning that the SPI soft reset "doesn't
        // work reliably" (no-OS ad9361.c ad9361_reset). Then the product id
        // (0x037 bits 7:3; bits 2:0 are the revision: this board read 0x0A
        // over the FPGA's SPI master)
        self.writes(&[(0x000, 0x01), (0x000, 0x00)])?;
        self.wait_ms(20)?;
        ProductId::parse(self.read_regs([PRODUCT_ID.get()])?[0]).map_err(Error::on)?;
        self.writes(&[
            (0x3DF, 0x01), // undocumented; UHD: "There is not a WAT big enough for this."
            (0x2A6, 0x0E), // enable master bias
            (0x2A8, 0x0E), // bandgap trim
            (0x2AB, 0x07), // RF PLL reference = REFCLK x 2
            (0x2AC, 0xFF),
            (0x009, 0x17), // clocks on, external reference on XTAL_N (the B210's)
        ])?;
        self.wait_ms(20)?;
        self.setup_rates(50e6)?;
        // CMOS dual-port full duplex: swap I and Q on tx and rx, toggling
        // frame sync (0x010); 0x012 = 0x02: CMOS, during and after the
        // calibrations (UHD AD9361_DDR_FDD_LVCMOS); the data port delays
        self.writes(&[(0x010, 0xC8), (0x011, 0x00), (0x012, 0x02), (0x006, rx.register()), (0x007, tx.register())])?;
        // AuxDAC 1/2 words and configuration, manual control, rx/tx delays
        self.writes(&[(0x018, 0x00), (0x019, 0x00), (0x01A, 0x00), (0x01B, 0x00), (0x023, 0xFF), (0x026, 0x00)])?;
        self.writes(&[(0x030, 0x00), (0x031, 0x00), (0x032, 0x00), (0x033, 0x00)])?;
        // LNA bypass polarity inversion off (UHD: measured to align the bypass
        // and LNA phases, against the register map)
        self.w(0x022, 0x0A)?;
        // AuxADC / temperature sensor: offset, window, manual measure,
        // decimation, clock divider, enable
        self.writes(&[(0x00B, 0x00), (0x00C, 0x00), (0x00D, 0x00), (0x00F, 0x04), (0x01C, 0x10), (0x01D, 0x01)])?;
        // control outputs
        self.writes(&[(0x035, 0x01), (0x036, 0xFF)])?;
        // GPO: delay, auto enable, manual / ALERT values, rx delays, tx delays
        self.writes(&[(0x03A, 0x27), (0x020, 0x00), (0x027, 0x03)])?;
        self.writes(&[(0x028, 0x00), (0x029, 0x00), (0x02A, 0x00), (0x02B, 0x00)])?;
        self.writes(&[(0x02C, 0x00), (0x02D, 0x00), (0x02E, 0x00), (0x02F, 0x00)])?;
        // synthesizers, rx then tx: LO power, VCO LDO on, calibration Tcf
        // powered down, VCO calibration length, charge pump MSB, prescaler
        // bias, half VCO calibration clock off
        self.writes(&[(0x261, 0x00), (0x2A1, 0x00), (0x248, 0x0B), (0x288, 0x0B), (0x246, 0x02), (0x286, 0x02)])?;
        self.writes(&[(0x249, 0x8E), (0x289, 0x8E), (0x23B, 0x80), (0x27B, 0x80), (0x243, 0x0D), (0x283, 0x0D)])?;
        self.writes(&[(0x23D, 0x00), (0x27D, 0x00)])?;
        // UHD: "The order of the following process is EXTREMELY important."
        self.enter_alert()?;
        self.calibrate_charge_pumps()?;
        self.tune_lo(Dir::Rx, self.st.lo[0])?;
        self.tune_lo(Dir::Tx, self.st.lo[1])?;
        self.program_mixer_gm()?;
        self.program_gain_table()?;
        self.setup_gain_control()?;
        self.bw_filter(Dir::Rx, self.st.rate)?;
        self.bw_filter(Dir::Tx, self.st.rate)?;
        self.setup_adc()?;
        self.calibrate_bb_dc()?;
        self.calibrate_rf_dc()?;
        self.calibrate_rx_quadrature()?;
        self.after_calibrations()?;
        // the change from UHD (module header): maximum attenuation, not 0 dB
        let a = atten_word(0.0);
        self.writes(&[(0x073, a as u8), (0x074, (a >> 8) as u8 & 1), (0x075, a as u8), (0x076, (a >> 8) as u8 & 1)])?;
        // RSSI: measurement durations, weighted multipliers, delay, wait,
        // mode, power measurement duration
        self.writes(&[(0x150, 0x0E), (0x151, 0x00), (0x152, 0xFF), (0x153, 0x00), (0x154, 0x00), (0x155, 0x00)])?;
        self.writes(&[(0x156, 0x00), (0x157, 0x00), (0x158, 0x0D), (0x15C, 0x67)])?;
        // TX1 on (UHD set_active_chains(true, false, false, false)), FDD;
        // its TX quadrature calibration runs, as UHD's does, but nothing
        // transmits yet (the tx at maximum attenuation, no configuration):
        // reported, not fatal (on the board it never converges here)
        self.chains_with(Channels::NONE, Channels::CH0, Need::Report)?;
        self.w(ENSM_CTRL, TO_FDD)
    }

    /// Dual synthesizer mode with synthesizer enable control (0x015), the
    /// ENSM forced to ALERT with TX on (0x014), the ENSM enabled in FDD mode
    /// (0x013), 1 ms to settle.
    fn enter_alert(&mut self) -> Result<(), B::Error> {
        self.writes(&[(0x015, 0x04), (ENSM_CTRL, FORCE_ALERT), (0x013, 0x01)])?;
        self.wait_ms(1)
    }

    /// The end of every full calibration: rx DC offset (0x18B) and IQ
    /// (0x169) tracking on, calibration points noted, the port in CMOS
    /// (0x012), FDD mode (0x013), dual synthesizers (0x015).
    fn after_calibrations(&mut self) -> Result<(), B::Error> {
        self.w(0x18B, 0xAD)?;
        self.w(0x169, 0xCF)?;
        self.st.cal_lo = self.st.lo;
        self.writes(&[(0x012, 0x02), (0x013, 0x01), (0x015, 0x04)])
    }

    /// UHD set_clock_rate(), past its range check.
    fn clock_rate(&mut self, rate: f64) -> Result<f64, B::Error> {
        if nearly_equal(rate, self.st.staged.rate) {
            return Ok(self.st.rate);
        }
        // to SLEEP/WAIT (0x014 = 0) for the BBPLL change
        let state = self.ensm_state()?;
        match state {
            STATE_ALERT => {
                self.w(ENSM_CTRL, TO_FDD)?;
                self.wait_ms(5)?;
                self.w(ENSM_CTRL, 0x00)?;
            }
            STATE_FDD => self.w(ENSM_CTRL, 0x00)?,
            s => return Err(Error::State(s)),
        }
        let chains = (self.st.txfilt & 0xC0, self.st.rxfilt & 0xC0);
        self.setup_rates(rate)?;
        self.enter_alert()?;
        self.calibrate_charge_pumps()?;
        self.tune_lo(Dir::Rx, self.st.lo[0])?;
        self.tune_lo(Dir::Tx, self.st.lo[1])?;
        self.program_mixer_gm()?;
        self.program_gain_table()?;
        self.setup_gain_control()?;
        self.reprogram_gains()?;
        self.bw_filter(Dir::Rx, self.st.rate)?;
        self.bw_filter(Dir::Tx, self.st.rate)?;
        self.setup_adc()?;
        self.calibrate_bb_dc()?;
        self.calibrate_rf_dc()?;
        self.calibrate_rx_quadrature()?;
        self.after_calibrations()?;
        if state == STATE_FDD {
            // back to FDD with the chains as they were (setup_rates enabled all)
            self.st.txfilt = self.st.txfilt & 0x3F | chains.0;
            self.st.rxfilt = self.st.rxfilt & 0x3F | chains.1;
            self.writes(&[(0x002, self.st.txfilt), (0x003, self.st.rxfilt), (ENSM_CTRL, TO_FDD)])?;
        }
        Ok(self.st.rate)
    }

    /// UHD set_active_chains(tx1, tx2, rx1, rx2), for a configuration: tx
    /// channels on need a TX quadrature calibration that converges.
    fn chains(&mut self, rx: Channels, tx: Channels) -> Result<(), B::Error> {
        self.chains_with(rx, tx, Need::Converge)
    }

    /// `chains`, the calibration's need given.
    fn chains_with(&mut self, rx: Channels, tx: Channels, need: Need) -> Result<(), B::Error> {
        self.st.channels = [rx, tx];
        let bits = |c: Channels| if c.contains(0) { CHAIN1 } else { 0 } | if c.contains(1) { CHAIN2 } else { 0 };
        self.st.txfilt = self.st.txfilt & 0x3F | bits(tx);
        self.st.rxfilt = self.st.rxfilt & 0x3F | bits(rx);
        let state = self.ensm_state()?;
        if state == STATE_FDD {
            self.w(ENSM_CTRL, TO_ALERT)?; // through the FDD flush state
        }
        if state == STATE_FDD || state == STATE_FLUSH {
            // UHD waits without a limit; the flush takes six ADC_CLK / 64
            // periods (UG-570 as UHD's ad936x_manager quotes it), under 40 us
            // at the slowest ADC clock (10.56 MHz)
            self.poll_reg(ENSM_STATE, 0x0F, STATE_ALERT, 1)?;
        }
        self.w(0x002, self.st.txfilt)?;
        self.w(0x003, self.st.rxfilt)?;
        if !tx.is_empty() {
            self.calibrate_tx_quadrature(need)?;
        }
        if state == STATE_FDD {
            self.w(ENSM_CTRL, TO_FDD)?;
        }
        Ok(())
    }

    /// UHD tune().
    fn tune(&mut self, dir: Dir, value: f64) -> Result<f64, B::Error> {
        let d = dir as usize;
        if nearly_equal(value, self.st.staged.lo[d]) {
            return Ok(self.st.lo[d]);
        }
        let last_cal = self.st.cal_lo[d];
        let not_in_alert = self.ensm_state()? != STATE_ALERT;
        if not_in_alert {
            self.w(ENSM_CTRL, TO_ALERT)?;
        }
        let f = self.tune_lo(dir, value)?;
        if dir == Dir::Rx {
            self.program_gain_table()?;
        }
        self.reprogram_gains()?;
        // also on a port or gain table change, however small the move
        // (module header, changes from UHD)
        let rf_dc_stale = dir == Dir::Rx && self.st.rf_dc_at != self.st.gain_table.map(|band| (self.st.inputsel & 0x3F, band));
        // likewise a tx output port change with a tx channel on: the port
        // now in use was not the one judged
        let tx_port_stale = dir == Dir::Tx && !self.st.channels[1].is_empty()
            && self.st.tx_quad_port.is_some_and(|p| p != self.st.inputsel & 0x40);
        if (last_cal - f).abs() > CAL_WINDOW || rf_dc_stale || tx_port_stale {
            match dir {
                Dir::Rx => self.with_chains_on(Dir::Rx, |d| {
                    // the single-shot rx quadrature calibration is left out
                    // while IQ tracking runs (always, here)
                    d.calibrate_rf_dc()?;
                    d.w(0x18B, 0xAD) // rx BB DC tracking on
                })?,
                // no tx channel on: nothing transmits with it yet
                Dir::Tx => self.calibrate_tx_quadrature(if self.st.channels[1].is_empty() { Need::Report } else { Need::Converge })?,
            }
            self.st.cal_lo[d] = f;
            self.w(0x169, 0xCF)?; // rx IQ tracking on
        }
        if not_in_alert {
            self.w(ENSM_CTRL, TO_FDD)?;
        }
        Ok(self.st.lo[d])
    }

    /// UHD set_gain().
    fn gain(&mut self, dir: Dir, channel: usize, value: f64) -> Result<f64, B::Error> {
        self.st.gain[dir as usize][channel] = value;
        match dir {
            Dir::Rx => {
                let index = (value as i32).clamp(0, MAX_RX_GAIN as i32);
                self.w([0x109, 0x10C][channel], index as u8)?;
                Ok(index as f64)
            }
            Dir::Tx => {
                // The word is two registers: applied one write at a time it
                // passes through a mix of old and new (0x0EF -> 0x100 through
                // 0x000, 0 dB). So it is latched and applied whole (ADI
                // ad9361_set_tx_atten; UHD after 3.15, 6c8f24a9ca): the clear
                // of "Mask Clr Atten Update" (0x077 bit 6) lets the chip end
                // an update, "Immediately Update TPC Atten" (0x07C bit 6) is
                // cleared so that the two writes only latch, and set to apply
                // them (UG-570 p. 55; module header, changes from UHD).
                self.writes(&[(0x077, 0x00), (0x07C, 0x00)])?;
                let a = atten_word(value);
                let reg = [0x073, 0x075][channel];
                self.writes(&[(reg, a as u8), (reg + 1, (a >> 8) as u8 & 1), (0x07C, 0x40)])?;
                Ok(MAX_TX_GAIN - a as f64 / 4.0)
            }
        }
    }

    /// The stored gains again (the gain table may have changed).
    fn reprogram_gains(&mut self) -> Result<(), B::Error> {
        for (dir, ch) in [(Dir::Rx, 0), (Dir::Rx, 1), (Dir::Tx, 0), (Dir::Tx, 1)] {
            self.gain(dir, ch, self.st.gain[dir as usize][ch])?;
        }
        Ok(())
    }

    /// UHD set_bw_filter(), the bandwidth clamped to its range.
    fn bw_filter(&mut self, dir: Dir, rf_bw: f64) -> Result<f64, B::Error> {
        let bw = rf_bw.clamp(MIN_BANDWIDTH, MAX_BANDWIDTH);
        match dir {
            Dir::Rx => {
                self.st.rx_bb_bw = self.calibrate_rx_bb_filter(bw)?;
                self.calibrate_rx_tia(bw)?;
            }
            Dir::Tx => {
                self.calibrate_tx_bb_filter(bw)?;
                self.calibrate_tx_secondary_filter(bw)?;
            }
        }
        Ok(bw)
    }

    /// The one-sided bandwidth of a filter for the RF bandwidth `rf_bw`: half
    /// of it, at most rate / 2, in [min, max] (each filter's range).
    fn bbbw(&self, rf_bw: f64, (min, max): (f64, f64)) -> f64 {
        (rf_bw / 2.0).min(self.st.rate / 2.0).clamp(min, max)
    }

    // -- clocks and rates ---------------------------------------------------------

    /// UHD _setup_rates(): the filter stages for the rate band, the BBPLL for
    /// f_adc = rate x D_rx, the DAC divider, the FIRs.
    fn setup_rates(&mut self, rate: f64) -> Result<(), B::Error> {
        self.st.staged.rate = Some(rate);
        let all = CHAIN1 | CHAIN2; // every chain on for the calibrations
        let (rx, tx, fir) = filters(rate);
        (self.st.rxfilt, self.st.txfilt, self.st.fir) = (all | rx, all | tx, Some(fir));
        let d_rx = rate_change(rx) as f64;
        let adc = self.adc_clock(rate * d_rx)?;
        let dac = if adc > DAC_MAX {
            self.st.bbpll |= 0x08; // DAC clock = ADC clock / 2
            adc / 2.0
        } else {
            self.st.bbpll &= 0xF7;
            adc
        };
        self.writes(&[(0x002, self.st.txfilt), (0x003, self.st.rxfilt), (0x004, self.st.inputsel), (0x00A, self.st.bbpll)])?;
        self.st.rate = adc / d_rx;
        // the FIRs compute 16 taps per clock: 16 x (clock / rate) taps, at most
        // 128 (UG-671); the tx FIR's 64-tap limit applies at x1, never used
        let tx_taps = num_taps(16 * (dac / rate + 0.5) as usize);
        let rx_taps = num_taps(16 * (adc / rate + 0.5) as usize);
        self.program_fir(Dir::Tx, fir, tx_taps)?;
        self.program_fir(Dir::Rx, fir, rx_taps)
    }

    /// UHD _tune_bbvco(): the BBPLL for ADC clock `f`; the ADC clock reached.
    fn adc_clock(&mut self, f: f64) -> Result<f64, B::Error> {
        if nearly_equal(f, self.st.staged.adc) {
            return Ok(self.st.adc_freq);
        }
        self.st.staged.adc = Some(f);
        let range = Error::Range { what: "ADC clock", value: f, min: BB_VCO_MIN / 64.0, max: BB_VCO_MAX / 2.0 };
        let words = BbWords::for_adc(f).ok_or(range)?;
        let BbWords { nint, nfrac, k } = words;
        let actual = BB_REF * (nint as f64 + nfrac as f64 / BB_MOD as f64);
        // charge pump current 150 uA at 1280 MHz, proportional to the VCO;
        // register: 25 uA steps from 25 uA
        let icp = 150e-6 * (actual / 1280e6);
        let icp_reg = (icp / 25e-6) as i32 - 1;
        self.writes(&[
            (0x045, 0x00), // REFCLK / 1 to the BBPLL
            (0x046, icp_reg as u8 & 0x3F),
            (0x048, 0xE8), // loop filter (UHD's values)
            (0x049, 0x5B),
            (0x04A, 0x35),
            (0x04B, 0xE0),
            (0x04E, 0x10), // maximum accuracy
            (0x043, nfrac as u8),
            (0x042, (nfrac >> 8) as u8),
            (0x041, (nfrac >> 16) as u8),
            (0x044, nint),
        ])?;
        // calibrate (0x03F bit 2 starts it), raise the KV and phase margin,
        // wait for lock (0x05E bit 7): UHD checks 1001 times, 2 ms apart
        self.writes(&[(0x03F, 0x05), (0x03F, 0x01), (0x04C, 0x86), (0x04D, 0x01), (0x04D, 0x05)])?;
        self.poll_reg(0x05E, 0x80, 0x80, uhd_limit(1001, 2))?;
        self.st.bbpll = self.st.bbpll & 0xF8 | k;
        self.st.bb_words = Some(words);
        self.st.bbpll_freq = actual;
        self.st.adc_freq = actual / (1 << k) as f64;
        Ok(self.st.adc_freq)
    }

    /// UHD _program_fir_filter() for both chains of `dir`, with the
    /// coefficients of `fir` for at most `max_taps` (UG-671 "FIR", the
    /// indirect programming ADI recommends).
    fn program_fir(&mut self, dir: Dir, fir: Fir, max_taps: usize) -> Result<(), B::Error> {
        let coeffs = tables::fir(fir, max_taps);
        let taps = coeffs.len();
        let base = [0x0F0, 0x060][dir as usize];
        // base + 5: bits 7:5 taps / 16 - 1, bits 4:3 chains (3: both), bit 2
        // write, bit 1 clock on; base + 0 address, base + 1/2 coefficient low
        // and high byte, base + 4 strobed twice to store it
        let cfg = ((taps / 16 - 1) as u8 & 7) << 5 | 3 << 3;
        let (clock, write) = (1 << 1, 1 << 2);
        self.w(base + 5, cfg | clock)?;
        self.wait_ms(1)?;
        // the unused taps first (zeroed, "in case they have stale data")
        let taps_written = (taps..128).map(|a| (a, 0)).chain(coeffs.iter().enumerate().map(|(a, &c)| (a, c as u16)));
        for (addr, c) in taps_written {
            self.writes(&[
                (base, addr as u8),
                (base + 1, c as u8),
                (base + 2, (c >> 8) as u8),
                (base + 5, cfg | clock | write),
                (base + 4, 0),
                (base + 4, 0),
            ])?;
        }
        // write bit off with the clock on, then the clock off (UG-671 p. 25)
        self.w(base + 5, cfg | clock)?;
        self.w(base + 5, cfg)?;
        if dir == Dir::Rx {
            // rx FIR gain -6 dB against overflow (0x0F6: 0 +6, 1 0, 2 -6, 3 -12 dB)
            self.w(base + 6, 0x02)?;
        }
        Ok(())
    }

    // -- synthesizers --------------------------------------------------------------

    /// UHD _tune_helper(): the rx or tx synthesizer for the LO `value`; the LO
    /// reached.
    fn tune_lo(&mut self, dir: Dir, value: f64) -> Result<f64, B::Error> {
        let what = ["rx LO", "tx LO"][dir as usize];
        let range = Error::Range { what, value, min: RF_VCO_MIN / 128.0, max: MAX_LO };
        // the nearest words (UHD 3.15 truncates the fraction: module header,
        // changes from UHD)
        let words = RfWords::for_lo(value).ok_or(range)?;
        let RfWords { nint, nfrac, k } = words;
        let div = (2 << k) as f64;
        let actual_vco = RF_REF * (nint as f64 + nfrac as f64 / RF_MOD as f64);
        let lo = actual_vco / div;
        // the tx registers are the rx ones + 0x40
        let o = 0x40 * dir as u16;
        self.st.staged.lo[dir as usize] = Some(value);
        // The port by the LO these words reach, not by the request (UHD
        // chooses it from the request): a request within half a step below
        // an edge reaches the edge, and the board's band switches
        // (`rx_band`, `tx_band`) follow this one decision.
        match dir {
            Dir::Rx => {
                // input port (0x004 bits 5:0): C 0x30, B 0x0C, A 0x03, balanced
                let port = match words.rx_band() {
                    RxBand::C => 0x30,
                    RxBand::B => 0x0C,
                    RxBand::A => 0x03,
                };
                self.st.inputsel = self.st.inputsel & 0xC0 | port;
                self.st.vcodivs = self.st.vcodivs & 0xF0 | k;
            }
            Dir::Tx => {
                // output port (0x004 bit 6): 1 B, 0 A
                self.st.inputsel = match words.tx_band() {
                    TxBand::B => self.st.inputsel | 0x40,
                    TxBand::A => self.st.inputsel & 0xBF,
                };
                self.st.vcodivs = self.st.vcodivs & 0x0F | k << 4;
            }
        }
        self.w(0x004, self.st.inputsel)?;
        self.setup_synth(o, actual_vco)?;
        self.writes(&[
            (0x233 + o, nfrac as u8),
            (0x234 + o, (nfrac >> 8) as u8),
            (0x235 + o, (nfrac >> 16) as u8),
            (0x232 + o, (nint >> 8) as u8),
            (0x231 + o, nint as u8),
            (0x005, self.st.vcodivs), // VCO dividers 2^(k + 1): rx bits 3:0, tx 7:4
        ])?;
        // 2 ms to lock (UHD), then the lock bit (0x247 bit 1), polled (ADI)
        self.wait_ms(2)?;
        self.poll_reg(0x247 + o, 0x02, 0x02, PLL_LOCK_MS)?;
        self.st.lo[dir as usize] = lo;
        self.st.rf_words[dir as usize] = Some(words);
        Ok(lo)
    }

    /// UHD _setup_synth(): VCO and loop filter settings for the VCO band of
    /// `vco` (rx registers + `o`); the fixed upper bits are UHD's.
    fn setup_synth(&mut self, o: u16, vco: f64) -> Result<(), B::Error> {
        let band = tables::VCO_BAND.iter().position(|&edge| vco > edge).unwrap_or(tables::VCO_BAND.len() - 1);
        let [level, varactor, bias_ref, bias_tcf, cal_offset, varactor_ref, icp, c2, c1, r1, c3, r3] = tables::SYNTH[band];
        self.writes(&[
            (0x23A + o, 0x40 | level),
            (0x239 + o, 0xC0 | varactor),
            (0x242 + o, bias_ref | bias_tcf << 3),
            (0x238 + o, cal_offset << 3),
            (0x245 + o, 0x00),
            (0x251 + o, varactor_ref),
            (0x250 + o, 0x70),
            (0x23B + o, 0x80 | icp),
            (0x23E + o, c1 | c2 << 4),
            (0x23F + o, c3 | r1 << 4),
            (0x240 + o, r3),
        ])
    }

    /// UHD _calibrate_synth_charge_pumps(), in ALERT: rx, then tx; UHD checks
    /// the done bit (0x244 / 0x284 bit 7) 6 times, 1 ms apart.
    fn calibrate_charge_pumps(&mut self) -> Result<(), B::Error> {
        self.check(ENSM_STATE, 0x0F, STATE_ALERT)?;
        for o in [0, 0x40] {
            self.w(0x23D + o, 0x04)?;
            self.poll_reg(0x244 + o, 0x80, 0x80, uhd_limit(6, 1))?;
            self.w(0x23D + o, 0x00)?;
        }
        Ok(())
    }

    // -- gain ----------------------------------------------------------------------

    /// UHD _program_mixer_gm_subtable().
    fn program_mixer_gm(&mut self) -> Result<(), B::Error> {
        self.w(0x13F, 0x02)?; // table clock on
        for (index, &(gain, gm)) in (0..16u8).rev().zip(&tables::MIXER_GM) {
            // index, gain, 0, GM, clock + write, two strobes
            self.writes(&[(0x138, index), (0x139, gain), (0x13A, 0x00), (0x13B, gm), (0x13F, 0x06), (0x13C, 0x00), (0x13C, 0x00)])?;
        }
        // write bit off, strobes, clock off
        self.writes(&[(0x13F, 0x02), (0x13C, 0x00), (0x13C, 0x00), (0x13F, 0x00)])
    }

    /// UHD _program_gain_table(): the rx LO's band's table, if not loaded;
    /// rows 77 .. 90 zero.
    fn program_gain_table(&mut self) -> Result<(), B::Error> {
        let band = GainBand::of(self.st.lo[0]);
        if self.st.gain_table == Some(band) {
            return Ok(());
        }
        self.st.gain_table = Some(band);
        let table = band.table();
        self.w(0x137, 0x1A)?; // table clock on
        for index in 0..91u8 {
            let [a, b, c] = table.get(index as usize).copied().unwrap_or([0; 3]);
            // index, the three words, clock + write, two strobes
            self.writes(&[(0x130, index), (0x131, a), (0x132, b), (0x133, c), (0x137, 0x1E), (0x134, 0x00), (0x134, 0x00)])?;
        }
        self.writes(&[(0x137, 0x1A), (0x134, 0x00), (0x134, 0x00), (0x137, 0x00)])
    }

    /// UHD _setup_gain_control(false): manual gain, both channels.
    fn setup_gain_control(&mut self) -> Result<(), B::Error> {
        self.writes(&[
            (0x0FA, 0xE0), // gain control mode: manual
            (0x0FB, 0x08), // table, digital gain, manual gain control
            (0x0FC, 0x23), // increment step, ADC overrange size
            (0x0FD, 0x4C), // maximum full/LMT table index
            (0x0FE, 0x44), // decrement step, peak overload time
            (0x100, 0x6F), // maximum digital gain
            (0x104, 0x2F), // ADC small overload threshold
            (0x105, 0x3A), // ADC large overload threshold
            (0x107, 0x31), // large LMT overload threshold
            (0x108, 0x39), // small LMT overload threshold
            (0x109, 0x23), // rx1 full/LMT gain index
            (0x10A, 0x58), // rx1 LPF gain index
            (0x10B, 0x00), // rx1 digital gain index
            (0x10C, 0x23), // rx2 full/LMT gain index
            (0x10D, 0x18), // rx2 LPF gain index
            (0x10E, 0x00), // rx2 digital gain index
            (0x114, 0x30), // low power threshold
            (0x11A, 0x27), // initial LMT gain limit
            (0x081, 0x00), // tx symbol gain control
        ])
    }

    // -- analog filters ----------------------------------------------------------------

    /// UHD _calibrate_baseband_rx_analog_filter(): corner 1.4 bbbw, bbbw in
    /// [143 kHz, 28 MHz] (the filter's 200 kHz .. 39.2 MHz / 1.4); the bbbw.
    fn calibrate_rx_bb_filter(&mut self, rf_bw: f64) -> Result<f64, B::Error> {
        let bbbw = self.bbbw(rf_bw, RX_BB_BBBW);
        let tune_clk = 1.4 * bbbw * 2.0 * PI / LN_2;
        self.st.rx_tune_div = c_u16((self.st.bbpll_freq / tune_clk).ceil()).min(511);
        self.st.bbftune_config = self.st.bbftune_config & 0xFE | (self.st.rx_tune_div >> 8) as u8 & 1;
        // bbbw in whole MHz (0x1FB) and the fraction in 7.8125 kHz steps (0x1FC)
        let mhz = bbbw / 1e6;
        let frac = (mhz - mhz.floor()) * 1000.0 / 7.8125;
        let khz = c_u8((frac + 0.5).floor()).min(127);
        self.writes(&[
            (0x1FB, c_u8(mhz)),
            (0x1FC, khz),
            (0x1F8, self.st.rx_tune_div as u8), // tune divider bits 7:0; bit 8 in 0x1F9 bit 0
            (0x1F9, self.st.bbftune_config),
            (0x1D5, 0x3F), // rx mix voltage (UHD: "only change with apps engineer help")
            (0x1C0, 0x03),
            (0x1E2, 0x02), // rx1, rx2 filter tuners on
            (0x1E3, 0x02),
        ])?;
        // UHD checks 101 times, 1 ms apart
        self.calibrate(CAL_RX_BB, uhd_limit(101, 1))?;
        self.writes(&[(0x1E2, 0x03), (0x1E3, 0x03)])?;
        Ok(bbbw)
    }

    /// UHD _calibrate_rx_TIAs(): the TIA capacitor from the calibrated rx
    /// filter's R and C, so that its corner is at 2.5 bbbw where the filter's
    /// is at 1.4 bbbw; bbbw in [400 kHz, 28 MHz] (1 .. 70 MHz / 2.5).
    fn calibrate_rx_tia(&mut self, rf_bw: f64) -> Result<(), B::Error> {
        let [c3_msb, c3_lsb, r2346] = self.read_regs([0x1EB, 0x1EC, 0x1E6])?;
        let bbbw = self.bbbw(rf_bw, RX_TIA_BBBW);
        let ceil_mhz = (bbbw / 1e6).ceil();
        // filter C in fF: 160 fF x msb + 10 fF x lsb + 140 fF; R in ohms: 18.3 k x code
        let c_bbf = (c3_msb & 0x3F) as i32 * 160 + (c3_lsb & 0x7F) as i32 * 10 + 140;
        let r_bbf = 18300 * (r2346 & 0x07) as i32;
        // C_TIA x 3500 ohm = C_bbf x R_bbf x 1.4 / 2.5 (0.56)
        let c_tia = (c_bbf * r_bbf) as f64 * 0.56 / 3500.0;
        let reg1db = if ceil_mhz <= 3.0 {
            0xE0
        } else if ceil_mhz <= 10.0 {
            0x60
        } else {
            0x20
        };
        // above 2920 fF: coarse steps of 320 fF over 400 fF (0x1DD/0x1DF),
        // fine part 0x40; else fine steps of 40 fF over 400 fF, | 0x40
        let (fine, coarse) = if c_tia > 2920.0 {
            (0x40, c_u8((0.5 + (c_tia - 400.0) / 320.0).floor()).min(127))
        } else {
            (c_u8((0.5 + (c_tia - 400.0) / 40.0).floor() + 64.0), 0)
        };
        self.writes(&[(0x1DB, reg1db), (0x1DD, coarse), (0x1DF, coarse), (0x1DC, fine), (0x1DE, fine)])
    }

    /// UHD _calibrate_baseband_tx_analog_filter(): corner 1.6 bbbw, bbbw in
    /// [391 kHz, 20 MHz] (625 kHz .. 32 MHz / 1.6).
    fn calibrate_tx_bb_filter(&mut self, rf_bw: f64) -> Result<(), B::Error> {
        let bbbw = self.bbbw(rf_bw, TX_BB_BBBW);
        let tune_clk = 1.6 * bbbw * 2.0 * PI / LN_2;
        let div = c_u16((self.st.bbpll_freq / tune_clk).ceil()).min(511);
        self.st.bbftune_mode = self.st.bbftune_mode & 0xFE | (div >> 8) as u8 & 1;
        // divider bits 7:0 (0x0D6), bit 8 (0x0D7 bit 0); tuner on (0x0CA)
        self.writes(&[(0x0D6, div as u8), (0x0D7, self.st.bbftune_mode), (0x0CA, 0x22)])?;
        self.calibrate(CAL_TX_BB, uhd_limit(101, 1))?;
        self.w(0x0CA, 0x26) // tuner off
    }

    /// UHD _calibrate_secondary_tx_filter(): corner 5 bbbw, bbbw in
    /// [540 kHz, 20 MHz] (2.7 .. 100 MHz / 5). The RC: R from 100 ohms
    /// doubling until C = 1 / (2 pi corner R) fits the 12 .. 75 pF array
    /// (code C / 1 pF - 12, at most 63).
    fn calibrate_tx_secondary_filter(&mut self, rf_bw: f64) -> Result<(), B::Error> {
        let bbbw = self.bbbw(rf_bw, TX_SECONDARY_BBBW);
        let mhz = bbbw / 1e6;
        let corner = 5.0 * mhz * 2.0 * PI; // rad/us
        let mut res = 100;
        let mut cap = 0;
        for _ in 0..=3 {
            cap = (0.5 + (1.0 / (corner * res as f64 * 1e6)) * 1e12).floor() as i32 - 12;
            if cap <= 63 {
                break;
            }
            res *= 2;
        }
        let cap = cap.min(63);
        let reg0d0 = if mhz * 2.0 <= 9.0 {
            0x59
        } else if mhz * 2.0 <= 24.0 {
            0x56
        } else {
            0x57
        };
        let reg0d1 = match res {
            200 => 0x04,
            400 => 0x03,
            800 => 0x01,
            _ => 0x0C, // 100 ohms (and UHD's fallback)
        };
        self.writes(&[(0x0D2, cap as u8), (0x0D1, reg0d1), (0x0D0, reg0d0)])
    }

    /// UHD _setup_adc(): the 40 ADC settings (0x200 .. 0x227), from the ADC
    /// clock and the rx filter's bandwidth and R, C. UHD: "DO NOT TOUCH THIS
    /// UNLESS YOU KNOW EXACTLY WHAT YOU ARE DOING"; the formulas are ADI's,
    /// kept operation for operation.
    fn setup_adc(&mut self) -> Result<(), B::Error> {
        // the rx filter's bandwidth as tuned: f_bbpll / div x ln 2 / (1.4 x 2 pi), MHz
        let bbbw_mhz = ((self.st.bbpll_freq / 1e6) / self.st.rx_tune_div as f64 * LN_2 / (1.4 * 2.0 * PI)).clamp(0.20, 28.0);
        let [c3_msb, c3_lsb, r2346] = self.read_regs([0x1EB, 0x1EC, 0x1E6])?;
        let (c3_msb, c3_lsb, r2346) = ((c3_msb & 0x3F) as f64, (c3_lsb & 0x7F) as f64, r2346 & 0x07);
        let fsadc = self.st.adc_freq / 1e6;
        // 1 / (2 pi x 1.4 bbbw x R x C), the filter's RC against the corner,
        // derated by 1 % per MHz above 18 MHz
        let r = (18300 * r2346 as i32) as f64;
        let c = 160e-15 * c3_msb + 10e-15 * c3_lsb + 140e-15;
        let rc = if bbbw_mhz < 18.0 {
            1.0 / (1.4 * 2.0 * PI * r * c * (bbbw_mhz * 1e6))
        } else {
            1.0 / (1.4 * 2.0 * PI * r * c * (bbbw_mhz * 1e6) * (1.0 + 0.01 * (bbbw_mhz - 18.0)))
        };
        let scale_res = (1.0 / rc).sqrt();
        let scale_cap = (1.0 / rc).sqrt();
        let scale_snr = if self.st.adc_freq < 80e6 { 1.0 } else { 1.584893192 }; // +2 dB = 10^0.2
        let maxsnr = 4.0; // 640 / 160 (an integer division in UHD)
        let s = (maxsnr * fsadc / 640.0).sqrt().min(1.0);
        let slope = 0.98 + 0.02 * ((640.0 / fsadc) / maxsnr).max(1.0);
        let mut d = [0u8; 40];
        d[3] = 0x24;
        d[4] = 0x24;
        d[7] = c_u8((-0.5 + 80.0 * scale_snr * scale_res * s).floor()).min(124);
        let d7 = d[7] as f64;
        d[8] = c_u8((0.5 + 20.0 * (640.0 / fsadc) * (d7 / 80.0) / (scale_res * scale_cap)).floor());
        d[10] = c_u8((-0.5 + 77.0 * scale_res * s).floor()).min(127);
        let d10 = d[10] as f64;
        d[9] = c_u8((0.8 * d10).floor()).min(127);
        d[11] = c_u8((0.5 + 20.0 * (640.0 / fsadc) * ((d10 / 77.0) / (scale_res * scale_cap))).floor());
        d[12] = c_u8((-0.5 + 80.0 * scale_res * s).floor()).min(127);
        let d12 = d[12] as f64;
        d[13] = c_u8((-1.5 + 20.0 * (640.0 / fsadc) * ((d12 / 80.0) / (scale_res * scale_cap))).floor());
        d[14] = (21 * c_u8((0.1 * 640.0 / fsadc).floor()) as u32) as u8;
        d[15] = c_u8(1.025 * d7).min(127);
        d[16] = c_u8((d[15] as f64 * slope).floor()).min(127);
        d[17] = d[15];
        d[18] = c_u8(0.975 * d10).min(127);
        d[19] = c_u8((d[18] as f64 * slope).floor()).min(127);
        d[20] = d[18];
        d[21] = c_u8(0.975 * d12).min(127);
        d[22] = c_u8((d[21] as f64 * slope).floor()).min(127);
        d[23] = d[21];
        d[24] = 0x2E;
        for k in [25, 28, 31] {
            d[k] = c_u8((128.0 + (63.0 * (fsadc / 640.0)).min(63.0)).floor());
            d[k + 1] = c_u8((63.0 * (fsadc / 640.0) * (0.92 + 0.08 * (640.0 / fsadc))).min(63.0).floor());
        }
        d[27] = c_u8((32.0 * (fsadc / 640.0).sqrt()).min(63.0).floor());
        d[30] = d[27];
        d[33] = c_u8((63.0 * (fsadc / 640.0).sqrt()).min(63.0).floor());
        d[34] = c_u8((64.0 * (fsadc / 640.0).sqrt()).floor()).min(127);
        d[35] = 0x40;
        d[36] = 0x40;
        d[37] = 0x2C;
        for (i, &v) in d.iter().enumerate() {
            self.w(0x200 + i as u16, v)?;
        }
        Ok(())
    }

    // -- calibrations ----------------------------------------------------------------

    /// UHD _calibrate_baseband_dc_offset(): RF DC tracking flag reset (0x18B),
    /// settings, tracking coefficient; UHD checks 101 times, 5 ms apart.
    fn calibrate_bb_dc(&mut self) -> Result<(), B::Error> {
        self.writes(&[(0x18B, 0x83), (0x193, 0x3F), (0x190, 0x0F), (0x194, 0x01)])?;
        self.calibrate(CAL_BB_DC, uhd_limit(101, 5))
    }

    /// UHD _calibrate_rf_dc_offset(): counts by band (below / from 4 GHz),
    /// wait count, tracking off; UHD checks 201 times, 50 ms apart; then RF DC
    /// tracking on.
    fn calibrate_rf_dc(&mut self) -> Result<(), B::Error> {
        let counts = if self.st.lo[0] < 4e9 { [0x32, 0x24, 0x05] } else { [0x28, 0x34, 0x06] };
        self.writes(&[(0x186, counts[0]), (0x187, counts[1]), (0x188, counts[2])])?;
        self.writes(&[(0x185, 0x20), (0x18B, 0x83), (0x189, 0x30)])?;
        self.calibrate(CAL_RF_DC, uhd_limit(201, 50))?;
        self.st.rf_dc_at = self.st.gain_table.map(|band| (self.st.inputsel & 0x3F, band));
        self.w(0x18B, 0x8D)
    }

    /// UHD _calibrate_rx_quadrature(): tone level, gain index, Kexp phase and
    /// amplitude, tx mixer down (0x057), tracking off; the tx LO moved into
    /// the rx passband (rx LO + rx filter bandwidth / 2) for the calibration;
    /// UHD checks 1001 times, 5 ms apart.
    fn calibrate_rx_quadrature(&mut self) -> Result<(), B::Error> {
        self.writes(&[(0x168, 0x03), (0x16E, 0x25), (0x16A, 0x75), (0x16B, 0x95), (0x057, 0x33), (0x169, 0xC0)])?;
        let tx = self.st.lo[1];
        self.tune_lo(Dir::Tx, self.st.lo[0] + self.st.rx_bb_bw / 2.0)?;
        self.calibrate(CAL_RX_QUAD, uhd_limit(1001, 5))?;
        self.w(0x057, 0x30)?; // tx mixers on
        self.tune_lo(Dir::Tx, tx)?;
        Ok(())
    }

    /// Run `f`, a calibration observing through the receive path, with
    /// both rx chains on (0x003 bits 7:6), and for `Dir::Tx` both tx chains
    /// too (0x002 bits 7:6); the chains as they were afterwards. A chain
    /// that is off calibrates nothing: UHD's init and rate change run every
    /// calibration with the four chains on (setup_rates), UHD after 3.15
    /// enables the rx chains around tune()'s RF DC calibration
    /// (2e56d3f858), and the TX quadrature calibration measures its tone
    /// through the rx path (UG-570 p. 13: the tone must lie in the rx
    /// filter). On an error nothing is restored: the chip is then reset
    /// before its next use (`device`).
    /// Only a register with a chain off is written.
    fn with_chains_on(&mut self, dir: Dir, f: impl FnOnce(&mut Self) -> Result<(), B::Error>) -> Result<(), B::Error> {
        let all = CHAIN1 | CHAIN2;
        let mut off: Vec<(u16, u8)> = Vec::with_capacity(2);
        if dir == Dir::Tx && self.st.txfilt & all != all {
            off.push((0x002, self.st.txfilt));
        }
        if self.st.rxfilt & all != all {
            off.push((0x003, self.st.rxfilt));
        }
        for &(reg, filt) in &off {
            self.w(reg, filt | all)?;
        }
        f(self)?;
        self.writes(&off)
    }

    /// UHD _calibrate_tx_quadrature(), in ALERT: tracking off, then TX A and
    /// TX B (0x004 bit 6) each calibrated, the port restored; with every
    /// chain on (`with_chains_on`). Judged, when `need` is `Converge`: the
    /// port in use at the tx LO (0x004 bit 6 on entry), on the tx channels
    /// on; it must converge, ADI's phase search if it did not at UHD's
    /// phase, `Error::TxQuadCal` if none does. Every other calibration is
    /// UHD's one, and the first that missed is recorded
    /// (`tx_quadrature_miss`).
    fn calibrate_tx_quadrature(&mut self, need: Need) -> Result<(), B::Error> {
        self.check(ENSM_STATE, 0x0F, STATE_ALERT)?;
        self.st.tx_quad_miss = None;
        let in_use = self.st.inputsel & 0x40;
        let on = if self.st.channels[1].is_empty() { Channels::BOTH } else { self.st.channels[1] };
        self.with_chains_on(Dir::Tx, |d| {
            d.w(0x169, 0xC0)?;
            let inputsel = d.st.inputsel;
            for port in [d.st.inputsel & 0xBF, d.st.inputsel | 0x40] {
                d.st.inputsel = port;
                d.w(0x004, port)?;
                let judged = need == Need::Converge && port & 0x40 == in_use;
                let status = d.tx_quadrature_routine(on, judged)?;
                if !converged(status, on) {
                    let port = if port & 0x40 != 0 { 'B' } else { 'A' };
                    if judged {
                        return Err(Error::TxQuadCal { port, status });
                    }
                    let why = if need == Need::Report { Unjudged::NothingTransmits } else { Unjudged::OtherPort };
                    d.st.tx_quad_miss.get_or_insert(TxQuadMiss { port, status, why });
                }
            }
            d.st.inputsel = inputsel;
            d.w(0x004, inputsel)?;
            if need == Need::Converge {
                d.st.tx_quad_port = Some(in_use);
            }
            Ok(())
        })
    }

    /// UHD _tx_quadrature_cal_routine(): the calibrated NCO frequency bits
    /// (0x0A3 bits 7:6) copied to the rx NCO (0x0A0) and back into 0x0A3,
    /// the two calibration tones checked against the rx filter, settings,
    /// the calibration (UHD checks 101 times, 10 ms apart). Then, not in
    /// UHD: the status on the tx channels `on`, and if `judged` and not
    /// converged ADI's search over the RX NCO phase (module header,
    /// changes from UHD). The status of the last calibration run.
    fn tx_quadrature_routine(&mut self, on: Channels, judged: bool) -> Result<[u8; 2], B::Error> {
        let nco = self.read_regs([0x0A3])?[0] & 0xC0;
        // 0x0A0: rx NCO frequency bits 6:5, phase offset bits 4:0
        let phase_word = |phase: u8| phase | nco >> 1;
        self.w(0x0A0, phase_word(TX_QUAD_PHASE))?;
        let reg0a3 = self.read_regs([0x0A3])?[0];
        self.w(0x0A3, reg0a3 & 0x3F | nco)?;
        // tone = rate x FIR factor x (NCO + 1) / 32 x 2; the rx filter
        // passes rate / 2, within [200 kHz, 28 MHz]
        let fir = self.st.fir.expect("init sets a rate before any TX quadrature calibration");
        let tone = self.st.rate * fir.factor() as f64 * ((nco >> 6) + 1) as f64 / 32.0 * 2.0;
        let bandwidth = (self.st.rate / 2.0).clamp(0.20e6, 28e6);
        if tone > bandwidth {
            return Err(Error::CalTone { tone, bandwidth });
        }
        self.writes(&[
            (0x0A1, 0x7B), // tracking coefficient
            (0x0A9, 0xFF), // count
            (0x0A2, 0x7F), // Kexp
            (0x0A5, 0x01), // magnitude thresholds
            (0x0A6, 0x01),
            // gain table index giving TIA index 1, LPF index 0 in the band's table
            (0x0AA, if self.st.lo[0] < 1300e6 { 0x22 } else { 0x25 }),
            (0x0A4, 0xF0), // setting count
            (0x0AE, 0x00), // LPF gain index (split mode)
        ])?;
        let limit = uhd_limit(101, 10);
        self.calibrate(CAL_TX_QUAD, limit)?;
        let status = self.tx_quadrature_status()?;
        if !judged || converged(status, on) {
            return Ok(status);
        }
        // ADI ad9361_tx_quad_phase_search: every phase, then the middle of
        // the longest run that converged (circular: 31 is next to 0)
        let mut ok = [false; 32];
        for (phase, ok) in (0..32u8).zip(&mut ok) {
            self.w(0x0A0, phase_word(phase))?;
            self.calibrate(CAL_TX_QUAD, limit)?;
            *ok = converged(self.tx_quadrature_status()?, on);
        }
        match middle_of_longest_run(&ok) {
            Some(phase) => {
                self.w(0x0A0, phase_word(phase))?;
                self.calibrate(CAL_TX_QUAD, limit)?;
                self.tx_quadrature_status()
            }
            None => self.tx_quadrature_status(),
        }
    }

    /// The TX quadrature calibration's outcome per tx channel: 0x0A7 (TX1),
    /// 0x0A8 (TX2), bit 1 LO leakage converged, bit 0 sideband (quadrature)
    /// converged (UG-671 via ADI's ad9361_regs.h REG_QUAD_CAL_STATUS_TX1/2,
    /// TX1_LO_CONV, TX1_SSB_CONV). Both channels are on while it runs
    /// (`with_chains_on`), so both are read, as ADI does with two.
    fn tx_quadrature_status(&mut self) -> Result<[u8; 2], B::Error> {
        self.read_regs([0x0A7, 0x0A8])
    }
}

/// A TX quadrature calibration that did not converge at any RX NCO phase:
/// the port calibrated and 0x0A7 / 0x0A8 (bits 1:0 LO leakage, sideband).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxQuadMiss {
    pub port: char,
    pub status: [u8; 2],
    pub why: Unjudged,
}

/// Why a calibration's miss was not an error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unjudged {
    /// No tx channel on (at bring-up, or a tx LO moved with none on).
    NothingTransmits,
    /// The output port not in use at the tx LO (UHD calibrates both).
    OtherPort,
}

impl std::fmt::Display for TxQuadMiss {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "the TX quadrature calibration of TX port {} did not converge (0x0A7 = {:#04x}, 0x0A8 = {:#04x}; \
                   bits 1:0 LO leakage, sideband); ", self.port, self.status[0], self.status[1])?;
        match self.why {
            Unjudged::NothingTransmits => write!(f, "it ran with nothing transmitting (at bring-up, as UHD runs it, \
                with the transmitter at maximum attenuation; or for a tx LO with no tx channel on): a configuration \
                that turns a tx channel on calibrates again, and that one must converge"),
            Unjudged::OtherPort => write!(f, "port {} is not the one in use at this tx LO (UHD calibrates both; the \
                one in use converged)", self.port),
        }
    }
}

/// UHD's RX NCO phase offset for the TX quadrature calibration, ADI's too
/// when ClkRF = ClkTF and the NCO word is 0 or 3 (ad9361_tx_quad_calib);
/// the search covers the other cases.
const TX_QUAD_PHASE: u8 = 0x15;

/// The LO leakage and sideband calibrations of the tx channels `on`
/// converged (status: 0x0A7 TX1, 0x0A8 TX2).
fn converged(status: [u8; 2], on: Channels) -> bool {
    (0..2).filter(|&k| on.contains(k)).all(|k| status[k] & 0x03 == 0x03)
}

/// The middle of the longest circular run of `true` (ADI ad9361_find_opt
/// over the phases written twice, start + length / 2, mod 32); None if
/// there is none.
fn middle_of_longest_run(ok: &[bool; 32]) -> Option<u8> {
    let (mut best, mut start, mut len) = ((0, 0), 0, 0);
    for i in 0..64 {
        if ok[i % 32] {
            if len == 0 {
                start = i;
            }
            len += 1;
            if len > best.1 {
                best = (start, len);
            }
        } else {
            len = 0;
        }
    }
    (best.1 > 0).then_some(((best.0 + best.1 / 2) % 32) as u8)
}

/// The filter stages (rx 0x003, tx 0x002, without the chain bits) and the
/// FIR factor for `rate`: UHD's _setup_rates bands, with their edges where
/// ADI's clock limits put them (module header, changes from UHD). Each
/// edge is the rate at which the band's ADC (or DAC) clock reaches a limit.
fn filters(rate: f64) -> (u8, u8, Fir) {
    match rate {
        // D 48: ADC 25 .. 37.5 MHz
        r if r < MIN_ADC_CLK / 32.0 => (X3 | HB2 | HB1 | FIR_X4, X3 | HB2 | HB1 | FIR_X4,Fir::X4),
        // D 32: ADC 25 .. 50 MHz
        r if r < MIN_ADC_CLK / 16.0 => (HB3 | HB2 | HB1 | FIR_X4, HB3 | HB2 | HB1 | FIR_X4,Fir::X4),
        // D 16, the DAC at the ADC clock: up to 320 MHz
        r if r <= MAX_DAC_CLK / 16.0 => (HB3 | HB2 | HB1 | FIR_X2, HB3 | HB2 | HB1 | FIR_X2, Fir::X2),
        // D 24, the DAC at half: UHD's band
        r if r < 23e6 => (X3 | HB2 | HB1 | FIR_X2, X3 | HB1 | FIR_X2, Fir::X2),
        // D 16: ADC up to 640 MHz
        r if r <= MAX_ADC_CLK / 16.0 => (HB3 | HB2 | HB1 | FIR_X2, HB2 | HB1 | FIR_X2, Fir::X2),
        // D 12: ADC up to 640 MHz
        r if r <= MAX_ADC_CLK / 12.0 => (X3 | HB1 | FIR_X2, X3 | FIR_X2, Fir::X2),
        // D 8: ADC up to 491.52 MHz
        _ => (HB2 | HB1 | FIR_X2, HB3 | FIR_X2, Fir::X2),
    }
}

/// The fractional-N words nearest to `f x mult / reference` over
/// `modulus`, (N_int, N_frac): N = round(f x mult x modulus / reference),
/// ties up, computed exactly on the binary value of `f` (no floating point
/// rounding, which could misplace N_int at an integer edge), then split so
/// that N_frac < modulus. For `f` a positive normal f64 below 2^52 Hz and
/// the PLLs' small reference, divider and modulus (all products fit in
/// 128 bits: m < 2^53, mult <= 128, modulus < 2^24, reference < 2^27).
fn frac_n(f: f64, mult: u32, reference: u64, modulus: u32) -> (i32, i32) {
    debug_assert!(f.is_normal() && f > 0.0 && f < 4503599627370496.0);
    let bits = f.to_bits();
    let mant = (bits & ((1 << 52) - 1) | 1 << 52) as u128;
    // f = mant / 2^s
    let s = 1075 - (bits >> 52 & 0x7FF) as u32;
    let num = mant * mult as u128 * modulus as u128;
    let den = (reference as u128) << s;
    let n = (2 * num + den) / (2 * den);
    ((n / modulus as u128) as i32, (n % modulus as u128) as i32)
}

/// The tx attenuation word for a gain (dB): 4 x (89.75 - gain), 0.25 dB steps.
fn atten_word(gain: f64) -> u32 {
    ((MAX_TX_GAIN - gain) * 4.0) as u32
}

/// UHD get_num_taps(): the largest multiple of 16 not above `max`, at most
/// 128 (for max >= 16).
fn num_taps(max: usize) -> usize {
    (max / 16).clamp(1, 8) * 16
}

fn check(what: &'static str, value: f64, min: f64, max: f64) -> Result<()> {
    if (min..=max).contains(&value) {
        Ok(())
    } else {
        Err(Error::Range { what, value, min, max })
    }
}

#[cfg(test)]
mod tests {
    use super::mock::{settled, Access, Chip, Mock};
    use super::*;

    #[test]
    fn spi_words_are_uhds() {
        // UHD: write 0x800000 | reg << 8 & 0x3FFF00 | value; read reg << 8
        assert_eq!(spi_write(AdReg::new(0x3F4), 0x1B).get(), 0x80_0000 | 0x3F4 << 8 | 0x1B);
        assert_eq!(spi_read(AdReg::new(0x037)).get(), 0x00_3700);
        assert_eq!(spi_write(AdReg::new(0x3FF), 0xFF).get(), 0x83_FFFF);
    }

    /// An address above 0x3FF was cut to
    /// its low 10 bits in a release build (`reg & 0x3FF`): 0x400 wrote 0x000.
    #[test]
    fn an_address_has_ten_bits() {
        assert_eq!(AdReg::try_new(0x3FF).map(AdReg::get), Some(0x3FF));
        assert_eq!(AdReg::try_new(0x400), None);
        assert!(std::panic::catch_unwind(|| AdReg::new(0x400)).is_err());
    }

    /// Every band edge, and next to it.
    const RATE_EDGES: [f64; 16] = [MIN_RATE, 781_250.0 - 1.0, 781_250.0, 1.5625e6 - 1.0, 1.5625e6, 20e6, 20e6 + 1.0,
                                   23e6 - 1.0, 23e6, 40e6, 40e6 + 1.0, 53_333_333.0, 53_333_334.0, 58e6, 58e6 + 1.0, MAX_RATE];

    /// The clocks of a rate band against ADI's limits (module header): the
    /// broken ones, named. `rxfilt`, `txfilt` are 0x003 and 0x002, `adc` the
    /// ADC clock, `half` whether the DAC runs at half of it.
    fn clock_violations(bbpll: f64, adc: f64, half: bool, rxfilt: u8, txfilt: u8) -> Vec<String> {
        let stage3 = |f: u8| [1.0, 2.0, 3.0, 1.0][(f >> 4 & 3) as usize];
        let hb = |f: u8, bit: u8| if f & bit != 0 { 2.0 } else { 1.0 };
        let dac = if half { adc / 2.0 } else { adc };
        // rx: the outputs of HB3/DEC3, HB2, HB1; tx: the inputs of HB3, HB2, HB1
        let r2 = adc / stage3(rxfilt);
        let r1 = r2 / hb(rxfilt, HB2);
        let clkrf = r1 / hb(rxfilt, HB1);
        let t2 = dac / stage3(txfilt);
        let t1 = t2 / hb(txfilt, HB2);
        let clktf = t1 / hb(txfilt, HB1);
        [
            ("BBPLL low", bbpll >= 715e6 - 71_500.0), // ADI: 715 MHz - 100 ppm
            ("BBPLL high", bbpll <= 1430e6 + 143_000.0),
            ("ADC low", adc >= 25e6),
            ("ADC high", adc <= 640e6),
            ("DAC high", dac <= 320e6),
            ("rx HB3", r2 <= 640e6),
            ("rx HB2", r1 <= 320e6),
            ("rx HB1", clkrf <= 245.76e6),
            ("tx HB3", t2 <= 320e6),
            ("tx HB2", t1 <= 320e6),
            ("tx HB1", clktf <= 160e6),
        ]
        .iter()
        .filter(|(_, ok)| !ok)
        .map(|(what, _)| what.to_string())
        .collect()
    }

    #[test]
    fn rate_bands_keep_adis_clock_limits() {
        let mut d = Chip::init(Mock::settled()).unwrap();
        let mut rates: Vec<f64> = RATE_EDGES.to_vec();
        let mut r = MIN_RATE;
        while r <= MAX_RATE {
            rates.push(r);
            r *= 1.003;
        }
        for &rate in &rates {
            d.on().setup_rates(rate).unwrap();
            let v = clock_violations(d.bbpll_freq, d.adc_freq, d.bbpll & 0x08 != 0, d.rxfilt, d.txfilt);
            assert!(v.is_empty(), "{rate}: {v:?}");
        }
        // negative control: UHD's bands (and its 336 MHz DAC switch) break
        // the limits, at the rates the module header names
        let uhd = |rate: f64| -> (u8, u8) {
            match rate {
                r if r < 0.33e6 => (X3 | HB2 | HB1 | FIR_X4, X3 | HB2 | HB1 | FIR_X4),
                r if r < 0.66e6 => (HB3 | HB2 | HB1 | FIR_X4, HB3 | HB2 | HB1 | FIR_X4),
                r if r <= 20e6 => (HB3 | HB2 | HB1 | FIR_X2, HB3 | HB2 | HB1 | FIR_X2),
                r if r < 23e6 => (X3 | HB2 | HB1 | FIR_X2, X3 | HB1 | FIR_X2),
                r if r < 41e6 => (HB3 | HB2 | HB1 | FIR_X2, HB2 | HB1 | FIR_X2),
                r if r <= 58e6 => (X3 | HB1 | FIR_X2, X3 | FIR_X2),
                _ => (HB2 | HB1 | FIR_X2, HB3 | FIR_X2),
            }
        };
        for (rate, broken) in [(220e3, "BBPLL low"), (1e6, "ADC low"), (40.5e6, "ADC high"), (56e6, "ADC high")] {
            let (rx, tx) = uhd(rate);
            let adc = rate * rate_change(rx) as f64;
            let k = (1..=6).find(|&k| (672e6..=1430e6).contains(&(adc * (1 << k) as f64))).unwrap();
            let v = clock_violations(adc * (1 << k) as f64, adc, adc > 336e6, rx, tx);
            assert!(v.contains(&broken.to_string()), "{rate}: {v:?}");
        }
    }

    #[test]
    fn rate_bands_keep_tx_and_rx_rates_equal() {
        // for every band: D_rx as UHD's divfactor, and D_tx = D_rx with the DAC
        // at the ADC clock, D_rx / 2 with the DAC at half of it
        let mut rate = MIN_RATE;
        while rate <= MAX_RATE {
            let mut d = Chip::init(Mock::settled()).unwrap();
            d.on().setup_rates(rate).unwrap();
            let (d_rx, d_tx) = (rate_change(d.rxfilt), rate_change(d.txfilt));
            let half = d.bbpll & 0x08 != 0;
            assert_eq!(half, d.adc_freq > DAC_MAX, "{rate}");
            assert_eq!(d_tx * if half { 2 } else { 1 }, d_rx, "{rate}");
            // within half a BBPLL step: 40 MHz / 2088960 / 2^k / 2
            let step = BB_REF / BB_MOD as f64 / (1 << (d.bbpll & 7)) as f64;
            assert!((d.adc_freq - rate * d_rx as f64).abs() <= step / 2.0, "{rate}");
            assert!((d.rate - rate).abs() <= step / 2.0 / d_rx as f64, "{rate}: {}", d.rate);
            rate *= 1.07;
        }
        for rate in RATE_EDGES {
            let mut d = Chip::init(Mock::settled()).unwrap();
            d.on().setup_rates(rate).unwrap();
            let half = d.bbpll & 0x08 != 0;
            assert_eq!(rate_change(d.txfilt) * if half { 2 } else { 1 }, rate_change(d.rxfilt), "{rate}");
        }
    }

    /// Two clock-tree rules no band may break:
    /// tx INT3 runs exactly when rx DEC3 does, "so the clocks are properly
    /// aligned" (UG-570 p. 32); and DATA_CLK (f_s for 1R1T, 2 f_s for 2R2T,
    /// UG-570 Table 48) is a clock of the tree, f_adc / i for i in 1 .. 3 or
    /// R2 / 2^i for i in 1 .. 4 (ADI ad9361_validate_trx_clock_chain).
    #[test]
    fn rate_bands_pair_int3_with_dec3_and_derive_data_clk() {
        let mut rates: Vec<f64> = RATE_EDGES.to_vec();
        let mut r = MIN_RATE;
        while r <= MAX_RATE {
            rates.push(r);
            r *= 1.01;
        }
        for rate in rates {
            let (rx, tx, _) = filters(rate);
            assert_eq!(rx >> 4 & 3 == 2, tx >> 4 & 3 == 2, "{rate}: rx {rx:#04x}, tx {tx:#04x}");
            // in exact ratios to the rate: f_adc = D_rx x f_s, R2 = f_adc / stage 3
            let d_rx = rate_change(rx);
            let stage3 = [1, 2, 3, 1][(rx >> 4 & 3) as usize];
            for data_clk in [1, 2] {
                let from_adc = (1..=3).any(|i| d_rx == data_clk * i);
                let from_r2 = (1..=4).any(|i| d_rx == data_clk * stage3 * (1 << i));
                assert!(from_adc || from_r2, "{rate}: DATA_CLK {data_clk} f_s, D_rx {d_rx}");
            }
        }
    }

    #[test]
    fn rf_pll_lock_is_polled() {
        // UHD's 2 ms wait, then the lock bit polled for up to PLL_LOCK_MS
        let mut m = Mock::settled();
        let mut d = Chip::init(&mut m).unwrap();
        d.bus.log.clear();
        d.on().uhd_set_lo(Dir::Tx, 2.4e9).unwrap();
        let log = &d.bus.log;
        let at = log.iter().position(|a| *a == Access::Read { reg: 0x287, value: 0x02 }).unwrap();
        assert_eq!(log[at - 1], Access::Wait { us: 2000 });
        assert_eq!(log[at + 1], Access::Poll { mask: 0x02, want: 0x02, ms: PLL_LOCK_MS, ok: true });
    }

    #[test]
    fn realisable_bandwidths_reach_every_filter_exactly() {
        assert_eq!((MIN_RX_BANDWIDTH, MAX_RX_BANDWIDTH, MIN_TX_BANDWIDTH, MAX_TX_BANDWIDTH), (0.8e6, 56e6, 1.08e6, 40e6));
        let mut d = Chip::init(Mock::settled()).unwrap();
        d.on().uhd_set_rate(MAX_RATE).unwrap();
        let filters = [[RX_BB_BBBW, RX_TIA_BBBW], [TX_BB_BBBW, TX_SECONDARY_BBBW]];
        let limits = [(MIN_RX_BANDWIDTH, MAX_RX_BANDWIDTH), (MIN_TX_BANDWIDTH, MAX_TX_BANDWIDTH)];
        for (filters, (min, max)) in filters.into_iter().zip(limits) {
            for bw in [min, (min + max) / 2.0, max] {
                assert!(filters.iter().all(|&f| d.on().bbbw(bw, f) == bw / 2.0), "{bw}");
            }
            // negative control: just outside, some filter is clamped
            for bw in [min - 1.0, max + 1.0] {
                assert!(filters.iter().any(|&f| d.on().bbbw(bw, f) != bw / 2.0), "{bw}");
            }
        }
        // and the rate clips: a bandwidth above it is not set as asked
        d.on().uhd_set_rate(10e6).unwrap();
        assert_eq!(d.on().bbbw(10e6, RX_TIA_BBBW), 5e6);
        assert_ne!(d.on().bbbw(10e6 + 2.0, RX_TIA_BBBW), (10e6 + 2.0) / 2.0);
    }

    /// A typed call is the UHD-parity call on its
    /// exact f64, so the golden traces hold for typed callers. Two chips
    /// take the same requests, one by the typed method and one by the f64
    /// one: after every request the accesses are the same. And what the
    /// typed call returns is exact: the LO is the words nearest the request
    /// (worked out here in integers, ties up), the rate what the BBPLL words
    /// and the decimation written to the registers make. Requests: every LO
    /// of the shipped configurations, every port, gain-table and VCO
    /// divider edge +-3 Hz, a spread over the range; every rate band edge;
    /// every gain index and every attenuation on both channels.
    #[test]
    fn typed_calls_are_the_uhd_calls() {
        let (mut typed, mut uhd) = (Chip::init(Mock::settled()).unwrap(), Chip::init(Mock::settled()).unwrap());
        let same = |what: String, typed: &mut Chip, uhd: &mut Chip| {
            let (t, u) = (std::mem::take(&mut typed.bus.log), std::mem::take(&mut uhd.bus.log));
            assert!(!t.is_empty() || what.contains("again"), "{what}: no access");
            assert_eq!(t, u, "{what}");
        };
        same("init".into(), &mut typed, &mut uhd);

        // the LOs
        let mut los: Vec<u64> = Vec::new();
        let examples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
        let mut files = vec![examples.join("config.toml")];
        for dir in ["amateur", "cellular"] {
            files.extend(std::fs::read_dir(examples.join(dir)).unwrap().map(|e| e.unwrap().path()));
        }
        for f in files.iter().filter(|f| f.extension().is_some_and(|e| e == "toml")) {
            let c = crate::config::RadioConfig::parse(&std::fs::read_to_string(f).unwrap()).unwrap();
            los.extend(c.rx().map(|r| r.lo().get()).into_iter().chain(c.tx().map(|t| t.lo().get())));
        }
        assert!(los.len() >= 14, "{} shipped LOs (13 files, one with a tx LO)", los.len());
        let divider_edges = (0..7).map(|k| 6_000_000_000u64 >> (k + 1));
        let edges = [RX_PORT_B_FROM, RX_PORT_A_FROM, TX_PORT_A_FROM, 1_300_000_000, 4_000_000_000].into_iter().chain(divider_edges);
        for e in edges {
            los.extend((e - 3..=e + 3).filter(|f| (MIN_LO as u64..=MAX_LO as u64).contains(f)));
        }
        los.extend([MIN_LO as u64, MAX_LO as u64]);
        let mut x = 0x2545_F491_4F6C_DD1Du64;
        for _ in 0..200 {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            los.push(MIN_LO as u64 + x % (MAX_LO as u64 - MIN_LO as u64 + 1));
        }
        let mut last = [0u64; 2];
        for &f in &los {
            for dir in [Dir::Rx, Dir::Tx] {
                let r = typed.on().set_lo(dir, LoHz::new(f).unwrap()).unwrap();
                let lo = uhd.on().uhd_set_lo(dir, f as f64).unwrap();
                let again = if f.abs_diff(last[dir as usize]) < 1 { " again" } else { "" };
                same(format!("{dir:?} LO {f}{again}"), &mut typed, &mut uhd);
                if again.is_empty() {
                    // the words nearest f: VCO = f 2^(k + 1) in [6, 12] GHz
                    let k = (0..=6u32).find(|k| (6_000_000_000..=12_000_000_000).contains(&(f << (k + 1)))).unwrap();
                    let (num, den) = (f as u128 * (2u128 << k) * RF_MOD as u128, RF_REF as u128);
                    let n = (2 * num + den) / (2 * den);
                    assert_eq!(r, Reached::new(RF_REF as u128 * n, RF_MOD as u64 * (2u64 << k)), "{dir:?} LO {f}");
                    assert!((r.to_f64() - lo).abs() < 1e-5, "{dir:?} LO {f}: {} against {lo}", r.to_f64());
                }
                last[dir as usize] = f;
            }
        }

        // the rates (the edges are whole hertz)
        for rate in RATE_EDGES {
            let r = typed.on().set_rate(RateHz::new(rate as u64).unwrap()).unwrap();
            let reached = uhd.on().uhd_set_rate(rate).unwrap();
            same(format!("rate {rate}"), &mut typed, &mut uhd);
            let regs = typed.bus.regs;
            let [rxfilt, bbpll, f2, f1, f0, nint] = [0x003, 0x00A, 0x041, 0x042, 0x043, 0x044].map(|a| regs[a]);
            let n = nint as u128 * BB_MOD as u128 + ((f2 as u128) << 16 | (f1 as u128) << 8 | f0 as u128);
            let den = BB_MOD as u64 * (1 << (bbpll & 7)) * rate_change(rxfilt) as u64;
            assert_eq!(r, Reached::new(BB_REF as u128 * n, den), "rate {rate}: the registers' rate");
            assert!((r.to_f64() - reached).abs() <= reached * 1e-15, "rate {rate}: {} against {reached}", r.to_f64());
        }

        // the gains
        for ch in Ch::ALL {
            for i in 0..=76 {
                typed.on().set_rx_gain(ch, RxGainIndex::new(i).unwrap()).unwrap();
                uhd.on().uhd_set_gain(Dir::Rx, ch.index(), i as f64).unwrap();
                same(format!("rx {ch:?} gain index {i}"), &mut typed, &mut uhd);
            }
            for w in (0..=359).rev() {
                typed.on().set_tx_atten(ch, TxAtten::new(w).unwrap()).unwrap();
                uhd.on().uhd_set_gain(Dir::Tx, ch.index(), MAX_TX_GAIN - w as f64 / 4.0).unwrap();
                same(format!("tx {ch:?} attenuation word {w}"), &mut typed, &mut uhd);
            }
        }
    }

    /// The product id: product 0x08 in bits 7:3, any revision.
    #[test]
    fn any_revision_is_an_ad9361() {
        for v in 0x08..=0x0F {
            assert_eq!(ProductId::parse(v).map(ProductId::revision).ok(), Some(v & 7));
        }
        for v in [0x00, 0x07, 0x10, 0x48, 0xFA] {
            assert!(matches!(ProductId::parse(v), Err(Error::ProductId(p)) if p == v & 0xF8), "{v:#04x}");
        }
        let rev3 = |reg, regs: &[u8; 1024]| if reg == 0x037 { 0x0B } else { settled(reg, regs) };
        assert!(Chip::init(Mock::new(rev3)).is_ok(), "revision 3 brought up");
    }

    #[test]
    fn rates_reach_valid_firs() {
        // every rate band, at and next to its edges, programs a FIR set of
        // as many taps as its clocks allow: the table's choice is never
        // fewer (x4: 128 at D 32 and 48; x2: 64 at the least)
        for rate in RATE_EDGES {
            let mut d = Chip::init(Mock::settled()).unwrap();
            d.on().setup_rates(rate).unwrap();
            let (adc, fir) = (d.adc_freq, d.fir.unwrap());
            let dac = if d.bbpll & 0x08 != 0 { adc / 2.0 } else { adc };
            for clock in [dac, adc] {
                let max = num_taps(16 * (clock / d.rate + 0.5) as usize);
                assert_eq!(tables::fir(fir, max).len(), max, "rate {rate}: {fir:?} at {max} taps");
            }
        }
    }

    #[test]
    fn lo_formula_lands_within_half_a_step() {
        // f_lo within half a fractional step of the request, on either side:
        // 80 MHz / 8388593 / div / 2 (UHD 3.15: up to a step below)
        let mut d = Chip::init(Mock::settled()).unwrap();
        for f in [MIN_LO, 100e6, 433.92e6, 2.4e9, 5.8e9, MAX_LO] {
            let lo = d.on().tune_lo(Dir::Rx, f).unwrap();
            let div = (2 << (d.vcodivs & 0x0F)) as f64;
            assert!((f - lo).abs() <= RF_REF / RF_MOD as f64 / div / 2.0 + 1e-6, "{f}: {lo}");
        }
        assert!(matches!(d.on().tune_lo(Dir::Rx, 6.001e9), Err(Error::Range { .. })));
    }

    /// `f` as the exact binary fraction an f64 holds: (m, s) with
    /// f = m / 2^s (s >= 0 for every f below 2^52).
    fn exact(f: f64) -> (i128, u32) {
        assert!(f.is_finite() && f > 0.0 && f < 4503599627370496.0);
        let bits = f.to_bits();
        let exp = (bits >> 52 & 0x7FF) as i32;
        let mant = bits & ((1 << 52) - 1) | if exp == 0 { 0 } else { 1 << 52 };
        let e = exp.max(1) - 1075;
        assert!(e < 0);
        (mant as i128, (-e) as u32)
    }

    /// The law of a fractional-N synthesizer: the word N (integer and
    /// fraction over `modulus` as one number) puts reference x N / (modulus
    /// x div) nearest to the request `f`: no neighbour N - 1, N + 1 is
    /// nearer. Exact: |reference x N x 2^s - m x modulus x div| compared
    /// in integers (f = m / 2^s), nothing rounded.
    fn assert_nearest(f: f64, n: i128, div: i128, reference: i128, modulus: i128) {
        let (m, s) = exact(f);
        let target = m * modulus * div;
        let dist = |n: i128| (reference * n * (1i128 << s) - target).abs();
        assert!(dist(n) <= dist(n - 1) && dist(n) <= dist(n + 1),
                "{f} Hz (div {div}): N = {n} at distance {}, N - 1: {}, N + 1: {}", dist(n), dist(n - 1), dist(n + 1));
    }

    /// Requests: a grid over [lo, hi], its octave edges (where the divider
    /// changes) and the points next to them, integer-N points and their
    /// neighbours, and random points with fractional hertz.
    fn requests(lo: f64, hi: f64, step: f64, edges: &[f64], integer_step: f64) -> Vec<f64> {
        let mut out = Vec::new();
        let mut f = lo;
        while f <= hi {
            out.push(f);
            f += step;
        }
        for &e in edges {
            out.extend([e, e.next_up(), e.next_down(), e + 0.5, e - 0.5, e + 1e-3, e - 1e-3]);
        }
        let mut f = (lo / integer_step).ceil() * integer_step;
        while f <= hi {
            out.extend([f, f + 0.01, f - 0.01]);
            f += integer_step * 997.0;
        }
        let mut x: u64 = 0x9E37_79B9_7F4A_7C15;
        for _ in 0..20_000 {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            out.push(lo + (hi - lo) * (x >> 11) as f64 / (1u64 << 53) as f64);
        }
        out.retain(|&f| (lo..=hi).contains(&f));
        out
    }

    /// The RF synthesizer's words are the
    /// nearest to the request, for every LO in 70 MHz .. 6 GHz, against the
    /// exact reference above (UHD 3.15 truncated the fraction: 0 .. 1 step
    /// low; floating point could also misplace N_int at an integer edge).
    /// The divider is the one putting the VCO in 6 .. 12 GHz, the frequency
    /// reported is the words' to within floating point.
    #[test]
    fn rf_pll_words_are_the_nearest_to_the_request() {
        let mut d = Chip::init(Mock::settled()).unwrap();
        let edges = [93.75e6, 187.5e6, 375e6, 750e6, 1.5e9, 3e9, MIN_LO, MAX_LO];
        let fs = requests(MIN_LO, MAX_LO, 997_331.0, &edges, RF_REF / 64.0);
        assert!(fs.len() > 25_000);
        for f in fs {
            for dir in [Dir::Rx, Dir::Tx] {
                let lo = d.on().tune_lo(dir, f).unwrap();
                let o = 0x40 * dir as usize;
                let r = &d.bus.regs;
                let nfrac = r[0x233 + o] as i128 | (r[0x234 + o] as i128) << 8 | (r[0x235 + o] as i128) << 16;
                let nint = r[0x231 + o] as i128 | ((r[0x232 + o] & 0x07) as i128) << 8;
                let k = r[0x005] >> (4 * dir as u8) & 0x0F;
                let div = 2i128 << k;
                assert!(nfrac < RF_MOD as i128, "{f}: fraction {nfrac}");
                assert!((RF_VCO_MIN..=RF_VCO_MAX).contains(&(f * div as f64)) && (k == 0 || f * ((div / 2) as f64) < RF_VCO_MIN), "{f}: divider {div}");
                let n = nint * RF_MOD as i128 + nfrac;
                assert_nearest(f, n, div, RF_REF as i128, RF_MOD as i128);
                let words = RF_REF * n as f64 / RF_MOD as f64 / div as f64;
                assert!((lo - words).abs() <= 1e-5, "{f}: reported {lo}, the words' {words}");
                d.bus.log.clear();
            }
        }
    }

    /// The same law for the BBPLL: the ADC clock's words nearest to the
    /// clock asked for, over the ADC range.
    #[test]
    fn bbpll_words_are_the_nearest_to_the_request() {
        let mut d = Chip::init(Mock::settled()).unwrap();
        let edges = [BB_VCO_MIN / 32.0, BB_VCO_MAX / 32.0, BB_VCO_MIN / 16.0, BB_VCO_MAX / 8.0, BB_VCO_MAX / 4.0, BB_VCO_MAX / 2.0, 491.52e6, 245.76e6];
        let fs = requests(MIN_ADC_CLK, MAX_ADC_CLK, 99_991.0, &edges, BB_REF / 64.0);
        for f in fs {
            d.staged.adc = None;
            let adc = d.on().adc_clock(f).unwrap();
            let r = &d.bus.regs;
            let nfrac = r[0x043] as i128 | (r[0x042] as i128) << 8 | (r[0x041] as i128) << 16;
            let nint = r[0x044] as i128;
            let div = 1i128 << (d.bbpll & 7);
            assert!(nfrac < BB_MOD as i128, "{f}: fraction {nfrac}");
            let n = nint * BB_MOD as i128 + nfrac;
            assert_nearest(f, n, div, BB_REF as i128, BB_MOD as i128);
            let words = BB_REF * n as f64 / BB_MOD as f64 / div as f64;
            assert!((adc - words).abs() <= 1e-6, "{f}: reported {adc}, the words' {words}");
            d.bus.log.clear();
        }
    }

    /// The rate read back from the registers is the rate `set_rate`
    /// reached, over every rate band (edges included) and rates that are no
    /// whole kS/s; and a chip that holds no rate gives none.
    /// The rx read-back a recording carries is what the driver set: the
    /// LO bit for bit (the same words and arithmetic), the gains, and the
    /// bandwidth to the registers' 7.8125 kHz step (x 2).
    #[test]
    fn the_rx_read_back_is_what_was_set() {
        let mut d = Chip::init(Mock::settled()).unwrap();
        let back = |d: &mut Chip| { let r = &d.bus.regs; rx_from_registers(RX_REGS.map(|a| r[a.get() as usize])).unwrap() };
        for f in [MIN_LO, 93.75e6, 433.92e6, 806e6, 1.5e9, 2.45e9, 3.611e9, 5.8e9, MAX_LO, 1_234_567_891.0] {
            let lo = d.on().tune_lo(Dir::Rx, f).unwrap();
            assert_eq!(back(&mut d).lo_hz, lo, "{f}");
            // the tx synthesizer is another one: the rx read-back keeps
            d.on().tune_lo(Dir::Tx, (f + 10e6).min(MAX_LO - 1e6)).unwrap();
            assert_eq!(back(&mut d).lo_hz, lo, "{f} after a tx tune");
        }
        for (g0, g1) in [(0.0, 76.0), (60.0, 31.0)] {
            d.on().uhd_set_gain(Dir::Rx, 0, g0).unwrap();
            d.on().uhd_set_gain(Dir::Rx, 1, g1).unwrap();
            assert_eq!(back(&mut d).gain_db, [g0, g1]);
        }
        d.on().uhd_set_rate(61.44e6).unwrap();
        for bw in [1e6, 5e6, 20e6, 30.72e6, 56e6] {
            let set = d.on().set_bandwidth(Dir::Rx, bw).unwrap();
            let got = back(&mut d).bandwidth_hz;
            assert!((got - set).abs() <= 2.0 * 7812.5, "{bw}: set {set}, read back {got}");
        }
        assert_eq!(rx_from_registers([0; 10]), None, "a chip in reset");
    }

    #[test]
    fn the_rate_read_back_is_the_rate_reached() {
        let mut d = Chip::init(Mock::settled()).unwrap();
        let edges = [MIN_RATE, MIN_ADC_CLK / 32.0, MIN_ADC_CLK / 16.0, MAX_DAC_CLK / 16.0, 23e6, MAX_ADC_CLK / 16.0, MAX_ADC_CLK / 12.0, MAX_RATE];
        let mut rates: Vec<f64> = (0..62).map(|k| MIN_RATE + k as f64 * 999_983.0).filter(|&r| r <= MAX_RATE).collect();
        for e in edges {
            rates.extend([e, e - 1.0, e + 1.0, e + 0.5].into_iter().filter(|r| (MIN_RATE..=MAX_RATE).contains(r)));
        }
        rates.extend([1_000_500.0, 7_654_321.0, 12_500_623.0, 30.72e6]);
        for &rate in &rates {
            let reached = d.on().uhd_set_rate(rate).unwrap();
            let r = &d.bus.regs;
            let back = rate_from_registers(RATE_REGS.map(|a| r[a.get() as usize])).unwrap();
            assert!((back - reached).abs() <= 1e-15 * reached, "{rate}: reached {reached}, read back {back}");
            d.bus.log.clear();
        }
        assert!(rates.len() > 80, "{} rates", rates.len());
        assert_eq!(rate_from_registers([0; 7]), None, "a chip in reset");
    }

    #[test]
    fn init_ends_in_fdd_at_maximum_attenuation() {
        let mut m = Mock::settled();
        Chip::init(&mut m).unwrap();
        assert_eq!(m.regs[0x014], TO_FDD);
        // 359 = 4 x 89.75, set before the FDD write
        assert_eq!([m.regs[0x073], m.regs[0x074], m.regs[0x075], m.regs[0x076]], [0x67, 0x01, 0x67, 0x01]);
        let fdd = m.log.iter().position(|a| *a == Access::Write { reg: 0x014, value: TO_FDD }).unwrap();
        let atten = m.log.iter().position(|a| *a == Access::Write { reg: 0x073, value: 0x67 }).unwrap();
        assert!(atten < fdd);
        // and nothing writes 0 dB attenuation
        assert!(!m.log.iter().any(|a| matches!(a, Access::Write { reg: 0x073..=0x076, value: 0 })));
    }

    #[test]
    fn a_chain_set_runs_the_tx_calibration_and_leaves_tracking_to_the_plan() {
        // the driver stays UHD's: the calibration turns RX IQ tracking off
        // (0x169 = 0xC0) and the chains function does not turn it back on;
        // the plan does, after this (Device::apply, measured 49 vs 79 dB IRR)
        let mut m = Mock::settled();
        let before;
        {
            let mut d = Chip::init(&mut m).unwrap();
            d.on().uhd_set_rate(30.72e6).unwrap();
            before = d.bus.log.len();
            d.on().set_channels(Channels::BOTH, Channels::BOTH).unwrap();
        }
        let wrote: Vec<u8> = m.log[before..].iter().filter_map(|a| match a {
            Access::Write { reg: 0x169, value } => Some(*value),
            _ => None,
        }).collect();
        assert!(wrote.contains(&0xC0), "the calibration disabled tracking: {wrote:?}");
        assert_ne!(wrote.last(), Some(&0xCF), "the chains function must not re-enable it: {wrote:?}");

        // and the explicit step does
        let mut m = Mock::settled();
        {
            let mut d = Chip::init(&mut m).unwrap();
            d.on().enable_rx_iq_tracking().unwrap();
        }
        assert_eq!(m.regs[0x169], 0xCF);
    }

    /// The transmit attenuation the chip applies, per channel, as a write
    /// log drives it, under the worst reading of UG-570 p. 55 and UG-671
    /// (0x07C bit 6 "Immediately Update TPC Atten", 0x077 bit 6 "Mask Clr
    /// Atten Update"):
    /// - while 0x07C bit 6 is set, a write to an attenuation register
    ///   (0x073 .. 0x076) takes effect at once: the word applied is then
    ///   what the two registers hold, half old, half new;
    /// - a write of 0x07C with bit 6 set applies both channels' words;
    /// - the bit stays set until 0x07C is written with it clear (whether
    ///   the chip clears it itself after an update is not relied on);
    /// - a write sending the ENSM to FDD (0x014 bit 5) applies the words
    ///   (the update "at the next ALERT cycle").
    ///
    /// The chip's reset state is taken at its worst too: immediate update on.
    struct Tpc {
        immediate: bool,
        regs: [u8; 4],
        applied: [u16; 2],
    }

    impl Tpc {
        fn new() -> Tpc {
            Tpc { immediate: true, regs: [0; 4], applied: [0; 2] }
        }

        fn words(&self) -> [u16; 2] {
            [0, 1].map(|c| (self.regs[2 * c] as u16) | ((self.regs[2 * c + 1] as u16 & 1) << 8))
        }

        /// One access; the words applied after it.
        fn step(&mut self, a: &Access) -> [u16; 2] {
            if let Access::Write { reg, value } = *a {
                match reg {
                    0x073..=0x076 => {
                        self.regs[(reg - 0x073) as usize] = value;
                        if self.immediate {
                            self.applied = self.words();
                        }
                    }
                    0x07C => {
                        self.immediate = value & 0x40 != 0;
                        if self.immediate {
                            self.applied = self.words();
                        }
                    }
                    ENSM_CTRL if value & 0x20 != 0 => self.applied = self.words(),
                    _ => {}
                }
            }
            self.applied
        }
    }

    /// A tx gain change never passes
    /// through less attenuation than the lesser of the old and the new, on
    /// either channel, for every (old, new) pair of attenuation words; and
    /// it takes effect. UHD 3.15's order (0x077 = 0x07C = 0x40, then the low
    /// byte, then bit 8) applied 0x0EF -> 0x100 as 0x000 on the way: 0 dB
    /// attenuation, full power, for one SPI write.
    #[test]
    fn tx_attenuation_changes_are_monotone_safe() {
        let mut m = Mock::settled();
        let mut d = Chip::init(&mut m).unwrap();
        let mut tpc = Tpc::new();
        for a in &d.bus.log {
            tpc.step(a);
        }
        d.bus.log.clear();
        let gain = |word: u16| MAX_TX_GAIN - word as f64 / 4.0;
        let mut now = tpc.applied;
        for channel in 0..2 {
            for old in 0..=359u16 {
                for new in 0..=359u16 {
                    for to in [old, new] {
                        d.on().uhd_set_gain(Dir::Tx, channel, gain(to)).unwrap();
                        let mut want = now;
                        want[channel] = to;
                        let log = std::mem::take(&mut d.bus.log);
                        for a in &log {
                            let applied = tpc.step(a);
                            for c in 0..2 {
                                let floor = now[c].min(want[c]);
                                assert!(applied[c] >= floor,
                                        "tx{c}: {:#05x} -> {:#05x} applied {:#05x} at {a:?} in {log:?}",
                                        now[c], want[c], applied[c]);
                            }
                        }
                        assert_eq!(tpc.applied, want, "the new attenuation applied: {log:?}");
                        now = want;
                    }
                }
            }
        }
    }

    /// A chip whose TX quadrature calibration converges (0x0A7, 0x0A8 bits
    /// 1:0 = LO leakage, sideband) only at the RX NCO phases (0x0A0 bits
    /// 4:0) in `good`.
    fn converging_at(good: &'static [u8]) -> Mock {
        Mock::new(move |reg, regs| match reg {
            0x0A7 | 0x0A8 => if good.contains(&(regs[0x0A0] & 0x1F)) { 0x03 } else { 0x02 },
            _ => mock::settled(reg, regs),
        })
    }

    /// The RX NCO phase of each TX quadrature calibration started, in order.
    fn tx_quad_phases(log: &[Access]) -> Vec<u8> {
        let mut phase = None;
        let mut out = Vec::new();
        for a in log {
            match *a {
                Access::Write { reg: 0x0A0, value } => phase = Some(value & 0x1F),
                Access::Write { reg: CAL_CTRL, value: CAL_TX_QUAD } => out.push(phase.expect("0x0A0 before the calibration")),
                _ => {}
            }
        }
        out
    }

    /// The TX quadrature calibration's
    /// done bit says it finished, not that it converged; 0x0A7 / 0x0A8 bits
    /// 1:0 do (UG-671 via ADI's ad9361_regs.h: Tx1/Tx2 LO Conv, SSB Conv).
    /// ADI's ad9361_tx_quad_calib reads them and, on a failure, calibrates
    /// at each of the 32 RX NCO phases and keeps the middle of the longest
    /// converging run (ad9361_tx_quad_phase_search).
    #[test]
    fn tx_quadrature_convergence_is_read_and_searched_for() {
        // converging at UHD's phase 0x15: one calibration per port
        let mut m = Mock::settled();
        Chip::init(&mut m).unwrap();
        assert_eq!(tx_quad_phases(&m.log), [0x15, 0x15]);
        let status_reads = m.log.iter().filter(|a| matches!(a, Access::Read { reg: 0x0A7 | 0x0A8, value: 0x03 })).count();
        assert_eq!(status_reads, 4, "both channels' status, after each port's calibration");
        // converging at phases 8 ..= 12 only, a configuration transmitting
        // on port B (2.45 GHz): port A once (not in use), then port B:
        // UHD's phase, the 32, then the middle
        let on_port_b = |m: &mut Mock| {
            let mut d = Chip::init(m).unwrap();
            d.on().set_channels(Channels::CH0, Channels::NONE).unwrap();
            d.on().uhd_set_lo(Dir::Tx, 2.45e9).unwrap();
            d.bus.log.clear();
            d.on().set_channels(Channels::CH0, Channels::CH0).unwrap();
            tx_quad_phases(&d.bus.log)
        };
        let mut m = converging_at(&[8, 9, 10, 11, 12]);
        let search: Vec<u8> = std::iter::once(0x15).chain(0..32).chain([10]).collect();
        assert_eq!(on_port_b(&mut m), [vec![0x15], search].concat());
        // the port restored after: B's phase is the chip's
        assert_eq!(m.regs[0x0A0] & 0x1F, 10);
        // the run may wrap from 31 to 0
        let mut m = converging_at(&[29, 30, 31, 0, 1]);
        on_port_b(&mut m);
        assert_eq!(m.regs[0x0A0] & 0x1F, 31);
    }

    /// A chip whose TX quadrature calibration converges at UHD's phase
    /// once `converges` is set, and at no phase before.
    fn converging_when(converges: &std::rc::Rc<std::cell::Cell<bool>>) -> Mock {
        let c = converges.clone();
        Mock::new(move |reg, regs| match reg {
            0x0A7 | 0x0A8 => if c.get() { 0x03 } else { 0x02 },
            _ => mock::settled(reg, regs),
        })
    }

    /// On the board the TX quadrature calibration
    /// at bring-up never converges (0x0A7 = 0xfc, also with the old
    /// host), while a transmitting configuration's own one does (0xd3 /
    /// 0x9b). 9081820 made the bring-up one fatal, so every apply failed
    /// before its configuration was reached. UHD runs it there
    /// (initialize() ends with set_active_chains(true, false, false,
    /// false), which calibrates for TX1: ad9361_device.cpp:1818, :2036),
    /// so it runs; nothing at bring-up depends on it, so its failure is
    /// recorded for the caller to report, not fatal. So is one for a tx LO
    /// with no tx channel on.
    #[test]
    fn a_calibration_nothing_transmits_with_is_reported_not_fatal() {
        let converges = std::rc::Rc::new(std::cell::Cell::new(false));
        let mut d = Chip::init(converging_when(&converges)).expect("bring-up is not refused");
        let miss = TxQuadMiss { port: 'A', status: [0x02, 0x02], why: Unjudged::NothingTransmits };
        assert_eq!(d.tx_quadrature_miss(), Some(miss), "the first port that missed, recorded");
        // a receive-only configuration: no tx channel, its tx LO moved
        d.on().set_channels(Channels::CH0, Channels::NONE).unwrap();
        d.on().uhd_set_lo(Dir::Tx, 2.45e9).expect("no tx channel on: reported");
        assert_eq!(d.tx_quadrature_miss(), Some(miss));
        // a transmitting one whose calibration converges: nothing missed
        converges.set(true);
        d.on().set_channels(Channels::CH0, Channels::CH0).unwrap();
        assert_eq!(d.tx_quadrature_miss(), None);
    }

    /// A chip whose TX quadrature calibration converges on the tx output
    /// ports (0x004 bit 6: 1 B, 0 A) and channels (0x0A7 TX1, 0x0A8 TX2)
    /// given, and on no other.
    fn converging_on(ports: &'static [char], channels: &'static [usize]) -> Mock {
        Mock::new(move |reg, regs| {
            let port = if regs[0x004] & 0x40 != 0 { 'B' } else { 'A' };
            match reg {
                0x0A7 | 0x0A8 => if ports.contains(&port) && channels.contains(&((reg - 0x0A7) as usize)) { 0x03 } else { 0x02 },
                _ => mock::settled(reg, regs),
            }
        })
    }

    /// On the board, rf_tone (ch0 each way, LO 2.45 GHz): TX port A
    /// missed (0x0A7 = 0xfc) while port B converged, and the apply failed.
    /// Below 2.5 GHz the board transmits on port B: A is calibrated
    /// because UHD calibrates both, but nothing transmits through it. What
    /// must converge is the port in use, on the tx channels that are on;
    /// the rest is recorded. The peeks that showed the old host
    /// converging (0xc7 / 0x9b) read port B's result, the last one run.
    #[test]
    fn only_the_port_and_channels_in_use_must_converge() {
        // as every plan: tx off, the LO, then the channels on
        let mut d = Chip::init(converging_on(&['B'], &[0, 1])).unwrap();
        d.on().set_channels(Channels::CH0, Channels::NONE).unwrap();
        d.on().uhd_set_lo(Dir::Tx, 2.45e9).unwrap();
        d.on().set_channels(Channels::CH0, Channels::CH0).expect("port B is the one in use at 2.45 GHz");
        assert_eq!(d.tx_quadrature_miss(), Some(TxQuadMiss { port: 'A', status: [0x02, 0x02], why: Unjudged::OtherPort }));
        // port A in use from 2.5 GHz: its miss is the error
        let mut d = Chip::init(converging_on(&['B'], &[0, 1])).unwrap();
        d.on().set_channels(Channels::CH0, Channels::NONE).unwrap();
        d.on().uhd_set_lo(Dir::Tx, 3.5e9).unwrap();
        let e = d.on().set_channels(Channels::CH0, Channels::CH0).expect_err("port A in use, not converged, passed");
        assert!(matches!(e, Error::TxQuadCal { port: 'A', .. }), "{e:?}");
        // TX2 off: its miss does not count; on, it does
        let mut d = Chip::init(converging_on(&['A', 'B'], &[0])).unwrap();
        d.on().uhd_set_rate(30.72e6).unwrap(); // two channels
        d.on().set_channels(Channels::CH0, Channels::NONE).unwrap();
        d.on().uhd_set_lo(Dir::Tx, 2.45e9).unwrap();
        d.on().set_channels(Channels::CH0, Channels::CH0).expect("TX2 is off");
        let e = d.on().set_channels(Channels::CH0, Channels::BOTH).expect_err("TX2 on, not converged, passed");
        assert!(matches!(e, Error::TxQuadCal { port: 'B', status: [0x03, 0x02] }), "{e:?}");
    }

    /// Where nothing is judged, the calibration is UHD's, one per port:
    /// ADI's phase search is for the port in use (at bring-up it ran 2 x 33
    /// calibrations that cannot converge, the transmitter muted).
    #[test]
    fn the_phase_search_is_for_the_port_in_use_only() {
        let mut m = converging_at(&[]);
        let mut d = Chip::init(&mut m).unwrap();
        assert_eq!(tx_quad_phases(&d.bus.log), [0x15, 0x15], "bring-up: one per port");
        d.on().set_channels(Channels::CH0, Channels::NONE).unwrap();
        d.on().uhd_set_lo(Dir::Tx, 2.45e9).unwrap();
        d.bus.log.clear();
        assert!(d.on().set_channels(Channels::CH0, Channels::CH0).is_err());
        let search: Vec<u8> = std::iter::once(0x15).chain(0..32).collect();
        // port A (not in use) once, then port B searched
        assert_eq!(tx_quad_phases(&d.bus.log), [vec![0x15], search].concat());
    }

    /// A tx retune that changes the output port (2.5 GHz) with a tx channel
    /// on calibrates, however small the move: the port now in use may be
    /// one whose last calibration was not judged.
    #[test]
    fn a_tx_port_change_with_tx_on_recalibrates() {
        let mut d = Chip::init(Mock::settled()).unwrap();
        d.on().set_channels(Channels::CH0, Channels::NONE).unwrap();
        d.on().uhd_set_lo(Dir::Tx, 2.46e9).unwrap();
        d.on().set_channels(Channels::CH0, Channels::CH0).unwrap();
        d.bus.log.clear();
        d.on().uhd_set_lo(Dir::Tx, 2.52e9).unwrap();
        assert_eq!(tx_quad_phases(&d.bus.log).len(), 2, "60 MHz, across the port edge: both ports calibrated");
        d.bus.log.clear();
        d.on().uhd_set_lo(Dir::Tx, 2.56e9).unwrap();
        assert!(tx_quad_phases(&d.bus.log).is_empty(), "40 MHz, same port: inside UHD's window");
    }

    /// A configuration that transmits needs its calibration to have
    /// converged; one that did not at any phase is an error, as before,
    /// whether the chains or the tx LO ran it.
    #[test]
    fn a_transmitting_configurations_calibration_must_converge() {
        let converges = std::rc::Rc::new(std::cell::Cell::new(false));
        let mut d = Chip::init(converging_when(&converges)).unwrap();
        let e = d.on().set_channels(Channels::CH0, Channels::CH0).expect_err("tx on, not converged, passed");
        // the tx LO of bring-up, 850 MHz: port B in use
        assert!(matches!(e, Error::TxQuadCal { port: 'B', status: [0x02, 0x02] }), "{e:?}");
        let mut d = Chip::init(converging_when(&converges)).unwrap();
        converges.set(true);
        d.on().set_channels(Channels::CH0, Channels::CH0).unwrap();
        converges.set(false);
        let e = d.on().uhd_set_lo(Dir::Tx, 2.45e9).expect_err("a tx retune with tx on, not converged, passed");
        assert!(matches!(e, Error::TxQuadCal { .. }), "{e:?}");
    }

    /// The RF DC offset results are kept per gain
    /// table row and separately for port A and ports B/C, and a B <-> C
    /// switch "may require" a rerun (UG-570 p. 12); a retune of under 100
    /// MHz across 1.3 GHz (gain table), 2.2 GHz (port C -> B) or 4 GHz
    /// (port B -> A and table) left UHD's results from the other side.
    #[test]
    fn rf_dc_is_recalibrated_when_the_port_or_gain_table_changes() {
        let mut d = Chip::init(Mock::settled()).unwrap();
        let mut rf_dc = |from: f64, to: f64| {
            d.on().uhd_set_lo(Dir::Rx, from).unwrap();
            d.bus.log.clear();
            d.on().uhd_set_lo(Dir::Rx, to).unwrap();
            d.bus.log.iter().filter(|a| **a == Access::Write { reg: CAL_CTRL, value: CAL_RF_DC }).count()
        };
        for (from, to) in [(1.2999e9, 1.3e9), (2.1999e9, 2.2e9), (3.9999e9, 4e9), (4e9, 3.95e9), (2.2e9, 2.15e9)] {
            assert_eq!(rf_dc(from, to), 1, "{from} -> {to}");
        }
        // negative control: within a port and table, UHD's 100 MHz window
        assert_eq!(rf_dc(2.3e9, 2.35e9), 0);
        assert_eq!(rf_dc(2.3e9, 2.45e9), 1);
    }

    /// About 40 ADC settings depend on the rx
    /// filter's bandwidth and its calibrated R, C (UG-570 p. 11, "Rx ADC
    /// setup"), and ADI reruns the setup after every bandwidth change
    /// (ad9361.c __ad9361_update_rf_bandwidth -> ad9361_rx_adc_setup). UHD
    /// computes them only at a rate change (for bandwidth = rate), so a
    /// narrower rx filter ran with the rate's ADC settings.
    #[test]
    fn an_rx_bandwidth_change_sets_the_adc_up_for_the_new_filter() {
        let adc_words = |log: &[Access]| -> Vec<(u16, u8)> {
            log.iter().filter_map(|a| match *a {
                Access::Write { reg: reg @ 0x200..=0x227, value } => Some((reg, value)),
                _ => None,
            }).collect()
        };
        let mut m = Mock::settled();
        let mut d = Chip::init(&mut m).unwrap();
        d.on().uhd_set_rate(61.44e6).unwrap();
        let rate_words = adc_words(&d.bus.log);
        d.bus.log.clear();
        d.on().set_bandwidth(Dir::Rx, 1e6).unwrap();
        let words = adc_words(&d.bus.log);
        assert_eq!(words.len(), 40, "the ADC set up again");
        assert_ne!(words, rate_words[rate_words.len() - 40..], "for the new filter");
        // they are the setup's for the filter now tuned
        d.bus.log.clear();
        d.on().setup_adc().unwrap();
        d.bus.flush().unwrap();
        assert_eq!(adc_words(&d.bus.log), words);
        // the tx filter is no input to it
        d.bus.log.clear();
        d.on().set_bandwidth(Dir::Tx, 2e6).unwrap();
        assert!(adc_words(&d.bus.log).is_empty());
    }

    #[test]
    fn range_errors() {
        let mut d = Chip::init(Mock::settled()).unwrap();
        assert!(matches!(d.on().uhd_set_rate(MAX_RATE + 1.0), Err(Error::Range { .. })));
        assert!(matches!(d.on().uhd_set_rate(MIN_RATE - 1.0), Err(Error::Range { .. })));
        assert!(matches!(d.on().uhd_set_lo(Dir::Rx, 69e6), Err(Error::Range { .. })));
        assert!(matches!(d.on().uhd_set_gain(Dir::Tx, 0, 90.0), Err(Error::Range { .. })));
        assert!(matches!(d.on().uhd_set_gain(Dir::Rx, 2, 10.0), Err(Error::Range { .. })));
        assert!(matches!(d.on().set_bandwidth(Dir::Rx, 57e6), Err(Error::Range { .. })));
        // two channels: at most 30.72 MS/s, from either side
        d.on().uhd_set_rate(61.44e6).unwrap();
        assert!(matches!(d.on().set_channels(Channels::BOTH, Channels::CH0), Err(Error::Range { .. })));
        d.on().uhd_set_rate(30.72e6).unwrap();
        d.on().set_channels(Channels::BOTH, Channels::BOTH).unwrap();
        assert!(matches!(d.on().uhd_set_rate(40e6), Err(Error::Range { .. })));
    }

    /// The test mode read back is the one set, for every mode, after
    /// every other.
    #[test]
    fn the_test_mode_read_back_is_the_one_set() {
        let mut d = Chip::init(Mock::settled()).unwrap();
        let read = |d: &mut Chip| test_from_registers(TEST_REGS.map(|a| d.bus.regs[a.get() as usize]));
        assert_eq!(read(&mut d), Test::None, "after init");
        for a in [Test::Tone, Test::Prbs, Test::Loopback, Test::None] {
            for b in [Test::Tone, Test::Prbs, Test::Loopback, Test::None] {
                d.on().set_test(a).unwrap();
                d.on().set_test(b).unwrap();
                assert_eq!(read(&mut d), b, "{a:?} then {b:?}");
            }
        }
    }

    #[test]
    fn test_modes_write_only_changes() {
        let mut m = Mock::settled();
        let mut d = Chip::init(&mut m).unwrap();
        let writes = |d: &mut Chip<&mut Mock>, t| {
            d.bus.log.clear();
            d.on().set_test(t).unwrap();
            d.bus.log.iter().filter_map(|a| if let Access::Write { reg, value } = *a { Some((reg, value)) } else { None }).collect::<Vec<_>>()
        };
        assert_eq!(writes(&mut d, Test::Tone), [(0x3F4, 0x1B)]);
        assert_eq!(writes(&mut d, Test::Tone), []);
        assert_eq!(writes(&mut d, Test::Prbs), [(0x3F4, 0x09)]);
        assert_eq!(writes(&mut d, Test::Loopback), [(0x3F4, 0x00), (0x3F5, 0x01)]);
        assert_eq!(writes(&mut d, Test::None), [(0x3F5, 0x00)]);
    }

    #[test]
    fn poll_timeouts_are_errors() {
        // a calibration that never finishes, a PLL that never locks, a wrong id
        let mut m = Mock::new(|reg, regs| if reg == CAL_CTRL { regs[CAL_CTRL as usize] } else { mock::settled(reg, regs) });
        assert!(matches!(Chip::init(&mut m), Err(Error::Poll { reg: CAL_CTRL, .. })));
        let mut m = Mock::new(|reg, regs| if reg == 0x247 { 0 } else { mock::settled(reg, regs) });
        assert!(matches!(Chip::init(&mut m), Err(Error::Poll { reg: 0x247, mask: 0x02, want: 0x02, value: 0 })));
        let mut m = Mock::new(|reg, regs| if reg == 0x037 { 0x10 } else { mock::settled(reg, regs) });
        assert!(matches!(Chip::init(&mut m), Err(Error::ProductId(0x10))));
    }

    #[test]
    fn batches_flush_only_for_reads() {
        // init: one round trip per value read back, plus the final flush
        let mut m = Mock::settled();
        Chip::init(&mut m).unwrap();
        let reads = m.log.iter().filter(|a| matches!(a, Access::Read { .. })).count();
        let polls = m.log.iter().filter(|a| matches!(a, Access::Poll { .. })).count();
        // reads that decide: id, 2 x 3 filter values, 4 x 0x0A3, ENSM state,
        // 2 x the TX quadrature status (both channels)
        assert_eq!(m.round_trips, 1 + 2 + 4 + 1 + 2 + 1);
        assert_eq!(reads, (1 + 6 + 4 + 1 + 4) + polls);
    }

    /// A request whose lock was never confirmed is not remembered. A
    /// tune whose PLL does not lock fails; the same request again programs
    /// the synthesizer and polls the lock again (and fails again while the
    /// PLL does not lock); once it locks the request is remembered and an
    /// equal one is skipped.
    #[test]
    fn a_failed_lock_is_tuned_again_by_the_same_request() {
        use std::cell::Cell;
        use std::rc::Rc;
        let unlocked = Rc::new(Cell::new(false));
        let u = Rc::clone(&unlocked);
        let mut m = Mock::new(move |reg, regs| if reg == 0x247 && u.get() { 0 } else { mock::settled(reg, regs) });
        let mut d = Chip::init(&mut m).unwrap();
        let synth = |log: &[Access]| log.iter().filter(|a| matches!(a, Access::Write { reg: 0x231, .. })).count();
        let lock_polls = |log: &[Access]| log.iter().filter(|a| matches!(a, Access::Read { reg: 0x247, .. })).count();
        unlocked.set(true);
        assert!(matches!(d.on().uhd_set_lo(Dir::Rx, 2.4e9), Err(Error::Poll { reg: 0x247, .. })));
        d.bus.log.clear();
        let again = d.on().uhd_set_lo(Dir::Rx, 2.4e9);
        assert!(matches!(again, Err(Error::Poll { reg: 0x247, .. })), "the retry claimed {again:?} without tuning");
        assert_eq!((synth(&d.bus.log), lock_polls(&d.bus.log)), (1, 1), "programmed and polled again");
        unlocked.set(false);
        d.bus.log.clear();
        let lo = d.on().uhd_set_lo(Dir::Rx, 2.4e9).unwrap();
        assert!((lo - 2.4e9).abs() < 10.0, "{lo}");
        assert_eq!((synth(&d.bus.log), lock_polls(&d.bus.log)), (1, 1), "the retry that locks");
        // negative control: a confirmed request is remembered
        d.bus.log.clear();
        d.on().uhd_set_lo(Dir::Rx, 2.4e9).unwrap();
        assert!(d.bus.log.is_empty(), "{:?}", d.bus.log);
    }

    /// The same for the rate: a BBPLL that does not lock leaves the rate (and the
    /// ADC clock) unconfirmed, so the same rate again runs the change again.
    #[test]
    fn a_failed_bbpll_lock_is_set_again_by_the_same_rate() {
        use std::cell::Cell;
        use std::rc::Rc;
        let unlocked = Rc::new(Cell::new(false));
        let u = Rc::clone(&unlocked);
        let mut m = Mock::new(move |reg, regs| if reg == 0x05E && u.get() { 0 } else { mock::settled(reg, regs) });
        let mut d = Chip::init(&mut m).unwrap();
        let bbpll_polls = |log: &[Access]| log.iter().filter(|a| matches!(a, Access::Read { reg: 0x05E, .. })).count();
        unlocked.set(true);
        assert!(matches!(d.on().uhd_set_rate(20e6), Err(Error::Poll { reg: 0x05E, .. })));
        d.bus.log.clear();
        let again = d.on().uhd_set_rate(20e6);
        assert!(matches!(again, Err(Error::Poll { reg: 0x05E, .. })), "the retry claimed {again:?} without the BBPLL");
        assert_eq!(bbpll_polls(&d.bus.log), 1);
        unlocked.set(false);
        d.bus.log.clear();
        d.on().uhd_set_rate(20e6).unwrap();
        assert_eq!(bbpll_polls(&d.bus.log), 1, "the retry that locks");
        d.bus.log.clear();
        d.on().uhd_set_rate(20e6).unwrap();
        assert!(d.bus.log.is_empty(), "a confirmed rate is remembered");
    }

    /// The SPI words, for every register and value: a write is bit 23,
    /// a byte count of one (bits 22:20 clear), the address in bits 17:8 and
    /// the value in 7:0; a read the same address, bit 23 and the data clear.
    #[test]
    fn every_spi_word_holds_its_register_and_value() {
        for reg in (0..0x400u16).map(AdReg::new) {
            let r = spi_read(reg).get();
            assert_eq!((r >> 23, r >> 20 & 7, r >> 18 & 3, r >> 8 & 0x3FF, r & 0xFF), (0, 0, 0, reg.get() as u32, 0), "{reg:#x}");
            for value in 0..=u8::MAX {
                let w = spi_write(reg, value).get();
                assert_eq!((w >> 23, w >> 20 & 7, w >> 18 & 3, w >> 8 & 0x3FF, w & 0xFF), (1, 0, 0, reg.get() as u32, value as u32), "{reg:#x} {value}");
            }
        }
        assert_eq!(spi_write(AdReg::new(0x3FF), 0xFF).get(), 0x83_FFFF);
    }

}
