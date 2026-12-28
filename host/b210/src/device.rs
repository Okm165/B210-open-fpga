// SPDX-License-Identifier: GPL-3.0-or-later

//! The AD9361 on the board: the driver's [`Bus`] carried by the FPGA's
//! command operations (docs/PROTOCOL.md section 4), the bring-up from the
//! RESETB pin, and `Device::apply`, which takes the chip from the
//! configuration it holds to a new one (`config::RadioConfig::changes`).
//! `board::Radio` is its public face.
//!
//! # What is recorded, and when
//!
//! The device records a state (the configuration the chip holds, the
//! FPGA's band switches and radio register) only once the hardware has
//! confirmed it. Any error from the chip leaves it down: the driver and
//! its memo are dropped, the configuration is unknown, and the next
//! `apply` starts from the RESETB pulse (reset, id, init) instead of
//! trusting a state half written. `quiesce` mutes the transmitter (both tx
//! gains to 0 dB, the maximum attenuation; a chip that is down, or whose
//! mute fails at any step, is held in reset instead): what `board::Radio`
//! does when dropped or closed.
//!
//! # The bus
//!
//! [`Spi`] binds [`Bus`] on [`Exec`] (`usb::Ctrl::exec`) as the driver's
//! `Bus` doc prescribes:
//! - `write(reg, v)`: `Op::Spi { device: SPI_AD9361, word: ad9361::spi_write(reg, v) }`
//!   (24-bit frame: bit 23 write, bits 17:8 address, bits 7:0 data);
//! - `wait(us)`: `Op::Wait { us }`;
//! - `poll(reg, m, w, ms)`: `Op::Spi { word: ad9361::spi_read(reg) }`, then
//!   `Op::Poll { mask: m, value: w, ms }`; ms = 0 is one try; above 255 ms
//!   (the operation's 8-bit `arg`) consecutive POLLs of at most 255 ms, the
//!   last taking the remainder, each repeating the same SPI read
//!   (PROTOCOL.md: POLL repeats the last READ or SPI executed, in this packet
//!   or an earlier one, so a chain may cross a packet boundary). The outcome
//!   is the last POLL's status; its timeout becomes [`ad9361::Error::Poll`]
//!   with the value it read last (the POLL's result data). The earlier
//!   POLLs' timeouts are no outcome: they only mean "not yet";
//! - `read(regs)`: one SPI read per register after the queue, the low 8 bits
//!   of their results;
//! - the queue is executed as one command packet when it holds
//!   `proto::MAX_OPS` (126) operations and another is queued, and by `read`
//!   and `flush`.
//!
//! A POLL timeout does not stop the FPGA (the packet runs on); the first one
//! is kept and returned by the next `read` or `flush`, which is where the
//! driver expects it. Any other non-zero status (unknown opcode: the rest
//! of the packet was skipped) is a bus error at once.
//!
//! A command packet that fails on the transport (no result: the FPGA may
//! or may not have run it) is never sent again: the queue is taken before
//! the packet goes out, the values and the kept POLL timeout are dropped
//! with it, and the error ([`Lost`]) names the operations lost.

use crate::ad9361::{self, Ad9361, AdReg, Bus, DataPortDelays, Session, Test};
use crate::setup::BoardProfile;
use crate::config::{self, Change, Gain, RadioConfig};
use crate::proto::{self, Op, Reply, Spi24, SpiDevice, Status};
use crate::units::{Ch, Micros, PollMs, TxAtten};
use crate::regs::{self, Bands, PortMode, RadioReg};
use crate::usb;
use std::time::{Duration, Instant};


pub use crate::ad9361::PRODUCT_ID;

/// RESETB low time and the wait after its release, us: ADI's, low 1 ms,
/// then 1 ms before the first SPI access (no-OS ad9361.c `ad9361_reset`,
/// mdelay(1) on each side of the GPIO edge). ADI resets by this pin
/// whenever there is one: its SPI soft reset "was removed from the register
/// map, since it doesn't work reliably". UHD (b200_impl.cpp `reset_codec`)
/// toggles the pin with two back-to-back register writes and relies on the
/// soft reset and 20 ms wait that `Ad9361::init` keeps.
pub const RESET_LOW_US: u32 = 1_000;
pub const RESET_RECOVERY_US: u32 = 1_000;

/// POLL's time limit is the operation's 8-bit `arg`, ms.
const POLL_MAX_MS: u32 = 255;

/// One command packet's results, one per operation, in order. Made only
/// by `Replies::new`, which checks the count, so a reader zips and indexes
/// them without a check of its own: no transport can make
/// `Spi::read` or `reset` run past the end.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Replies(Vec<Reply>);

impl Replies {
    /// `replies` as the results of `ops`; `usb::Error::Replies` unless
    /// there is one per operation.
    pub fn new(ops: &[Op], replies: Vec<Reply>) -> usb::Result<Replies> {
        if replies.len() == ops.len() {
            Ok(Replies(replies))
        } else {
            Err(usb::Error::Replies { got: replies.len(), want: ops.len() })
        }
    }

    /// The results, for a transport that changes them (a test's).
    pub fn into_vec(self) -> Vec<Reply> {
        self.0
    }
}

impl std::ops::Deref for Replies {
    type Target = [Reply];

    fn deref(&self) -> &[Reply] {
        &self.0
    }
}

/// The transport: one command packet of at most `proto::MAX_OPS`
/// operations; its results (statuses not checked).
pub trait Exec {
    fn exec(&mut self, ops: &[Op]) -> usb::Result<Replies>;
}

impl<T: usb::Transport> Exec for usb::Ctrl<T> {
    fn exec(&mut self, ops: &[Op]) -> usb::Result<Replies> {
        // the transport checks the count too (usb::Error::ReplyCount)
        Replies::new(ops, usb::Ctrl::exec(self, ops)?)
    }
}

impl<E: Exec + ?Sized> Exec for &mut E {
    fn exec(&mut self, ops: &[Op]) -> usb::Result<Replies> {
        (**self).exec(ops)
    }
}

/// What a queued operation is, for reading its result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Tag {
    /// A write, a wait, the SPI read that starts a poll: status must be ok.
    Plain,
    /// A POLL before the last of its chain: its timeout is no outcome.
    PollMid,
    /// The last POLL of a chain: its status is the poll's outcome.
    PollEnd { reg: AdReg, mask: u8, want: u8, ms: u32 },
    /// An SPI read whose value `read` returns.
    Read,
}

/// One driver poll as the FPGA answered it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PollRecord {
    pub reg: u16,
    pub mask: u8,
    pub want: u8,
    /// The limit, ms (0: one try).
    pub ms: u32,
    /// The last value read.
    pub value: u8,
    pub ok: bool,
}

/// Bus traffic, cumulative.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    pub packets: usize,
    pub ops: usize,
}

/// [`Bus`] on the FPGA's command operations (module doc), owning the
/// transport.
pub struct Spi<E: Exec> {
    ctrl: E,
    queue: Vec<(Op, Tag)>,
    /// The results of `Tag::Read` operations since `read` began.
    values: Vec<u8>,
    /// The first POLL timeout not yet reported.
    failed: Option<ad9361::Error>,
    /// Every poll's outcome, in order; the owner drains it.
    pub(crate) polls: Vec<PollRecord>,
    pub(crate) stats: Stats,
}

/// The FPGA's SPI path failing, as the driver's bus error (`Bus::Error`
/// of [`Spi`]): a command packet whose result never came, or an operation
/// the FPGA answered with an error status. [`Error`] takes it apart into
/// its `Lost` and its `Usb`.
#[derive(Debug, thiserror::Error)]
pub enum BusError {
    #[error(transparent)]
    Lost(#[from] Lost),
    #[error(transparent)]
    Usb(#[from] usb::Error),
}

fn status_error(r: &Reply) -> usb::Error {
    usb::Error::Status { opcode: r.opcode, addr: r.addr, status: r.status }
}

/// A command packet whose result never came: it may have run in part, in
/// whole or not at all, so it is not sent again (a replay would repeat
/// calibration starts and writes in a state nobody knows). The operations
/// are named so that the reader knows what the chip may or may not have
/// done.
#[derive(Debug, thiserror::Error)]
#[error("{usb}; {} operation(s) lost, not sent again: {}", ops.len(), describe(ops))]
pub struct Lost {
    pub ops: Vec<Op>,
    /// Why the result did not come (in the message, so not a `source`:
    /// it is said once).
    pub usb: usb::Error,
}

/// Operations as a reader names them, the first `NAMED`, then how many more.
fn describe(ops: &[Op]) -> String {
    const NAMED: usize = 8;
    let mut names: Vec<String> = ops.iter().take(NAMED).map(|op| match *op {
        Op::Spi { device: SpiDevice::Ad9361, word } if word.get() & 0x80_0000 != 0 => {
            format!("SPI write {:#05x} = {:#04x}", word.get() >> 8 & 0x3FF, word.get() & 0xFF)
        }
        Op::Spi { device: SpiDevice::Ad9361, word } => format!("SPI read {:#05x}", word.get() >> 8 & 0x3FF),
        Op::Spi { device, word } => format!("SPI {:#08x} to device {}", word.get(), device as u8),
        Op::Write { addr, data } => format!("WRITE {:#05x} = {data:#x}", addr.addr()),
        Op::Read { addr } => format!("READ {:#05x}", addr.addr()),
        Op::Wait { us } => format!("WAIT {} us", us.0),
        Op::Poll { mask, value, ms } => format!("POLL & {mask:#x} == {value:#x} within {} ms", ms.0),
    }).collect();
    if ops.len() > NAMED {
        names.push(format!("and {} more", ops.len() - NAMED));
    }
    names.join(", ")
}

impl<E: Exec> Spi<E> {
    pub(crate) fn new(ctrl: E) -> Self {
        Spi { ctrl, queue: Vec::with_capacity(proto::MAX_OPS), values: Vec::new(), failed: None, polls: Vec::new(), stats: Stats::default() }
    }

    /// The transport back. Operations still queued are dropped: `flush` first.
    pub fn into_ctrl(self) -> E {
        self.ctrl
    }

    /// The transport, for operations outside the AD9361 (FPGA registers);
    /// `flush` first to keep the order.
    pub fn ctrl(&mut self) -> &mut E {
        &mut self.ctrl
    }

    fn push(&mut self, op: Op, tag: Tag) -> ad9361::Result<(), BusError> {
        if self.queue.len() == proto::MAX_OPS {
            self.run()?;
        }
        self.queue.push((op, tag));
        Ok(())
    }

    /// Forget what an unfinished `read` or a poll of an earlier packet left:
    /// after a bus error nothing of before is reported again.
    fn forget(&mut self) {
        self.values.clear();
        self.failed = None;
    }

    /// Execute the queue as one command packet and sort its results. The
    /// packet leaves the queue before it is sent: whatever becomes of it,
    /// it is never sent again.
    fn run(&mut self) -> ad9361::Result<(), BusError> {
        if self.queue.is_empty() {
            return Ok(());
        }
        let queue = std::mem::replace(&mut self.queue, Vec::with_capacity(proto::MAX_OPS));
        let ops: Vec<Op> = queue.iter().map(|&(op, _)| op).collect();
        let replies = match self.ctrl.exec(&ops) {
            Ok(r) => r,
            Err(source) => {
                self.forget();
                return Err(ad9361::Error::Bus(Lost { ops, usb: source }.into()));
            }
        };
        self.stats.packets += 1;
        self.stats.ops += ops.len();
        for (r, (_, tag)) in replies.iter().zip(queue) {
            match (tag, r.status) {
                (Tag::PollEnd { reg, mask, want, ms }, s @ (Status::Ok | Status::Timeout)) => {
                    let (value, ok) = (r.data as u8, s == Status::Ok);
                    self.polls.push(PollRecord { reg: reg.get(), mask, want, ms, value, ok });
                    if !ok && self.failed.is_none() {
                        self.failed = Some(ad9361::Error::Poll { reg: reg.get(), mask, want, value });
                    }
                }
                (Tag::PollMid, Status::Ok | Status::Timeout) | (Tag::Plain, Status::Ok) => {}
                (Tag::Read, Status::Ok) => self.values.push(r.data as u8),
                _ => {
                    self.forget();
                    return Err(ad9361::Error::Bus(status_error(r).into()));
                }
            }
        }
        Ok(())
    }

    /// Run the queue; the first POLL timeout not yet reported.
    fn run_checked(&mut self) -> ad9361::Result<(), BusError> {
        self.run()?;
        self.failed.take().map_or(Ok(()), |e| Err(e.on()))
    }
}

impl<E: Exec> Bus for Spi<E> {
    type Error = BusError;

    fn write(&mut self, reg: AdReg, value: u8) -> ad9361::Result<(), BusError> {
        self.push(Op::Spi { device: SpiDevice::Ad9361, word: ad9361::spi_write(reg, value) }, Tag::Plain)
    }

    fn wait(&mut self, us: u32) -> ad9361::Result<(), BusError> {
        self.push(Op::Wait { us: Micros(us) }, Tag::Plain)
    }

    fn poll(&mut self, reg: AdReg, mask: u8, want: u8, ms: u32) -> ad9361::Result<(), BusError> {
        self.push(Op::Spi { device: SpiDevice::Ad9361, word: ad9361::spi_read(reg) }, Tag::Plain)?;
        // ms = 0: one POLL of one try; else ceil(ms / 255) POLLs
        let n = ms.div_ceil(POLL_MAX_MS).max(1);
        for k in 0..n {
            let this = (ms - k * POLL_MAX_MS).min(POLL_MAX_MS);
            let op = Op::Poll { mask: mask as u16, value: want as u16, ms: PollMs(this as u8) };
            let tag = if k + 1 == n { Tag::PollEnd { reg, mask, want, ms } } else { Tag::PollMid };
            self.push(op, tag)?;
        }
        Ok(())
    }

    fn read<const N: usize>(&mut self, regs: [AdReg; N]) -> ad9361::Result<[u8; N], BusError> {
        self.values.clear();
        for reg in regs {
            self.push(Op::Spi { device: SpiDevice::Ad9361, word: ad9361::spi_read(reg) }, Tag::Read)?;
        }
        self.run_checked()?;
        // the reads are the last N `Read` results, whichever packets they rode
        let v = &self.values[self.values.len() - N..];
        Ok(std::array::from_fn(|k| v[k]))
    }

    fn flush(&mut self) -> ad9361::Result<(), BusError> {
        self.run_checked()
    }
}

// -- reset ----------------------------------------------------------------------

fn check_all(replies: &[Reply]) -> usb::Result<()> {
    replies.iter().find(|r| !r.status.is_ok()).map_or(Ok(()), |r| Err(status_error(r)))
}

/// Pulse RESETB (low `RESET_LOW_US`, then released `RESET_RECOVERY_US`) and
/// read the product id, in one command packet; the id read.
pub fn reset<E: Exec>(ctrl: &mut E) -> usb::Result<u8> {
    let r = ctrl.exec(&[
        Op::Write { addr: regs::RADIO, data: RadioReg::HELD.encode() },
        Op::Wait { us: Micros(RESET_LOW_US) },
        Op::Write { addr: regs::RADIO, data: RadioReg::RUN.encode() },
        Op::Wait { us: Micros(RESET_RECOVERY_US) },
        Op::Spi { device: SpiDevice::Ad9361, word: ad9361::spi_read(PRODUCT_ID) },
    ])?;
    check_all(&r)?;
    Ok(r[4].data as u8)
}

/// The ADF4001 (the PLL that can lock the board's 40 MHz TCXO to 10 MHz at
/// REF) as UHD programs it for the internal reference on every open
/// (b200_impl.cpp update_clock_source("internal"), adf4001_ctrl.cpp): the
/// latches in UHD's order, initialization (3), function (2), R counter (0),
/// N counter (1), as UHD programs them without CE ("the initialization
/// latch method"). Fields (ADF4001 data sheet; UHD adf4001_regs_t::get_reg),
/// the rest 0: R = 1 and N = 4 (10 MHz x 4 = 40 MHz, for when it is
/// locked); function and initialization latches: MUXOUT digital lock
/// detect (bits 6:4 = 1), phase detector polarity positive (bit 7), charge
/// pump three-state (bit 8), charge pump currents 1 and 2 = 7 (bits 17:15,
/// 20:18). Three-state leaves the TCXO's tuning input undriven: it runs
/// free, whatever state the ADF4001 held before (a measurement on one
/// board found the clock error the same with and without these words: it
/// is the TCXO's own, so this is state hygiene, not a frequency fix).
pub const ADF4001_INTERNAL: [Spi24; 4] = {
    const MUXOUT_DLD: u32 = 1 << 4;
    const PD_POSITIVE: u32 = 1 << 7;
    const CP_THREE_STATE: u32 = 1 << 8;
    const CP_CURRENTS: u32 = 7 << 15 | 7 << 18;
    const R: u32 = 1;
    const N: u32 = 4;
    let function = MUXOUT_DLD | PD_POSITIVE | CP_THREE_STATE | CP_CURRENTS;
    let words = [function | 3, function | 2, R << 2, N << 8 | 1];
    let mut out = [Spi24::MAX; 4];
    let mut k = 0;
    while k < 4 {
        out[k] = Spi24::new(words[k]).expect("an ADF4001 latch is 24 bits");
        k += 1;
    }
    out
};

/// Program the ADF4001 for the internal reference (`ADF4001_INTERNAL`), in
/// one command packet (four 24-bit frames at 10 kHz: about 10 ms).
pub fn program_reference<E: Exec>(ctrl: &mut E) -> usb::Result<()> {
    let ops = ADF4001_INTERNAL.map(|word| Op::Spi { device: SpiDevice::Adf4001, word });
    check_all(&ctrl.exec(&ops)?)
}

/// The rx sample rate the AD9361 runs at, read back over SPI
/// (`ad9361::rate_from_registers`): exact up to the f64, where the FPGA's
/// rate register counts whole kS/s. Reads only; for a stream from a chip
/// another process configured.
pub fn configured_rate<E: Exec>(ctrl: &mut E) -> Result<f64, Error> {
    let v = Spi::new(ctrl).read(ad9361::RATE_REGS)?;
    ad9361::rate_from_registers(v).ok_or(Error::NoRate(v))
}

/// The rx side the AD9361 holds, read back over SPI (`ad9361::RX_REGS`:
/// the LO its words reach, the gains, the baseband filter's bandwidth).
/// Reads only; what a recording states.
pub fn rx_readback<E: Exec>(ctrl: &mut E) -> Result<ad9361::RxReadback, Error> {
    let v = Spi::new(ctrl).read(ad9361::RX_REGS)?;
    ad9361::rx_from_registers(v).ok_or(Error::NoLo(v))
}

/// The AD9361's data-port test mode, read back over SPI
/// (`ad9361::test_from_registers`): what the receive port carries besides
/// the ADC. Reads only.
pub fn test_mode<E: Exec>(ctrl: &mut E) -> Result<Test, Error> {
    Ok(ad9361::test_from_registers(Spi::new(ctrl).read(ad9361::TEST_REGS)?))
}

/// Hold the AD9361 in reset (`RadioReg::HELD`: 0).
pub fn hold_reset<E: Exec>(ctrl: &mut E) -> usb::Result<()> {
    check_all(&ctrl.exec(&[Op::Write { addr: regs::RADIO, data: RadioReg::HELD.encode() }])?)
}

// -- the device -----------------------------------------------------------------

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Usb(#[from] usb::Error),
    /// A command packet whose result never came, on the way to the chip.
    #[error(transparent)]
    Lost(#[from] Lost),
    /// What the chip answered (no bus in it: the bus's errors are `Usb`
    /// and `Lost`).
    #[error(transparent)]
    Ad9361(#[from] ad9361::Error),
    #[error(transparent)]
    Config(#[from] config::ConfigError),
    #[error("AD9361 product id register {PRODUCT_ID:#05x} = {0:#04x} after reset, expected product 0x08 in bits 7:3 (any revision)")]
    ProductId(u8),
    #[error("the AD9361 is not configured after an earlier error or a reset; `apply` a configuration (it brings the chip up again) first")]
    Down,
    #[error("the AD9361's rate registers {regs:03x?} = {0:02x?} set no sample rate: it is held in reset or not \
             configured (b210-radio apply CONFIG)", regs = ad9361::RATE_REGS)]
    NoRate([u8; 7]),
    #[error("the AD9361's rx synthesizer registers {regs:03x?} = {0:02x?} hold no LO: it is held in reset or not \
             configured (b210-radio apply CONFIG)", regs = ad9361::RX_REGS)]
    NoLo([u8; 10]),
    /// Muting the transmitter failed; `reset` None: the chip is held in
    /// reset instead (the transmitter off), else that failed too.
    #[error("muting the transmitter failed ({mute}); {}", held(.reset.as_deref()))]
    QuiesceFailed { mute: Box<Error>, reset: Option<Box<Error>> },
}

/// The driver's error on the FPGA's SPI path, taken apart: the bus's own
/// as `Usb` or `Lost`, the chip's as `Ad9361`.
impl From<ad9361::Error<BusError>> for Error {
    fn from(e: ad9361::Error<BusError>) -> Error {
        match e.split() {
            Ok(chip) => Error::Ad9361(chip),
            Err(BusError::Lost(l)) => Error::Lost(l),
            Err(BusError::Usb(u)) => Error::Usb(u),
        }
    }
}

fn held(reset: Option<&Error>) -> String {
    match reset {
        None => "the AD9361 is held in reset instead".into(),
        Some(e) => format!("holding the AD9361 in reset failed too ({e}): the transmitter may be on"),
    }
}

/// What `Device::apply_with` shows its observer after each change: the
/// bus's counts and polls, and the chip's registers by reading them (a
/// read changes nothing the device remembers).
pub struct Probe<'a, E: Exec>(&'a mut Spi<E>);

impl<E: Exec> Probe<'_, E> {
    pub fn stats(&self) -> Stats {
        self.0.stats
    }

    /// Every poll's outcome since the last call.
    pub fn take_polls(&mut self) -> Vec<PollRecord> {
        std::mem::take(&mut self.0.polls)
    }

    /// AD9361 registers, read over SPI.
    pub fn read<const N: usize>(&mut self, regs: [AdReg; N]) -> Result<[u8; N], Error> {
        Ok(self.0.read(regs)?)
    }
}

/// The configured radio: the chip, the configuration it holds (None:
/// unknown, as after bring-up or after a change that failed) and the FPGA's
/// radio settings that follow it. Owned by `board::Radio`, which is the
/// public face; every state recorded here is recorded after the hardware
/// confirmed it.
pub(crate) struct Device<E: Exec> {
    /// The bus: the driver borrows it per call (`Ad9361::on`), so the
    /// device always holds it, whatever failed.
    spi: Spi<E>,
    /// The chip up: the driver's state, known up to `config`. None: down
    /// (after an error, a reset held, or a failed bring-up), when the next
    /// `apply` brings it up again.
    chip: Option<Ad9361>,
    config: Option<RadioConfig>,
    /// What `regs::BANDS` was last set to (the band-select switches for
    /// the LOs the chip runs); None: not known, the next setting is written.
    bands: Option<Bands>,
    /// What `regs::RADIO` was last set to; None: not known.
    radio: Option<RadioReg>,
    /// The unit's data port delays, which every bring-up sets.
    profile: BoardProfile,
}

impl<E: Exec> Device<E> {
    /// Reset the chip, require its product id, run `Ad9361::init` (UHD
    /// initialize(): every calibration, FDD, TX1 on at maximum attenuation).
    /// On an error the transport comes back with it. The board these
    /// delays were measured on (`BoardProfile::default`); another unit:
    /// `bring_up_as`.
    #[cfg(test)]
    pub(crate) fn bring_up(ctrl: E) -> Result<Self, (Error, E)> {
        Device::bring_up_as(ctrl, BoardProfile::default())
    }

    /// `bring_up` of the unit `profile` describes: its delays set at
    /// every bring-up, the first and those after an error.
    pub(crate) fn bring_up_as(ctrl: E, profile: BoardProfile) -> Result<Self, (Error, E)> {
        let mut d = Device { spi: Spi::new(ctrl), chip: None, config: None, bands: None, radio: None, profile };
        match d.restart() {
            Ok(()) => Ok(d),
            Err(e) => {
                // initialisation stopped part way may leave the tx
                // attenuation at 0 dB (it sets it there before its own
                // maximum): the chip is held in reset; a failure of that
                // too leaves the bring-up's error the one returned
                let _ = d.hold_reset();
                Err((e, d.into_ctrl()))
            }
        }
    }

    /// The chip is down: the next `apply` resets it first.
    pub(crate) fn is_down(&self) -> bool {
        self.chip.is_none()
    }

    /// Bring the chip up from whatever state: the reset, the id, the
    /// ADF4001 for the internal reference (`ADF4001_INTERNAL`, as UHD on
    /// every open), init, the band switches for init's LOs (UHD sets them
    /// at open). Down on an error.
    pub(crate) fn restart(&mut self) -> Result<(), Error> {
        self.poison();
        // the reset writes RADIO twice; known again once it has answered
        self.radio = None;
        self.bands = None;
        let id = reset(self.spi.ctrl())?;
        self.radio = Some(RadioReg::RUN);
        if ad9361::ProductId::parse(id).is_err() {
            return Err(Error::ProductId(id));
        }
        // the reference before the chip calibrates against it
        program_reference(self.spi.ctrl())?;
        let ad = Ad9361::init_with(&mut self.spi, self.profile.rx, self.profile.tx)?;
        let bands = Bands { rx: ad.rx_band(), tx: ad.tx_band() };
        self.chip = Some(ad);
        self.set_bands(bands).inspect_err(|_| self.poison())
    }

    /// After an error: the configuration and the driver's state are no
    /// longer known; the next `apply` brings the chip up again.
    fn poison(&mut self) {
        self.config = None;
        self.chip = None;
    }

    /// The chip's bus, up or down.
    fn spi(&mut self) -> &mut Spi<E> {
        &mut self.spi
    }

    /// The driver on the bus, or `Error::Down`.
    fn ad(&mut self) -> Result<Session<'_, Spi<E>>, Error> {
        Ok(self.chip.as_mut().ok_or(Error::Down)?.on(&mut self.spi))
    }

    /// Run `f` on the driver; any error leaves the chip down.
    fn on_chip<T>(&mut self, f: impl FnOnce(&mut Session<'_, Spi<E>>) -> ad9361::Result<T, BusError>) -> Result<T, Error> {
        let r = f(&mut self.ad()?);
        r.map_err(|e| {
            self.poison();
            e.into()
        })
    }

    /// The transport, for FPGA register access outside the chip (streams,
    /// counters). Nothing is queued between public calls, so the order is
    /// kept.
    pub(crate) fn ctrl(&mut self) -> &mut E {
        self.spi().ctrl()
    }

    /// The data port's mode from the channels a direction carries: two
    /// channels alternate on one DATA_CLK (2R2T), one needs every period
    /// (1R1T). The AD9361's own data port needs no write: 0x010 = 0xC8
    /// serves both (UHD writes the same for 1R1T and 2R2T on this CMOS
    /// part); the frame it toggles is what marks channel 0. Only while no
    /// stream runs (PROTOCOL.md 6, radio bit 1).
    fn set_data_port(&mut self, chains: config::Chains) -> Result<(), Error> {
        // all chains off is the mute step of a plan, not a port mode: keep it
        if chains.rx.is_empty() && chains.tx.is_empty() {
            return Ok(());
        }
        let radio = RadioReg { resetb: true, port: PortMode::for_channels(chains.dual()) };
        if Some(radio) == self.radio {
            return Ok(());
        }
        let spi = self.spi();
        spi.flush()?;
        check_all(&spi.ctrl().exec(&[Op::Write { addr: regs::RADIO, data: radio.encode() }])?)?;
        self.radio = Some(radio);
        Ok(())
    }

    /// Write the band-select switches (`regs::BANDS`), after the queue.
    fn set_bands(&mut self, bands: Bands) -> Result<(), Error> {
        let spi = self.spi();
        spi.flush()?;
        check_all(&spi.ctrl().exec(&[Op::Write { addr: regs::BANDS, data: bands.encode() }])?)?;
        self.bands = Some(bands);
        Ok(())
    }

    /// The transport back (every public call leaves nothing queued).
    pub(crate) fn into_ctrl(self) -> E {
        self.spi.into_ctrl()
    }

    /// A probe of the chip (its bus counts, polls and registers).
    pub(crate) fn probe(&mut self) -> Probe<'_, E> {
        Probe(&mut self.spi)
    }

    /// The configuration the chip holds, if known.
    pub(crate) fn config(&self) -> Option<&RadioConfig> {
        self.config.as_ref()
    }

    /// Take the chip from the configuration it holds to `new`; after an
    /// earlier error (the chip down) through a bring-up first. Any error
    /// leaves the chip down.
    #[cfg(test)]
    pub(crate) fn apply(&mut self, new: &RadioConfig) -> Result<(), Error> {
        // `board::Radio::apply` goes through `apply_with` (it stops a
        // stream left running before a reset)
        self.apply_with(new, |_, _, _| {})
    }

    /// `apply`, calling `after` with each change, its duration and a probe
    /// of the chip once it has run.
    pub(crate) fn apply_with(&mut self, new: &RadioConfig, mut after: impl FnMut(&Change, Duration, &mut Probe<'_, E>)) -> Result<(), Error> {
        if self.chip.is_none() {
            self.restart()?;
        }
        let plan = RadioConfig::changes(self.config.as_ref(), new);
        // a change that fails leaves the chip between the two
        self.config = None;
        for c in &plan {
            let t = Instant::now();
            if let Err(e) = self.change(c) {
                self.poison();
                return Err(e);
            }
            after(c, t.elapsed(), &mut Probe(self.spi()));
        }
        self.config = Some(new.clone());
        Ok(())
    }

    fn change(&mut self, c: &Change) -> Result<(), Error> {
        let mut ad = self.ad()?;
        Ok(match *c {
            // Internal, the only reference `validate` passes: the ADF4001 was
            // programmed for it (charge pump three-state, the TCXO free) by
            // the bring-up that always precedes this change (the reference
            // is only unknown, and so changed, after one).
            Change::Reference(_) => Ok(()),
            // UHD set_clock_rate: the stored LOs retuned, the stored gains
            // reprogrammed, both filters set to the rate, every calibration
            // run, the enabled chains restored (what `changes` assumes)
            //
            // The driver's typed calls: each runs UHD's f64 arithmetic
            // (pinned by the golden traces) on its exact value.
            Change::Rate(rate) => ad.set_rate(rate).map(drop),
            Change::Bandwidth(b) => ad.set_bandwidth(b.direction(), b.hz().as_f64()).map(drop),
            // the front end's band-select switches follow the chip's port,
            // which the LO reached decided (UHD update_bandsel): one
            // decision for both. The other direction's band is the driver's
            // too, unchanged by this tune: both are written.
            Change::Lo { direction, hz } => {
                ad.set_lo(direction, hz)?;
                let bands = Bands { rx: ad.state().rx_band(), tx: ad.state().tx_band() };
                return self.set_bands(bands);
            }
            Change::Chains(ch) => {
                ad.set_channels(ch.rx, ch.tx)?;
                // A chains change with a tx chain on runs the TX quadrature
                // calibration, which turns RX IQ tracking off (0x169=0xC0);
                // UHD re-enables it in tune(), which its runtime calls after
                // the chains are set - this plan sets them after the LOs, so
                // that step is here. It is also the step that turns tracking
                // on after init (UHD's initialize leaves it off too), which
                // an rx-only config has nothing else to do. Measured: IRR
                // 49.3 dB off, 78.9 dB on.
                if !ch.rx.is_empty() {
                    ad.enable_rx_iq_tracking()?;
                }
                return self.set_data_port(ch);
            }
            Change::Gain(Gain::Rx(c, g)) => ad.set_rx_gain(c, g),
            Change::Gain(Gain::Tx(c, a)) => ad.set_tx_atten(c, a),
        }?)
    }

    /// Select a digital test mode at the chip's data port (`Ad9361::set_test`);
    /// it stays until the chip is reset. Not a configuration value: the
    /// configuration is unchanged.
    pub(crate) fn set_test(&mut self, test: Test) -> Result<(), Error> {
        self.on_chip(|ad| ad.set_test(test))
    }

    /// Set the chip's data port delays (`Ad9361::set_delays`).
    pub(crate) fn set_delays(&mut self, rx: DataPortDelays, tx: DataPortDelays) -> Result<(), Error> {
        self.on_chip(|ad| ad.set_delays(rx, tx))
    }

    /// AD9361 registers, read over SPI, up or down (a read changes nothing
    /// the device remembers): for diagnosis.
    pub(crate) fn read<const N: usize>(&mut self, regs: [AdReg; N]) -> Result<[u8; N], Error> {
        Ok(self.spi().read(regs)?)
    }

    /// The bus's counts.
    pub(crate) fn stats(&mut self) -> Stats {
        self.spi().stats
    }

    /// Every poll's outcome since the last call.
    pub(crate) fn take_polls(&mut self) -> Vec<PollRecord> {
        std::mem::take(&mut self.spi().polls)
    }

    /// The last TX quadrature calibration, if it did not converge with
    /// nothing transmitting (`Ad9361::tx_quadrature_miss`): for the caller
    /// to report. None with the chip down.
    pub(crate) fn tx_quadrature_miss(&mut self) -> Option<ad9361::TxQuadMiss> {
        self.chip.as_ref()?.tx_quadrature_miss()
    }

    /// Mute the transmitter: both tx gains to 0 dB, the maximum attenuation
    /// (89.75 dB), the chip's state after bring-up; the configuration
    /// remembered says so. A chip that is down (its state unknown) is held
    /// in reset instead: then nothing of it runs. A mute that fails at any
    /// step (a channel may be left at its gain) also holds the chip in
    /// reset, and is reported as `Error::QuiesceFailed`: the transmitter
    /// ends muted or in reset, never neither, unless the reset fails too.
    pub(crate) fn quiesce(&mut self) -> Result<(), Error> {
        if self.chip.is_none() {
            return self.hold_reset();
        }
        let Err(mute) = self.mute() else { return Ok(()) };
        let reset = self.hold_reset().err();
        Err(Error::QuiesceFailed { mute: Box::new(mute), reset: reset.map(Box::new) })
    }

    /// Both tx attenuations to the maximum, the configuration remembered
    /// updated; on an error the chip is down (`on_chip`).
    fn mute(&mut self) -> Result<(), Error> {
        for ch in Ch::ALL {
            self.on_chip(|ad| ad.set_tx_atten(ch, TxAtten::MUTE))?;
        }
        self.config = self.config.as_ref().map(RadioConfig::muted);
        Ok(())
    }

    /// Hold the chip in reset (regs::RADIO = 0): down, the configuration
    /// lost; the next `apply` brings it up.
    pub(crate) fn hold_reset(&mut self) -> Result<(), Error> {
        self.poison();
        self.radio = None;
        let spi = self.spi();
        spi.flush()?;
        hold_reset(spi.ctrl())?;
        self.radio = Some(RadioReg::HELD);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ad9361::{mock, Dir};
    use crate::config::{Chains, Gain};
    use crate::units::{Ch, Chans, LoHz, RateHz, RxGainIndex, TxAtten};
    use crate::proto::Channels;

    /// A fake FPGA: an AD9361 register file answering by a rule
    /// (`mock::settled`), POLL executed as PROTOCOL.md says (repeat the last
    /// SPI read), every packet recorded.
    #[derive(Debug)]
    struct Fpga {
        regs: [u8; 1024],
        rule: fn(u16, &[u8; 1024]) -> u8,
        packets: Vec<Vec<Op>>,
        last_read: Option<u16>,
        radio: u32,
        bands: u32,
    }

    impl Fpga {
        fn new(rule: fn(u16, &[u8; 1024]) -> u8) -> Fpga {
            let mut regs = [0; 1024];
            regs[0x0A3] = 0x4A; // as mock::Mock
            Fpga { regs, rule, packets: Vec::new(), last_read: None, radio: 0, bands: 0 }
        }

        fn ops(&self) -> Vec<Op> {
            self.packets.concat()
        }

        fn sizes(&self) -> Vec<usize> {
            self.packets.iter().map(Vec::len).collect()
        }
    }

    impl Exec for Fpga {
        fn exec(&mut self, ops: &[Op]) -> usb::Result<Replies> {
            assert!(ops.len() <= proto::MAX_OPS, "{} operations in one packet", ops.len());
            self.packets.push(ops.to_vec());
            let mut out = Vec::new();
            for &op in ops {
                let reply = |opcode, status, data| Reply { opcode, status, addr: 0, data };
                out.push(match op {
                    Op::Spi { device: SpiDevice::Ad9361, word } => {
                        let word = word.get();
                        let reg = (word >> 8 & 0x3FF) as u16;
                        self.last_read = Some(reg);
                        if word & 0x80_0000 != 0 {
                            self.regs[reg as usize] = word as u8;
                        }
                        reply(3, Status::Ok, (self.rule)(reg, &self.regs) as u32)
                    }
                    // the ADF4001: shifted out, nothing read (PROTOCOL.md 4)
                    Op::Spi { device: SpiDevice::Adf4001, .. } => reply(3, Status::Ok, 0),
                    Op::Poll { mask, value, ms: _ } => {
                        let v = (self.rule)(self.last_read.expect("POLL after SPI"), &self.regs) as u16;
                        reply(5, if v & mask == value { Status::Ok } else { Status::Timeout }, v as u32)
                    }
                    Op::Write { addr, data } => {
                        match addr {
                            regs::RADIO => self.radio = data,
                            regs::BANDS => self.bands = data,
                            _ => {}
                        }
                        reply(1, Status::Ok, 0)
                    }
                    Op::Wait { .. } => reply(4, Status::Ok, 0),
                    _ => reply(0, Status::UnknownOp, 0),
                });
            }
            Replies::new(ops, out)
        }
    }

    fn cal_stuck(reg: u16, regs: &[u8; 1024]) -> u8 {
        if reg == 0x016 { 0x02 } else { mock::settled(reg, regs) }
    }

    #[test]
    fn spi_words_and_operations() {
        let mut f = Fpga::new(mock::settled);
        let mut b = Spi::new(&mut f);
        b.write(AdReg::new(0x3F4), 0x1B).unwrap();
        b.wait(20_000).unwrap();
        b.poll(AdReg::new(0x016), 0x80, 0x00, 0).unwrap();
        b.flush().unwrap();
        assert_eq!(f.ops(), [
            Op::Spi { device: SpiDevice::Ad9361, word: Spi24::new(0x80_0000 | 0x3F4 << 8 | 0x1B).unwrap() },
            Op::Wait { us: Micros(20_000) },
            Op::Spi { device: SpiDevice::Ad9361, word: Spi24::new(0x00_1600).unwrap() },
            Op::Poll { mask: 0x80, value: 0x00, ms: PollMs(0) },
        ]);
    }

    #[test]
    fn queue_splits_at_126_operations() {
        let mut f = Fpga::new(mock::settled);
        let mut b = Spi::new(&mut f);
        for k in 0..300u16 {
            b.write(AdReg::new(0x200 + k % 40), k as u8).unwrap();
        }
        assert_eq!(b.stats.packets, 2); // 252 run, 48 queued
        b.flush().unwrap();
        b.flush().unwrap(); // nothing queued: no packet
        assert_eq!(b.stats, Stats { packets: 3, ops: 300 });
        assert_eq!(f.sizes(), [126, 126, 48]);
    }

    #[test]
    fn long_polls_chain_255_ms_polls() {
        let mut f = Fpga::new(mock::settled);
        let mut b = Spi::new(&mut f);
        // 10050 ms (UHD's RF DC limit) = 39 x 255 + 105; 255: one; 256: 255 + 1
        for ms in [10_050, 255, 256, 1] {
            b.poll(AdReg::new(0x016), 0x02, 0x00, ms).unwrap();
        }
        b.flush().unwrap();
        assert_eq!(b.polls.iter().map(|p| (p.ms, p.ok)).collect::<Vec<_>>(), [(10_050, true), (255, true), (256, true), (1, true)]);
        let ops = f.ops();
        let polls: Vec<u8> = ops.iter().filter_map(|o| if let Op::Poll { ms, .. } = *o { Some(ms.0) } else { None }).collect();
        let mut want = vec![255; 39];
        want.extend([105, 255, 255, 1, 1]);
        assert_eq!(polls, want);
        // one SPI read before each chain
        let spi: Vec<usize> = ops.iter().enumerate().filter(|(_, o)| matches!(o, Op::Spi { .. })).map(|(k, _)| k).collect();
        assert_eq!(spi, [0, 41, 43, 46]);
    }

    #[test]
    fn a_chain_split_across_packets_times_out_by_its_last_poll() {
        // 120 writes, then a 10-POLL chain: 6 POLLs in the first packet, 4 in
        // the second; every POLL times out, only the last one is the outcome
        let mut f = Fpga::new(cal_stuck);
        let mut b = Spi::new(&mut f);
        for _ in 0..120 {
            b.write(AdReg::new(0x000), 0).unwrap();
        }
        b.poll(AdReg::new(0x016), 0x02, 0x00, 10 * 255).unwrap();
        let e = b.flush().unwrap_err();
        assert!(matches!(e, ad9361::Error::Poll { reg: 0x016, mask: 0x02, want: 0, value: 0x02 }), "{e}");
        assert_eq!(b.polls, [PollRecord { reg: 0x016, mask: 2, want: 0, ms: 2550, value: 2, ok: false }]);
        assert_eq!(f.sizes(), [126, 5]);
    }

    /// After an error the chip is down (its state no longer known) and the
    /// configuration forgotten; the next apply brings it up again. A failed
    /// driver call and a failed restart alike.
    #[test]
    fn an_error_leaves_the_chip_down() {
        struct Flaky {
            fpga: Fpga,
            fail: bool,
        }
        impl Exec for Flaky {
            fn exec(&mut self, ops: &[Op]) -> usb::Result<Replies> {
                if std::mem::take(&mut self.fail) {
                    return Err(usb::Error::Timeout(7, Duration::from_secs(1)));
                }
                self.fpga.exec(ops)
            }
        }
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        let Ok(mut d) = Device::bring_up(Flaky { fpga: Fpga::new(mock::settled), fail: false }) else { panic!("bring-up") };
        d.apply(&example).unwrap();
        d.ctrl().fail = true;
        assert!(d.set_test(Test::Prbs).is_err());
        assert!(d.is_down() && d.config().is_none(), "after a failed driver call");
        d.apply(&example).unwrap();
        assert!(!d.is_down() && d.config() == Some(&example));
        d.ctrl().fail = true;
        assert!(d.restart().is_err());
        assert!(d.is_down() && d.config().is_none(), "after a failed restart");
        d.apply(&example).unwrap();
        assert!(!d.is_down());
    }

    /// A transport that returns fewer or more results than
    /// operations is an error (`Replies::new` checks the count), not a
    /// panic in `reset` or `Spi::read` nor a misread.
    #[test]
    fn a_transport_with_the_wrong_count_is_an_error() {
        struct Miscount(Fpga, bool);
        impl Exec for Miscount {
            fn exec(&mut self, ops: &[Op]) -> usb::Result<Replies> {
                let mut r = self.0.exec(ops)?.into_vec();
                if self.1 { r.push(r[0]) } else { r.pop(); }
                Replies::new(ops, r)
            }
        }
        for more in [false, true] {
            let mut m = Miscount(Fpga::new(mock::settled), more);
            assert!(matches!(reset(&mut m), Err(usb::Error::Replies { .. })), "more {more}");
            let e = Spi::new(&mut m).read([PRODUCT_ID]).unwrap_err();
            assert!(e.to_string().contains("results for 1 operations"), "more {more}: {e}");
            assert!(Device::bring_up(m).is_err(), "more {more}");
        }
    }

    /// A USB failure on the way to the chip is the link's error,
    /// matched without a downcast: a disconnect during an apply is `Lost`
    /// with the transfer's error in it; and a wrapper says its error once
    /// (`transparent`: no source that repeats its message).
    #[test]
    fn a_disconnect_during_an_apply_is_matched_without_a_downcast() {
        struct Unplugged { fpga: Fpga, gone: bool }
        impl Exec for Unplugged {
            fn exec(&mut self, ops: &[Op]) -> usb::Result<Replies> {
                if self.gone {
                    return Err(usb::Error::Transfer(nusb::transfer::TransferError::Disconnected));
                }
                self.fpga.exec(ops)
            }
        }
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        let Ok(mut d) = Device::bring_up(Unplugged { fpga: Fpga::new(mock::settled), gone: false }) else { panic!("bring-up") };
        d.ctrl().gone = true;
        let e = d.apply(&example).unwrap_err();
        let Error::Lost(Lost { usb: usb::Error::Transfer(nusb::transfer::TransferError::Disconnected), ops }) = &e else {
            panic!("{e:?}")
        };
        assert!(!ops.is_empty(), "the operations lost are named");
        // the chip's own errors carry no bus
        let poll = ad9361::Error::<BusError>::Poll { reg: 0x247, mask: 2, want: 2, value: 0 };
        assert!(matches!(Error::from(poll), Error::Ad9361(ad9361::Error::Poll { reg: 0x247, .. })));
        // said once
        let inner = usb::Error::Fx3State { state: 3, want: 4 };
        let outer = Error::from(usb::Error::Fx3State { state: 3, want: 4 });
        assert_eq!(outer.to_string(), inner.to_string());
        assert!(std::error::Error::source(&outer).is_none(), "{outer}: its source repeats it");
    }

    #[test]
    fn a_chain_whose_early_polls_time_out_succeeds_by_its_last() {
        // the earlier POLLs' timeouts are "not yet": the fake answers
        // timeout for the first 3 POLLs of the chain, then ok
        struct Slow(Fpga, usize);
        impl Exec for Slow {
            fn exec(&mut self, ops: &[Op]) -> usb::Result<Replies> {
                let mut r = self.0.exec(ops)?.into_vec();
                for (op, reply) in ops.iter().zip(&mut r) {
                    if matches!(op, Op::Poll { .. }) && self.1 > 0 {
                        self.1 -= 1;
                        reply.status = Status::Timeout;
                    }
                }
                Replies::new(ops, r)
            }
        }
        let mut b = Spi::new(Slow(Fpga::new(mock::settled), 3));
        b.poll(AdReg::new(0x05E), 0x80, 0x80, 2002).unwrap(); // 8 POLLs
        b.flush().unwrap();
        assert!(b.polls[0].ok);
        assert_eq!(b.into_ctrl().0.ops().len(), 1 + 8);
    }

    #[test]
    fn reads_route_their_values_after_the_queue_and_a_split() {
        let mut f = Fpga::new(mock::settled);
        let mut b = Spi::new(&mut f);
        b.write(AdReg::new(0x1FB), 5).unwrap();
        b.write(AdReg::new(0x1FC), 0x83).unwrap();
        b.poll(AdReg::new(0x05E), 0x80, 0x80, 2002).unwrap();
        // settled: 0x1EB = (5 x 3 + 1) & 0x3F, 0x1EC = 0x83 & 0x7F, 0x037 = 0x0A
        assert_eq!(b.read([0x1EB, 0x1EC, 0x037].map(AdReg::new)).unwrap(), [16, 0x03, 0x0A]);
        assert_eq!(b.stats.packets, 1);
        // 125 writes + 3 reads: the first read in the full packet, two after
        for _ in 0..125 {
            b.write(AdReg::new(0x3F4), 0x77).unwrap();
        }
        assert_eq!(b.read([0x3F4, 0x037, 0x0A3].map(AdReg::new)).unwrap(), [0x77, 0x0A, 0x4A]);
        // 3 writes before: 2 + (1 + 8) + 3 = 14
        assert_eq!(f.sizes(), [14, 126, 2]);
    }

    #[test]
    fn poll_timeout_is_one_poll_error_reported_once() {
        let mut f = Fpga::new(|reg, regs| if reg == 0x247 { 0x00 } else { mock::settled(reg, regs) });
        let mut b = Spi::new(&mut f);
        b.poll(AdReg::new(0x247), 0x02, 0x02, 0).unwrap();
        b.poll(AdReg::new(0x287), 0x02, 0x02, 0).unwrap();
        b.write(AdReg::new(0x3F4), 1).unwrap(); // runs anyway, as on the FPGA
        let e = b.read([0x3F4].map(AdReg::new)).unwrap_err();
        assert!(matches!(e, ad9361::Error::Poll { reg: 0x247, mask: 2, want: 2, value: 0 }), "{e}");
        assert_eq!(b.polls.iter().map(|p| (p.reg, p.ok)).collect::<Vec<_>>(), [(0x247, false), (0x287, true)]);
        assert_eq!(b.read([0x3F4].map(AdReg::new)).unwrap(), [1]);
    }

    #[test]
    fn other_statuses_are_bus_errors() {
        let mut b = Spi::new(Fpga::new(mock::settled));
        // the fake answers a register read as an unknown opcode
        b.push(Op::Read { addr: regs::ID }, Tag::Plain).unwrap();
        assert!(matches!(b.flush(), Err(ad9361::Error::Bus(_))));
    }

    /// Every bring-up programs the ADF4001 as UHD does on every
    /// open for the internal reference (b200_impl.cpp update_clock_source,
    /// adf4001_ctrl.cpp program_regs): latches 3 (initialization), 2
    /// (function), 0 (R counter), 1 (N counter), R = 1, N = 4, charge pump
    /// currents 7 / 7, MUXOUT digital lock detect, phase detector polarity
    /// positive, charge pump three-state; through the SPI operation's
    /// device 1, after the id is checked and before init.
    #[test]
    fn bring_up_programs_the_reference_pll_as_uhd_does() {
        let uhd = [0x1F_8193, 0x1F_8192, 0x00_0004, 0x00_0401];
        let adf = |ops: &[Op]| -> Vec<u32> {
            ops.iter().filter_map(|op| if let Op::Spi { device: SpiDevice::Adf4001, word } = *op { Some(word.get()) } else { None }).collect()
        };
        let mut f = Fpga::new(mock::settled);
        let mut d = Device::bring_up(&mut f).unwrap();
        d.restart().unwrap();
        drop(d);
        assert_eq!(adf(&f.ops()), [uhd, uhd].concat(), "once per bring-up");
        // in its own packet, right after the reset and id
        assert_eq!(f.packets[1], uhd.map(|word| Op::Spi { device: SpiDevice::Adf4001, word: Spi24::new(word).unwrap() }));
        assert_eq!(f.packets[0][0], Op::Write { addr: regs::RADIO, data: 0 });
        // a wrong id stops the bring-up before it
        let mut f = Fpga::new(|reg, regs| if reg == PRODUCT_ID.get() { 0x10 } else { mock::settled(reg, regs) });
        assert!(Device::bring_up(&mut f).is_err());
        assert!(adf(&f.ops()).is_empty());
    }

    #[test]
    fn bring_up_pulses_resetb_and_checks_the_id() {
        let mut f = Fpga::new(mock::settled);
        let mut d = Device::bring_up(&mut f).unwrap();
        assert!(d.config().is_none());
        assert!(d.spi().polls.iter().all(|p| p.ok));
        d.hold_reset().unwrap();
        drop(d);
        assert_eq!(f.packets[0], [
            Op::Write { addr: regs::RADIO, data: 0 },
            Op::Wait { us: Micros(RESET_LOW_US) },
            Op::Write { addr: regs::RADIO, data: RadioReg::RUN.encode() },
            Op::Wait { us: Micros(RESET_RECOVERY_US) },
            Op::Spi { device: SpiDevice::Ad9361, word: Spi24::new(0x00_3700).unwrap() },
        ]);
        assert_eq!(f.radio, 0);
        assert_eq!(f.packets.last().unwrap(), &[Op::Write { addr: regs::RADIO, data: 0 }]);
        // another product is refused before anything is sent to it, and
        // held in reset; another revision of the AD9361 is brought up
        let mut f = Fpga::new(|reg, regs| if reg == PRODUCT_ID.get() { 0x12 } else { mock::settled(reg, regs) });
        assert!(matches!(Device::bring_up(&mut f), Err((Error::ProductId(0x12), _))));
        assert_eq!(f.packets.len(), 2);
        assert_eq!(f.packets[1], [Op::Write { addr: regs::RADIO, data: 0 }]);
        let revisions: [fn(u16, &[u8; 1024]) -> u8; 3] = [
            |reg, regs| if reg == PRODUCT_ID.get() { 0x08 } else { mock::settled(reg, regs) },
            |reg, regs| if reg == PRODUCT_ID.get() { 0x0B } else { mock::settled(reg, regs) },
            |reg, regs| if reg == PRODUCT_ID.get() { 0x0F } else { mock::settled(reg, regs) },
        ];
        for (r, rule) in revisions.into_iter().enumerate() {
            Device::bring_up(Fpga::new(rule)).unwrap_or_else(|(e, _)| panic!("revision rule {r}: {e}"));
        }
        // a calibration that never ends fails the bring-up as a poll error,
        // and the transport comes back with it, every packet recorded
        let Err((e, f)) = Device::bring_up(Fpga::new(cal_stuck)) else { panic!("bring-up passed") };
        assert!(matches!(e, Error::Ad9361(ad9361::Error::Poll { reg: 0x016, .. })), "{e}");
        assert!(f.packets.len() > 1);
        // and from a configured device
        let d = Device::bring_up(Fpga::new(mock::settled)).unwrap();
        assert_eq!(d.into_ctrl().radio, RadioReg::RUN.encode());
    }

    fn spi_writes(ops: &[Op], reg: u16) -> Vec<u8> {
        ops.iter()
            .filter_map(|o| match *o {
                Op::Spi { device: SpiDevice::Ad9361, word } if word.get() & 0x80_0000 != 0 && (word.get() >> 8 & 0x3FF) as u16 == reg => Some(word.get() as u8),
                _ => None,
            })
            .collect()
    }

    #[test]
    fn a_fresh_rx_only_apply_leaves_rx_iq_tracking_on() {
        // UHD's initialize leaves tracking off; with no tx chain nothing runs
        // a calibration that would matter, so the chains change must be the
        // step that turns it on (measured on an rx-only config: IRR 49.3 dB
        // off, 78.9 dB on)
        let mut f = Fpga::new(mock::settled);
        let cfg = RadioConfig::parse("rate_hz = 30.72e6\n[rx]\nlo_hz = 100e6\nbandwidth_hz = 10e6\nch0 = { gain_db = 40 }\n").unwrap();
        {
            let mut d = Device::bring_up(&mut f).unwrap();
            d.apply(&cfg).unwrap();
        }
        let ops = f.ops();
        assert_eq!(spi_writes(&ops, 0x169).last(), Some(&0xCF));
    }

    /// Where a calibration that observes through the receive path started
    /// in a state it cannot calibrate: the chip not in ALERT, an rx chain
    /// off (0x003 bits 7:6), and for the TX quadrature calibration a tx
    /// chain off (0x002 bits 7:6). The register values are those written,
    /// the ENSM state the one the last 0x014 write sent it to (as
    /// `mock::settled` answers).
    fn calibrations_out_of_state(ops: &[Op]) -> Vec<String> {
        const CAL_CTRL: u16 = 0x016;
        const OBSERVED: u8 = 0x01 | 0x02 | 0x10 | 0x20; // BB DC, RF DC, TX quad, RX quad
        let mut regs = [0u8; 1024];
        let mut out = Vec::new();
        for op in ops {
            let Op::Spi { device: SpiDevice::Ad9361, word } = *op else { continue };
            let word = word.get();
            if word & 0x80_0000 == 0 {
                continue;
            }
            let (reg, value) = ((word >> 8 & 0x3FF) as u16, word as u8);
            regs[reg as usize] = value;
            if reg != CAL_CTRL || value & OBSERVED == 0 {
                continue;
            }
            let ensm = mock::settled(0x017, &regs);
            if ensm != 0x05 {
                out.push(format!("calibration {value:#04x} in ENSM state {ensm:#x}"));
            }
            if regs[0x003] & 0xC0 != 0xC0 {
                out.push(format!("calibration {value:#04x} with rx chains 0x003 = {:#04x}", regs[0x003]));
            }
            if value & 0x10 != 0 && regs[0x002] & 0xC0 != 0xC0 {
                out.push(format!("calibration {value:#04x} with tx chains 0x002 = {:#04x}", regs[0x002]));
            }
        }
        out
    }

    /// The RF DC offset calibration
    /// measures the receive path, and the TX quadrature calibration
    /// observes its tone through it; with the chains off they calibrate
    /// nothing. UHD's own init and rate change run every calibration with
    /// all four chains on (setup_rates), and UHD after 3.15 enables the rx
    /// chains around tune()'s RF DC calibration (2e56d3f858). Our plan
    /// switches chains off before the LOs (config.rs step 2), so a retune
    /// with chains off or partly off must still calibrate with them on.
    #[test]
    fn every_calibration_runs_in_alert_with_its_chains_on() {
        let configs = [
            // rx only, fresh: chains off (step 2), LO 800 -> 100 MHz recalibrates
            "rate_hz = 30.72e6\n[rx]\nlo_hz = 100e6\nbandwidth_hz = 10e6\nch0 = { gain_db = 40 }\n",
            // one rx chain kept on, LO moved by more than 100 MHz
            "rate_hz = 30.72e6\n[rx]\nlo_hz = 2.4e9\nbandwidth_hz = 10e6\nch0 = { gain_db = 40 }\n",
            // tx only: the tx quadrature calibration with no rx chain
            "rate_hz = 30.72e6\n[tx]\nlo_hz = 900e6\nbandwidth_hz = 10e6\nch0 = { gain_db = 10 }\n",
            "rate_hz = 30.72e6\n[tx]\nlo_hz = 2.4e9\nbandwidth_hz = 10e6\nch0 = { gain_db = 10 }\n",
            include_str!("../examples/config.toml"),
            "rate_hz = 20e6\n[rx]\nlo_hz = 5.8e9\nbandwidth_hz = 10e6\nch0 = { gain_db = 20 }\n[tx]\nlo_hz = 600e6\nbandwidth_hz = 10e6\nch0 = { gain_db = 0 }\n",
        ];
        let mut f = Fpga::new(mock::settled);
        {
            let mut d = Device::bring_up(&mut f).unwrap();
            for cfg in configs {
                d.apply(&RadioConfig::parse(cfg).unwrap()).unwrap();
            }
        }
        let ops = f.ops();
        let cals = ops.iter().filter(|op| matches!(op, Op::Spi { device: SpiDevice::Ad9361, word } if word.get() >> 8 & 0x3FF == 0x016 && word.get() & 0x80_0000 != 0)).count();
        assert!(cals > 20, "{cals} calibrations: the sequence ran");
        let bad = calibrations_out_of_state(&ops);
        assert!(bad.is_empty(), "{} of {cals}:\n{}", bad.len(), bad.join("\n"));
    }

    #[test]
    fn apply_runs_the_example_and_then_only_differences() {
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        let mut f = Fpga::new(mock::settled);
        let mut d = Device::bring_up(&mut f).unwrap();
        let mut steps = Vec::new();
        d.apply_with(&example, |c, _, _| steps.push(*c)).unwrap();
        assert_eq!(steps, RadioConfig::changes(None, &example));
        assert_eq!(d.config(), Some(&example));
        // one value: one change, no other write
        let new = example.with_rx_gain(Ch::Ch1, RxGainIndex::new(20).unwrap()).unwrap();
        let before = d.spi().stats.ops;
        d.apply(&new).unwrap();
        assert_eq!(d.spi().stats.ops - before, 1);
        assert!(d.spi().polls.iter().all(|p| p.ok));
        drop(d);
        let ops = f.ops();
        // rx gain index 60, then the one-value change to 20; tx attenuation
        // 4 x (89.75 - 60) = 119, 4 x (89.75 - 55.5) = 137
        assert_eq!(spi_writes(&ops, 0x109).last(), Some(&60));
        let rx2 = spi_writes(&ops, 0x10C);
        assert_eq!(&rx2[rx2.len() - 2..], [55, 20], "the example, then the one change");
        assert_eq!(spi_writes(&ops, 0x073).last(), Some(&119));
        assert_eq!(spi_writes(&ops, 0x075).last(), Some(&137));
        assert_eq!((spi_writes(&ops, 0x074).last(), spi_writes(&ops, 0x076).last()), (Some(&0), Some(&0)));
        // every chain on, FDD at the end, and RX IQ tracking left on (the
        // chains step runs the TX quadrature calibration, which turns it off)
        assert_eq!((f.regs[0x002] & 0xC0, f.regs[0x003] & 0xC0, f.regs[0x014]), (0xC0, 0xC0, 0x21));
        assert_eq!(spi_writes(&ops, 0x169).last(), Some(&0xCF));
        // nothing but SPI, WAIT, POLL and the radio and band registers after
        // the reset packet: the stream settings (format, spp) are no radio
        // operation
        assert!(f.packets[1..].iter().flatten().all(|o| matches!(o,
            Op::Spi { .. } | Op::Wait { .. } | Op::Poll { .. }
                | Op::Write { addr: regs::RADIO | regs::BANDS, .. })));
        // two channels a direction: the data port alternates them
        assert_eq!(f.radio, RadioReg::RUN.encode());
    }

    /// After `apply(cfg)` the chip's and
    /// the FPGA's registers read back as `Target::of(cfg)`, from a fresh
    /// bring-up and from the configuration applied before; and the chip's
    /// ports and the FPGA's switches are one band decision. Configurations:
    /// the 13 shipped ones; rx and tx LOs at every port, gain-table and VCO
    /// divider edge +-3 Hz; a rate at and beside each rate band edge.
    #[test]
    fn apply_then_readback_is_the_target() {
        use crate::ad9361::{Readback, Target};
        let examples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
        let mut files = vec![examples.join("config.toml")];
        for dir in ["amateur", "cellular"] {
            files.extend(std::fs::read_dir(examples.join(dir)).unwrap().map(|e| e.unwrap().path()));
        }
        files.retain(|f| f.extension().is_some_and(|e| e == "toml"));
        files.sort();
        assert_eq!(files.len(), 13);
        let mut cfgs: Vec<(String, RadioConfig)> =
            files.iter().map(|f| (f.display().to_string(), RadioConfig::parse(&std::fs::read_to_string(f).unwrap()).unwrap())).collect();
        let edges = [2_200_000_000u64, 4_000_000_000, 2_500_000_000, 1_300_000_000].into_iter().chain((1..7).map(|k| 6_000_000_000 >> k));
        for e in edges {
            for f in e - 3..=e + 3 {
                let text = format!("rate_hz = 30.72e6\n[rx]\nlo_hz = {f}\nbandwidth_hz = 20e6\nch0 = {{ gain_db = 30 }}\n\
                                    ch1 = {{ gain_db = 40 }}\n[tx]\nlo_hz = {f}\nbandwidth_hz = 20e6\nch0 = {{ gain_db = 10 }}\n");
                cfgs.push((format!("LOs {f}"), RadioConfig::parse(&text).unwrap()));
            }
        }
        for r in [800_000u64, 1_562_499, 1_562_500, 20_000_000, 20_000_001, 22_999_999, 23_000_000, 40_000_000, 40_000_001,
                  53_333_333, 53_333_334, 58_000_000, 58_000_001, 61_440_000] {
            let mut text = format!("rate_hz = {r}\n[rx]\nlo_hz = 915e6\nbandwidth_hz = {}\nch0 = {{ gain_db = 20 }}\n", r.min(56_000_000));
            if r >= 1_080_000 {
                text += &format!("[tx]\nlo_hz = 2.6e9\nbandwidth_hz = {}\nch0 = {{ gain_db = 5 }}\n", r.min(40_000_000));
            }
            cfgs.push((format!("rate {r}"), RadioConfig::parse(&text).unwrap()));
        }
        let check = |what: &str, cfg: &RadioConfig, f: &mut Fpga| {
            let t = Target::of(cfg);
            let r = Readback::decode(Readback::AD_REGS.map(|a| f.regs[a.get() as usize]), f.radio, f.bands);
            assert_eq!(r.seen_as(&t), Some(t), "{what}");
            assert_eq!(r.switches, r.rx_port.map(|rx| Bands { rx, tx: r.tx_port }), "{what}: one band decision");
        };
        let mut chain = Device::bring_up(Fpga::new(mock::settled)).unwrap();
        for (what, cfg) in &cfgs {
            let mut fresh = Device::bring_up(Fpga::new(mock::settled)).unwrap();
            fresh.apply(cfg).unwrap();
            check(&format!("{what}, from a bring-up"), cfg, fresh.ctrl());
            chain.apply(cfg).unwrap();
            check(&format!("{what}, after the one before"), cfg, chain.ctrl());
        }
        // not vacuous: one register bit off is seen, in every register read
        // (the example: both directions, both channels, so all are set)
        let (what, example) = cfgs.iter().find(|(w, _)| w.ends_with("examples/config.toml")).unwrap();
        let t = Target::of(example);
        let mut d = Device::bring_up(Fpga::new(mock::settled)).unwrap();
        d.apply(example).unwrap();
        let f = d.ctrl();
        let seen = |f: &Fpga| Readback::decode(Readback::AD_REGS.map(|a| f.regs[a.get() as usize]), f.radio, f.bands).seen_as(&t);
        assert_eq!(seen(f), Some(t), "{what}");
        for a in Readback::AD_REGS {
            f.regs[a.get() as usize] ^= 1;
            assert_ne!(seen(f), Some(t), "{what}: {a:?} bit 0 flipped, not seen");
            f.regs[a.get() as usize] ^= 1;
        }
        for (radio, bands) in [(f.radio ^ 1, f.bands), (f.radio ^ 2, f.bands), (f.radio, f.bands ^ 3), (f.radio, f.bands ^ 0x18)] {
            let (r0, b0) = (f.radio, f.bands);
            (f.radio, f.bands) = (radio, bands);
            assert_ne!(seen(f), Some(t), "{what}: RADIO {radio:#x} BANDS {bands:#x} not seen");
            (f.radio, f.bands) = (r0, b0);
        }
    }

    #[test]
    fn band_switches_follow_the_los() {
        use crate::ad9361::{RxBand, TxBand};
        let b = |rx, tx| Some(Bands { rx, tx });
        let mut f = Fpga::new(mock::settled);
        let mut d = Device::bring_up(&mut f).unwrap();
        // init's LOs: rx 800 MHz (C), tx 850 MHz (B), in their own packet
        assert_eq!(d.bands, b(RxBand::C, TxBand::B));
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        d.apply(&example).unwrap(); // 2.45 GHz both: rx B, tx B
        assert_eq!(d.bands, b(RxBand::B, TxBand::B));
        let text = include_str!("../examples/config.toml");
        let high = RadioConfig::parse(&text.replacen("lo_hz        = 2.45e9", "lo_hz = 5.8e9", 1)
            .replacen("lo_hz        = 2.45e9", "lo_hz = 2.5e9", 1)).unwrap();
        assert_eq!((high.rx().unwrap().lo().get(), high.tx().unwrap().lo().get()), (5_800_000_000, 2_500_000_000));
        d.apply(&high).unwrap();
        assert_eq!(d.bands, b(RxBand::A, TxBand::A));
        // an rx change leaves the tx switch alone
        let low_rx = high.with_rx_lo(LoHz::new(433_000_000).unwrap()).unwrap();
        d.apply(&low_rx).unwrap();
        assert_eq!(d.bands, b(RxBand::C, TxBand::A));
        drop(d);
        assert_eq!(f.bands, Bands { rx: RxBand::C, tx: TxBand::A }.encode(), "what the FPGA was told");
        let writes = f.ops().iter().filter(|o| matches!(o, Op::Write { addr: regs::BANDS, .. })).count();
        assert_eq!(writes, 1 + 2 + 2 + 1, "bring-up, then one per LO change");
    }

    /// The AD9361's input or output port and the board's band-select
    /// switch are one decision, from the LO the synthesizer reached. A
    /// request within half a step below an edge reaches the edge itself:
    /// the port chosen from the request and the switch from the LO reached
    /// were different bands. The oracle here is independent of the driver:
    /// the LO reached, exactly, from the words the fake FPGA received
    /// (0x231-0x235 + 0x40 dir, 0x005), against UHD's edges (rx C below
    /// 2.2 GHz, B below 4 GHz, A above; tx B below 2.5 GHz, A above).
    #[test]
    fn the_chips_port_and_the_band_switches_agree_at_the_edges() {
        use regs::bands::*;
        const MODULUS: u128 = 8_388_593;
        const REF_HZ: u128 = 80_000_000;
        // the LO reached is at or above `edge`, exactly
        let reached_from = |regs: &[u8; 1024], dir: Dir, edge: u64| -> bool {
            let o = 0x40 * dir as usize;
            let nfrac = regs[0x233 + o] as u128 | (regs[0x234 + o] as u128) << 8 | (regs[0x235 + o] as u128) << 16;
            let nint = regs[0x231 + o] as u128 | (regs[0x232 + o] as u128) << 8;
            let k = regs[0x005] >> (4 * dir as usize) & 0x0F;
            let div = 2u128 << k;
            REF_HZ * (nint * MODULUS + nfrac) >= edge as u128 * div * MODULUS
        };
        let config = |dir: Dir, lo: u64| {
            let section = if dir == Dir::Rx { "rx" } else { "tx" };
            RadioConfig::parse(&format!("rate_hz = 30.72e6\n[{section}]\nlo_hz = {lo}\nbandwidth_hz = 10e6\nch0 = {{ gain_db = 10 }}\n")).unwrap()
        };
        // four requests just below a band edge, then every edge +- 8 Hz
        // (more than 3 synthesizer steps of 2.38 Hz at 2.2 / 2.5 GHz and
        // 4.77 Hz at 4 GHz on each side)
        let mut requests = vec![(Dir::Rx, 2_199_999_999), (Dir::Rx, 3_999_999_998), (Dir::Rx, 3_999_999_999), (Dir::Tx, 2_499_999_999)];
        for (dir, edge) in [(Dir::Rx, 2_200_000_000u64), (Dir::Rx, 4_000_000_000), (Dir::Tx, 2_500_000_000)] {
            requests.extend((edge - 8..=edge + 8).map(|lo| (dir, lo)));
        }
        let mut f = Fpga::new(mock::settled);
        let mut d = Device::bring_up(&mut f).unwrap();
        let mut bad = Vec::new();
        for &(dir, lo) in &requests {
            d.apply(&config(dir, lo)).unwrap();
            let fpga = &d.spi().ctrl();
            let (port, switch, want) = match dir {
                Dir::Rx => {
                    let port = match fpga.regs[0x004] & 0x3F { 0x30 => RX_C, 0x0C => RX_B, 0x03 => RX_A, p => panic!("rx port {p:#x}") };
                    let want = if !reached_from(&fpga.regs, dir, 2_200_000_000) {
                        RX_C
                    } else if !reached_from(&fpga.regs, dir, 4_000_000_000) {
                        RX_B
                    } else {
                        RX_A
                    };
                    (port, fpga.bands & RX, want)
                }
                Dir::Tx => {
                    let port = if fpga.regs[0x004] & 0x40 != 0 { TX_B } else { TX_A };
                    let want = if reached_from(&fpga.regs, dir, 2_500_000_000) { TX_A } else { TX_B };
                    (port, fpga.bands & TX, want)
                }
            };
            if (port, switch) != (want, want) {
                bad.push(format!("{dir:?} {lo}: chip port {port:#x}, switch {switch:#x}, LO reached in {want:#x}"));
            }
        }
        assert!(bad.is_empty(), "{} of {}:\n{}", bad.len(), requests.len(), bad.join("\n"));
    }

    #[test]
    fn the_data_port_mode_follows_the_channel_count() {
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        let mut f = Fpga::new(mock::settled);
        let mut d = Device::bring_up(&mut f).unwrap();
        d.apply(&example).unwrap();
        assert_eq!(d.radio, Some(RadioReg::RUN), "2 + 2 channels: 2R2T, written with the reset");
        // one channel a direction at 61.44 MS/s: every DATA_CLK is a sample
        let text: String = include_str!("../examples/config.toml").lines().filter(|l| !l.starts_with("ch1"))
            .map(|l| if l.starts_with("rate_hz") { "rate_hz = 61.44e6\n".to_string() } else { format!("{l}\n") }).collect();
        let one = RadioConfig::parse(&text).unwrap();
        assert_eq!((one.rate().get(), one.chains().dual()), (61_440_000, false));
        d.apply(&one).unwrap();
        assert_eq!(d.radio, Some(RadioReg { resetb: true, port: PortMode::OneROneT }), "1 + 1 channels: 1R1T");
        // and back: 2R2T again, ids and version untouched
        d.apply(&example).unwrap();
        assert_eq!(d.radio, Some(RadioReg::RUN));
        drop(d);
        assert_eq!(f.radio, RadioReg::RUN.encode(), "what the FPGA was told");
        let writes: Vec<_> = f.ops().iter().filter_map(|o| match o {
            Op::Write { addr: regs::RADIO, data } => Some(*data), _ => None }).collect();
        assert_eq!(writes, [0, 3, 1, 3], "the reset (hold, release), 1R1T, 2R2T: unchanged settings are not rewritten");
    }

    #[test]
    fn a_failed_apply_leaves_the_configuration_unknown() {
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        let mut f = Fpga::new(mock::settled);
        let mut d = Device::bring_up(&mut f).unwrap();
        d.apply(&example).unwrap();
        // a rate the driver cannot reach with 2 channels is no
        // configuration: it never reaches apply
        assert!(matches!(example.with_rate(crate::units::RateHz::new(40_000_000).unwrap()), Err(config::ConfigError::Cross { rule: config::CrossRule::RateForChannels { .. }, .. })));
        assert_eq!(d.config(), Some(&example));
        // a change failing on the chip
        let other = example.with_rx_lo(crate::units::LoHz::new(915_000_000).unwrap()).unwrap();
        d.spi().ctrl().rule = |reg, regs| if reg == 0x247 { 0 } else { mock::settled(reg, regs) };
        assert!(matches!(d.apply(&other), Err(Error::Ad9361(ad9361::Error::Poll { reg: 0x247, .. }))));
        assert!(d.config().is_none());
        // the chip is down: what it was asked for is refused until an apply
        assert!(matches!(d.set_test(ad9361::Test::Prbs), Err(Error::Down)));
    }

    /// Any AD9361 error leaves the chip down, and the next apply brings it
    /// up again (RESETB pulse, init) before its plan, which is then the
    /// plan from an unknown state: nothing remembered from before the error
    /// is trusted.
    #[test]
    fn the_apply_after_an_error_starts_from_reset() {
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        let mut f = Fpga::new(mock::settled);
        let mut d = Device::bring_up(&mut f).unwrap();
        d.apply(&example).unwrap();
        let other = example.with_rx_lo(LoHz::new(915_000_000).unwrap()).unwrap();
        d.spi().ctrl().rule = |reg, regs| if reg == 0x247 { 0 } else { mock::settled(reg, regs) };
        assert!(d.apply(&other).is_err());
        // the PLL locks again; the same configuration once more
        d.spi().ctrl().rule = mock::settled;
        let before = d.spi().ctrl().packets.len();
        let mut steps = Vec::new();
        d.apply_with(&other, |c, _, _| steps.push(*c)).unwrap();
        assert_eq!(d.config(), Some(&other));
        let reset = [Op::Write { addr: regs::RADIO, data: 0 }, Op::Wait { us: Micros(RESET_LOW_US) }];
        assert_eq!(d.spi().ctrl().packets[before][..2], reset, "the retry begins with the reset");
        assert_eq!(steps, RadioConfig::changes(None, &other), "the whole plan, from an unknown state");
        // negative control: without an error, the same configuration is no change
        let before = d.spi().ctrl().packets.len();
        d.apply(&other).unwrap();
        assert_eq!(d.spi().ctrl().packets.len(), before);
    }

    /// M7: muting sets both tx attenuations to the maximum and says so in
    /// the configuration remembered; a chip that is down is held in reset.
    #[test]
    fn quiesce_mutes_the_transmitter() {
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        let mut f = Fpga::new(mock::settled);
        let mut d = Device::bring_up(&mut f).unwrap();
        d.apply(&example).unwrap();
        d.quiesce().unwrap();
        assert_eq!(d.config().unwrap().tx().unwrap().chans(), &Chans::Both([TxAtten::MUTE; 2]));
        // the next apply sets the gains again, and only them
        let mut steps = Vec::new();
        d.apply_with(&example, |c, _, _| steps.push(*c)).unwrap();
        assert_eq!(steps.len(), 2, "{steps:?}");
        assert!(steps.iter().all(|c| matches!(c, Change::Gain(Gain::Tx(..)))));
        d.quiesce().unwrap();
        d.spi().ctrl().rule = |reg, regs| if reg == 0x247 { 0 } else { mock::settled(reg, regs) };
        let other = example.with_rx_lo(LoHz::new(915_000_000).unwrap()).unwrap();
        assert!(d.apply(&other).is_err());
        d.quiesce().unwrap();
        drop(d);
        // attenuation 359 = 0x167 on both channels, then the reset held
        let ops = f.ops();
        assert_eq!((spi_writes(&ops, 0x073).last(), spi_writes(&ops, 0x074).last()), (Some(&0x67), Some(&0x01)));
        assert_eq!((spi_writes(&ops, 0x075).last(), spi_writes(&ops, 0x076).last()), (Some(&0x67), Some(&0x01)));
        assert_eq!(f.packets.last().unwrap(), &[Op::Write { addr: regs::RADIO, data: 0 }]);
        assert_eq!(f.radio, 0);
    }

    #[test]
    fn a_rate_change_keeps_chains_and_gains() {
        // what `changes` assumes of a rate change: only the bandwidths go
        let mut f = Fpga::new(mock::settled);
        let mut d = Device::bring_up(&mut f).unwrap();
        for c in [
            Change::Rate(RateHz::new(20_000_000).unwrap()),
            Change::Chains(Chains { rx: Channels::CH0, tx: Channels::CH0 }),
            Change::Gain(Gain::Rx(Ch::Ch0, RxGainIndex::new(30).unwrap())),
            Change::Gain(Gain::Tx(Ch::Ch0, TxAtten::from_gain_db(10.0).unwrap())),
            Change::Rate(RateHz::new(10_000_000).unwrap()),
        ] {
            d.change(&c).unwrap();
        }
        drop(d);
        assert_eq!((f.regs[0x002] & 0xC0, f.regs[0x003] & 0xC0), (0x40, 0x40));
        // attenuation 4 x (89.75 - 10) = 319 = 0x13F: 0x073 low byte, 0x074 bit 8
        assert_eq!((f.regs[0x109], f.regs[0x073], f.regs[0x074], f.regs[0x014]), (30, 0x3F, 0x01, 0x21));
    }

    /// A command packet whose result never came may or may not have run;
    /// it is never sent again, and nothing it left behind (a poll timeout
    /// of the packet before it, read values) is reported by a later call.
    #[test]
    fn a_killed_command_is_not_resent() {
        struct Killed { fpga: Fpga, kill_next: bool, killed: Vec<Vec<Op>> }
        impl Exec for Killed {
            fn exec(&mut self, ops: &[Op]) -> usb::Result<Replies> {
                if std::mem::take(&mut self.kill_next) {
                    self.killed.push(ops.to_vec());
                    return Err(usb::Error::Timeout(7, std::time::Duration::from_secs(1)));
                }
                self.fpga.exec(ops)
            }
        }
        let fpga = Fpga::new(|reg, regs| if reg == 0x247 { 0 } else { mock::settled(reg, regs) });
        let mut b = Spi::new(Killed { fpga, kill_next: false, killed: Vec::new() });
        // a full packet whose lock poll times out, run when the next write is queued
        b.poll(AdReg::new(0x247), 0x02, 0x02, 0).unwrap();
        for _ in 0..124 {
            b.write(AdReg::new(0x3F4), 1).unwrap();
        }
        b.write(AdReg::new(0x3F5), 2).unwrap();
        b.ctrl().kill_next = true;
        let e = b.flush().unwrap_err();
        assert!(e.to_string().contains("0x3f5"), "the error names the lost operation: {e}");
        // the next call runs only its own operations and reports only them
        assert_eq!(b.read([0x3F4].map(AdReg::new)).unwrap(), [1]);
        let k = b.into_ctrl();
        assert_eq!(k.killed, [vec![Op::Spi { device: SpiDevice::Ad9361, word: ad9361::spi_write(AdReg::new(0x3F5), 2) }]]);
        assert_eq!(k.fpga.packets.len(), 2);
        assert_eq!(k.fpga.packets[1], [Op::Spi { device: SpiDevice::Ad9361, word: ad9361::spi_read(AdReg::new(0x3F4)) }], "nothing resent");
    }

    // -- the laws on the FPGA double, over generated configurations ---------

    use proptest::prelude::*;

    /// What the registers of `f` hold, as a configuration's readback.
    fn readback(f: &Fpga) -> ad9361::Readback {
        ad9361::Readback::decode(ad9361::Readback::AD_REGS.map(|a| f.regs[a.get() as usize]), f.radio, f.bands)
    }

    /// The FPGA double, its `fail_at`th command (from 1) lost.
    struct Faulty {
        fpga: Fpga,
        commands: usize,
        fail_at: Option<usize>,
    }

    impl Exec for Faulty {
        fn exec(&mut self, ops: &[Op]) -> usb::Result<Replies> {
            self.commands += 1;
            if self.fail_at == Some(self.commands) {
                return Err(usb::Error::Timeout(7, Duration::from_secs(1)));
            }
            self.fpga.exec(ops)
        }
    }

    /// A step of a receive-only session.
    #[derive(Clone, Debug)]
    enum Step {
        Apply(RadioConfig),
        /// The apply's `n`th command lost: the apply fails, the chip is down.
        Fault(RadioConfig, usize),
        Restart,
    }

    fn any_step() -> impl Strategy<Value = Step> {
        use crate::config::tests::any_config;
        prop_oneof![
            4 => any_config(false).prop_map(Step::Apply),
            1 => (any_config(false), 1..40usize).prop_map(|(c, n)| Step::Fault(c, n)),
            1 => Just(Step::Restart),
        ]
    }

    proptest! {
        #![proptest_config(crate::laws(96))]

        /// The registers a configuration sets do not depend on the way
        /// there: `new` applied after `old` reads back as a fresh `new`
        /// does, and as `Target::of(new)` says.
        #[test]
        fn the_registers_do_not_depend_on_the_configuration_before(
            old in crate::config::tests::any_config(true), new in crate::config::tests::any_config(true)) {
            let t = ad9361::Target::of(&new);
            let mut chain = Device::bring_up(Fpga::new(mock::settled)).unwrap();
            chain.apply(&old).unwrap();
            chain.apply(&new).unwrap();
            prop_assert_eq!(readback(chain.ctrl()).seen_as(&t), Some(t));
            let mut fresh = Device::bring_up(Fpga::new(mock::settled)).unwrap();
            fresh.apply(&new).unwrap();
            prop_assert_eq!(readback(fresh.ctrl()).seen_as(&t), Some(t));
        }

        /// Without a [tx] section nothing transmits: over any session of
        /// receive-only configurations, restarts and lost commands, after
        /// every apply both tx chains are off (0x002 bits 7:6) at the most
        /// attenuation, and no planned change touches the transmitter but a
        /// mute.
        #[test]
        fn a_receive_only_session_never_enables_the_transmitter(steps in proptest::collection::vec(any_step(), 1..8)) {
            let fpga = Fpga::new(mock::settled);
            let Ok(mut d) = Device::bring_up(Faulty { fpga, commands: 0, fail_at: None }) else { panic!("bring-up") };
            for step in &steps {
                match step {
                    Step::Restart => d.restart().unwrap(),
                    Step::Fault(cfg, n) => {
                        let at = d.ctrl().commands + n;
                        d.ctrl().fail_at = Some(at);
                        let r = d.apply(cfg);
                        d.ctrl().fail_at = None;
                        prop_assert!(r.is_err() || d.ctrl().commands < at, "the lost command went unseen");
                    }
                    Step::Apply(cfg) => {
                        for change in RadioConfig::changes(d.config(), cfg) {
                            let mute = matches!(change, Change::Gain(Gain::Tx(_, a)) if a == TxAtten::MUTE);
                            let tx = match change {
                                Change::Lo { direction, .. } => direction == Dir::Tx,
                                Change::Bandwidth(b) => b.direction() == Dir::Tx,
                                Change::Chains(c) => !c.tx.is_empty(),
                                Change::Gain(g) => g.direction() == Dir::Tx,
                                Change::Reference(_) | Change::Rate(_) => false,
                            };
                            prop_assert!(!tx || mute, "{} in a receive-only plan", change);
                        }
                        d.apply(cfg).unwrap();
                        let r = readback(&d.ctrl().fpga);
                        prop_assert_eq!(r.txfilt & 0xC0, 0, "a tx chain on");
                        prop_assert_eq!(r.tx_atten, [TxAtten::MUTE.get(); 2]);
                    }
                }
            }
        }
    }

    /// The gate's edge: the first apply after a bring-up (initialisation
    /// leaves TX1 on, at the most attenuation) switches the tx chain off.
    #[test]
    fn the_first_receive_only_apply_switches_the_transmitter_off() {
        let mut d = Device::bring_up(Fpga::new(mock::settled)).unwrap();
        assert_eq!(readback(d.ctrl()).txfilt & 0xC0, 0x40, "initialisation leaves TX1 on");
        let rx = RadioConfig::parse("rate_hz = 1e6\n[rx]\nlo_hz = 100e6\nbandwidth_hz = 1e6\nch0 = { gain_db = 30 }\n").unwrap();
        d.apply(&rx).unwrap();
        let r = readback(d.ctrl());
        assert_eq!((r.txfilt & 0xC0, r.tx_atten), (0, [TxAtten::MUTE.get(); 2]));
    }


    /// The highest rx LO a configuration has is applied, at the widest rx
    /// filter (61.44 MS/s, 56 MHz: the calibration's tx LO lands on 6 GHz
    /// exactly) and after a rate change that retunes the filter; the case
    /// that used to fail at 6 GHz is refused when parsed.
    #[test]
    fn the_highest_rx_lo_a_configuration_has_is_applied() {
        let at = |rate: &str, bw: &str, lo: &str| RadioConfig::parse(&format!(
            "rate_hz = {rate}\n[rx]\nlo_hz = {lo}\nbandwidth_hz = {bw}\nch0 = {{ gain_db = 0 }}\n"));
        let mut d = Device::bring_up(Fpga::new(mock::settled)).unwrap();
        d.apply(&at("61.44e6", "56e6", "5986000000").unwrap()).unwrap();
        d.apply(&at("1e6", "800e3", "5986000000").unwrap()).unwrap();
        d.apply(&at("61.44e6", "56e6", "5986000000").unwrap()).unwrap();
        assert!(at("1e6", "800e3", "6e9").is_err());
    }

}
