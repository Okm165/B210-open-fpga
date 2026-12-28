// SPDX-License-Identifier: GPL-3.0-or-later

//! The board's life as types: each state is a value that exists only once
//! the hardware has confirmed it, and each resource is closed by its owner
//! on every path (docs/DESIGN.md, Lifecycle).
//!
//! ```text
//!   Board::open_unidentified
//!                      the link checked (SuperSpeed, 1024-byte packets),
//!                      the result transfers queued: raw registers only
//!     .identify() / .load(image)
//!                  ->  Board<Identified>, or the error and the board
//!                      unidentified (Board::open opens and identifies)
//!     .bring_up(cfg) -> Radio: the AD9361 reset, identified, initialised,
//!                      cfg applied; on an error the chip held in reset
//!                      and the identified board given back
//!       .apply(cfg)    only the differences; any AD9361 error leaves the
//!                      chip down and the next apply starts from reset
//!       .close() / drop  the transmitter muted, or, if the chip is down
//!                      or the mute fails, the chip held in reset;
//!                      close reports a failure, drop cannot
//!     .rx()            Rx, from a Board or a Radio
//!     .split()         Rx and Tx from a Radio, which owns the transmitter
//!     .split_unowned() Rx and Tx from a Board: nothing mutes
//!       Rx::stream ->  RxStream: START .. END_OF_BURST, closed on drop
//!       Tx::send       a tx burst, closed on any error
//! ```
//!
//! A stream needs the FPGA and a running sample clock, not a radio this
//! process configured: `b210 capture` streams from a `Board` whose AD9361
//! `b210-radio apply` set up, which is why `Rx` comes from either. While a
//! stream or burst borrows it, nothing else can reach the board: a
//! configuration cannot change under a running stream.

use crate::ad9361::{self, DataPortDelays, Test};
use crate::config::{Change, RadioConfig};
use crate::device::{self, Device, PollRecord, Probe, Stats};
use crate::image::FpgaImage;
use crate::proto::{Event, Header, Op};
use crate::regs::{self, PortMode, RadioReg, RxSource};
use crate::sample::StreamChannels;
use crate::units::MeasuredKsps;
use crate::setup::{BoardProfile, Setup};
use crate::stream::{self, RxStream, Shape};
use crate::usb::{self, Ctrl, Link, Nusb, Transport, Warning};
use std::time::{Duration, Instant};

/// The FPGA image a board runs, as its registers identify it
/// (PROTOCOL.md 6: id, version, build).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Image {
    /// `version` [31:16]: the protocol the image speaks.
    pub protocol: u16,
    /// `version` [15:0].
    pub build: u16,
    /// `build`: the first 32 bits of the source commit.
    pub commit: u32,
}

/// The one text of an image's identity, for every tool that names it: each
/// field under its register's name (`b210 load` once called the commit
/// "build" and `b210-radio` the build number, and they disagreed).
impl std::fmt::Display for Image {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        write!(f, "protocol {}, build {}, commit {:08x}", self.protocol, self.build, self.commit)
    }
}

// -- reading the FPGA's registers --------------------------------------------------

/// What reading the board's clock and time can find besides a USB error.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error(transparent)]
    Usb(#[from] usb::Error),
    #[error("the board measures {got} S/s (the FPGA's rate register, median of 7 windows of 1 ms), the configuration says {want}")]
    Rate { got: f64, want: f64 },
    #[error("no sample clock: the AD9361 is not running (`b210-radio apply CONFIG`)")]
    NoSampleClock,
    #[error("the sample time stopped at {at}, short of {want}: the sample clock stopped, or a reset of the \
             AD9361 set it to 0")]
    TimeStopped { at: u64, want: u64 },
}

/// Register reads in one command packet each call. `usb::Ctrl` has them,
/// and `Rx`, the stream side of a board, which may read the FPGA's
/// registers but writes only its own.
pub trait Registers {
    /// Registers in one command packet, so they describe the same moment.
    fn read_all(&mut self, addrs: &[regs::FpgaReg]) -> usb::Result<Vec<u32>>;

    fn read(&mut self, addr: regs::FpgaReg) -> usb::Result<u32> {
        Ok(self.read_all(&[addr])?[0])
    }
}

impl<T: Transport> Registers for Ctrl<T> {
    fn read_all(&mut self, addrs: &[regs::FpgaReg]) -> usb::Result<Vec<u32>> {
        Ctrl::read_all(self, addrs)
    }

    fn read(&mut self, addr: regs::FpgaReg) -> usb::Result<u32> {
        Ctrl::read(self, addr)
    }
}

/// The time now (`regs::time`: time_lo, then time_hi, in one command).
pub fn now(ctrl: &mut impl Registers) -> usb::Result<u64> {
    let r = ctrl.read_all(&[regs::TIME_LO, regs::TIME_HI])?;
    Ok(regs::time(r[0], r[1]))
}

/// One reading of the board's health (`regs::Health`), one command.
pub fn health(ctrl: &mut impl Registers) -> usb::Result<regs::Health> {
    let r = ctrl.read_all(&regs::HEALTH_REGS)?;
    Ok(regs::Health::decode(std::array::from_fn(|i| r[i])))
}

/// The event counters now (`regs::Counters`), one command.
pub fn counters(ctrl: &mut impl Registers) -> usb::Result<regs::Counters> {
    let r = ctrl.read_all(&regs::Counters::REGS)?;
    Ok(regs::Counters::from_words(std::array::from_fn(|i| r[i])))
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
pub fn wait_until(ctrl: &mut impl Registers, tick: u64, rate: f64) -> Result<(), Error> {
    const STALLS: usize = 3;
    let mut last = now(ctrl)?;
    let mut stalls = 0;
    while last < tick {
        let s = (tick - last) as f64 / rate;
        std::thread::sleep(Duration::from_secs_f64(if s.is_finite() { s.clamp(0.0, 0.1) } else { 0.1 }));
        let t = now(ctrl)?;
        stalls = if t <= last { stalls + 1 } else { 0 };
        if t < last || stalls >= STALLS {
            return Err(Error::TimeStopped { at: t, want: tick });
        }
        last = t;
    }
    Ok(())
}

/// Windows of the rate register `sample_rate` takes the median of.
const RATE_WINDOWS: usize = 7;

/// The sample rate the sample domain sees, from the bus side's count of
/// strobes per 1 ms window (0x005, kS/s): the median (`regs::median`) of
/// `RATE_WINDOWS` windows read 1.1 ms apart. A stopped sample clock is an
/// error: the AD9361 must be running before any stream.
pub fn sample_rate(ctrl: &mut impl Registers) -> Result<f64, Error> {
    let mut ksps = [MeasuredKsps(0); RATE_WINDOWS];
    for (i, k) in ksps.iter_mut().enumerate() {
        if i > 0 {
            std::thread::sleep(Duration::from_micros(1100));
        }
        *k = MeasuredKsps(ctrl.read(regs::SAMPLE_RATE)?);
    }
    match regs::median(ksps) {
        MeasuredKsps(0) => Err(Error::NoSampleClock),
        k => Ok(k.0 as f64 * 1e3),
    }
}

/// `sample_rate` once it agrees with the configured `want`, Hz
/// (`regs::rate_agrees`): for a stream right after an apply. The register
/// counts one 1 ms window, and one that the AD9361's relocking falls into
/// reads wrong (measured: 114.689 and 49.152 MS/s just after a 61.44 MS/s
/// apply), or 0 while the sample path restarts. 100 readings, 2 ms apart,
/// bound it. A clock that reads 0 for the whole bound is no clock
/// (`Error::NoSampleClock`); any other rate, a wrong one (`Error::Rate`).
pub fn settled_rate(ctrl: &mut impl Registers, want: f64) -> Result<f64, Error> {
    let mut got = 0.0;
    for _ in 0..100 {
        got = match sample_rate(ctrl) {
            Ok(rate) => rate,
            // not yet running: unsettled, like a wrong window
            Err(Error::NoSampleClock) => 0.0,
            Err(e) => return Err(e),
        };
        if regs::rate_agrees(MeasuredKsps((got / 1e3) as u32), want) {
            return Ok(got);
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    Err(if got == 0.0 { Error::NoSampleClock } else { Error::Rate { got, want } })
}

/// A board whose FPGA image is not identified (the FPGA may hold none, or
/// an image of another protocol): raw register access, the FX3's state,
/// and the ways to an identified board (`identify`, `load`).
pub struct Unidentified;

/// A board whose FPGA runs this project's image of this host's protocol.
pub struct Identified(Image);

/// The board, open: the control side and the two data endpoints, in the
/// state `S` of its FPGA image (`Unidentified`, `Identified`). What each
/// state allows is all it has: raw register writes only unidentified;
/// streams, AD9361 probes and the bring-up only identified.
///
/// What a state lacks does not compile. An identified board has no raw
/// access (its writes are typed, an AD9361 write is a configuration's):
///
/// ```compile_fail,E0599
/// fn write(b: &mut b210::board::Board) { b.raw(); }
/// ```
///
/// An unidentified board has no streams, no AD9361 and no bring-up:
///
/// ```compile_fail,E0599
/// use b210::board::{Board, Unidentified};
/// fn stream(b: &mut Board<b210::usb::Nusb, Unidentified>) { b.rx(); }
/// ```
///
/// ```compile_fail,E0599
/// use b210::board::{Board, Unidentified};
/// fn probe(b: &mut Board<b210::usb::Nusb, Unidentified>) { let _ = b.ad9361_read([b210::ad9361::AdReg::new(0x037)]); }
/// ```
///
/// nor through the bus beneath the driver:
///
/// ```compile_fail,E0624
/// use b210::board::{Board, Unidentified};
/// fn write(b: &mut Board<b210::usb::Nusb, Unidentified>) { let _ = b210::device::Spi::new(b.raw()); }
/// ```
///
/// ```compile_fail,E0599
/// use b210::{board::{Board, Unidentified}, config::RadioConfig, usb::Nusb};
/// fn up(b: Board<Nusb, Unidentified>, cfg: &RadioConfig) { let _ = b.bring_up(cfg); }
/// ```
///
/// A board's transmitter has no owner that mutes it, and its `split` says
/// so (`split_unowned`; a `Radio`'s `split` mutes):
///
/// ```compile_fail,E0599
/// fn both(b: &mut b210::board::Board) { let _ = b.split(); }
/// ```
pub struct Board<T: Transport = Nusb, S = Identified> {
    state: S,
    ctrl: Ctrl<T>,
    rx: T::In,
    tx: T::Out,
    depth: usize,
    warnings: Vec<Warning>,
    /// The unit's measurements, which every bring-up sets.
    profile: BoardProfile,
}

impl Board<Nusb> {
    /// Open the board `setup` selects (`usb::open`, with its depth of
    /// buffering per data direction), check its link and identify its FPGA
    /// image (`Board::new`); its bring-ups set the setup's profile.
    pub fn open(setup: &Setup) -> usb::Result<Self> {
        Ok(Board::new(usb::open(&setup.device.value, setup.depth_ms.value)?)?.with_profile(setup.profile.value))
    }
}

impl Board<Nusb, Unidentified> {
    /// Open the board and check its link, but not the FPGA image
    /// (`Board::unidentified`): `b210 load`, `state`, `read`, `write`.
    pub fn open_unidentified(setup: &Setup) -> usb::Result<Self> {
        Ok(Board::unidentified(usb::open(&setup.device.value, setup.depth_ms.value)?)?.with_profile(setup.profile.value))
    }
}

impl<T: Transport, S> Board<T, S> {
    /// What opening found working but not as planned, for the caller to
    /// say.
    pub fn warnings(&self) -> &[Warning] {
        &self.warnings
    }

    /// Transfers planned per data direction.
    pub fn depth(&self) -> usize {
        self.depth
    }

    /// The unit's profile, which every bring-up sets (the default: the
    /// board the defaults were measured on).
    pub fn with_profile(mut self, profile: BoardProfile) -> Self {
        self.profile = profile;
        self
    }

    pub fn profile(&self) -> BoardProfile {
        self.profile
    }

    /// The control side, for the crate's tests.
    #[cfg(test)]
    pub(crate) fn ctrl(&mut self) -> &mut Ctrl<T> {
        &mut self.ctrl
    }

    fn with_state<N>(self, state: N) -> Board<T, N> {
        let Board { ctrl, rx, tx, depth, warnings, profile, .. } = self;
        Board { state, ctrl, rx, tx, depth, warnings, profile }
    }
}

impl<T: Transport> Board<T, Unidentified> {
    /// A board on `link` whose FPGA is not identified, refused below
    /// SuperSpeed (`Link::check`) before anything is sent.
    pub fn unidentified(link: Link<T>) -> usb::Result<Self> {
        link.check()?;
        let Link { transport, tx, rx, cmd, rsp, depth, warnings } = link;
        Ok(Board { state: Unidentified, ctrl: Ctrl::start(transport, cmd, rsp), rx, tx, depth, warnings, profile: BoardProfile::default() })
    }

    /// Read id, version and build in one command and refuse an image that
    /// is not this project's ([`usb::Error::NotOurImage`]) or speaks a
    /// protocol other than [`regs::PROTOCOL_VERSION`] ([`usb::Error::Protocol`]).
    /// An FPGA that does not answer is [`usb::Error::NoImage`]. Refused,
    /// the board comes back unidentified.
    // the board comes back by value, as `Device::bring_up` gives back its
    // transport: no Box on the rare path
    #[allow(clippy::result_large_err)]
    pub fn identify(mut self) -> Result<Board<T>, (usb::Error, Self)> {
        match identify(&mut self.ctrl) {
            Ok(image) => Ok(self.with_state(Identified(image))),
            Err(e) => Err((e, self)),
        }
    }

    /// Load an FPGA image ([`FpgaImage::open`] checked it against its
    /// record), start the bus, wait until the image answers (`Ctrl::sync`,
    /// reading its id) and identify it. An image of another protocol, or
    /// whose identity is not its record's ([`usb::Error::NotRecorded`]), is
    /// loaded, but refused: the board comes back unidentified.
    // the board comes back by value, as `Device::bring_up` gives back its
    // transport: no Box on the rare path
    #[allow(clippy::result_large_err)]
    pub fn load(mut self, image: &FpgaImage) -> Result<Board<T>, (usb::Error, Self)> {
        let loaded = self.ctrl.load_fpga(image.bytes()).and_then(|_| self.ctrl.sync(Op::Read { addr: regs::ID }));
        if let Err(e) = loaded {
            return Err((e, self));
        }
        let board = self.identify()?;
        match image.record() {
            Some(r) if !r.identity.agrees(&board.image()) => {
                let e = usb::Error::NotRecorded { loaded: board.image(), record: r.path.clone(), recorded: r.identity };
                Err((e, board.with_state(Unidentified)))
            }
            _ => Ok(board),
        }
    }

    /// Raw access: every mapped FPGA register, read or written (`regs::MAP`
    /// refuses the rest), the FX3's state. Only on an unidentified board:
    /// an identified one writes through its typed calls.
    pub fn raw(&mut self) -> &mut Ctrl<T> {
        &mut self.ctrl
    }
}

/// Read id, version and build in one command; the image if it is this
/// project's, of this host's protocol (`Board::identify`).
fn identify<T: Transport>(ctrl: &mut Ctrl<T>) -> usb::Result<Image> {
    let r = match ctrl.read_all(&[regs::ID, regs::VERSION, regs::BUILD]) {
        Ok(r) => r,
        Err(e @ (usb::Error::Timeout(..) | usb::Error::NotTaken(..))) => return Err(usb::Error::NoImage(Box::new(e))),
        Err(e) => return Err(e),
    };
    if r[0] != regs::ID_VALUE {
        return Err(usb::Error::NotOurImage(r[0]));
    }
    let image = Image { protocol: (r[1] >> 16) as u16, build: r[1] as u16, commit: r[2] };
    if image.protocol != regs::PROTOCOL_VERSION {
        return Err(usb::Error::Protocol { image: image.protocol, build: image.build, commit: image.commit, host: regs::PROTOCOL_VERSION });
    }
    Ok(image)
}

/// What `Board::bring_up_with` shows its observer, with the time it took
/// and a probe of the chip: the chip up (reset, product id, init), each
/// change of the configuration (`Radio::apply_with`), or the error that
/// ended it, before the chip is held in reset.
pub enum Progress<'c> {
    Up,
    Change(&'c Change),
    Failed(&'c device::Error),
}

impl<T: Transport> Board<T> {
    /// A board on `link`, refused below SuperSpeed (`Link::check`) before
    /// anything is sent, its FPGA image identified (`identify`): one that
    /// is not this project's, or speaks another protocol version, is
    /// refused before anything is written to it.
    pub fn new(link: Link<T>) -> usb::Result<Self> {
        Board::unidentified(link)?.identify().map_err(|(e, _)| e)
    }

    /// The image identified at open or load.
    pub fn image(&self) -> Image {
        self.state.0
    }

    /// The FPGA's health registers, read at one moment (`board::health`).
    pub fn health(&mut self) -> usb::Result<regs::Health> {
        health(&mut self.ctrl)
    }

    /// The ring high-water marks cleared (`RX_HWM`, `TX_HWM`): the only
    /// FPGA writes outside a stream's own and the radio's (`b210 monitor`).
    pub fn clear_ring_marks(&mut self) -> usb::Result<()> {
        self.ctrl.write(regs::RX_HWM, 0)?;
        self.ctrl.write(regs::TX_HWM, 0)
    }

    /// The FPGA's RADIO register: the AD9361's reset pin and the data
    /// port's mode.
    pub fn radio_reg(&mut self) -> usb::Result<RadioReg> {
        Ok(RadioReg::decode(self.ctrl.read(regs::RADIO)?))
    }

    /// AD9361 registers, read over SPI: a probe, nothing written (an
    /// AD9361 write goes through a `Radio`'s configuration).
    pub fn ad9361_read<const N: usize>(&mut self, regs: [ad9361::AdReg; N]) -> Result<[u8; N], device::Error> {
        use crate::ad9361::Bus;
        Ok(device::Spi::new(&mut self.ctrl).read(regs)?)
    }

    /// The rx sample rate the AD9361 runs at, read back from its registers
    /// (`device::configured_rate`): what a capture records. The FPGA's rate
    /// register (`board::sample_rate`) counts whole kS/s; it is a check
    /// that the clock runs, not the rate.
    pub fn configured_rate(&mut self) -> Result<f64, device::Error> {
        device::configured_rate(&mut self.ctrl)
    }

    /// The AD9361's data-port test mode, read back (`device::test_mode`):
    /// whether a radio stream carries the ADC or a test signal.
    pub fn chip_test(&mut self) -> Result<Test, device::Error> {
        device::test_mode(&mut self.ctrl)
    }

    /// The rx LO, gains and bandwidth the AD9361 holds, read back
    /// (`device::rx_readback`): what a recording states.
    pub fn rx_readback(&mut self) -> Result<crate::ad9361::RxReadback, device::Error> {
        device::rx_readback(&mut self.ctrl)
    }

    /// The rx side: streams and register reads.
    pub fn rx(&mut self) -> Rx<'_, T> {
        Rx { ctrl: &mut self.ctrl, pipe: &mut self.rx, depth: self.depth }
    }

    /// Both sides, for a tx burst on its own thread while rx streams, from
    /// a board whose AD9361 this process did not configure: nothing here
    /// owns its transmitter or mutes it (a `Radio`'s `split` does).
    pub fn split_unowned(&mut self) -> (Rx<'_, T>, Tx<'_, T>) {
        (Rx { ctrl: &mut self.ctrl, pipe: &mut self.rx, depth: self.depth }, Tx { pipe: &mut self.tx, depth: self.depth })
    }

    /// Pulse the AD9361's reset and read its product id (`device::reset`),
    /// an rx stream left running stopped and read out first, as before
    /// every reset of the chip (`bring_up`).
    pub fn reset_chip(&mut self) -> Result<u8, device::Error> {
        stream::stop_left_running(&mut self.ctrl, &mut self.rx)?;
        Ok(device::reset(&mut self.ctrl)?)
    }

    /// Hold the AD9361 in reset (`device::hold_reset`), an rx stream left
    /// running stopped and read out first.
    pub fn hold_chip_in_reset(&mut self) -> Result<(), device::Error> {
        stream::stop_left_running(&mut self.ctrl, &mut self.rx)?;
        Ok(device::hold_reset(&mut self.ctrl)?)
    }

    /// Reset the AD9361, require its product id, run its initialisation
    /// and apply `cfg` (`Radio::apply`): the radio configured, never up
    /// and unconfigured. An rx stream left running is
    /// stopped and read out first (`stream::stop_left_running`: a reset
    /// under it can hold the sample path in reset). On an error the chip is
    /// held in reset and the identified board comes back with it.
    // the board comes back by value, as `Device::bring_up` gives back its
    // transport: no Box on the rare path
    #[allow(clippy::result_large_err)]
    pub fn bring_up(self, cfg: &RadioConfig) -> Result<Radio<T>, (device::Error, Board<T>)> {
        self.bring_up_with(cfg, |_, _, _| {})
    }

    /// `bring_up`, calling `after` once the chip is up, after each change
    /// of the configuration, and with the error that ends it (each with
    /// its time and a probe of the chip).
    // the board comes back by value, as `Device::bring_up` gives back its
    // transport: no Box on the rare path
    #[allow(clippy::result_large_err)]
    pub fn bring_up_with(mut self, cfg: &RadioConfig, mut after: impl FnMut(Progress<'_>, Duration, &mut Probe<'_, Ctrl<T>>))
        -> Result<Radio<T>, (device::Error, Board<T>)> {
        let t = Instant::now();
        if let Err(e) = stream::stop_left_running(&mut self.ctrl, &mut self.rx) {
            return Err((e.into(), self));
        }
        let Board { state, ctrl, mut rx, tx, depth, warnings, profile } = self;
        let mut dev = match Device::bring_up_as(ctrl, profile) {
            Ok(dev) => dev,
            Err((e, ctrl)) => return Err((e, Board { state, ctrl, rx, tx, depth, warnings, profile })),
        };
        after(Progress::Up, t.elapsed(), &mut dev.probe());
        let mut step = Instant::now();
        let applied = apply_retrying(&mut dev, &mut rx, cfg, &mut |c, took, p| {
            after(Progress::Change(c), took, p);
            step = Instant::now();
        });
        match applied {
            Ok(tx_quad_retry) => Ok(Radio { dev, rx, tx, depth, closed: false, tx_quad_retry }),
            Err(e) => {
                after(Progress::Failed(&e), step.elapsed(), &mut dev.probe());
                // nothing transmits from the board given back: a failed
                // apply leaves the chip down, and down it is held in reset
                // (a failure of that too is the failure Drop of a Radio
                // ignores; the apply's error is the one returned)
                let _ = dev.quiesce();
                Err((e, Board { state, ctrl: dev.into_ctrl(), rx, tx, depth, warnings, profile }))
            }
        }
    }
}

#[cfg(test)]
impl<T: Transport> Board<T> {
    /// The chip reset, identified and initialised, no configuration
    /// applied: the state `bring_up` never returns, for
    /// the crate's tests that measure an apply from it.
    #[allow(clippy::result_large_err)]
    pub(crate) fn bring_up_bare(mut self) -> Result<Radio<T>, (device::Error, Board<T>)> {
        if let Err(e) = stream::stop_left_running(&mut self.ctrl, &mut self.rx) {
            return Err((e.into(), self));
        }
        let Board { state, ctrl, rx, tx, depth, warnings, profile } = self;
        match Device::bring_up_as(ctrl, profile) {
            Ok(dev) => Ok(Radio { dev, rx, tx, depth, closed: false, tx_quad_retry: None }),
            Err((e, ctrl)) => Err((e, Board { state, ctrl, rx, tx, depth, warnings, profile })),
        }
    }
}

/// `Device::apply_with`, a stream left running stopped before a reset; a
/// TX quadrature calibration of the port in use that misses at every RX
/// NCO phase retried once after a reset (`Radio::apply_with`); the retry,
/// if one was needed.
fn apply_retrying<T: Transport>(dev: &mut Device<Ctrl<T>>, rx: &mut T::In, cfg: &RadioConfig,
                                after: &mut impl FnMut(&Change, Duration, &mut Probe<'_, Ctrl<T>>))
    -> Result<Option<TxQuadRetry>, device::Error> {
    if dev.is_down() {
        // the apply begins with the reset
        stream::stop_left_running(dev.ctrl(), rx)?;
    }
    match dev.apply_with(cfg, &mut *after) {
        Err(device::Error::Ad9361(crate::ad9361::Error::TxQuadCal { port, status })) => {
            stream::stop_left_running(dev.ctrl(), rx)?;
            dev.restart()?;
            dev.apply_with(cfg, &mut *after)?;
            Ok(Some(TxQuadRetry { port, status }))
        }
        r => r.map(|()| None),
    }
}

/// The board with its AD9361 brought up: configurations are applied to it.
/// Every state it records was confirmed by the chip (`device`); dropping
/// it mutes the transmitter.
pub struct Radio<T: Transport = Nusb> {
    dev: Device<Ctrl<T>>,
    rx: T::In,
    tx: T::Out,
    depth: usize,
    /// `close` ran: Drop does not quiesce again.
    closed: bool,
    /// The last apply's retry, if it needed one (`tx_quadrature_retry`).
    tx_quad_retry: Option<TxQuadRetry>,
}

/// An apply whose TX quadrature calibration of the port in use missed at
/// every RX NCO phase (`ad9361::Error::TxQuadCal`), and converged once the
/// chip was reset and the configuration applied again: the port and the
/// status of the miss.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxQuadRetry {
    pub port: char,
    pub status: [u8; 2],
}

impl std::fmt::Display for TxQuadRetry {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "the TX quadrature calibration of TX port {} missed at every phase (0x0A7 = {:#04x}, 0x0A8 = {:#04x}; \
                   bits 1:0 LO leakage, sideband); recalibrated after a reset: converged", self.port, self.status[0], self.status[1])
    }
}

impl<T: Transport> Radio<T> {
    /// Take the chip from the configuration it holds to `cfg`, writing only
    /// the differences (`RadioConfig::changes`). After an earlier error the chip
    /// is down and this brings it up first. Any error leaves it down.
    pub fn apply(&mut self, cfg: &RadioConfig) -> Result<(), device::Error> {
        self.apply_with(cfg, |_, _, _| {})
    }

    /// `apply`, calling `after` with each change, its duration and a probe
    /// of the chip (its bus counts, polls and registers).
    ///
    /// A TX quadrature calibration of the port in use that misses at every
    /// RX NCO phase (`ad9361::Error::TxQuadCal`) is retried once: the chip
    /// reset through `restart` and the whole configuration applied again,
    /// the retry recorded (`tx_quadrature_retry`) for the caller to report.
    /// On the board such a miss came about 1 apply in 30, on the old host
    /// too, and the next fresh bring-up converged; a second miss is the
    /// error. `after` sees the second plan's changes after the first's.
    pub fn apply_with(&mut self, cfg: &RadioConfig, mut after: impl FnMut(&Change, Duration, &mut Probe<'_, Ctrl<T>>))
        -> Result<(), device::Error> {
        self.tx_quad_retry = None;
        self.tx_quad_retry = apply_retrying(&mut self.dev, &mut self.rx, cfg, &mut after)?;
        Ok(())
    }

    /// The configuration the chip holds, if known.
    pub fn config(&self) -> Option<&RadioConfig> {
        self.dev.config()
    }

    /// Bring the chip up again from reset; its configuration is then
    /// unknown until the next `apply`.
    pub fn restart(&mut self) -> Result<(), device::Error> {
        stream::stop_left_running(self.dev.ctrl(), &mut self.rx)?;
        self.dev.restart()
    }

    /// Select a digital test mode at the chip's data port. It stays until
    /// the chip is reset; it is no configuration value.
    pub fn set_test(&mut self, test: Test) -> Result<(), device::Error> {
        self.dev.set_test(test)
    }

    /// The chip's data port delays (registers 0x006, 0x007).
    pub fn set_delays(&mut self, rx: DataPortDelays, tx: DataPortDelays) -> Result<(), device::Error> {
        self.dev.set_delays(rx, tx)
    }

    /// AD9361 registers, read over SPI (nothing remembered changes).
    pub fn read<const N: usize>(&mut self, regs: [ad9361::AdReg; N]) -> Result<[u8; N], device::Error> {
        self.dev.read(regs)
    }

    /// The AD9361 bus's counts.
    pub fn stats(&mut self) -> Stats {
        self.dev.stats()
    }

    /// Every poll's outcome since the last call.
    pub fn take_polls(&mut self) -> Vec<PollRecord> {
        self.dev.take_polls()
    }

    /// Mute the transmitter (both tx gains to 0 dB, the maximum
    /// attenuation); a chip that is down, or whose mute fails, is held in
    /// reset (`device::Error::QuiesceFailed` says which). Dropping the
    /// radio does this; `close` does it and reports the outcome.
    pub fn quiesce(&mut self) -> Result<(), device::Error> {
        self.dev.quiesce()
    }

    /// The checked way out: `quiesce`, its error returned (Drop can only
    /// ignore it). The endpoints are released as on a drop.
    pub fn close(mut self) -> Result<(), device::Error> {
        self.closed = true;
        self.dev.quiesce()
    }

    /// A TX quadrature calibration that did not converge with nothing
    /// transmitting, to report (`ad9361::Ad9361::tx_quadrature_miss`).
    pub fn tx_quadrature_miss(&mut self) -> Option<crate::ad9361::TxQuadMiss> {
        self.dev.tx_quadrature_miss()
    }

    /// The last apply's TX quadrature calibration of the port in use, if
    /// it missed and converged after a reset (`apply_with`), to report.
    pub fn tx_quadrature_retry(&self) -> Option<TxQuadRetry> {
        self.tx_quad_retry
    }

    /// The rx sample rate the AD9361 runs at, read back (`Board::configured_rate`).
    pub fn configured_rate(&mut self) -> Result<f64, device::Error> {
        device::configured_rate(self.dev.ctrl())
    }

    /// The AD9361's data-port test mode, read back (`Board::chip_test`).
    pub fn chip_test(&mut self) -> Result<Test, device::Error> {
        device::test_mode(self.dev.ctrl())
    }

    /// Hold the chip in reset; the next `apply` brings it up. An rx stream
    /// left running is stopped and read out first.
    pub fn hold_reset(&mut self) -> Result<(), device::Error> {
        stream::stop_left_running(self.dev.ctrl(), &mut self.rx)?;
        self.dev.hold_reset()
    }

    /// The rx side: streams and register reads.
    pub fn rx(&mut self) -> Rx<'_, T> {
        Rx { ctrl: self.dev.ctrl(), pipe: &mut self.rx, depth: self.depth }
    }

    /// Both sides, for a tx burst on its own thread while rx streams.
    pub fn split(&mut self) -> (Rx<'_, T>, Tx<'_, T>) {
        (Rx { ctrl: self.dev.ctrl(), pipe: &mut self.rx, depth: self.depth }, Tx { pipe: &mut self.tx, depth: self.depth })
    }
}

impl<T: Transport> Drop for Radio<T> {
    fn drop(&mut self) {
        // nothing to report to on the way out (`close` reports); a failed
        // mute still ends with the chip held in reset (`quiesce`)
        if !self.closed {
            let _ = self.dev.quiesce();
        }
    }
}

/// The rx side of a board: rx streams, FPGA register reads, events. It
/// writes no register but its stream's own.
pub struct Rx<'a, T: Transport> {
    ctrl: &'a mut Ctrl<T>,
    pipe: &'a mut T::In,
    depth: usize,
}

impl<T: Transport> Rx<'_, T> {
    /// Start a stream of `shape` from `source`, as
    /// `stream::RxStream` describes; run it with `RxStream::run`.
    pub fn stream(&mut self, shape: Shape, source: RxSource) -> stream::Result<RxStream<'_, T>> {
        RxStream::start(self.ctrl, self.pipe, self.depth, shape, source)
    }

    /// The channels the data port carries now, a stream's default: both
    /// in 2R2T, channel 0 in 1R1T (`regs::RadioReg`'s port mode, which the
    /// last apply set from its configuration's channels).
    pub fn port_channels(&mut self) -> usb::Result<StreamChannels> {
        Ok(self.port_mode()?.channels())
    }

    /// The data port's mode now (`regs::RADIO`).
    pub fn port_mode(&mut self) -> usb::Result<PortMode> {
        Ok(RadioReg::decode(self.ctrl.read(regs::RADIO)?).port)
    }

    /// Event records met on the result endpoint since the last call.
    pub fn drain_events(&mut self) -> Vec<Event> {
        self.ctrl.drain_events()
    }
}

impl<T: Transport> Registers for Rx<'_, T> {
    fn read_all(&mut self, addrs: &[regs::FpgaReg]) -> usb::Result<Vec<u32>> {
        self.ctrl.read_all(addrs)
    }
}

/// The tx side of a board: bursts.
pub struct Tx<'a, T: Transport> {
    pipe: &'a mut T::Out,
    depth: usize,
}

impl<T: Transport> Tx<'_, T> {
    /// Send `packets` (a burst: `stream::burst`) with at most `depth`
    /// transfers in flight and wait for the last; the packets sent. `lead`
    /// is the time until the burst's first tick. On any error, or a panic
    /// unwinding, the queued transfers are cancelled and the burst is
    /// closed with a header-only END_OF_BURST.
    pub fn send(&mut self, packets: impl IntoIterator<Item = (Header, Vec<i16>)>, lead: Duration) -> stream::Result<u64> {
        stream::send(self.pipe, packets, self.depth, lead)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::RadioConfig;
    use crate::fake::{self, Fake, Faults, Handle, Model};
    use crate::proto::{self, Flags, Format, Kind, Op};
    use crate::usb::Pipe;
    use crate::regs::{self, rx_source};
    use crate::stream::{burst, Check, Error as StreamError};
    use nusb::Speed;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::MutexGuard;

    const DEPTH: usize = 4;
    const TWO: Shape = Shape::new(Format::Sc12, StreamChannels::Both);
    const ONE: Shape = Shape::new(Format::Sc16, StreamChannels::Ch0);
    const RX_ONLY: &str = "rate_hz = 30.72e6\n[rx]\nlo_hz = 915e6\nbandwidth_hz = 10e6\nch0 = { gain_db = 40 }\nch1 = { gain_db = 40 }\n";

    fn board(faults: Faults) -> (Board<Fake>, Handle) {
        let (link, model) = fake::link(faults, DEPTH);
        let Ok(mut b) = Board::new(link) else { panic!("the fake's link is SuperSpeed") };
        // the data port in 2R2T, as an applied two-channel configuration leaves it
        b.ctrl().write(regs::RADIO, RadioReg::RUN.encode()).unwrap();
        (b, model)
    }

    fn radio(faults: Faults) -> (Radio<Fake>, Handle) {
        let (link, model) = fake::link(faults, DEPTH);
        let Ok(b) = Board::new(link) else { panic!("the fake's link is SuperSpeed") };
        let Ok(r) = b.bring_up_bare() else { panic!("bring-up on the fake") };
        (r, model)
    }

    fn m(h: &Handle) -> MutexGuard<'_, Model> {
        fake::lock(h)
    }

    fn pattern(t: u64) -> [i16; 4] {
        std::array::from_fn(|k| rx_source::pattern(t, k))
    }

    /// After a stream, whichever way it ended: rx_ctrl stopped by exactly
    /// `stops` STOP writes, every packet read (the END_OF_BURST included)
    /// and no transfer left on the endpoint.
    fn closed(b: &Board<Fake>, h: &Handle, stops: usize) {
        let m = m(h);
        assert!(!m.running(), "rx_ctrl still running");
        assert_eq!(m.stops_since(0), stops, "STOP writes");
        assert_eq!(m.rx_waiting(), 0, "packets left unread");
        assert_eq!(b.rx.pending(), 0, "transfers left on the endpoint");
    }

    #[test]
    fn usb_2_is_refused_at_open() {
        for speed in [Some(Speed::High), Some(Speed::Full), None] {
            let (link, model) = fake::link(Faults { speed, ..Faults::default() }, DEPTH);
            let Err(e) = Board::new(link) else { panic!("{speed:?} accepted") };
            assert!(matches!(e, usb::Error::NotSuperSpeed(s) if s == speed), "{e}");
            let model = m(&model);
            assert!(model.commands.is_empty() && model.vendor.is_empty(), "nothing sent");
        }
        let (link, _) = fake::link(Faults { speed: Some(Speed::High), ..Faults::default() }, DEPTH);
        let Err(e) = Board::new(link) else { panic!() };
        let text = e.to_string();
        assert!(text.contains("USB 2 high speed") && text.contains("needs SuperSpeed") && text.contains("USB 3 port"), "{text}");
        // SuperSpeed with another packet size (a link the system misreports)
        let (link, _) = fake::link(Faults { max_packet: 512, ..Faults::default() }, DEPTH);
        let Err(e) = Board::new(link) else { panic!("512-byte packets accepted") };
        assert!(matches!(e, usb::Error::MaxPacket { got: 512, .. }), "{e}");
        // negative control: SuperSpeed and SuperSpeed+ open
        for speed in [Speed::Super, Speed::SuperPlus] {
            let (link, _) = fake::link(Faults { speed: Some(speed), ..Faults::default() }, DEPTH);
            assert!(Board::new(link).is_ok());
        }
    }

    #[test]
    fn a_stream_ends_with_one_stop_and_its_end_of_burst() {
        let (mut b, h) = board(Faults::default());
        let mut check = Check::default();
        let mut n = 0;
        let mut rx = b.rx();
        let s = rx.stream(TWO, RxSource::Pattern).unwrap();
        assert_eq!(s.before(), regs::Counters::default());
        s.run(&mut check, &pattern, |_, _| {
            n += 1;
            Ok(n >= 3)
        })
        .unwrap();
        closed(&b, &h, 1);
        assert!(check.started() && check.clean() && check.packets >= 3, "{check:?}");
        assert_eq!(check.stale, 0);
        // source, packet size, count, counters and START in one command
        let m = m(&h);
        let start = m.commands.iter().find(|c| c.contains(&Op::Write { addr: regs::RX_CTRL, data: regs::rx::START | regs::RxCtrl { format: TWO.format(), channels: TWO.channels() }.config() })).unwrap();
        assert_eq!(&start[..3], &[Op::Write { addr: regs::RX_SOURCE, data: RxSource::Pattern.encode() },
                                 Op::Write { addr: regs::RX_SPP, data: TWO.spp() as u32 },
                                 Op::Write { addr: regs::RX_COUNT, data: 0 }]);
    }

    #[test]
    fn dropping_a_stream_sends_stop_once() {
        // never run
        let (mut b, h) = board(Faults::default());
        drop(b.rx().stream(TWO, RxSource::Pattern).unwrap());
        closed(&b, &h, 1);
        // the consumer's error
        let (mut b, h) = board(Faults::default());
        let mut n = 0;
        let r = b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut Check::default(), &pattern, |_, _| {
            n += 1;
            if n == 2 { Err(StreamError::Sink(Box::new(std::io::Error::other("the file writer stopped")))) } else { Ok(false) }
        });
        // the consumer's own error, its type kept
        let Err(StreamError::Sink(e)) = r else { panic!("{r:?}") };
        assert_eq!(e.downcast_ref::<std::io::Error>().map(|e| e.kind()), Some(std::io::ErrorKind::Other));
        assert_eq!(StreamError::Sink(e).to_string(), "the file writer stopped");
        closed(&b, &h, 1);
        // a panic in the consumer, unwinding through the stream
        let (mut b, h) = board(Faults::default());
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut Check::default(), &pattern, |_, _| panic!("the consumer"))
        }));
        assert!(r.is_err());
        closed(&b, &h, 1);
        // the consumer asks for the end twice: one STOP
        let (mut b, h) = board(Faults::default());
        b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut Check::default(), &pattern, |_, _| Ok(true)).unwrap();
        closed(&b, &h, 1);
    }

    #[test]
    fn an_error_mid_stream_leaves_rx_stopped_and_drained() {
        // a transfer that fails
        let (mut b, h) = board(Faults { rx_errors: vec![4], ..Faults::default() });
        let r = b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut Check::default(), &pattern, |_, _| Ok(false));
        assert!(matches!(r, Err(StreamError::Usb(usb::Error::Transfer(nusb::transfer::TransferError::Fault)))), "{r:?}");
        closed(&b, &h, 1);
        // headers that do not decode, BAD_TRANSFERS_IN_A_ROW transfers in a
        // row: the stream cannot be read (one fewer: it goes on, below)
        let run = (3..3 + stream::BAD_TRANSFERS_IN_A_ROW as usize).collect::<Vec<_>>();
        let (mut b, h) = board(Faults { bad_headers: run.clone(), ..Faults::default() });
        let r = b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut Check::default(), &pattern, |_, _| Ok(false));
        let Err(e) = r else { panic!("{} bad transfers in a row passed", run.len()) };
        assert!(matches!(e, StreamError::Framing { in_a_row: 16, last: proto::Error::Version(2) }), "{e:?}");
        assert!(e.to_string().contains("16 transfers in a row held no whole packet (the last: header version 2"), "{e}");
        closed(&b, &h, 1);
        let (mut b, h) = board(Faults { bad_headers: run[1..].to_vec(), ..Faults::default() });
        let mut check = Check::default();
        let mut n = 0;
        b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut check, &pattern, |_, _| { n += 1; Ok(n >= 5) }).unwrap();
        assert_eq!(check.bad_transfers, stream::BAD_TRANSFERS_IN_A_ROW - 1);
        closed(&b, &h, 1);
        // the next stream on the same board starts clean
        let mut check = Check::default();
        let mut n = 0;
        b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut check, &pattern, |_, _| { n += 1; Ok(n >= 2) }).unwrap();
        assert!(check.clean() && check.stale == 0, "{check:?}");
        closed(&b, &h, 2);
    }

    /// Phase 2a: PROTOCOL.md 1, one FX3 buffer is one packet. A transfer
    /// that holds no whole packet (a header that does not decode, a packet
    /// cut short) is counted and dropped, its sample times counted lost,
    /// and the stream goes on from the next transfer, its packets checked
    /// as before: one bad transfer does not end a capture.
    #[test]
    fn a_bad_transfer_is_counted_and_the_stream_goes_on() {
        let (mut b, h) = board(Faults { bad_headers: vec![3, 8], truncated: vec![7, 20], ..Faults::default() });
        let mut check = Check::default();
        let mut n = 0;
        let r = b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut check, &pattern, |_, _| { n += 1; Ok(n >= 30) });
        assert!(r.is_ok(), "{r:?}");
        let made = m(&h).rx_made as u64;
        assert_eq!((check.bad_transfers, check.bad_headers, check.bad_values), (4, 0, 0), "{check:?}");
        assert_eq!(check.packets, made - 4);
        assert_eq!(check.lost, 4 * TWO.spp() as u64, "the dropped transfers' sample times");
        assert!(!check.clean());
        closed(&b, &h, 1);
    }

    #[test]
    fn the_stop_flag_ends_the_stream_through_the_same_path() {
        let (mut b, h) = board(Faults::default());
        let flag = AtomicBool::new(false);
        let mut check = Check::default();
        let mut n = 0;
        b.rx().stream(TWO, RxSource::Pattern).unwrap().stop_on(&flag).run(&mut check, &pattern, |_, _| {
            n += 1;
            if n == 3 {
                flag.store(true, Ordering::Relaxed); // what the handler does
            }
            Ok(false) // the consumer never asks
        })
        .unwrap();
        closed(&b, &h, 1);
        assert!(check.clean() && check.packets >= 3);
    }

    /// SIGINT is still routed to the flag (not to the default action,
    /// which ends the process without any drop running).
    // a libc call; why it is sound: the SAFETY comment at the block
    #[allow(unsafe_code)]
    fn sigint_is_handled() -> bool {
        // SAFETY: sigaction with no new action only reads the current one
        unsafe {
            let mut old: libc::sigaction = std::mem::zeroed();
            libc::sigaction(libc::SIGINT, std::ptr::null(), &mut old);
            old.sa_sigaction != libc::SIG_DFL
        }
    }

    /// The only test that raises SIGINT (the disposition is the process's).
    /// A sweep of streams as `b210-radio scan` runs them, Ctrl-C mid-sweep
    /// as `timeout -s INT` sends it: to the process and to its process
    /// group, so it can arrive twice (as a user pressing Ctrl-C twice). The
    /// sweep ends after the point it interrupts, and no stream is left
    /// running.
    #[test]
    // a libc call; why it is sound: the SAFETY comment at the block
    #[allow(unsafe_code)]
    fn sigint_twice_mid_sweep_leaves_no_stream_running() {
        let (mut b, h) = board(Faults::default());
        let flag = stream::sigint();
        let mut points = 0;
        for point in 0..16 {
            let mut n = 0;
            b.rx().stream(TWO, RxSource::Pattern).unwrap().stop_on(flag).run(&mut Check::default(), &pattern, |_, _| {
                n += 1;
                if point == 2 && n == 2 {
                    // SAFETY: raise delivers SIGINT to this thread; the
                    // handler only stores the flag
                    assert_eq!(unsafe { libc::raise(libc::SIGINT) }, 0);
                    assert!(sigint_is_handled(), "after one SIGINT the next one ends the process, drops unrun");
                    assert_eq!(unsafe { libc::raise(libc::SIGINT) }, 0);
                }
                Ok(n >= 4)
            })
            .unwrap();
            points += 1;
            if flag.load(Ordering::Relaxed) {
                break;
            }
        }
        assert_eq!(points, 3, "the sweep ends after the interrupted point");
        assert!(sigint_is_handled());
        closed(&b, &h, 3);
    }

    /// A STOP that reaches the framer before the stream's first packet
    /// (rx_framer's START state: the flag set between two points, the
    /// stream stopped at once) is answered by one header-only packet with
    /// START_OF_BURST + END_OF_BURST whose time is the previous stream's end
    /// (PROTOCOL.md 3.2: "undefined"): it is this stream's end, not a
    /// leftover.
    #[test]
    fn a_stream_stopped_before_its_first_packet_ends_cleanly() {
        let (mut b, h) = board(Faults { first_packet_late: true, ..Faults::default() });
        // a first stream, so the next one's header-only packet carries its end time
        b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut Check::default(), &pattern, |_, _| Ok(true)).unwrap();
        let flag = AtomicBool::new(true);
        let mut check = Check::default();
        let r = b.rx().stream(TWO, RxSource::Pattern).unwrap().stop_on(&flag).run(&mut check, &pattern, |_, _| Ok(false));
        assert!(r.is_ok(), "{r:?}");
        assert_eq!((check.packets, check.sample_times), (0, 0), "{check:?}");
        closed(&b, &h, 2);
    }

    /// A stream left running by a process that died, its ring full (nobody
    /// read it): bring-up's RESETB pulse would end it, but its
    /// END_OF_BURST cannot be written, so the FPGA holds the sample path in
    /// reset (b210.v x_rst) and the rate reads 0. Bring-up first stops it
    /// and reads it out.
    #[test]
    fn a_stream_left_running_is_closed_before_the_reset() {
        let (link, h) = fake::link(Faults { ring: 8, ..Faults::default() }, DEPTH);
        let Ok(mut b) = Board::new(link) else { panic!() };
        b.ctrl().write(regs::RADIO, RadioReg::RUN.encode()).unwrap();
        m(&h).leave_running(8);
        let Ok(mut r) = b.bring_up_bare() else { panic!("bring-up") };
        {
            let model = m(&h);
            let reset = model.writes.iter().position(|&(a, d)| a == regs::RADIO.addr() && d & 1 == 0).expect("the reset");
            assert!(model.writes[..reset].iter().any(|&(a, d)| a == regs::RX_CTRL.addr() && d & regs::rx::STOP != 0),
                    "no STOP before the reset");
            assert!(!model.sample_path_reset(), "the sample path is held in reset");
        }
        r.apply(&RadioConfig::parse(RX_ONLY).unwrap()).unwrap();
        let mut rx = r.rx();
        assert_eq!(settled_rate(&mut rx, 30.72e6).unwrap(), 30.72e6);
        let mut n = 0;
        let mut check = Check::default();
        rx.stream(TWO, RxSource::Pattern).unwrap().run(&mut check, &pattern, |_, _| { n += 1; Ok(n >= 2) }).unwrap();
        assert!(check.clean(), "{check:?}");
    }

    /// b210-radio's id and reset pulsed or held RESETB straight away: a
    /// stream left running with its ring full then held the sample path in
    /// reset (the rate read 0) until the next bring-up. Every reset of the
    /// chip goes through the board, which stops such a stream first.
    #[test]
    fn every_chip_reset_stops_a_stream_left_running_first() {
        let stopped_first = |h: &Handle| {
            let model = m(h);
            let reset = model.writes.iter().rposition(|&(a, d)| a == regs::RADIO.addr() && d & 1 == 0).expect("the reset");
            model.writes[..reset].iter().any(|&(a, d)| a == regs::RX_CTRL.addr() && d & regs::rx::STOP != 0)
        };
        let (link, h) = fake::link(Faults { ring: 8, ..Faults::default() }, DEPTH);
        let Ok(mut b) = Board::new(link) else { panic!() };
        b.ctrl().write(regs::RADIO, RadioReg::RUN.encode()).unwrap();
        m(&h).leave_running(8);
        b.reset_chip().unwrap();
        assert!(stopped_first(&h), "no STOP before the reset pulse");
        assert!(!m(&h).sample_path_reset(), "the sample path is held in reset after the pulse");

        let (link, h) = fake::link(Faults { ring: 8, ..Faults::default() }, DEPTH);
        let Ok(mut b) = Board::new(link) else { panic!() };
        b.ctrl().write(regs::RADIO, RadioReg::RUN.encode()).unwrap();
        m(&h).leave_running(8);
        b.hold_chip_in_reset().unwrap();
        assert!(stopped_first(&h), "no STOP before holding the reset");
        b.ctrl().write(regs::RADIO, RadioReg::RUN.encode()).unwrap();
        assert!(!m(&h).sample_path_reset(), "released, the sample path stays in reset");
    }

    /// The rate register reads 0 for a few windows after a sample-path
    /// reset: not settled yet, not "no sample clock".
    #[test]
    fn settled_rate_waits_out_zero_windows() {
        let (mut b, h) = board(Faults { zero_rate_reads: 10, ..Faults::default() });
        b.ctrl().write(regs::RADIO, 0).unwrap();
        b.ctrl().write(regs::RADIO, RadioReg::RUN.encode()).unwrap();
        assert_eq!(settled_rate(&mut b.rx(), 30.72e6).unwrap(), 30.72e6);
        // negative control: a clock that runs, at another rate than the
        // configuration's, never settles (the settle predicate)
        assert!(matches!(settled_rate(&mut b.rx(), 61.44e6), Err(Error::Rate { got, want }) if got == 30.72e6 && want == 61.44e6));
        // negative control: a sample path held for the whole bound is no clock
        b.ctrl().write(regs::RADIO, 0).unwrap();
        assert!(m(&h).sample_path_reset());
        assert!(matches!(settled_rate(&mut b.rx(), 30.72e6), Err(Error::NoSampleClock)));
    }

    /// Realtime priority was each tool's own request (four call
    /// sites), so the minimal client (examples/stream.rs) streamed without
    /// it. The stream layer asks for it around every rx loop and tx burst,
    /// on the thread that runs it.
    #[test]
    fn the_stream_layer_asks_for_realtime_priority() {
        let requests = || crate::usb::REALTIME_REQUESTS.with(|c| c.get());
        let (mut b, _h) = board(Faults::default());
        let before = requests();
        let mut check = Check::default();
        let mut n = 0;
        b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut check, &pattern, |_, _| { n += 1; Ok(n >= 2) }).unwrap();
        assert_eq!(requests(), before + 1, "the rx loop");
        // a refusal (this host's answer to an unprivileged test) is the
        // caller's to say: the library prints nothing
        if let Some(w) = &check.not_realtime {
            assert!(w.starts_with("streaming threads stay normal threads"), "{w}");
        }
        let (mut rx, mut tx) = b.split_unowned();
        let at = now(&mut rx).unwrap() + 20_000;
        tx.send(burst(TWO, at, 100, |_, _| 0), Duration::ZERO).unwrap();
        assert_eq!(requests(), before + 2, "the tx burst");
    }

    /// examples/stream.rs lost sample times in 2 of 14 runs, and no
    /// summary said when: at start-up or mid-stream. Every loss is kept
    /// with its time, and the summary says the first and the last, in
    /// seconds into the stream, and the count per second.
    #[test]
    fn a_summary_says_when_its_losses_happened() {
        // ticks a second: a packet (about 1000 ticks) is 0.01 s, well inside
        // the tenths printed
        let rate = 100_000.0;
        let (mut b, h) = board(Faults::default());
        let start = now(&mut b.rx()).unwrap();
        // gaps 0.5 s, 2.6 s and 2.7 s into the stream (the stream's first
        // packet is at most a few commands after `start`)
        m(&h).faults.rx_gaps = vec![(start + 50_000, 100), (start + 260_000, 200), (start + 270_000, 300)];
        let mut check = Check::default();
        b.rx().stream(TWO, RxSource::Pattern).unwrap()
            .run(&mut check, &pattern, |_, c| Ok(c.next.is_some_and(|(t, _)| t >= start + 400_000))).unwrap();
        assert_eq!(check.lost, 600);
        let text = check.loss_timing(rate).expect("losses are timed");
        assert!(text.contains("3 gaps") && text.contains("first 0.5 s") && text.contains("last 2.7 s"), "{text}");
        assert!(text.contains("0 s: 100") && text.contains("2 s: 500") && !text.contains("1 s:"), "{text}");
        // nothing lost: nothing to time
        let (mut b, _h) = board(Faults::default());
        let mut check = Check::default();
        let mut n = 0;
        b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut check, &pattern, |_, _| { n += 1; Ok(n >= 3) }).unwrap();
        assert_eq!(check.loss_timing(rate), None);
    }

    #[test]
    fn a_stream_left_running_is_stopped_and_read_out_first() {
        let (mut b, h) = board(Faults::default());
        m(&h).leave_running(5);
        let mut check = Check::default();
        let mut n = 0;
        b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut check, &pattern, |_, _| { n += 1; Ok(n >= 2) }).unwrap();
        // its STOP and ours; its START and ours, which was not ignored
        closed(&b, &h, 2);
        assert_eq!(m(&h).starts(), 2);
        assert!(check.clean() && check.stale == 0, "{check:?}");
        // a stopped stream's packets still on the endpoint: stale, not ours
        let (mut b, h) = board(Faults::default());
        m(&h).leave_running(3);
        b.ctrl().write(regs::RX_CTRL, regs::rx::STOP).unwrap();
        let mut check = Check::default();
        let mut n = 0;
        b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut check, &pattern, |_, _| { n += 1; Ok(n >= 2) }).unwrap();
        // its first packet too carries START_OF_BURST and sequence 0: its
        // time, before this START's, tells it apart
        assert_eq!(check.stale, 3 + 1, "its three packets and its END_OF_BURST");
        assert!(check.clean() && check.first.is_some(), "{check:?}");
        closed(&b, &h, 2);
    }

    #[test]
    fn a_start_that_is_not_confirmed_is_an_error() {
        let (mut b, h) = board(Faults { ignore_start: true, ..Faults::default() });
        let r = b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut Check::default(), &pattern, |_, _| Ok(false));
        let Err(e) = r else { panic!("no START_OF_BURST, yet the stream ran") };
        assert!(matches!(e, StreamError::NotStarted { rx_ctrl, status: 0b1111, .. } if rx_ctrl & 1 == 0), "{e}");
        closed(&b, &h, 1);
    }

    #[test]
    fn a_stream_must_match_the_data_port() {
        let (mut b, h) = board(Faults::default());
        let Err(e) = b.rx().stream(ONE, RxSource::Pattern) else { panic!("1 channel on 2R2T") };
        assert!(matches!(e, StreamError::Port { channels: 1, port: "2R2T" }));
        assert_eq!(m(&h).starts(), 0, "refused before anything started");
        assert_eq!(b.rx.pending(), 0);
    }

    #[test]
    fn a_failed_lock_is_tuned_again_and_reported_truthfully() {
        let (mut r, h) = radio(Faults::default());
        let cfg = RadioConfig::parse(RX_ONLY).unwrap();
        r.apply(&cfg).unwrap();
        // every tune from now on fails to lock
        let base = m(&h).tunes;
        m(&h).faults.locks = Box::new(move |n| n <= base);
        let other = cfg.with_rx_lo(crate::units::LoHz::new(2_400_000_000).unwrap()).unwrap();
        let e = r.apply(&other).unwrap_err();
        assert!(matches!(e, device::Error::Ad9361(crate::ad9361::Error::Poll { reg: 0x247, .. })), "{e}");
        assert_eq!(r.config(), None);
        // the retry starts from reset, tunes again, and still fails: no
        // success claimed for a PLL that does not lock
        let commands = m(&h).commands.len();
        let tunes = m(&h).tunes;
        let e = r.apply(&other).unwrap_err();
        assert!(matches!(e, device::Error::Ad9361(crate::ad9361::Error::Poll { reg: 0x247, .. })), "{e}");
        assert_eq!(m(&h).commands[commands][0], Op::Read { addr: regs::RX_CTRL }, "the retry first looks for a stream left running");
        assert_eq!(m(&h).commands[commands + 1][0], Op::Write { addr: regs::RADIO, data: 0 }, "then resets");
        assert_eq!(m(&h).tunes, tunes + 2, "init tunes both synthesizers again, and stops at the first lock");
        assert_eq!(r.config(), None);
        // the PLL locks again: the retry reaches the configuration
        m(&h).faults.locks = Box::new(|_| true);
        r.apply(&other).unwrap();
        assert_eq!(r.config(), Some(&other));
        assert_eq!(m(&h).bands & regs::bands::RX, regs::bands::RX_B, "2.4 GHz: band B");
        // negative control: the same configuration again is no change
        let commands = m(&h).commands.len();
        r.apply(&other).unwrap();
        assert_eq!(m(&h).commands.len(), commands);
    }

    /// A poll whose condition never comes is an error, at bring-up and in
    /// an apply, and the radio is not taken to be where it was sent.
    #[test]
    fn a_calibration_or_lock_that_never_comes_is_an_error() {
        // the BBPLL never locks: bring-up fails and the board comes back
        let (link, h) = fake::link(Faults { stuck: vec![0x05E], ..Faults::default() }, DEPTH);
        let Ok(b) = Board::new(link) else { panic!() };
        let Err((e, b)) = b.bring_up_bare() else { panic!("bring-up without a BBPLL lock") };
        assert!(matches!(e, device::Error::Ad9361(crate::ad9361::Error::Poll { reg: 0x05E, mask: 0x80, want: 0x80, value: 0 })), "{e}");
        m(&h).faults.stuck.clear();
        let Ok(mut r) = b.bring_up_bare() else { panic!("bring-up once the BBPLL locks") };
        // a calibration that never finishes during an apply
        let cfg = RadioConfig::parse(RX_ONLY).unwrap();
        m(&h).faults.stuck = vec![0x016];
        let e = r.apply(&cfg).unwrap_err();
        assert!(matches!(e, device::Error::Ad9361(crate::ad9361::Error::Poll { reg: 0x016, .. })), "{e}");
        assert_eq!(r.config(), None);
        // negative control: once it finishes, the next apply starts from reset and arrives
        m(&h).faults.stuck.clear();
        let n = m(&h).commands.len();
        r.apply(&cfg).unwrap();
        assert_eq!(m(&h).commands[n + 1][0], Op::Write { addr: regs::RADIO, data: 0 });
        assert_eq!(r.config(), Some(&cfg));
    }

    #[test]
    fn a_command_without_a_result_is_not_resent() {
        let (mut r, h) = radio(Faults::default());
        let cfg = RadioConfig::parse(RX_ONLY).unwrap();
        let n = m(&h).commands.len();
        m(&h).faults.drop_results = vec![n + 3];
        let e = r.apply(&cfg).unwrap_err();
        let lost = m(&h).commands[n + 2].clone();
        assert!(e.to_string().contains("not sent again"), "{e}");
        assert_eq!(m(&h).commands.len(), n + 3, "nothing after the lost command");
        // the next apply starts from reset, and the packet after the reset
        // is init's first as a fresh bring-up sends it: the lost operations
        // do not ride in front of it (the same step's packet comes again
        // later, rebuilt by the plan, which is no resend)
        r.apply(&cfg).unwrap();
        let (_fresh, f) = radio(Faults::default());
        let model = m(&h);
        // the rx_ctrl read (a stream left running?), the reset, init
        assert_eq!(model.commands[n + 4][0], Op::Write { addr: regs::RADIO, data: 0 });
        let fresh = m(&f);
        // a fresh board: the identifying read, the rx_ctrl read, the reset, then the same
        let reset = fresh.commands.iter().position(|c| c[0] == Op::Write { addr: regs::RADIO, data: 0 }).unwrap();
        assert_eq!(reset, 2);
        assert_eq!(model.commands[n + 5], fresh.commands[reset + 1], "the lost operations were sent again");
        drop(fresh);
        assert!(!model.commands[n + 5].starts_with(&lost));
        drop(model);
        assert_eq!(r.config(), Some(&cfg));
    }

    /// The test mode a capture reads back is the one set, through the
    /// fake FPGA's SPI.
    #[test]
    fn the_chip_test_mode_reads_back() {
        let (mut r, _h) = radio(Faults::default());
        for t in [Test::Prbs, Test::Tone, Test::Loopback, Test::None] {
            r.set_test(t).unwrap();
            assert_eq!(r.chip_test().unwrap(), t);
        }
    }

    /// A stream's default channels are what the data port carries now:
    /// both in 2R2T, channel 0 in 1R1T (regs::RADIO bit 1, which the last
    /// apply set). A constant 2 against a 1R1T port printed the run's
    /// header, then failed.
    #[test]
    fn the_default_channels_are_the_data_ports() {
        let (mut b, _h) = board(Faults::default());
        assert_eq!(b.rx().port_channels().unwrap(), StreamChannels::Both, "2R2T");
        b.ctrl().write(regs::RADIO, RadioReg { resetb: true, port: PortMode::OneROneT }.encode()).unwrap();
        assert_eq!(b.rx().port_channels().unwrap(), StreamChannels::Ch0, "1R1T");
        // as an apply of one channel a direction leaves it
        let (mut r, _h) = radio(Faults::default());
        r.apply(&RadioConfig::parse("rate_hz = 61.44e6\n[rx]\nlo_hz = 915e6\nbandwidth_hz = 20e6\nch0 = { gain_db = 40 }\n").unwrap()).unwrap();
        assert_eq!(r.rx().port_channels().unwrap(), StreamChannels::Ch0);
    }

    /// The rate a capture records is the rate the AD9361 is configured
    /// for, not the FPGA's count of strobes per 1 ms (whole kS/s: up to 1
    /// kS/s off for any other rate). The fake counts as the FPGA does, from
    /// the AD9361 registers it holds. The bound: the BBPLL's step (40 MHz /
    /// 2088960 = 19.1 Hz at a VCO of at least 715 MHz) is under 2.7e-8 of the
    /// rate, so the rate reached is within 1.4e-8 of the request.
    #[test]
    fn a_capture_records_the_configured_rate_not_the_ksps_count() {
        let mut bad = Vec::new();
        // non-whole kS/s, and whole ones (negative control: the count is
        // right there either way)
        for rate in [1_000_500.0, 7_654_321.0, 12.5e6 + 0.5e3 + 123.0, 30.72e6, 20e6] {
            let (mut r, _h) = radio(Faults::default());
            let cfg = format!("rate_hz = {rate}\n[rx]\nlo_hz = 915e6\nbandwidth_hz = 0.8e6\nch0 = {{ gain_db = 40 }}\n");
            r.apply(&RadioConfig::parse(&cfg).unwrap()).unwrap();
            let got = r.configured_rate().unwrap();
            if ((got - rate) / rate).abs() > 1.4e-8 {
                bad.push(format!("configured {rate} Hz, recorded {got} Hz ({:+.0} ppm)", (got / rate - 1.0) * 1e6));
            }
        }
        assert!(bad.is_empty(), "{}", bad.join("\n"));
        // a chip held in reset has no rate: an error, not a number
        let (mut r, _h) = radio(Faults::default());
        r.hold_reset().unwrap();
        assert!(matches!(r.configured_rate(), Err(device::Error::NoRate([0, 0, 0, 0, 0, 0, 0]))));
    }

    /// A dropped radio leaves the transmitter muted or the chip held
    /// in reset, never neither. Here the result of the first mute (tx
    /// channel 0) never comes: the mute of channel 1 is not sent, and
    /// channel 1 stays at its configured gain unless RESETB is held low.
    #[test]
    fn a_mute_that_fails_on_drop_holds_the_chip_in_reset() {
        let cfg = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        let (mut r, h) = radio(Faults::default());
        r.apply(&cfg).unwrap();
        let n = m(&h).commands.len();
        m(&h).faults.drop_results = vec![n + 1];
        drop(r);
        let model = m(&h);
        // the property: muted (359 = 0x167 on both channels) or in reset
        let muted = [0x073, 0x074, 0x075, 0x076].map(|a| model.ad(a)) == [0x67, 0x01, 0x67, 0x01];
        assert!(muted || model.radio == 0, "tx attenuations {:?}, radio {}", [0x073, 0x074, 0x075, 0x076].map(|a| model.ad(a)), model.radio);
        assert_eq!(model.radio, 0, "the chip held in reset");
        assert_eq!(model.commands.last().unwrap(), &[Op::Write { addr: regs::RADIO, data: 0 }]);
        drop(model);
        // close: the same, and the failure reported; Drop adds nothing
        let (mut r, h) = radio(Faults::default());
        r.apply(&cfg).unwrap();
        let n = m(&h).commands.len();
        m(&h).faults.drop_results = vec![n + 1];
        let e = r.close().unwrap_err();
        assert!(matches!(e, device::Error::QuiesceFailed { reset: None, .. }), "{e}");
        assert!(e.to_string().contains("held in reset instead"), "{e}");
        let model = m(&h);
        assert_eq!(model.radio, 0);
        assert_eq!(model.commands.len(), n + 2, "the lost mute, the reset; nothing on drop");
        drop(model);
        // negative control: no fault, both channels muted (359 = 0x167),
        // the chip left running
        let (mut r, h) = radio(Faults::default());
        r.apply(&cfg).unwrap();
        drop(r);
        let model = m(&h);
        assert_eq!([0x073, 0x074, 0x075, 0x076].map(|a| model.ad(a)), [0x67, 0x01, 0x67, 0x01]);
        assert_eq!(model.radio, RadioReg::RUN.encode());
        drop(model);
        let (mut r, _h) = radio(Faults::default());
        r.apply(&cfg).unwrap();
        r.close().unwrap();
    }

    /// Through the fake FPGA: the ADF4001's frames reach SPI device 1 in
    /// UHD's order, on every bring-up.
    #[test]
    fn bring_up_programs_the_adf4001_for_the_internal_reference() {
        let (mut r, h) = radio(Faults::default());
        let uhd = [0x1F_8193, 0x1F_8192, 0x00_0004, 0x00_0401];
        assert_eq!(m(&h).adf4001, uhd);
        r.restart().unwrap();
        assert_eq!(m(&h).adf4001, [uhd, uhd].concat());
    }

    #[test]
    fn dropping_the_radio_mutes_the_transmitter() {
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        let (mut r, h) = radio(Faults::default());
        r.apply(&example).unwrap();
        // the example transmits at 60 and 55.5 dB: attenuation 119 and 137
        let attenuation = [0x073, 0x075].map(|a| m(&h).ad(a));
        assert_eq!(attenuation, [119, 137]);
        drop(r);
        let model = m(&h);
        // 4 x 89.75 = 359 = 0x167 on both channels
        assert_eq!([0x073, 0x074, 0x075, 0x076].map(|a| model.ad(a)), [0x67, 0x01, 0x67, 0x01]);
        assert_eq!(model.radio, RadioReg::RUN.encode(), "muted, not reset: the rx side keeps running");
        drop(model);
        // a radio down after an error is held in reset instead
        let (mut r, h) = radio(Faults::default());
        let base = m(&h).tunes;
        m(&h).faults.locks = Box::new(move |n| n <= base);
        assert!(r.apply(&example).is_err());
        drop(r);
        assert_eq!(m(&h).radio, 0);
    }

    /// The TX quadrature calibration of the port in use missed at every
    /// phase about 1 apply in 30 of config.toml on the board (the old host
    /// too, unchecked, 2 in 30), and the next fresh bring-up converged.
    /// Decided: one bounded retry, a reset through the one reset path
    /// (`restart`) and the configuration applied again, recorded for the
    /// apply's report; a second miss is the error.
    #[test]
    fn a_tx_calibration_miss_is_retried_once_after_a_reset() {
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        // the bring-up's reset is the first: its calibrations miss, the
        // next reset's converge
        let (mut r, h) = radio(Faults { quad_missed: vec![1], ..Faults::default() });
        let n = m(&h).commands.len();
        r.apply(&example).expect("converged after the reset");
        assert_eq!(m(&h).resets, 2, "one reset more");
        assert!(m(&h).commands[n..].iter().any(|c| c[0] == Op::Read { addr: regs::RX_CTRL }),
                "the reset path first looks for a stream left running");
        assert_eq!(r.config(), Some(&example));
        let retry = r.tx_quadrature_retry().expect("the retry recorded");
        assert_eq!((retry.port, retry.status), ('B', [0, 0]), "port B in use at 2.45 GHz");
        assert!(retry.to_string().contains("missed at every phase") && retry.to_string().ends_with("recalibrated after a reset: converged"),
                "{retry}");
        // the next apply says only what happened in it
        let other = example.with_rx_gain(crate::units::Ch::Ch0, crate::units::RxGainIndex::new(50).unwrap()).unwrap();
        r.apply(&other).unwrap();
        assert_eq!(r.tx_quadrature_retry(), None);
        // a second miss is the error, after one retry only
        let (mut r, h) = radio(Faults { quad_missed: vec![1, 2, 3], ..Faults::default() });
        let e = r.apply(&example).unwrap_err();
        assert!(matches!(e, device::Error::Ad9361(crate::ad9361::Error::TxQuadCal { port: 'B', .. })), "{e}");
        assert_eq!(m(&h).resets, 2, "one retry");
        assert_eq!((r.config(), r.tx_quadrature_retry()), (None, None));
        // negative control: a calibration that converges, no reset
        let (mut r, h) = radio(Faults::default());
        r.apply(&example).unwrap();
        assert_eq!((m(&h).resets, r.tx_quadrature_retry()), (1, None));
    }

    /// rf_tone sends one burst per gain, from a restart and an apply
    /// each, and read the counters as soon as the burst was handed over;
    /// "BURST_ACK +1" came after the first only. A burst is acknowledged
    /// when its last sample plays, after its last transfer: read before
    /// that, its ack is not in the burst's counts, and the next restart
    /// (RESETB, sample_domain srst) cuts it off unacknowledged. Waiting for
    /// the burst's end (`wait_until`) gives each its ack.
    #[test]
    fn each_burst_is_acknowledged_when_it_has_played() {
        const BURST_ACK: usize = 4;
        let cfg = RadioConfig::parse("rate_hz = 30.72e6\n[rx]\nlo_hz = 2.45e9\nbandwidth_hz = 10e6\nch0 = { gain_db = 40 }\n\
                                 [tx]\nlo_hz = 2.45e9\nbandwidth_hz = 10e6\nch0 = { gain_db = 60 }\n").unwrap();
        let s = Shape::new(Format::Sc12, StreamChannels::Ch0);
        let (mut r, h) = radio(Faults::default());
        let start = m(&h).counters_now();
        let mut acks = Vec::new();
        for k in 0..3 {
            if k > 0 {
                r.restart().unwrap();
            }
            r.apply(&cfg).unwrap();
            let (mut rx, mut tx) = r.split();
            let at = now(&mut rx).unwrap() + 3000;
            let n = 20 * s.spp() as u64;
            let before = counters(&mut rx).unwrap();
            tx.send(burst(s, at, n, |_, _| 100), Duration::ZERO).unwrap();
            wait_until(&mut rx, at + n, 30.72e6).unwrap();
            let after = counters(&mut rx).unwrap();
            acks.push(after.since(before).burst_ack);
            assert_eq!([after.underflow, after.late], [before.underflow, before.late], "no UNDERFLOW, no LATE");
        }
        assert_eq!(acks, [1, 1, 1], "each burst's ack in its own counts");
        assert_eq!(m(&h).counters_now()[BURST_ACK] - start[BURST_ACK], 3);
    }

    /// The fake plays a burst as sample_domain.v: one whose time has passed
    /// is LATE and never acknowledged; one in time is, at its end.
    #[test]
    fn a_late_burst_counts_late_and_no_ack() {
        let (mut b, h) = board(Faults::default());
        let (mut rx, mut tx) = b.split_unowned();
        let t = now(&mut rx).unwrap();
        tx.send(burst(ONE, t - 1, 100, |_, _| 1), Duration::ZERO).unwrap();
        wait_until(&mut rx, t + 5000, 30.72e6).unwrap();
        assert_eq!(counters(&mut rx).unwrap().words()[1..5], [0, 1, 0, 0], "UNDERFLOW, LATE, SEQ_ERROR, BURST_ACK");
        let t = now(&mut rx).unwrap();
        tx.send(burst(ONE, t + 3000, 100, |_, _| 1), Duration::ZERO).unwrap();
        assert_eq!(m(&h).counters_now()[4], 0, "not yet played");
        wait_until(&mut rx, t + 3100, 30.72e6).unwrap();
        assert_eq!(counters(&mut rx).unwrap().words()[1..5], [0, 1, 0, 1]);
    }

    /// A loopback capture under load reported 112.9 M bad values for
    /// 61 M values. A tx gap (UNDERFLOW: the ring ran dry) delays the rest
    /// of the burst (sample_domain.v: it plays on, shifted); compared tick
    /// by tick, every later value was 'bad'. The check follows the burst
    /// over a tx gap (zeros where it was due) and over an rx gap (the
    /// headers' times), and counts only values that differ.
    #[test]
    fn the_loopback_check_follows_the_burst_over_gaps() {
        let rate = 30.72e6;
        let tone = crate::dsp::TestTone::new(1.5e6, rate, -6.0);
        let n = 12 * TWO.spp() as u64;
        // the board's time when the burst is scheduled is 1000 + a command per
        // step; the gaps are placed relative to it
        let (mut b, h) = board(Faults::default());
        let (mut rx, _) = b.split_unowned();
        let at = now(&mut rx).unwrap() + 20_000;
        m(&h).faults.tx_late = vec![(4, 500)];
        m(&h).faults.rx_gaps = vec![(at + 8 * TWO.spp() as u64, 700)];
        let (mut rx, mut tx) = b.split_unowned();
        tx.send(burst(TWO, at, n, |i, k| tone.value(i, k)), Duration::ZERO).unwrap();
        let expect = |t: u64| -> [i16; 4] {
            if t >= at && t < at + n { std::array::from_fn(|k| tone.value(t - at, k)) } else { [0; 4] }
        };
        let mut check = Check::default();
        check.follow_tx_gaps = true;
        let end = at + n + 4000;
        rx.stream(TWO, RxSource::Loopback).unwrap()
            .run(&mut check, &expect, |_, c| Ok(c.next.is_some_and(|(t, _)| t >= end))).unwrap();
        let counters = counters(&mut rx).unwrap();
        assert_eq!(counters.underflow, 1, "one UNDERFLOW");
        assert_eq!((check.lost, check.overflow_flags), (700, 1), "the rx gap");
        assert_eq!(check.bad_values, 0, "{:?}", &check.mismatches[..check.mismatches.len().min(3)]);
        assert_eq!(check.tx_gap_times, 500);
        // negative control: a value that differs still counts
        m(&h).faults.tx_late.clear();
        let (mut rx, mut tx) = b.split_unowned();
        let at = now(&mut rx).unwrap() + 20_000;
        tx.send(burst(TWO, at, n, |i, k| tone.value(i, k) ^ (i == 100 && k == 2) as i16), Duration::ZERO).unwrap();
        let expect = |t: u64| -> [i16; 4] {
            if t >= at && t < at + n { std::array::from_fn(|k| tone.value(t - at, k)) } else { [0; 4] }
        };
        let mut check = Check::default();
        check.follow_tx_gaps = true;
        let end = at + n + 4000;
        rx.stream(TWO, RxSource::Loopback).unwrap()
            .run(&mut check, &expect, |_, c| Ok(c.next.is_some_and(|(t, _)| t >= end))).unwrap();
        assert_eq!((check.bad_values, check.tx_gap_times), (1, 0));
    }

    #[test]
    fn a_broken_burst_is_closed() {
        let s = TWO;
        let n = 5 * s.spp() as u64;
        let value = |i: u64, v: usize| (i as i16 + v as i16) & 0x7FF;
        // the second transfer fails
        let (mut b, h) = board(Faults { tx_errors: vec![2], ..Faults::default() });
        let (_, mut tx) = b.split_unowned();
        let r = tx.send(burst(s, 1000, n, value), Duration::ZERO);
        assert!(matches!(r, Err(StreamError::Usb(usb::Error::Transfer(_)))), "{r:?}");
        let end = *m(&h).tx.last().unwrap();
        assert_eq!((end.length, end.kind, end.flags), (proto::Length::MIN, Kind::Tx, Flags::END_OF_BURST), "a header-only END_OF_BURST");
        assert_eq!((end.format, end.channels), (Some(s.format()), s.channels().wire()));
        assert_eq!(b.tx.pending(), 0);
        // a panic in the packets' source
        let (mut b, h) = board(Faults::default());
        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let (_, mut tx) = b.split_unowned();
            tx.send(burst(s, 1000, n, value).map(|(h, v)| if h.sequence == 2 { panic!("the source") } else { (h, v) }), Duration::ZERO)
        }));
        assert!(r.is_err());
        let m2 = m(&h);
        assert_eq!(m2.tx.len(), 3, "two packets and the END_OF_BURST");
        assert_eq!((m2.tx[2].flags, m2.tx[2].sequence), (Flags::END_OF_BURST, 2));
        drop(m2);
        assert_eq!(b.tx.pending(), 0);
        // packets that stop early (Ctrl-C): the burst is closed after them
        let (mut b, h) = board(Faults::default());
        let (_, mut tx) = b.split_unowned();
        assert_eq!(tx.send(burst(s, 1000, n, value).take(2), Duration::ZERO).unwrap(), 2);
        let m2 = m(&h);
        assert_eq!(m2.tx.len(), 3);
        assert_eq!((m2.tx[2].length, m2.tx[2].flags, m2.tx[2].sequence), (proto::Length::MIN, Flags::END_OF_BURST, 2));
        drop(m2);
        assert_eq!(b.tx.pending(), 0);
        // negative control: a whole burst is not closed again
        let (mut b, h) = board(Faults::default());
        let (_, mut tx) = b.split_unowned();
        assert_eq!(tx.send(burst(s, 1000, n, value), Duration::ZERO).unwrap(), 5);
        assert_eq!(m(&h).tx.len(), 5);
        assert!(m(&h).tx[4].flags.contains(Flags::END_OF_BURST));
    }

    /// Phase 2b: an image is identified when the board opens, and one
    /// that speaks another protocol version is refused before anything is
    /// written: an older image ignores registers it does not have (writes
    /// to an address not listed are ignored, reads give 0: PROTOCOL.md 6),
    /// so it would run, wrongly.
    #[test]
    fn opening_identifies_the_image_and_refuses_another_protocol() {
        assert_eq!(format!("{:#010x}", regs::ID_VALUE), "0x42323130", "the id the refusal names");
        let (link, h) = fake::link(Faults::default(), DEPTH);
        let b = Board::new(link).unwrap();
        let i = b.image();
        assert_eq!((i.protocol, i.build, i.commit), (2, 9, 0x744_100E));
        // every tool names the fields alike
        assert_eq!(i.to_string(), "protocol 2, build 9, commit 0744100e");
        assert!(m(&h).writes.is_empty(), "identifying writes nothing");
        for (id, version, want) in [
            // protocol 1: an image from before rx_ctrl bit 2; no v1 path
            (regs::ID_VALUE, 1 << 16 | 3, "the FPGA image speaks protocol 1, this host speaks 2: load the matching image with `b210 load IMAGE` (image build 3, commit 0744100e)"),
            (regs::ID_VALUE, 3 << 16, "the FPGA image speaks protocol 3, this host speaks 2"),
            (regs::ID_VALUE, 0, "the FPGA image speaks protocol 0, this host speaks 2"),
            (0xFFFF_FFFF, 2 << 16, "id 0xffffffff, not 0x42323130 (\"B210\")"),
        ] {
            let (link, h) = fake::link(Faults { id, version, ..Faults::default() }, DEPTH);
            let Err(e) = Board::new(link) else { panic!("{version:#x} accepted") };
            assert!(e.to_string().contains(want), "{e}");
            assert!(m(&h).writes.is_empty(), "nothing written to a refused image");
        }
        // loading an image identifies the one loaded
        let (link, h) = fake::link(Faults { version: 1 << 16, ..Faults::default() }, DEPTH);
        let b = Board::unidentified(link).unwrap();
        let Err((e, b)) = b.load(&unrecorded(64)) else { panic!("a protocol-1 image accepted after its load") };
        assert!(e.to_string().contains("speaks protocol 1, this host speaks 2"), "{e}");
        // refused, the board comes back unidentified, and loads again
        m(&h).faults.version = (regs::PROTOCOL_VERSION as u32) << 16 | 9;
        let Ok(b) = b.load(&unrecorded(64)) else { panic!("this host's protocol refused") };
        assert_eq!((b.image().protocol, b.image().build), (regs::PROTOCOL_VERSION, 9));
    }

    /// An image with no record beside it: nothing to check it against.
    fn unrecorded(n: usize) -> FpgaImage {
        FpgaImage::checked("t.bin".into(), vec![0; n], None).unwrap()
    }

    /// An image whose record gives it `build` and `commit` (protocol 2).
    fn recorded(build: u16, commit: &str) -> FpgaImage {
        let bytes = vec![0; 64];
        let record = format!("image    {}\nprotocol 2 (PROTOCOL_VERSION)\nbuild    {build} (BUILD_NUMBER)\n\
                              commit   {commit} (BUILD_COMMIT)\n", usb::sha256_hex(&bytes));
        FpgaImage::checked("t.bin".into(), bytes, Some(("t.txt".into(), record))).unwrap()
    }

    /// The loaded image is the one its record describes, or the board is
    /// refused: another build or commit than the record's (the fake's
    /// image is build 9, commit 0744100e).
    #[test]
    fn a_loaded_image_is_the_one_its_record_describes() {
        let (link, _h) = fake::link(Faults { version: (regs::PROTOCOL_VERSION as u32) << 16 | 9, ..Faults::default() }, DEPTH);
        let mut b = Board::unidentified(link).unwrap();
        for (build, commit) in [(10, "0744100e"), (9, "0744100f")] {
            let Err((e, back)) = b.load(&recorded(build, commit)) else { panic!("build {build} commit {commit} accepted") };
            assert_eq!(e.to_string(), format!("the image loaded reports protocol 2, build 9, commit 0744100e, but its \
                                               record t.txt says protocol 2, build {build}, commit {commit}: not the \
                                               image the record describes"));
            b = back;
        }
        let Ok(b) = b.load(&recorded(9, "0744100e")) else { panic!("the recorded image refused") };
        assert_eq!(b.image().to_string(), "protocol 2, build 9, commit 0744100e");
    }

    /// `bring_up` takes the configuration, so no radio is
    /// up and unconfigured (TX1 on at maximum attenuation, as init leaves
    /// it); a bring-up that fails gives the board back identified, the chip
    /// held in reset (it used to forget the image).
    /// Another unit's delays: set by the bring-up, by a restart, and by
    /// the bring-up an apply makes after an error; without a profile, the
    /// board the defaults were measured on.
    #[test]
    fn every_bring_up_sets_the_boards_profile() {
        let delays = |h: &Handle| {
            let m = m(h);
            (m.ad(0x006), m.ad(0x007))
        };
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        let (link, h) = fake::link(Faults::default(), DEPTH);
        let Ok(_r) = Board::new(link).unwrap().bring_up(&example) else { panic!("bring-up") };
        assert_eq!(delays(&h), (0x09, 0x0F));
        let other: BoardProfile = "rx_delays=0x1a tx_delays=0x2b".parse().unwrap();
        let (link, h) = fake::link(Faults::default(), DEPTH);
        let b = Board::new(link).unwrap().with_profile(other);
        assert_eq!(b.profile(), other);
        let Ok(mut r) = b.bring_up(&example) else { panic!("bring-up") };
        assert_eq!(delays(&h), (0x1A, 0x2B));
        r.set_delays(ad9361::RX_DELAYS, ad9361::TX_DELAYS).unwrap();
        r.restart().unwrap();
        assert_eq!(delays(&h), (0x1A, 0x2B), "a restart");
        r.set_delays(ad9361::RX_DELAYS, ad9361::TX_DELAYS).unwrap();
        // a lost result: the chip is down, the next apply brings it up
        let at = m(&h).commands.len() + 1;
        m(&h).faults.drop_results = vec![at];
        assert!(r.apply(&example.receive_only()).is_err());
        m(&h).faults.drop_results.clear();
        r.apply(&example).unwrap();
        assert_eq!(delays(&h), (0x1A, 0x2B), "the bring-up after an error");
    }

    #[test]
    fn bring_up_applies_the_configuration_or_gives_back_the_identified_board() {
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        let said = |seen: &mut Vec<String>, p: Progress<'_>| seen.push(match p {
            Progress::Up => "up".into(),
            Progress::Change(c) => c.to_string(),
            Progress::Failed(e) => format!("failed: {e}"),
        });
        let (link, h) = fake::link(Faults::default(), DEPTH);
        let b = Board::new(link).unwrap();
        let mut seen = Vec::new();
        let Ok(mut r) = b.bring_up_with(&example, |p, _, _| said(&mut seen, p)) else { panic!("bring-up") };
        assert_eq!(r.config(), Some(&example));
        let plan: Vec<String> = RadioConfig::changes(None, &example).iter().map(|c| c.to_string()).collect();
        assert_eq!(seen[0], "up");
        assert_eq!(seen[1..], plan[..], "the observer sees the chip up, then every change of the plan");
        // negative control: nothing is left to apply
        let n = m(&h).commands.len();
        r.apply(&example).unwrap();
        assert_eq!(m(&h).commands.len(), n);
        drop(r);

        // the TX quadrature calibration misses, and again after the reset
        let (link, h) = fake::link(Faults { quad_missed: vec![1, 2, 3], ..Faults::default() }, DEPTH);
        let b = Board::new(link).unwrap();
        let image = b.image();
        let mut seen = Vec::new();
        let Err((e, mut b)) = b.bring_up_with(&example, |p, _, _| said(&mut seen, p)) else { panic!("bring-up passed") };
        assert!(matches!(e, device::Error::Ad9361(crate::ad9361::Error::TxQuadCal { .. })), "{e}");
        assert_eq!(seen.last().unwrap(), &format!("failed: {e}"));
        assert_eq!(m(&h).commands.last().unwrap(), &[Op::Write { addr: regs::RADIO, data: 0 }], "the chip held in reset");
        assert_eq!(b.image(), image, "the board given back identified");
        assert_eq!(b.radio_reg().unwrap(), RadioReg::decode(0));
        // the board given back brings the radio up once the calibration converges
        m(&h).faults.quad_missed.clear();
        let Ok(r) = b.bring_up(&example) else { panic!("bring-up after the miss") };
        assert_eq!(r.config(), Some(&example));
    }

    /// Phase 2c: rx_ctrl bit 2, read after every START in the same command:
    /// a refused start is an error naming the cause at once, not a stream
    /// that never begins (`NotStarted` after `RX_STALL`).
    #[test]
    fn a_refused_start_is_an_error_naming_the_cause() {
        let (mut b, h) = board(Faults { refuse_start: true, ..Faults::default() });
        let t = std::time::Instant::now();
        let r = b.rx().stream(TWO, RxSource::Pattern).map(|_| ());
        let Err(e) = r else { panic!("a refused start passed") };
        assert!(matches!(e, StreamError::Refused { .. }), "{e:?}");
        let text = e.to_string();
        assert!(text.contains("refused") && text.contains("sc12") && text.contains("2R2T"), "{text}");
        assert!(t.elapsed() < std::time::Duration::from_millis(500), "no wait for packets");
        assert_eq!(m(&h).starts(), 1);
        closed(&b, &h, 0);
        // after a refused start, a start that runs clears it (negative control)
        m(&h).faults.refuse_start = false;
        b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut Check::default(), &pattern, |_, _| Ok(true)).unwrap();
        // an image without bit 2 (it ignores the start): still NotStarted
        let (mut b, _) = board(Faults { ignore_start: true, ..Faults::default() });
        let r = b.rx().stream(TWO, RxSource::Pattern).unwrap().run(&mut Check::default(), &pattern, |_, _| Ok(true));
        assert!(matches!(r, Err(StreamError::NotStarted { .. })), "{r:?}");
    }

    #[test]
    fn sync_waits_for_the_fpga_to_answer() {
        // the first three commands after the load go unanswered
        let (link, h) = fake::link(Faults { drop_results: vec![1, 2, 3], ..Faults::default() }, DEPTH);
        let Ok(b) = Board::unidentified(link) else { panic!() };
        let Ok(b) = b.load(&unrecorded(1500)) else { panic!("the load") };
        assert_eq!(b.image().protocol, regs::PROTOCOL_VERSION);
        let m = m(&h);
        assert_eq!(m.commands.len(), 5, "three tries unanswered, the fourth answered, then one identifying the image");
        assert_eq!(m.vendor.iter().filter(|&&r| r == 0x12).count(), 3, "1500 bytes in 512-byte requests");
    }

    // -- every state has a way back ----------------------------------------

    use proptest::prelude::*;

    /// A step of a session on the fake board.
    #[derive(Clone, Debug)]
    enum Act {
        /// The radio brought up with this configuration, or, up, the
        /// configuration applied.
        Apply(RadioConfig),
        /// The `n`th command from now lost (its result never comes).
        Lose(usize),
        /// Calibrations that never finish, from now on.
        Stick,
        /// An rx stream started and dropped after `k` packets (0: at once).
        Stream(usize),
        Restart,
        HoldReset,
    }

    fn any_act() -> impl Strategy<Value = Act> {
        prop_oneof![
            4 => crate::config::tests::any_config(true).prop_map(Act::Apply),
            2 => (1..60usize).prop_map(Act::Lose),
            1 => Just(Act::Stick),
            2 => (0..4usize).prop_map(Act::Stream),
            1 => Just(Act::Restart),
            1 => Just(Act::HoldReset),
        ]
    }

    /// What a session holds: the board, or the radio brought up on it.
    enum Held {
        Board(Box<Board<Fake>>),
        Radio(Box<Radio<Fake>>),
    }

    /// Nothing can transmit: the chip held in reset (RESETB low), or both
    /// tx attenuations at the most.
    fn transmitter_off(m: &Model) -> bool {
        let atten = |lo: u16| (m.ad(lo + 1) as u16 & 1) << 8 | m.ad(lo) as u16;
        m.radio & 1 == 0 || (atten(0x073) == crate::units::TxAtten::MUTE.get() && atten(0x075) == crate::units::TxAtten::MUTE.get())
    }

    /// An rx stream started on `rx`, `k` packets read, then dropped; its
    /// errors are the session's, not the law's.
    fn stream_some(mut rx: Rx<'_, Fake>, k: usize) {
        let Ok(s) = rx.stream(TWO, RxSource::Pattern) else { return };
        if k == 0 {
            return drop(s);
        }
        let mut n = 0;
        let _ = s.run(&mut Check::default(), &pattern, |_, _| {
            n += 1;
            Ok(n >= k)
        });
    }

    /// After whatever the session did, dropped: the board is left with no
    /// stream running, nothing unread, nothing transmitting, and a process
    /// that opens it next brings the radio up.
    fn left_safe(h: &Handle) -> Result<(), TestCaseError> {
        {
            let mut model = m(h);
            prop_assert!(!model.running(), "rx_ctrl still running");
            prop_assert_eq!(model.rx_waiting(), 0, "packets left unread");
            prop_assert!(transmitter_off(&model), "the transmitter is not muted and the chip not held in reset");
            model.faults.stuck.clear();
            model.faults.drop_results.clear();
        }
        let next = Board::new(fake::relink(h, DEPTH)).unwrap();
        let r = next.bring_up(&RadioConfig::parse(RX_ONLY).unwrap());
        prop_assert!(r.is_ok(), "the next bring-up: {:?}", r.err().map(|(e, _)| e));
        Ok(())
    }

    proptest! {
        #![proptest_config(crate::laws(64))]

        /// Every state the board and the radio reach has a way back:
        /// dropped at any point of any session, they leave the board safe
        /// and ready for the next process.
        #[test]
        fn a_session_dropped_at_any_point_leaves_the_board_safe(acts in proptest::collection::vec(any_act(), 1..10)) {
            let (link, h) = fake::link(Faults::default(), DEPTH);
            let mut held = Held::Board(Box::new(Board::new(link).unwrap()));
            for act in acts {
                held = match (act, held) {
                    (Act::Apply(cfg), Held::Board(b)) => match b.bring_up(&cfg) {
                        Ok(r) => Held::Radio(Box::new(r)),
                        Err((_, b)) => Held::Board(Box::new(b)),
                    },
                    (Act::Apply(cfg), Held::Radio(mut r)) => {
                        let _ = r.apply(&cfg);
                        Held::Radio(r)
                    }
                    (Act::Lose(n), held) => {
                        let mut model = m(&h);
                        let at = model.commands.len() + n;
                        model.faults.drop_results.push(at);
                        drop(model);
                        held
                    }
                    (Act::Stick, held) => {
                        m(&h).faults.stuck = vec![0x016, 0x05E, 0x244, 0x284];
                        held
                    }
                    (Act::Stream(k), Held::Board(mut b)) => {
                        stream_some(b.rx(), k);
                        Held::Board(b)
                    }
                    (Act::Stream(k), Held::Radio(mut r)) => {
                        stream_some(r.rx(), k);
                        Held::Radio(r)
                    }
                    (Act::Restart, Held::Radio(mut r)) => {
                        let _ = r.restart();
                        Held::Radio(r)
                    }
                    (Act::HoldReset, Held::Radio(mut r)) => {
                        let _ = r.hold_reset();
                        Held::Radio(r)
                    }
                    (Act::Restart | Act::HoldReset, held @ Held::Board(_)) => held,
                };
            }
            drop(held);
            left_safe(&h)?;
        }
    }

    /// The law's edge: each command of an apply from a transmitting
    /// configuration to a receiving one lost in turn (between the mute and
    /// the chains, in the middle of a calibration, the drop's own mute),
    /// the radio then dropped.
    #[test]
    fn a_lost_command_anywhere_in_an_apply_then_a_drop_leaves_the_board_safe() {
        let example = RadioConfig::parse(include_str!("../examples/config.toml")).unwrap();
        let rx_only = RadioConfig::parse(RX_ONLY).unwrap();
        let commands = {
            let (link, h) = fake::link(Faults::default(), DEPTH);
            let Ok(mut r) = Board::new(link).unwrap().bring_up(&example) else { panic!("bring-up") };
            let n = m(&h).commands.len();
            r.apply(&rx_only).unwrap();
            m(&h).commands.len() - n
        };
        assert!(commands > 3, "{commands}");
        for k in 1..=commands + 2 {
            let (link, h) = fake::link(Faults::default(), DEPTH);
            let Ok(mut r) = Board::new(link).unwrap().bring_up(&example) else { panic!("bring-up") };
            let at = m(&h).commands.len() + k;
            m(&h).faults.drop_results = vec![at];
            let _ = r.apply(&rx_only);
            drop(r);
            left_safe(&h).unwrap_or_else(|e| panic!("command {k} of {commands} lost: {e}"));
        }
        // the drop's own mute lost while the radio transmits: held in reset
        for k in 1..=2 {
            let (link, h) = fake::link(Faults::default(), DEPTH);
            let Ok(r) = Board::new(link).unwrap().bring_up(&example) else { panic!("bring-up") };
            let at = m(&h).commands.len() + k;
            m(&h).faults.drop_results = vec![at];
            drop(r);
            left_safe(&h).unwrap_or_else(|e| panic!("mute command {k} lost: {e}"));
        }
    }

}
