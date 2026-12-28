// SPDX-License-Identifier: GPL-3.0-or-later

//! Streams on the data endpoints (docs/PROTOCOL.md sections 1 to 3): the rx
//! stream every streaming command runs, the checker it applies to every
//! packet that arrives, and tx bursts.
//!
//! # An rx stream's life
//!
//! [`RxStream`] owns one stream from its START to its END_OF_BURST
//! (`board::Rx::stream` makes it):
//!
//! 1. start: the data port is checked against the shape; a stream left
//!    running (by a process that ended without stopping it) is stopped and
//!    read to its END_OF_BURST; the transfers are queued; source, packet
//!    size, count, the event counters (`RxStream::before`), the time,
//!    START and a read of rx_ctrl go in one command packet: a start the
//!    FPGA refused (rx_ctrl bit 2) is [`Error::Refused`], naming the rule.
//! 2. run: each transfer framed alone ([`Check::transfer`]: one FX3 buffer
//!    is one packet, PROTOCOL.md 1); one that is not whole packets is
//!    counted and dropped, and [`BAD_TRANSFERS_IN_A_ROW`] of them in a row
//!    end the stream ([`Error::Framing`]). Every packet through [`Check`].
//!    The stream begins at its first
//!    packet, START_OF_BURST with sequence 0 (PROTOCOL.md 2, 3.1) and a
//!    time not before the one read with the START: that packet confirms
//!    the START; packets before it are a stopped stream's leftovers
//!    (`Check::stale`), and none within `RX_STALL` is
//!    [`Error::NotStarted`]. The consumer's callback or the stop flag
//!    (`RxStream::stop_on`, SIGINT through [`sigint`]) asks for the end:
//!    STOP, then the packets up to END_OF_BURST.
//! 3. drop, on every path (the end, an error, a panic unwinding): STOP if
//!    not yet sent, the endpoint read to the END_OF_BURST (at most
//!    `RX_STALL`), every queued transfer cancelled and collected. The next
//!    stream starts from an idle framer and an empty endpoint.

use crate::proto::{self, Flags, Format, Header, Kind, Length, BUS_BYTES_PER_SEC};
use crate::regs::{self, rx, Counters, PortMode, RadioReg, RxCtrl, RxSource};
use crate::sample::StreamChannels;
use crate::usb::{self, Ctrl, Pipe, Transport};
use nusb::transfer::TransferError;
use std::ops::Range;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::time::{Duration, Instant};

/// No rx transfer for this long is a stalled stream, not a slow host: a full
/// 16 KiB packet takes at most a few milliseconds at the test rates, and the
/// FPGA sends one whenever it has a packet's worth. Also the bound of
/// reading a stopped stream to its END_OF_BURST, which comes after at most
/// the packets the FPGA's ring and the FX3 hold.
const RX_STALL: Duration = Duration::from_secs(2);

/// A tx transfer that has not completed this long after the burst's start
/// is stuck, not queued: 5 s is over 1000 16 KiB packets at the bus rate.
/// `send` adds the lead before the burst, during which the FPGA's tx ring
/// fills and transfers wait for its tick.
const TX_STALL: Duration = Duration::from_secs(5);

/// The header-only END_OF_BURST that closes a broken burst is one 16-byte
/// transfer into a ring the cancelled transfers have left: 100 ms is
/// thousands of times its bus time, and only bounds a dead endpoint.
const TX_CLOSE_WAIT: Duration = Duration::from_millis(100);

/// Consecutive rx transfers that are not whole packets after which a stream
/// is given up ([`Error::Framing`]). One bad transfer costs its one packet
/// (PROTOCOL.md 1: one FX3 buffer is one packet, and the next transfer
/// starts a packet again), so a capture goes on across one. A run of this
/// many is no corruption but a stream that cannot be read: an FPGA image
/// that speaks another header version, or a link that delivers nothing
/// whole. 16 transfers is 16 full packets (256 KiB, under a millisecond of
/// a full-rate stream): random corruption that long would also have ended
/// the capture's usefulness.
pub const BAD_TRANSFERS_IN_A_ROW: u64 = 16;

/// Mismatching values a [`Check`] keeps for its report.
pub const REPORTED: usize = 5;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    /// The link, a transfer's error among them (`usb::Error::Transfer`:
    /// one path for every USB failure).
    #[error(transparent)]
    Usb(#[from] usb::Error),
    #[error("no rx transfer within {0:?}")]
    RxStalled(Duration),
    #[error("the rx stream did not start: no START_OF_BURST packet within {wait:?} \
             (rx_ctrl {rx_ctrl:#x}, bit 0 = a stream runs; status {status:#x}, bit 3 = streams can run)")]
    NotStarted { wait: Duration, rx_ctrl: u32, status: u32 },
    #[error("a tx transfer did not complete within {0:?}")]
    TxStalled(Duration),
    /// [`BAD_TRANSFERS_IN_A_ROW`] consecutive rx transfers were not whole
    /// packets; the last one's fault.
    #[error("rx stream: {in_a_row} transfers in a row held no whole packet (the last: {last}); \
             an FPGA image of another protocol version, or a broken link")]
    Framing { in_a_row: u64, last: proto::Error },
    /// rx_ctrl bit 2 after the START: the FPGA refused the stream's
    /// configuration. `cause`: the rule of PROTOCOL.md 6 (rx_ctrl) that
    /// what was written breaks, None if it breaks none of them (the image
    /// checks rules this host does not know).
    #[error("the FPGA refused the rx start (rx_ctrl {rx_ctrl:#x}, bit 2): {} - written: {format}, channels {channels:#04b}, data port {port}",
            cause.unwrap_or("none of PROTOCOL.md's rules (format, channels, rate) is broken by what was written: \
                             the image's rules differ from this host's"))]
    Refused { rx_ctrl: u32, cause: Option<&'static str>, format: Format, channels: u8, port: &'static str },
    #[error("tx packet: {0}")]
    TxPacket(proto::Error),
    /// The consumer's error, which ended the stream (its own type, for
    /// the caller that made it to match).
    #[error(transparent)]
    Sink(Box<dyn std::error::Error + Send + Sync>),
    /// rate x bytes per sample time is not below the bus's 400 MB/s.
    #[error("stream {rate_hz} Hz x {channels} channel(s) at {format}: {bytes_per_s} B/s is not below \
             the bus's {BUS_BYTES_PER_SEC} B/s; use sc12, fewer channels or a lower rate")]
    Bus { rate_hz: f64, channels: usize, format: proto::Format, bytes_per_s: f64 },
    /// The stream's channel count and the data port's interleave disagree.
    #[error("the data port is {port}, but the stream asks for {channels} channel(s): apply a \
             configuration with the same channel count")]
    Port { channels: usize, port: &'static str },
}

/// A transfer's error is the link's: `Usb(usb::Error::Transfer(..))`.
impl From<TransferError> for Error {
    fn from(e: TransferError) -> Error {
        Error::Usb(usb::Error::Transfer(e))
    }
}

pub type Result<T> = std::result::Result<T, Error>;

/// One stream's shape: its wire format and channels, channel 0 or both
/// (`StreamChannels`): every value is a stream, with a sample time and a
/// packet size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Shape {
    format: Format,
    channels: StreamChannels,
}

impl Shape {
    pub const fn new(format: Format, channels: StreamChannels) -> Shape {
        Shape { format, channels }
    }

    pub fn format(self) -> Format {
        self.format
    }

    pub fn channels(self) -> StreamChannels {
        self.channels
    }

    /// The number of channels, 1 or 2.
    pub fn count(self) -> usize {
        self.channels.count()
    }

    /// Sample times in a full packet.
    pub fn spp(self) -> usize {
        self.format.full_spp(self.channels)
    }

    pub fn bytes_per_time(self) -> usize {
        self.format.bytes_per_time(self.count())
    }

    /// The stream's channel count is the data port's: 2R2T carries two, 1R1T
    /// one. The port is a property of the applied configuration (radio
    /// register 0x030 bit 1, `regs::RadioReg`), the channels of the stream.
    pub fn port_matches(self, port: PortMode) -> bool {
        self.channels == port.channels()
    }

    /// The bus cannot carry this stream alone (32 bits x 100 MHz,
    /// PROTOCOL.md 3).
    pub fn check_bus(self, rate_hz: f64) -> Result<()> {
        self.check_load(rate_hz, 1)
    }

    /// ... nor this stream and a stream of the same shape the other way (a
    /// full-duplex test carries both at once: 2 x 2 channels, sc16, 30.72
    /// MS/s is 491.52 MB/s and does not fit).
    pub fn check_bus_full_duplex(self, rate_hz: f64) -> Result<()> {
        self.check_load(rate_hz, 2)
    }

    fn check_load(self, rate_hz: f64, directions: usize) -> Result<()> {
        let bytes_per_s = directions as f64 * rate_hz * self.bytes_per_time() as f64;
        if bytes_per_s >= BUS_BYTES_PER_SEC {
            return Err(Error::Bus { rate_hz, channels: self.count(), format: self.format, bytes_per_s });
        }
        Ok(())
    }
}

/// A value that differed from what its tick must carry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mismatch {
    pub time: u64,
    /// I0 Q0 I1 Q1: 0 .. 3
    pub value: usize,
    pub got: i16,
    pub want: i16,
}

/// What an rx stream showed, packet by packet.
#[derive(Debug)]
pub struct Check {
    pub packets: u64,
    pub sample_times: u64,
    pub lost: u64,
    pub overflow_flags: u64,
    pub bad_values: u64,
    pub bad_headers: u64,
    /// rx transfers that held something other than whole packets
    /// (PROTOCOL.md 1), dropped whole: the stream went on from the next
    /// one. The sample times they held are counted in `lost` (from the
    /// next packet's time), not as a bad header.
    pub bad_transfers: u64,
    /// Packets before the stream's first (START_OF_BURST, sequence 0): a
    /// stopped stream's leftovers, not counted or checked otherwise.
    pub stale: u64,
    /// Whether `values` compares sample_times against `expect` at all: off for a
    /// source with no closed form (the radio).
    pub check_values: bool,
    /// The values are a timed tx burst played back (the loopback). A tx
    /// gap (UNDERFLOW: the FPGA's tx ring ran dry) plays zeros where the
    /// burst was due, and the rest of the burst plays shifted by the gap
    /// (sample_domain.v): so a sample time of zeros where a value was due
    /// is a gap tick, and `expect` is asked for the tick shifted by the gap
    /// ticks so far. rx gaps need nothing: the headers' times say them.
    pub follow_tx_gaps: bool,
    /// Gap ticks so far: zeros where the burst was due. The caller tells
    /// them from a data path that zeroes values by the UNDERFLOW count.
    pub tx_gap_times: u64,
    /// When set, sample_times are instead checked against the AD9361's BIST
    /// pseudo-random sequence (prbs.rs), bit 0 of every word.
    pub prbs: Option<crate::prbs::Checker>,
    /// The first data packet's time.
    pub first: Option<u64>,
    /// Every gap: the time its first lost sample time was due, and how many
    /// were lost; the first `GAPS_TIMED` (`loss_timing`).
    pub gaps: Vec<(u64, u64)>,
    /// Gaps after the first `GAPS_TIMED`: counted, not timed.
    pub gaps_untimed: u64,
    /// Why the rx loop ran as a normal thread: the kernel's refusal of
    /// realtime priority and what raises it (`RxStream::run` asks for it),
    /// for the caller to say. None: realtime, or not run.
    pub not_realtime: Option<String>,
    /// The time and sequence the next packet must carry.
    pub next: Option<(u64, u16)>,
    /// The first [`REPORTED`] mismatching values.
    pub mismatches: Vec<Mismatch>,
    /// The stream's first packet has arrived: from now on every packet is
    /// this stream's, and an END_OF_BURST ends it.
    started: bool,
    /// The time the stream's START was written: its first packet's time is
    /// not before it, where a stopped stream's first packet's is.
    since: u64,
    /// This stream's STOP has been sent (`RxStream::run` sets it).
    stop_sent: bool,
    /// A transfer was dropped since the last packet (`Check::dropped`): the
    /// next packet's sequence and time gap are expected to jump.
    resync: bool,
    /// Bad transfers since the last good one.
    bad_in_a_row: u64,
}

/// What one packet was to the stream.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Seen {
    /// The header of a data packet that passed `Check::header`; its values
    /// were checked.
    pub data: Option<Header>,
    /// The packet carried sample_times (whether or not its header passed).
    pub sample_times: bool,
    /// The packet ends the stream: its END_OF_BURST.
    pub end: bool,
}

/// Gaps whose time `Check` keeps (16 bytes each).
pub const GAPS_TIMED: usize = 65_536;
/// Seconds with losses a summary lists.
pub const LOSS_SECONDS_SHOWN: usize = 12;

impl Default for Check {
    /// `check_values` on: a Check that does not compare sample_times must say so.
    fn default() -> Self {
        Check {
            packets: 0,
            sample_times: 0,
            lost: 0,
            overflow_flags: 0,
            bad_values: 0,
            bad_headers: 0,
            bad_transfers: 0,
            stale: 0,
            first: None,
            gaps: Vec::new(),
            gaps_untimed: 0,
            not_realtime: None,
            next: None,
            mismatches: Vec::new(),
            started: false,
            since: 0,
            stop_sent: false,
            resync: false,
            bad_in_a_row: 0,
            check_values: true,
            follow_tx_gaps: false,
            tx_gap_times: 0,
            prbs: None,
        }
    }
}

impl Check {
    /// When the losses happened, for a summary: how many gaps, the first
    /// and the last in seconds into the stream (from its first sample
    /// time), and the sample times lost in each second that lost any (the
    /// first `LOSS_SECONDS_SHOWN`). None: nothing lost.
    pub fn loss_timing(&self, rate: f64) -> Option<String> {
        let (first, last) = (self.gaps.first()?, self.gaps.last()?);
        let origin = self.first.unwrap_or(first.0);
        let at = |t: u64| t.saturating_sub(origin) as f64 / rate;
        let mut seconds: std::collections::BTreeMap<u64, u64> = std::collections::BTreeMap::new();
        for (t, n) in &self.gaps {
            *seconds.entry(at(*t) as u64).or_default() += n;
        }
        let shown: Vec<String> = seconds.iter().take(LOSS_SECONDS_SHOWN).map(|(s, n)| format!("{s} s: {n}")).collect();
        let more = seconds.len().saturating_sub(LOSS_SECONDS_SHOWN);
        Some(format!("losses in time: {} gaps, first {:.1} s, last {:.1} s into the stream; lost per second {}{}{}",
                     self.gaps.len() as u64 + self.gaps_untimed, at(first.0), at(last.0), shown.join(", "),
                     if more > 0 { format!(", and {more} more seconds") } else { String::new() },
                     if self.gaps_untimed > 0 { format!(" ({} later gaps not timed)", self.gaps_untimed) } else { String::new() }))
    }

    /// Nothing lost, flagged or wrong.
    pub fn clean(&self) -> bool {
        self.lost == 0 && self.bad_values == 0 && self.bad_headers == 0 && self.bad_transfers == 0 && self.overflow_flags == 0
            && self.tx_gap_times == 0
            && self.prbs.as_ref().is_none_or(crate::prbs::Checker::ok)
    }

    /// One rx transfer, framed alone (`proto::packets`): its packets in
    /// order through [`Check::packet`], each with `on`; or, if it is not
    /// whole packets, [`Check::dropped`] - the whole transfer, since its
    /// leading "packets" may be the bad one's (a flipped length bit).
    /// Err once [`BAD_TRANSFERS_IN_A_ROW`] bad ones come in a row.
    pub fn transfer(
        &mut self,
        t: &[u8],
        s: Shape,
        expect: &impl Fn(u64) -> [i16; 4],
        values: &mut Vec<i16>,
        mut on: impl FnMut(Seen, &mut Vec<i16>, &Check) -> Result<()>,
    ) -> Result<()> {
        let framing = proto::packets(t, proto::DATA_BUFFER);
        if let Some(last) = framing.bad {
            self.dropped();
            if self.bad_in_a_row >= BAD_TRANSFERS_IN_A_ROW {
                return Err(Error::Framing { in_a_row: self.bad_in_a_row, last });
            }
            return Ok(());
        }
        self.bad_in_a_row = 0;
        for r in framing.packets {
            let seen = self.packet(&t[r], s, expect, values);
            on(seen, values, self)?;
        }
        Ok(())
    }

    /// One rx transfer was dropped: counted, and the next packet's jump in
    /// sequence and time (the dropped sample times, counted lost) is no
    /// bad header. Before the stream's first packet the dropped transfer
    /// may have been that packet: the first packet whose time is not
    /// before the START then starts the stream, whatever its flags.
    pub fn dropped(&mut self) {
        self.bad_transfers += 1;
        self.bad_in_a_row += 1;
        self.resync = true;
    }

    /// The stream's first packet has arrived (its START confirmed).
    pub fn started(&self) -> bool {
        self.started
    }

    /// One data packet's header (`n` sample times) against the stream so
    /// far: format and channels as configured, HAS_TIME, times contiguous
    /// unless OVERFLOW says sample_times were dropped (then the gap is counted
    /// lost), sequence +1. False for a header that must not be used.
    pub fn header(&mut self, h: &Header, s: Shape, n: usize) -> bool {
        if h.format != Some(s.format) || h.channels != s.channels.wire() || !h.flags.contains(Flags::HAS_TIME) {
            self.bad_headers += 1;
            return false;
        }
        let overflow = h.flags.contains(Flags::OVERFLOW);
        let resync = std::mem::take(&mut self.resync);
        if let Some((time, seq)) = self.next {
            let gap = proto::lost(time, 0, h.time);
            // after a dropped transfer, sequence and time jump by its packet
            let jumped = resync && gap >= 0;
            if !jumped && (h.sequence != seq || gap < 0 || (gap > 0) != overflow) {
                self.bad_headers += 1;
            }
            self.lost += gap.max(0) as u64;
            if gap > 0 {
                if self.gaps.len() < GAPS_TIMED { self.gaps.push((time, gap as u64)); } else { self.gaps_untimed += 1; }
            }
        }
        self.overflow_flags += overflow as u64;
        self.first.get_or_insert(h.time);
        self.packets += 1;
        self.sample_times += n as u64;
        self.next = Some((h.time + n as u64, h.sequence.wrapping_add(1)));
        true
    }

    /// Every sample time of a packet against `expect(t)`, the four values I0
    /// Q0 I1 Q1 tick t must carry (the first `2 x count` of them compared).
    pub fn values(&mut self, h: &Header, v: &[i16], s: Shape, expect: &impl Fn(u64) -> [i16; 4]) {
        if let Some(p) = &mut self.prbs {
            p.feed(v, s.channels());
            return;
        }
        if !self.check_values {
            return;
        }
        for (k, got) in v.chunks(2 * s.count()).enumerate() {
            let time = h.time + k as u64;
            let mut want = expect(time.saturating_sub(self.tx_gap_times));
            if self.follow_tx_gaps && got.iter().all(|g| *g == 0) && want[..got.len()].iter().any(|w| *w != 0) {
                // a tx gap tick: the burst is due one tick later
                self.tx_gap_times += 1;
                want = [0; 4];
            }
            for (j, &g) in got.iter().enumerate() {
                if g != want[j] {
                    if self.mismatches.len() < REPORTED {
                        self.mismatches.push(Mismatch { time, value: j, got: g, want: want[j] });
                    }
                    self.bad_values += 1;
                }
            }
        }
    }

    /// One rx packet's wire bytes (a range of `proto::packets`). Until the
    /// stream's first packet (an rx packet with START_OF_BURST and sequence
    /// 0, its time not before the START: `RxStream::run` sets that time)
    /// every packet is stale: counted in `stale`, nothing else. One
    /// exception: once this stream's STOP is sent, a header-only packet
    /// with START_OF_BURST + END_OF_BURST is its own end - the framer's
    /// answer to a STOP before the first packet, whose time is the
    /// previous stream's end (PROTOCOL.md 3.2: undefined). Were it a
    /// leftover instead, this stream is stopped all the same; its own end
    /// then stays on the endpoint, stale for the next stream. From it
    /// on, a data packet's values are unpacked into `values` and, if its
    /// header passes, checked; a packet of another kind, or whose payload
    /// is not whole sample times, counts as a bad header; END_OF_BURST ends
    /// the stream.
    pub fn packet(&mut self, p: &[u8], s: Shape, expect: &impl Fn(u64) -> [i16; 4], values: &mut Vec<i16>) -> Seen {
        let mut seen = Seen::default();
        let h = match Header::decode(p) {
            Ok(h) if h.kind == Kind::Rx => h,
            _ if !self.started => {
                self.stale += 1;
                return seen;
            }
            _ => {
                self.bad_headers += 1;
                return seen;
            }
        };
        if !self.started {
            let first = h.flags.contains(Flags::START_OF_BURST) && h.sequence == 0;
            let stopped_at_start = self.stop_sent && h.length == Length::MIN && h.flags.contains(Flags::END_OF_BURST);
            // the first packet may have been in a dropped transfer
            let first_lost = self.resync && h.time >= self.since;
            if !(first && (h.time >= self.since || stopped_at_start) || first_lost) {
                self.stale += 1;
                return seen;
            }
            self.started = true;
        }
        let payload = h.length.get() - proto::HEADER;
        if payload > 0 {
            let bpt = s.bytes_per_time();
            if !payload.is_multiple_of(bpt) {
                self.bad_headers += 1;
                return seen;
            }
            let n = payload / bpt;
            if proto::unpack(s.format, &p[proto::HEADER..proto::HEADER + payload], values).is_err() {
                // whole sample times are whole values: unreachable, counted all the same
                self.bad_headers += 1;
                return seen;
            }
            seen.sample_times = true;
            if self.header(&h, s, n) {
                self.values(&h, values, s, expect);
                seen.data = Some(h);
            }
        }
        seen.end = h.flags.contains(Flags::END_OF_BURST);
        seen
    }
}

// -- the rx stream ----------------------------------------------------------------

/// SIGINT's flag: set by the handler [`sigint`] installs, polled by every
/// rx stream told to stop on it.
static SIGINT: AtomicBool = AtomicBool::new(false);

/// SIGINTs received.
static SIGINTS: AtomicU32 = AtomicU32::new(0);

/// The SIGINT that ends the process at once (no drop runs, a stream is left
/// running): the third. One Ctrl-C can arrive twice - `timeout -s INT`
/// signals the process and then its process group, which holds it too
/// (measured: 1 run in 5 got two), and an impatient user presses twice - so
/// the first two only ask; the third can only be a deliberate repeat, the
/// way out of a process that no longer gets to its streams.
const SIGINT_KILL: u32 = 3;

// a libc call; why it is sound: the SAFETY comment at the block
#[allow(unsafe_code)]
extern "C" fn on_sigint(_: libc::c_int) {
    // async-signal-safe only: atomics, sigaction, raise
    SIGINT.store(true, Ordering::Relaxed);
    if SIGINTS.fetch_add(1, Ordering::Relaxed) + 1 >= SIGINT_KILL {
        // SAFETY: a zeroed sigaction with SIG_DFL is valid; SIGINT is
        // blocked while this handler runs, so the raised one is delivered,
        // with the default action, when it returns
        unsafe {
            let mut act: libc::sigaction = std::mem::zeroed();
            act.sa_sigaction = libc::SIG_DFL;
            libc::sigaction(libc::SIGINT, &act, std::ptr::null_mut());
            libc::raise(libc::SIGINT);
        }
    }
}

/// Route SIGINT (Ctrl-C) to a flag instead of ending the process, and
/// return the flag, for [`RxStream::stop_on`]: a stream then ends as when
/// its consumer asks (STOP, the packets to END_OF_BURST), and the program
/// goes on to write what it has. The handler stays installed: a second
/// SIGINT only asks again (it may be the same Ctrl-C delivered twice); the
/// third ends the process at once ([`SIGINT_KILL`]).
// a libc call; why it is sound: the SAFETY comment at the block
#[allow(unsafe_code)]
pub fn sigint() -> &'static AtomicBool {
    static INSTALL: std::sync::Once = std::sync::Once::new();
    INSTALL.call_once(|| {
        // SAFETY: a zeroed sigaction is valid; the handler only stores to
        // an atomic, which is async-signal-safe.
        unsafe {
            let mut act: libc::sigaction = std::mem::zeroed();
            act.sa_sigaction = on_sigint as *const () as libc::sighandler_t;
            act.sa_flags = libc::SA_RESTART;
            libc::sigemptyset(&mut act.sa_mask);
            libc::sigaction(libc::SIGINT, &act, std::ptr::null_mut());
        }
    });
    &SIGINT
}

/// One rx stream, START to END_OF_BURST (module doc, "An rx stream's
/// life"). It holds the control side and the rx endpoint for its whole
/// life, so nothing else can write a register or start another stream
/// while it runs.
pub struct RxStream<'a, T: Transport> {
    ctrl: &'a mut Ctrl<T>,
    rx: &'a mut T::In,
    shape: Shape,
    before: Counters,
    /// The time read in the command that wrote START.
    since: u64,
    stop_flag: Option<&'a AtomicBool>,
    /// STOP has been written (or nothing was started).
    stopped: bool,
    /// The stream's END_OF_BURST has been read (or nothing was started).
    ended: bool,
    /// The stream's first packet has been read.
    started: bool,
}

impl<'a, T: Transport> RxStream<'a, T> {
    /// Start a stream of `shape` from `source`, continuous, full packets,
    /// `depth` transfers in flight.
    pub(crate) fn start(ctrl: &'a mut Ctrl<T>, rx: &'a mut T::In, depth: usize, shape: Shape, source: RxSource) -> Result<Self> {
        // the AD9361's data port is set by the applied configuration (radio
        // register 0x030 bit 1: 2R2T); a stream of a different width would
        // interleave the sample_times wrongly, so refuse it here
        let r = ctrl.read_all(&[regs::RADIO, regs::RX_CTRL])?;
        let mode = RadioReg::decode(r[0]).port;
        let port = mode.name();
        if !shape.port_matches(mode) {
            return Err(Error::Port { channels: shape.count(), port });
        }
        let mut s = RxStream { ctrl, rx, shape, before: Counters::default(), since: 0, stop_flag: None, stopped: true, ended: true, started: false };
        if r[1] & rx::START != 0 {
            // a stream left running, or this START would be ignored
            stop_left_running(s.ctrl, s.rx)?;
        }
        for _ in 0..depth {
            let b = s.rx.allocate(proto::DATA_BUFFER);
            s.rx.submit(b);
        }
        // from here the START may have run: dropping ends the stream
        (s.stopped, s.ended) = (false, false);
        let mut ops = vec![
            proto::Op::Write { addr: regs::RX_SOURCE, data: source.encode() },
            proto::Op::Write { addr: regs::RX_SPP, data: shape.spp() as u32 },
            proto::Op::Write { addr: regs::RX_COUNT, data: 0 },
        ];
        ops.extend(Counters::REGS.map(|addr| proto::Op::Read { addr }));
        // time_lo latches time_hi
        ops.extend([proto::Op::Read { addr: regs::TIME_LO }, proto::Op::Read { addr: regs::TIME_HI }]);
        let config = RxCtrl { format: shape.format, channels: shape.channels }.config();
        ops.push(proto::Op::Write { addr: regs::RX_CTRL, data: rx::START | config });
        // in the same command: whether the start was taken (rx_framer runs
        // on the bus clock and sets `refused` the cycle after the strobe,
        // before the next operation's read)
        ops.push(proto::Op::Read { addr: regs::RX_CTRL });
        let replies = s.ctrl.exec(&ops)?;
        if let Some(r) = replies.iter().find(|r| !r.status.is_ok()) {
            return Err(usb::Error::Status { opcode: r.opcode, addr: r.addr, status: r.status }.into());
        }
        s.before = Counters::from_words(std::array::from_fn(|i| replies[3 + i].data));
        s.since = regs::time(replies[10].data, replies[11].data);
        let rx_ctrl = replies[13].data;
        // refused: no stream, nothing to stop or read (bit 2 with bit 0 set
        // would be an earlier start's, left over: a stream runs)
        if rx_ctrl & rx::REFUSED != 0 && rx_ctrl & rx::RUNNING == 0 {
            (s.stopped, s.ended) = (true, true);
            let cause = rx::refusal(config, mode == PortMode::TwoRTwoT);
            return Err(Error::Refused { rx_ctrl, cause, format: shape.format, channels: shape.channels.wire().bits(), port });
        }
        Ok(s)
    }

    /// The event counters as the stream started (read in the command
    /// packet that started it).
    pub fn before(&self) -> Counters {
        self.before
    }

    /// End the stream when `flag` is set, as when the consumer asks:
    /// [`sigint`]'s flag routes Ctrl-C here.
    pub fn stop_on(mut self, flag: &'a AtomicBool) -> Self {
        self.stop_flag = Some(flag);
        self
    }

    /// Run the stream: every packet through `check`; after each packet with
    /// sample_times call `packet` with the header and values (I0 Q0 [I1
    /// Q1] per sample time) of a packet whose header passed (None
    /// otherwise) and the check so far. The values are the loop's own
    /// buffer, lent: a consumer that keeps them swaps in another (any
    /// length) instead of copying them. STOP is sent once `packet` returns
    /// true or the stop flag is set; the stream ends at its END_OF_BURST.
    /// Returns the seconds streamed. On every return, the stream is stopped
    /// and the endpoint drained (`Drop`).
    ///
    /// Each transfer is framed alone (PROTOCOL.md 1: one FX3 buffer is one
    /// packet, so a transfer starts with a header and holds whole packets):
    /// nothing is carried from one transfer to the next. A transfer that is
    /// not whole packets is dropped and counted ([`Check::transfer`]); the
    /// stream goes on from the next one, and ends with [`Error::Framing`]
    /// only after [`BAD_TRANSFERS_IN_A_ROW`] of them in a row.
    pub fn run(
        mut self,
        check: &mut Check,
        expect: &impl Fn(u64) -> [i16; 4],
        mut packet: impl FnMut(Option<(&Header, &mut Vec<i16>)>, &Check) -> Result<bool>,
    ) -> Result<f64> {
        let start = Instant::now();
        let s = self.shape;
        check.since = self.since;
        let mut values = Vec::new();
        let realtime = crate::usb::Realtime::enter();
        check.not_realtime = realtime.refused.clone();
        while !self.ended {
            if !self.stopped && self.stop_flag.is_some_and(|f| f.load(Ordering::Relaxed)) {
                self.stop()?;
            }
            let Some(c) = self.rx.wait_next_complete(RX_STALL) else {
                return Err(if check.started() { Error::RxStalled(RX_STALL) } else { self.not_started() });
            };
            let n = c.actual_len;
            let buf = c.into_result()?;
            check.stop_sent = self.stopped;
            let mut stop = false;
            let r = check.transfer(&buf[..n], s, expect, &mut values, |seen, values, check| {
                if seen.sample_times {
                    let data = seen.data.as_ref().map(|h| (h, &mut *values));
                    stop |= packet(data, check)?;
                }
                self.ended |= seen.end;
                Ok(())
            });
            self.rx.submit(buf);
            self.started = check.started();
            r?;
            if stop && !self.stopped {
                self.stop()?;
            }
        }
        Ok(start.elapsed().as_secs_f64())
    }

    /// STOP, once.
    fn stop(&mut self) -> Result<()> {
        self.ctrl.write(regs::RX_CTRL, rx::STOP)?;
        self.stopped = true;
        Ok(())
    }

    /// No START_OF_BURST came: why, from the registers.
    fn not_started(&mut self) -> Error {
        match self.ctrl.read_all(&[regs::RX_CTRL, regs::STATUS]) {
            Ok(r) => Error::NotStarted { wait: RX_STALL, rx_ctrl: r[0], status: r[1] },
            Err(e) => e.into(),
        }
    }

}

/// After STOP: read `rx` until the stream's END_OF_BURST (`started`: its
/// first packet was already read; with `any`, any stream's END_OF_BURST),
/// at most `RX_STALL`; whether it came. Each completion is parsed alone
/// (one FX3 buffer is one packet, and a header-only END_OF_BURST is 16
/// bytes), so a failed transfer costs only its own packet. A halted
/// endpoint is cleared; a disconnected one ends the wait.
fn read_to_end(rx: &mut impl Pipe, started: bool, any: bool) -> bool {
    let deadline = Instant::now() + RX_STALL;
    let mut ours = started;
    while let Some(left) = deadline.checked_duration_since(Instant::now()) {
        if rx.pending() == 0 {
            let b = rx.allocate(proto::DATA_BUFFER);
            rx.submit(b);
        }
        let Some(c) = rx.wait_next_complete(left) else { return false };
        match c.status {
            Err(TransferError::Disconnected) => return false,
            Err(TransferError::Stall) => {
                let _ = rx.clear_halt();
            }
            _ => {}
        }
        let mut end = false;
        for r in proto::packets(&c.buffer[..c.actual_len], proto::DATA_BUFFER).packets {
            let Ok(h) = Header::decode(&c.buffer[r]) else { continue };
            if h.kind != Kind::Rx {
                continue;
            }
            ours |= h.flags.contains(Flags::START_OF_BURST) && h.sequence == 0;
            end |= (ours || any) && h.flags.contains(Flags::END_OF_BURST);
        }
        rx.submit(c.buffer);
        if end {
            return true;
        }
    }
    false
}

/// A stream left running by a process that ended without stopping it (or
/// whose stop could not be read to its end): STOP, the endpoint read to
/// its END_OF_BURST, every transfer collected. Nothing is done when rx_ctrl
/// reads idle. Needed before a stream starts (its START would be ignored)
/// and before the AD9361 is reset: a reset ends the stream, but a stream
/// whose ring is full (nobody read it) cannot write its END_OF_BURST, and
/// the FPGA holds the sample path in reset until it has (b210.v x_rst):
/// the rate then reads 0 and no stream can start.
pub(crate) fn stop_left_running<T: Transport>(ctrl: &mut Ctrl<T>, pipe: &mut T::In) -> usb::Result<()> {
    if ctrl.read(regs::RX_CTRL)? & rx::START == 0 {
        return Ok(());
    }
    ctrl.write(regs::RX_CTRL, rx::STOP)?;
    let ended = read_to_end(pipe, false, true);
    usb::drain(pipe);
    if ended { Ok(()) } else { Err(usb::Error::LeftRunning(RX_STALL)) }
}

impl<T: Transport> Drop for RxStream<'_, T> {
    fn drop(&mut self) {
        if !self.stopped {
            // best effort: the stream's own error, if any, is the one reported
            let _ = self.stop();
        }
        if !self.ended {
            self.ended = read_to_end(self.rx, self.started, false);
        }
        usb::drain(self.rx);
    }
}

// -- tx -------------------------------------------------------------------------------

/// A burst of `n` sample times starting at tick `at`, value v (I0 Q0 [I1
/// Q1]) of sample time i being `value(i, v)`, as packets: full ones, the
/// last one shorter; HAS_TIME on every one, START_OF_BURST on the first,
/// END_OF_BURST on the last; sequence numbers 0, 1, ... (mod 2^16).
pub fn burst(s: Shape, at: u64, n: u64, value: impl Fn(u64, usize) -> i16) -> impl Iterator<Item = (Header, Vec<i16>)> {
    let per = s.spp() as u64;
    let packets = n.div_ceil(per);
    let nv = 2 * s.count();
    (0..packets).map(move |p| {
        let i0 = p * per;
        let m = per.min(n - i0);
        let mut values = Vec::with_capacity(m as usize * nv);
        for i in 0..m {
            for v in 0..nv {
                values.push(value(i0 + i, v));
            }
        }
        let mut flags = Flags::HAS_TIME;
        if p == 0 {
            flags |= Flags::START_OF_BURST;
        }
        if p + 1 == packets {
            flags |= Flags::END_OF_BURST;
        }
        // the length is tx_packet's to set
        let h = Header { length: Length::MIN, kind: Kind::Tx, format: Some(s.format), channels: s.channels.wire(), sequence: p as u16, flags, time: at + i0 };
        (h, values)
    })
}

/// A stream's length as an option gives it (`--seconds`): finite and
/// greater than 0, since a run of none records and checks nothing. The
/// option takes hyphen values, so that "-1" reaches this and is told
/// why, not taken for an option.
pub fn seconds(s: &str) -> std::result::Result<f64, String> {
    match s.parse::<f64>() {
        Ok(v) if v.is_finite() && v > 0.0 => Ok(v),
        Ok(_) => Err("a length of time, greater than 0".into()),
        Err(e) => Err(format!("{e}; a length of time in seconds, greater than 0")),
    }
}

/// The tx endpoint while a burst is being sent. Dropped before every
/// transfer has completed (an error, a panic unwinding), it cancels and
/// collects the transfers still queued; and unless the END_OF_BURST went
/// out whole (an error, or packets that ended early), it closes the burst
/// the FPGA may hold open with a header-only END_OF_BURST (PROTOCOL.md 3.3:
/// it ends the burst at its previous sample; outside a burst it does
/// nothing), so the DAC returns to 0 at once instead of running dry into an
/// UNDERFLOW.
struct TxBurst<'a, P: Pipe> {
    tx: &'a mut P,
    /// The last packet submitted: its format, channels and sequence.
    last: Option<Header>,
    /// Every transfer completed.
    done: bool,
}

impl<P: Pipe> Drop for TxBurst<'_, P> {
    fn drop(&mut self) {
        if !self.done {
            usb::drain(self.tx);
        }
        let Some(last) = self.last else { return };
        if self.done && last.flags.contains(Flags::END_OF_BURST) {
            return;
        }
        let end = Header { length: Length::MIN, flags: Flags::END_OF_BURST, sequence: last.sequence.wrapping_add(1), time: 0, ..last };
        let mut b = self.tx.allocate(proto::HEADER);
        b.clear();
        b.extend_from_slice(&end.encode());
        self.tx.submit(b);
        if self.tx.wait_next_complete(TX_CLOSE_WAIT).is_none() {
            usb::drain(self.tx);
        }
    }
}

/// Send `packets` on the tx endpoint with at most `depth` transfers in
/// flight, and wait for the last one; the packets sent. `lead` is the time
/// until the burst's first tick (transfers wait for it once the FPGA's tx
/// ring is full). On an error, or packets that end before an
/// END_OF_BURST, the burst is closed (`TxBurst`).
pub(crate) fn send(
    tx: &mut impl Pipe,
    packets: impl IntoIterator<Item = (Header, Vec<i16>)>,
    depth: usize,
    lead: Duration,
) -> Result<u64> {
    let wait = lead + TX_STALL;
    // a refusal here is the rx loop's answer too (one process, one
    // limit): said from its Check
    let _realtime = crate::usb::Realtime::enter();
    let mut burst = TxBurst { tx, last: None, done: false };
    let mut scratch = [0u8; proto::DATA_BUFFER];
    let mut sent = 0;
    for (h, values) in packets {
        let size = proto::tx_packet(h, &values, &mut scratch).map_err(Error::TxPacket)?;
        let mut buf = if burst.tx.pending() < depth {
            burst.tx.allocate(proto::DATA_BUFFER)
        } else {
            burst.tx.wait_next_complete(wait).ok_or(Error::TxStalled(wait))?.into_result()?
        };
        buf.clear();
        buf.extend_from_slice(&scratch[..size]);
        burst.tx.submit(buf);
        burst.last = Some(h);
        sent += 1;
    }
    while burst.tx.pending() > 0 {
        burst.tx.wait_next_complete(wait).ok_or(Error::TxStalled(wait))?.into_result()?;
    }
    burst.done = true;
    Ok(sent)
}

/// The sample times of a packet at tick `time` holding `n` of them that lie
/// in [from, to), as indices into the packet.
pub fn within(time: u64, n: usize, from: u64, to: u64) -> Range<usize> {
    let k0 = from.saturating_sub(time).min(n as u64) as usize;
    let k1 = to.saturating_sub(time).min(n as u64) as usize;
    k0..k1.max(k0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::proto::Channels;

    const S: Shape = Shape::new(Format::Sc12, StreamChannels::Both);

    fn shape(format: Format, channels: StreamChannels) -> Shape {
        Shape::new(format, channels)
    }

    #[test]
    fn the_bus_limit_is_checked_where_a_stream_starts() {
        let two_sc16 = shape(Format::Sc16, StreamChannels::Both);
        assert!(two_sc16.check_bus(30.72e6).is_ok()); // 245.76 MB/s
        let e = two_sc16.check_bus(61.44e6).unwrap_err();
        assert!(matches!(e, Error::Bus { .. }) && e.to_string().contains("491520000"), "{e}");
        // exactly 400 MB/s is not below the limit
        let e = two_sc16.check_bus(50e6).unwrap_err();
        assert!(e.to_string().contains("400"), "{e}");
        assert!(shape(Format::Sc16, StreamChannels::Ch0).check_bus(61.44e6).is_ok());
        assert!(S.check_bus(61.44e6).is_ok()); // sc12, 2 channels: 368.64
        // full duplex: 2 x 2 sc16 at 30.72 is 491.52 MB/s, over the bus
        assert!(two_sc16.check_bus(30.72e6).is_ok());
        let e = two_sc16.check_bus_full_duplex(30.72e6).unwrap_err();
        assert!(e.to_string().contains("491520000"), "{e}");
        assert!(S.check_bus_full_duplex(30.72e6).is_ok()); // sc12: 368.64
    }

    #[test]
    fn a_stream_must_match_the_data_port() {
        use crate::regs::PortMode::{OneROneT, TwoRTwoT};
        assert!(shape(Format::Sc12, StreamChannels::Ch0).port_matches(OneROneT));
        assert!(!shape(Format::Sc12, StreamChannels::Both).port_matches(OneROneT));
        assert!(S.port_matches(TwoRTwoT));
        assert!(!shape(Format::Sc12, StreamChannels::Ch0).port_matches(TwoRTwoT));
    }

    fn rx_header(time: u64, sequence: u16, flags: Flags) -> Header {
        Header { length: Length::MIN, kind: Kind::Rx, format: Some(S.format), channels: S.channels.wire(), sequence, flags: Flags::HAS_TIME | flags, time }
    }

    #[test]
    fn check_counts_a_gap_as_lost_only_with_overflow() {
        let mut c = Check::default();
        assert!(c.header(&rx_header(1000, 7, Flags::empty()), S, 100));
        // contiguous, sequence +1: clean
        assert!(c.header(&rx_header(1100, 8, Flags::empty()), S, 100));
        assert!(c.clean());
        // a gap of 50 flagged OVERFLOW: lost, header fine
        assert!(c.header(&rx_header(1250, 9, Flags::OVERFLOW), S, 100));
        assert_eq!((c.lost, c.overflow_flags, c.bad_headers), (50, 1, 0));
        // a gap without OVERFLOW: lost and a bad header
        assert!(c.header(&rx_header(1360, 10, Flags::empty()), S, 100));
        assert_eq!((c.lost, c.bad_headers), (60, 1));
        // OVERFLOW without a gap: a bad header, nothing lost
        assert!(c.header(&rx_header(1460, 11, Flags::OVERFLOW), S, 100));
        assert_eq!((c.lost, c.bad_headers), (60, 2));
        // time going backwards: a bad header, nothing lost
        assert!(c.header(&rx_header(1500, 12, Flags::empty()), S, 100));
        assert_eq!((c.lost, c.bad_headers), (60, 3));
        assert_eq!((c.packets, c.sample_times, c.first), (6, 600, Some(1000)));
        assert!(!c.clean());
    }

    #[test]
    fn check_wants_sequence_plus_one_across_the_wrap() {
        let mut c = Check::default();
        c.header(&rx_header(0, 0xFFFF, Flags::empty()), S, 10);
        c.header(&rx_header(10, 0, Flags::empty()), S, 10);
        assert_eq!(c.bad_headers, 0);
        c.header(&rx_header(20, 2, Flags::empty()), S, 10); // 1 skipped
        assert_eq!(c.bad_headers, 1);
    }

    #[test]
    fn check_rejects_wrong_format_channels_or_no_time() {
        for h in [
            Header { format: Some(Format::Sc16), ..rx_header(0, 0, Flags::empty()) },
            Header { format: None, ..rx_header(0, 0, Flags::empty()) },
            Header { channels: Channels::CH0, ..rx_header(0, 0, Flags::empty()) },
            Header { flags: Flags::empty(), ..rx_header(0, 0, Flags::empty()) },
        ] {
            let mut c = Check::default();
            assert!(!c.header(&h, S, 10), "{h:?}");
            assert_eq!((c.bad_headers, c.packets, c.next), (1, 0, None), "a rejected header does not advance the stream");
        }
    }

    #[test]
    fn check_values_counts_every_mismatch_and_keeps_the_first_few() {
        let mut c = Check::default();
        let h = rx_header(100, 0, Flags::empty());
        let expect = |t: u64| [t as i16, 1, 2, 3];
        // 10 sample times, value 2 wrong in each
        let v: Vec<i16> = (0..10).flat_map(|k| [100 + k, 1, 9, 3]).collect();
        // check_values off counts nothing
        c.check_values = false;
        c.values(&h, &v, S, &expect);
        assert_eq!(c.bad_values, 0);
        c.check_values = true;
        c.values(&h, &v, S, &expect);
        assert_eq!(c.bad_values, 10);
        assert_eq!(c.mismatches.len(), REPORTED);
        assert_eq!(c.mismatches[1], Mismatch { time: 101, value: 2, got: 9, want: 2 });
        // one channel compares I0 Q0 only
        let one = shape(S.format, StreamChannels::Ch0);
        let mut c = Check::default();
        c.values(&h, &[100, 1, 101, 1], one, &expect);
        assert_eq!(c.bad_values, 0);
    }

    /// An rx packet's wire bytes: `n` sample times of the pattern t, or none.
    fn wire(h: Header, n: usize) -> Vec<u8> {
        let values: Vec<i16> = (0..n as u64).flat_map(|k| [h.time + k, 1, 2, 3].map(|x| x as i16)).collect();
        let mut out = [0u8; proto::DATA_BUFFER];
        let size = proto::tx_packet(h, &values, &mut out).unwrap(); // kind becomes Tx: set Rx back
        let mut p = out[..size].to_vec();
        let length = Header::decode(&p).unwrap().length;
        p[..proto::HEADER].copy_from_slice(&Header { length, ..h }.encode());
        p
    }

    #[test]
    fn an_end_of_burst_before_data_is_a_stale_one() {
        let expect = |t: u64| [t as i16, 1, 2, 3];
        let mut c = Check::default();
        let mut values = Vec::new();
        // the stopped stream's END_OF_BURST, header only: ignored
        let stale = c.packet(&wire(rx_header(5, 3, Flags::END_OF_BURST), 0), S, &expect, &mut values);
        assert_eq!(stale, Seen::default());
        assert_eq!(c.stale, 1);
        let data = c.packet(&wire(rx_header(100, 0, Flags::START_OF_BURST), 4), S, &expect, &mut values);
        assert_eq!((data.data.map(|h| h.time), data.sample_times, data.end), (Some(100), true, false));
        assert_eq!(values.len(), 4 * 4);
        // now an END_OF_BURST ends the stream
        let end = c.packet(&wire(rx_header(104, 1, Flags::END_OF_BURST), 0), S, &expect, &mut values);
        assert!(end.end && !end.sample_times);
        assert!(c.clean(), "{c:?}");
    }

    /// The law of phase 2a, on random streams: packets of random sizes,
    /// each its own transfer, some transfers corrupted - cut at a random
    /// point, split in two transfers, their header's version changed,
    /// replaced by bytes that are no header - and some pairs merged into
    /// one transfer (two whole packets: valid). Through `Check::transfer`:
    /// every corrupted transfer is counted in `bad_transfers` and nothing
    /// else (no bad header, no bad value, nothing stale); every other
    /// packet is counted and checked; `lost` is exactly the sample times
    /// between the first and last packet delivered that were not
    /// delivered; the stream ends with `Framing` exactly when
    /// `BAD_TRANSFERS_IN_A_ROW` bad transfers come in a row, and goes on
    /// otherwise. Payload words have a top nibble of 0 (values below 256),
    /// so a split's second half never frames as a header: without a CRC,
    /// a payload that reads as a header could not be told from one.
    #[test]
    fn a_stream_survives_any_corruption_short_of_the_threshold() {
        let s16 = shape(Format::Sc16, StreamChannels::Both);
        let value = |t: u64| [(t % 256) as i16, (3 * t % 256) as i16, 5, 7];
        let mut seed = 0x2545_F491_4F6C_DD1Du64;
        let mut next = move || { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; seed };
        let (mut ended_by_threshold, mut survived) = (0, 0);
        for round in 0..400 {
            // a run of corruption now and then (packets 3 .. 3 + 2 x the
            // threshold): the threshold must be met
            let storm = round % 10 == 0;
            let n = if storm { 40 } else { 2 + (next() % 40) as usize };
            let mut t = 1000u64;
            let packets: Vec<(u64, usize, Vec<u8>)> = (0..n).map(|i| {
                let k = 1 + (next() % 64) as usize;
                let mut flags = Flags::HAS_TIME;
                if i == 0 { flags |= Flags::START_OF_BURST }
                if i + 1 == n { flags |= Flags::END_OF_BURST }
                let h = Header { length: Length::MIN, kind: Kind::Tx, format: Some(Format::Sc16), channels: Channels::BOTH, sequence: i as u16, flags, time: t };
                let values: Vec<i16> = (0..k as u64).flat_map(|j| value(t + j)).collect();
                let mut out = [0u8; proto::DATA_BUFFER];
                let size = proto::tx_packet(h, &values, &mut out).unwrap();
                let mut p = out[..size].to_vec();
                let length = Header::decode(&p).unwrap().length;
                p[..proto::HEADER].copy_from_slice(&Header { length, kind: Kind::Rx, ..h }.encode());
                let at = t;
                t += k as u64;
                (at, k, p)
            }).collect();
            // transfers: bytes, whether bad
            let mut transfers: Vec<(Vec<u8>, bool)> = Vec::new();
            let mut delivered = vec![false; n];
            let mut i = 0;
            while i < n {
                let p = &packets[i].2;
                let pick = if storm && (3..3 + 2 * BAD_TRANSFERS_IN_A_ROW as usize).contains(&i) { 2 } else { next() % 10 };
                match pick {
                    0 => transfers.push((p[..1 + next() as usize % (p.len() - 1)].to_vec(), true)),
                    1 => {
                        let cut = 4 * (1 + next() as usize % (p.len() / 4 - 1));
                        transfers.push((p[..cut].to_vec(), true));
                        transfers.push((p[cut..].to_vec(), true));
                    }
                    2 => { let mut b = p.clone(); b[3] = 0x20 | b[3] & 0x0F; transfers.push((b, true)) }
                    3 => transfers.push(((0..p.len()).map(|k| if k % 4 == 3 { next() as u8 & 0x0F } else { next() as u8 }).collect(), true)),
                    4 if i + 1 < n => {
                        transfers.push(([p.clone(), packets[i + 1].2.clone()].concat(), false));
                        delivered[i] = true;
                        delivered[i + 1] = true;
                        i += 1;
                    }
                    _ => { transfers.push((p.clone(), false)); delivered[i] = true }
                }
                i += 1;
            }
            let mut c = Check::default();
            let mut values = Vec::new();
            let (mut run, mut bad, mut err, mut ends) = (0, 0, None, 0);
            for (t, is_bad) in &transfers {
                let r = c.transfer(t, s16, &value, &mut values, |seen, _, _| { ends += seen.end as u32; Ok(()) });
                run = if *is_bad { run + 1 } else { 0 };
                bad += *is_bad as u64;
                if let Err(e) = r {
                    err = Some(e);
                    break;
                }
            }
            if run >= BAD_TRANSFERS_IN_A_ROW {
                assert!(matches!(err, Some(Error::Framing { in_a_row: BAD_TRANSFERS_IN_A_ROW, .. })), "round {round}: {err:?}");
                ended_by_threshold += 1;
                continue;
            }
            assert!(err.is_none(), "round {round}: {err:?}");
            survived += 1;
            let got: Vec<&(u64, usize, Vec<u8>)> = packets.iter().zip(&delivered).filter(|(_, d)| **d).map(|(p, _)| p).collect();
            assert_eq!((c.bad_transfers, c.bad_headers, c.bad_values, c.stale), (bad, 0, 0, 0), "round {round}: {c:?}");
            assert_eq!(c.packets, got.len() as u64, "round {round}");
            let lost = match (got.first(), got.last()) {
                (Some(a), Some(b)) => b.0 + b.1 as u64 - a.0 - got.iter().map(|p| p.1 as u64).sum::<u64>(),
                _ => 0,
            };
            assert_eq!(c.lost, lost, "round {round}");
            assert_eq!(ends, delivered[n - 1] as u32, "round {round}: the END_OF_BURST, if delivered");
        }
        assert!(ended_by_threshold >= 40 && survived >= 300, "{ended_by_threshold} {survived}");
    }

    #[test]
    fn packet_counts_other_kinds_and_partial_sample_times_as_bad_headers() {
        let expect = |_| [0; 4];
        let mut c = Check::default();
        let mut values = Vec::new();
        // the stream's first packet: from here every packet is the stream's
        assert!(c.packet(&wire(rx_header(0, 0, Flags::START_OF_BURST), 4), S, &expect, &mut values).sample_times);
        let mut p = wire(rx_header(0, 0, Flags::empty()), 4);
        let h = Header::decode(&p).unwrap();
        p[..proto::HEADER].copy_from_slice(&Header { kind: Kind::Result, ..h }.encode());
        assert_eq!(c.packet(&p, S, &expect, &mut values), Seen::default());
        // 4 sample times of 2 channels read as 1 channel: 24 bytes are 8 of 3
        let one = shape(S.format, StreamChannels::Ch0);
        let p = wire(rx_header(0, 0, Flags::empty()), 4);
        assert!(c.packet(&p, one, &expect, &mut values).sample_times, "whole sample times of the other shape");
        // a payload of 5 bytes is no whole sample time of either
        let mut odd = p.clone();
        odd[..proto::HEADER].copy_from_slice(&Header { length: Length::new(proto::HEADER + 5).unwrap(), ..h }.encode());
        assert_eq!(c.packet(&odd, S, &expect, &mut values), Seen::default());
        assert_eq!(c.bad_headers, 3); // kind, channels (the 1-channel read), partial
    }

    #[test]
    fn burst_packetises_with_flags_sequences_and_times() {
        let s = shape(Format::Sc16, StreamChannels::Ch0); // 4092 per packet
        let value = |i: u64, v: usize| (i as i16).wrapping_mul(3).wrapping_add(v as i16) & 0x7FF;
        let n = 2 * 4092 + 100;
        let p: Vec<(Header, Vec<i16>)> = burst(s, 1_000, n, value).collect();
        assert_eq!(p.len(), 3);
        let flags: Vec<Flags> = p.iter().map(|(h, _)| h.flags).collect();
        assert_eq!(flags, [
            Flags::HAS_TIME | Flags::START_OF_BURST,
            Flags::HAS_TIME,
            Flags::HAS_TIME | Flags::END_OF_BURST,
        ]);
        assert_eq!(p.iter().map(|(h, _)| (h.sequence, h.time)).collect::<Vec<_>>(), [(0, 1_000), (1, 5_092), (2, 9_184)]);
        assert_eq!(p.iter().map(|(_, v)| v.len()).collect::<Vec<_>>(), [2 * 4092, 2 * 4092, 2 * 100]);
        assert!(p.iter().all(|(h, _)| h.format == Some(s.format) && h.channels == s.channels.wire() && h.kind == Kind::Tx));
        // the values are value(i, v), i counted from the burst's start
        assert_eq!(&p[1].1[..4], &[value(4092, 0), value(4092, 1), value(4093, 0), value(4093, 1)]);
        assert_eq!(*p[2].1.last().unwrap(), value(n - 1, 1));
        // a burst of exactly one full packet: START and END on it
        let one: Vec<_> = burst(s, 0, 4092, value).collect();
        assert_eq!(one.len(), 1);
        assert_eq!(one[0].0.flags, Flags::HAS_TIME | Flags::START_OF_BURST | Flags::END_OF_BURST);
        assert_eq!(burst(s, 0, 0, value).count(), 0);
    }

    #[test]
    fn within_slices_the_kept_interval() {
        // packet at 100 holding 50: [100, 150)
        assert_eq!(within(100, 50, 0, u64::MAX), 0..50);
        assert_eq!(within(100, 50, 120, 130), 20..30);
        assert_eq!(within(100, 50, 120, 1000), 20..50);
        assert_eq!(within(100, 50, 0, 110), 0..10);
        // before and after the interval: empty
        assert!(within(100, 50, 150, 200).is_empty());
        assert!(within(100, 50, 0, 100).is_empty());
        assert!(within(100, 50, 200, 300).is_empty());
    }

    /// The stream begins at its first packet, START_OF_BURST with
    /// sequence 0. A data packet before it is a stopped stream's leftover:
    /// not counted, its values not checked.
    #[test]
    fn a_packet_before_the_start_of_burst_is_not_this_streams() {
        let expect = |t: u64| [t as i16, 1, 2, 3];
        let mut c = Check::default();
        let mut values = Vec::new();
        // a leftover data packet, mid-stream (sequence 3, no START_OF_BURST)
        let stale = c.packet(&wire(rx_header(5, 3, Flags::empty()), 4), S, &expect, &mut values);
        assert!(!stale.sample_times && stale.data.is_none(), "{stale:?}");
        assert_eq!((c.packets, c.sample_times, c.first), (0, 0, None));
        // the stream's first packet
        let first = c.packet(&wire(rx_header(100, 0, Flags::START_OF_BURST), 4), S, &expect, &mut values);
        assert_eq!(first.data.map(|h| h.time), Some(100));
        assert_eq!((c.packets, c.first), (1, Some(100)));
        assert!(c.clean(), "{c:?}");
    }

    /// A stream of no channel has no sample time, and channel 1 alone is
    /// no data port's: no `Shape` holds either (`StreamChannels`), so every
    /// shape has a packet size.
    #[test]
    fn every_shape_is_a_stream() {
        for format in [Format::Sc12, Format::Sc16] {
            for channels in [StreamChannels::Ch0, StreamChannels::Both] {
                let s = Shape::new(format, channels);
                assert!(s.spp() > 0 && s.bytes_per_time() > 0);
                assert_eq!(s.channels().wire().count(), s.count());
            }
        }
    }
}
