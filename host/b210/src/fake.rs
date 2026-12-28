// SPDX-License-Identifier: GPL-3.0-or-later

//! A fake board for tests: the FX3's four bulk endpoints and vendor
//! requests ([`Transport`], [`Pipe`]) in front of a model of the FPGA as
//! docs/PROTOCOL.md describes it, so that the whole host side (`Ctrl`,
//! `board`, `stream`) runs without hardware.
//!
//! The fake is an oracle, so it takes nothing it checks from the code it
//! checks: the register map and its bits are its own ([`map`], written
//! from PROTOCOL.md section 6 and compared with fpga/rtl/regs.v by a test
//! below), and so are the pattern (section 6), the sample packing (section
//! 3) and the AD9361's answers (`Model::ad_value`, from the AD9361 register
//! map). From the crate it takes the transport traits it implements and
//! the header codec (`proto::Header`), which tests/protocol_tables.rs
//! holds to PROTOCOL.md and the RTL.
//!
//! What it models:
//! - EP4/EP8: a command packet runs when its OUT transfer is submitted; its
//!   result packet (S(L) bytes, the command's length and sequence) waits
//!   for an EP8 transfer. Operations: WRITE and READ of the registers
//!   below, SPI to the AD9361 (a register file with the status registers
//!   the driver polls), WAIT, POLL (repeats the last READ or SPI).
//! - registers: id, version, status (all ready), sample_rate (whole kS/s
//!   of the rate the AD9361's registers set, `Model::ad_rx_ksps`), time, rx_ctrl
//!   (start, stop, config bits; read bit 0 = a stream runs), rx_count,
//!   rx_spp, radio (RESETB low resets the AD9361's registers), bands, the
//!   event counters, rx_source, scratch.
//! - EP6: while a stream runs, every rx transfer waited for gets the next
//!   packet (spp sample times of the source: the pattern f(t), the loopback
//!   the tx samples played at each tick (0 where none), else zeros;
//!   START_OF_BURST and sequence 0 on the first; HAS_TIME on every one);
//!   every command executed meanwhile adds one more packet (time passes);
//!   with no stream, each command moves the time on by 1000 ticks.
//!   A stop sends a header-only END_OF_BURST after what was made
//!   (START_OF_BURST too when nothing was made), as section 3.2 says; a
//!   start while a stream runs is ignored.
//!   A header-only packet's time is the end of the last sample sent (the
//!   previous stream's when this one sent none: rx_framer.v, PROTOCOL.md
//!   3.2). The ring holds `Faults::ring` packets: a full ring takes no
//!   more (an overflow), and a stopped stream stays running until its
//!   END_OF_BURST fits.
//! - the sample path (b210.v `x_rst`): RESETB written 0 stops the stream
//!   and holds the path in reset, and it stays held, after RESETB is high
//!   again, until that stream has closed (its END_OF_BURST written to the
//!   ring). While held, sample_rate reads 0 and status bit 3 is low; after
//!   it, sample_rate reads 0 for `Faults::zero_rate_reads` reads (a window
//!   the restart falls into).
//! - EP2: tx packets are decoded and their headers kept, and played as
//!   sample_domain.v plays them (PROTOCOL.md 5): a START_OF_BURST whose
//!   time has passed is LATE (the burst discarded to its END_OF_BURST); a
//!   packet that comes after its first sample's tick is a gap (UNDERFLOW,
//!   once per gap; the burst plays on, shifted, and gets no BURST_ACK); a
//!   burst's END_OF_BURST counts one BURST_ACK when the time passes its
//!   last sample, unless the sample path was reset (RESETB low) before: a
//!   reset ends the burst at once with no ack. A START_OF_BURST during a
//!   burst ends the old one with no ack.
//! - Time does not pass while the host waits: a transfer that has nothing
//!   to complete with returns "no completion" at once, so a timeout costs
//!   no wall time.
//!
//! Faults ([`Faults`]): the link's speed and packet size, an RF PLL that
//! does not lock for chosen tunes, an AD9361 calibration or lock that never
//! completes, a result never sent, an rx transfer that fails, an rx header
//! that does not decode, a tx transfer that fails, a START ignored.

use crate::proto::{self, Channels, Flags, Format, Header, Kind, Length};
use crate::usb::{Link, Pipe, Transport};
use nusb::transfer::{Buffer, Completion, TransferError};
use nusb::Speed;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Duration;

/// The FPGA's registers as docs/PROTOCOL.md section 6 lists them (the
/// fake's own reading, compared with fpga/rtl/regs.v below).
pub mod map {
    pub const ID: u16 = 0x000;
    /// "B210" in ASCII, high byte first.
    pub const ID_VALUE: u32 = 0x4232_3130;
    pub const VERSION: u16 = 0x001;
    pub const BUILD: u16 = 0x002;
    pub const SCRATCH: u16 = 0x003;
    pub const STATUS: u16 = 0x004;
    /// Clocks locked, sample clock running, delays calibrated, sample path
    /// out of reset: bits 0 .. 3.
    pub const STATUS_READY: u32 = 0b1111;
    pub const SAMPLE_RATE: u16 = 0x005;
    pub const TIME_LO: u16 = 0x010;
    pub const TIME_HI: u16 = 0x011;
    pub const RX_CTRL: u16 = 0x020;
    /// rx_ctrl's write strobes, and the bits read back as written (9:3).
    pub const START: u32 = 1 << 0;
    pub const STOP: u32 = 1 << 1;
    pub const CONFIG_BITS: u32 = 0x3F8;
    pub const RX_COUNT: u16 = 0x021;
    pub const RX_SPP: u16 = 0x024;
    /// A write above saturates to it.
    pub const RX_SPP_MAX: u32 = 8191;
    pub const RADIO: u16 = 0x030;
    pub const RESETB: u32 = 1 << 0;
    pub const TWO_R2T: u32 = 1 << 1;
    pub const BANDS: u16 = 0x031;
    /// The event counters of codes 1 .. 6, then rx_cdc_lost.
    pub const EVENTS: u16 = 0x080;
    pub const RX_CDC_LOST: u16 = 0x086;
    pub const RX_SOURCE: u16 = 0x0F0;
    pub const PATTERN: u32 = 1;
    pub const LOOPBACK: u32 = 2;

    /// rx_ctrl's format (7:4) and channels (9:8).
    pub fn rx_config(data: u32) -> (u8, u8) {
        ((data >> 4 & 0xF) as u8, (data >> 8 & 0x3) as u8)
    }

    /// Every register the fake models: (address, readable, writable).
    pub const ALL: [(u16, bool, bool); 19] = [
        (ID, true, false), (VERSION, true, false), (BUILD, true, false), (SCRATCH, true, true), (STATUS, true, false),
        (SAMPLE_RATE, true, false), (TIME_LO, true, false), (TIME_HI, true, false), (RX_CTRL, true, true),
        (RX_COUNT, true, true), (RX_SPP, true, true), (RADIO, true, true), (BANDS, true, true),
        (EVENTS, true, false), (EVENTS + 1, true, false), (EVENTS + 2, true, false), (EVENTS + 5, true, false),
        (RX_CDC_LOST, true, false), (RX_SOURCE, true, true),
    ];

    /// The pattern value k (I0, Q0, I1, Q1) of sample time t (section 6:
    /// I0 = t, Q0 = ~t, I1 = 7 t, Q1 = 13 t + 5, each modulo 2^12, as
    /// 12-bit codes).
    pub fn pattern(t: u64, k: usize) -> i16 {
        let v = [t, !t, 7 * t, 13 * t + 5][k] & 0xFFF;
        if v >= 0x800 { v as i16 - 0x1000 } else { v as i16 }
    }
}

/// The AD9361 registers the driver polls or reads for a result, as the
/// AD9361 register map defines them; the values the fake answers.
mod ad {
    /// Product id (bits 7:3 = 0x08) and revision: the board's chip reads
    /// 0x0A.
    pub(crate) const PRODUCT_ID: u16 = 0x037;
    pub(crate) const PRODUCT_ID_VALUE: u8 = 0x0A;
    /// ENSM config 1: to alert [0], force alert [2], force tx on [5].
    pub(crate) const ENSM_CONFIG: u16 = 0x014;
    /// ENSM state [3:0]: 0x0 sleep, 0x5 alert, 0xA FDD.
    pub(crate) const ENSM_STATE: u16 = 0x017;
    /// Calibration control: each bit starts a calibration and clears
    /// itself when it is done.
    pub(crate) const CAL_CTRL: u16 = 0x016;
    /// BBPLL lock [7].
    pub(crate) const BBPLL: u16 = 0x05E;
    /// rx / tx synthesizer charge pump calibration done [7].
    pub(crate) const RX_CP: u16 = 0x244;
    pub(crate) const TX_CP: u16 = 0x284;
    /// rx / tx synthesizer lock [1].
    pub(crate) const RX_LOCK: u16 = 0x247;
    pub(crate) const TX_LOCK: u16 = 0x287;
    /// TX quadrature calibration status, TX1 / TX2: LO leakage [1] and
    /// sideband [0] converged.
    pub(crate) const TX1_QUAD: u16 = 0x0A7;
    pub(crate) const TX2_QUAD: u16 = 0x0A8;
    /// The last register a tune writes, rx and tx (the VCO cal start).
    pub(crate) const RX_TUNED: u16 = 0x231;
    pub(crate) const TX_TUNED: u16 = 0x271;
}

/// The fault plan; every count is 1-based, from the model's creation.
pub struct Faults {
    pub speed: Option<Speed>,
    pub max_packet: usize,
    /// Whether the RF synthesizer programmed by tune n (n = 1, 2, ...: each
    /// write of 0x231 or 0x271, the last synthesizer register a tune
    /// writes) locks.
    pub locks: Box<dyn FnMut(usize) -> bool + Send>,
    /// Command packets that run but whose result is never sent.
    pub drop_results: Vec<usize>,
    /// rx transfers that complete with `TransferError::Fault`.
    pub rx_errors: Vec<usize>,
    /// rx packets made with header version 2.
    pub bad_headers: Vec<usize>,
    /// rx packets whose transfer is cut short: half its bytes (a multiple
    /// of 4) arrive, the rest is lost.
    pub truncated: Vec<usize>,
    /// tx transfers that complete with `TransferError::Fault`.
    pub tx_errors: Vec<usize>,
    /// rx_ctrl ignores every start.
    pub ignore_start: bool,
    /// rx_ctrl refuses every start, as rx_framer refuses an invalid
    /// configuration (no stream, rx_ctrl bit 2 set): an image whose rules
    /// are not the ones the host checks against.
    pub refuse_start: bool,
    /// What the image reads at id (0x000) and version (0x001).
    pub id: u32,
    pub version: u32,
    /// rx packets the ring holds (the FX3's buffers included).
    pub ring: usize,
    /// The command that writes START makes no packet itself: the next
    /// command finds the stream still before its first packet (rx_framer's
    /// START state), so a STOP then closes it with the header-only
    /// START_OF_BURST + END_OF_BURST.
    pub first_packet_late: bool,
    /// sample_rate reads that give 0 after each sample-path reset.
    pub zero_rate_reads: usize,
    /// (n, ticks): tx packet n (1-based, packets played) comes `ticks`
    /// after its first sample's tick: the ring ran dry, a gap.
    pub tx_late: Vec<(usize, u64)>,
    /// (tick, ticks): the first rx packet at or after `tick` is preceded by
    /// `ticks` sample times dropped (its OVERFLOW flag set).
    pub rx_gaps: Vec<(u64, u64)>,
    /// AD9361 status registers whose condition never comes: a calibration
    /// that does not finish (0x016 keeps its bits), a BBPLL that does not
    /// lock (0x05E), a charge pump calibration that does not finish (0x244,
    /// 0x284).
    pub stuck: Vec<u16>,
    /// Chip resets n (1-based: each RESETB low, `Model::resets`) after
    /// which the TX quadrature calibration does not converge (0x0A7 and
    /// 0x0A8 read 0) until the next: the board's occasional miss, which
    /// the next fresh bring-up does not repeat.
    pub quad_missed: Vec<usize>,
}

impl Default for Faults {
    fn default() -> Self {
        Faults {
            speed: Some(Speed::Super),
            max_packet: 1024,
            locks: Box::new(|_| true),
            drop_results: Vec::new(),
            rx_errors: Vec::new(),
            bad_headers: Vec::new(),
            truncated: Vec::new(),
            tx_errors: Vec::new(),
            ignore_start: false,
            refuse_start: false,
            id: map::ID_VALUE,
            version: (crate::regs::PROTOCOL_VERSION as u32) << 16 | 9,
            stuck: Vec::new(),
            quad_missed: Vec::new(),
            ring: usize::MAX,
            first_packet_late: false,
            zero_rate_reads: 0,
            tx_late: Vec::new(),
            rx_gaps: Vec::new(),
        }
    }
}

/// A running rx stream, as latched at its start.
struct Stream {
    format: Format,
    channels: Channels,
    spp: usize,
    sequence: u16,
    /// No packet made yet.
    first: bool,
    /// Stopped, its END_OF_BURST waiting for room in the ring.
    closing: bool,
}

/// The FPGA (and the AD9361's registers) behind the fake endpoints.
pub struct Model {
    pub faults: Faults,
    /// Every register WRITE executed, in order.
    pub writes: Vec<(u16, u32)>,
    /// Every command packet executed, its operations.
    pub commands: Vec<Vec<proto::Op>>,
    /// Every tx packet's header, in order.
    pub tx: Vec<Header>,
    /// Every 24-bit frame the SPI operation shifted to the ADF4001
    /// (device 1), in order.
    pub adf4001: Vec<u32>,
    /// RF synthesizer tunes so far (`Faults::locks`).
    pub tunes: usize,
    /// Chip resets so far: writes of RADIO with RESETB low
    /// (`Faults::quad_missed`).
    pub resets: usize,
    /// rx packets made, and rx transfers completed (for the faults).
    pub rx_made: usize,
    pub rx_transfers: usize,
    pub tx_transfers: usize,
    /// Vendor requests received, and the firmware's state they lead to
    /// (FPGA_CONFIG: 1 ready, FPGA_START: 2 configuring, FPGA_DATA: 4
    /// running).
    pub vendor: Vec<u8>,
    fx3_state: u8,
    pub radio: u32,
    pub bands: u32,
    pub rx_source: u32,
    rx_cfg: u32,
    /// rx_ctrl bit 2: the last start was refused (rx_framer `refused`).
    rx_refused: bool,
    rx_spp: u32,
    rx_count: u32,
    scratch: u32,
    counters: [u32; 7],
    /// The tx burst being received: where its next sample plays, and
    /// whether it had a gap (sample_domain.v `gapped`).
    tx_open: Option<(u64, bool)>,
    /// A LATE burst being discarded up to its END_OF_BURST.
    tx_discard: bool,
    /// The bursts closed without a gap, by the tick after their last
    /// sample: each a BURST_ACK once the time is there.
    tx_acks: Vec<u64>,
    /// tx packets played, and the values played at each tick (I0 Q0 I1 Q1).
    tx_played: usize,
    played: std::collections::HashMap<u64, [i16; 4]>,
    time: u64,
    /// The time just after the last sample sent (0 after configuration).
    t_end: u64,
    /// The sample path held in reset (b210.v x_rst).
    x_rst: bool,
    /// sample_rate reads still to give 0 after the last sample-path reset.
    zero_reads: usize,
    stream: Option<Stream>,
    /// rx packets made and not yet read (the ring and the FX3's buffers).
    rx_out: VecDeque<Vec<u8>>,
    /// result packets not yet read.
    rsp_out: VecDeque<Vec<u8>>,
    ad: [u8; 1024],
    /// Per synthesizer (rx, tx): the last programming did not lock.
    unlocked: [bool; 2],
    /// What POLL repeats: the last READ (register) or SPI (AD9361 register).
    last_read: Option<Source>,
}

/// The AD9361's registers out of reset as far as the driver reads one
/// before writing it: 0x0A3's bits 7:6 (the tx quadrature NCO) are 01, the
/// value the driver's traces start from (tests/ad9361_golden.rs).
const AD_RESET: [u8; 1024] = {
    let mut r = [0; 1024];
    r[0x0A3] = 0x4A;
    r
};

#[derive(Clone, Copy)]
enum Source {
    Reg(u16),
    Ad(u16),
}

/// The fake's handle for a test: the model, shared with the endpoints.
pub type Handle = Arc<Mutex<Model>>;

impl Model {
    pub fn new(faults: Faults) -> Model {
        Model {
            faults,
            writes: Vec::new(),
            commands: Vec::new(),
            tx: Vec::new(),
            adf4001: Vec::new(),
            tunes: 0,
            resets: 0,
            rx_made: 0,
            rx_transfers: 0,
            tx_transfers: 0,
            vendor: Vec::new(),
            fx3_state: 4,
            radio: 0,
            bands: 0,
            rx_source: 0,
            rx_cfg: 0,
            rx_refused: false,
            rx_spp: 0,
            rx_count: 0,
            scratch: 0,
            counters: [0; 7],
            tx_open: None,
            tx_discard: false,
            tx_acks: Vec::new(),
            tx_played: 0,
            played: std::collections::HashMap::new(),
            time: 1_000,
            t_end: 0,
            x_rst: false,
            zero_reads: 0,
            stream: None,
            rx_out: VecDeque::new(),
            rsp_out: VecDeque::new(),
            ad: AD_RESET,
            unlocked: [false; 2],
            last_read: None,
        }
    }

    /// An AD9361 register as the chip holds it.
    pub fn ad(&self, reg: u16) -> u8 {
        self.ad[reg as usize]
    }

    /// The sample path is held in reset.
    pub fn sample_path_reset(&self) -> bool {
        self.x_rst
    }

    /// A stream runs.
    pub fn running(&self) -> bool {
        self.stream.is_some()
    }

    /// rx packets made and not read.
    pub fn rx_waiting(&self) -> usize {
        self.rx_out.len()
    }

    /// The STOP writes to rx_ctrl since write number `from`.
    pub fn stops_since(&self, from: usize) -> usize {
        self.writes[from..].iter().filter(|&&(a, d)| a == map::RX_CTRL && d & map::STOP != 0).count()
    }

    /// The START writes to rx_ctrl.
    pub fn starts(&self) -> usize {
        self.writes.iter().filter(|&&(a, d)| a == map::RX_CTRL && d & map::START != 0).count()
    }

    /// Leave a stream running, as a process killed mid-stream does: started,
    /// `made` packets made and not read.
    pub fn leave_running(&mut self, made: usize) {
        // sc12 (2), both channels (3)
        self.write(map::RX_CTRL, map::START | 2 << 4 | 3 << 8);
        for _ in 0..made {
            self.produce();
        }
    }

    // -- registers ----------------------------------------------------------------

    fn read(&mut self, addr: u16) -> u32 {
        match addr {
            map::ID => self.faults.id,
            map::VERSION => self.faults.version,
            map::BUILD => 0x744_100E,
            map::SCRATCH => self.scratch,
            map::STATUS => map::STATUS_READY & if self.x_rst { !0b1000 } else { !0 },
            map::SAMPLE_RATE if self.x_rst => 0,
            map::SAMPLE_RATE if self.zero_reads > 0 => {
                self.zero_reads -= 1;
                0
            }
            map::SAMPLE_RATE => self.ad_rx_ksps().unwrap_or(30_720),
            map::TIME_LO => self.time as u32,
            map::TIME_HI => (self.time >> 32) as u32,
            map::RX_CTRL => self.rx_cfg | (self.rx_refused as u32) << 2 | self.running() as u32,
            map::RX_COUNT => self.rx_count,
            map::RX_SPP => self.rx_spp,
            map::RADIO => self.radio,
            map::BANDS => self.bands,
            map::RX_SOURCE => self.rx_source,
            a if (map::EVENTS..=map::RX_CDC_LOST).contains(&a) => {
                self.played();
                self.counters[(a - map::EVENTS) as usize]
            }
            _ => 0,
        }
    }

    fn write(&mut self, addr: u16, data: u32) {
        self.writes.push((addr, data));
        match addr {
            map::SCRATCH => self.scratch = data,
            map::RX_CTRL => {
                self.rx_cfg = data & map::CONFIG_BITS;
                if data & map::STOP != 0 {
                    self.stop();
                }
                if data & map::START != 0 && self.stream.is_none() && !self.faults.ignore_start {
                    let (format, channels) = map::rx_config(data);
                    let format = Format::from_code(format);
                    let channels = Channels::new(channels).filter(|c| !c.is_empty());
                    // rx_framer.v cfg_ok: sc16 with both channels needs 2R2T
                    let rate = format == Some(Format::Sc16) && channels == Some(Channels::BOTH) && self.radio & map::TWO_R2T == 0;
                    self.rx_refused = format.is_none() || channels.is_none() || rate || self.faults.refuse_start;
                    if let (Some(format), Some(channels), false) = (format, channels, self.rx_refused) {
                        // rx_framer.v: whole sample times of the channels in a payload (it takes
                        // channel 1 alone too, which no host stream asks for)
                        let full = proto::PAYLOAD / format.bytes_per_time(channels.count());
                        let spp = (self.rx_spp as usize).clamp(16, full);
                        self.stream = Some(Stream { format, channels, spp, sequence: 0, first: true, closing: false });
                    }
                }
            }
            map::RX_COUNT => self.rx_count = data,
            map::RX_SPP => self.rx_spp = data.min(map::RX_SPP_MAX),
            map::RADIO => {
                if data & map::RESETB == 0 {
                    // RESETB held: the chip's registers to their reset values,
                    // the sample path lost: the stream told to stop
                    self.ad = AD_RESET;
                    self.resets += 1;
                    self.unlocked = [false; 2];
                    self.x_rst = true;
                    // sample_domain srst: what has played is counted, the
                    // burst still playing ends with no ack
                    self.played();
                    self.tx_acks.clear();
                    self.tx_open = None;
                    self.tx_discard = false;
                    self.stop();
                }
                self.radio = data;
                self.release();
            }
            map::BANDS => self.bands = data,
            map::RX_SOURCE => self.rx_source = data & 3,
            _ => {}
        }
    }

    /// rx_ctrl stop: the stream ends after what it has made, with a
    /// header-only END_OF_BURST (START_OF_BURST too if nothing was made).
    fn stop(&mut self) {
        if let Some(s) = self.stream.as_mut() {
            s.closing = true;
        }
        self.close();
    }

    /// A stopped stream's END_OF_BURST, header only, once the ring has
    /// room; its time is `t_end`.
    fn close(&mut self) {
        if !self.stream.as_ref().is_some_and(|s| s.closing) || self.rx_out.len() >= self.faults.ring {
            return;
        }
        let s = self.stream.take().expect("checked");
        let mut flags = Flags::HAS_TIME | Flags::END_OF_BURST;
        if s.first {
            flags |= Flags::START_OF_BURST;
        }
        let h = Header { length: Length::MIN, kind: Kind::Rx, format: Some(s.format), channels: s.channels, sequence: s.sequence, flags, time: self.t_end };
        self.rx_out.push_back(h.encode().to_vec());
        self.release();
    }

    /// The sample path leaves reset once RESETB is high and no stream it
    /// ended is still open; then the rate reads 0 for a few windows.
    fn release(&mut self) {
        if self.x_rst && self.radio & map::RESETB != 0 && self.stream.is_none() {
            self.x_rst = false;
            self.zero_reads = self.faults.zero_rate_reads;
        }
    }

    /// A stream runs and makes packets (not one waiting to close).
    fn producing(&self) -> bool {
        self.stream.as_ref().is_some_and(|s| !s.closing)
    }

    /// One packet of the running stream into the ring, if it has room
    /// (else the packet is lost, as an overflow).
    fn produce(&mut self) {
        if self.producing() && self.rx_out.len() < self.faults.ring {
            let p = self.make_packet();
            self.rx_out.push_back(p);
        }
    }

    /// The next rx packet of the running stream.
    fn make_packet(&mut self) -> Vec<u8> {
        self.rx_made += 1;
        let pattern = self.rx_source == map::PATTERN;
        let loopback = self.rx_source == map::LOOPBACK;
        // an injected rx gap: sample times dropped before this packet
        let dropped = self.faults.rx_gaps.iter().position(|(at, _)| *at <= self.time).map(|k| self.faults.rx_gaps.remove(k).1);
        self.time += dropped.unwrap_or(0);
        let time = self.time;
        let played = &self.played;
        let s = self.stream.as_mut().expect("a stream runs");
        let nv = 2 * s.channels.count();
        // the loopback's value k is its channel's slot of the played four
        let slots: Vec<usize> = [0, 1].into_iter().filter(|c| s.channels.contains(*c)).flat_map(|ch| [2 * ch, 2 * ch + 1]).collect();
        let slots = &slots;
        let values: Vec<i16> = (0..s.spp as u64)
            .flat_map(|i| (0..nv).map(move |k| {
                if pattern { map::pattern(time + i, k) }
                else if loopback { played.get(&(time + i)).map_or(0, |v| v[slots[k]]) }
                else { 0 }
            }))
            .collect();
        let mut flags = Flags::HAS_TIME;
        if dropped.is_some() {
            flags |= Flags::OVERFLOW;
        }
        if s.first {
            flags |= Flags::START_OF_BURST;
        }
        let body = pack(s.format, &values);
        let length = Length::new(proto::HEADER + body.len()).expect("spp is clamped to one buffer");
        let h = Header { length, kind: Kind::Rx, format: Some(s.format), channels: s.channels, sequence: s.sequence, flags, time };
        let mut out = h.encode().to_vec();
        out.extend_from_slice(&body);
        out.resize(s_of_l(out.len(), proto::DATA_BUFFER), 0);
        if self.faults.bad_headers.contains(&self.rx_made) {
            out[3] = 0x20 | (out[3] & 0x0F); // version 2
        }
        if self.faults.truncated.contains(&self.rx_made) {
            out.truncate(out.len() / 8 * 4);
        }
        s.first = false;
        s.sequence = s.sequence.wrapping_add(1);
        self.time += s.spp as u64;
        self.t_end = self.time;
        out
    }

    // -- the AD9361 -------------------------------------------------------------------

    /// One SPI frame (bit 23 write, bits 17:8 the register, 7:0 the
    /// data); the byte read back.
    fn spi(&mut self, word: u32) -> u8 {
        let reg = (word >> 8 & 0x3FF) as u16;
        if word & 0x80_0000 != 0 {
            self.ad[reg as usize] = word as u8;
            if reg == ad::RX_TUNED || reg == ad::TX_TUNED {
                self.tunes += 1;
                let n = self.tunes;
                self.unlocked[(reg == ad::TX_TUNED) as usize] = !(self.faults.locks)(n);
            }
        }
        self.ad_value(reg)
    }

    /// The rx sample rate the AD9361's registers set, as the FPGA's 1 ms
    /// window counts its strobes: whole kS/s, rounded down. From the AD9361
    /// register map: the BBPLL runs at 40 MHz x (0x044 + 0x041:0x043 /
    /// 2088960) (the reference scaler 0x045 at 1), the ADC at that over
    /// 2^(0x00A bits 2:0), the rx rate at that over the decimation of 0x003
    /// (bits 5:4: 1, 2 (HB3), 3 (DEC3); bit 3 HB2 and bit 2 HB1: 2 each;
    /// bits 1:0 the FIR: 1, 1, 2, 4). None: no BBPLL programmed (a test
    /// streaming without a radio), when the register reads 30 720.
    fn ad_rx_ksps(&self) -> Option<u32> {
        let r = |a: usize| self.ad[a] as u128;
        let (nint, nfrac) = (r(0x044), r(0x041) << 16 | r(0x042) << 8 | r(0x043));
        let k = r(0x00A) & 0x7;
        if nint == 0 || r(0x045) != 0 || k == 0 {
            return None;
        }
        let f = r(0x003);
        let d = [1, 2, 3, 1][(f >> 4 & 3) as usize] * if f & 8 != 0 { 2 } else { 1 } * if f & 4 != 0 { 2 } else { 1 }
            * [1, 1, 2, 4][(f & 3) as usize];
        Some((40_000_000 * (nint * 2_088_960 + nfrac) / (2_088_960 << k) / d / 1000) as u32)
    }

    /// What the chip answers for `reg`: its status registers as the
    /// register map defines them (done, locked, the state the ENSM was
    /// sent to) unless a fault holds them, every other register the last
    /// value written.
    fn ad_value(&self, reg: u16) -> u8 {
        let stuck = self.faults.stuck.contains(&reg);
        let written = self.ad[reg as usize];
        match reg {
            ad::PRODUCT_ID => ad::PRODUCT_ID_VALUE,
            ad::ENSM_STATE => {
                let c = self.ad[ad::ENSM_CONFIG as usize];
                if c & 0x20 != 0 { 0x0A } else if c & 0x05 != 0 { 0x05 } else { 0x00 }
            }
            // a calibration's bit clears when it is done
            ad::CAL_CTRL => if stuck { written } else { 0 },
            ad::BBPLL | ad::RX_CP | ad::TX_CP => if stuck { 0 } else { 0x80 },
            ad::TX1_QUAD | ad::TX2_QUAD => if stuck || self.faults.quad_missed.contains(&self.resets) { 0 } else { 0x03 },
            ad::RX_LOCK | ad::TX_LOCK => {
                if stuck || self.unlocked[(reg == ad::TX_LOCK) as usize] { 0 } else { 0x02 }
            }
            _ => written,
        }
    }

    // -- commands ---------------------------------------------------------------------

    /// Run one command packet (an EP4 transfer's bytes); its result waits
    /// on EP8 unless the fault plan drops it.
    fn command(&mut self, bytes: &[u8]) {
        let Ok(h) = Header::decode(bytes) else { return };
        if h.kind != Kind::Command {
            return;
        }
        let body = &bytes[proto::HEADER..h.length.get()];
        let mut ops = Vec::new();
        let mut results = Vec::new();
        for w in body.as_chunks::<8>().0 {
            let a = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
            let data = u32::from_le_bytes([w[4], w[5], w[6], w[7]]);
            let (opcode, arg, addr) = ((a >> 24) as u8, (a >> 16 & 0xFF) as u8, a as u16);
            // the record of what came: the crate's decoder, which refuses
            // what the host cannot write (an unmapped register, a frame
            // above 24 bits); the fake executes the raw fields itself
            let op = proto::Op::decode(w);
            let (status, value) = match opcode {
                1 => {
                    self.write(addr, data);
                    (0, 0)
                }
                2 => {
                    self.last_read = Some(Source::Reg(addr));
                    (0, self.read(addr))
                }
                3 if arg == 0 => {
                    self.last_read = Some(Source::Ad((data >> 8 & 0x3FF) as u16));
                    (0, self.spi(data) as u32)
                }
                // the ADF4001 has no output: 0 read (PROTOCOL.md 4)
                3 if arg == 1 => {
                    self.adf4001.push(data & 0xFF_FFFF);
                    (0, 0)
                }
                4 => (0, 0),
                5 => {
                    let v = match self.last_read {
                        Some(Source::Reg(a)) => self.read(a),
                        Some(Source::Ad(r)) => self.ad_value(r) as u32,
                        None => self.read(0),
                    } & 0xFFFF;
                    let (mask, value) = (data >> 16, data & 0xFFFF);
                    (if v & mask == value { 0 } else { 1 }, v)
                }
                _ => (3, 0),
            };
            ops.push(op.unwrap_or_else(|| panic!("the host sent an operation it cannot write: {w:02x?}")));
            results.push(((opcode as u32) << 24 | status << 16 | addr as u32, value));
        }
        let started_here = ops.iter().any(|op| matches!(op, proto::Op::Write { addr, data } if addr.addr() == map::RX_CTRL && data & map::START != 0));
        self.commands.push(ops);
        // time passes: idle, 1000 ticks (33 us at 30.72 MS/s, a command's
        // round trip); a running stream makes a packet instead, so that its
        // packets' times stay contiguous
        if !self.producing() {
            self.time += 1000;
        }
        if !(started_here && self.faults.first_packet_late) {
            self.produce();
        }
        if self.faults.drop_results.contains(&self.commands.len()) {
            return;
        }
        let r = Header { length: h.length, kind: Kind::Result, format: None, channels: Channels::NONE, sequence: h.sequence, flags: Flags::empty(), time: 0 };
        let mut p = r.encode().to_vec();
        for (a, d) in results {
            p.extend_from_slice(&a.to_le_bytes());
            p.extend_from_slice(&d.to_le_bytes());
        }
        p.resize(s_of_l(h.length.get(), proto::CONTROL_BUFFER), 0);
        self.rsp_out.push_back(p);
    }

    /// One tx transfer's bytes: the packet's header kept.
    fn tx_transfer(&mut self, bytes: &[u8]) {
        if let Ok(h) = Header::decode(bytes) {
            self.tx.push(h);
            self.play(&h, &bytes[proto::HEADER.min(bytes.len())..]);
        }
    }

    /// One tx packet into the sample domain (the module comment, EP2).
    fn play(&mut self, h: &Header, body: &[u8]) {
        const UNDERFLOW: usize = 1;
        const LATE: usize = 2;
        let times = h.format.map_or(0, |f| (h.length.get() - proto::HEADER) / f.bytes_per_time(h.channels.count()).max(1)) as u64;
        let (sob, eob) = (h.flags.contains(Flags::START_OF_BURST), h.flags.contains(Flags::END_OF_BURST));
        if sob {
            self.tx_open = None; // an open burst ends, no ack
            self.tx_discard = false;
            if h.time < self.time {
                self.counters[LATE] += 1;
                self.tx_discard = !eob;
                return;
            }
            self.tx_open = Some((h.time, false));
        } else if self.tx_discard {
            self.tx_discard = !eob;
            return;
        }
        let Some((next, gapped)) = self.tx_open else { return };
        self.tx_played += 1;
        let late = self.faults.tx_late.iter().find(|(k, _)| *k == self.tx_played).map(|(_, t)| *t);
        // its first sample's tick passed before it came: a gap
        let gap = !sob && times > 0 && (next < self.time || late.is_some());
        if gap {
            self.counters[UNDERFLOW] += 1; // once per gap: each late packet follows one
        }
        let first = if gap { self.time.max(next + late.unwrap_or(0)) } else { next };
        if let Some(f) = h.format {
            let count = h.channels.count();
            let values = unpack(f, &body[..(times as usize * f.bytes_per_time(count)).min(body.len())]);
            for (i, frame) in values.chunks(2 * count).enumerate() {
                let mut v = [0i16; 4];
                for (j, ch) in [0, 1].into_iter().filter(|c| h.channels.contains(*c)).enumerate() {
                    v[2 * ch] = frame[2 * j];
                    v[2 * ch + 1] = frame[2 * j + 1];
                }
                self.played.insert(first + i as u64, v);
            }
        }
        let next = first + times;
        self.tx_open = Some((next, gapped || gap));
        if eob {
            self.tx_open = None;
            if !(gapped || gap) && (times > 0 || !sob) {
                self.tx_acks.push(next);
            }
        }
    }

    /// The event counters as a read would give them now.
    pub fn counters_now(&mut self) -> [u32; 7] {
        self.played();
        self.counters
    }

    /// The bursts whose last sample the time has passed: acknowledged.
    fn played(&mut self) {
        const BURST_ACK: usize = 4;
        let time = self.time;
        let before = self.tx_acks.len();
        self.tx_acks.retain(|end| *end > time);
        self.counters[BURST_ACK] += (before - self.tx_acks.len()) as u32;
    }
}

/// S(L), the bytes a packet of L bytes takes on an endpoint of buffer B
/// (PROTOCOL.md section 1): B if L = B, else L rounded up to 4 bytes, 4
/// more when that is a multiple of 1024.
fn s_of_l(l: usize, b: usize) -> usize {
    if l == b {
        return b;
    }
    let w = l.div_ceil(4) * 4;
    if w.is_multiple_of(1024) { w + 4 } else { w }
}

/// `pack`'s inverse: the codes of whole sample times in `format`.
fn unpack(format: Format, bytes: &[u8]) -> Vec<i16> {
    let code = |v: u32| ((v << 20) as i32 >> 20) as i16;
    match format {
        Format::Sc16 => bytes.as_chunks::<2>().0.iter().map(|b| i16::from_le_bytes(*b) >> 4).collect(),
        Format::Sc12 => bytes.as_chunks::<3>().0.iter()
            .flat_map(|b| { let w = b[0] as u32 | (b[1] as u32) << 8 | (b[2] as u32) << 16; [code(w & 0xFFF), code(w >> 12)] })
            .collect(),
    }
}

/// Values of whole sample times in `format` (PROTOCOL.md section 3): sc16
/// each code << 4 as a little-endian word; sc12 each pair of 12-bit codes
/// in three bytes, the first in the low 12 bits.
fn pack(format: Format, values: &[i16]) -> Vec<u8> {
    match format {
        Format::Sc16 => values.iter().flat_map(|&v| (v << 4).to_le_bytes()).collect(),
        Format::Sc12 => values
            .chunks(2)
            .flat_map(|p| {
                let (a, b) = (p[0] as u32 & 0xFFF, p[1] as u32 & 0xFFF);
                let w = a | b << 12;
                [w as u8, (w >> 8) as u8, (w >> 16) as u8]
            })
            .collect(),
    }
}

/// The model, also after a test's failed assertion poisoned its lock: the
/// board's drop (STOP, mute) still runs, and the test reports its own
/// failure instead of a panic inside a drop.
pub fn lock(model: &Handle) -> MutexGuard<'_, Model> {
    model.lock().unwrap_or_else(|e| e.into_inner())
}

/// Which endpoint a [`FakePipe`] is.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Ep {
    Cmd,
    Rsp,
    Rx,
    Tx,
}

/// A transfer queued on a fake endpoint: an OUT one with its outcome
/// decided when it was submitted.
struct Queued {
    buf: Buffer,
    out: Option<Result<(), TransferError>>,
    cancelled: bool,
}

/// One fake bulk endpoint.
pub struct FakePipe {
    ep: Ep,
    model: Handle,
    queue: VecDeque<Queued>,
}

impl FakePipe {
    fn model(&self) -> MutexGuard<'_, Model> {
        lock(&self.model)
    }
}

impl Pipe for FakePipe {
    fn allocate(&mut self, len: usize) -> Buffer {
        Buffer::new(len)
    }

    fn submit(&mut self, buf: Buffer) {
        let out = match self.ep {
            Ep::Cmd => {
                self.model().command(&buf);
                Some(Ok(()))
            }
            Ep::Tx => {
                let mut m = self.model();
                m.tx_transfers += 1;
                if m.faults.tx_errors.contains(&m.tx_transfers) {
                    Some(Err(TransferError::Fault))
                } else {
                    m.tx_transfer(&buf);
                    Some(Ok(()))
                }
            }
            Ep::Rsp | Ep::Rx => None,
        };
        self.queue.push_back(Queued { buf, out, cancelled: false });
    }

    fn wait_next_complete(&mut self, _timeout: Duration) -> Option<Completion> {
        assert!(!self.queue.is_empty(), "wait_next_complete on {:?} with nothing pending (nusb panics)", self.ep);
        let q = self.queue.pop_front().expect("checked");
        let mut buf = q.buf;
        if q.cancelled {
            buf.clear();
            return Some(Completion { buffer: buf, actual_len: 0, status: Err(TransferError::Cancelled) });
        }
        if let Some(status) = q.out {
            let actual_len = buf.len();
            return Some(Completion { buffer: buf, actual_len, status });
        }
        let packet = {
            let mut m = self.model();
            match self.ep {
                Ep::Rsp => m.rsp_out.pop_front().map(Ok),
                _ => {
                    let next = match m.rx_out.pop_front() {
                        Some(p) => {
                            // room in the ring: a stopped stream can close
                            m.close();
                            Some(p)
                        }
                        None if m.producing() => Some(m.make_packet()),
                        None => None,
                    };
                    next.map(|p| {
                        m.rx_transfers += 1;
                        if m.faults.rx_errors.contains(&m.rx_transfers) { Err(p) } else { Ok(p) }
                    })
                }
            }
        };
        match packet {
            None => {
                self.queue.push_front(Queued { buf, out: None, cancelled: false });
                None
            }
            Some(Ok(p)) => {
                assert!(p.len() <= buf.requested_len(), "a {}-byte packet into a {}-byte transfer", p.len(), buf.requested_len());
                buf.clear();
                buf.extend_from_slice(&p);
                Some(Completion { actual_len: p.len(), buffer: buf, status: Ok(()) })
            }
            // the packet is lost with the transfer
            Some(Err(_)) => {
                buf.clear();
                Some(Completion { buffer: buf, actual_len: 0, status: Err(TransferError::Fault) })
            }
        }
    }

    fn pending(&self) -> usize {
        self.queue.len()
    }

    fn cancel_all(&mut self) {
        for q in &mut self.queue {
            q.cancelled = true;
        }
    }

    fn clear_halt(&mut self) -> Result<(), nusb::Error> {
        Ok(())
    }

    fn max_packet_size(&self) -> usize {
        self.model().faults.max_packet
    }
}

/// The fake device: its speed and vendor requests.
pub struct Fake {
    model: Handle,
}

impl Transport for Fake {
    type In = FakePipe;
    type Out = FakePipe;

    fn speed(&self) -> Option<Speed> {
        lock(&self.model).faults.speed
    }

    fn vendor_out(&self, request: u8, _data: &[u8]) -> Result<(), TransferError> {
        let mut m = lock(&self.model);
        m.vendor.push(request);
        match request {
            0x55 => m.fx3_state = 1,
            0x02 => m.fx3_state = 2,
            0x12 => m.fx3_state = 4,
            _ => {}
        }
        Ok(())
    }

    fn vendor_in(&self, request: u8, _length: u16) -> Result<Vec<u8>, TransferError> {
        let mut m = lock(&self.model);
        m.vendor.push(request);
        Ok(vec![m.fx3_state])
    }
}

/// A fake board's endpoints, `depth` transfers per data direction, and
/// the model behind them.
pub fn link(faults: Faults, depth: usize) -> (Link<Fake>, Handle) {
    let model = Arc::new(Mutex::new(Model::new(faults)));
    (relink(&model, depth), model)
}

/// Another link to the board `model` is: a process opening it again, after
/// whatever the last one left.
pub fn relink(model: &Handle, depth: usize) -> Link<Fake> {
    let pipe = |ep| FakePipe { ep, model: Arc::clone(model), queue: VecDeque::new() };
    Link { tx: pipe(Ep::Tx), rx: pipe(Ep::Rx), cmd: pipe(Ep::Cmd), rsp: pipe(Ep::Rsp), transport: Fake { model: Arc::clone(model) }, depth, warnings: Vec::new() }
}

#[cfg(test)]
mod tests {
    use super::{map, pack, s_of_l};
    use crate::proto::Format;
    use std::collections::BTreeSet;
    use std::path::Path;

    fn read(rel: &str) -> String {
        let p = Path::new(env!("CARGO_MANIFEST_DIR")).join(rel);
        std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{}: {e}", p.display()))
    }

    /// The addresses of one `case (reg_addr)` block of regs.v: the one after
    /// `start`, to its `endcase`.
    fn case_block(v: &str, start: &str) -> (BTreeSet<u16>, String) {
        let from = v.find(start).unwrap_or_else(|| panic!("{start} in regs.v"));
        let block = &v[from..from + v[from..].find("endcase").expect("endcase")];
        let addrs = block
            .match_indices("16'h")
            .map(|(i, _)| u16::from_str_radix(&block[i + 4..i + 7], 16).expect("16'hXXX"))
            .collect();
        (addrs, block.to_string())
    }

    /// The fake's register map is the RTL's: every address it models is in
    /// regs.v's read and write cases as it says, and the bits it uses are
    /// the ones regs.v assigns.
    #[test]
    fn the_fakes_map_is_regs_v() {
        let v = read("../../fpga/rtl/regs.v");
        let (written, wblock) = case_block(&v, "if (reg_we) case (reg_addr)");
        let (read_, rblock) = case_block(&v, "if (reg_re) case (reg_addr)");
        for (addr, r, w) in map::ALL {
            assert_eq!(read_.contains(&addr), r, "{addr:#05x} readable");
            assert_eq!(written.contains(&addr), w, "{addr:#05x} writable");
        }
        for text in ["rx_start <= reg_wdata[0]", "rx_stop <= reg_wdata[1]", "rx_format <= reg_wdata[7:4]",
                     "rx_channels <= reg_wdata[9:8]", "resetb <= reg_wdata[0]", "rx_source <= reg_wdata[1:0]",
                     "13'h1FFF"] {
            assert!(wblock.contains(text), "regs.v writes: {text}");
        }
        assert_eq!(map::RX_SPP_MAX, 0x1FFF);
        assert_eq!(map::rx_config(0x2A0), (0xA, 2));
        assert!(rblock.contains("16'h000: reg_rdata <= 32'h4232_3130"));
        assert_eq!(map::ID_VALUE, 0x4232_3130);
        assert!(rblock.contains("16'h004: reg_rdata <= {28'd0, sample_ready, delay_ready, sample_running, locked}"));
        // bit 2, rx_refused: set by a start rx_framer refuses (format, channels, rate)
        assert!(read("../../fpga/rtl/regs.v").contains("[2] = the last start was refused"));
        assert!(rblock.contains("16'h020: reg_rdata <= {22'd0, rx_channels, rx_format, rx_timed, rx_refused, 1'b0, rx_running}"));
        assert_eq!(map::CONFIG_BITS, 0b11_1111_1000);
        // negative control: an address regs.v does not decode
        assert!(!read_.contains(&0x0FF) && !written.contains(&0x0FF));
    }

    /// The pattern as PROTOCOL.md section 6 states it, and values worked
    /// by hand.
    #[test]
    fn the_fakes_pattern_is_the_protocols() {
        let doc = read("../../docs/PROTOCOL.md").split_whitespace().collect::<Vec<_>>().join(" ");
        assert!(doc.contains("I0 = t, Q0 = ~t, I1 = 7 t, Q1 = 13 t + 5, each modulo 2^12, as 12-bit codes"));
        // t = 0x123: 0x123 = 291; ~ = 0xEDC = -292; 7 t = 0x7F5 = 2037; 13 t + 5 = 0xECC = -308
        assert_eq!([0, 1, 2, 3].map(|k| map::pattern(0x123, k)), [291, -292, 2037, -308]);
    }

    /// S(L) as PROTOCOL.md section 1 states it, worked by hand.
    #[test]
    fn the_fakes_transfer_size_is_the_protocols() {
        let doc = read("../../docs/PROTOCOL.md");
        assert!(doc.contains("S(L) = 4 * ceil(L / 4) + 4 * k    otherwise, k = 1 if 4 * ceil(L / 4) is a"));
        assert_eq!([s_of_l(16, 1024), s_of_l(17, 1024), s_of_l(1020, 1024), s_of_l(1024, 1024)], [16, 20, 1020, 1024]);
        // 2047 rounds to 2048, a multiple of 1024: 4 more
        assert_eq!([s_of_l(1024, 16384), s_of_l(2047, 16384), s_of_l(2049, 16384), s_of_l(16384, 16384)], [1028, 2052, 2052, 16384]);
    }

    /// The packing as PROTOCOL.md section 3 states it, worked by hand.
    #[test]
    fn the_fakes_packing_is_the_protocols() {
        // 0x123, 0x456: bytes 0x23, 0x61, 0x45
        assert_eq!(pack(Format::Sc12, &[0x123, 0x456]), [0x23, 0x61, 0x45]);
        // -1 << 4 = 0xFFF0, little-endian
        assert_eq!(pack(Format::Sc16, &[-1, 1]), [0xF0, 0xFF, 0x10, 0x00]);
    }
}
