// SPDX-License-Identifier: GPL-3.0-or-later

//! b210-live - the antenna as a live spectrum and waterfall in the terminal.
//!
//!   b210-live host/b210/examples/amateur/2m.toml
//!   b210-live CONFIG --span-hz 4e6            # start zoomed in
//!   b210-live CONFIG --seconds 2 | cat        # no terminal: one picture, the
//!                                             # mean of the whole run
//!
//! The configuration file is the radio's whole state; the flags and keys are
//! the view. The keys also change the LO, the rx gain, the filter and the rate,
//! through the same `Radio::apply` (only the difference is written); leaving
//! prints the configuration they made. A `[tx]` section is ignored: a viewer never transmits.
//!
//! Every sample time is analysed. The rx thread only checks packets and cuts
//! the stream into blocks of at most 2^18 sample times (`block_len`);
//! worker threads transform them (`dsp::Plan`, contiguous segments) and add
//! the powers up; the screen takes the sum once a frame. A block that finds
//! the queue full is skipped and counted, never waited for by the rx thread. A block is never cut across a gap.
//!
//! The view moves inside the received band without touching the radio; the LO
//! follows only when the view would leave it, and then stands aside of the
//! view's centre by a quarter of the room around the view (outside a view under
//! a third of the band): the chip removes DC, so a signal on the LO is suppressed. Resolution: bins are rate / FFT apart, and the window makes each
//! RBW = 1 / `dsp::peak_bin_db` (2.6) bins wide, which is what separates two
//! carriers. A column holds exactly the bins whose frequencies lie in it.
//!
//! Units: each column is the strongest of its bins, dBFS per bin (0 dBFS: a
//! full-scale complex tone), so a narrow carrier shows at any zoom and the
//! trace, peak and floor compare directly. The peak is the strongest bin
//! outside the window's main lobe around the LO, which holds the receiver's
//! own DC. The line over the trace is the
//! recent maximum, falling HOLD dB a second: a short transmission stays visible. The floor is the median bin; rms is
//! the sum of every bin (Parseval), the whole band whatever the zoom.

use anyhow::{Context, Result, bail};
use b210::ad9361::{MAX_LO, MAX_RX_BANDWIDTH, MAX_RX_GAIN, MIN_LO, MIN_RX_BANDWIDTH};
use b210::config::RadioConfig;
use b210::units::{Ch, LoHz, RateHz, RxBandwidthHz, RxGainIndex};
use b210::board::{self, Board};
use b210::dsp;
use b210::proto::Format;
use b210::quality;
use b210::regs::{self, RxSource};
use b210::sample::StreamChannels;
use b210::stream::{self, Check, Shape};
use b210::usb;
use clap::Parser;
use std::collections::VecDeque;
use std::fmt::Write as _;
use std::io::{self, IsTerminal, Write};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::Relaxed};
use std::sync::mpsc::{Receiver, Sender, SyncSender, channel, sync_channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The most sample times in a block of several FFTs (4.3 ms at 61.44 MS/s).
const BLOCK: usize = 1 << 18;
/// Blocks the workers may be behind: 137 ms at 61.44 MS/s.
const QUEUE: usize = 32;
/// FFT threads. One core transforms 16 .. 24 MS/s (measured, 4096 .. 65536
/// points), so 61.44 MS/s needs 4; the rest is margin for long FFTs.
const WORKERS: usize = 8;
/// How fast the peak line falls, dB a second.
const HOLD: f64 = 3.0;
/// The FFT sizes --fft takes and the automatic choice stays within. 2^19 is
/// the longest measured to keep up at 61.44 MS/s (117 Hz bins); 2^20 fell
/// behind and made the rx ring overflow.
const FFT: std::ops::RangeInclusive<usize> = 1 << 10..=1 << 19;

#[derive(Parser)]
#[command(name = "b210-live", version = b210::VERSION, about = "Live spectrum and waterfall of the B210's antenna\n\n\
    Keys: left/right move by a tenth of the span, up/down rx gain, +/- zoom,\n\
    p centre the strongest signal, f/F finer/coarser FFT,\n\
    [/] halve/double the filter, </> halve/double the rate (filter as wide as it goes), c channel, q quit")]
struct Cli {
    /// the radio's configuration (host/b210/examples/amateur/2m.toml)
    config: PathBuf,
    /// rx channel shown, 0 or 1
    #[arg(long, default_value_t = 0)]
    channel: usize,
    /// centre of the view, Hz [default: the LO]
    #[arg(long)]
    center_hz: Option<f64>,
    /// width shown, Hz [default: the sample rate]
    #[arg(long)]
    span_hz: Option<f64>,
    /// FFT points, a power of two, 1024 .. 524288 [default: 16384, more when
    /// the zoom needs it for 4 bins per column]
    #[arg(long)]
    fft: Option<usize>,
    /// top of the dB axis, dBFS per bin [default: follows the signal]
    #[arg(long, allow_hyphen_values = true)]
    top_db: Option<f64>,
    /// dB from the top of the axis to its bottom [default: follows the floor]
    #[arg(long)]
    range_db: Option<f64>,
    /// pictures, and waterfall lines, per second
    #[arg(long, default_value_t = 20.0)]
    fps: f64,
    /// seconds to run, 0: until q
    #[arg(long, default_value_t = 0.0)]
    seconds: f64,
    /// host buffering, ms of the 400 MB/s bus limit (1..100)
    #[arg(long, default_value_t = usb::DEPTH_MS_DEFAULT)]
    depth_ms: f64,
}

/// What is looked at. `id` counts its changes: powers of different views are
/// never added up.
#[derive(Clone)]
struct View {
    id: u64,
    cfg: RadioConfig,
    channel: usize,
    center: f64,
    span: f64,
    /// doublings (f) and halvings (F) of the FFT the zoom or --fft chose
    finer: i32,
    fft: usize,
}

impl View {
    fn lo(&self) -> f64 {
        self.cfg.rx().map_or(0.0, |r| r.lo().as_f64())
    }

    /// The sample rate, Hz.
    fn rate(&self) -> f64 {
        self.cfg.rate().as_f64()
    }

    /// The rx filter setting, Hz (the rate without an `[rx]`).
    fn filter(&self) -> f64 {
        self.cfg.rx().map_or(self.rate(), |r| r.bandwidth().as_f64())
    }

    /// The view lies within `band` Hz around the LO (1 Hz: rounding).
    fn within(&self, band: f64) -> bool {
        (self.center - self.lo()).abs() + self.span / 2.0 <= band / 2.0 + 1.0
    }

    /// Centre the view on `hz`; the LO moves only if it must, and then
    /// never onto the view's centre: the chip's DC removal takes out what
    /// lies on the LO, and the centre is what is looked at (`p` puts the
    /// strongest signal there).
    fn to(&mut self, hz: f64) {
        self.center = hz.round().clamp(MIN_LO, MAX_LO);
        let (rate, filter) = (self.rate(), self.filter());
        let band = if self.span <= filter { filter } else { rate };
        if !self.within(band) {
            // a quarter of the room left: off the view's centre, inside the
            // band, and with room to move on either way; at least an eighth
            // of the view, so a view as wide as the band (no room) does not
            // put the LO on its centre (it then reaches past the band's edge
            // by as much)
            let aside = ((band - self.span) / 4.0).max(self.span / 8.0);
            let lo = LoHz::new((self.center - aside).clamp(MIN_LO, MAX_LO).round() as u64).expect("clamped to the LO range");
            if let Ok(c) = self.cfg.with_rx_lo(lo) { self.cfg = c; }
        }
    }

    /// The viewed channel.
    fn ch(&self) -> Ch {
        Ch::ALL[self.channel]
    }

    /// The viewed channel's gain.
    fn gain(&self) -> Option<RxGainIndex> {
        self.cfg.rx()?.chans().get(self.ch()).copied()
    }

    /// The view after `key`; None: the key does nothing here.
    fn key(&self, key: Key) -> Option<View> {
        let mut v = self.clone();
        match key {
            Key::Tune(d) => v.to(self.center + d * self.span / 10.0),
            Key::Gain(d) => {
                let g = RxGainIndex::from_gain_db((v.gain()?.gain_db() + d).clamp(0.0, MAX_RX_GAIN)).ok()?;
                v.cfg = v.cfg.with_rx_gain(v.ch(), g).ok()?;
            }
            // 2^10 steps of zoom: 60 kHz at 61.44 MS/s
            Key::Zoom(f) => {
                v.span = (v.span * f).clamp(v.rate() / 1024.0, v.rate());
                // wider: slide back inside the band rather than retune
                let room = (v.rate() - v.span) / 2.0;
                v.center = v.center.clamp(v.lo() - room, v.lo() + room);
            }
            Key::Fft(d) => v.finer += d,
            Key::Peak => return None, // the screen knows the peak: `show`
            Key::Filter(f) => {
                let hz = (v.filter() * f).clamp(MIN_RX_BANDWIDTH, MAX_RX_BANDWIDTH.min(v.rate())).round();
                v.cfg = v.cfg.with_rx_bandwidth(RxBandwidthHz::new(hz as u64).ok()?).ok()?;
            }
            // a step beyond the limits does nothing, so the rates stay the
            // configured one's halves and doubles
            Key::Rate(f) => {
                let hz = (v.rate() * f).round();
                if hz < MIN_RX_BANDWIDTH || hz > v.cfg.chains().max_rate().as_f64() { return None }
                let rate = RateHz::new(hz as u64).ok()?;
                let filter = RxBandwidthHz::new(MAX_RX_BANDWIDTH.min(hz) as u64).ok()?;
                v.span = if v.span == v.rate() { hz } else { v.span.clamp(hz / 1024.0, hz) };
                // the filter at most the rate at every step: down, the
                // filter first; up, the rate first
                v.cfg = if rate < v.cfg.rate() {
                    v.cfg.with_rx_bandwidth(filter).ok()?.with_rate(rate).ok()?
                } else {
                    v.cfg.with_rate(rate).ok()?.with_rx_bandwidth(filter).ok()?
                };
                v.to(v.center);
            }
            Key::Channel => v.channel = (v.channel + 1) % v.cfg.chains().rx_count(),
            Key::Quit => return None,
        }
        v.changed(self)
    }

    /// `self` as the view after `old`, if it differs.
    fn changed(mut self, old: &View) -> Option<View> {
        self.id = old.id + 1;
        let same = (self.center, self.span, self.channel, self.finer) == (old.center, old.span, old.channel, old.finer);
        (!same || self.cfg != old.cfg).then_some(self)
    }

    /// The FFT: `chosen` by --fft or by the zoom, and `finer`, within the
    /// limits (`finer` too, so that a key back acts at once).
    fn set_fft(&mut self, chosen: Option<usize>, columns: usize) {
        let base = chosen.unwrap_or_else(|| auto_fft(self.rate(), self.span, columns));
        let log = |n: usize| n.trailing_zeros() as i32;
        let want = (log(base) + self.finer).clamp(log(*FFT.start()), log(*FFT.end()));
        self.finer = want - log(base);
        if 1 << want != self.fft { (self.fft, self.id) = (1 << want, self.id + 1); }
    }
}

/// The FFT that puts 4 bins in each of `columns` across `span`, at least 16384.
fn auto_fft(rate: f64, span: f64, columns: usize) -> usize {
    ((4.0 * columns as f64 * rate / span).ceil() as usize).next_power_of_two().clamp(1 << 14, *FFT.end())
}

/// Sample times per block: about 20 ms or BLOCK, whichever is shorter, so that
/// a slow rate still gives the screen a new line per picture; never less than
/// one FFT.
fn block_len(rate: f64, fft: usize) -> usize {
    ((rate / 50.0) as usize).next_power_of_two().min(BLOCK).max(fft)
}

/// Consecutive sample times of every channel, and the view they are for.
struct Block {
    view: u64,
    fft: usize,
    rate: f64,
    channel: usize,
    channels: usize,
    values: Vec<i16>,
}

/// Powers added up since the last picture, for one view.
#[derive(Default)]
struct Sum {
    view: u64,
    /// codes^2 per bin, each block's mean spectrum added
    power: Vec<f64>,
    blocks: usize,
    /// every segment's power outside DC (`dsp::Spectrum::segment_power`)
    segment_power: Vec<f64>,
    /// I/Q values at a code limit, of `values`
    clipped: usize,
    values: usize,
}

#[derive(Default)]
struct Shared {
    quit: AtomicBool,
    /// the configuration changed: the stream must stop to apply it
    retune: AtomicBool,
    sum: Mutex<Sum>,
    streamed: AtomicU64,
    lost: AtomicU64,
    skipped: AtomicU64,
    /// each stream's `Check::loss_timing` that lost anything (one stream
    /// per configuration applied)
    loss_timing: Mutex<Vec<String>>,
    /// a refused realtime priority (every stream gets the same answer)
    not_realtime: Mutex<Option<String>>,
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let text = std::fs::read_to_string(&cli.config).with_context(|| cli.config.display().to_string())?;
    let cfg = RadioConfig::parse(&text).with_context(|| cli.config.display().to_string())?.receive_only();
    let channels = cfg.chains().rx_count();
    let span = cli.span_hz.unwrap_or(cfg.rate().as_f64());
    let tty = io::stdout().is_terminal() && io::stdin().is_terminal();
    if channels == 0 {
        bail!("{}: no [rx] section", cli.config.display());
    }
    if cli.channel >= channels {
        bail!("--channel {}: the configuration enables {channels} rx channel(s)", cli.channel);
    }
    let rate = cfg.rate().as_f64();
    if !(span >= rate / 1024.0 && span <= rate) {
        bail!("--span-hz {span}: from {} to {} at this rate", b210::units::hz(rate / 1024.0), b210::units::hz(rate));
    }
    if cli.fft.is_some_and(|n| !n.is_power_of_two() || !FFT.contains(&n)) {
        bail!("--fft: a power of two from {} to {}", FFT.start(), FFT.end());
    }
    if !(cli.fps >= 1.0 && cli.fps <= 60.0) {
        bail!("--fps: from 1 to 60 pictures a second");
    }
    if cli.range_db.is_some_and(|r| !(10.0..=200.0).contains(&r)) {
        bail!("--range-db: from 10 to 200 dB");
    }
    if !(cli.seconds.is_finite() && cli.seconds >= 0.0) {
        bail!("--seconds: 0 or more");
    }
    if !tty && cli.seconds == 0.0 {
        bail!("not a terminal: give --seconds, and one picture of the whole run is printed");
    }

    let board = Board::open(cli.depth_ms)?;
    for w in board.warnings() {
        eprintln!("b210: warning: {w}");
    }
    let start = cfg.clone();
    let center = cli.center_hz.unwrap_or(start.rx().map_or(0.0, |r| r.lo().as_f64()));
    let mut first = View { id: 1, cfg, channel: cli.channel, center, span, finer: 0, fft: 0 };
    if !first.within(first.rate()) {
        bail!("--center-hz {center}, {span} Hz wide: outside the {} Hz received around the LO, {} Hz", first.rate(), first.lo());
    }
    first.set_fft(cli.fft, columns(size().0));
    let began = (center, span);
    let view = Mutex::new(first);
    let shared = Shared::default();
    let (send, receive) = sync_channel::<Block>(QUEUE);
    let receive = Arc::new(Mutex::new(receive));
    // used buffers go back to the rx thread, which then allocates nothing:
    // megabytes per block of fresh pages stall it when the workers are busy
    let (give_back, spare) = channel();

    let screen = if tty { Some(Screen::open()?) } else { None };
    let done = std::thread::scope(|scope| {
        // spawned before this thread turns real-time, which they would inherit
        for _ in 0..WORKERS {
            let (receive, give_back) = (Arc::clone(&receive), give_back.clone());
            scope.spawn(|| work(receive, give_back, &shared.sum));
        }
        drop(receive);
        let ui = tty.then(|| scope.spawn(|| show(&cli, &view, &shared)));
        let done = radio(&cli, board, &view, &shared, send, spare);
        shared.quit.store(true, Relaxed);
        if let Some(ui) = ui {
            ui.join().expect("the screen thread")?;
        }
        done
    });
    drop(screen); // the terminal as it was, before anything is printed
    let done = done?;

    let view = view.into_inner().expect("the view");
    if !tty {
        let mut picture = Picture::new(&cli);
        picture.add(&shared.sum.lock().expect("the sum"), &view, columns(size().0));
        print!("{}", text_picture(&picture, &view, &shared, size().0));
    }
    let Done { seconds, counters } = done;
    let [streamed, lost, skipped] = [&shared.streamed, &shared.lost, &shared.skipped].map(|a| a.load(Relaxed));
    println!("{streamed} sample times in {seconds:.1} s, {lost} lost, {skipped} not shown{counters}");
    for t in shared.loss_timing.lock().expect("the loss timing").iter() {
        println!("  {t}");
    }
    if let Some(w) = shared.not_realtime.lock().expect("the refusal").as_ref() {
        eprintln!("b210: warning: {w}");
    }
    if (view.center, view.span) != began {
        println!("this view again: --center-hz {} --span-hz {}", view.center, view.span);
    }
    if view.cfg != start {
        // written by the configuration itself: `reference` included,
        // and `b210-radio apply` takes it back unchanged
        print!("the configuration as you left it:\n\n{}", view.cfg.to_toml());
    }
    if lost > 0 || !counters.is_empty() {
        bail!("the stream was not clean");
    }
    Ok(())
}

// -- the radio: this thread ---------------------------------------------------------

/// --seconds: the time streamed, counted in sample times at each stream's
/// rate, as a capture counts its length. The applies, the rate's settling
/// and the streams' starts and stops are no streaming (a wall clock from
/// before the first apply streamed 1.88 of 2 s). 0: until quit.
struct Budget {
    limit_s: f64,
    /// Seconds of samples the streams before this one carried.
    done_s: f64,
}

impl Budget {
    fn new(limit_s: f64) -> Budget {
        Budget { limit_s, done_s: 0.0 }
    }

    /// The time is up, with the stream running now `sample_times` into it at `rate`.
    fn up(&self, sample_times: u64, rate: f64) -> bool {
        self.limit_s > 0.0 && self.done_s + sample_times as f64 / rate >= self.limit_s
    }

    /// A stream ended after `sample_times` at `rate`.
    fn add(&mut self, sample_times: u64, rate: f64) {
        self.done_s += sample_times as f64 / rate;
    }
}

struct Done {
    seconds: f64,
    /// ", NAME +n" for every event counter that moved, and bad headers.
    counters: String,
}

/// Stream until `quit` or the time is up, stopping only to apply a changed
/// configuration.
fn radio(cli: &Cli, board: Board, view: &Mutex<View>, shared: &Shared, send: SyncSender<Block>, spare: Receiver<Vec<i16>>) -> Result<Done> {
    let first = view.lock().expect("the view").cfg.clone();
    let mut radio = board.bring_up(&first).map_err(|(e, _)| e)?;
    // Ctrl-C without a terminal (on one it is the key `q`'s byte): the same
    // end as the time running out
    let interrupted = stream::sigint();
    let (mut moved, mut seconds, mut bad_headers, mut bad_transfers) = (regs::Counters::default(), 0.0, 0, 0);
    let mut budget = Budget::new(cli.seconds);
    let stop = || shared.quit.load(Relaxed) || interrupted.load(Relaxed);
    while !stop() && !budget.up(0, 1.0) {
        shared.retune.store(false, Relaxed);
        let cfg = view.lock().expect("the view").cfg.clone();
        radio.apply(&cfg)?;
        let mut rx = radio.rx();
        board::settled_rate(&mut rx, cfg.rate().as_f64())?;
        // a valid config's rx channels (checked above: there is an [rx])
        let rx_channels = StreamChannels::of(cfg.chains().rx).expect("checked above: there is an [rx], ch0 or both");
        let shape = Shape::new(Format::Sc12, rx_channels);
        let channels = shape.count();
        shape.check_bus(cfg.rate().as_f64())?;
        // the counters around each stream (read as it starts), never across
        // an apply: while the AD9361 relocks, its clock moves rx_cdc_lost
        // with no stream running (measured)
        let run = rx.stream(shape, RxSource::Radio)?.stop_on(interrupted);
        let before = run.before();

        let mut check = Check::default();
        check.check_values = false; // the radio has no closed form to compare against
        let (streamed, lost) = (shared.streamed.load(Relaxed), shared.lost.load(Relaxed));
        let mut block: Option<Block> = None;
        let run = run.run(&mut check, &|_| [0; 4], |packet, c| {
            if lost + c.lost != shared.lost.load(Relaxed) || packet.is_none() {
                block = None; // the samples before a gap do not join those after
            }
            shared.streamed.store(streamed + c.sample_times, Relaxed);
            shared.lost.store(lost + c.lost, Relaxed);
            let mut rest = packet.map_or(&[][..], |(_, v)| v.as_slice());
            while !rest.is_empty() {
                if block.is_none() {
                    let v = view.lock().expect("the view");
                    // a key has changed the radio's state, which these samples
                    // still precede: they are not that view's
                    if v.cfg != cfg { break }
                    let mut values = spare.try_recv().unwrap_or_default();
                    values.reserve_exact(2 * channels * block_len(cfg.rate().as_f64(), v.fft));
                    block = Some(Block { view: v.id, fft: v.fft, rate: cfg.rate().as_f64(), channel: v.channel, channels, values });
                }
                let Some(b) = &mut block else { break };
                let full = 2 * channels * block_len(b.rate, b.fft);
                let (now, later) = rest.split_at(rest.len().min(full - b.values.len()));
                b.values.extend_from_slice(now);
                rest = later;
                if b.values.len() == full
                    && let Some(b) = block.take()
                    && send.try_send(b).is_err()
                {
                    shared.skipped.fetch_add((full / 2 / channels) as u64, Relaxed);
                }
            }
            Ok(shared.retune.load(Relaxed) || stop() || budget.up(c.sample_times, cfg.rate().as_f64()))
        });
        seconds += run?;
        if let Some(w) = check.not_realtime.take() {
            *shared.not_realtime.lock().expect("the refusal") = Some(w);
        }
        if let Some(t) = check.loss_timing(cfg.rate().as_f64()) {
            shared.loss_timing.lock().expect("the loss timing").push(t);
        }
        budget.add(check.sample_times, cfg.rate().as_f64());
        bad_headers += check.bad_headers;
        bad_transfers += check.bad_transfers;
        let after = board::counters(&mut rx)?;
        let rise = after.since(before).words();
        let total = moved.words();
        moved = regs::Counters::from_words(std::array::from_fn(|k| total[k].wrapping_add(rise[k])));
    }
    let mut counters = String::new();
    for (name, d) in moved.named() {
        if d != 0 { let _ = write!(counters, ", {name} +{d}"); }
    }
    if bad_headers > 0 { let _ = write!(counters, ", {bad_headers} bad headers"); }
    if bad_transfers > 0 { let _ = write!(counters, ", {bad_transfers} bad transfers"); }
    radio.close()?;
    Ok(Done { seconds, counters })
}

// -- the transforms: worker threads -------------------------------------------------

fn work(blocks: Arc<Mutex<Receiver<Block>>>, give_back: Sender<Vec<i16>>, sum: &Mutex<Sum>) {
    let mut plan = dsp::Plan::new(1 << 14);
    loop {
        // the lock is held while waiting: one worker waits, the others queue
        let next = blocks.lock().expect("the queue").recv();
        let Ok(mut b) = next else { return };
        if plan.n() != b.fft { plan = dsp::Plan::new(b.fft); }
        let (s, clipped, values) = transform(&plan, &b);
        sum.lock().expect("the sum").add(b.view, &s.power, &s.segment_power, clipped, values);
        b.values.clear();
        let _ = give_back.send(b.values); // the rx thread has ended: nothing to give
    }
}

/// The block's channel: its mean spectrum, its values at a code limit, and
/// how many it has.
fn transform(plan: &dsp::Plan, b: &Block) -> (dsp::Spectrum, usize, usize) {
    let step = 2 * b.channels;
    let frames = b.values.len() / step;
    let mut clipped = 0;
    let s = plan.welch_read(frames, b.rate, frames / b.fft, |start, segment| {
        for (iq, f) in segment.as_chunks_mut::<2>().0.iter_mut().zip(b.values[start * step..].chunks_exact(step)) {
            iq.copy_from_slice(&f[2 * b.channel..2 * b.channel + 2]);
        }
        clipped += segment.iter().filter(|v| b210::sample::at_rail(**v)).count();
    });
    (s, clipped, 2 * frames)
}

impl Sum {
    /// A later view starts the sum again; an earlier one's block is dropped.
    fn add(&mut self, view: u64, power: &[f64], segment_power: &[f64], clipped: usize, values: usize) {
        if view < self.view { return }
        if view > self.view {
            *self = Sum { view, power: vec![0.0; power.len()], ..Sum::default() };
        }
        self.power.iter_mut().zip(power).for_each(|(a, p)| *a += p);
        self.segment_power.extend_from_slice(segment_power);
        self.blocks += 1;
        self.clipped += clipped;
        self.values += values;
    }
}

// -- the screen ---------------------------------------------------------------------

/// The plot's columns on a terminal `width` wide: the dB labels take 6.
fn columns(width: usize) -> usize {
    width.saturating_sub(6).max(20)
}

/// The terminal's (columns, rows), 100 x 30 without one.
// a libc call; why it is sound: the SAFETY comment at the block
#[allow(unsafe_code)]
fn size() -> (usize, usize) {
    // SAFETY: ioctl writes one winsize through the pointer.
    let ws = unsafe {
        let mut ws: libc::winsize = std::mem::zeroed();
        libc::ioctl(libc::STDOUT_FILENO, libc::TIOCGWINSZ, &mut ws);
        ws
    };
    if ws.ws_col == 0 || ws.ws_row == 0 { (100, 30) } else { (ws.ws_col as usize, ws.ws_row as usize) }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Key { Tune(f64), Gain(f64), Zoom(f64), Peak, Fft(i32), Filter(f64), Rate(f64), Channel, Quit }

/// The keys in what one read returned.
fn keys(mut bytes: &[u8]) -> Vec<Key> {
    let mut out = Vec::new();
    while let Some(&first) = bytes.first() {
        let (key, used) = match bytes {
            [0x1b, b'[' | b'O', k, ..] => (match k {
                b'A' => Some(Key::Gain(1.0)),
                b'B' => Some(Key::Gain(-1.0)),
                b'C' => Some(Key::Tune(1.0)),
                b'D' => Some(Key::Tune(-1.0)),
                _ => None,
            }, 3),
            [0x1b, b'[' | b'O'] => (None, 2), // a sequence cut short: not a '['
            _ => (match first {
                b'+' | b'=' => Some(Key::Zoom(0.5)),
                b'-' => Some(Key::Zoom(2.0)),
                b'p' => Some(Key::Peak),
                b'f' => Some(Key::Fft(1)),
                b'F' => Some(Key::Fft(-1)),
                b'[' => Some(Key::Filter(0.5)),
                b']' => Some(Key::Filter(2.0)),
                b'<' | b',' => Some(Key::Rate(0.5)),
                b'>' | b'.' => Some(Key::Rate(2.0)),
                b'c' => Some(Key::Channel),
                b'q' | 0x03 => Some(Key::Quit), // 0x03: Ctrl-C, a byte in raw mode
                _ => None,
            }, 1),
        };
        out.extend(key);
        bytes = &bytes[used..];
    }
    out
}

/// The terminal in raw mode on its alternate screen, until dropped.
struct Screen(libc::termios);

impl Screen {
    // a libc call; why it is sound: the SAFETY comment at the block
    #[allow(unsafe_code)]
    fn open() -> Result<Screen> {
        // SAFETY: tcgetattr fills `saved`; tcsetattr reads an initialised copy.
        let saved = unsafe {
            let mut saved: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(libc::STDIN_FILENO, &mut saved) != 0 {
                return Err(io::Error::last_os_error()).context("the terminal");
            }
            let mut raw = saved;
            raw.c_lflag &= !(libc::ICANON | libc::ECHO | libc::ISIG);
            (raw.c_cc[libc::VMIN], raw.c_cc[libc::VTIME]) = (0, 0); // reads return at once
            libc::tcsetattr(libc::STDIN_FILENO, libc::TCSANOW, &raw);
            saved
        };
        print!("\x1b[?1049h\x1b[?25l\x1b[2J");
        io::stdout().flush()?;
        Ok(Screen(saved))
    }

    // a libc call; why it is sound: the SAFETY comment at the block
    #[allow(unsafe_code)]
    fn read() -> Vec<Key> {
        let mut b = [0u8; 64];
        // SAFETY: at most b.len() bytes are written to `b`.
        let n = unsafe { libc::read(libc::STDIN_FILENO, b.as_mut_ptr().cast(), b.len()) };
        keys(&b[..n.max(0) as usize])
    }
}

impl Drop for Screen {
    // a libc call; why it is sound: the SAFETY comment at the block
    #[allow(unsafe_code)]
    fn drop(&mut self) {
        print!("\x1b[0m\x1b[?25h\x1b[?1049l");
        let _ = io::stdout().flush();
        // SAFETY: the termios tcgetattr returned.
        unsafe { libc::tcsetattr(libc::STDIN_FILENO, libc::TCSANOW, &self.0) };
    }
}

fn show(cli: &Cli, view: &Mutex<View>, shared: &Shared) -> Result<()> {
    let color = std::env::var_os("NO_COLOR").is_none();
    let mut picture = Picture::new(cli);
    while !shared.quit.load(Relaxed) {
        let begin = Instant::now();
        let size = size();
        let columns = columns(size.0);
        let now = {
            let mut v = view.lock().expect("the view");
            for key in Screen::read() {
                if key == Key::Quit { shared.quit.store(true, Relaxed); }
                let new = if key == Key::Peak && picture.view == v.id {
                    let mut new = v.clone();
                    new.to(picture.peak);
                    new.changed(&v)
                } else { v.key(key) };
                if let Some(new) = new {
                    if new.cfg != v.cfg { shared.retune.store(true, Relaxed); }
                    *v = new;
                }
            }
            v.set_fft(cli.fft, columns);
            v.clone()
        };
        let sum = std::mem::take(&mut *shared.sum.lock().expect("the sum"));
        picture.add(&sum, &now, columns);
        let text = picture.draw(&now, shared, size, color, true);
        // ?2026: the terminal shows the frame whole; \x1b[K clears each line's rest
        let mut out = io::stdout().lock();
        write!(out, "\x1b[?2026h\x1b[H{}\x1b[J\x1b[?2026l", text.trim_end().replace('\n', "\x1b[K\r\n"))?;
        out.flush()?;
        drop(out);
        std::thread::sleep(Duration::from_secs_f64(1.0 / cli.fps).saturating_sub(begin.elapsed()));
    }
    Ok(())
}

/// The last spectra as columns of dBFS per bin, newest first, and the dB axis.
struct Picture {
    top_db: Option<f64>,
    range_db: Option<f64>,
    view: u64,
    /// The strongest signal shown, Hz.
    peak: f64,
    rows: VecDeque<Vec<f64>>,
    /// Per column: the recent maximum, falling `fall` dB a picture.
    hold: Vec<f64>,
    fall: f64,
    /// The axis (bottom, top): widens to the signal, starts again with a view.
    axis: Option<(f64, f64)>,
    numbers: String,
}

impl Picture {
    fn new(cli: &Cli) -> Picture {
        Picture { top_db: cli.top_db, range_db: cli.range_db, view: 0, peak: 0.0, rows: VecDeque::new(), hold: Vec::new(), fall: HOLD / cli.fps, axis: None, numbers: String::new() }
    }

    fn add(&mut self, sum: &Sum, v: &View, columns: usize) {
        if sum.blocks == 0 || sum.view != v.id { return }
        if self.view != v.id || self.rows.front().is_some_and(|r| r.len() != columns) {
            (self.view, self.axis) = (v.id, None);
            self.rows.clear();
            self.hold = vec![f64::NEG_INFINITY; columns];
        }
        let n = sum.power.len();
        let mean = |p: f64| dsp::dbfs(p / sum.blocks as f64);
        let df = v.rate() / n as f64;
        // bin k is at (k - n/2) df from the LO; `edge(c)`: the first bin at or
        // above column c's lower frequency
        let at = |c: f64| (n / 2) as f64 + (v.center - v.lo() + (c / columns as f64 - 0.5) * v.span) / df;
        let edge = |c: usize| (at(c as f64) - 1e-6).ceil().clamp(0.0, n as f64) as usize;
        let row: Vec<f64> = (0..columns).map(|c| {
            let (a, b) = (edge(c), edge(c + 1));
            // a column narrower than a bin may hold none: the nearest one
            let near = (at(c as f64 + 0.5).round().max(0.0) as usize).min(n - 1);
            mean(if a < b { sum.power[a..b].iter().copied().fold(0.0, f64::max) } else { sum.power[near] })
        }).collect();
        let first = edge(0).min(n - 1);
        let shown = first..edge(columns).max(first + 1);
        // The bins in the window's main lobe around the LO (bin n/2) hold the
        // receiver's own DC (offset, LO leakage; the chip's DC tracking
        // removes any signal there): no received signal, so never the peak.
        let louder = |a: &usize, b: &usize| sum.power[*a].total_cmp(&sum.power[*b]);
        let loudest = shown.clone().max_by(louder).unwrap_or(n / 2);
        let signal = shown.clone().filter(|k| k.abs_diff(n / 2) > dsp::LOBE).max_by(louder);
        let peak = signal.unwrap_or(loudest);
        let mut sorted = sum.power[shown].to_vec();
        let middle = sorted.len() / 2;
        let floor = mean(*sorted.select_nth_unstable_by(middle, f64::total_cmp).1);
        let top = mean(sum.power[peak]);
        // between bins: the parabola through the peak and its neighbours in dB
        // (the window's main lobe is nearly one)
        let [l, r] = [peak.wrapping_sub(1), peak + 1].map(|k| sum.power.get(k).map_or(top, |p| mean(*p)));
        let curve = l - 2.0 * top + r;
        let between = if curve < 0.0 { (0.5 * (l - r) / curve).clamp(-0.5, 0.5) } else { 0.0 };
        self.peak = v.lo() + (peak as f64 - (n / 2) as f64 + between) * df;
        let digits = (7.0 - df.log10()).ceil().clamp(3.0, 6.0) as usize; // a tenth of a bin
        let peak_text = if signal.is_some() {
            format!("peak {:.digits$} MHz {top:.1}", self.peak / 1e6)
        } else {
            format!("no signal outside the LO's own DC ({top:.1})")
        };
        // the whole band against its floor, by the report's rule
        let band = dsp::Spectrum { power: sum.power.iter().map(|p| p / sum.blocks as f64).collect(), rate: v.rate(),
                                   segments: sum.segment_power.len(), segment_power: sum.segment_power.clone() };
        let noise_only = sum.clipped == 0 && quality::Band::of(&band).is_some_and(|b| b.noise_only());
        self.numbers = format!(
            "{}{peak_text}  floor {floor:.1} dBFS  bin {}  RBW {}  rms {:.1} dBFS",
            if noise_only { format!("{}   ", quality::RECEIVER_NOISE) }
            else if sum.clipped == 0 { String::new() }
            else { format!("CLIPPING {:.4}%: lower the gain   ", 100.0 * sum.clipped as f64 / sum.values as f64) },
            hz(df), hz(df * 10f64.powf(-dsp::peak_bin_db() / 10.0)), mean(sum.power.iter().sum())
        );
        // multiples of 5 dB around floor and the strongest bin shown (the DC
        // included: the trace is drawn whole), at least 20 dB apart
        let top_shown = mean(sum.power[loudest]);
        let (lo, hi) = (((floor - 3.0) / 5.0).floor() * 5.0, ((top_shown + 3.0) / 5.0).ceil() * 5.0);
        let (lo, hi) = self.axis.map_or((lo, hi), |(l, h)| (lo.min(l), hi.max(h)));
        self.axis = Some((lo, hi.max(lo + 20.0)));
        self.hold.iter_mut().zip(&row).for_each(|(h, r)| *h = r.max(*h - self.fall));
        self.rows.push_front(row);
        self.rows.truncate(1000); // more lines than any terminal shows
    }

    /// Header, spectrum, frequency axis, waterfall (newest on top), keys.
    /// `cut`: a terminal's, whose text lines are cut at its width (a wrapped
    /// line would push the frame down); without one they are whole.
    fn draw(&self, v: &View, shared: &Shared, (width, height): (usize, usize), color: bool, cut: bool) -> String {
        let keep = if cut { width } else { usize::MAX };
        let columns = columns(width);
        let gain = v.gain().map_or(0.0, |g| g.gain_db());
        let [streamed, lost, skipped] = [&shared.streamed, &shared.lost, &shared.skipped].map(|a| a.load(Relaxed));
        let mut s = String::new();
        let mut line = |text: &str| { s.extend(text.chars().take(keep)); s.push('\n'); };
        line(&format!(
            "{:.4} MHz   span {}   ch{} {gain:.0} dB   lost {lost}   {:.0}% analysed   {:.2} MS/s x{} 12 bit   filter {}",
            v.center / 1e6, hz(v.span), v.channel, 100.0 * (1.0 - skipped as f64 / streamed.max(1) as f64),
            v.rate() / 1e6, v.cfg.chains().rx_count(), hz(v.filter())
        ));
        line(if self.rows.is_empty() { "starting ..." } else { &self.numbers });

        let (lo, hi) = self.axis.unwrap_or((-100.0, 0.0));
        let hi = self.top_db.unwrap_or(hi);
        let lo = self.range_db.map_or(lo.min(hi - 10.0), |r| hi - r);
        let level = |db: f64| ((db - lo) / (hi - lo)).clamp(0.0, 1.0);
        // two header lines, the axis, the keys; the plot takes 2 of 5 of the rest
        let body = height.saturating_sub(4).max(8);
        let plot = (body * 2 / 5).max(4);
        let cell_db = (hi - lo) / plot as f64;
        let tick = if cell_db < 2.5 { 5.0 } else if cell_db < 5.0 { 10.0 } else { 20.0 };
        let newest = self.rows.front().filter(|r| r.len() == columns);
        for r in 0..plot {
            let above = (plot - 1 - r) as f64; // cells under this one
            // a cell is labelled with the multiple of `tick` dB inside it
            let mark = ((lo + above * cell_db) / tick).ceil() * tick;
            let _ = if mark < lo + (above + 1.0) * cell_db { write!(s, "{mark:>5.0} ") } else { write!(s, "      ") };
            if color { paint(&mut s, 38, (above + 1.0) / plot as f64); }
            for c in 0..columns {
                let eighths = newest.map_or(0.0, |n| (level(n[c]) * plot as f64 - above) * 8.0);
                let held = newest.is_some() && (level(self.hold[c]) * plot as f64).floor().min(plot as f64 - 1.0) == above;
                s.push(match eighths.round().clamp(0.0, 8.0) as usize {
                    0 if held && above > 0.0 => '─',
                    e => [' ', '▁', '▂', '▃', '▄', '▅', '▆', '▇', '█'][e],
                });
            }
            s.push_str(if color { "\x1b[0m\n" } else { "\n" });
        }
        s.push_str(&axis(v.center, v.span, columns));

        // a cell is two lines: the upper half in the foreground colour, the
        // lower in the background's; without colour, one line as shades
        let cell = |line: usize, c: usize| self.rows.get(line).and_then(|r| r.get(c)).map_or(0.0, |db| level(*db));
        for r in 0..body - plot {
            s.push_str("      ");
            let mut last = (usize::MAX, usize::MAX);
            for c in 0..columns {
                if !color {
                    s.push([' ', '░', '▒', '▓', '█'][(cell(r, c) * 4.0).round() as usize]);
                    continue;
                }
                let (a, b) = (cell(2 * r, c), cell(2 * r + 1, c));
                let step = |x: f64| (x * 63.0).round() as usize;
                if step(a) != last.0 { paint(&mut s, 38, a); }
                if step(b) != last.1 { paint(&mut s, 48, b); }
                last = (step(a), step(b));
                s.push('▀');
            }
            s.push_str(if color { "\x1b[0m\n" } else { "\n" });
        }
        let keys = if v.cfg.chains().rx_count() == 2 { "c channel  q quit" } else { "q quit" };
        s.extend("←→ tune  ↑↓ gain  +- zoom  p peak  fF fft  [] filter  <> rate  ".chars().chain(keys.chars()).take(keep));
        s.push('\n');
        s
    }
}

/// The picture without a terminal: the spectrum down to its axis (one mean
/// has no waterfall), `width` wide.
fn text_picture(p: &Picture, v: &View, shared: &Shared, width: usize) -> String {
    let text = p.draw(v, shared, (width, 30), false, false);
    let mut out = String::new();
    for line in text.lines().take(text.lines().position(|l| l.starts_with("  MHz")).map_or(0, |k| k + 1)) {
        out.push_str(line.trim_end());
        out.push('\n');
    }
    out
}

/// `f` in the unit that keeps it short.
fn hz(f: f64) -> String {
    if f >= 1e6 { format!("{:.2} MHz", f / 1e6) } else if f >= 1e3 { format!("{:.2} kHz", f / 1e3) } else { format!("{f:.0} Hz") }
}

/// The frequency axis: five labels in MHz, each centred on its column (the
/// outer two kept inside).
fn axis(center: f64, span: f64, columns: usize) -> String {
    let mut line = vec![' '; columns];
    let digits = if span >= 10e6 { 1 } else if span >= 1e6 { 2 } else { 4 };
    for k in 0..5 {
        let text = format!("{:.digits$}", (center + span * (k as f64 / 4.0 - 0.5)) / 1e6);
        let at = (k * columns / 4).saturating_sub(text.len() / 2).min(columns - text.len().min(columns));
        for (cell, ch) in line[at..].iter_mut().zip(text.chars()) { *cell = ch; }
    }
    format!("  MHz {}\n", line.into_iter().collect::<String>())
}

/// Select the colour of level t (0 to 1) in 64 steps from black through
/// purple and orange to pale yellow; `layer` 38 the foreground, 48 the background.
fn paint(s: &mut String, layer: u8, t: f64) {
    const STOPS: [[f64; 3]; 6] = [[0., 0., 8.], [60., 15., 110.], [150., 40., 105.], [225., 85., 50.], [250., 175., 35.], [252., 255., 175.]];
    let x = (t.clamp(0.0, 1.0) * 63.0).round() / 63.0 * (STOPS.len() - 1) as f64;
    let k = (x as usize).min(STOPS.len() - 2);
    let [r, g, b]: [f64; 3] = std::array::from_fn(|i| STOPS[k][i] + (STOPS[k + 1][i] - STOPS[k][i]) * (x - k as f64));
    let _ = write!(s, "\x1b[{layer};2;{r:.0};{g:.0};{b:.0}m");
}

#[cfg(test)]
mod tests {
    use super::*;

    fn view(text: &str) -> View {
        let cfg = RadioConfig::parse(text).unwrap();
        View { id: 1, center: cfg.rx().unwrap().lo().as_f64(), span: cfg.rate().as_f64(), cfg, channel: 0, finer: 0, fft: 1 << 14 }
    }

    const TWO: &str = "rate_hz = 30.72e6\n[rx]\nlo_hz = 145e6\nbandwidth_hz = 20e6\n\
                       ch0 = { gain_db = 35 }\nch1 = { gain_db = 76 }\n";

    fn cli(args: &[&str]) -> Cli {
        Cli::parse_from([&["b210-live", "x.toml"], args].concat())
    }

    /// One block of a tone at +1 MHz on channel 0 and -1 MHz on channel 1,
    /// through the worker's path, as the picture of `v`.
    fn picture(v: &View, columns: usize) -> Picture {
        let tone = dsp::TestTone::new(1e6, v.rate(), -6.0);
        let values = (0..BLOCK as u64).flat_map(|i| (0..4).map(move |k| (i, k))).map(|(i, k)| tone.value(i, k)).collect();
        let b = Block { view: v.id, fft: v.fft, rate: v.rate(), channel: v.channel, channels: 2, values };
        let (s, clipped, values) = transform(&dsp::Plan::new(b.fft), &b);
        let mut sum = Sum::default();
        // two equal blocks: the mean is one block's, not twice it
        for _ in 0..2 {
            sum.add(b.view, &s.power, &s.segment_power, clipped, values);
        }
        let mut p = Picture::new(&cli(&[]));
        p.add(&sum, v, columns);
        p
    }

    /// The receiver's noise alone is called that in the header, from
    /// the same rule as the report and capture's line (quality::Band).
    #[test]
    fn receiver_noise_alone_is_named_in_the_header() {
        let v = view(TWO);
        let mut state = 5u64;
        let mut u = || { state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                         ((state >> 11) as f64 + 0.5) / (1u64 << 53) as f64 };
        let values: Vec<i16> = (0..2 * BLOCK).flat_map(|_| {
            let (r, a) = ((-2.0 * u().ln()).sqrt() * 20.0, 2.0 * std::f64::consts::PI * u());
            [(r * a.cos()).round() as i16, (r * a.sin()).round() as i16]
        }).collect();
        let b = Block { view: v.id, fft: v.fft, rate: v.rate(), channel: 0, channels: 2, values };
        let mut sum = Sum::default();
        let t = transform(&dsp::Plan::new(b.fft), &b);
        sum.add(b.view, &t.0.power, &t.0.segment_power, t.1, t.2);
        let mut p = Picture::new(&cli(&[]));
        p.add(&sum, &v, 100);
        assert!(p.numbers.contains(b210::quality::RECEIVER_NOISE), "{}", p.numbers);
        assert!(!picture(&v, 100).numbers.contains(b210::quality::RECEIVER_NOISE));
    }

    #[test]
    fn a_tone_is_drawn_at_its_frequency_and_level_on_its_channel_at_every_zoom() {
        for (channel, f) in [(0, 1e6), (1, -1e6)] {
            for zoom in [1.0, 4.0, 8.0] {
                let mut v = view(TWO);
                (v.channel, v.span) = (channel, v.span / zoom);
                let p = picture(&v, 100);
                let row = &p.rows[0];
                let at = (0..100).max_by(|a, b| row[*a].total_cmp(&row[*b])).unwrap();
                let got = ((at as f64 + 0.5) / 100.0 - 0.5) * v.span;
                assert!((got - f).abs() <= v.span / 100.0, "ch{channel} x{zoom}: {got}");
                // -6 dBFS less the window's peak bin loss, at most 1 dB more between bins
                let want = -6.0 + dsp::peak_bin_db();
                assert!(row[at] <= want + 0.1 && row[at] >= want - 1.0, "{} vs {want}", row[at]);
                // the tone's exact frequency (snapped to rate / 2^16) to 0.05 bin
                let exact = 145e6 + f.signum() * dsp::TestTone::new(1e6, v.rate(), -6.0).freq(v.rate());
                assert!((p.peak - exact).abs() < 0.05 * 1875.0, "{} vs {exact}", p.peak);
                assert!(p.numbers.contains("rms -6.0 dBFS"), "{}", p.numbers);
            }
        }
    }

    #[test]
    fn powers_of_different_views_are_never_added() {
        let mut s = Sum::default();
        s.add(2, &[1.0, 1.0], &[], 0, 4);
        s.add(1, &[9.0, 9.0, 9.0, 9.0], &[], 1, 8); // a late block of the view before
        assert_eq!((s.power.as_slice(), s.blocks, s.clipped), (&[1.0, 1.0][..], 1, 0));
        s.add(3, &[5.0], &[], 1, 2);
        assert_eq!((s.power.as_slice(), s.blocks, s.clipped), (&[5.0][..], 1, 1));
    }

    #[test]
    fn every_key_gives_a_valid_configuration_up_to_the_limits() {
        assert_eq!(keys(b"\x1b[A\x1b[D+x-c\x03"),
                   [Key::Gain(1.0), Key::Tune(-1.0), Key::Zoom(0.5), Key::Zoom(2.0), Key::Channel, Key::Quit]);
        assert_eq!(keys(b"\x1b["), [], "a cut sequence is no key");
        let v = view(TWO);
        // the whole band in view: a step retunes, the LO an eighth of the view
        // off the new centre 148.072 MHz (not on it)
        let step = v.key(Key::Tune(1.0)).unwrap();
        assert_eq!((step.center, step.lo()), (148.072e6, 148.072e6 - 30.72e6 / 8.0));
        assert_eq!(v.key(Key::Gain(-1.0)).unwrap().gain().unwrap().gain_db(), 34.0);
        assert!(v.key(Key::Zoom(2.0)).is_none(), "the rate is the widest span");
        let ch1 = v.key(Key::Channel).unwrap();
        assert_eq!((ch1.channel, ch1.gain().unwrap().gain_db()), (1, 76.0));
        assert!(ch1.key(Key::Gain(1.0)).is_none(), "76 dB is the most");
        assert_eq!(keys(b"[]<>"), [Key::Filter(0.5), Key::Filter(2.0), Key::Rate(0.5), Key::Rate(2.0)]);
        assert!(v.key(Key::Rate(2.0)).is_none(), "two channels: 30.72 MS/s is the most");
        let half = v.key(Key::Rate(0.5)).unwrap();
        assert_eq!((half.rate(), half.span, half.filter()), (15.36e6, 15.36e6, 15.36e6));
        for key in [Key::Tune(-1.0), Key::Tune(1.0), Key::Gain(-1.0), Key::Zoom(0.5), Key::Filter(0.5), Key::Filter(2.0), Key::Rate(0.5)] {
            let mut v = v.clone();
            for _ in 0..3000 {
                let Some(new) = v.key(key) else { break };
                v = new;
            }
            assert!(v.key(key).is_none(), "{key:?} reaches a limit");
        }
    }

    #[test]
    fn a_column_holds_exactly_the_bins_in_it_wherever_the_view_is() {
        // one bin of power, at every place in the view: drawn in the column its
        // frequency lies in, and in no other
        let mut v = view(TWO);
        let df = v.rate() / 1024.0;
        for (offset, span) in [(0.0, 30.72e6), (5e6, 4e6), (-9.1e6, 7.68e6)] {
            (v.center, v.span) = (145e6 + offset, span);
            for k in 1..1023 {
                let mut power = vec![1e-9; 1024];
                power[k] = 1e6;
                let mut p = Picture::new(&cli(&[]));
                p.add(&Sum { view: v.id, power, blocks: 1, clipped: 0, values: 2, segment_power: Vec::new() }, &v, 50);
                let hot: Vec<usize> = (0..50).filter(|c| p.rows[0][*c] > -50.0).collect();
                let x = ((145e6 + (k as f64 - 512.0) * df - v.center) / span + 0.5) * 50.0;
                let want: Vec<usize> = if (-1e-9..50.0 - 1e-9).contains(&x) { vec![(x + 1e-6) as usize] } else { vec![] };
                assert_eq!(hot, want, "bin {k} of span {span} at {offset}");
            }
        }
    }

    #[test]
    fn the_view_moves_inside_the_band_and_the_lo_only_when_it_must() {
        let mut v = view(TWO);
        v.span = 2e6;
        let near = v.key(Key::Tune(10.0)).unwrap();
        assert_eq!((near.center, near.lo()), (147e6, 145e6), "inside the filter: the radio is left alone");
        let mut far = v.clone();
        far.to(433e6);
        assert_eq!((far.center, far.lo()), (433e6, 433e6 - 4.5e6), "the LO stands aside of the view");
        // whatever the filter: inside it, off the centre, and a step either way
        // needs no second retune
        for (filter, span) in [(20e6, 2e6), (2e6, 1e6), (800e3, 100e3)] {
            let mut v = v.clone();
            v.cfg = v.cfg.with_rx_bandwidth(RxBandwidthHz::new(filter as u64).unwrap()).unwrap();
            v.span = span;
            v.to(433e6);
            assert!(v.within(filter) && v.center != v.lo(), "{filter} {span}");
            for d in [-1.0, 1.0] { assert_eq!(v.key(Key::Tune(d)).unwrap().lo(), v.lo(), "{filter} {span} {d}"); }
        }
        let wide = (0..9).fold(far, |v, _| v.key(Key::Zoom(2.0)).unwrap_or(v));
        assert_eq!((wide.center, wide.span), (wide.lo(), 30.72e6), "zooming out slides the view, no retune");
        // f and F: from the zoom's choice, and a key back from a limit acts at once
        let mut v = view(TWO);
        for (key, times, want) in [(1, 9, 1 << 19), (-1, 1, 1 << 18), (-1, 20, 1 << 10), (1, 1, 1 << 11)] {
            for _ in 0..times { if let Some(n) = v.key(Key::Fft(key)) { v = n } v.set_fft(None, 100); }
            assert_eq!(v.fft, want);
        }
    }

    /// `p` on the whole band put the LO on the strongest signal
    /// (iss-2m: lo_hz 150000915), where the chip's DC removal takes it out:
    /// a view as wide as the band left no room, so the LO went to the
    /// view's centre. Wherever the LO must move, it stays off the centre by
    /// at least an eighth of the view, and the view is centred as asked.
    #[test]
    fn the_lo_never_lands_on_the_centre_of_the_view() {
        let v = view(TWO);
        let filter = v.filter();
        for span in [v.rate(), filter, filter / 2.0, 2e6] {
            let mut w = v.clone();
            w.span = span;
            let peak = v.lo() + span / 2.0 + 915.0; // past the band's edge for the widest
            w.to(peak);
            assert_eq!(w.center, peak.round(), "span {span}");
            assert!((w.lo() - w.center).abs() >= span / 8.0 - 1.0, "span {span}: LO {} for a view at {}", w.lo(), w.center);
            // drawn whole, though part of the widest lies past the band
            let p = picture(&w, columns(100));
            assert!(!p.draw(&w, &Shared::default(), (106, 30), false, true).is_empty());
        }
    }

    #[test]
    fn a_burst_stays_on_the_peak_line_and_falls_at_its_rate() {
        let v = view(TWO);
        let mut p = picture(&v, 100);
        let (at, burst) = p.rows[0].iter().copied().enumerate().max_by(|a, b| a.1.total_cmp(&b.1)).unwrap();
        // 20 pictures (1 s at the default 20 a second) without the tone
        let quiet = Sum { view: v.id, power: vec![1e-3; 1 << 14], blocks: 1, clipped: 0, values: 2, segment_power: Vec::new() };
        for _ in 0..20 { p.add(&quiet, &v, 100); }
        assert!((p.hold[at] - (burst - HOLD)).abs() < 1e-6, "{} after {burst}", p.hold[at]);
        assert!(p.rows[0][at] < burst - 50.0);
        assert!(p.draw(&v, &Shared::default(), (106, 30), false, true).contains('─'));
    }

    /// --seconds is the time streamed, counted in sample times; the
    /// apply, the rate's settling and each stream's start are not in it (a
    /// 2 s run streamed 1.88 s).
    #[test]
    fn the_seconds_are_streamed_seconds() {
        let mut b = Budget::new(0.05);
        std::thread::sleep(Duration::from_millis(60)); // an apply, the rate settling
        assert!(!b.up(0, 30.72e6), "nothing streamed yet");
        assert!(!b.up(1_000_000, 30.72e6), "32.6 ms streamed");
        assert!(b.up(1_536_000, 30.72e6), "50 ms streamed");
        // a retune: the next stream adds to the first, at its own rate
        b.add(1_000_000, 30.72e6);
        assert!(!b.up(267_900, 15.36e6), "32.55 + 17.44 ms");
        assert!(b.up(268_100, 15.36e6), "32.55 + 17.45 ms");
        assert!(!Budget::new(0.0).up(u64::MAX / 2, 1.0), "0: until quit");
    }

    /// The bins around the LO hold the receiver's own DC (offset, LO
    /// leakage; the chip's DC tracking removes any signal there): no
    /// received signal, so not the peak, which is what `p` centres. Here
    /// a DC spike 20 dB over a tone 100 bins up: the tone is the peak.
    #[test]
    fn the_los_own_dc_is_not_the_peak() {
        let v = view(TWO);
        let n = 1 << 14;
        let df = v.rate() / n as f64;
        let mut power = vec![1e-3; n];
        power[n / 2] = 1e3;
        power[n / 2 + 1] = 1e2;
        power[n / 2 + 100] = 10.0;
        let mut p = Picture::new(&cli(&[]));
        p.add(&Sum { view: v.id, power, blocks: 1, clipped: 0, values: 2, segment_power: Vec::new() }, &v, 100);
        assert!((p.peak - (v.lo() + 100.0 * df)).abs() < df, "peak {} MHz, the LO {} MHz", p.peak / 1e6, v.lo() / 1e6);
        // the axis still holds the DC: the trace is not cut off
        assert!(p.axis.unwrap().1 >= dsp::dbfs(1e3));
        // negative control: a view of nothing but the LO's DC says so
        let mut power = vec![0.0; n];
        power[n / 2] = 1e3;
        let mut narrow = v.clone();
        narrow.span = 8.0 * df;
        let mut p = Picture::new(&cli(&[]));
        p.add(&Sum { view: v.id, power, blocks: 1, clipped: 0, values: 2, segment_power: Vec::new() }, &narrow, 100);
        assert!(p.numbers.contains("the LO's own DC"), "{}", p.numbers);
    }

    /// Without a terminal nothing wraps a line, so the header is printed
    /// whole (it was cut at the 100 columns assumed for the plot: "filter 5").
    #[test]
    fn without_a_terminal_the_header_is_whole() {
        let v = view(TWO);
        let text = text_picture(&picture(&v, columns(100)), &v, &Shared::default(), 100);
        let header = text.lines().next().unwrap();
        assert!(header.ends_with("filter 20.00 MHz"), "{header}");
        assert!(text.lines().any(|l| l.starts_with("  MHz")), "the axis ends it");
    }

    #[test]
    fn the_picture_fits_the_terminal() {
        for (w, h) in [(80, 24), (200, 60), (40, 12)] {
            let mut v = view(TWO);
            for zoom in [1.0, 8.0, 1024.0] {
                v.span = v.rate() / zoom;
                let text = picture(&v, columns(w)).draw(&v, &Shared::default(), (w, h), false, true);
                assert_eq!(text.lines().count(), h);
                assert!(text.lines().all(|l| l.chars().count() <= w), "{text}");
            }
        }
        // a zoom gets the bins it needs, within the limits
        assert_eq!(auto_fft(61.44e6, 61.44e6, 100), 1 << 14);
        assert_eq!(auto_fft(61.44e6, 250e3, 100), 1 << 17);
        assert_eq!(auto_fft(61.44e6, 60e3, 1000), 1 << 19);
        // and every rate a block at least 20 times a second, unless one FFT is longer
        assert_eq!((block_len(61.44e6, 1 << 14), block_len(800e3, 1 << 14), block_len(800e3, 1 << 19)), (1 << 18, 1 << 14, 1 << 19));
    }
}
