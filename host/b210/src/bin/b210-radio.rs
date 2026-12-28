// SPDX-License-Identifier: GPL-3.0-or-later

//! The AD9361 from a configuration file: reset and identify it, or bring it
//! up and apply a configuration (host/b210/examples/config.toml), step by
//! step with each step's time, the driver's polls and the PLL lock bits.

use anyhow::{Context, Result, bail};
use b210::ad9361::{self, AdReg, Test};
use b210::board::{Board, Progress, Radio};
use b210::config::{Change, RadioConfig};
use b210::device::{self, PollRecord, Probe, Stats};
use b210::setup::{self, BoardProfile};
use b210::usb::{Ctrl, Nusb};
use b210::sample::StreamChannels;
use b210::stream::{self, Check, Shape};
use b210::prbs::Checker;
use b210::proto::Format;
use b210::regs::{self, RxSource};
use clap::{Parser, Subcommand};
use std::path::{Path, PathBuf};
use std::sync::atomic::Ordering::Relaxed;
use std::time::{Duration, Instant};

#[derive(Parser)]
#[command(name = "b210-radio", version = b210::VERSION, about = "Configure the B210's AD9361")]
struct Args {
    #[command(subcommand)]
    cmd: Cmd,
    #[command(flatten)]
    setup: SetupArgs,
}

#[path = "shared/setup.rs"]
mod shared_setup;
use shared_setup::SetupArgs;

#[derive(Subcommand)]
enum Cmd {
    /// Reset the AD9361 (RESETB pulse) and read its product id; leaves it
    /// out of reset, unconfigured.
    Id,
    /// Bring the AD9361 up (reset, id, initialization with every
    /// calibration) and apply CONFIG. With --from, OLD is applied first and
    /// then only the differences to CONFIG (the chip's state does not
    /// outlive this process, so OLD has to be put on it first).
    Apply {
        config: PathBuf,
        /// a configuration applied first, after the bring-up; then only its
        /// differences to CONFIG are written (to see what a change writes)
        #[arg(long)]
        from: Option<PathBuf>,
    },
    /// Read AD9361 registers over SPI as they are (no reset), hex addresses.
    Peek { regs: Vec<String> },
    /// Hold the AD9361 in reset (radio register 0x030 = 0).
    Reset,
    /// Bring the chip up, apply CONFIG, then select a digital test mode at
    /// its data port: `tone` (fs/32, -6 dBFS), `prbs` (its pseudo-random
    /// sequence), `loopback` (the tx port onto the rx port) or `none`.
    /// The mode stays until the chip is reset (any `apply`).
    Test {
        config: PathBuf,
        #[arg(value_parser = ["none", "tone", "prbs", "loopback"])]
        mode: String,
    },
    /// The rx data port's eye on data line 0: the BIST PRBS, bit 0 of each
    /// word, at every clock and data delay of the chip (0x006), `seconds`
    /// of streaming per point; the delays that still give zero errors are
    /// line 0's timing margin (lines 1..11 are reported by `b210 capture
    /// --prbs`, not judged)
    Scan {
        config: PathBuf,
        /// seconds of streaming at each delay point (greater than 0)
        #[arg(long, default_value_t = 0.05, allow_hyphen_values = true, value_parser = b210::stream::seconds)]
        seconds: f64,
    },
}

/// A command with everything it reads already read and checked: the
/// configurations parsed and validated, the registers parsed.
enum Job {
    Id,
    Reset,
    Peek(Vec<AdReg>),
    Apply { new: RadioConfig, old: Option<RadioConfig>, verbose: bool },
    Scan { cfg: RadioConfig, shape: Shape, seconds: f64 },
    Test { cfg: RadioConfig, test: Test, mode: String },
}

/// Read and check what `cmd` needs, before any hardware: a configuration
/// error needs no board, and says nothing of one.
fn prepare(cmd: Cmd, verbose: bool) -> Result<Job> {
    Ok(match cmd {
        Cmd::Id => Job::Id,
        Cmd::Reset => Job::Reset,
        Cmd::Peek { regs } => Job::Peek(regs.iter()
            .map(|r| u16::from_str_radix(r.trim_start_matches("0x"), 16).ok().and_then(AdReg::try_new)
                .with_context(|| format!("register {r}: a hexadecimal AD9361 register address (0 to 0x3ff)")))
            .collect::<Result<_>>()?),
        Cmd::Apply { config, from } =>
            Job::Apply { new: load(&config)?, old: from.as_deref().map(load).transpose()?, verbose },
        Cmd::Scan { config, seconds } => {
            let cfg = load(&config)?;
            // the port's mode follows the configuration's rx channels; a
            // valid config has one channel (ch0) or two
            let Some(shape) = StreamChannels::of(cfg.chains().rx).map(|c| Shape::new(Format::Sc16, c)) else {
                bail!("{}: scan needs a [rx] section with channels", config.display());
            };
            Job::Scan { cfg, shape, seconds }
        }
        Cmd::Test { config, mode } => {
            let test = match mode.as_str() {
                "none" => Test::None,
                "tone" => Test::Tone,
                "prbs" => Test::Prbs,
                _ => Test::Loopback,
            };
            Job::Test { cfg: load(&config)?, test, mode }
        }
    })
}

fn main() -> Result<()> {
    let args = Args::parse();
    let job = prepare(args.cmd, args.setup.verbose)?;
    let setup = args.setup.setup(None)?;
    // one handle: only the scan needs the data endpoints, and a second
    // open of the interface is refused by the kernel (EBUSY)
    let mut board = Board::open(&setup)?;
    for w in board.warnings() {
        eprintln!("b210: warning: {w}");
    }
    // Board::open identified the image (and refused another protocol)
    println!("FPGA {}", board.image());
    match job {
        Job::Id => {
            let t = Instant::now();
            let id = board.reset_chip()?;
            println!("reset + read: {:.3} ms", ms(t));
            println!("AD9361 product id {PRODUCT:#05x} = {id:#04x} (product {:#04x}, revision {})", id & 0xF8, id & 7,
                     PRODUCT = device::PRODUCT_ID);
            println!("radio register {:#05x} = {:#x}", regs::RADIO, board.radio_reg()?.encode());
            // the driver's one check: product 0x08, any revision
            ad9361::ProductId::parse(id)?;
        }
        Job::Peek(regs) => {
            for reg in regs {
                println!("{reg:#05x} = {:#04x}", board.ad9361_read([reg])?[0]);
            }
        }
        Job::Reset => {
            board.hold_chip_in_reset()?;
            println!("radio register {:#05x} = {:#x}: AD9361 held in reset", regs::RADIO, board.radio_reg()?.encode());
        }
        Job::Apply { new, old, verbose } => {
            apply(board, old.as_ref(), &new, verbose)?.close()?;
        }
        Job::Scan { cfg, shape: s, seconds } => {
            let profile = board.profile();
            let mut radio = apply(board, None, &cfg, false)?;
            radio.set_test(Test::Prbs)?;
            // Ctrl-C ends the point being streamed and the scan
            let interrupted = stream::sigint();
            let expect = |_t: u64| [0i16; 4];
            // one PRBS bit (data line 0) per word: I and Q of every channel,
            // so 2 x count words per sample time
            let bits = (seconds * cfg.rate().as_f64() * (2 * s.count()) as f64).round() as u64;
            println!("scanning rx clock 0..15 x data 0..15, {seconds:.3} s each ({bits} PRBS bits of data line 0 a point); o = 0 errors");
            let mut pass = [[false; 16]; 16];
            'scan: for clock in 0..16u8 {
                for data in 0..16u8 {
                    let rx = ad9361::DataPortDelays::new(clock, data).expect("delays of 0 to 15 steps");
                    radio.set_delays(rx, profile.tx)?;
                    let mut check = Check::default();
                    check.check_values = false;
                    check.prbs = Some(Checker::default());
                    let begin = Instant::now();
                    radio.rx().stream(s, RxSource::Radio)
                        .and_then(|run| run.stop_on(interrupted)
                            .run(&mut check, &expect, |_, _| Ok(begin.elapsed().as_secs_f64() >= seconds)))
                        .with_context(|| format!("clock {clock}, data {data}"))?;
                    if interrupted.load(Relaxed) {
                        println!("interrupted (Ctrl-C) at clock {clock}, data {data}");
                        break 'scan;
                    }
                    pass[clock as usize][data as usize] =
                        check.prbs.as_ref().is_some_and(|p| p.ok());
                }
                print!("  {clock:2} ");
                for ok in &pass[clock as usize] { print!("{}", if *ok { 'o' } else { '.' }); }
                println!();
            }
            println!("     0123456789abcdef");
            radio.set_delays(profile.rx, profile.tx)?;
            radio.set_test(Test::None)?;
            let ok = pass.iter().flatten().filter(|p| **p).count();
            println!("{ok} of 256 points pass ({bits} bits each; a point at the window edge can pass or fail \
                      between runs); the chip's delays restored to the profile's, {profile}");
            radio.close()?;
            let Some(rx) = setup::middle_of_eye(&pass) else {
                bail!("no delay pair carries the PRBS: the port is not working");
            };
            let found = BoardProfile { rx, ..profile };
            println!("this board's profile: the middle of the longest passing run (clock {}, data {}); \
                      tx as set up, not scanned:", rx.clock(), rx.data());
            println!("  --profile '{found}'   or   {}='{found}'", setup::PROFILE_ENV);
        }
        Job::Test { cfg, test, mode } => {
            let mut radio = apply(board, None, &cfg, false)?;
            radio.set_test(test)?;
            println!("digital test mode {mode}: the AD9361 now drives its data port with it");
            println!("capture it with: b210 capture --source radio ...; any `apply` clears it");
            radio.close()?;
        }
    }
    Ok(())
}

fn load(path: &Path) -> Result<RadioConfig> {
    let text = std::fs::read_to_string(path).with_context(|| format!("{}", path.display()))?;
    RadioConfig::parse(&text).with_context(|| format!("{}", path.display()))
}

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

/// BBPLL lock (0x05E bit 7), rx and tx RF PLL lock (0x247, 0x287 bit 1),
/// ENSM state (0x017 bits 3:0), calibrations running (0x016).
const STATUS_REGS: [AdReg; 5] = [AdReg::new(0x05E), AdReg::new(0x247), AdReg::new(0x287), AdReg::new(0x017), AdReg::new(0x016)];

/// The chip as it is after an error (its registers as read), for
/// diagnosis.
fn print_status_after_error<E>(read: std::result::Result<[u8; 5], E>) {
    if let Ok(v) = read {
        println!("after the error: {}", status_line(v));
    }
}

fn status_line([bb, rx, tx, ensm, cal]: [u8; 5]) -> String {
    let lock = |v: u8, bit: u8| if v & bit != 0 { "locked" } else { "UNLOCKED" };
    format!(
        "BBPLL {} ({bb:#04x}), rx PLL {} ({rx:#04x}), tx PLL {} ({tx:#04x}), ENSM {:#x}, cal {cal:#04x}",
        lock(bb, 0x80), lock(rx, 0x02), lock(tx, 0x02), ensm & 0x0F
    )
}

/// What a driver poll waits for.
fn poll_name(p: &PollRecord) -> String {
    let cal = |m: u8| match m {
        0x01 => "BB DC offset cal",
        0x02 => "RF DC offset cal",
        0x10 => "TX quadrature cal",
        0x20 => "RX quadrature cal",
        0x40 => "TX BB filter cal",
        0x80 => "RX BB filter cal",
        _ => "cal",
    };
    match p.reg {
        0x05E => "BBPLL lock".into(),
        0x244 => "rx charge pump cal".into(),
        0x284 => "tx charge pump cal".into(),
        0x247 => "rx RF PLL lock".into(),
        0x287 => "tx RF PLL lock".into(),
        0x016 => cal(p.mask).into(),
        0x017 => format!("ENSM state {:#x}", p.want),
        r => format!("reg {r:#05x}"),
    }
}

fn print_polls(polls: Vec<PollRecord>) {
    for p in polls {
        println!(
            "    poll {:<20} {:#05x} & {:#04x} == {:#04x} within {:>5} ms: {} (read {:#04x})",
            poll_name(&p), p.reg, p.mask, p.want, p.ms, if p.ok { "ok" } else { "TIMEOUT" }, p.value
        );
    }
}

/// What a successful apply says by default: per direction the LO, the
/// bandwidth and the gains applied; the rate applied and read back from
/// the chip's registers; the locks. (-v adds the plan and every poll.)
fn summary(cfg: &RadioConfig, rate_read: f64, status: [u8; 5]) -> Vec<String> {
    use b210::ad9361::Dir;
    use b210::config::{Bandwidth, Change, Gain};
    let mut lines = Vec::new();
    // each value said as the change that sets it
    if let Some(r) = cfg.rx() {
        let mut parts = vec![Change::Lo { direction: Dir::Rx, hz: r.lo() }, Change::Bandwidth(Bandwidth::Rx(r.bandwidth()))];
        parts.extend(r.chans().iter().map(|(c, g)| Change::Gain(Gain::Rx(c, *g))));
        lines.push(format!("applied {}", parts.iter().map(Change::to_string).collect::<Vec<_>>().join(", ")));
    }
    if let Some(t) = cfg.tx() {
        let mut parts = vec![Change::Lo { direction: Dir::Tx, hz: t.lo() }, Change::Bandwidth(Bandwidth::Tx(t.bandwidth()))];
        parts.extend(t.chans().iter().map(|(c, a)| Change::Gain(Gain::Tx(c, *a))));
        lines.push(format!("applied {}", parts.iter().map(Change::to_string).collect::<Vec<_>>().join(", ")));
    }
    lines.push(format!("rate {} applied, {} read back from the chip's registers; {}", cfg.rate(),
                       b210::units::hz(rate_read), status_line(status)));
    lines
}

/// Bring the chip up and apply `old` (if given), then `new`, every step
/// printed; the radio. `close` (or dropping it) mutes the transmitter.
fn apply(board: Board, old: Option<&RadioConfig>, new: &RadioConfig, verbose: bool) -> Result<Radio> {
    let mut configs = Vec::new();
    if let Some(old) = old {
        configs.push(("from", old));
    }
    configs.push(("to", new));
    let mut before = None;
    for (name, c) in &configs {
        if verbose {
            println!("plan {name}:");
            for (k, change) in RadioConfig::changes(before, c).iter().enumerate() {
                println!("  {:>2}. {change}", k + 1);
            }
        }
        before = Some(*c);
    }
    // the polls and the status are always printed when a step fails
    let mut report = Report { verbose, k: 0, last: Stats::default(), failed: None, polls_ok: true };
    let (first_name, first) = configs[0];
    let rest = &configs[1..];
    if verbose { println!("bring-up (RESETB pulse, product id, Ad9361::init):"); }
    let mut up = false;
    let r = board.bring_up_with(first, |progress, took, probe| match progress {
        Progress::Up => {
            up = true;
            let stats = probe.stats();
            let p = probe.take_polls();
            if verbose { print_polls(p) }
            match probe.read(STATUS_REGS) {
                Ok(status) if verbose => println!("  {:.1} ms, {} packets, {} operations; {}", took.as_secs_f64() * 1e3,
                                                  stats.packets, stats.ops, status_line(status)),
                Ok(_) => println!("bring-up {:.0} ms", took.as_secs_f64() * 1e3),
                Err(e) => report.failed = Some(e),
            }
            if verbose { println!("apply {first_name}:"); }
            report.begin(probe.stats());
        }
        Progress::Change(change) => report.change(change, took, probe),
        Progress::Failed(e) => report.fail(e, probe),
    });
    let mut radio = match r {
        Ok(radio) => radio,
        Err((e, mut board)) => {
            // a failed apply was reported with the chip's polls and status
            // as it failed; a failed bring-up has only the registers
            if !up {
                print_status_after_error(board.ad9361_read(STATUS_REGS));
            }
            return Err(e.into());
        }
    };
    report.done(&radio)?;
    for (name, c) in rest {
        if verbose { println!("apply {name}:"); }
        report.begin(radio.stats());
        let r = radio.apply_with(c, |change, took, probe| report.change(change, took, probe));
        if let Err(e) = r {
            println!("  {:>2}. failed: {e}", report.k + 1);
            print_polls(radio.take_polls());
            print_status_after_error(radio.read(STATUS_REGS));
            return Err(e.into());
        }
        report.done(&radio)?;
    }
    let mut polls_ok = report.polls_ok;
    polls_ok &= radio.take_polls().iter().all(|p| p.ok);
    // the bring-up's TX quadrature calibration: reported, not fatal (a
    // transmitting configuration's own calibration is an error if it does
    // not converge)
    if let Some(miss) = radio.tx_quadrature_miss() {
        println!("note: {miss}");
    }
    if !verbose {
        let rate = radio.configured_rate()?;
        let status = radio.read(STATUS_REGS)?;
        for line in summary(new, rate, status) { println!("{line}"); }
    }
    println!("done: every poll {}", if polls_ok { "succeeded" } else { "did not succeed" });
    Ok(radio)
}

/// What `apply` prints of each configuration's changes.
struct Report {
    verbose: bool,
    /// The change's number in its configuration's plan.
    k: usize,
    /// The bus's counts after the last change.
    last: Stats,
    /// A status read after a change that failed (the apply itself did not).
    failed: Option<device::Error>,
    polls_ok: bool,
}

impl Report {
    /// A configuration's plan begins, the bus at `stats`.
    fn begin(&mut self, stats: Stats) {
        (self.k, self.last) = (0, stats);
    }

    fn change(&mut self, change: &Change, took: Duration, probe: &mut Probe<'_, Ctrl<Nusb>>) {
        self.k += 1;
        let s = probe.stats();
        let p = probe.take_polls();
        self.polls_ok &= p.iter().all(|p| p.ok);
        if self.verbose {
            println!("  {:>2}. {change}: {:.1} ms, {} packets, {} operations", self.k, took.as_secs_f64() * 1e3,
                     s.packets - self.last.packets, s.ops - self.last.ops);
            print_polls(p);
            match probe.read(STATUS_REGS) {
                Ok(v) => println!("      {}", status_line(v)),
                Err(e) => self.failed = Some(e),
            }
        }
        self.last = probe.stats();
    }

    /// The change after the last one failed with `e`: its polls and the
    /// chip's status as it failed.
    fn fail(&mut self, e: &device::Error, probe: &mut Probe<'_, Ctrl<Nusb>>) {
        println!("  {:>2}. failed: {e}", self.k + 1);
        print_polls(probe.take_polls());
        print_status_after_error(probe.read(STATUS_REGS));
    }

    /// A configuration applied: a status read that failed is the error; a
    /// retry it needed is said (Radio::apply_with).
    fn done(&mut self, radio: &Radio) -> Result<()> {
        if let Some(e) = self.failed.take() {
            return Err(e.into());
        }
        // never silent: the apply needed its one retry
        if let Some(retry) = radio.tx_quadrature_retry() {
            println!("note: {retry}");
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `apply --from` (and `scan --seconds`) had no help line.
    #[test]
    fn every_option_has_a_help_line() {
        use clap::CommandFactory;
        let c = Args::command();
        let mut missing = Vec::new();
        for sub in c.get_subcommands() {
            for a in sub.get_arguments().filter(|a| !a.is_positional() && a.get_id() != "help") {
                if a.get_help().is_none() {
                    missing.push(format!("{} --{}", sub.get_name(), a.get_id()));
                }
            }
        }
        assert!(missing.is_empty(), "no help: {missing:?}");
    }

    /// A config error printed "FPGA protocol 1 build 0" first: the
    /// board was opened before the config was read, so checking a config
    /// needed a board. Everything a command reads is checked first.
    #[test]
    fn a_config_is_checked_before_the_board() {
        let dir = std::env::temp_dir().join(format!("b210-radio-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let bad = dir.join("bad.toml");
        std::fs::write(&bad, "rate_hz = 30.72e6\n[rx]\nlo_hz = 1e3\nbandwidth_hz = 10e6\nch0 = { gain_db = 40 }\n").unwrap();
        let good = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/config.toml");
        let cases = [
            Cmd::Apply { config: bad.clone(), from: None },
            Cmd::Apply { config: good.clone(), from: Some(dir.join("missing.toml")) },
            Cmd::Test { config: bad.clone(), mode: "tone".into() },
            Cmd::Scan { config: bad.clone(), seconds: 0.1 },
            Cmd::Peek { regs: vec!["0x37".into(), "zz".into()] },
            // 0x400 has 11 bits; the SPI word kept its low 10 (0x000) in release builds
            Cmd::Peek { regs: vec!["0x400".into()] },
        ];
        for cmd in cases {
            assert!(prepare(cmd, false).is_err());
        }
        assert!(prepare(Cmd::Apply { config: good.clone(), from: Some(good) }, false).is_ok());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Apply printed 66 .. 90 lines on success, every calibration poll.
    /// By default it says what it reached in a few lines: the LO, rate,
    /// bandwidth and gains applied, the rate read back from the chip, the
    /// locks; -v gives the plan and the polls.
    #[test]
    fn a_successful_apply_says_what_it_reached_in_a_few_lines() {
        let cfg = load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/config.toml")).unwrap();
        let lines = summary(&cfg, 30.72e6, [0x80, 0x02, 0x02, 0x0A, 0x00]);
        assert!(lines.len() <= 4, "{} lines: {lines:#?}", lines.len());
        let text = lines.join("\n");
        for want in ["rx LO 2.45 GHz", "tx LO 2.45 GHz", "rate 30.72 MHz", "rx bandwidth 20 MHz", "rx ch0 gain 60 dB",
                     "tx ch1 gain 55.5 dB", "read back", "BBPLL locked", "rx PLL locked", "tx PLL locked"] {
            assert!(text.contains(want), "{want}: {text}");
        }
    }

    /// The scan judges the BIST PRBS on data line 0 (bit 0 of each word)
    /// only: its help said "the rx data-port eye".
    #[test]
    fn the_scan_says_which_line_it_measures() {
        use clap::CommandFactory;
        let mut cli = Args::command();
        let scan = cli.find_subcommand_mut("scan").expect("scan").render_long_help().to_string();
        assert!(scan.contains("data line 0"), "{scan}");
    }
}
