// SPDX-License-Identifier: GPL-3.0-or-later

//! The Rust AD9361 driver against UHD's own C++, access for access.
//!
//! tests/ad9361_golden/*.trace are recorded from UHD 3.15's
//! ad9361_device.cpp (generate.sh, harness.cpp) running the scenarios of
//! tests/ad9361_golden/scenarios.txt with reads answered by
//! `ad9361::mock::settled`. Here the same scenarios run on `Ad9361` over
//! `Mock::settled()`, and the sequences must be equal: every SPI write
//! (register and value), every read (register and the value it got, so the
//! same decisions follow), every wait (us) and every return value (bit for
//! bit), in order. A POLL counts as its first read: UHD's wait loops read
//! once when the chip is already done, as `settled` says it is.
//!
//! This is a translation check: it shows the port does what UHD 3.15 does,
//! not that UHD 3.15 is right. Where it is not, ours differs on purpose,
//! and only there: `EXCEPTIONS` lists each difference (the accesses, why,
//! the reference, the law or test that checks ours instead), and is asked
//! only where the two traces differ; every other access must be equal.
//! Each exception checks its own lines exactly, except `rf_pll_rounded`,
//! which accepts N one above UHD's (whether that is the nearest only the
//! law in the driver can say). Besides, a scenario is compared up to its
//! first `rate` command into a moved rate band (below 1.5625 MS/s, in (40,
//! 41) MS/s, in (53.33, 58] MS/s), where UHD's driver runs a clock out of
//! ADI's range. The RF PLL lock POLL needs no exception: a POLL counts as
//! its first read.
//!
//! Negative controls: a changed, dropped, added or swapped access in the
//! golden trace fails the comparison; without any one exception some
//! scenario fails, and every exception is taken somewhere; the full
//! scenarios with a moved band do differ, at that `rate` command; another
//! read rule changes what the Rust driver writes.

use b210::ad9361::mock::{self, Access, Chip, Mock};
use b210::ad9361::{DataPortDelays, Dir, Test};
use b210::proto::Channels;
use std::fmt;
use std::path::PathBuf;

#[derive(Clone, Debug, PartialEq)]
enum Line {
    Cmd(String),
    W(u16, u8),
    R(u16, u8),
    S(u32),
    Ret(f64),
}

impl fmt::Display for Line {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Line::Cmd(c) => write!(f, "> {c}"),
            Line::W(r, v) => write!(f, "W {r:03x} {v:02x}"),
            Line::R(r, v) => write!(f, "R {r:03x} {v:02x}"),
            Line::S(us) => write!(f, "S {us}"),
            Line::Ret(v) => write!(f, "= {v:?}"),
        }
    }
}

fn dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/ad9361_golden")
}

/// scenarios.txt: the [name] blocks and their commands, whitespace normalised.
fn scenarios() -> Vec<(String, Vec<String>)> {
    let text = std::fs::read_to_string(dir().join("scenarios.txt")).unwrap();
    let mut out: Vec<(String, Vec<String>)> = Vec::new();
    for line in text.lines() {
        let line = line.split('#').next().unwrap().split_whitespace().collect::<Vec<_>>().join(" ");
        if line.is_empty() {
            continue;
        }
        if let Some(name) = line.strip_prefix('[') {
            out.push((name.trim_end_matches(']').to_string(), Vec::new()));
        } else {
            out.last_mut().expect("a command before the first [name]").1.push(line);
        }
    }
    out
}

fn parse_trace(name: &str) -> Vec<Line> {
    let path = dir().join(format!("{name}.trace"));
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e} (run generate.sh)", path.display()));
    let hex = |s: &str| u16::from_str_radix(s, 16).unwrap();
    text.lines()
        .filter(|l| !l.starts_with('#'))
        .map(|l| {
            let (tag, rest) = l.split_at(1);
            let rest = rest.trim();
            let w: Vec<&str> = rest.split(' ').collect();
            match tag {
                ">" => Line::Cmd(rest.to_string()),
                "W" => Line::W(hex(w[0]), hex(w[1]) as u8),
                "R" => Line::R(hex(w[0]), hex(w[1]) as u8),
                "S" => Line::S(rest.parse().unwrap()),
                "=" => Line::Ret(rest.parse().unwrap()),
                _ => panic!("{name}: bad line {l:?}"),
            }
        })
        .collect()
}

fn commands(trace: &[Line]) -> Vec<String> {
    trace.iter().filter_map(|l| if let Line::Cmd(c) = l { Some(c.clone()) } else { None }).collect()
}

/// A rate whose band this driver moved from UHD's (module doc).
fn moved_band(rate: f64) -> bool {
    rate < 1.5625e6 || (rate > 40e6 && rate < 41e6) || (rate > 640e6 / 12.0 && rate <= 58e6)
}

/// How many of a scenario's commands are compared: those before its first
/// `rate` into a moved band.
fn compared(cmds: &[String]) -> usize {
    cmds.iter()
        .position(|c| c.strip_prefix("rate ").is_some_and(|r| moved_band(r.parse().unwrap())))
        .unwrap_or(cmds.len())
}

/// A trace up to (not including) its command number `n`.
fn first_commands(trace: &[Line], n: usize) -> &[Line] {
    let end = trace.iter().enumerate().filter(|(_, l)| matches!(l, Line::Cmd(_))).nth(n).map_or(trace.len(), |(i, _)| i);
    &trace[..end]
}

/// The scenario on the Rust driver over `m`, as trace lines.
fn run(cmds: &[String], m: &mut Mock) -> Result<Vec<Line>, String> {
    fn drain(m: &mut Mock, out: &mut Vec<Line>) {
        for a in m.log.drain(..) {
            match a {
                Access::Write { reg, value } => out.push(Line::W(reg, value)),
                Access::Read { reg, value } => out.push(Line::R(reg, value)),
                Access::Wait { us } => out.push(Line::S(us)),
                Access::Poll { .. } => {} // its read is the Read before it
            }
        }
    }
    let dir = |s: &str| if s == "rx" { Dir::Rx } else { Dir::Tx };
    let num = |s: &str| s.parse::<f64>().unwrap();
    let byte = |s: &str| u8::from_str_radix(s.trim_start_matches("0x"), if s.starts_with("0x") { 16 } else { 10 }).unwrap();
    let channels = |s: &str| Channels::new(byte(s)).expect("a channel mask: 0 ..= 3");
    if cmds.first().map(String::as_str) != Some("init") {
        return Err("the first command must be init".into());
    }
    let mut out = vec![Line::Cmd(cmds[0].clone())];
    let mut d = Chip::init(m).map_err(|e| format!("init: {e}"))?;
    drain(d.bus, &mut out);
    for cmd in &cmds[1..] {
        out.push(Line::Cmd(cmd.clone()));
        let w: Vec<&str> = cmd.split(' ').collect();
        let ret = match (w[0], w.len()) {
            ("rate", 2) => d.on().uhd_set_rate(num(w[1])).map(Some),
            ("channels", 3) => d.on().set_channels(channels(w[1]), channels(w[2])).map(|_| None),
            ("freq", 3) => d.on().uhd_set_lo(dir(w[1]), num(w[2])).map(Some),
            ("gain", 4) => d.on().uhd_set_gain(dir(w[1]), w[2].parse().unwrap(), num(w[3])).map(Some),
            ("bandwidth", 3) => d.on().set_bandwidth(dir(w[1]), num(w[2])).map(Some),
            ("delays", 3) => d.on().set_delays(DataPortDelays::of_register(byte(w[1])), DataPortDelays::of_register(byte(w[2]))).map(|_| None),
            ("test", 2) => {
                let t = match w[1] {
                    "none" => Test::None,
                    "tone" => Test::Tone,
                    "prbs" => Test::Prbs,
                    "loopback" => Test::Loopback,
                    t => return Err(format!("test {t}")),
                };
                d.on().set_test(t).map(|_| None)
            }
            _ => return Err(format!("unknown command {cmd:?}")),
        }
        .map_err(|e| format!("{cmd}: {e}"))?;
        drain(d.bus, &mut out);
        out.extend(ret.map(Line::Ret));
    }
    Ok(out)
}

/// The Rust driver on the compared part of a scenario, and UHD's trace of
/// the same part.
fn rust_and_golden(name: &str) -> (Vec<Line>, Vec<Line>) {
    let golden = parse_trace(name);
    let cmds = commands(&golden);
    let n = compared(&cmds);
    let actual = run(&cmds[..n], &mut Mock::settled()).unwrap_or_else(|e| panic!("{name}: {e}"));
    (actual, first_commands(&golden, n).to_vec())
}

const UHD_ATTEN: [Line; 4] = [Line::W(0x073, 0), Line::W(0x074, 0), Line::W(0x075, 0), Line::W(0x076, 0)];
const OUR_ATTEN: [Line; 4] = [Line::W(0x073, 0x67), Line::W(0x074, 0x01), Line::W(0x075, 0x67), Line::W(0x076, 0x01)];

/// What the comparison knows at a difference: the command it is in, and
/// what each driver has written to each register so far.
struct Ctx {
    cmd: String,
    uhd: [Option<u8>; 1024],
    ours: [Option<u8>; 1024],
    /// Our last two lines.
    last: Vec<Line>,
    /// What each register read last, ours.
    read: [Option<u8>; 1024],
}

impl Ctx {
    fn new() -> Ctx {
        Ctx { cmd: String::new(), uhd: [None; 1024], ours: [None; 1024], last: Vec::new(), read: [None; 1024] }
    }

    fn see(&mut self, uhd: &[Line], ours: &[Line]) {
        self.last.extend_from_slice(ours);
        let n = self.last.len().saturating_sub(2);
        self.last.drain(..n);
        for (lines, theirs) in [(uhd, false), (ours, true)] {
            for l in lines {
                match l {
                    Line::Cmd(c) => self.cmd = c.clone(),
                    Line::W(r, v) => {
                        let regs = if theirs { &mut self.ours } else { &mut self.uhd };
                        regs[*r as usize] = Some(*v);
                    }
                    Line::R(r, v) if theirs => self.read[*r as usize] = Some(*v),
                    _ => {}
                }
            }
        }
    }

    /// Our write of `reg` with UHD's value | `or`, if UHD wrote it.
    fn w(&self, reg: u16, or: u8) -> Option<Line> {
        self.uhd[reg as usize].map(|v| Line::W(reg, v | or))
    }

    /// Ours holds another value in `reg` than UHD's.
    fn differs(&self, reg: u16) -> bool {
        self.uhd[reg as usize] != self.ours[reg as usize]
    }
}

/// An exception's test: given the context and the rest of UHD's trace and
/// of ours, the lines of each it accounts for.
type Matcher = fn(&Ctx, &[Line], &[Line]) -> Option<(usize, usize)>;

/// One way ours may differ from UHD 3.15's trace, by design (the driver's
/// module header, changes from UHD). `matches` is asked only where the two
/// traces differ, with the rest of each; it accounts for the next `k` lines
/// of UHD's and `m` lines of ours, or for nothing (None). Each one checks
/// its lines exactly: a value it does not name must equal UHD's.
struct Exception {
    name: &'static str,
    /// The accesses it changes.
    accesses: &'static str,
    /// Why, with the reference.
    reason: &'static str,
    matches: Matcher,
}

const EXCEPTIONS: &[Exception] = &[
    Exception {
        name: "init_tx_attenuation",
        accesses: "init: W 073..076 = 00 00 00 00 -> 67 01 67 01",
        reason: "UHD's initialize() writes 0 dB attenuation (its comment says 10 dB) and enters FDD with TX1 on: \
                 full power until a gain is set. Ours: the maximum, 359 x 0.25 dB = 89.75 dB (the driver's tx gain 0).",
        matches: |c, u, o| (c.cmd == "init" && u.starts_with(&UHD_ATTEN) && o.starts_with(&OUR_ATTEN)).then_some((4, 4)),
    },
    Exception {
        name: "init_rx_delay",
        accesses: "init: W 006 0f -> 09",
        reason: "the data port's rx clock/data delay: the measured eye's midpoint, data 9 at clock 0 \
                 (ad9361::RX_DELAYS), not UHD's 15, one step from the failing edge.",
        matches: |c, u, o| (c.cmd == "init" && u.first() == Some(&Line::W(0x006, 0x0F)) && o.first() == Some(&Line::W(0x006, 0x09))).then_some((1, 1)),
    },
    Exception {
        name: "tx_attenuation_latched",
        accesses: "tx gain: W 077 40, W 07c 40, W r a, W r+1 b -> W 077 00, W 07c 00, W r a, W r+1 b, W 07c 40 (r = 073 tx1, 075 tx2)",
        reason: "UHD 3.15 applies each byte of the 9-bit word as it is written (immediate update on): 0x0EF -> 0x100 \
                 passes 0x000, 0 dB attenuation. Ours latches both bytes and applies them together (ADI ad9361_set_tx_atten; \
                 UHD 6c8f24a9ca; UG-570 p. 55, UG-671 0x077[6], 0x07C[6]). Law: ad9361 tx_attenuation_changes_are_monotone_safe.",
        matches: |_, u, o| {
            let [Line::W(0x077, 0x40), Line::W(0x07C, 0x40), Line::W(r, a), Line::W(r1, b), ..] = *u else { return None };
            let ours = [Line::W(0x077, 0x00), Line::W(0x07C, 0x00), Line::W(r, a), Line::W(r1, b), Line::W(0x07C, 0x40)];
            ((r == 0x073 || r == 0x075) && r1 == r + 1 && o.starts_with(&ours)).then_some((4, 5))
        },
    },
    Exception {
        name: "calibration_chains_on",
        accesses: "TX quadrature calibration: W 002 tx|c0, W 003 rx|c0 before its W 169 c0, W 002 tx, W 003 rx after; \
                   tune()'s RF DC calibration: W 003 rx|c0 before its W 186, W 003 rx after its W 18b ad",
        reason: "a calibration observing through a chain that is off calibrates nothing: UHD's init and rate change \
                 calibrate with every chain on (setup_rates), UHD after 3.15 enables the rx chains around tune()'s RF DC \
                 calibration (2e56d3f858), the TX quadrature tone is measured in the rx path (UG-570 p. 13). UHD 3.15 \
                 runs init's TX quadrature calibration with the rx chains off, and our plan retunes with chains off \
                 (config.rs step 2). Law: device every_calibration_runs_in_alert_with_its_chains_on.",
        matches: |c, u, o| {
            // the registers with a chain off, each written with both on
            let on = |regs: &[u16]| -> Option<Vec<Line>> {
                regs.iter().filter(|&&r| c.uhd[r as usize].is_some_and(|v| v & 0xC0 != 0xC0)).map(|&r| c.w(r, 0xC0)).collect::<Option<_>>()
            };
            // before the TX quadrature calibration's first write
            if u.first() == Some(&Line::W(0x169, 0xC0)) {
                let lines = on(&[0x002, 0x003])?;
                return (!lines.is_empty() && o.starts_with(&lines)).then_some((0, lines.len()));
            }
            // before tune()'s RF DC calibration's first write
            if c.cmd.starts_with("freq rx ") && matches!(u.first(), Some(Line::W(0x186, _))) {
                let lines = on(&[0x003])?;
                return (!lines.is_empty() && o.starts_with(&lines)).then_some((0, lines.len()));
            }
            // back to UHD's values, where ours differs
            let back: Vec<Line> = [0x002, 0x003].into_iter().filter(|&r| c.differs(r)).map(|r| c.w(r, 0)).collect::<Option<_>>()?;
            (!back.is_empty() && o.starts_with(&back)).then_some((0, back.len()))
        },
    },
    Exception {
        name: "tx_quadrature_status",
        accesses: "after each TX quadrature calibration (W 016 10, R 016 00): R 0a7, R 0a8 (both 03 under `settled`)",
        reason: "the done bit says the calibration finished, not that it converged: 0x0A7 / 0x0A8 bits 1:0 do \
                 (UG-671 via ADI's ad9361_regs.h Tx1/Tx2 LO Conv, SSB Conv), and ADI's ad9361_tx_quad_calib reads them, \
                 searching the 32 RX NCO phases on a failure. UHD never reads them. The search itself never runs under \
                 `settled` (converged at once). Test: ad9361 tx_quadrature_convergence_is_read_and_searched_for.",
        matches: |c, _, o| {
            let done = [Line::W(0x016, 0x10), Line::R(0x016, 0x00)];
            (c.last == done && o.starts_with(&[Line::R(0x0A7, 0x03), Line::R(0x0A8, 0x03)])).then_some((0, 2))
        },
    },
    Exception {
        name: "rf_pll_rounded",
        accesses: "RF synthesizer words W 233 W 234 W 235 W 232 W 231 (tx: + 0x40): N = N_int x 8388593 + N_frac is UHD's + 1; \
                   then the LO a `freq` command returns: UHD's + one step (80 MHz / 8388593 / divider)",
        reason: "UHD 3.15 truncates the fraction, leaving the LO up to a step below the request; ours takes the nearest \
                 words, in exact integer arithmetic (UHD f24a30333c rounds too). Which of N, N + 1 is nearest the trace \
                 cannot say: law ad9361 rf_pll_words_are_the_nearest_to_the_request.",
        matches: |c, u, o| {
            let words = |t: &[Line]| -> Option<(u16, i64)> {
                let [Line::W(r0, f0), Line::W(r1, f1), Line::W(r2, f2), Line::W(r3, i1), Line::W(r4, i0), ..] = *t else { return None };
                ((r0 == 0x233 || r0 == 0x273) && [r1, r2, r3, r4] == [r0 + 1, r0 + 2, r0 - 1, r0 - 2])
                    .then_some((r0, (i64::from(i1) << 8 | i64::from(i0)) * 8_388_593 + (i64::from(f2) << 16 | i64::from(f1) << 8 | i64::from(f0))))
            };
            if let (Some((ru, nu)), Some((ro, no))) = (words(u), words(o)) {
                let frac = |t: &[Line]| if let [Line::W(_, a), Line::W(_, b), Line::W(_, c), ..] = *t { i64::from(c) << 16 | i64::from(b) << 8 | i64::from(a) } else { i64::MAX };
                return (ru == ro && no == nu + 1 && frac(o) < 8_388_593).then_some((5, 5));
            }
            // the LO reported, after words that differ
            let (Some(Line::Ret(a)), Some(Line::Ret(b))) = (u.first(), o.first()) else { return None };
            let tx = c.cmd.starts_with("freq tx ");
            if !tx && !c.cmd.starts_with("freq rx ") {
                return None;
            }
            let base: u16 = if tx { 0x271 } else { 0x231 };
            let k = c.ours[0x005]? >> if tx { 4 } else { 0 } & 0x0F;
            let step = 80e6 / 8_388_593.0 / f64::from(2u32 << k);
            ((base..base + 5).any(|r| c.differs(r)) && ((b - a) - step).abs() < 1e-6).then_some((1, 1))
        },
    },
    Exception {
        name: "rf_dc_on_port_or_table_change",
        accesses: "freq rx moving under 100 MHz across 1.3 GHz (gain table), 2.2 GHz (port C -> B) or 4 GHz (port B -> A, \
                   table): UHD's RF DC calibration block of tune() inserted where UHD has none, before its W 014 21: \
                   [W 003 rx|c0], W 186 W 187 W 188 (counts by band), W 185 20, W 18b 83, W 189 30, W 016 02, R 016 00, \
                   W 18b 8d, W 18b ad, [W 003 rx], W 169 cf",
        reason: "the RF DC offset results are kept per gain table row and separately for port A and ports B/C, and a \
                 B <-> C switch may require a rerun (UG-570 p. 12); UHD reruns only after a move of 100 MHz, leaving the \
                 other side's results. Test: ad9361 rf_dc_is_recalibrated_when_the_port_or_gain_table_changes.",
        matches: |c, _, o| {
            let lo: f64 = c.cmd.strip_prefix("freq rx ")?.parse().ok()?;
            let counts = if lo < 4e9 { [0x32, 0x24, 0x05] } else { [0x28, 0x34, 0x06] };
            let guard = c.uhd[0x003].is_some_and(|v| v & 0xC0 != 0xC0);
            let mut block = Vec::new();
            if guard {
                block.push(c.w(0x003, 0xC0)?);
            }
            block.extend([
                Line::W(0x186, counts[0]),
                Line::W(0x187, counts[1]),
                Line::W(0x188, counts[2]),
                Line::W(0x185, 0x20),
                Line::W(0x18B, 0x83),
                Line::W(0x189, 0x30),
                Line::W(0x016, 0x02),
                Line::R(0x016, 0x00),
                Line::W(0x18B, 0x8D),
                Line::W(0x18B, 0xAD),
            ]);
            if guard {
                block.push(c.w(0x003, 0)?);
            }
            block.push(Line::W(0x169, 0xCF));
            o.starts_with(&block).then_some((0, block.len()))
        },
    },
    Exception {
        name: "tx_quadrature_on_port_change",
        accesses: "freq tx moving under 100 MHz across 2.5 GHz (tx output port B <-> A) with a tx channel on: a TX \
                   quadrature calibration of both ports inserted where UHD has none, before its W 014 21: R 017 05, \
                   W 169 c0, per port W 004 and the calibration (W 016 10), the port restored, W 169 cf",
        reason: "the port now in use was not the one whose calibration was judged (only the port in use at the tx LO \
                 must converge; the other's result is recorded, not checked): UHD reruns only after a move of 100 MHz. \
                 Test: ad9361 a_tx_port_change_with_tx_on_recalibrates.",
        matches: |c, u, o| {
            c.cmd.strip_prefix("freq tx ")?;
            if u.first() == o.first() || o.first()? != &Line::R(0x017, 0x05) {
                return None;
            }
            let end = o.iter().position(|l| *l == Line::W(0x169, 0xCF))?;
            o[..end].contains(&Line::W(0x016, 0x10)).then_some((0, end + 1))
        },
    },
    Exception {
        name: "adc_setup_after_rx_bandwidth",
        accesses: "bandwidth rx: before its return, UHD's ADC setup inserted: R 1eb, R 1ec, R 1e6 (as just read), \
                   W 200 .. W 227; the words that depend only on the ADC clock (0x200 .. 0x206, 0x20e, 0x218 .. 0x227) \
                   equal UHD's last, the bandwidth's (0x207 .. 0x20d, 0x20f .. 0x217) are the same formula's for the new filter",
        reason: "about 40 ADC settings depend on the rx filter's bandwidth and calibrated R, C (UG-570 p. 11, Rx ADC \
                 setup); ADI reruns the setup after every bandwidth change (ad9361.c __ad9361_update_rf_bandwidth), UHD \
                 only at a rate change, for bandwidth = rate. The formula is UHD's (setup_adc, \
                 compared whole at every init and rate change). Test: ad9361 an_rx_bandwidth_change_sets_the_adc_up_for_the_new_filter.",
        matches: |c, u, o| {
            if !c.cmd.starts_with("bandwidth rx ") || !matches!(u.first(), Some(Line::Ret(_))) {
                return None;
            }
            let reads = [0x1EB, 0x1EC, 0x1E6].map(|r| c.read[r as usize].map(|v| Line::R(r, v)));
            if o.len() < 43 || reads.iter().zip(o).any(|(r, l)| r.as_ref() != Some(l)) {
                return None;
            }
            let bandwidth = |r: u16| (0x207..=0x20D).contains(&r) || (0x20F..=0x217).contains(&r);
            let ok = (0x200..0x228u16).zip(&o[3..43]).all(|(reg, l)| match *l {
                Line::W(r, v) => r == reg && (bandwidth(r) || c.uhd[r as usize] == Some(v)),
                _ => false,
            });
            ok.then_some((0, 43))
        },
    },
];

/// Where an exception was taken: its name and the lines of each trace.
#[derive(Clone, Debug, PartialEq)]
struct Use {
    name: &'static str,
    uhd: std::ops::Range<usize>,
    ours: std::ops::Range<usize>,
}

/// UHD's trace against ours: equal line for line, except where one of
/// `exceptions` accounts for a difference. The exceptions taken, or where
/// the traces first differ unexplained (the line number is UHD's).
fn compare_with(expected: &[Line], actual: &[Line], exceptions: &[Exception]) -> Result<Vec<Use>, String> {
    let (mut i, mut j) = (0, 0);
    let mut ctx = Ctx::new();
    let mut uses = Vec::new();
    while i < expected.len() || j < actual.len() {
        if i < expected.len() && j < actual.len() && expected[i] == actual[j] {
            ctx.see(&expected[i..=i], &actual[j..=j]);
            (i, j) = (i + 1, j + 1);
            continue;
        }
        let taken = exceptions.iter().find_map(|e| (e.matches)(&ctx, &expected[i..], &actual[j..]).filter(|&(k, m)| k + m > 0).map(|km| (e.name, km)));
        let Some((name, (k, m))) = taken else {
            let cmd = if ctx.cmd.is_empty() { "?" } else { ctx.cmd.as_str() };
            let show = |s: &[Line], n: usize| s.get(n..(n + 3).min(s.len())).unwrap_or(&[]).iter().map(|l| l.to_string()).collect::<Vec<_>>().join(", ");
            return Err(format!(
                "line {i} (in `{cmd}`): expected [{}], got [{}] (lengths {} and {})",
                show(expected, i),
                show(actual, j),
                expected.len(),
                actual.len()
            ));
        };
        ctx.see(&expected[i..i + k], &actual[j..j + m]);
        uses.push(Use { name, uhd: i..i + k, ours: j..j + m });
        (i, j) = (i + k, j + m);
    }
    Ok(uses)
}

/// `compare_with` the full exception list.
fn compare(expected: &[Line], actual: &[Line]) -> Result<Vec<Use>, String> {
    compare_with(expected, actual, EXCEPTIONS)
}

fn count(trace: &[Line], f: fn(&Line) -> bool) -> usize {
    trace.iter().filter(|l| f(l)).count()
}

/// Every scenario: the Rust driver against UHD's trace (the compared part)
/// and the exceptions taken, by name.
fn all_uses(exceptions: &[Exception]) -> Vec<(String, Result<Vec<Use>, String>)> {
    scenarios()
        .into_iter()
        .map(|(name, _)| {
            let (actual, golden) = rust_and_golden(&name);
            let r = compare_with(&golden, &actual, exceptions);
            (name, r)
        })
        .collect()
}

fn uses_of(uses: &[Use], name: &str) -> usize {
    uses.iter().filter(|u| u.name == name).count()
}

#[test]
fn rust_driver_does_what_uhd_does() {
    let scenarios = scenarios();
    // every trace belongs to a scenario of scenarios.txt, and is current
    let mut traces: Vec<String> = std::fs::read_dir(dir())
        .unwrap()
        .filter_map(|e| e.unwrap().file_name().to_str()?.strip_suffix(".trace").map(String::from))
        .collect();
    traces.sort();
    let mut names: Vec<String> = scenarios.iter().map(|s| s.0.clone()).collect();
    names.sort();
    assert_eq!(traces, names, "traces and scenarios.txt differ: run generate.sh");

    let mut failures = Vec::new();
    let mut totals = vec![0; EXCEPTIONS.len()];
    print!("{:<18} {:>5} {:>7} {:>6} {:>6} {:>8}", "scenario", "cmds", "writes", "reads", "waits", "packets");
    for e in EXCEPTIONS {
        print!(" {}", e.name);
    }
    println!();
    for (name, cmds) in &scenarios {
        let golden = parse_trace(name);
        assert_eq!(&commands(&golden), cmds, "{name}: trace not current with scenarios.txt: run generate.sh");
        let writes = count(&golden, |l| matches!(l, Line::W(..)));
        assert!(writes > 2000, "{name}: only {writes} writes: a vacuous trace");
        let n = compared(cmds);
        let golden = first_commands(&golden, n).to_vec();
        let mut m = Mock::settled();
        let actual = run(&cmds[..n], &mut m);
        // command packets a binding sends (before splitting at 126 operations);
        // UHD's driver makes one bus round trip per access
        let packets = m.round_trips;
        print!(
            "{name:<18} {:>5} {writes:>7} {:>6} {:>6} {packets:>8}",
            cmds.len(),
            count(&golden, |l| matches!(l, Line::R(..))),
            count(&golden, |l| matches!(l, Line::S(..)))
        );
        match actual.and_then(|actual| compare(&golden, &actual)) {
            Ok(uses) => {
                for (k, e) in EXCEPTIONS.iter().enumerate() {
                    let n = uses_of(&uses, e.name);
                    totals[k] += n;
                    print!(" {n:>w$}", w = e.name.len());
                }
                // each init: its attenuation and its rx delay, once
                for e in ["init_tx_attenuation", "init_rx_delay"] {
                    if uses_of(&uses, e) != 1 {
                        failures.push(format!("{name}: {e} taken {} times, not once (in init)", uses_of(&uses, e)));
                    }
                }
                // every tx gain write of UHD's is latched in ours
                let uhd_tx_gains = count(&golden, |l| *l == Line::W(0x07C, 0x40));
                if uses_of(&uses, "tx_attenuation_latched") != uhd_tx_gains {
                    failures.push(format!("{name}: {uhd_tx_gains} tx gain writes, {} latched", uses_of(&uses, "tx_attenuation_latched")));
                }
            }
            Err(e) => failures.push(format!("{name}: {e}")),
        }
        println!();
    }
    assert!(failures.is_empty(), "\n{}", failures.join("\n"));
    // no exception is dead weight: each is taken somewhere
    for (e, n) in EXCEPTIONS.iter().zip(&totals) {
        assert!(*n > 0, "exception {} is never taken", e.name);
    }
}

#[test]
fn the_exceptions_are_documented_and_each_is_needed() {
    for e in EXCEPTIONS {
        assert!(!e.accesses.is_empty() && e.reason.len() > 40, "{}: say which accesses and why", e.name);
    }
    let names: Vec<&str> = EXCEPTIONS.iter().map(|e| e.name).collect();
    let mut unique = names.clone();
    unique.sort();
    unique.dedup();
    assert_eq!(unique.len(), names.len(), "{names:?}");
    // with all of them every scenario matches; without any one, some
    // scenario differs from UHD, at an access that exception names
    assert!(all_uses(EXCEPTIONS).iter().all(|(_, r)| r.is_ok()));
    for (k, e) in EXCEPTIONS.iter().enumerate() {
        let without: Vec<Exception> = EXCEPTIONS
            .iter()
            .enumerate()
            .filter(|&(i, _)| i != k)
            .map(|(_, x)| Exception { name: x.name, accesses: x.accesses, reason: x.reason, matches: x.matches })
            .collect();
        let failed = all_uses(&without).into_iter().filter(|(_, r)| r.is_err()).count();
        assert!(failed > 0, "without {} every scenario still matches: the exception is not needed", e.name);
    }
    // and with none at all, the first difference is the first exception's
    let (actual, golden) = rust_and_golden("init");
    let e = compare_with(&golden, &actual, &[]).unwrap_err();
    assert!(e.contains("(in `init`)"), "{e}");
}

/// The UHD lines inside exceptions that accept a range of values (none
/// yet but `rf_pll_rounded`): a change there may be accepted.
fn tolerant(uses: &[Use]) -> Vec<std::ops::Range<usize>> {
    uses.iter().filter(|u| TOLERANT.contains(&u.name)).map(|u| u.uhd.clone()).collect()
}

const TOLERANT: &[&str] = &["rf_pll_rounded"];

#[test]
fn every_changed_access_is_caught() {
    // a value changed in any line of the golden trace (write, read, wait,
    // return) fails the comparison: at that line, or at the start of the
    // exception that holds it
    let (actual, expected) = rust_and_golden("b210_30m72_2r2t");
    let uses = compare(&expected, &actual).unwrap();
    let skip = tolerant(&uses);
    let mut tried = 0;
    for i in (0..expected.len()).step_by(37) {
        if skip.iter().any(|r| r.contains(&i)) {
            continue;
        }
        let mut bad = expected.clone();
        bad[i] = match &bad[i] {
            Line::W(r, v) => Line::W(*r, v ^ 0x01),
            Line::R(r, v) => Line::R(*r, v ^ 0x80),
            Line::S(us) => Line::S(us + 1),
            Line::Ret(v) => Line::Ret(v + 1e-6),
            Line::Cmd(_) => continue,
        };
        let at = uses.iter().find(|u| u.uhd.contains(&i)).map_or(i, |u| u.uhd.start);
        let e = compare(&bad, &actual).expect_err("a changed line passed");
        assert!(e.starts_with(&format!("line {at} ")), "{i}: {e}");
        tried += 1;
    }
    assert!(tried > 100);
}

#[test]
fn a_dropped_added_or_swapped_write_is_caught() {
    let (actual, expected) = rust_and_golden("b210_61m44_1r1t");
    compare(&expected, &actual).unwrap();
    let writes: Vec<usize> = (0..expected.len()).filter(|&i| matches!(expected[i], Line::W(..))).collect();
    for &i in writes.iter().step_by(211) {
        let mut dropped = expected.clone();
        dropped.remove(i);
        assert!(compare(&dropped, &actual).is_err(), "dropped {i}");
        let mut added = expected.clone();
        added.insert(i, expected[i].clone());
        assert!(compare(&added, &actual).is_err(), "added {i}");
        if let Some(j) = (i + 1..expected.len()).find(|&j| matches!(expected[j], Line::W(..)) && expected[j] != expected[i]) {
            let mut swapped = expected.clone();
            swapped.swap(i, j);
            assert!(compare(&swapped, &actual).is_err(), "swapped {i} {j}");
        }
    }
}

#[test]
fn the_moved_rate_bands_are_compared_up_to_their_rate_command() {
    // which scenarios are cut, and where; init and the scenarios at 30.72 and
    // 61.44 MS/s are compared whole
    let cut: Vec<(String, usize, usize)> = scenarios()
        .into_iter()
        .filter(|(_, cmds)| compared(cmds) < cmds.len())
        .map(|(name, cmds)| (name, compared(&cmds), cmds.len()))
        .collect();
    assert_eq!(cut, [("b210_1m".to_string(), 1, 9), ("rates".into(), 1, 22), ("bandwidths".into(), 17, 20)]);
    // negative control: the full scenarios differ from UHD there, so the cut
    // is needed and not hiding anything before it
    let full = |name: &str| {
        let golden = parse_trace(name);
        run(&commands(&golden), &mut Mock::settled()).and_then(|actual| compare(&golden, &actual))
    };
    assert!(full("b210_1m").unwrap_err().contains("(in `rate 1e6`)"));
    assert!(full("bandwidths").unwrap_err().contains("(in `rate 1e6`)"));
    assert!(full("rates").unwrap_err().starts_with("rate 220e3: "), "below the minimum rate");
    assert!(moved_band(56e6) && !moved_band(50e6) && !moved_band(61.44e6) && !moved_band(30.72e6));
}

#[test]
fn another_read_rule_changes_the_writes() {
    // the traces depend on what the reads return: the same scenario with the
    // rx filter's C read one higher no longer matches UHD's trace
    let golden = parse_trace("bandwidths");
    let cmds = commands(&golden);
    let n = compared(&cmds);
    let golden = first_commands(&golden, n);
    let mut shifted = Mock::new(|reg, regs| if reg == 0x1EC { mock::settled(reg, regs) + 1 } else { mock::settled(reg, regs) });
    let actual = run(&cmds[..n], &mut shifted).unwrap();
    let e = compare(golden, &actual).expect_err("a different chip gave UHD's trace");
    assert!(e.contains("R 1ec"), "{e}");
}
