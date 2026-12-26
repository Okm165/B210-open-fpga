// SPDX-License-Identifier: GPL-3.0-or-later

//! Transmit a complex tone through the RF TX port and measure what the RX
//! antenna receives, at each rx gain: the one stage the digital loopback
//! (`b210 loop-test`) does not reach.
//!
//! What it proves, and what it needs:
//! - The TX chain (FPGA → AD9361 DAC → RF) actually radiates: with the two
//!   ports coupled (one antenna on TX/RX, or a cable), the tone appears on rx
//!   at the transmitted frequency.
//! - The rx gain index moves a *known* signal: the level steps with the gain,
//!   unlike an empty channel, whose floor hides gains below about 45 dB
//!   (docs/DESIGN.md, Configuration).
//! - The two LOs agree: the tone's frequency offset from nominal is their
//!   difference (same 40 MHz reference, so it is small).
//!
//! Usage: rf_tone CONFIG.toml [gains]   (default gains 20,30,40,50,60,70)
//! The config needs rx ch0 and tx ch0 (ch1, if given, is left off); the burst
//! is -10 dBFS at +1 MHz, so it is 1 MHz away from DC and inside the band.
//! The transmitter runs at whatever attenuation the config's tx gain sets:
//! the example config's 60 dB is 29.75 dB of attenuation, about -25 dBm.

use anyhow::{bail, Context, Result};
use b210::board::Board;
use b210::config::Config;
use b210::dsp::TestTone;
use b210::proto::{Channels, Format};
use b210::quality;
use b210::regs::{self, rx_source};
use b210::stream::{self, Check, Shape};
use b210::usb::DEPTH_MS_DEFAULT;
use std::time::{Duration, Instant};

/// The complex amplitude of a tone at `f` in interleaved I/Q samples, in
/// codes: |sum x[n] e^(-j2 pi f n / rate)| / n. A complex exponential of
/// amplitude A gives A, so the level is 20 log10(A / 2048) dBFS, whether or
/// not the tone stands 30 dB above the floor (quality::analyze's criterion
/// for calling it a tone at all).
fn amplitude(iq: &[i16], rate: f64, f: f64) -> f64 {
    let (mut re, mut im) = (0.0f64, 0.0f64);
    let dphi = -2.0 * std::f64::consts::PI * f / rate;
    let (mut c, mut s) = (1.0f64, 0.0f64);
    for p in iq.as_chunks::<2>().0 {
        let (i, q) = (p[0] as f64, p[1] as f64);
        re += i * c - q * s;
        im += i * s + q * c;
        let (c2, s2) = (c * dphi.cos() - s * dphi.sin(), c * dphi.sin() + s * dphi.cos());
        c = c2 / (c2 * c2 + s2 * s2).sqrt(); // renormalise against drift
        s = s2 / (c2 * c2 + s2 * s2).sqrt();
    }
    (re * re + im * im).sqrt() / (iq.len() / 2) as f64
}

/// Seconds of rx per gain; the tx burst and the lead the rx waits after it is
/// scheduled, so the tone is already flowing when the capture starts: a burst
/// that starts inside the capture would make the coherent level depend on
/// where it landed.
const CAPTURE_S: f64 = 0.2;
const BURST_S: f64 = CAPTURE_S + 1.0;
/// Long enough that the FPGA's tx ring is full when the burst's first tick
/// comes: a shorter lead lets the stream underflow at the start, which puts a
/// gap in the tone the correlator then averages over.
const LEAD: f64 = 0.3;
/// The tone: 1 MHz from DC, 10 dB below full scale at the DAC.
const TONE_HZ: f64 = 1e6;
const TONE_DBFS: f64 = -10.0;

/// The configuration this run applies, from a config's text, and what to
/// say of it. The run measures tx ch0 on rx ch0: a config with ch1 too (the
/// configuration reference has both each way) is applied with ch1 off on
/// both sides, so one reference serves every example.
fn plan(text: &str) -> Result<(Config, Vec<String>)> {
    let mut base = Config::parse(text)?;
    let (Some(rx), Some(tx)) = (base.rx.as_mut(), base.tx.as_mut()) else {
        bail!("the config needs an [rx] and a [tx] section, each with ch0: rf_tone sends on tx ch0 and measures rx ch0")
    };
    let (Some(_), Some(t)) = (rx.ch0.as_ref(), tx.ch0.as_ref()) else {
        bail!("the config needs rx ch0 and tx ch0: rf_tone sends on tx ch0 and measures rx ch0")
    };
    let mut notes = Vec::new();
    if rx.lo_hz != tx.lo_hz {
        notes.push(format!("note: rx and tx LO differ, so the tone appears at +{:.3} MHz + (rx LO - tx LO)", TONE_HZ / 1e6));
    }
    notes.push(format!("tx gain {:.2} dB (attenuation {:.2} dB)", t.gain_db, 89.75 - t.gain_db));
    if rx.ch1.take().is_some() | tx.ch1.take().is_some() {
        notes.push("note: ch1 left off on rx and tx: the run measures tx ch0 on rx ch0".into());
    }
    Ok((base, notes))
}

fn main() -> Result<()> {
    // the build identity scripts/usage.sh checks
    if std::env::args().nth(1).as_deref() == Some("--version") {
        println!("rf_tone {}", b210::VERSION);
        return Ok(());
    }
    let mut args = std::env::args().skip(1);
    let path = args.next().context("usage: rf_tone CONFIG.toml [gains] [out-prefix]")?;
    // an optional prefix: the capture of each gain is written as PREFIX.raw
    // (+ SigMF metadata), so the spectra can be inspected with b210-plot

    let gains: Vec<f64> = match args.next() {
        Some(list) => list.split(',').map(|g| g.trim().parse().with_context(|| format!("gain {g}"))).collect::<Result<_>>()?,
        None => vec![20.0, 30.0, 40.0, 50.0, 60.0, 70.0],
    };
    let out = args.next();
    let text = std::fs::read_to_string(&path).with_context(|| path.clone())?;
    let (base, notes) = plan(&text).with_context(|| path.clone())?;
    for n in notes {
        println!("{n}");
    }

    let board = Board::open(DEPTH_MS_DEFAULT)?;
    for w in board.warnings() {
        eprintln!("b210: warning: {w}");
    }
    let mut radio = board.bring_up().map_err(|(e, _)| e)?;
    let s = Shape::new(Format::Sc12, Channels::CH0).expect("one channel");
    // peak: the strongest component outside DC, a TONE (30 dB over the
    // floor bin) or not; "over" is how far its bin stands over the floor
    println!("{:>6}  {:>10}  {:>9}  {:>7}   {:>9}  {:>9}  {:>7}", "rx dB", "+1MHz dBFS", "rms dBFS",
             "clipped", "peak dBFS", "peak MHz", "over dB");
    let mut tone_db: Vec<(f64, f64)> = Vec::new();
    let mut acks = 0;
    for (k, g) in gains.iter().copied().enumerate() {
        let mut cfg = base.clone();
        if let Some(ch) = cfg.rx.as_mut().and_then(|r| r.ch0.as_mut()) { ch.gain_db = g; }
        // every gain from a fresh bring-up, as the first
        if k > 0 {
            radio.restart()?;
        }
        radio.apply(&cfg)?;
        if let Some(retry) = radio.tx_quadrature_retry() {
            println!("note: {retry}");
        }
        // the rate reached, from the chip's registers (the FPGA's count is
        // whole kS/s): what the metadata records; the count checks the clock
        let rate = radio.configured_rate()?;
        let (mut rx, mut tx) = radio.split();
        regs::settled_rate(&mut rx, rate)?;
        s.check_bus_full_duplex(rate)?;
        let at = regs::now(&mut rx)? + (LEAD * rate) as u64;
        let n = (BURST_S * rate) as u64;
        // before the burst: its counters (tx bursts, ends) are part of the run
        let before = regs::counters(&mut rx)?;
        let tone = TestTone::new(TONE_HZ, rate, TONE_DBFS);
        let mut check = Check::default();
        check.check_values = false;
        let mut iq = Vec::with_capacity((CAPTURE_S * rate * 2.0) as usize);
        let begin = Instant::now();
        let (rx_result, tx_result) = std::thread::scope(|scope| {
            let sender = scope.spawn(move || {
                tx.send(stream::burst(s, at, n, |i, k| tone.value(i, k)), Duration::from_secs_f64(LEAD))
            });
            // the burst is scheduled LEAD ahead: wait until it is flowing, so
            // the whole capture holds the tone
            std::thread::sleep(Duration::from_secs_f64(LEAD + 0.15));
            let r = rx.stream(s, rx_source::RADIO).and_then(|run| run.run(&mut check, &|_t| [0i16; 4], |packet, _| {
                if let Some((_, v)) = packet { iq.extend_from_slice(v.as_slice()); }
                Ok(begin.elapsed().as_secs_f64() >= CAPTURE_S)
            }));
            (r, sender.join().expect("tx thread"))
        });
        rx_result?;
        let packets = tx_result?;
        // the burst was handed over with its last samples still buffered: its
        // ack comes when they have played (and the next restart would cut
        // them off unacknowledged)
        regs::wait_until(&mut rx, at + n, rate)?;
        if let Some(prefix) = &out {
            let path = b210::capture::channel_path(std::path::Path::new(prefix), 0);
            let bytes: Vec<u8> = iq.iter().flat_map(|v| b210::capture::to_file(*v).to_le_bytes()).collect();
            std::fs::write(&path, bytes)?;
            let b210 = b210::capture::B210 { channel: 0, source: "radio".to_string(), chip_test: None,
                format: Format::Sc12.to_string(), adc_bits: b210::capture::ADC_BITS, lost: check.lost, gain_db: None,
                bandwidth_hz: None };
            b210::capture::write_meta(&path, &b210::capture::Meta { rate_hz: Some(rate), lo_hz: None, start_unix_s: None,
                hw: None, b210: Some(b210) })?;
        }
        let after = regs::counters(&mut rx)?;
        let moved: Vec<String> = b210::regs::COUNTER_NAMES.iter().zip(before.iter().zip(after.iter()))
            .filter(|(_, (a, b))| a != b).map(|(n, (a, b))| format!("{n} +{}", b.wrapping_sub(*a))).collect();
        if !moved.is_empty() { println!("  counters moved: {}", moved.join(", ")); }
        acks += after[4].wrapping_sub(before[4]);
        let r = quality::analyze(&iq, rate, 16_384).context("empty capture")?;
        let l = &r.level;
        let tone = b210::dsp::dbfs(amplitude(&iq, rate, TONE_HZ).powi(2));
        let peak = r.strongest;
        println!("{:>6.0}  {:>10.2}  {:>9.2}  {:>7.4}%   {:>9.2}  {:>+9.3}  {:>7.1}",
                 g, tone, l.rms_dbfs, 100.0 * l.clipped_fraction, peak.dbfs, peak.freq / 1e6, peak.over_floor_db.unwrap_or(f64::NAN));
        // said once, for the first gain: every stream gets the same answer
        if let (Some(w), true) = (&check.not_realtime, tone_db.is_empty()) {
            eprintln!("b210: warning: {w}");
        }
        if !check.clean() {
            println!("  the rx stream was not clean: lost {}, bad values {}, bad headers {}, bad transfers {}",
                     check.lost, check.bad_values, check.bad_headers, check.bad_transfers);
        }
        println!("  {packets} tx packets, {:.0} ms", 1e3 * begin.elapsed().as_secs_f64());
        tone_db.push((g, tone));
    }
    // the transmitter muted, or the chip held in reset; a failure said
    radio.close()?;
    // every burst played whole, or not: the counts above add up to this
    println!("{acks} of {} bursts acknowledged (BURST_ACK: played to their end without a gap)", gains.len());
    // A known tone steps with the gain (about 1 dB per dB, the gain table's
    // calibration); a flat column means the tone never reached the ADC (no
    // coupling, wrong port, or TX off). Only levels above -100 dBFS are the
    // tone: below that the correlator measures the receiver's own floor.
    let seen: Vec<(f64, f64)> = tone_db.iter().copied().filter(|(_, v)| v.is_finite() && *v > -100.0).collect();
    match (seen.first(), seen.last()) {
        (Some(&(g0, l0)), Some(&(g1, l1))) if seen.len() >= 2 => println!(
            "tone {l0:.2} dBFS at {g0:.0} dB and {l1:.2} dBFS at {g1:.0} dB: {:.2} dB per dB of gain",
            (l1 - l0) / (g1 - g0)),
        _ => println!("no tone above -100 dBFS at any gain: nothing coupled from TX to RX"),
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The README's command runs rf_tone on the configuration reference,
    /// two channels each way (it was refused): ch0 of each is used, ch1
    /// left off, and the note says so.
    #[test]
    fn the_reference_config_is_taken_on_ch0() {
        let (cfg, notes) = plan(include_str!("config.toml")).unwrap();
        let (rx, tx) = (cfg.rx.as_ref().unwrap(), cfg.tx.as_ref().unwrap());
        assert!(rx.ch0.is_some() && tx.ch0.is_some() && rx.ch1.is_none() && tx.ch1.is_none());
        assert!(notes.iter().any(|n| n.contains("ch1")), "{notes:?}");
        // one channel each way already: nothing to leave off
        let one = "rate_hz = 30.72e6\n[rx]\nlo_hz = 2.45e9\nbandwidth_hz = 20e6\nch0 = { gain_db = 60 }\n\
                   [tx]\nlo_hz = 2.45e9\nbandwidth_hz = 20e6\nch0 = { gain_db = 60 }\n";
        let (_, notes) = plan(one).unwrap();
        assert!(notes.iter().all(|n| !n.contains("ch1")), "{notes:?}");
        // no tx ch0, or no rx: refused, saying what is needed
        let e = plan("rate_hz = 30.72e6\n[rx]\nlo_hz = 2.45e9\nbandwidth_hz = 20e6\nch0 = { gain_db = 60 }\n").unwrap_err();
        assert!(e.to_string().contains("[tx]") && e.to_string().contains("ch0"), "{e}");
    }
}
