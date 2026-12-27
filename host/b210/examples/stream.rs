// SPDX-License-Identifier: GPL-3.0-or-later

//! A minimal end-to-end client: open the board, bring the AD9361 up, apply
//! a configuration, stream the antenna for N seconds, and print the level
//! and the stream's audit. It makes the same calls as the `b210` binary,
//! in the order the hardware requires:
//!
//!   Board::open          the interface, its link checked (USB 3)
//!   Board::bring_up      RESETB pulse, product id, every AD9361 calibration
//!   Radio::apply         only the differences from the chip's state
//!   Rx::stream           rx source = the radio, transfers queued, START
//!   RxStream::run        packet checks, the callback; STOP at the end
//!
//! Every value closes what it opened when dropped, on every path: the
//! stream stops the FPGA's rx and reads its endpoint empty, the radio
//! mutes its transmitter. Ctrl-C ends the stream as its time does.
//!
//! Run it from `host/` (the first argument is a config, the second the
//! seconds to stream):
//!
//!   cargo run --release --example stream -- b210/examples/config.toml 5
//!
//! The callback receives each packet's interleaved I/Q (I0 Q0, or
//! I0 Q0 I1 Q1 per sample time), 12-bit codes in i16. `Check` is the audit
//! every tool prints: packets, sample times, lost, bad values, bad headers,
//! overflow flags; `clean()` is the gate.

use anyhow::{bail, Context, Result};
use b210::board::{self, Board};
use b210::config::RadioConfig;
use b210::proto::Format;
use b210::regs::RxSource;
use b210::stream::{self, Check, Shape};
use b210::usb::DEPTH_MS_DEFAULT;
use std::time::Instant;

fn main() -> Result<()> {
    // the build identity scripts/usage.sh checks
    if std::env::args().nth(1).as_deref() == Some("--version") {
        println!("stream {}", b210::VERSION);
        return Ok(());
    }
    let mut args = std::env::args().skip(1);
    let config = args.next().unwrap_or_else(|| "b210/examples/config.toml".into());
    let seconds: f64 = match args.next() {
        Some(s) => s.parse().with_context(|| format!("seconds {s}"))?,
        None => 3.0,
    };
    let text = std::fs::read_to_string(&config).with_context(|| config.clone())?;
    let cfg = RadioConfig::parse(&text).with_context(|| config)?;

    // the stream's shape: sc12, the channels the applied direction enables
    // (one channel is channel 0); none is no stream
    let Some(s) = b210::sample::StreamChannels::of(cfg.chains().rx).map(|c| Shape::new(Format::Sc12, c)) else {
        bail!("the configuration has no [rx] section");
    };
    let board = Board::open(DEPTH_MS_DEFAULT)?;
    for w in board.warnings() {
        eprintln!("b210: warning: {w}");
    }
    let mut radio = board.bring_up().map_err(|(e, _)| e)?;
    radio.apply(&cfg)?;

    // the same checks every command makes
    let mut rx = radio.rx();
    let rate = board::settled_rate(&mut rx, cfg.rate().as_f64())?;
    s.check_bus(rate)?;
    println!("{:.3} MS/s, {} channel(s), {seconds} s", rate / 1e6, s.count());

    let nv = 2 * s.count();
    // the sums quality.rs uses: n, I, Q and |x|^2, so the level is the same
    // DC-removed rms every tool prints, not a raw one
    let (mut si, mut sq, mut sum) = (vec![0f64; s.count()], vec![0f64; s.count()], vec![0f64; s.count()]);
    let mut check = Check::default();
    check.check_values = false; // the radio has no closed form to compare against
    let begin = Instant::now();
    let expect = |_t: u64| [0i16; 4];
    let streamed = rx.stream(s, RxSource::Radio)?.stop_on(stream::sigint()).run(
        &mut check, &expect,
        |packet, _| {
            if let Some((_, v)) = packet {
                for frame in v.chunks(nv) {
                    for (ch, p) in frame.as_chunks::<2>().0.iter().enumerate() {
                        let (i, q) = (p[0] as f64, p[1] as f64);
                        si[ch] += i;
                        sq[ch] += q;
                        sum[ch] += i * i + q * q;
                    }
                }
            }
            Ok(begin.elapsed().as_secs_f64() >= seconds)
        },
    )?;

    let frames = check.sample_times.max(1) as f64;
    for ch in 0..s.count() {
        // the DC-removed power, as quality.rs computes it: E[x^2] - E[x]^2
        let (di, dq) = (si[ch] / frames, sq[ch] / frames);
        let rms = ((sum[ch] / frames - di * di - dq * dq).max(0.0)).sqrt().max(1e-12);
        println!("ch{ch}: rms {:.1} dBFS (DC removed), DC {di:+.2}/{dq:+.2} codes",
                 20.0 * (rms / b210::sample::FULL_SCALE).log10());
    }
    println!("{} sample times in {streamed:.2} s; lost {}, bad values {}, bad headers {}, bad transfers {}, overflow flags {}",
             check.sample_times, check.lost, check.bad_values, check.bad_headers, check.bad_transfers, check.overflow_flags);
    if let Some(t) = check.loss_timing(rate) { println!("{t}"); }
    if let Some(w) = &check.not_realtime { eprintln!("warning: {w}"); }
    if !check.clean() {
        bail!("the stream was not clean");
    }
    Ok(())
}
