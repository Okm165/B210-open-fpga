// SPDX-License-Identifier: GPL-3.0-or-later
//
// b210-plot - one channel of a capture, analysed and drawn in the terminal.
//
//   b210-plot cap_ch0.raw                          # every view
//   b210-plot cap_ch0.raw --view report            # the numbers and findings
//   b210-plot cap_ch0.raw --view spectrum --lo -1e6 --hi 1e6   # zoom: the FFT
//                                                  # grows so the band has bins
//   b210-plot cap_ch1.raw --view time,iq --t0 0.5  # waveform at 0.5 s
//   b210-plot cap_ch0.raw --png out/radio --sheet  # the views as PNG images:
//                                                  # out/radio_spectrum.png, _waterfall,
//                                                  # _time, _hist, _iq, and one composed
//                                                  # out/radio_sheet.png (report stays text)
//   b210-plot cap_ch0.raw --config zoom.toml       # settings kept in a file,
//                                                  # keys = flag names; flags win
//
// The file is one channel of interleaved i16 I, Q as written by `b210
// capture` (12-bit codes left-justified); its SigMF metadata `<stem>.sigmf-meta`
// gives the rate (--rate overrides it, and is needed for a file without
// one) and how many bits are significant: every analysis works in 12-bit
// codes. A bare file without metadata is read as 12-bit codes as it is.
// All levels are dBFS: 0 dBFS is a full-scale complex tone, |I + jQ| =
// 2048 codes (b210::dsp).
//
// Memory: only the selected interval (t0/t1) is read, never the whole
// channel, and --view report alone streams it (quality::analyze_file_range):
// a report on a 233 MB file peaks at 3.3 MB. The other views hold their
// interval, since they draw its samples.
//
// Views (--view takes a comma list):
//   report     level, DC, I/Q balance, tone SNR/SINAD/SFDR/ENOB, noise floor,
//              spurs, and findings with causes (b210::quality)
//   spectrum   two-sided power spectrum, -rate/2 .. +rate/2, dBFS per bin,
//              peak hold per column so a narrow tone is never lost
//   waterfall  the spectrum against time, one row per slice of the interval
//   time       I and Q against time over --span seconds (default: a cycle of
//              the signal's highest frequency over 8 dot columns; a span
//              too long for 2 says ALIASED), per-column min..max
//   hist       distribution of the I and Q codes: clipping, DC, missing codes
//   iq         I against Q (constellation): circle, ellipse, line or blob
//
// The drawing is braille (2 x 4 dots per character cell) with labelled
// axes; --width/--height are in cells.

use anyhow::{bail, Context, Result};
use b210::sample::{self, Code12, Codes};
use b210::{capture, dsp, quality};
use clap::{Args, Parser, ValueEnum};
use serde::Deserialize;
use std::path::PathBuf;

const FS: f64 = sample::FULL_SCALE;

/// The line b210-plot prints for a file whose capture lost sample times: the
/// record is two or more stretches laid end to end, so every spectrum and
/// level in it is a diagnostic of the data, not a measurement of the input.
/// What the metadata says of the recording, for the header line: the
/// b210 fields, or that a file from elsewhere is read at its top 12 bits.
fn meta_text(m: &capture::Meta) -> String {
    let lo = m.lo_hz.map_or(String::new(), |f| format!(", LO {}", b210::units::hz(f)));
    let cut = if m.lossless() { "" } else { "; 16-bit values: the top 12 bits analysed" };
    match &m.b210 {
        Some(b) => format!(", channel {}, source {}{}{lo}{}{}", b.channel, b.source,
                           b.chip_test.as_ref().map_or(String::new(), |t| format!(" (the AD9361's test mode {t})")),
                           b.gain_db.map_or(String::new(), |g| format!(", gain {}", b210::units::quantity(g, "dB"))),
                           b.bandwidth_hz.map_or(String::new(), |w| format!(", bandwidth {}", b210::units::hz(w)))) + cut,
        None => format!("{lo}; not a b210 recording{cut}"),
    }
}

fn splice_note(meta: Option<&capture::Meta>) -> Option<String> {
    let lost = meta?.lost();
    (lost > 0).then(|| format!("SPLICE: its capture lost {lost} sample times, so the record is not \
                                continuous; spectra and levels below are a diagnostic, not a measurement"))
}

#[derive(Clone, Copy, Debug, PartialEq, ValueEnum, Deserialize)]
#[serde(rename_all = "lowercase")]
enum View { All, Report, Spectrum, Waterfall, Time, Hist, Iq }

#[derive(Parser)]
#[command(name = "b210-plot", version = b210::VERSION, about = "Analyse and draw one channel of a b210 capture")]
struct Cli {
    /// one channel, interleaved i16 I, Q (`b210 capture` writes PREFIX_chN.raw)
    file: PathBuf,
    /// a TOML file of settings, keyed exactly like the flags below
    /// (`fft = 65536`, `lo = -2e6`, `view = ["report", "spectrum"]`); a flag
    /// given on the command line overrides the file's value for that key
    #[arg(long)]
    config: Option<PathBuf>,
    #[command(flatten)]
    settings: Settings,
}

/// Every setting, as a flag and as a key of the --config file: one struct,
/// one name each, so the two can never drift apart. Every field is optional
/// here; `Plot::from` applies the defaults after the file and the flags are
/// merged.
#[derive(Args, Deserialize, Default, Clone, Debug, PartialEq)]
#[serde(deny_unknown_fields)]
struct Settings {
    /// sample rate, Hz [default: core:sample_rate of the capture's .sigmf-meta]
    #[arg(long)]
    rate: Option<f64>,
    /// views to show, comma separated [default: all]
    #[arg(long, value_enum, value_delimiter = ',')]
    view: Option<Vec<View>>,
    /// FFT points per segment, a power of two [default: 4096, or what a
    /// --lo/--hi zoom needs for 4 bins per plotted dot]
    #[arg(long)]
    fft: Option<usize>,
    /// lowest frequency shown, Hz, may be negative [default: -rate/2]
    #[arg(long, allow_hyphen_values = true)]
    lo: Option<f64>,
    /// highest frequency shown, Hz [default: +rate/2]
    #[arg(long, allow_hyphen_values = true)]
    hi: Option<f64>,
    /// top of the dB axis, dBFS [default: 0]
    #[arg(long, allow_hyphen_values = true)]
    top_db: Option<f64>,
    /// dB from the top of the axis to its bottom [default: 110]
    #[arg(long)]
    range_db: Option<f64>,
    /// start of the analysed interval, s [default: 0]
    #[arg(long)]
    t0: Option<f64>,
    /// end of the analysed interval, s [default: end of file]
    #[arg(long)]
    t1: Option<f64>,
    /// window of the time view, s, from --t0 [default: a cycle of the
    /// signal's highest frequency over 8 dot columns; 100e-6 for none]
    #[arg(long)]
    span: Option<f64>,
    /// plot width in character cells [default: 100]
    #[arg(long)]
    width: Option<usize>,
    /// plot height in character cells [default: 14]
    #[arg(long)]
    height: Option<usize>,
    /// write the image views as PNG files, PREFIX_view.png (grayscale; the
    /// terminal keeps the labelled axes) [default: none]
    #[arg(long)]
    png: Option<PathBuf>,
    /// with --png, also compose the views into one image, PREFIX_sheet.png:
    /// two per row in the order given, so all five make spectrum | waterfall,
    /// time | hist, iq and an empty cell. Grayscale and label-free: the fixed
    /// layout is the caption, so no font is needed
    #[arg(long)]
    #[serde(default)]
    sheet: bool,
}

impl Settings {
    /// Each field from `self` where given, else from `base`.
    fn over(self, base: Settings) -> Settings {
        Settings {
            rate: self.rate.or(base.rate), view: self.view.or(base.view), fft: self.fft.or(base.fft),
            lo: self.lo.or(base.lo), hi: self.hi.or(base.hi), top_db: self.top_db.or(base.top_db),
            range_db: self.range_db.or(base.range_db), t0: self.t0.or(base.t0), t1: self.t1.or(base.t1),
            span: self.span.or(base.span), width: self.width.or(base.width), height: self.height.or(base.height),
            png: self.png.or(base.png), sheet: self.sheet || base.sheet,
        }
    }
}

/// The settings with every default applied and every value checked.
struct Plot {
    views: Vec<View>,
    rate: f64,
    fft: Option<usize>,
    lo: Option<f64>,
    hi: Option<f64>,
    top_db: f64,
    range_db: f64,
    t0: f64,
    t1: Option<f64>,
    span: Option<f64>,
    width: usize,
    height: usize,
    png: Option<PathBuf>,
    sheet: bool,
}

impl Plot {
    fn from(s: Settings, meta_rate: Option<f64>) -> Result<Plot> {
        let Some(rate) = s.rate.or(meta_rate) else {
            bail!("no sample rate: no .sigmf-meta beside the file states one - give --rate or `rate`")
        };
        let mut views = s.view.unwrap_or(vec![View::All]);
        if views.contains(&View::All) {
            views = vec![View::Report, View::Spectrum, View::Waterfall, View::Time, View::Hist, View::Iq];
        }
        let p = Plot {
            views, rate, fft: s.fft, lo: s.lo, hi: s.hi,
            top_db: s.top_db.unwrap_or(0.0), range_db: s.range_db.unwrap_or(110.0),
            t0: s.t0.unwrap_or(0.0), t1: s.t1, span: s.span,
            width: s.width.unwrap_or(100), height: s.height.unwrap_or(14), png: s.png, sheet: s.sheet,
        };
        if p.sheet && p.png.is_none() { bail!("--sheet composes the image views: give --png PREFIX as well"); }
        // written positively, so a NaN anywhere fails the check
        let ok = p.rate.is_finite() && p.rate > 0.0 && p.width >= 20 && p.height >= 4 && p.range_db > 0.0
            && p.t0 >= 0.0 && p.span.is_none_or(|s| s > 0.0);
        if !ok {
            bail!("rate > 0, width >= 20, height >= 4, range_db > 0, t0 >= 0, span > 0");
        }
        Ok(p)
    }
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    let file_settings = match &cli.config {
        Some(path) => {
            let text = std::fs::read_to_string(path).with_context(|| path.display().to_string())?;
            toml::from_str(&text).with_context(|| path.display().to_string())?
        }
        None => Settings::default(),
    };
    let bytes = std::fs::metadata(&cli.file).with_context(|| cli.file.display().to_string())?.len();
    if !bytes.is_multiple_of(4) {
        bail!("{}: {bytes} bytes is not a whole number of I/Q pairs", cli.file.display());
    }
    let frames = (bytes / 4) as usize;
    let meta = capture::read_meta(&cli.file).with_context(|| capture::meta_path(&cli.file).display().to_string())?;
    let a = Plot::from(cli.settings.over(file_settings), meta.as_ref().and_then(|m| m.rate_hz))?;
    let shift = capture::shift_of(meta.as_ref());
    let rate = a.rate;
    let i0 = (a.t0 * rate) as usize;
    let i1 = a.t1.map_or(frames, |t| (t * rate) as usize).min(frames);
    if i1 < i0 + 64 {
        bail!("t0/t1 select {} sample times of {frames}: need at least 64", i1.saturating_sub(i0));
    }
    let (lo, hi) = (a.lo.unwrap_or(-rate / 2.0).max(-rate / 2.0), a.hi.unwrap_or(rate / 2.0).min(rate / 2.0));
    if hi <= lo {
        bail!("lo {lo} must be below hi {hi}, both within +-rate/2");
    }
    let n = fft_size(a.fft, lo, hi, rate, a.width, i1 - i0)?;
    println!("{}: {} sample times = {:.6} s at {:.6} MS/s{}; analysing {:.6} .. {:.6} s",
             cli.file.display(), frames, frames as f64 / rate, rate / 1e6,
             meta.as_ref().map_or(String::new(), meta_text),
             i0 as f64 / rate, i1 as f64 / rate);
    if let Some(note) = splice_note(meta.as_ref()) {
        println!("{note}");
    }
    let g = Geometry { width: a.width, height: a.height, lo, hi, top: a.top_db, bottom: a.top_db - a.range_db };
    // the advice the findings give follows the values' source (an ADC's, or
    // a digital one's); a file without metadata is taken as the radio's
    let origin = meta.as_ref().map_or(quality::Origin::Adc, |m| { let (s, t) = m.source(); quality::Origin::of(s, t) });
    // the report alone needs no samples in memory: it streams the interval
    if let [View::Report] = a.views.as_slice()
        && a.png.is_none()
    {
        println!();
        let r = quality::analyze_file_range(&cli.file, rate, n, i0, i1 - i0, shift)?
            .context("too short to analyse")?;
        return report_of(&r, origin, (lo, hi));
    }
    // every other view needs its interval; read only that, not the channel
    let x = capture::read_range(&cli.file, i0, i1 - i0, shift).with_context(|| cli.file.display().to_string())?;
    let top_hz = content_hz(&x, rate);
    let shown = &x[..2 * ((time_span(a.span, top_hz, rate, 2 * a.width) * rate) as usize).clamp(16, i1 - i0)];
    let note = time_note(shown.len() as f64 / 2.0 / rate, top_hz, rate, 2 * a.width);
    for v in &a.views {
        println!();
        match v {
            View::Report => report(&x, rate, n, origin, (lo, hi))?,
            View::Spectrum => spectrum(&x, rate, n, &g)?,
            View::Waterfall => waterfall(&x, rate, n, &g),
            View::Time => time(shown, i0 as f64 / rate, rate, &g, note.as_deref()),
            View::Hist => hist(&x, &g),
            View::Iq => constellation(&x, &g),
            View::All => unreachable!("expanded in Plot::from"),
        }
    }
    if let Some(prefix) = &a.png {
        let views: Vec<View> = a.views.iter().filter(|v| **v != View::Report).copied().collect();
        anyhow::ensure!(!views.is_empty(), "--png writes the spectrum, waterfall, time, hist and iq views; --view report alone has no image");
        println!();
        png_views(&x, shown, rate, n, &g, &views, prefix, a.sheet)?;
    }
    Ok(())
}

/// The FFT size: given, or 4096, or for a zoom the power of two that puts 4
/// bins under each plotted dot column (2 per cell): n = rate / (span / (8 w)).
/// Never more than the interval holds, never more than 2^20.
fn fft_size(given: Option<usize>, lo: f64, hi: f64, rate: f64, width: usize, frames: usize) -> Result<usize> {
    let fit = 1usize << (usize::BITS - 1 - frames.leading_zeros());
    let n = match given {
        Some(n) if !n.is_power_of_two() || n < 16 => bail!("fft {n}: a power of two >= 16"),
        Some(n) => n,
        None if hi - lo < rate * 0.999 => ((rate / ((hi - lo) / (8 * width) as f64)) as usize).next_power_of_two().clamp(4096, 1 << 20),
        None => 4096,
    };
    Ok(n.min(fit))
}

struct Geometry { width: usize, height: usize, lo: f64, hi: f64, top: f64, bottom: f64 }

fn mhz(f: f64) -> String { format!("{:+.4} MHz", f / 1e6) }

// -- report --------------------------------------------------------------------------------

fn report(x: &[i16], rate: f64, n: usize, origin: quality::Origin, band: (f64, f64)) -> Result<()> {
    let r = quality::analyze(x, rate, n).context("too short to analyse")?;
    report_of(&r, origin, band)
}

/// The clipped fraction as a percentage that never rounds a real value to
/// zero: 3.3e-9 of the values is "3.3e-7%", not "0.0000%" (the finding
/// beside it already prints the fraction, and the two must not contradict).
fn clipped_pct(fraction: f64) -> String {
    let pct = 100.0 * fraction;
    if pct > 0.0 && pct < 1e-4 * 0.999 { format!("{pct:.1e}%") } else { format!("{pct:.4}%") }
}

/// The report's first line: the band its numbers cover, the whole band
/// the rate gives (the level is the time domain's, of every frequency), and
/// when --lo/--hi narrow the spectrum and waterfall views, that they do not
/// narrow this.
fn report_header(r: &quality::Report, (lo, hi): (f64, f64)) -> String {
    let half = r.rate / 2.0;
    let narrowed = lo > -half + 1.0 || hi < half - 1.0;
    format!("REPORT  ({} sample times, {}-point spectrum) of the whole band {:+.3} .. {:+.3} MHz{}",
            r.frames, r.fft, -half / 1e6, half / 1e6,
            if narrowed { format!("; --lo/--hi ({:+.3} .. {:+.3} MHz) narrow the spectrum and waterfall views, \
                                   not this report", lo / 1e6, hi / 1e6) } else { String::new() })
}

/// Print a `Report`; the report view and the streamed file path share it.
/// `band`: --lo/--hi, which the spectrum and waterfall views draw.
fn report_of(r: &quality::Report, origin: quality::Origin, band: (f64, f64)) -> Result<()> {
    let l = &r.level;
    let b = &r.balance;
    println!("{}", report_header(r, band));
    if r.floor == quality::Floor::AllZero {
        println!("  {}", quality::ALL_ZERO);
        return Ok(());
    }
    println!("  level     rms {:.1} dBFS, peak {:.1} dBFS, crest factor {:.1} dB, clipped {} of values",
             l.rms_dbfs, l.peak_dbfs, l.crest_db, clipped_pct(l.clipped_fraction));
    println!("  DC        I {:+.2}, Q {:+.2} codes = {:.1} dBFS", l.dc_i, l.dc_q, l.dc_dbfs);
    if b.circular {
        println!("  balance   gain {:+.3} dB, phase {:+.3} deg -> image rejection {:.1} dB (I/Q correlation {:+.3})",
                 b.gain_db, b.phase_deg, b.irr_db, b.rho);
    } else {
        println!("  balance   not measurable: I and Q correlation {:+.3} (a real-valued signal)", b.rho);
    }
    match &r.tone {
        Some(t) => match &t.figures {
            None => println!("  tone      none: {}", quality::tone_line(t)),
            Some(x) => {
                let mirror = match x.mirror_dbc {
                    Some(m) => format!("mirror {m:.1} dBc"),
                    None => "mirror not measurable (inside the tone's or DC's main lobe)".to_string(),
                };
                println!("  tone      {} at {:.2} dBFS: SNR {:.1} dB, SINAD {:.1} dB, SFDR {:.1} dBc, ENOB {:.2}, {mirror}",
                         mhz(t.freq), t.dbfs, x.snr_db, x.sinad_db, x.sfdr_dbc, x.enob);
            }
        },
        None => println!("  tone      none ({} dB above the floor needed)", 30),
    }
    match r.floor {
        quality::Floor::Measured { dbfs_bin, dbfs_hz } =>
            println!("  floor     {dbfs_bin:.1} dBFS per bin ({:.0} Hz) = {dbfs_hz:.1} dBFS/Hz", r.rate / r.fft as f64),
        _ => println!("  floor     none: the bins between the components are empty (a noiseless periodic signal)"),
    }
    for s in &r.spurs {
        let unit = if r.tone.is_some() { "dBc" } else { "dBFS/bin" };
        println!("  spur      {} {:7.1} {unit}  {}", mhz(s.freq), s.db, s.kind);
    }
    if r.spurs.is_empty() {
        println!("  spur      none above the floor + {:.0} dB", quality::SPUR_DB);
    }
    if let Some(b) = r.band {
        println!("  band      a part over its neighbours by {:+.2} dB, the most (noise alone: below {:+.2}), segments' \
                  power swing {:.2} dB (below {:.2})", b.local_db, b.local_limit_db, b.swing_db, b.swing_limit_db);
    }
    println!("FINDINGS");
    for (k, f) in quality::findings(r, origin).iter().enumerate() {
        println!("  {}. {f}", k + 1);
    }
    Ok(())
}

// -- spectrum, waterfall ------------------------------------------------------------------------

/// The strongest bin's dBFS under each of `cols` equal frequency slices of
/// [lo, hi]: peak hold, so a tone narrower than a column still shows.
fn columns(sp: &dsp::Spectrum, lo: f64, hi: f64, cols: usize) -> Vec<f64> {
    (0..cols).map(|c| {
        let f0 = lo + (hi - lo) * c as f64 / cols as f64;
        let f1 = lo + (hi - lo) * (c + 1) as f64 / cols as f64;
        let (k0, k1) = (sp.bin(f0).min(sp.n() - 1), sp.bin(f1).min(sp.n() - 1));
        let p = (k0..=k1.max(k0)).map(|k| sp.power[k]).fold(0.0, f64::max);
        dsp::dbfs(p)
    }).collect()
}

fn spectrum(x: &[i16], rate: f64, n: usize, g: &Geometry) -> Result<()> {
    let sp = dsp::welch(x, n, rate, 64).context("too short for a spectrum")?;
    let mut cv = Canvas::new(g.width, g.height);
    let val = columns(&sp, g.lo, g.hi, cv.dot_cols());
    for (c, v) in val.iter().enumerate() {
        let y = cv.row(*v, g.bottom, g.top);
        cv.vline(c, y, cv.dot_rows() - 1);
    }
    println!("SPECTRUM  {}-point Blackman-Harris, {} averages, bin {:.1} Hz, {} .. {}", sp.n(), sp.segments, sp.df(), mhz(g.lo), mhz(g.hi));
    cv.print(&format!("{:.0} dBFS", g.top), &format!("{:.0}", (g.top + g.bottom) / 2.0), &format!("{:.0} dBFS", g.bottom),
             &mhz(g.lo), &mhz(g.hi), "frequency");
    let (k, v) = val.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1)).unwrap();
    let mut sorted = val.clone();
    sorted.sort_by(f64::total_cmp);
    println!("  peak {} at {:.1} dBFS/bin; median column {:.1} dBFS/bin",
             mhz(g.lo + (g.hi - g.lo) * (k as f64 + 0.5) / val.len() as f64), v, sorted[sorted.len() / 2]);
    println!("  read: height = power in one bin. A tone's power spreads over its main lobe, so a full-scale tone");
    println!("  peaks at {:.1} dBFS/bin; noise spreads over all {} bins, so its floor sits {:.0} dB under its total",
             dsp::peak_bin_db(), sp.n(), 10.0 * (sp.n() as f64).log10());
    println!("  power (more points: lower floor, same tone). DC is the middle of a centred view; an I/Q image of");
    println!("  a tone at +f appears at -f.");
    Ok(())
}

fn waterfall(x: &[i16], rate: f64, n: usize, g: &Geometry) {
    const SHADES: &[u8] = b" .:-=+*#%@";
    let frames = x.len() / 2;
    let rows = g.height;
    let slice = frames / rows;
    let nw = n.min(1 << (usize::BITS - 1 - slice.max(16).leading_zeros()));
    println!("WATERFALL  {rows} slices of {:.3} ms, {nw}-point spectra, {} .. {}; shade {:.0} (' ') .. {:.0} dBFS ('@')",
             slice as f64 / rate * 1e3, mhz(g.lo), mhz(g.hi), g.bottom, g.top);
    for r in 0..rows {
        let part = &x[2 * r * slice..2 * (r + 1) * slice];
        let line: String = match dsp::welch(part, nw, rate, 8) {
            Some(sp) => columns(&sp, g.lo, g.hi, g.width).iter().map(|d| {
                let f = ((d - g.bottom) / (g.top - g.bottom)).clamp(0.0, 1.0);
                SHADES[(f * (SHADES.len() - 1) as f64).round() as usize] as char
            }).collect(),
            None => String::new(),
        };
        println!("{:>8.3} ms |{line}|", r as f64 * slice as f64 / rate * 1e3);
    }
    println!("  read: time runs down. A steady tone is a vertical line; a line that comes and goes is an");
    println!("  intermittent signal or a gap in the stream; a line that leans is a drifting frequency.");
}

// -- time, histogram, constellation ------------------------------------------------------------

/// Room on a code axis over the peak, so a trace or a tone's circle is
/// drawn inside the frame, not on it.
const HEADROOM: f64 = 1.25;

/// The axis half-range for codes: the first of 16, 24, 32, 48 .. 1536, 2048
/// (2^k and 1.5 2^k: the labels are exact) at least `HEADROOM` times the
/// peak, at most full scale (the converter's own frame), so small signals
/// are visible and none touches the frame.
fn code_scale(x: &[i16]) -> f64 {
    let peak = x.iter().map(|v| (*v as i32).unsigned_abs()).max().unwrap_or(0) as f64;
    (4..11).flat_map(|k| [(1u32 << k) as f64, 1.5 * (1u32 << k) as f64])
        .find(|s| *s >= HEADROOM * peak)
        .unwrap_or(FS)
}

/// The highest frequency holding the signal, |f| in Hz: 99% of the power
/// outside the LO's own DC (the window's main lobe around bin 0) lies
/// below it. None when there is no power there.
fn content_hz(x: &[i16], rate: f64) -> Option<f64> {
    let sp = dsp::welch(x, 4096, rate, 64)?;
    let n = sp.n();
    let mut bins: Vec<usize> = (0..n).filter(|k| k.abs_diff(n / 2) > dsp::LOBE).collect();
    let total: f64 = bins.iter().map(|k| sp.power[*k]).sum();
    if total <= 0.0 {
        return None;
    }
    bins.sort_by_key(|k| k.abs_diff(n / 2));
    let mut sum = 0.0;
    bins.into_iter().find(|k| { sum += sp.power[*k]; sum >= 0.99 * total }).map(|k| sp.freq(k).abs())
}

/// Dot columns a cycle of the content's highest frequency spans in the
/// time view by default: a waveform, not its envelope.
const DOTS_PER_CYCLE: f64 = 8.0;

/// The time view's span, s: --span, else from the content, so a cycle of
/// its highest frequency `top_hz` spans `DOTS_PER_CYCLE` of the `dot_cols`
/// (at least 16 sample times); 100 us when there is no content.
fn time_span(given: Option<f64>, top_hz: Option<f64>, rate: f64, dot_cols: usize) -> f64 {
    given.unwrap_or_else(|| match top_hz {
        Some(f) if f > 0.0 => (dot_cols as f64 / (DOTS_PER_CYCLE * f)).max(16.0 / rate),
        _ => 100e-6,
    })
}

/// The time view's note when `span` s over `dot_cols` gives a cycle of the
/// content's highest frequency fewer than 2 dot columns: the per-column
/// min..max then fills with the envelope (a solid block for a tone).
fn time_note(span: f64, top_hz: Option<f64>, rate: f64, dot_cols: usize) -> Option<String> {
    let f = top_hz.filter(|f| *f > 0.0)?;
    let dots = dot_cols as f64 / (f * span);
    (dots < 2.0).then(|| format!(
        "ALIASED: the signal reaches {:.4} MHz, {:.1} cycles in each dot column: the trace is its envelope, not \
         its waveform; --span {:.3e} draws a cycle over {DOTS_PER_CYCLE:.0} dot columns",
        f / 1e6, 1.0 / dots, time_span(None, top_hz, rate, dot_cols)))
}

/// The time axis's two end labels for a window of `span` s from `start` s
/// into the capture: "0 us" .. "12.89 us" from the start, "0.5 s" ..
/// "0.5 s + 12.89 us" from --t0 0.5.
fn time_axis(start: f64, span: f64) -> (String, String) {
    let span = format!("{:.2} us", span * 1e6);
    if start == 0.0 {
        ("0 us".into(), span)
    } else {
        let at = b210::units::quantity(start, "s");
        (at.clone(), format!("{at} + {span}"))
    }
}

fn time(x: &[i16], start: f64, rate: f64, g: &Geometry, note: Option<&str>) {
    let frames = x.len() / 2;
    let full = code_scale(x);
    println!("TIME  {:.3} us = {frames} sample times, scale +-{full:.0} codes (full scale +-{FS:.0})", frames as f64 / rate * 1e6);
    if let Some(note) = note {
        println!("  {note}");
    }
    for (name, q) in [("I", 0usize), ("Q", 1)] {
        let mut cv = Canvas::new(g.width, g.height / 2 + 2);
        let cols = cv.dot_cols();
        for c in 0..cols {
            let (a, b) = (frames * c / cols, (frames * (c + 1) / cols).max(frames * c / cols + 1));
            let (lo, hi) = (a..b).map(|k| x[2 * k + q]).fold((i16::MAX, i16::MIN), |(l, h), v| (l.min(v), h.max(v)));
            cv.vline(c, cv.row(hi as f64, -full, full), cv.row(lo as f64, -full, full));
        }
        let (xl, xr) = time_axis(start, frames as f64 / rate);
        cv.print(&format!("{name} +{full:.0}"), "0", &format!("-{full:.0}"), &xl, &xr, "time");
    }
    println!("  read: each column is the min..max of the samples under it, so nothing is lost to decimation.");
    println!("  A tone is a sine in both, Q a quarter period behind I for +f; flat tops at +-{FS:.0} are clipping.");
}

/// The codes' histograms, I and Q: one bin per code (`Code12::index`), so
/// no value can fall outside (`capture::read_range` checked them).
fn code_counts(x: &Codes) -> [Vec<u64>; 2] {
    let mut count = [vec![0u64; Code12::LEVELS], vec![0u64; Code12::LEVELS]];
    for p in x.iq() {
        count[0][p.i.index()] += 1;
        count[1][p.q.index()] += 1;
    }
    count
}

fn hist(x: &Codes, g: &Geometry) {
    let (min, max) = (Code12::MIN.get(), Code12::MAX.get());
    println!("HISTOGRAM  codes {min} .. {max}, height log10(count)");
    let counts = code_counts(x);
    for (name, count) in [("I", &counts[0]), ("Q", &counts[1])] {
        let levels = Code12::LEVELS;
        let mut cv = Canvas::new(g.width, g.height / 2 + 1);
        let cols = cv.dot_cols();
        let top = (count.iter().copied().max().unwrap_or(1) as f64 + 1.0).log10();
        for c in 0..cols {
            let n: u64 = count[levels * c / cols..levels * (c + 1) / cols].iter().sum();
            if n > 0 {
                cv.vline(c, cv.row((n as f64 + 1.0).log10(), 0.0, top), cv.dot_rows() - 1);
            }
        }
        cv.print(&format!("{name} 10^{top:.1}"), "", "1", &min.to_string(), &max.to_string(), "code");
        let (first, last) = (count.iter().position(|c| *c > 0).unwrap_or(0), count.iter().rposition(|c| *c > 0).unwrap_or(0));
        let missing = count[first..=last].iter().filter(|c| **c == 0).count();
        let per_code = (x.len() / 2) as f64 / (last - first + 1) as f64;
        println!("  {name}: codes {} .. {}, {} at {min}, {} at {max}{}", first as i32 + min as i32, last as i32 + min as i32,
                 count[0], count[levels - 1],
                 if per_code >= 16.0 { format!(", {missing} codes never hit inside that range") } else { String::new() });
    }
    println!("  read: a tone gives a bowl (most time near its peaks), noise a bell; a shifted centre is DC; spikes");
    println!("  at the ends are clipping; codes never hit (with many samples per code) point at a converter fault.");
}

fn constellation(x: &[i16], g: &Geometry) {
    let full = code_scale(x);
    // a square in dots: height h cells = 4h dots, so width 2h cells = 4h dots
    let h = g.height.max(6);
    let mut cv = Canvas::new(2 * h, h);
    let d = cv.dot_rows();
    let stride = (x.len() / 2 / 200_000).max(1);
    for p in x.as_chunks::<2>().0.iter().step_by(stride) {
        let cx = ((p[0] as f64 + full) / (2.0 * full) * (d - 1) as f64).round() as usize;
        cv.dot(cx, cv.row(p[1] as f64, -full, full));
    }
    for k in (0..d).step_by(4) { cv.dot(d / 2, k); cv.dot(k, d / 2); }
    println!("I/Q  constellation, both axes +-{full:.0} codes, {} points", x.len() / 2 / stride);
    cv.print(&format!("Q +{full:.0}"), "0", &format!("-{full:.0}"), &format!("I -{full:.0}"), &format!("+{full:.0}"), "I");
    println!("  read: a clean tone is a circle centred on the cross; an ellipse or a tilted one is I/Q gain or phase");
    println!("  imbalance; an off-centre circle is DC; a line through the centre is a real-valued signal; a fuzzy");
    println!("  ring is noise, its thickness against the radius the SNR.");
}

// -- png --------------------------------------------------------------------------------------

/// 4 pixels per braille dot: the terminal views carry the labelled axes,
/// the images are the same data at 4x the dot grid.
const PNG_SCALE: u32 = 4;

/// The pixel row of value v on an axis bottom .. top in an image h tall.
fn row_px(v: f64, bottom: f64, top: f64, h: u32) -> u32 {
    (((top - v) / (top - bottom)).clamp(0.0, 1.0) * (h - 1) as f64).round() as u32
}

/// The spectrum's bins under pixel column c of w across [lo, hi].
fn bin_range(sp: &dsp::Spectrum, lo: f64, hi: f64, c: u32, w: u32) -> (usize, usize) {
    let n = sp.n();
    let at = |frac: f64| (lo + (hi - lo) * frac + sp.rate / 2.0) / sp.df();
    let k = |f: f64| f.round().clamp(0.0, (n - 1) as f64) as usize;
    let (a, b) = (k(at(c as f64 / w as f64)), k(at((c + 1) as f64 / w as f64)));
    (a.min(b), a.max(b))
}

/// The image views as PNG files, PREFIX_view.png. Grayscale, 8-bit:
/// brighter is more power (spectrum, waterfall) or more density (hist, iq);
/// the time view draws I bright over Q dimmer.
#[allow(clippy::too_many_arguments)]
fn png_views(x: &Codes, shown: &[i16], rate: f64, n: usize, g: &Geometry, views: &[View], prefix: &std::path::Path,
             sheet: bool) -> Result<()> {
    let (w, h) = (g.width as u32 * 2 * PNG_SCALE, g.height as u32 * 4 * PNG_SCALE);
    let frames = x.len() / 2;
    let stem = prefix.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "plot".into());
    let out = |name: &str| prefix.with_file_name(format!("{stem}_{name}.png"));
    let mut made = Vec::with_capacity(views.len());
    for v in views {
        let (name, im) = match v {
            View::Spectrum => {
                let sp = dsp::welch(x, n, rate, 64).context("too short for a spectrum")?;
                let mut im = png::Gray::new(w, h);
                let mut db = g.top - 20.0;
                while db > g.bottom { // gridlines every 20 dB, and the DC line
                    for xx in 0..w { im.set(xx, row_px(db, g.bottom, g.top, h), 40); }
                    db -= 20.0;
                }
                let dc = (((0.0 - g.lo) / (g.hi - g.lo)).clamp(0.0, 1.0) * (w - 1) as f64).round() as u32;
                for y in 0..h { im.set(dc, y, 40); }
                for c in 0..w {
                    let (k0, k1) = bin_range(&sp, g.lo, g.hi, c, w);
                    let p = (k0..=k1).map(|k| sp.power[k]).fold(0.0, f64::max);
                    im.stem(c, row_px(dsp::dbfs(p), g.bottom, g.top, h), 255);
                }
                ("spectrum", im)
            }
            View::Waterfall => {
                let mut im = png::Gray::new(w, h);
                let rows = h as usize;
                let slice = (frames / rows).max(1);
                for r in 0..rows {
                    if frames < rows { break; }
                    let part = &x[2 * r * slice..2 * (r + 1) * slice];
                    let nw = n.min(1 << (usize::BITS - 1 - slice.leading_zeros()));
                    let Some(sp) = dsp::welch(part, nw, rate, 8) else { continue };
                    for c in 0..w {
                        let (k0, k1) = bin_range(&sp, g.lo, g.hi, c, w);
                        let p = (k0..=k1).map(|k| sp.power[k]).fold(0.0, f64::max);
                        let f = ((dsp::dbfs(p) - g.bottom) / (g.top - g.bottom)).clamp(0.0, 1.0);
                        im.set(c, r as u32, (f * 255.0).round() as u8);
                    }
                }
                ("waterfall", im)
            }
            View::Time => {
                // the time view's span, as the terminal's
                let (x, frames) = (shown, shown.len() / 2);
                let full = code_scale(x);
                let mut im = png::Gray::new(w, h);
                for c in 0..w {
                    let a = frames * c as usize / w as usize;
                    let b = (frames * (c + 1) as usize / w as usize).clamp(a + 1, frames);
                    let mut m = [(i16::MAX, i16::MIN); 2];
                    for k in a..b {
                        for (q, v) in [(0usize, x[2 * k]), (1, x[2 * k + 1])] {
                            m[q] = (m[q].0.min(v), m[q].1.max(v));
                        }
                    }
                    for (q, val) in [(1usize, 110u8), (0, 255)] {
                        im.band(c, row_px(m[q].1 as f64, -full, full, h), row_px(m[q].0 as f64, -full, full, h), val);
                    }
                }
                ("time", im)
            }
            View::Hist => {
                ("hist", hist_image(&code_counts(x), w, h))
            }
            View::Iq => {
                let full = code_scale(x);
                let mut im = png::Gray::new(h, h); // square
                let stride = (frames / 200_000).max(1);
                for p in x.as_chunks::<2>().0.iter().step_by(stride) {
                    let cx = (((p[0] as f64 + full) / (2.0 * full)).clamp(0.0, 1.0) * (h - 1) as f64).round() as u32;
                    im.set(cx, row_px(p[1] as f64, -full, full, h), 255);
                }
                ("iq", im)
            }
            View::Report | View::All => unreachable!("filtered and expanded"),
        };
        let path = out(name);
        im.write(&path).with_context(|| path.display().to_string())?;
        println!("png {} ({} x {})", path.display(), im.w, im.h);
        made.push(im);
    }
    if sheet {
        let im = compose_sheet(&made);
        let path = prefix.with_file_name(format!("{stem}_sheet.png"));
        im.write(&path).with_context(|| path.display().to_string())?;
        println!("png {} ({} x {}) ({} views, two per row)", path.display(), im.w, im.h, made.len());
    }
    Ok(())
}

/// Gap between sheet cells, pixels.
const SHEET_GAP: u32 = 4;

/// The views side by side, two per row in their given order, each cell as
/// wide and tall as the widest and tallest view. All five therefore compose
/// spectrum | waterfall over time | hist over iq and an empty cell; the fixed
/// layout is the whole caption, so nothing here needs a font.
fn compose_sheet(views: &[png::Gray]) -> png::Gray {
    let (cw, ch) = views.iter().fold((0, 0), |(w, h), i| (w.max(i.w), h.max(i.h)));
    let cols = 2u32.min(views.len() as u32);
    let rows = (views.len() as u32).div_ceil(2);
    let mut sheet = png::Gray::new(cols * cw + (cols - 1) * SHEET_GAP, rows * ch + (rows - 1) * SHEET_GAP);
    for (k, im) in views.iter().enumerate() {
        let (ox, oy) = ((k as u32 % 2) * (cw + SHEET_GAP), (k as u32 / 2) * (ch + SHEET_GAP));
        for y in 0..im.h {
            for x in 0..im.w { sheet.set(ox + x, oy + y, im.get(x, y)); }
        }
    }
    sheet
}

/// The code histogram as an image: each channel's count per code as a
/// trace over the codes that were hit (the axis spans just that range, so a
/// distribution over a few dozen codes is a shape, not a spike on a
/// 4096-code axis), high count toward the top, log scale. I is bright, Q
/// dimmer; a bell is noise, a bowl a sinusoid's arcsine distribution.
fn hist_image(count: &[Vec<u64>], w: u32, h: u32) -> png::Gray {
    let top = count.iter().flatten().copied().max().unwrap_or(1) as f64;
    let first = count.iter().flat_map(|c| c.iter().position(|v| *v > 0)).min().unwrap_or(0);
    let last = count.iter().flat_map(|c| c.iter().rposition(|v| *v > 0)).max().unwrap_or(Code12::LEVELS - 1);
    let span = (last - first + 1).max(1);
    let mut im = png::Gray::new(w, h);
    for (q, val) in [(1usize, 110u8), (0, 255)] {
        let mut prev: Option<u32> = None;
        for c in 0..w {
            let a = first + span * c as usize / w as usize;
            let b = (first + span * (c as usize + 1) / w as usize).max(a + 1).min(Code12::LEVELS);
            let k: u64 = count[q][a..b].iter().sum();
            let frac = ((k as f64 + 1.0).log10() / (top + 1.0).log10()).clamp(0.0, 1.0);
            let y = ((1.0 - frac) * (h - 1) as f64).round() as u32;
            if let Some(p) = prev { im.band(c, p, y, val); } else { im.set(c, y, val); }
            prev = Some(y);
        }
    }
    im
}

/// A minimal 8-bit grayscale PNG writer: signature, one IHDR, one IDAT
/// (zlib, deflated by miniz_oxide: a plot's runs of one grey compress
/// tenfold and more), IEND. No filters: the rows are the pixels.
mod png {
    /// An 8-bit grayscale image, one byte per pixel, 0 = black.
    pub(super) struct Gray { pub(super) w: u32, pub(super) h: u32, pub(super) px: Vec<u8> }

    impl Gray {
        pub(super) fn new(w: u32, h: u32) -> Gray { Gray { w, h, px: vec![0; w as usize * h as usize] } }
        pub(super) fn set(&mut self, x: u32, y: u32, v: u8) {
            if x < self.w && y < self.h { self.px[y as usize * self.w as usize + x as usize] = v; }
        }
        pub(super) fn get(&self, x: u32, y: u32) -> u8 {
            if x < self.w && y < self.h { self.px[y as usize * self.w as usize + x as usize] } else { 0 }
        }
        /// One column from row y down to the bottom (a spectrum's stem).
        pub(super) fn stem(&mut self, x: u32, y: u32, v: u8) { for yy in y..self.h { self.set(x, yy, v); } }
        /// One column between rows y0 and y1 (a time/hist bar).
        pub(super) fn band(&mut self, x: u32, y0: u32, y1: u32, v: u8) {
            for yy in y0.min(y1)..=y0.max(y1) { self.set(x, yy, v); }
        }
        pub(super) fn write(&self, path: &std::path::Path) -> std::io::Result<()> {
            let mut out = [0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A].to_vec();
            let mut ihdr = self.w.to_be_bytes().to_vec();
            ihdr.extend_from_slice(&self.h.to_be_bytes());
            ihdr.extend_from_slice(&[8, 0, 0, 0, 0]); // 8-bit grayscale, deflate, no filter, no interlace
            chunk(&mut out, b"IHDR", &ihdr);
            let mut raw = Vec::with_capacity(self.px.len() + self.h as usize);
            for row in self.px.chunks(self.w as usize) { raw.push(0); raw.extend_from_slice(row); }
            // zlib's default level: within a few % of the best, in milliseconds
            chunk(&mut out, b"IDAT", &miniz_oxide::deflate::compress_to_vec_zlib(&raw, 6));
            chunk(&mut out, b"IEND", &[]);
            std::fs::write(path, out)
        }
    }

    fn chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
        out.extend_from_slice(&(data.len() as u32).to_be_bytes());
        out.extend_from_slice(kind);
        out.extend_from_slice(data);
        let mut c = Vec::with_capacity(4 + data.len());
        c.extend_from_slice(kind);
        c.extend_from_slice(data);
        out.extend_from_slice(&crc32(&c).to_be_bytes());
    }

    /// CRC-32 (ISO 3309), PNG's chunk checksum.
    pub(super) fn crc32(data: &[u8]) -> u32 {
        let mut table = [0u32; 256];
        for (i, t) in table.iter_mut().enumerate() {
            let mut c = i as u32;
            for _ in 0..8 { c = if c & 1 != 0 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 }; }
            *t = c;
        }
        let mut c = 0xFFFF_FFFF;
        for &b in data { c = table[((c ^ b as u32) & 0xFF) as usize] ^ (c >> 8); }
        c ^ 0xFFFF_FFFF
    }
}

// -- braille canvas ---------------------------------------------------------------------------

struct Canvas { cols: usize, rows: usize, bits: Vec<u8> }

impl Canvas {
    fn new(cols: usize, rows: usize) -> Canvas { Canvas { cols, rows, bits: vec![0; cols * rows] } }
    fn dot_rows(&self) -> usize { 4 * self.rows }
    fn dot_cols(&self) -> usize { 2 * self.cols }
    /// The dot row of value v on an axis from `bottom` (last row) to `top`
    /// (row 0), clamped.
    fn row(&self, v: f64, bottom: f64, top: f64) -> usize {
        let f = ((top - v) / (top - bottom)).clamp(0.0, 1.0);
        (f * (self.dot_rows() - 1) as f64).round() as usize
    }
    fn dot(&mut self, x: usize, y: usize) {
        if x >= self.dot_cols() || y >= self.dot_rows() { return; }
        // braille dots: left column 1 2 3 7, right column 4 5 6 8
        const BIT: [[u8; 2]; 4] = [[0x01, 0x08], [0x02, 0x10], [0x04, 0x20], [0x40, 0x80]];
        self.bits[(y / 4) * self.cols + x / 2] |= BIT[y % 4][x % 2];
    }
    fn vline(&mut self, x: usize, y0: usize, y1: usize) {
        for y in y0.min(y1)..=y0.max(y1) { self.dot(x, y); }
    }
    fn render(&self) -> Vec<String> {
        (0..self.rows).map(|r| (0..self.cols).map(|c| char::from_u32(0x2800 + self.bits[r * self.cols + c] as u32).unwrap()).collect()).collect()
    }
    /// The canvas with a labelled frame: y labels at the top, middle and
    /// bottom rows, x labels under the left and right ends.
    fn print(&self, ytop: &str, ymid: &str, ybot: &str, xl: &str, xr: &str, xname: &str) {
        for (r, line) in self.render().iter().enumerate() {
            let label = if r == 0 { ytop } else if r == self.rows / 2 { ymid } else if r == self.rows - 1 { ybot } else { "" };
            println!("{label:>11} |{line}|");
        }
        let gap = self.cols.saturating_sub(xl.len() + xr.len() + xname.len()) / 2;
        println!("{:>11}  {xl}{:gap$}{xname}{:gap$}{xr}", "", "", "");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The time view's axis read "0 us" at its start whatever --t0
    /// was (a window at 0.5 s into the capture said 0 us); both ends are
    /// labelled with the time into the capture.
    #[test]
    fn the_time_axis_labels_both_ends_from_the_capture_start() {
        assert_eq!(time_axis(0.0, 12.891e-6), ("0 us".to_string(), "12.89 us".to_string()));
        assert_eq!(time_axis(0.5, 12.891e-6), ("0.5 s".to_string(), "0.5 s + 12.89 us".to_string()));
    }

    /// The time view over 100 us of a 1.92 MHz tone drew 192 cycles in
    /// 200 dot columns, a solid block. Its span follows the content (a
    /// cycle of the highest frequency over several dot columns); a span
    /// given too long for that says the trace is aliased.
    #[test]
    fn the_time_view_draws_the_waveform_or_says_it_is_aliased() {
        let rate = 30.72e6;
        let dot_cols = 200;
        let t = dsp::TestTone::new(1.92e6, rate, -6.0);
        let x: Vec<i16> = (0..1u64 << 16).flat_map(|i| [t.value(i, 0), t.value(i, 1)]).collect();
        let top = content_hz(&x, rate);
        assert!(top.is_some_and(|f| (f - t.freq(rate).abs()).abs() < 2.0 * rate / 4096.0), "{top:?}");
        let span = time_span(None, top, rate, dot_cols);
        let cycles = t.freq(rate).abs() * span;
        assert!(cycles >= 4.0 && cycles <= dot_cols as f64 / 4.0, "{cycles:.1} cycles in {dot_cols} dot columns");
        assert!(time_note(span, top, rate, dot_cols).is_none());
        let note = time_note(100e-6, top, rate, dot_cols);
        assert!(note.as_deref().is_some_and(|n| n.contains("ALIASED")), "{note:?}");
        // given, the span is kept
        assert_eq!(time_span(Some(100e-6), top, rate, dot_cols), 100e-6);
        // a slow tone: several cycles still, the span longer
        let slow = dsp::TestTone::new(10e3, 1e6, -6.0);
        let x: Vec<i16> = (0..1u64 << 16).flat_map(|i| [slow.value(i, 0), slow.value(i, 1)]).collect();
        let cycles = slow.freq(1e6).abs() * time_span(None, content_hz(&x, 1e6), 1e6, dot_cols);
        assert!(cycles >= 4.0 && cycles <= dot_cols as f64 / 4.0, "{cycles:.1}");
        // nothing but zeros: no content, the old default
        assert_eq!(content_hz(&vec![0; 1 << 14], rate), None);
    }

    /// With --lo/--hi the report listed spurs at +0.77 and +2.23 MHz
    /// outside a 4.05 .. 4.15 MHz window and did not say its numbers cover
    /// the whole band. Its header says which band they cover, and that
    /// --lo/--hi narrow the other views only.
    #[test]
    fn the_report_says_which_band_its_numbers_cover() {
        let t = dsp::TestTone::new(1e6, 30.72e6, -6.0);
        let x: Vec<i16> = (0..1u64 << 15).flat_map(|i| [t.value(i, 0), t.value(i, 1)]).collect();
        let r = quality::analyze(&x, 30.72e6, 4096).unwrap();
        let whole = report_header(&r, (-15.36e6, 15.36e6));
        assert!(whole.contains("-15.360 .. +15.360 MHz"), "{whole}");
        assert!(!whole.contains("--lo"), "{whole}");
        let window = report_header(&r, (4.05e6, 4.15e6));
        assert!(window.contains("-15.360 .. +15.360 MHz") && window.contains("--lo/--hi"), "{window}");
    }

    #[test]
    fn a_sheet_lays_the_views_out_two_per_row_in_order() {
        let mut a = png::Gray::new(3, 2);
        a.set(0, 0, 11);
        a.set(2, 1, 12);
        let mut b = png::Gray::new(3, 2);
        b.set(1, 0, 21);
        let mut c = png::Gray::new(3, 2);
        c.set(0, 1, 31);
        let s = compose_sheet(&[a, b, c]);
        // two columns, two rows, one gap of 4 px between cells
        assert_eq!((s.w, s.h), (3 + 4 + 3, 2 + 4 + 2));
        assert_eq!(s.get(0, 0), 11, "first view, top left");
        assert_eq!(s.get(2, 1), 12);
        assert_eq!(s.get(3 + 4 + 1, 0), 21, "second view, top right");
        assert_eq!(s.get(0, 2 + 4 + 1), 31, "third view, second row left");
        assert_eq!(s.get(3, 0), 0, "the gap is black");
        // one view is a sheet of one, and --sheet without --png is refused
        assert_eq!((compose_sheet(&[png::Gray::new(5, 7)]).w, compose_sheet(&[png::Gray::new(5, 7)]).h), (5, 7));
        let s: Settings = toml::from_str("sheet = true\nrate = 1e6\n").unwrap();
        assert!(Plot::from(s, None).is_err());
    }

    #[test]
    fn a_spliced_file_says_so_and_a_continuous_one_says_nothing() {
        let meta = |lost| capture::Meta { rate_hz: Some(30.72e6), lo_hz: None, start_unix_s: None, hw: None,
            b210: Some(capture::B210 { channel: 0, source: "radio".into(), chip_test: None, format: "sc16".into(),
                                       adc_bits: sample::ADC_BITS, lost, gain_db: None, bandwidth_hz: None }) };
        assert!(splice_note(None).is_none(), "a bare file has no metadata");
        assert!(splice_note(Some(&meta(0))).is_none(), "a continuous record");
        let note = splice_note(Some(&meta(602_888))).expect("a splice is marked");
        assert!(note.contains("lost 602888 sample times"), "{note}");
        assert!(note.contains("not a measurement"), "{note}");
    }

    #[test]
    fn a_config_file_uses_the_flag_names_and_flags_override_it() {
        let file: Settings = toml::from_str("view = [\"report\", \"spectrum\"]\nfft = 65536\nlo = -2e6\nhi = 2e6\nwidth = 80\n").unwrap();
        let cli = Cli::parse_from(["b210-plot", "x.raw", "--fft", "8192", "--height", "20"]);
        let s = cli.settings.over(file);
        assert_eq!(s.fft, Some(8192), "the flag wins");
        assert_eq!((s.lo, s.hi, s.width, s.height), (Some(-2e6), Some(2e6), Some(80), Some(20)));
        let p = Plot::from(s, Some(30.72e6)).unwrap();
        assert_eq!(p.views, vec![View::Report, View::Spectrum]);
        assert_eq!((p.top_db, p.range_db, p.t0), (0.0, 110.0, 0.0), "defaults fill the rest");
        // every flag is a key: a file naming each one parses
        let all = "rate = 1e6\nview = [\"all\"]\nfft = 4096\nlo = 0\nhi = 1\ntop_db = 0\nrange_db = 90\n\
                   t0 = 0\nt1 = 1\nspan = 1e-4\nwidth = 50\nheight = 10\npng = \"out/plot\"\nsheet = true\n";
        assert!(toml::from_str::<Settings>(all).is_ok());
        // negative controls: an unknown key, and a rate from nowhere
        assert!(toml::from_str::<Settings>("ftt = 4096\n").is_err());
        assert!(Plot::from(Settings::default(), None).is_err());
        assert!(Plot::from(Settings { width: Some(5), ..Default::default() }, Some(1e6)).is_err());
    }

    #[test]
    fn a_real_clipped_fraction_never_prints_as_zero() {
        assert_eq!(clipped_pct(0.0), "0.0000%");
        assert_eq!(clipped_pct(3.3e-9), "3.3e-7%");
        assert_eq!(clipped_pct(1e-6), "0.0001%"); // the refusal threshold
        assert_eq!(clipped_pct(0.5e-6), "5.0e-5%");
        assert_eq!(clipped_pct(0.01), "1.0000%");
    }

    #[test]
    fn crc32_matches_its_check_value() {
        assert_eq!(png::crc32(b"123456789"), 0xCBF4_3926);
    }

    /// The chunks of a PNG file, each CRC checked: (IHDR's data, IDAT's).
    fn png_chunks(b: &[u8]) -> (Vec<u8>, Vec<u8>) {
        assert_eq!(&b[..8], &[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]);
        let (mut at, mut ihdr, mut idat) = (8usize, Vec::new(), Vec::new());
        while at < b.len() {
            let len = u32::from_be_bytes(b[at..at + 4].try_into().unwrap()) as usize;
            let kind = &b[at + 4..at + 8];
            let data = &b[at + 8..at + 8 + len];
            let want = u32::from_be_bytes(b[at + 8 + len..at + 12 + len].try_into().unwrap());
            let mut c = kind.to_vec();
            c.extend_from_slice(data);
            assert_eq!(png::crc32(&c), want, "{kind:?}");
            match kind {
                b"IHDR" => ihdr = data.to_vec(),
                b"IDAT" => idat.extend_from_slice(data),
                b"IEND" => return (ihdr, idat),
                other => panic!("unexpected chunk {other:?}"),
            }
            at += 12 + len;
        }
        panic!("no IEND")
    }

    /// Every 800 x 224 view was 179 502 bytes, stored uncompressed.
    /// A spectrum-like view compresses to under a quarter of that, and
    /// inflates (miniz_oxide's inflater, zlib's format) to the same rows.
    #[test]
    fn a_png_view_is_compressed_and_its_pixels_are_kept() {
        let (w, h) = (800u32, 224u32);
        let mut g = png::Gray::new(w, h);
        let mut seed = 3u64;
        for x in 0..w {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let floor = 180 + (seed >> 60) as u32; // a noise floor's ragged top
            let top = if (395..405).contains(&x) { 20 } else { floor };
            g.stem(x, top, 255);
        }
        let p = std::env::temp_dir().join(format!("b210-plot-png-big-{}.png", std::process::id()));
        g.write(&p).unwrap();
        let b = std::fs::read(&p).unwrap();
        std::fs::remove_file(&p).ok();
        assert!(b.len() < 179_502 / 4, "{} bytes", b.len());
        let (ihdr, idat) = png_chunks(&b);
        assert_eq!(&ihdr[..8], &[&w.to_be_bytes()[..], &h.to_be_bytes()[..]].concat()[..]);
        let raw = miniz_oxide::inflate::decompress_to_vec_zlib(&idat).expect("a zlib stream");
        assert_eq!(raw.len(), (h * (w + 1)) as usize);
        for y in 0..h as usize {
            assert_eq!(raw[y * (w as usize + 1)], 0, "filter none");
            assert_eq!(&raw[y * (w as usize + 1) + 1..(y + 1) * (w as usize + 1)], &g.px[y * w as usize..(y + 1) * w as usize]);
        }
    }

    /// Walk the chunks of a written file, inflate its IDAT and compare
    /// every pixel: the writer's structure is the test.
    #[test]
    fn a_written_png_parses_back_to_the_same_pixels() {
        let mut g = png::Gray::new(5, 3);
        g.set(2, 1, 200);
        g.stem(4, 1, 7);
        g.band(0, 0, 2, 9);
        g.set(9, 9, 1); // outside: ignored
        let p = std::env::temp_dir().join(format!("b210-plot-png-{}.png", std::process::id()));
        g.write(&p).unwrap();
        let b = std::fs::read(&p).unwrap();
        std::fs::remove_file(&p).ok();
        let (ihdr, idat) = png_chunks(&b);
        let (w, h) = (u32::from_be_bytes(ihdr[0..4].try_into().unwrap()), u32::from_be_bytes(ihdr[4..8].try_into().unwrap()));
        assert_eq!((w, h), (5, 3));
        assert_eq!(&ihdr[8..], &[8, 0, 0, 0, 0]);
        let raw = miniz_oxide::inflate::decompress_to_vec_zlib(&idat).expect("a zlib stream");
        assert_eq!(raw.len(), (h * (w + 1)) as usize);
        for y in 0..h as usize {
            assert_eq!(raw[y * (w as usize + 1)], 0, "filter none");
            for x in 0..w as usize {
                assert_eq!(raw[y * (w as usize + 1) + 1 + x], g.px[y * w as usize + x]);
            }
        }
    }

    #[test]
    fn the_histogram_zooms_to_the_hit_codes_and_puts_high_counts_on_top() {
        let mut count = vec![vec![0u64; 4096], vec![0u64; 4096]];
        let bell = [1u64, 3, 10, 30, 100, 300, 1000, 1000, 300, 100, 30, 10, 3, 1];
        for (k, v) in bell.iter().enumerate() { count[0][2100 + k] = *v; }
        let (w, h) = (80u32, 40u32);
        let im = hist_image(&count, w, h);
        let first_y = |x: u32| (0..h).find(|&y| im.px[(y * w + x) as usize] > 0);
        let centre = first_y(w / 2).expect("the peak is drawn");
        let tail = first_y(1).expect("the first occupied code is drawn");
        assert!(centre < tail, "the peak is above the tail: {centre} vs {tail}");
        // the 14 hit codes span the whole width: the axis zoomed to them
        assert!(first_y(w - 3).is_some(), "no trace at the right edge");
    }

    #[test]
    fn braille_dots_map_as_documented() {
        let mut c = Canvas::new(1, 1);
        c.dot(0, 0);
        c.dot(1, 3);
        assert_eq!(c.render(), vec!["\u{2881}".to_string()]);
        c.dot(9, 9); // outside: ignored
    }

    #[test]
    fn rows_run_top_to_bottom_and_clamp() {
        let c = Canvas::new(4, 2); // 8 dot rows
        assert_eq!((c.row(0.0, -100.0, 0.0), c.row(-100.0, -100.0, 0.0), c.row(-500.0, -100.0, 0.0)), (0, 7, 7));
        assert_eq!(c.row(5.0, -100.0, 0.0), 0);
    }

    #[test]
    fn zoom_chooses_enough_bins_and_respects_limits() {
        // 30.72 MHz over a 1 MHz zoom at 100 cells: 800 dot... 4 bins per dot
        // column -> rate / (1e6 / 800) = 24576 -> 32768
        assert_eq!(fft_size(None, -0.5e6, 0.5e6, 30.72e6, 100, 1 << 22).unwrap(), 32768);
        assert_eq!(fft_size(None, -15.36e6, 15.36e6, 30.72e6, 100, 1 << 22).unwrap(), 4096);
        assert_eq!(fft_size(None, 0.0, 10.0, 30.72e6, 100, 1 << 30).unwrap(), 1 << 20);
        assert_eq!(fft_size(Some(65536), 0.0, 1.0, 1e6, 100, 5000).unwrap(), 4096, "never more than the interval");
        assert!(fft_size(Some(1000), 0.0, 1.0, 1e6, 100, 1 << 20).is_err());
    }

    #[test]
    fn peak_hold_keeps_a_one_bin_tone_in_a_wide_column() {
        let mut p = vec![1.0; 1024];
        p[700] = 1e6;
        let sp = dsp::Spectrum { power: p, rate: 1024.0, segments: 1, segment_power: Vec::new() };
        let col = columns(&sp, -512.0, 512.0, 16);
        assert_eq!(col.iter().filter(|d| **d > dsp::dbfs(1e5)).count(), 1);
    }

    /// The axis leaves headroom over the peak (a -6 dBFS tone, peak
    /// 1024, was drawn as a circle on the frame), in steps that label
    /// exactly; full scale is the converter's frame.
    #[test]
    fn code_scale_leaves_headroom_over_the_peak() {
        for peak in [1024i16, 16, 100, 511, 512, 1000, 1300, 1600] {
            let s = code_scale(&[peak, -3]);
            assert!(s >= 1.25 * peak as f64 && s <= 2.0 * 1.25 * peak as f64, "peak {peak}: +-{s}");
            assert_eq!(s.fract(), 0.0);
        }
        assert_eq!(code_scale(&[1024, -1024]), 1536.0);
        assert_eq!(code_scale(&[2047, -2048]), 2048.0);
        assert_eq!(code_scale(&[0, 0]), 16.0);
    }
}
