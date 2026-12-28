// SPDX-License-Identifier: GPL-3.0-or-later

//! Signal quality of one captured channel: the numbers an RF engineer
//! reads off a receiver, each with its derivation, and plain-language
//! findings with what to do about them.
//!
//! Everything is relative to a full-scale complex tone (0 dBFS: |x| = 2048
//! codes, `sample::FULL_SCALE`), see `dsp`.
//!
//! Level (time domain, all samples):
//!   DC        mean of I and of Q; `dc_dbfs` = power of the mean.
//!   rms, peak `rms_dbfs` = mean |x|^2 after removing DC; `peak_dbfs` from
//!             the largest |x|; crest factor = peak / rms (a tone: 0 dB,
//!             Gaussian noise: about 10-12 dB). Headroom for a signal of
//!             crest C is about -C dBFS.
//!   clipped   fraction of I/Q values at the code limits (-2048 or 2047),
//!             and the longest run of consecutive sample times with one:
//!             a burst edge and a one-sample glitch are not the same event.
//!
//! I/Q balance (time domain, DC removed). With Pi = E[I^2], Pq = E[Q^2],
//! Piq = E[I Q]:
//!   gain imbalance  g = sqrt(Pi / Pq), reported as 20 log10 g dB
//!   phase skew      phi = asin(Piq / sqrt(Pi Pq))
//!   image rejection IRR = (1 + 2 g cos phi + g^2) / (1 - 2 g cos phi + g^2)
//! valid for a circular signal (one whose I and Q are uncorrelated with
//! equal power when the receiver is perfect: a tone off DC, noise, any
//! modulated carrier). A real-valued signal (|rho| = |Piq| / sqrt(Pi Pq)
//! near 1, e.g. the FPGA's test pattern I = t, Q = ~t) has no meaningful
//! balance; `circular` says which case applies. The spectrum gives an
//! independent IRR when a tone is present: the image bin at -f.
//!
//! Caveat, measured: `rho` is the received signal's own statistic, so a
//! strong external carrier moves the time-domain estimate (two captures of
//! the same receiver, 44.2 dB and 59.4 dB, differed only in which ambient
//! carrier fell in band). Read it on noise alone (circular by construction)
//! or, with a tone, from the spectrum's image bin, which does not depend on
//! what else is in band.
//!
//! Tone (frequency domain, when one bin stands 30 dB above the median bin):
//!   power     the main lobe, +-`dsp::LOBE` bins
//!   SNR       tone / noise, noise = every bin except the tone, DC (+-3
//!             bins), harmonics 2..5 and the image (+-LOBE bins each), scaled
//!             up to the whole band by the fraction of bins excluded
//!   SINAD     tone / everything else except DC
//!             (every sum is over a bin mask, so a tone close to DC, whose
//!             lobe overlaps the DC bins, is never counted twice)
//!   SFDR      tone's peak bin / the largest other bin outside DC, dBc
//!             (peak bin to peak bin; a tone between bins loses a fraction
//!             of a dB to the window's scalloping)
//!   ENOB      (SINAD - 1.76 dB - tone dBFS) / 6.02: the bits of an ideal
//!             converter with the same SINAD at full scale. A perfect 12-bit
//!             capture of a full-scale tone gives 12.
//!   mirror    a component at the tone's mirror frequency is labelled
//!             MIRROR, not IMAGE: an I/Q image and a real signal there look
//!             the same in one capture. Moving the LO separates them - the
//!             image keeps the tone's offset mirrored, a real signal moves
//!             the other way. The mirror is only measured when its main
//!             lobe is disjoint from the tone's and from DC's: a tone within
//!             2 x LOBE bins of DC has its mirror band over the DC lobe, and
//!             the power read there is DC leakage, not a mirror.
//!   floor     the median bin, turned into the mean: a bin averaged over K
//!             segments is Gamma(K) distributed, whose median is the mean
//!             times about (1 - 1/(9K))^3 (Wilson-Hilferty; K = 1 gives
//!             0.70, the exponential's ln 2 = 0.69). Density = mean bin /
//!             bin width, dBFS/Hz.

// The casts here turn sample codes and bin indices into numbers: one that
// could lose a bit or a sign, or that `From` would write, is refused; each
// deliberate one is allowed where it is made, with the reason.
#![deny(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_possible_wrap, clippy::cast_lossless)]

use crate::dsp::{self, Spectrum};
use std::fs::File;
use std::io::{self, Read};
use std::path::Path;

#[derive(Clone, Debug)]
pub struct Level {
    pub dc_i: f64,
    pub dc_q: f64,
    pub dc_dbfs: f64,
    pub rms_dbfs: f64,
    pub peak_dbfs: f64,
    pub crest_db: f64,
    pub clipped_fraction: f64,
    /// Consecutive sample times with a value at a code limit (0: none).
    pub longest_clip: usize,
    /// Every I and Q value exactly 0: no level at all (the dBFS fields then
    /// hold `dsp::dbfs`'s floor for 0, not a measurement). An ADC's output
    /// always moves by its own noise, so nothing drives the receive port.
    /// (`Report::floor` classifies it, with the floor: read that.)
    all_zero: bool,
}

#[derive(Clone, Debug)]
pub struct Balance {
    pub gain_db: f64,
    pub phase_deg: f64,
    pub irr_db: f64,
    /// correlation of I and Q, -1 ..= 1
    pub rho: f64,
    /// |rho| < 0.9: the balance numbers mean something
    pub circular: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub enum SpurKind {
    /// The tone's n-th harmonic.
    Harmonic(u32),
    /// A component at the tone's mirror frequency (an I/Q image or a real
    /// signal there - one capture cannot tell them apart).
    Mirror,
    Other,
}

#[derive(Clone, Debug)]
pub struct Spur {
    pub freq: f64,
    /// relative to the tone (dBc) when there is one, else dBFS per bin
    pub db: f64,
    pub kind: SpurKind,
}

/// "harmonic 3", "mirror", "other".
impl std::fmt::Display for SpurKind {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            SpurKind::Harmonic(n) => write!(f, "harmonic {n}"),
            SpurKind::Mirror => write!(f, "mirror"),
            SpurKind::Other => write!(f, "other"),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Tone {
    pub freq: f64,
    pub dbfs: f64,
    /// fraction of the signal's power (DC excluded) in the tone: near 1 for
    /// a single tone
    pub share: f64,
    /// A converter's figures for this tone over its noise: they exist only
    /// when it dominates (`SINGLE_TONE_SHARE`), the one rule every report,
    /// finding and summary line follows by printing what is here; of
    /// several components they would describe none.
    pub figures: Option<Figures>,
}

/// SNR, SINAD, SFDR, ENOB and the mirror of a dominant tone.
#[derive(Clone, Copy, Debug)]
pub struct Figures {
    pub snr_db: f64,
    pub sinad_db: f64,
    pub sfdr_dbc: f64,
    pub enob: f64,
    /// Power at the mirror frequency relative to the tone; None when the
    /// mirror band is not disjoint from the tone's or DC's main lobe.
    pub mirror_dbc: Option<f64>,
}

/// The share of the power (DC excluded) a tone holds to be the signal, so
/// that the rest is its noise and distortion: what SNR, SINAD, SFDR, ENOB
/// and the dBc of spurs and the mirror assume.
pub const SINGLE_TONE_SHARE: f64 = 0.9;

impl Tone {
    /// The signal is this one tone (`SINGLE_TONE_SHARE`), so it has
    /// converter figures; otherwise it is the strongest of several.
    pub fn dominates(&self) -> bool {
        self.figures.is_some()
    }
}

/// The strongest component's frequency (Hz) and level (dBFS): there is
/// one in every report, a TONE or not.
pub fn strongest(r: &Report) -> (f64, f64) {
    (r.strongest.freq, r.strongest.dbfs)
}

/// The strongest bin outside DC's main lobe, whether or not it stands
/// `TONE_DB` over the floor (which makes it a `Tone`): where a known signal
/// too weak for that is, and its level.
#[derive(Clone, Copy, Debug)]
pub struct Component {
    /// Hz: the power-weighted centroid of its main lobe.
    pub freq: f64,
    /// dBFS: the power in its main lobe.
    pub dbfs: f64,
    /// dB its bin stands over the floor bin, when there is a floor.
    pub over_floor_db: Option<f64>,
}

/// The one-line summary of the strongest component: a dominant tone's
/// figures, else its place, level and share only.
pub fn tone_line(t: &Tone) -> String {
    if let Some(x) = &t.figures {
        format!("tone {:+.4} MHz {:.2} dBFS, SNR {:.1} dB, SFDR {:.1} dBc, ENOB {:.2}", t.freq / 1e6, t.dbfs, x.snr_db, x.sfdr_dbc, x.enob)
    } else {
        format!("strongest component {:+.4} MHz {:.2} dBFS, {:.0}% of the power: several components, no single-tone \
                 figures (SNR, SFDR, ENOB)", t.freq / 1e6, t.dbfs, 100.0 * t.share)
    }
}

#[derive(Clone, Debug)]
pub struct Report {
    pub frames: usize,
    pub rate: f64,
    pub level: Level,
    pub balance: Balance,
    pub tone: Option<Tone>,
    /// The strongest component: the tone's place and level when there is
    /// one, else the strongest bin's.
    pub strongest: Component,
    pub spurs: Vec<Spur>,
    /// What the values hold to measure against: all zero, no noise floor,
    /// or a floor. The one classification every report and finding reads.
    pub floor: Floor,
    /// The band against that floor, when there is one.
    pub band: Option<Band>,
    pub fft: usize,
}

/// The values' floor, classified once (`report`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Floor {
    /// Every value exactly 0: no level, no spectrum ([`ALL_ZERO`]).
    AllZero,
    /// No noise: the bins between the signal's components hold nothing
    /// but the FFT's own rounding, far below the quantisation of one code
    /// step that any converter's values carry ([`NO_FLOOR`]). A noiseless
    /// periodic signal, a digital source's: the AD9361's test tone at
    /// rate/32 repeats every 32 samples, its error with it.
    None,
    /// The median bin, dBFS per bin and as a density, dBFS/Hz.
    Measured { dbfs_bin: f64, dbfs_hz: f64 },
}

impl Floor {
    /// The floor's density, dBFS/Hz, when there is one.
    pub fn dbfs_hz(&self) -> Option<f64> {
        match self { Floor::Measured { dbfs_hz, .. } => Some(*dbfs_hz), _ => None }
    }
}

/// The finding of values with no noise floor.
pub const NO_FLOOR: &str = "NO NOISE FLOOR: the bins between the signal's components are empty (the FFT's rounding \
    only, far below one code step's quantisation, which every converter's values carry): a noiseless periodic \
    signal, as a digital source gives (the AD9361's test tone repeats every 32 samples). There is no floor and \
    no density to give; the tone's figures count its harmonics only.";

/// The floor per bin of the quantisation of one code step (1/12 code^2 per
/// value, white) in an `n`-point spectrum: the least noise a converter's
/// values hold. A floor this far below it is none.
fn quantisation_bin(n: usize) -> f64 {
    2.0 / 12.0 / n as f64
}
/// dB below the quantisation floor at which a median bin is no floor.
const NO_FLOOR_DB: f64 = 20.0;

use crate::dsp::LOBE;
/// A peak must stand this far above the estimated floor to be called a
/// spur. With `segments` averaged, the largest of the noise's own bins sits
/// about 4-5 dB over the median (measured on the board: wifi-like noise, no
/// carrier, 4096 bins, 64 segments), so 10 dB is not noise.
pub const SPUR_DB: f64 = 10.0;

/// A tone must stand this far above the median bin to be analysed as one.
const TONE_DB: f64 = 30.0;

/// A band against its own floor: whether it holds anything but
/// stationary noise at the floor - the receiver's own, when nothing above
/// it is received. Of a Welch spectrum of `n` bins, the mean of K
/// windowed segments, the part outside DC's main lobe (the receiver's own
/// offset and LO leakage) is judged two ways:
///   local   each window of `WINDOW_BINS` bins, at every position, against
///           its neighbours (`NEIGHBOUR_BINS` on each side; next to DC's
///           lobe as many on each side as the cut side keeps, at least a
///           quarter window, so the receiver's skirt around DC - +12 dB
///           at 5 kHz, +2 dB at 200 kHz, convex - cancels instead of
///           reading as a step): the largest mean over theirs. The
///           receiver's noise is not
///           flat: on the board (61.44 MS/s, 56 MHz) it rises 3 dB toward
///           the band's edges and 2 dB beside DC, the same at every LO, so
///           a floor of the whole band (the median, as before) put noise
///           alone 0.3 .. 0.4 dB over it, and it was never called noise.
///           Against its neighbours the shape's slow rise cancels; a
///           carrier is a step over them (a step of A reads up to 2A /
///           (1 + A): +3 dB reads +1.8, +10 dB +2.6)
///   swing   the largest segment's power over the smallest's: noise is
///           steady, a burst (a TDD downlink) is not. A carrier filling the
///           whole band with no edge in it is told apart only here, by its
///           bursts; one that is continuous too cannot be told from noise
///           at all
/// A single bin is not judged by itself: the receiver's own spurs stand
/// up to +3.1 dB over their neighbours at 16384 points, while white
/// noise reaches +2.5. A bin counts within its window. Spurs grow with
/// the resolution, so at an fft above 16384 noise may no longer be
/// called noise (the label is withheld, never given wrongly).
/// Noise alone stays within limits that follow from the estimators'
/// spread at this n and K, each set at a false alarm of about 1e-3 or
/// below:
///   local   a bin is a Gamma(K) draw of relative variance 1/K, its
///           neighbours correlated at lag m by |DFT(w^2)(m) / DFT(w^2)(0)|^2,
///           which sums to B = n sum w^4 / (sum w^2)^2 = 3.67 bins, so a
///           mean of m bins has relative variance B / (m K). A window of W
///           over m disjoint neighbours: B / K x (1/W + 1/m); one-sided, z
///           the normal quantile at 1 - p / (the positions judged): +1.01
///           dB at 4096 x 64, +1.05 dB at 16384 x 64 (100 white draws at
///           each stayed below). Next to DC, with fewer neighbours, the
///           limit is wider
///   swing   a segment's power is a sum of n samples' powers weighted by
///           the window's squares, (sum w^2)^2 / sum w^4 = 0.27 n degrees
///           of freedom, relative spread s = 1/sqrt(0.27 n); the K
///           segments lie within 1 +- z s, z the normal quantile at
///           1 - p/(2K), the largest over the smallest below
///           (1 + z s)/(1 - z s): 1.1 dB at 4096 x 64
/// Segments that overlap (a record shorter than n x K) are correlated:
/// their spread is larger than these limits assume.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Band {
    /// The window that stands most over its neighbours (relative to its
    /// limit): its mean over theirs, and that limit.
    pub local_db: f64,
    pub local_limit_db: f64,
    pub swing_db: f64,
    pub swing_limit_db: f64,
}

/// What receiver noise alone is called, in every report, capture line and
/// b210-live's header.
pub const RECEIVER_NOISE: &str = "receiver noise only: nothing above the floor; raise the gain (CLIPPING is the limit)";

/// Whether a capture holds the receiver's noise alone: an ADC's values
/// (a gain moves them), unclipped, with no tone, whose band is the floor's
/// noise and nothing else ([`Band::noise_only`]). The one rule.
pub fn receiver_noise_only(r: &Report, origin: Origin) -> bool {
    origin == Origin::Adc && r.level.clipped_fraction == 0.0 && r.tone.is_none()
        && r.band.is_some_and(|b| b.noise_only())
}

/// A false alarm's probability for each limit, per band.
const NOISE_FALSE_ALARM: f64 = 1e-3;

/// The window judged, and the neighbours it is judged against on each
/// side, in bins: wider than the receiver's own spurs (a few bins), and
/// narrower than its shape's slow rise (3 dB over 400 bins at 4096).
const WINDOW_BINS: usize = 32;
const NEIGHBOUR_BINS: usize = 32;

impl Band {
    /// Of `sp` (bin n/2 = DC); None without a floor (all zero, too few
    /// bins or segments).
    // indices of a spectrum's bins, far below isize::MAX: the ring's
    // arithmetic in isize is exact
    #[allow(clippy::cast_possible_wrap, clippy::cast_sign_loss)]
    pub fn of(sp: &Spectrum) -> Option<Band> {
        let n = sp.n();
        let dc = n / 2;
        let segments = &sp.segment_power;
        let (w, m) = (WINDOW_BINS, NEIGHBOUR_BINS);
        if n < 4 * (w + 2 * m) || segments.is_empty() { return None; }
        let kept: Vec<bool> = (0..n).map(|k| apart(k, dc, n) > LOBE).collect();
        // the kept bins' power and count summed over three turns of the
        // circle: the bins from a to b (any of them, b - a <= n) are the
        // middle turn's, sum(n + a, n + b)
        let mut sum = vec![(0.0, 0usize); 3 * n + 1];
        for j in 0..3 * n {
            let k = j % n;
            let (p, c) = if kept[k] { (sp.power[k], 1) } else { (0.0, 0) };
            sum[j + 1] = (sum[j].0 + p, sum[j].1 + c);
        }
        let range = |a: usize, b: usize| (sum[b].0 - sum[a].0, sum[b].1 - sum[a].1);
        let k = segments.len() as f64;
        let b = dsp::noise_bins(n);
        let positions = (0..n).filter(|&s| range(n + s, n + s + w).1 == w).count();
        if positions == 0 { return None; }
        let z = normal_quantile(1.0 - NOISE_FALSE_ALARM / positions as f64);
        // the window with the largest (mean - 1) / sigma, sigma its own
        let mut worst: Option<(f64, f64, f64)> = None;
        for s in 0..n {
            let (p, c) = range(n + s, n + s + w);
            if c != w { continue; }
            // as many neighbours on each side, the nearest kept ones: next
            // to DC's lobe one side is cut short, and the other is cut to
            // match, so a slope (the receiver's skirt around DC) cancels
            let run = |step: isize| (1..=m as isize).take_while(|j| {
                let k = if step < 0 { s as isize - j } else { (s + w - 1) as isize + j };
                kept[k.rem_euclid(n as isize) as usize]
            }).count();
            let side = run(-1).min(run(1));
            if side < w / 4 { continue; }
            let (left, right) = (range(n + s - side, n + s), range(n + s + w, n + s + w + side));
            let (q, d) = (left.0 + right.0, left.1 + right.1);
            if q <= 0.0 { continue; }
            let ratio = (p / w as f64) / (q / d as f64);
            let sigma = (b / k * (1.0 / w as f64 + 1.0 / d as f64)).sqrt();
            let t = (ratio - 1.0) / sigma;
            if worst.is_none_or(|(t0, _, _)| t > t0) { worst = Some((t, ratio, sigma)); }
        }
        let (_, ratio, sigma) = worst?;
        let (lowest, highest) = segments.iter().fold((f64::MAX, 0f64), |(l, h), p| (l.min(*p), h.max(*p)));
        if lowest <= 0.0 { return None; }
        let win = dsp::window(n);
        let (w2, w4) = win.iter().fold((0.0, 0.0), |(a, b), v| (a + f64::from(*v).powi(2), b + f64::from(*v).powi(4)));
        let s = (w4 / (w2 * w2)).sqrt();
        let zs = normal_quantile(1.0 - NOISE_FALSE_ALARM / (2.0 * k)) * s;
        Some(Band {
            local_db: 10.0 * ratio.log10(),
            local_limit_db: 10.0 * (1.0 + z * sigma).log10(),
            swing_db: 10.0 * (highest / lowest).log10(),
            swing_limit_db: 10.0 * ((1.0 + zs) / (1.0 - zs).max(1e-3)).log10(),
        })
    }

    /// Nothing above the floor: no part of the band stands over its
    /// neighbours, and the power holds still, each to its limit.
    pub fn noise_only(&self) -> bool {
        self.local_db <= self.local_limit_db && self.swing_db <= self.swing_limit_db
    }
}

/// The standard normal's quantile at `p` (0 < p < 1): bisection on the
/// complementary error function (Numerical Recipes' erfc, relative error
/// below 1.2e-7), enough for a limit in dB.
fn normal_quantile(p: f64) -> f64 {
    let erfc = |x: f64| {
        let z = x.abs();
        let t = 1.0 / (1.0 + 0.5 * z);
        let r = t * (-z * z - 1.265_512_23 + t * (1.000_023_68 + t * (0.374_091_96 + t * (0.096_784_18
            + t * (-0.186_288_06 + t * (0.278_868_07 + t * (-1.135_203_98 + t * (1.488_515_87
            + t * (-0.822_152_23 + t * 0.170_872_77))))))))).exp();
        if x >= 0.0 { r } else { 2.0 - r }
    };
    let upper = |z: f64| 0.5 * erfc(z / std::f64::consts::SQRT_2);
    let (mut lo, mut hi) = (-40.0, 40.0);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if upper(mid) > 1.0 - p { lo = mid } else { hi = mid }
    }
    0.5 * (lo + hi)
}

/// The sums one streaming pass over a capture can carry: n sample times, I,
/// Q, their squares and product, and the values at a code limit. Everything
/// in `level` and `balance` follows from these, so a file can be analysed in
/// bounded memory and a slice gets the same numbers from the same code.
#[derive(Clone, Copy, Default)]
struct Moments {
    n: usize,
    si: f64,
    sq: f64,
    si2: f64,
    sq2: f64,
    siq: f64,
    clip_values: usize,
    /// The run being counted, and the longest one seen: consecutive sample
    /// times with at least one value at a code limit.
    clip_run: usize,
    clip_longest: usize,
}

impl Moments {
    fn add(&mut self, i: i16, q: i16) {
        let rail = crate::sample::at_rail;
        if rail(i) || rail(q) {
            self.clip_values += usize::from(rail(i)) + usize::from(rail(q));
            self.clip_run += 1;
            self.clip_longest = self.clip_longest.max(self.clip_run);
        } else {
            self.clip_run = 0;
        }
        let (i, q) = (f64::from(i), f64::from(q));
        self.n += 1;
        self.si += i;
        self.sq += q;
        self.si2 += i * i;
        self.sq2 += q * q;
        self.siq += i * q;
    }

    fn of(s: &[i16]) -> Moments {
        let mut m = Moments::default();
        for p in s.as_chunks::<2>().0 { m.add(p[0], p[1]); }
        m
    }

    fn dc(&self) -> (f64, f64) {
        let n = self.n.max(1) as f64;
        (self.si / n, self.sq / n)
    }

    /// The balance with DC removed: Pi, Pq and Piq are the sums' DC-corrected
    /// forms (E[x^2] - E[x]^2 and E[I Q] - E[I] E[Q], times n).
    fn balance(&self) -> Balance {
        let (di, dq) = self.dc();
        let n = self.n as f64;
        let (pi, pq, piq) = (self.si2 - n * di * di, self.sq2 - n * dq * dq, self.siq - n * di * dq);
        if pi <= 0.0 || pq <= 0.0 {
            return Balance { gain_db: 0.0, phase_deg: 0.0, irr_db: 0.0, rho: 0.0, circular: false };
        }
        let g = (pi / pq).sqrt();
        let rho = piq / (pi * pq).sqrt();
        let phi = rho.clamp(-1.0, 1.0).asin();
        let c = 2.0 * g * phi.cos();
        let irr = (1.0 + c + g * g) / (1.0 - c + g * g).max(1e-30);
        Balance { gain_db: 20.0 * g.log10(), phase_deg: phi.to_degrees(), irr_db: 10.0 * irr.log10(), rho, circular: rho.abs() < 0.9 }
    }
}

/// `Moments` plus one pass over the samples for the DC-removed power and
/// peak: the mean is only known after the first pass.
fn finish(m: &Moments, pairs: impl Iterator<Item = (i16, i16)>) -> Level {
    let n = (m.n.max(1)) as f64;
    let (dc_i, dc_q) = m.dc();
    let (mut pow, mut peak) = (0.0f64, 0.0f64);
    for (i, q) in pairs {
        let (i, q) = (f64::from(i) - dc_i, f64::from(q) - dc_q);
        let x = i * i + q * q;
        pow += x;
        peak = peak.max(x);
    }
    pow /= n;
    // the DC-removed peak 0 and the mean 0: every value is the mean, 0
    let all_zero = peak == 0.0 && dc_i == 0.0 && dc_q == 0.0;
    Level {
        all_zero,
        dc_i, dc_q,
        dc_dbfs: dsp::dbfs(dc_i * dc_i + dc_q * dc_q),
        rms_dbfs: dsp::dbfs(pow),
        peak_dbfs: dsp::dbfs(peak),
        crest_db: if pow > 0.0 { 10.0 * (peak / pow).log10() } else { 0.0 },
        clipped_fraction: m.clip_values as f64 / (2.0 * n),
        longest_clip: m.clip_longest,
    }
}

pub fn analyze(s: &[i16], rate: f64, fft: usize) -> Option<Report> {
    let sp = dsp::welch(s, fft, rate, 64)?;
    let m = Moments::of(s);
    let level = finish(&m, s.as_chunks::<2>().0.iter().map(|p| (p[0], p[1])));
    report(sp, s.len() / 2, rate, level, m.balance())
}

/// `analyze` of a capture file, in bounded memory: one pass for the sums,
/// one for the DC-removed power and peak, and one read per spectrum segment
/// (at most 64 segments of `n` frames each). The file is the raw format of
/// `capture`: interleaved little-endian i16, 4 bytes per sample time, each
/// value shifted right by `shift` into a 12-bit code (`capture::shift_of`).
pub fn analyze_file(path: &Path, rate: f64, fft: usize, shift: u32) -> io::Result<Option<Report>> {
    let bytes = std::fs::metadata(path)?.len();
    if !bytes.is_multiple_of(4) {
        return Err(io::Error::new(io::ErrorKind::InvalidData,
            format!("{}: {bytes} bytes is not a whole number of I/Q pairs", path.display())));
    }
    analyze_file_range(path, rate, fft, 0, (bytes / 4) as usize, shift)
}

/// `analyze_file` of `frames` sample times starting at `first`, which is
/// what `b210-plot` selects with t0/t1: the same bounded memory and the same
/// numbers as analysing that slice in memory.
/// The range is checked against the file once, here; a read that fails
/// later (the file shrank, the disk failed) is an error, never a panic.
pub fn analyze_file_range(path: &Path, rate: f64, fft: usize, first: usize, frames: usize, shift: u32)
    -> io::Result<Option<Report>> {
    let len = std::fs::metadata(path)?.len() / 4;
    if first.saturating_add(frames) as u64 > len {
        return Err(io::Error::new(io::ErrorKind::InvalidInput,
            format!("{}: sample times {first} .. {} of {len}", path.display(), first.saturating_add(frames))));
    }
    if frames < 16 { return Ok(None); }
    let mut m = Moments::default();
    for p in pairs(File::open(path)?, shift).skip(first).take(frames) { let (i, q) = p?; m.add(i, q); }
    // the second pass stops at the first error, which is returned
    let mut failed = None;
    let level = finish(&m, pairs(File::open(path)?, shift).skip(first).take(frames)
        .map_while(|p| p.map_err(|e| failed = Some(e)).ok()));
    if let Some(e) = failed { return Err(e); }
    let mut f = File::open(path)?;
    let sp = dsp::welch_read(frames, fft, rate, 64, |start, seg| {
        if failed.is_none() {
            failed = read_at(&mut f, first + start, seg, shift).err();
        }
    });
    if let Some(e) = failed { return Err(e); }
    let Some(sp) = sp else { return Ok(None) };
    Ok(report(sp, frames, rate, level, m.balance()))
}

/// `seg.len() / 2` sample times from sample time `at` of a raw file,
/// shifted into codes.
fn read_at(f: &mut File, at: usize, seg: &mut [i16], shift: u32) -> io::Result<()> {
    use std::io::{Seek, SeekFrom};
    f.seek(SeekFrom::Start(4 * at as u64))?;
    let mut bytes = vec![0u8; 2 * seg.len()];
    f.read_exact(&mut bytes)?;
    for (v, b) in seg.iter_mut().zip(bytes.as_chunks::<2>().0) { *v = i16::from_le_bytes(*b) >> shift; }
    Ok(())
}

/// The report both paths share: everything after the spectrum and the level.
fn report(sp: Spectrum, frames: usize, rate: f64, level: Level, balance: Balance) -> Option<Report> {
    let n = sp.n();
    let mut sorted = sp.power.clone();
    sorted.sort_by(f64::total_cmp);
    let median = sorted[n / 2].max(1e-30);
    let k = sp.segments as f64;
    let floor_bin = median / (1.0 - 1.0 / (9.0 * k)).powi(3);
    let dc = n / 2;
    let near = |a: usize, b: usize| { let d = a.abs_diff(b); d.min(n - d) <= LOBE };
    let peak = (0..n).filter(|&k| !near(k, dc)).max_by(|a, b| sp.power[*a].total_cmp(&sp.power[*b]))?;
    let has_tone = sp.power[peak] > median * 10f64.powf(TONE_DB / 10.0);
    // the one classification: all zero, no floor, or one
    let floor = if level.all_zero {
        Floor::AllZero
    } else if floor_bin < quantisation_bin(n) * 10f64.powf(-NO_FLOOR_DB / 10.0) {
        Floor::None
    } else {
        Floor::Measured { dbfs_bin: dsp::dbfs(floor_bin), dbfs_hz: dsp::dbfs(floor_bin / sp.df()) }
    };
    let (tone, spurs) = if has_tone { tone(&sp, peak) } else { (None, spurs_of(&sp, None, floor_bin)) };
    let strongest = Component {
        freq: centroid(&sp, peak),
        dbfs: dsp::dbfs(sp.band(peak, LOBE)),
        over_floor_db: matches!(floor, Floor::Measured { .. }).then(|| 10.0 * (sp.power[peak] / floor_bin).log10()),
    };
    let band = matches!(floor, Floor::Measured { .. }).then(|| Band::of(&sp)).flatten();
    Some(Report {
        frames, rate, level, balance, tone, strongest, spurs,
        floor, band,
        fft: n,
    })
}

/// The (I, Q) pairs of a raw capture file, read 64 KiB at a time, so the
/// whole file is never held. A read may return any number of bytes (a pair
/// split across two reads is one pair); a file that ends in a half
/// pair is an error, since `capture` wrote 4 bytes per sample time. After
/// an error, nothing more.
fn pairs<R: std::io::Read>(r: R, shift: u32) -> impl Iterator<Item = io::Result<(i16, i16)>> {
    let mut r = io::BufReader::with_capacity(1 << 16, r);
    let mut done = false;
    std::iter::from_fn(move || {
        if done {
            return None;
        }
        let mut b = [0u8; 4];
        let mut got = 0;
        while got < 4 {
            match r.read(&mut b[got..]) {
                Ok(0) => break,
                Ok(k) => got += k,
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => { done = true; return Some(Err(e)); }
            }
        }
        match got {
            4 => Some(Ok((i16::from_le_bytes([b[0], b[1]]) >> shift, i16::from_le_bytes([b[2], b[3]]) >> shift))),
            0 => { done = true; None }
            _ => {
                done = true;
                Some(Err(io::Error::new(io::ErrorKind::InvalidData, "a partial I/Q pair at the end")))
            }
        }
    })
}

/// Circular distance between bins, in 0 ..= n/2.
fn apart(a: usize, b: usize, n: usize) -> usize {
    let d = a.abs_diff(b);
    d.min(n - d)
}

/// The mirror band is usable only when its main lobe (radius LOBE) meets
/// neither the tone's nor DC's.
fn mirror_separated(sp: &Spectrum, k0: usize, km: usize) -> bool {
    apart(km, k0, sp.n()) > 2 * LOBE && apart(km, sp.n() / 2, sp.n()) > 2 * LOBE
}

/// The frequency of the component at bin k0: the power-weighted centroid
/// of its main lobe.
fn centroid(sp: &Spectrum, k0: usize) -> f64 {
    let n = sp.n();
    let (mut wsum, mut fsum) = (0.0, 0.0);
    for d in 0..=2 * LOBE {
        let k = (k0 + n + d - LOBE) % n;
        let off = d as f64 - LOBE as f64;
        wsum += sp.power[k];
        fsum += sp.power[k] * (sp.freq(k0) + off * sp.df());
    }
    fsum / wsum.max(1e-30)
}

fn tone(sp: &Spectrum, k0: usize) -> (Option<Tone>, Vec<Spur>) {
    let n = sp.n();
    let f = centroid(sp, k0);
    let p_tone = sp.band(k0, LOBE);
    let mut mask = vec![false; n];
    let cover = |k: usize, mask: &mut Vec<bool>| for d in 0..=2 * LOBE { mask[(k + n + d - LOBE) % n] = true; };
    cover(k0, &mut mask);
    cover(n / 2, &mut mask);
    let total: f64 = sp.power.iter().sum();
    let p_dc_only: f64 = (0..n).filter(|k| { let d = k.abs_diff(n / 2); d.min(n - d) <= LOBE } )
        .filter(|k| !{ let d = k.abs_diff(k0); d.min(n - d) <= LOBE }).map(|k| sp.power[k]).sum();
    // everything outside the tone and DC: one pass over the mask
    let sinad_noise = (0..n).filter(|k| !mask[*k]).map(|k| sp.power[k]).sum::<f64>().max(1e-30);
    let km = sp.bin(-f);
    let mirror_dbc = mirror_separated(sp, k0, km)
        .then(|| 10.0 * (sp.band(km, LOBE) / p_tone).log10());
    // the largest bin outside the tone and DC: the SFDR spur
    let spur_peak = (0..n).filter(|k| !mask[*k]).map(|k| sp.power[k]).fold(1e-30, f64::max);
    let mut nmask = mask.clone();
    for h in 2..=5 { cover(sp.bin(f64::from(h) * f), &mut nmask); }
    cover(sp.bin(-f), &mut nmask);
    let (mut noise, mut m) = (0.0, 0usize);
    for (p, masked) in sp.power.iter().zip(&nmask) { if !masked { noise += p; m += 1; } }
    let noise_band = (noise * n as f64 / m.max(1) as f64).max(1e-30);
    let dbfs = dsp::dbfs(p_tone);
    let sinad = 10.0 * (p_tone / sinad_noise).log10();
    let share = p_tone / (total - p_dc_only).max(1e-30);
    let figures = (share >= SINGLE_TONE_SHARE).then(|| Figures {
        snr_db: 10.0 * (p_tone / noise_band).log10(),
        sinad_db: sinad,
        sfdr_dbc: 10.0 * (sp.power[k0] / spur_peak).log10(),
        // ENOB for a full-scale tone; `dbfs` (negative) refers the measured
        // SINAD of this tone up to full scale, so enob <= (snr + |dbfs| -
        // 1.76) / 6.02: it is always below what the noise alone would give.
        enob: (sinad - 1.76 - dbfs) / 6.02,
        mirror_dbc,
    });
    let t = Tone { freq: f, dbfs, share, figures };
    let spurs = spurs_of(sp, Some((k0, f, p_tone)), 0.0);
    (Some(t), spurs)
}

/// The strongest local maxima outside DC and the tone, classified.
fn spurs_of(sp: &Spectrum, tone: Option<(usize, f64, f64)>, floor_bin: f64) -> Vec<Spur> {
    let n = sp.n();
    let near = |a: usize, b: usize, r: usize| { let d = a.abs_diff(b); d.min(n - d) <= r };
    let p = &sp.power;
    let above = floor_bin * 10f64.powf(SPUR_DB / 10.0);
    let mut peaks: Vec<usize> = (0..n).filter(|&k| {
        p[k] > above && p[k] > p[(k + n - 1) % n] && p[k] >= p[(k + 1) % n]
            && !near(k, n / 2, LOBE) && tone.is_none_or(|(k0, _, _)| !near(k, k0, LOBE))
    }).collect();
    peaks.sort_by(|a, b| p[*b].total_cmp(&p[*a]));
    peaks.truncate(6);
    peaks.into_iter().map(|k| {
        let (db, kind) = match tone {
            Some((k0, f, _)) => {
                let km = sp.bin(-f);
                let kind = if near(k, km, LOBE) && mirror_separated(sp, k0, km) { SpurKind::Mirror }
                    else if let Some(h) = (2..=5).find(|h| near(k, sp.bin(f64::from(*h) * f), LOBE)) { SpurKind::Harmonic(h) }
                    else { SpurKind::Other };
                (10.0 * (p[k] / p[k0]).log10(), kind)
            }
            None => (dsp::dbfs(p[k]), SpurKind::Other),
        };
        Spur { freq: sp.freq(k), db, kind }
    }).collect()
}

/// The clipped fraction at which a capture stops being a measurement of the
/// input. One value in a million: in a 1,048,576-sample analysis (64 x 16384,
/// `analyze`) that is about one clipped value per block, and every further
/// step adds broadband distortion above the 12-bit floor. Below it, isolated
/// values are reported but the capture is kept - an input may legitimately
/// exceed full scale for one sample, and refusing 918 M good samples over one
/// rail code is not a measurement rule.
pub const CLIP_REFUSE: f64 = 1e-6;

/// Is the clipping enough that the capture must be refused?
pub fn clipping_refuses(l: &Level) -> bool {
    l.clipped_fraction >= CLIP_REFUSE
}

/// Where a capture's values come from, which decides what advice applies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Origin {
    /// The AD9361's ADC: a gain moves the level.
    Adc,
    /// A digital source (the FPGA's pattern, the host's tone looped back):
    /// its codes are what they were made to be, the rails included, and no
    /// gain applies to them.
    Digital,
}

impl Origin {
    /// The origin of a capture by its metadata's source name and the
    /// AD9361's data-port test mode (`capture::Meta::chip_test`): "radio"
    /// with no test mode is the ADC; "pattern" and "loopback" (the FPGA's)
    /// are digital, and so is "radio" while the chip drives its data port
    /// with a test mode (BIST tone, PRBS, its loopback): those values never
    /// passed the ADC.
    pub fn of(source: &str, chip_test: Option<&str>) -> Origin {
        if source == "radio" && chip_test.is_none() { Origin::Adc } else { Origin::Digital }
    }
}

/// What the clipping means. For an ADC's values, two grades: material
/// (refused; the advice is the peak over the rails plus 3 dB of headroom)
/// and isolated (reported, kept), both with the longest run: one sample is
/// a transient, a run is the edge of a burst. A digital source reaches the
/// rails by construction (the pattern spans every code): the note says so,
/// with no gain advice.
pub fn clipping_note(l: &Level, origin: Origin) -> Option<Finding> {
    let (fraction, longest) = (l.clipped_fraction, l.longest_clip);
    if origin == Origin::Digital {
        return (fraction > 0.0).then_some(Finding::AtTheRails { fraction, longest });
    }
    if fraction >= CLIP_REFUSE {
        Some(Finding::Clipping { fraction, longest, lower_db: (l.peak_dbfs + l.crest_db + 3.0).max(3.0) })
    } else if fraction > 0.0 {
        Some(Finding::ClippingIsolated { fraction, longest })
    } else {
        None
    }
}

/// The finding of a capture whose values are all 0, its only one.
pub const ALL_ZERO: &str = "ALL ZERO: every I/Q value is exactly 0, which no ADC gives (its own noise moves the \
    low bits): nothing drives the receive data port - the AD9361's loopback (b210-radio test ... loopback) with \
    nothing transmitted, or a source that is off. There is no level, no spectrum and no gain to change.";

/// What the numbers say, most serious first, each with its cause and fix;
/// gain advice only for an ADC's values (`origin`).
pub fn findings(r: &Report, origin: Origin) -> Vec<Finding> {
    let mut out = Vec::new();
    let l = &r.level;
    if r.floor == Floor::AllZero {
        // no signal to measure: every number below would describe nothing
        return vec![Finding::AllZero];
    }
    if let Some(note) = clipping_note(l, origin) {
        out.push(note);
    } else if origin == Origin::Adc && l.peak_dbfs < -40.0 {
        out.push(Finding::LowLevel { peak_dbfs: l.peak_dbfs, aim_dbfs: -l.crest_db.max(3.0) - 3.0 });
    }
    // a fact of the source, less serious than clipping or the level
    if r.floor == Floor::None {
        out.push(Finding::NoFloor);
    }
    if l.clipped_fraction == 0.0 && l.crest_db > 20.0 {
        out.push(Finding::Impulsive { crest_db: l.crest_db });
    }
    let dc_dbc = l.dc_dbfs - l.rms_dbfs;
    if l.dc_dbfs > -60.0 && dc_dbc > -40.0 {
        out.push(Finding::DcOffset { i: l.dc_i, q: l.dc_q, dbfs: l.dc_dbfs, dbc: dc_dbc });
    }
    let b = &r.balance;
    if !b.circular {
        out.push(Finding::RealValued { rho: b.rho });
    } else if b.irr_db < 40.0 {
        out.push(Finding::IqImbalance { gain_db: b.gain_db, phase_deg: b.phase_deg, irr_db: b.irr_db });
    }
    if let Some(t) = r.tone.as_ref().filter(|t| t.figures.is_none()) {
        // the converter figures and every dBc below are relative to one tone
        // over its noise: of several components they describe none
        out.push(Finding::SeveralComponents { freq_hz: t.freq, dbfs: t.dbfs, share: t.share });
    } else if let Some((t, x)) = r.tone.as_ref().and_then(|t| Some((t, t.figures?))) {
        // the quantisation limit of a 12-bit converter for a tone at this level
        let limit_db = 6.02 * 12.0 + 1.76 + t.dbfs;
        out.push(Finding::Tone { freq_hz: t.freq, dbfs: t.dbfs, snr_db: x.snr_db, sinad_db: x.sinad_db,
                                 sfdr_dbc: x.sfdr_dbc, enob: x.enob, limit_db });
        if let Some(m) = x.mirror_dbc.filter(|m| b.circular && *m > -40.0) {
            // The mirror of a tone is either its I/Q image or a second signal
            // at that frequency; one capture cannot tell them apart (a crowded
            // band has both). Moving the LO separates them: the image keeps
            // the tone's offset mirrored, a real signal moves the other way.
            out.push(Finding::Mirror { freq_hz: -t.freq, dbc: m, irr_db: b.irr_db });
        }
        let harmonic = r.spurs.iter().find(|s| matches!(s.kind, SpurKind::Harmonic(_)) && s.db > -60.0);
        if let Some(s) = harmonic {
            out.push(Finding::Harmonic { kind: s.kind.clone(), freq_hz: s.freq, dbc: s.db });
        }
        if let Some(s) = r.spurs.iter().find(|s| s.kind == SpurKind::Other && s.db > -60.0) {
            out.push(Finding::Spur { freq_hz: s.freq, dbc: s.db });
        }
    } else if let Some(b) = r.band.filter(|_| receiver_noise_only(r, origin)) {
        out.push(Finding::ReceiverNoiseOnly { floor_dbfs_hz: r.floor.dbfs_hz().unwrap_or(f64::NAN),
                                              local_db: b.local_db, swing_db: b.swing_db });
    } else {
        out.push(Finding::NoTone { floor_dbfs_hz: r.floor.dbfs_hz() });
    }
    out
}

/// One thing the numbers say, with its cause and what to do; its text
/// (`Display`) is what the tools print. Most serious first in `findings`.
#[derive(Clone, Debug, PartialEq)]
pub enum Finding {
    /// Every value exactly 0 ([`ALL_ZERO`]).
    AllZero,
    /// A digital source at the code limits, as by construction:
    /// `fraction` of the values, the longest run of sample times.
    AtTheRails { fraction: f64, longest: usize },
    /// An ADC's values clipped at or above `CLIP_REFUSE`: a capture is
    /// refused; the gain to lower by.
    Clipping { fraction: f64, longest: usize, lower_db: f64 },
    /// An ADC's values clipped below `CLIP_REFUSE`: reported, kept.
    ClippingIsolated { fraction: f64, longest: usize },
    /// An ADC's peak below -40 dBFS; the peak to aim for.
    LowLevel { peak_dbfs: f64, aim_dbfs: f64 },
    /// No noise floor between the components ([`NO_FLOOR`]).
    NoFloor,
    Impulsive { crest_db: f64 },
    /// In codes, dBFS, and dB relative to the signal.
    DcOffset { i: f64, q: f64, dbfs: f64, dbc: f64 },
    /// I and Q correlated by `rho`: no balance to judge.
    RealValued { rho: f64 },
    IqImbalance { gain_db: f64, phase_deg: f64, irr_db: f64 },
    /// The strongest component holds only `share` of the power.
    SeveralComponents { freq_hz: f64, dbfs: f64, share: f64 },
    /// One tone and the converter's figures; `limit_db` is an ideal 12-bit
    /// converter's SNR at its level.
    Tone { freq_hz: f64, dbfs: f64, snr_db: f64, sinad_db: f64, sfdr_dbc: f64, enob: f64, limit_db: f64 },
    /// A component at the tone's mirror frequency.
    Mirror { freq_hz: f64, dbc: f64, irr_db: f64 },
    Harmonic { kind: SpurKind, freq_hz: f64, dbc: f64 },
    Spur { freq_hz: f64, dbc: f64 },
    ReceiverNoiseOnly { floor_dbfs_hz: f64, local_db: f64, swing_db: f64 },
    /// No bin over the floor; None: no floor either.
    NoTone { floor_dbfs_hz: Option<f64> },
}

impl std::fmt::Display for Finding {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let run = |longest: usize| if longest == 1 { "1 sample time".to_string() } else { format!("{longest} sample times") };
        match *self {
            Finding::AllZero => write!(f, "{ALL_ZERO}"),
            Finding::AtTheRails { fraction, longest } => write!(f, "AT THE RAILS: {:.4}% of I/Q values sit at the code \
                limits, as a digital source's do by construction (longest run {}); no gain applies to them, and \
                the spectral numbers include them.", 100.0 * fraction, run(longest)),
            Finding::Clipping { fraction, longest, lower_db } => write!(f, "CLIPPING: {:.4}% of I/Q values sit at the code limits, so every spectral number is \
            distorted; the longest clipped run is {}. Lower the rx gain by at least {:.0} dB (crest factor \
            + 3 dB headroom).", 100.0 * fraction, run(longest), lower_db),
            Finding::ClippingIsolated { fraction, longest } => write!(f, "CLIPPING, isolated: {:.1e} of I/Q values sit at the code limits, below the {:.0e} at which \
            a capture is refused; the input exceeded full scale for those samples only (longest run {}).",
                fraction, CLIP_REFUSE, run(longest)),
            Finding::LowLevel { peak_dbfs, aim_dbfs } => write!(f, "LOW LEVEL: the peak is {:.1} dBFS, {:.0} dB of the converter's range unused; \
            raise the rx gain (aim for a peak near {:.0} dBFS).", peak_dbfs, -peak_dbfs, aim_dbfs),
            Finding::NoFloor => write!(f, "{NO_FLOOR}"),
            Finding::Impulsive { crest_db } => write!(f, "IMPULSIVE: crest factor {:.1} dB (Gaussian noise is about 10-12 dB) - bursts or \
            transients dominate the peak, while the rms and the floor describe the background between them; \
            b210-plot --view time shows where they are.", crest_db),
            Finding::DcOffset { i, q, dbfs, dbc } => write!(f, "DC OFFSET: I {:+.1}, Q {:+.1} codes ({:.1} dBFS, {:.1} dB relative to the signal) - \
            LO leakage or baseband offset; the AD9361's BB and RF DC tracking remove it.", i, q, dbfs, dbc),
            Finding::RealValued { rho } => write!(f, "REAL-VALUED SIGNAL: I and Q are locked together (correlation {:+.3}), so the signal has a \
            mirror image of itself at -f and I/Q balance cannot be judged from it. Expected for the FPGA test pattern \
            (I = t, Q = ~t = -t - 1).", rho),
            Finding::IqImbalance { gain_db, phase_deg, irr_db } => write!(f, "I/Q IMBALANCE: gain {:+.2} dB, phase {:+.2} deg -> image rejection {:.1} dB; anything at +f \
            appears at -f only {:.1} dB down. The AD9361 RX quadrature tracking corrects it.", gain_db, phase_deg, irr_db, irr_db),
            Finding::SeveralComponents { freq_hz, dbfs, share } => write!(f, "SEVERAL COMPONENTS: the strongest one ({:.3} kHz, {:.1} dBFS) holds only {:.0}% of the \
            power, so the signal is not a single tone and has no SNR, SINAD, SFDR or ENOB; read the level, the \
            floor and the spectrum.", freq_hz / 1e3, dbfs, 100.0 * share),
            Finding::Tone { freq_hz, dbfs, snr_db, sinad_db, sfdr_dbc, enob, limit_db } => write!(f, "TONE {:.3} kHz at {:.1} dBFS: SNR {:.1} dB, SINAD {:.1} dB, SFDR {:.1} dBc, ENOB {:.2} bits \
            (an ideal 12-bit converter gives SNR {:.1} dB at this level).",
            freq_hz / 1e3, dbfs, snr_db, sinad_db, sfdr_dbc, enob, limit_db),
            Finding::Mirror { freq_hz, dbc, irr_db } => write!(f, "MIRROR at {:.3} kHz, {:.1} dBc: a component at the tone's mirror frequency - its I/Q \
                image or a second signal there. The time-domain balance estimates {:.1} dB, which describes a \
                single coherent tone only; move the LO: the image keeps the tone's offset mirrored, a real signal \
                moves the other way.", freq_hz / 1e3, dbc, irr_db),
            Finding::Harmonic { ref kind, freq_hz, dbc } => write!(f, "HARMONIC ({}) at {:.3} kHz, {:.1} dBc: nonlinearity - an overdriven stage (too much \
                gain before the ADC) or a test signal that is itself not a sine.", kind, freq_hz / 1e3, dbc),
            Finding::Spur { freq_hz, dbc } => write!(f, "SPUR at {:.3} kHz, {:.1} dBc, not a harmonic or the image: an interferer, a clock \
                product, or a second signal in the band.", freq_hz / 1e3, dbc),
            Finding::ReceiverNoiseOnly { floor_dbfs_hz, local_db, swing_db } => write!(f, "RECEIVER NOISE ONLY: nothing above the floor ({:.1} dBFS/Hz): no part of the band stands \
            over its neighbours ({:+.2} dB, the most) and the power holds still ({:.2} dB from segment to segment), \
            as the receiver's own noise does; raise the gain (CLIPPING is the limit).",
            floor_dbfs_hz, local_db, swing_db),
            Finding::NoTone { floor_dbfs_hz: Some(hz) } => write!(f, "NO TONE: no bin stands {TONE_DB:.0} dB above the floor ({hz:.1} dBFS/Hz); a noise-like \
                or wideband signal - read the level, the floor and the spectrum's shape."),
            Finding::NoTone { floor_dbfs_hz: None } => write!(f, "NO TONE: no bin stands out alone; several components and no floor - read the spectrum."),
        }
    }
}

#[cfg(test)]
// test signals and packets are made with plain casts: the lints above
// are for the code that reads and writes the format
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_possible_wrap, clippy::cast_lossless)]
mod tests {
    use super::*;

    /// A read returns what it has; a pair split across two reads
    /// is one pair, and only a file that ends in a half pair is an error.
    #[test]
    fn pairs_take_reads_of_any_length() {
        /// A reader that hands out at most 3 bytes per read.
        struct Trickle<'a>(&'a [u8]);
        impl std::io::Read for Trickle<'_> {
            fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
                let k = buf.len().min(3).min(self.0.len());
                buf[..k].copy_from_slice(&self.0[..k]);
                self.0 = &self.0[k..];
                Ok(k)
            }
        }
        let vals: Vec<i16> = (-500..500).collect();
        let bytes: Vec<u8> = vals.iter().flat_map(|v| v.to_le_bytes()).collect();
        let got: Vec<(i16, i16)> = pairs(Trickle(&bytes), 0).map(Result::unwrap).collect();
        assert_eq!(got, vals.as_chunks::<2>().0.iter().map(|p| (p[0], p[1])).collect::<Vec<_>>());
        // negative control: a half pair at the end, once, then nothing
        let mut it = pairs(Trickle(&bytes[..bytes.len() - 2]), 0).skip(499);
        assert_eq!(it.next().unwrap().unwrap_err().kind(), io::ErrorKind::InvalidData);
        assert!(it.next().is_none());
    }

    /// A range past the file's end is an error, not a
    /// panic in the spectrum's reads.
    #[test]
    fn a_range_past_the_file_is_an_error() {
        let path = std::env::temp_dir().join(format!("b210-quality-range-{}.raw", std::process::id()));
        let bytes: Vec<u8> = signal(4096, 0.1, 1000.0, 1.0, 0.0, (0.0, 0.0), 1.0).iter().flat_map(|v| v.to_le_bytes()).collect();
        std::fs::write(&path, &bytes).unwrap();
        assert!(analyze_file_range(&path, 1e6, 1024, 0, 4096, 0).unwrap().is_some());
        let e = analyze_file_range(&path, 1e6, 1024, 2048, 4096, 0).unwrap_err();
        assert_eq!(e.kind(), io::ErrorKind::InvalidInput, "{e}");
        std::fs::remove_file(&path).ok();
    }

    /// Complex tone at `f` cycles/sample, amplitude `a`, with I scaled by
    /// `g` and Q given a phase error `phi` (radians), a DC offset, and
    /// Gaussian noise of `sigma` codes per component; rounded to codes and
    /// clipped to 12 bits as an ADC would.
    fn signal(n: usize, f: f64, a: f64, g: f64, phi: f64, dc: (f64, f64), sigma: f64) -> Vec<i16> {
        let mut seed = 12345u64;
        let mut u = || { seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                         ((seed >> 11) as f64 + 0.5) / (1u64 << 53) as f64 };
        let mut gauss = || (-2.0 * u().ln()).sqrt() * (2.0 * std::f64::consts::PI * u()).cos();
        let clip = |v: f64| v.round().clamp(-2048.0, 2047.0) as i16;
        (0..n).flat_map(|t| {
            let p = 2.0 * std::f64::consts::PI * f * t as f64;
            let i = g * a * p.cos() + dc.0 + sigma * gauss();
            let q = a * (p + phi).sin() + dc.1 + sigma * gauss();
            [clip(i), clip(q)]
        }).collect()
    }

    #[test]
    fn an_ideal_12_bit_tone_measures_at_the_quantisation_limit() {
        // -1 dBFS, off-bin: SNR = 6.02*12 + 1.76 - 1 = 73.0 dB
        let a = 2048.0 * 10f64.powf(-1.0 / 20.0);
        let s = signal(1 << 18, 0.1234567, a, 1.0, 0.0, (0.0, 0.0), 0.0);
        let r = analyze(&s, 1e6, 8192).unwrap();
        let t = r.tone.as_ref().unwrap();
        assert!((t.dbfs + 1.0).abs() < 0.05, "level {}", t.dbfs);
        assert!((t.freq - 123456.7).abs() < r.rate / 8192.0 / 10.0, "freq {}", t.freq);
        // rounding noise: 2/12 code^2 -> SNR 10 log10(a^2 * 6) = 73.0 dB
        let want = 10.0 * (a * a * 6.0).log10();
        assert!((t.figures.unwrap().snr_db - want).abs() < 1.5, "snr {} want {want}", t.figures.unwrap().snr_db);
        assert!((t.figures.unwrap().enob - 12.0).abs() < 0.3, "enob {}", t.figures.unwrap().enob);
        assert!(r.balance.irr_db > 60.0 && r.level.clipped_fraction == 0.0);
    }

    #[test]
    fn a_spur_must_clear_the_noise_by_the_stated_margin() {
        // noise alone: exponential power (the distribution of one averaged
        // segment), 4096 bins; its largest bin must not be called a spur
        let n = 4096usize;
        let mut seed = 7u64;
        let mut u = || { seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                         ((seed >> 11) as f64 + 0.5) / (1u64 << 53) as f64 };
        // each bin is the mean of `segments` exponential draws: the gamma
        // distribution the analyser's floor estimate assumes
        let power: Vec<f64> = (0..n).map(|_| (0..64).map(|_| -u().ln()).sum::<f64>() / 64.0).collect();
        let mut sp = dsp::Spectrum { power, rate: 1e6, segments: 64, segment_power: Vec::new() };
        let mut sorted = sp.power.clone();
        sorted.sort_by(f64::total_cmp);
        let median = sorted[n / 2];
        let floor = median / (1.0f64 - 1.0 / (9.0 * 64.0)).powi(3);
        assert!(spurs_of(&sp, None, floor).is_empty(), "noise's own maximum listed as a spur");
        // a line 6 dB over the floor is inside the noise's spread: not a spur
        sp.power[1000] = floor * 10f64.powf(6.0 / 10.0);
        assert!(spurs_of(&sp, None, floor).is_empty());
        // 12 dB over it is: one spur, at that bin
        sp.power[1000] = floor * 10f64.powf(12.0 / 10.0);
        let got = spurs_of(&sp, None, floor);
        assert_eq!(got.len(), 1);
        assert!((got[0].freq - sp.freq(1000)).abs() < 1.0);
    }

    #[test]
    fn snr_follows_added_noise() {
        // a = 1000 codes, sigma = 10 per component: SNR = a^2 / (2 sigma^2) = 37.0 dB
        let s = signal(1 << 17, -0.2, 1000.0, 1.0, 0.0, (0.0, 0.0), 10.0);
        let t = analyze(&s, 1e6, 4096).unwrap().tone.unwrap();
        assert!((t.figures.unwrap().snr_db - 36.99).abs() < 0.5, "snr {}", t.figures.unwrap().snr_db);
        assert!((t.freq + 200e3).abs() < 30.0, "negative frequency kept: {}", t.freq);
    }

    #[test]
    fn dc_offset_is_measured_and_reported() {
        let s = signal(1 << 16, 0.05, 800.0, 1.0, 0.0, (30.0, -40.0), 2.0);
        let r = analyze(&s, 1e6, 4096).unwrap();
        assert!((r.level.dc_i - 30.0).abs() < 0.2 && (r.level.dc_q + 40.0).abs() < 0.2);
        // |dc| = 50 codes: 20 log10(50 / 2048) = -32.2 dBFS
        assert!((r.level.dc_dbfs + 32.25).abs() < 0.1, "{}", r.level.dc_dbfs);
        assert!(findings(&r, Origin::Adc).iter().any(|f| matches!(f, Finding::DcOffset { .. })));
        // negative control: no offset, no finding
        let r0 = analyze(&signal(1 << 16, 0.05, 800.0, 1.0, 0.0, (0.0, 0.0), 2.0), 1e6, 4096).unwrap();
        assert!(!findings(&r0, Origin::Adc).iter().any(|f| matches!(f, Finding::DcOffset { .. })));
    }

    #[test]
    fn iq_imbalance_two_independent_estimates_agree_with_the_formula() {
        // g = 1.1 (0.83 dB), phi = 3 deg: IRR = 10 log10((1+2g cos+g^2)/(1-2g cos+g^2))
        let (g, phi) = (1.1f64, 3f64.to_radians());
        let c = 2.0 * g * phi.cos();
        let want = 10.0 * ((1.0 + c + g * g) / (1.0 - c + g * g)).log10();
        let s = signal(1 << 17, 0.0731, 1200.0, g, phi, (0.0, 0.0), 1.0);
        let r = analyze(&s, 1e6, 8192).unwrap();
        assert!((r.balance.gain_db - 20.0 * g.log10()).abs() < 0.02, "gain {}", r.balance.gain_db);
        assert!((r.balance.phase_deg - 3.0).abs() < 0.05, "phase {}", r.balance.phase_deg);
        assert!((r.balance.irr_db - want).abs() < 0.2, "irr {} want {want}", r.balance.irr_db);
        // the spectrum's image bin, measured independently, says the same
        let t = r.tone.as_ref().unwrap();
        let m = t.figures.unwrap().mirror_dbc.expect("the tone is far from DC: a measurable mirror");
        assert!((m + want).abs() < 0.5, "mirror {m} dBc, want {}", -want);
        assert!(r.spurs.first().is_some_and(|s| s.kind == SpurKind::Mirror));
        assert!(findings(&r, Origin::Adc).iter().any(|f| matches!(f, Finding::IqImbalance { .. })));
    }

    fn raw_file(name: &str, s: &[i16]) -> std::path::PathBuf {
        let path = std::env::temp_dir().join(format!("b210-quality-{name}-{}.raw", std::process::id()));
        let mut bytes = Vec::with_capacity(2 * s.len());
        for v in s { bytes.extend_from_slice(&v.to_le_bytes()); }
        std::fs::write(&path, bytes).unwrap();
        path
    }

    #[test]
    fn a_file_analyses_to_the_same_report_as_a_slice() {
        // the streaming path (sums, then peak/power, then segment seeks) must
        // reproduce the in-memory one exactly, not approximately
        let s = signal(1 << 17, 0.0143, 900.0, 1.003, 0.04, (3.0, -2.0), 0.3);
        let path = raw_file("same", &s);
        let a = analyze(&s, 1e6, 8192).unwrap();
        let b = analyze_file(&path, 1e6, 8192, 0).unwrap().unwrap();
        std::fs::remove_file(&path).ok();
        assert_eq!(format!("{a:?}"), format!("{b:?}"));
        // as capture writes it, left-justified: the same report from codes
        let left: Vec<i16> = s.iter().map(|v| crate::capture::to_file(*v)).collect();
        let path = raw_file("left", &left);
        let c = analyze_file(&path, 1e6, 8192, 4).unwrap().unwrap();
        std::fs::remove_file(&path).ok();
        assert_eq!(format!("{a:?}"), format!("{c:?}"));
    }

    #[test]
    fn a_file_that_is_not_whole_pairs_is_an_error_and_a_short_one_is_none() {
        let path = raw_file("odd", &[1, 2, 3]);
        assert!(matches!(analyze_file(&path, 1e6, 1024, 0), Err(e) if e.kind() == std::io::ErrorKind::InvalidData));
        std::fs::remove_file(&path).ok();
        let path = raw_file("short", &[1, 2, 3, 4, 5, 6, 7, 8]);
        assert!(analyze_file(&path, 1e6, 1024, 0).unwrap().is_none());
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn clipping_is_refused_only_above_one_value_in_a_million() {
        let level = |clipped_fraction| Level { dc_i: 0.0, dc_q: 0.0, dc_dbfs: -200.0, rms_dbfs: -20.0,
                                      peak_dbfs: 0.0, crest_db: 3.0, clipped_fraction, longest_clip: 1, all_zero: false };
        let limit = 1.0 / 1_000_000.0;
        assert!(!clipping_refuses(&level(0.0)));
        assert!(!clipping_refuses(&level(limit / 2.0)));
        assert!(clipping_refuses(&level(limit)));
        assert!(clipping_note(&level(0.0), Origin::Adc).is_none());
        // isolated: reported, kept, and with no gain advice that a single
        // rail code cannot support
        let sparse = clipping_note(&level(limit / 10.0), Origin::Adc).unwrap();
        assert!(sparse.to_string().contains("isolated") && !sparse.to_string().contains("Lower the rx gain"), "{sparse}");
        assert!(sparse.to_string().contains("longest run 1 sample time"), "{sparse}");
        // material: the saturated-capture text, with the headroom advice
        assert!(clipping_note(&level(0.01), Origin::Adc).unwrap().to_string().contains("Lower the rx gain"));
    }

    #[test]
    fn the_longest_run_separates_a_burst_edge_from_one_sample() {
        let mut s = vec![0i16; 200]; // 100 sample times
        for k in 10..15 { s[2 * k] = 2047; } // five consecutive
        let r = analyze(&s, 1e6, 64).unwrap();
        assert_eq!(r.level.longest_clip, 5);
        assert!(clipping_note(&r.level, Origin::Adc).unwrap().to_string().contains("longest clipped run is 5 sample times"));
        // one value at the other rail: a run of one sample time
        s[2 * 10..2 * 15].fill(0);
        s[2 * 50] = -2048;
        let r = analyze(&s, 1e6, 64).unwrap();
        assert_eq!(r.level.longest_clip, 1);
        assert!(clipping_note(&r.level, Origin::Adc).unwrap().to_string().contains("longest clipped run is 1 sample time"));
        // negative control: nothing at a rail, no note
        s[2 * 50] = 0;
        let r = analyze(&s, 1e6, 64).unwrap();
        assert_eq!(r.level.longest_clip, 0);
        assert!(clipping_note(&r.level, Origin::Adc).is_none());
    }

    #[test]
    fn a_clean_signal_has_no_clipping_note() {
        // negative control for the note: 30 dB below full scale, nothing at the rails
        let s = signal(1 << 15, 0.03, 512.0, 1.0, 0.0, (0.0, 0.0), 0.032);
        let r = analyze(&s, 1e6, 4096).unwrap();
        assert_eq!(r.level.clipped_fraction, 0.0);
        assert!(clipping_note(&r.level, Origin::Adc).is_none());
    }

    /// The AD9361's data-port test modes (BIST tone, PRBS, its
    /// loopback) reach the host as source "radio" but are no antenna
    /// signal: digital values, which sit at the rails by design (PRBS
    /// words), so they are reported, never refused as an ADC's clipping.
    #[test]
    fn a_chip_test_mode_is_a_digital_source() {
        assert_eq!(Origin::of("radio", None), Origin::Adc);
        for t in ["tone", "prbs", "loopback"] {
            assert_eq!(Origin::of("radio", Some(t)), Origin::Digital, "{t}");
        }
        assert_eq!(Origin::of("pattern", None), Origin::Digital);
        // PRBS-like words: every value at a code limit
        let s: Vec<i16> = (0..1u32 << 14).map(|k| if k.wrapping_mul(2654435761) >> 31 == 0 { 2047 } else { -2048 }).collect();
        let r = analyze(&s, 30.72e6, 4096).unwrap();
        let note = clipping_note(&r.level, Origin::of("radio", Some("prbs"))).unwrap();
        assert!(matches!(note, Finding::AtTheRails { .. }), "{note}");
    }

    /// Every value exactly 0 is no level. An ADC's output always moves
    /// by its own noise, so all zeros mean nothing drives the receive data
    /// port (the AD9361's loopback with nothing transmitted); "rms -200
    /// dBFS" was a log(0) clamp, and its gain advice wrong.
    #[test]
    fn all_zero_values_are_no_level() {
        let r = analyze(&vec![0i16; 2 << 14], 30.72e6, 4096).unwrap();
        for origin in [Origin::Adc, Origin::Digital] {
            let f = findings(&r, origin);
            assert!(matches!(f[0], Finding::AllZero), "{f:?}");
            assert!(f.iter().all(|n| !n.to_string().contains("rx gain") && !n.to_string().contains("dBFS")), "{f:?}");
        }
        // negative control: one code of noise is a level
        let mut s = vec![0i16; 2 << 14];
        s[1000] = 1;
        assert!(!matches!(findings(&analyze(&s, 30.72e6, 4096).unwrap(), Origin::Adc)[0], Finding::AllZero));
    }

    #[test]
    fn clipping_is_found_and_a_harmonic_classified() {
        // 6 dB over full scale: hard clipping, odd harmonics of the complex tone
        let s = signal(1 << 16, 0.03, 4096.0, 1.0, 0.0, (0.0, 0.0), 0.0);
        let r = analyze(&s, 1e6, 4096).unwrap();
        assert!(r.level.clipped_fraction > 0.1);
        let f = findings(&r, Origin::Adc);
        assert!(matches!(f[0], Finding::Clipping { .. } | Finding::ClippingIsolated { .. }), "{f:?}");
        // capture refuses a clipped stream through the same note
        let note = clipping_note(&r.level, Origin::Adc).expect("clipped: a note");
        assert_eq!(note, f[0]);
        assert!(note.to_string().contains(&format!("{:.4}%", 100.0 * r.level.clipped_fraction)), "{note}");
        assert!(r.tone.as_ref().unwrap().figures.unwrap().sfdr_dbc < 40.0);
    }

    #[test]
    fn a_real_valued_signal_is_recognised_not_misread_as_imbalance() {
        // the FPGA pattern: I = t, Q = ~t (a sawtooth and its negative)
        let s: Vec<i16> = (0..1u32 << 16).flat_map(|t| {
            let i = (t & 0xFFF) as i16; let q = (!t & 0xFFF) as i16;
            [(i << 4) >> 4, (q << 4) >> 4]
        }).collect();
        let r = analyze(&s, 30.72e6, 4096).unwrap();
        assert!(!r.balance.circular && r.balance.rho < -0.99);
        let f = findings(&r, Origin::Adc);
        assert!(f.iter().any(|x| matches!(x, Finding::RealValued { .. })) && !f.iter().any(|x| matches!(x, Finding::IqImbalance { .. })));
    }

    #[test]
    fn an_impulsive_capture_is_named_not_just_peaky() {
        // noise alone: crest about 12 dB, no finding
        let mut s = signal(1 << 16, 0.03, 0.0, 1.0, 0.0, (0.0, 0.0), 100.0);
        let r = analyze(&s, 1e6, 4096).unwrap();
        assert!(r.level.crest_db < 20.0, "noise crest {}", r.level.crest_db);
        assert!(!findings(&r, Origin::Adc).iter().any(|f| matches!(f, Finding::Impulsive { .. })));
        // four samples at +2000 codes raise the peak, not the rms
        for k in 0..4 { s[2 * (1000 + k)] = 2000; }
        let r = analyze(&s, 1e6, 4096).unwrap();
        assert!(r.level.crest_db > 20.0, "burst crest {}", r.level.crest_db);
        assert!(findings(&r, Origin::Adc).iter().any(|f| matches!(f, Finding::Impulsive { .. })), "{:?}", findings(&r, Origin::Adc));
    }

    #[test]
    fn a_tone_reads_the_same_at_every_fft_size_and_segment_offset() {
        // an artefact would be a frequency or level that depends on the
        // analysis window: the same tone, four FFT sizes and three segment
        // offsets, must read the same within one bin and 0.05 dB
        let (rate, f, a) = (1e6, 123_456.7, 1000.0);
        let s = signal(1 << 18, f / rate, a, 1.0, 0.0, (0.0, 0.0), 0.0);
        let want_db = 20.0 * (a / crate::sample::FULL_SCALE).log10();
        for n in [1024usize, 2048, 8192, 16384] {
            for off in [0usize, 123, 4096] {
                let r = analyze(&s[2 * off..], rate, n).unwrap();
                let t = r.tone.as_ref().expect("a tone");
                assert!((t.freq - f).abs() < r.rate / n as f64, "n {n} off {off}: freq {}", t.freq);
                assert!((t.dbfs - want_db).abs() < 0.05, "n {n} off {off}: level {}", t.dbfs);
                assert!((t.figures.unwrap().snr_db - 68.0).abs() < 2.0, "n {n} off {off}: snr {}", t.figures.unwrap().snr_db);
            }
        }
    }

    #[test]
    fn a_tone_near_dc_has_no_measurable_mirror() {
        // 9.4 bins from DC (outside the DC mask, so it is a tone) with a DC
        // offset: the mirror band reaches into the DC lobe, which used to be
        // read as a -17.5 dBc mirror. Nothing at -f can be separated there.
        let n = 4096;
        let s = signal(1 << 16, 9.4 / n as f64, 1500.0, 1.0, 0.0, (300.0, -200.0), 0.0);
        let r = analyze(&s, 1e6, n).unwrap();
        let t = r.tone.as_ref().unwrap();
        assert!(t.figures.unwrap().mirror_dbc.is_none(), "mirror {:?} from DC leakage", t.figures.unwrap().mirror_dbc);
        let f = findings(&r, Origin::Adc);
        assert!(!f.iter().any(|x| matches!(x, Finding::Mirror { .. })), "{f:#?}");
        assert!(!r.spurs.iter().any(|s| s.kind == SpurKind::Mirror), "{:?}", r.spurs);
        // just outside the reach: 2 x LOBE = 16 bins from DC, the mirror is
        // still over the DC lobe; 17 bins and it is measurable
        let r16 = analyze(&signal(1 << 16, 16.0 / n as f64, 1500.0, 1.0, 0.0, (0.0, 0.0), 0.0), 1e6, n).unwrap();
        assert!(r16.tone.as_ref().unwrap().figures.unwrap().mirror_dbc.is_none(), "bins touch at 16");
        let r17 = analyze(&signal(1 << 16, 17.2 / n as f64, 1500.0, 1.0, 0.0, (0.0, 0.0), 0.0), 1e6, n).unwrap();
        assert!(r17.tone.as_ref().unwrap().figures.unwrap().mirror_dbc.is_some(), "17 bins: disjoint");
    }

    #[test]
    fn a_tone_next_to_dc_is_never_counted_twice() {
        // 4 bins from DC with a strong DC offset: the lobes overlap; SINAD
        // must stay finite and at the quantisation level, never absurd
        let n = 4096;
        let s = signal(1 << 16, 4.3 / n as f64, 1500.0, 1.0, 0.0, (300.0, -200.0), 0.0);
        let t = analyze(&s, 1e6, n).unwrap().tone.unwrap();
        assert!(t.figures.unwrap().enob < 13.0 && t.figures.unwrap().enob > 8.0, "enob {}", t.figures.unwrap().enob);
        assert!(t.share > 0.0 && t.share <= 1.0 + 1e-9, "share {}", t.share);
    }

    #[test]
    fn the_one_line_summary_gives_figures_for_a_dominant_tone_only() {
        let x = Figures { snr_db: 60.0, sinad_db: 59.0, sfdr_dbc: 70.0, enob: 9.5, mirror_dbc: None };
        let t = |share: f64| Tone { freq: 1e6, dbfs: -6.0, share, figures: (share >= SINGLE_TONE_SHARE).then_some(x) };
        assert!(tone_line(&t(0.95)).contains("ENOB 9.50"));
        let l = tone_line(&t(0.25));
        assert!(l.contains("25% of the power") && !l.contains("ENOB 9"), "{l}");
    }

    #[test]
    fn a_sawtooth_is_reported_as_several_components() {
        let s: Vec<i16> = (0..1u32 << 16).flat_map(|t| { let v = ((t & 0xFFF) as i16) << 4 >> 4; [v, v / 2] }).collect();
        let r = analyze(&s, 30.72e6, 16384).unwrap();
        let t = r.tone.as_ref().unwrap();
        assert!(t.share < 0.9, "share {}", t.share);
        assert!(t.figures.is_none(), "several components: no converter figures");
        assert!(findings(&r, Origin::Adc).iter().any(|f| matches!(f, Finding::SeveralComponents { .. })));
        // negative control: a clean tone is one component
        let r1 = analyze(&signal(1 << 16, 0.1, 1500.0, 1.0, 0.0, (0.0, 0.0), 1.0), 1e6, 4096).unwrap();
        assert!(r1.tone.unwrap().share > 0.99);
    }

    /// SNR, SINAD, SFDR and ENOB are a converter's figures for one
    /// tone over its noise; a signal of several carriers has none (a GSM
    /// band read "ENOB 3.02"). Four equal carriers: their strongest holds a
    /// quarter of the power, and no converter figure is given.
    #[test]
    fn several_carriers_get_no_converter_figures() {
        let n = 1 << 16;
        let s: Vec<i16> = (0..n).flat_map(|t| {
            let (mut i, mut q) = (0.0, 0.0);
            for (k, f) in [0.05, 0.13, -0.21, 0.31].into_iter().enumerate() {
                let p = 2.0 * std::f64::consts::PI * f * t as f64 + k as f64;
                (i, q) = (i + 300.0 * p.cos(), q + 300.0 * p.sin());
            }
            [i.round() as i16, q.round() as i16]
        }).collect();
        let r = analyze(&s, 1e6, 4096).unwrap();
        assert!(r.tone.as_ref().unwrap().share < 0.3);
        let f = findings(&r, Origin::Adc);
        assert!(f.iter().any(|x| matches!(x, Finding::SeveralComponents { .. })), "{f:?}");
        // no figure: no TONE line, nothing in dBc of a tone that is not the signal
        assert!(f.iter().all(|x| !matches!(x, Finding::Tone { .. }) && !x.to_string().contains("dBc")), "{f:?}");
        // negative control: one carrier alone gets them
        let one = signal(1 << 16, 0.05, 1200.0, 1.0, 0.0, (0.0, 0.0), 1.0);
        assert!(findings(&analyze(&one, 1e6, 4096).unwrap(), Origin::Adc).iter().any(|x| matches!(x, Finding::Tone { .. })));
    }

    /// rf_tone's peak columns were NaN at every gain: a tone 20 dB
    /// over the floor bin is no TONE (TONE_DB) but is still the strongest
    /// component, at its frequency and level.
    #[test]
    fn a_weak_tone_is_the_strongest_component() {
        let s = signal(1 << 16, 0.1, 30.0, 1.0, 0.0, (0.0, 0.0), 100.0);
        let r = analyze(&s, 1e6, 4096).unwrap();
        assert!(r.tone.is_none(), "below TONE_DB: no tone");
        let (f, dbfs) = strongest(&r);
        assert!((f - 0.1e6).abs() < 1e6 / 4096.0, "{f} Hz");
        assert!((dbfs - dsp::dbfs(30.0 * 30.0)).abs() < 1.0, "{dbfs} dBFS, the tone {}", dsp::dbfs(900.0));
    }

    /// The AD9361's test tone at rate/32 was reported "floor -186.5
    /// dBFS per bin = -200.0 dBFS/Hz" beside SNR 67.8 dB: it repeats every
    /// 32 samples, its rounding error with it, so the bins between its
    /// harmonics hold only the FFT's rounding. That is no floor, and says
    /// so; with one code of noise, or a tone not periodic in the record
    /// (its quantisation white), there is one.
    #[test]
    fn a_periodic_noiseless_tone_has_no_floor() {
        let a = 1024.0;
        let s: Vec<i16> = (0..1 << 16).flat_map(|t| {
            let p = 2.0 * std::f64::consts::PI * (t % 32) as f64 / 32.0;
            [(a * p.cos()).round() as i16, (a * p.sin()).round() as i16]
        }).collect();
        let r = analyze(&s, 30.72e6, 4096).unwrap();
        assert_eq!(r.floor, Floor::None);
        let f = findings(&r, Origin::Digital);
        assert!(f.iter().any(|x| matches!(x, Finding::NoFloor)), "{f:?}");
        assert!(f.iter().all(|x| !x.to_string().contains("dBFS/Hz")), "{f:?}");
        assert!(r.tone.is_some(), "the tone is still measured");
        // controls: a floor with a code of noise, and a tone not periodic in the record
        let noisy = signal(1 << 16, 1.0 / 32.0, a, 1.0, 0.0, (0.0, 0.0), 1.0);
        assert!(matches!(analyze(&noisy, 30.72e6, 4096).unwrap().floor, Floor::Measured { .. }));
        let aperiodic = signal(1 << 16, 0.1234567, a, 1.0, 0.0, (0.0, 0.0), 0.0);
        assert!(matches!(analyze(&aperiodic, 30.72e6, 4096).unwrap().floor, Floor::Measured { .. }));
    }

    /// The same for a strong tone: b210-plot's report gave "SNR -13.7 dB, SFDR 2.1 dBc,
    /// ENOB 6.88" for a -57 dBFS interferer in a wideband 2 m capture. A
    /// tone 37 dB over the floor bin but holding a quarter of the power is
    /// a TONE with no figures at all, so no report can print any.
    #[test]
    fn an_interferer_in_a_wideband_signal_has_no_converter_figures() {
        let a = 2048.0 * 10f64.powf(-50.0 / 20.0);
        let sigma = 2048.0 * 10f64.powf(-45.0 / 20.0) / 2f64.sqrt();
        let s = signal(1 << 18, 0.1, a, 1.0, 0.0, (0.0, 0.0), sigma);
        let r = analyze(&s, 1e6, 16384).unwrap();
        let t = r.tone.as_ref().expect("30 dB over the floor bin: a tone");
        assert!(t.share < 0.5 && t.figures.is_none(), "share {}: {:?}", t.share, t.figures);
        assert!(!tone_line(t).contains("ENOB "), "{}", tone_line(t));
        assert!(findings(&r, Origin::Adc).iter().all(|f| !matches!(f, Finding::Tone { .. }) && !f.to_string().contains("dBc")));
    }

    #[test]
    fn noise_alone_has_no_tone_and_its_density_is_right() {
        // sigma = 100 per component: power 2e4 codes^2 over 1 MHz
        let s = signal(1 << 17, 0.0, 0.0, 1.0, 0.0, (0.0, 0.0), 100.0);
        let r = analyze(&s, 1e6, 2048).unwrap();
        assert!(r.tone.is_none());
        let want = dsp::dbfs(2e4 / 1e6);
        let floor = r.floor.dbfs_hz().unwrap();
        assert!((floor - want).abs() < 0.5, "floor {floor} want {want}");
        assert!((r.level.crest_db - 12.0).abs() < 3.0, "gaussian crest {}", r.level.crest_db);
    }

    /// A digital source (the FPGA pattern: I0 = t spans every code, the
    /// rails included) reaches the code limits by construction: no gain
    /// advice for it.
    #[test]
    fn a_digital_source_gets_no_gain_advice() {
        let x: Vec<i16> = (0..65_536u64).flat_map(|t| [0, 1].map(|k| crate::regs::rx_source::pattern(t, k))).collect();
        let r = analyze(&x, 30.72e6, 4096).unwrap();
        assert!(r.level.clipped_fraction > 0.0);
        let f = findings(&r, Origin::Digital);
        assert!(f.iter().all(|n| !n.to_string().contains("rx gain")), "{f:?}");
        assert!(matches!(f[0], Finding::AtTheRails { .. }), "{f:?}");
        // negative control: the same values as an ADC's get the advice
        assert!(findings(&r, Origin::Adc)[0].to_string().contains("Lower the rx gain"));
        assert_eq!((Origin::of("radio", None), Origin::of("pattern", None), Origin::of("loopback", None)),
                   (Origin::Adc, Origin::Digital, Origin::Digital));
    }

    /// Complex Gaussian noise of `sigma` codes per component, `frames`
    /// sample times, from `seed`; as f64 so a signal can be added.
    fn gaussian(frames: usize, sigma: f64, seed: u64) -> Vec<f64> {
        let mut state = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1;
        let mut u = || { state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                         ((state >> 11) as f64 + 0.5) / (1u64 << 53) as f64 };
        (0..frames).flat_map(|_| {
            let (r, a) = ((-2.0 * u().ln()).sqrt() * sigma, 2.0 * std::f64::consts::PI * u());
            [r * a.cos(), r * a.sin()]
        }).collect()
    }

    fn codes(x: &[f64]) -> Vec<i16> {
        x.iter().map(|v| v.round().clamp(-2048.0, 2047.0) as i16).collect()
    }

    /// An OFDM-like block: 4096-point symbols at `rate`, random QPSK on the
    /// subcarriers within `width` Hz around `center`, `power` codes^2 per
    /// sample time.
    fn ofdm(frames: usize, rate: f64, center: f64, width: f64, power: f64) -> Vec<f64> {
        let n = 4096;
        let df = rate / n as f64;
        let used: Vec<usize> = (0..n).filter(|k| {
            let f = if *k < n / 2 { *k as f64 } else { *k as f64 - n as f64 } * df;
            (f - center).abs() <= width / 2.0 && *k != 0
        }).collect();
        let amp = (power * n as f64 / used.len() as f64).sqrt();
        let mut state = 99u64;
        let mut bit = || { state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                           if state >> 63 == 1 { 1.0f32 } else { -1.0 } };
        let mut out = Vec::with_capacity(2 * frames);
        while out.len() < 2 * frames {
            // inverse transform by the forward one: x = conj(FFT(conj(X))) / n
            let (mut re, mut im) = (vec![0f32; n], vec![0f32; n]);
            for k in &used {
                re[*k] = amp as f32 * bit() / std::f32::consts::SQRT_2;
                im[*k] = -(amp as f32 * bit() / std::f32::consts::SQRT_2);
            }
            dsp::fft(&mut re, &mut im).unwrap();
            for t in 0..n {
                out.extend([re[t] as f64 / n as f64 * (n as f64).sqrt(), -im[t] as f64 / n as f64 * (n as f64).sqrt()]);
            }
        }
        out.truncate(2 * frames);
        out
    }

    fn noise_finding(fs: &[Finding]) -> bool {
        fs.iter().any(|f| matches!(f, Finding::ReceiverNoiseOnly { .. }))
    }

    /// n78 at gain 60 was the receiver's noise alone (rms = the floor
    /// over the band to 0.6 dB, the spectrum flat), and the only finding
    /// was "NO TONE". Noise alone is called that.
    #[test]
    fn receiver_noise_alone_is_called_that() {
        let (rate, frames) = (61.44e6, 64 * 4096);
        let r = analyze(&codes(&gaussian(frames, 20.0, 1)), rate, 4096).unwrap();
        let fs = findings(&r, Origin::Adc);
        assert!(noise_finding(&fs) && fs[0].to_string().contains("raise the gain") && fs[0].to_string().contains("CLIPPING is the limit"),
                "{fs:#?} {:?}", r.band);
        assert!(!fs.iter().any(|f| matches!(f, Finding::NoTone { .. })), "{fs:#?}");
        // a digital source's values get no gain advice
        assert!(!noise_finding(&findings(&r, Origin::Digital)));
        // forty other draws of noise: each called noise (the limits sit at a
        // false alarm of 1e-3 each)
        for seed in 2..42 {
            let r = analyze(&codes(&gaussian(frames, 20.0, seed)), rate, 4096).unwrap();
            assert!(noise_finding(&findings(&r, Origin::Adc)), "seed {seed}: {:?}", r.band);
        }
    }

    /// The board's receiver noise at 61.44 MS/s, rx bandwidth 56 MHz, gain
    /// 60, LO 4.4 GHz: dB over the median of 64 windows of 0.96 MHz, -30.72
    /// MHz first (Welch 4096 x 1024, a 0.5 s capture). The same at 4.7 and
    /// 5.0 GHz (window profiles correlated +0.97 .. +0.98). The two windows
    /// beside DC (+1.56, +1.96: the skirt's power) hold their neighbours'
    /// values; the skirt is `DC_SKIRT`.
    const BOARD_NOISE_DB: [f64; 64] = [
        2.00, 2.89, 2.83, 2.16, 1.71, 1.21, 0.82, 0.44, 0.22, 0.00, -0.09, -0.19, -0.21, -0.28, -0.29, -0.29,
        -0.24, -0.21, -0.20, -0.17, -0.11, -0.06, -0.02, -0.01, -0.04, -0.00, -0.01, 0.08, 0.16, 0.19, 0.28, 0.28,
        0.27, 0.27, 0.17, 0.07, 0.12, 0.11, 0.07, -0.02, 0.00, -0.10, -0.15, -0.14, -0.15, -0.15, -0.26, -0.26,
        -0.35, -0.29, -0.40, -0.30, -0.27, -0.17, -0.02, 0.14, 0.42, 0.74, 1.18, 1.72, 2.16, 2.77, 2.99, 2.00,
    ];

    /// The receiver's skirt around DC, as a power factor 1 + (f0 / |f|)^a:
    /// (f0 Hz, a), through the board's +12 dB at 5 kHz and +2 dB at 200 kHz
    /// (4.4 and 4.1 GHz, 16384 and 65536 points; the same in Hz at each).
    const DC_SKIRT: (f64, f64) = (108e3, 0.88);

    /// `gaussian` shaped by `BOARD_NOISE_DB` (linear between the windows'
    /// centres, around the band) and `DC_SKIRT` at `rate`: one transform of
    /// the whole record, so the noise is stationary. `frames` a power of
    /// two.
    fn board_noise(frames: usize, sigma: f64, seed: u64, rate: f64) -> Vec<f64> {
        let x = gaussian(frames, sigma, seed);
        let (mut re, mut im): (Vec<f32>, Vec<f32>) = x.as_chunks::<2>().0.iter().map(|p| (p[0] as f32, p[1] as f32)).unzip();
        dsp::fft(&mut re, &mut im).unwrap();
        let w = BOARD_NOISE_DB.len();
        for k in 0..frames {
            let f = if k < frames / 2 { k as f64 } else { k as f64 - frames as f64 } / frames as f64;
            let p = (f + 0.5) * w as f64 - 0.5;
            let (j, a) = (p.floor(), p - p.floor());
            let at = |j: f64| BOARD_NOISE_DB[(j as isize).rem_euclid(w as isize) as usize];
            let skirt = if k == 0 { 1.0 } else { 1.0 + (DC_SKIRT.0 / (f.abs() * rate)).powf(DC_SKIRT.1) };
            let g = (10f64.powf(((1.0 - a) * at(j) + a * at(j + 1.0)) / 20.0) * skirt.sqrt()) as f32;
            re[k] *= g;
            im[k] *= g;
        }
        // the inverse by the forward transform: x = conj(FFT(conj(X))) / n
        im.iter_mut().for_each(|v| *v = -*v);
        dsp::fft(&mut re, &mut im).unwrap();
        re.iter().zip(&im).flat_map(|(r, i)| [*r as f64 / frames as f64, -*i as f64 / frames as f64]).collect()
    }

    /// On the board: receiver noise alone (4.4, 4.7 and 5.0 GHz, gain
    /// 60, nothing received) was never called that. The rule compared
    /// the band with its median: the receiver's own shape (3 dB up at the
    /// edges, 2 dB at DC's sides) put its power 0.3 .. 0.4 dB over that,
    /// above a white-noise limit of 0.09 dB. Judged against the band's
    /// local shape, the same noise is noise, at the report's 4096 points
    /// and the capture's 16384.
    #[test]
    fn the_receivers_shaped_noise_is_called_receiver_noise() {
        // 64 segments of 16384 points
        let (rate, frames) = (61.44e6, 1 << 20);
        for seed in 1..6 {
            let x = codes(&board_noise(frames, 20.0, seed, rate));
            for fft in [4096, 16384] {
                let r = analyze(&x, rate, fft).unwrap();
                assert!(noise_finding(&findings(&r, Origin::Adc)), "seed {seed}, {fft} points: {:?}", r.band);
            }
        }
        // at 30.72 MS/s, 16384 points (1.9 kHz bins) the skirt around DC
        // spans more bins than DC's lobe: a window beside it against the
        // neighbours on its far side alone read it as a step (+1.27 dB on
        // the board, over the limit)
        for seed in 1..3 {
            let r = analyze(&codes(&board_noise(frames, 20.0, seed, 30.72e6)), 30.72e6, 16384).unwrap();
            assert!(noise_finding(&findings(&r, Origin::Adc)), "seed {seed}, 30.72 MS/s: {:?}", r.band);
        }
        // negative control: a 10 MHz block 10 dB over it is a signal, and
        // so is one only 3 dB over it (its edges a step against their
        // neighbours; a window against a running mean that holds it read
        // +0.5 dB, under the limit)
        let noise_power = 2.0 * 20.0 * 20.0;
        for db in [10.0, 3.0] {
            let block = ofdm(frames, rate, 12e6, 10e6, (10f64.powf(db / 10.0) - 1.0) * noise_power * 10e6 / rate);
            let x: Vec<f64> = board_noise(frames, 20.0, 1, rate).iter().zip(&block).map(|(a, b)| a + b).collect();
            for fft in [4096, 16384] {
                let r = analyze(&codes(&x), rate, fft).unwrap();
                assert!(!noise_finding(&findings(&r, Origin::Adc)), "+{db} dB, {fft} points: {:?}", r.band);
            }
        }
    }

    /// A 10 MHz OFDM-like block 10 dB above the floor's density is a
    /// signal over the noise, not noise alone; so is a burst that fills
    /// the band (a TDD downlink) - as flat as noise in frequency, it is
    /// told apart by its power over time.
    #[test]
    fn a_block_or_a_burst_above_the_floor_is_not_receiver_noise() {
        let (rate, frames, sigma) = (61.44e6, 64 * 4096, 20.0);
        let noise_power = 2.0 * sigma * sigma;
        let block = ofdm(frames, rate, 12e6, 10e6, 10.0 * noise_power * 10e6 / rate);
        let x: Vec<f64> = gaussian(frames, sigma, 1).iter().zip(&block).map(|(a, b)| a + b).collect();
        let r = analyze(&codes(&x), rate, 4096).unwrap();
        assert!(!noise_finding(&findings(&r, Origin::Adc)), "{:?}", r.band);
        let b = r.band.unwrap();
        assert!(b.local_db > b.local_limit_db, "{b:?}");
        // noise 6 dB up for a third of the time, in bursts of 1 ms
        let burst = gaussian(frames, sigma, 2);
        let x: Vec<f64> = gaussian(frames, sigma, 1).iter().zip(&burst).enumerate()
            .map(|(k, (a, b))| a + if (k / 2) % 184_320 < 61_440 { b * 3f64.sqrt() } else { 0.0 }).collect();
        let r = analyze(&codes(&x), rate, 4096).unwrap();
        assert!(!noise_finding(&findings(&r, Origin::Adc)), "{:?}", r.band);
    }

    /// A finding is matched by its kind; its words are what the tools
    /// printed when findings were strings, character for character.
    #[test]
    fn a_finding_reads_as_the_tools_print_it() {
        assert_eq!(Finding::LowLevel { peak_dbfs: -52.3, aim_dbfs: -13.0 }.to_string(),
                   "LOW LEVEL: the peak is -52.3 dBFS, 52 dB of the converter's range unused; raise the rx gain (aim for a peak near -13 dBFS).");
        assert_eq!(Finding::DcOffset { i: 40.04, q: -25.0, dbfs: -36.1, dbc: -2.5 }.to_string(),
                   "DC OFFSET: I +40.0, Q -25.0 codes (-36.1 dBFS, -2.5 dB relative to the signal) - LO leakage or baseband offset; the AD9361's BB and RF DC tracking remove it.");
        assert_eq!(Finding::ClippingIsolated { fraction: 4.8e-7, longest: 2 }.to_string(),
                   "CLIPPING, isolated: 4.8e-7 of I/Q values sit at the code limits, below the 1e-6 at which a capture is refused; the input exceeded full scale for those samples only (longest run 2 sample times).");
        assert_eq!(Finding::NoTone { floor_dbfs_hz: None }.to_string(),
                   "NO TONE: no bin stands out alone; several components and no floor - read the spectrum.");
        assert_eq!(Finding::AllZero.to_string(), ALL_ZERO);
        assert_eq!(Finding::NoFloor.to_string(), NO_FLOOR);
    }

}
