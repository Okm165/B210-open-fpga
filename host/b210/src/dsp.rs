// SPDX-License-Identifier: GPL-3.0-or-later

//! The spectral arithmetic every view and every quality metric shares.
//!
//! Units. Samples are 12-bit codes (`sample::FULL_SCALE` = 2048), I and Q of one
//! complex value x = I + jQ. Power is |x|^2 in codes^2; a complex tone of
//! amplitude A (|x| = A at every instant) has power A^2, so a full-scale
//! complex tone (A = 2048) is 0 dBFS: `dbfs(p) = 10 log10(p / 2048^2)`.
//!
//! Spectrum. Complex baseband has no mirror symmetry: a tone at +f and one
//! at -f are different signals (the IQ image of a tone sits at -f). So the
//! spectrum has all N bins, ordered from -rate/2 to +rate/2 (bin N/2 is DC):
//! bin i is at `(i - N/2) * rate / N` Hz.
//!
//! Window. A 12-bit converter has about 74 dB of SNR; a window whose
//! sidelobes are higher than that turns a tone's leakage into "noise" and
//! hides spurs beside it (Hann: -31 dB first sidelobe, falling 18 dB per
//! octave - an off-bin tone reads as 43 dB SNR). So every segment is
//! multiplied by the periodic 7-term Blackman-Harris window (sidelobes
//! below -180 dB, main lobe +-7 bins wide), as ADC test practice does when
//! the tone is not coherently sampled.
//!
//! Scaling. Parseval for the windowed segment gives sum_k |X_k|^2 =
//! N sum_t |w_t x_t|^2, so dividing by N * sum_t w_t^2 makes the bins sum
//! to the signal's power: a tone of power A^2 puts A^2 into its main lobe
//! (`LOBE` bins each side), white noise of power s^2 puts s^2 / N into each
//! bin on average. That is why a noise floor read per bin sits 10 log10(N) dB below
//! the total noise power, and why a longer FFT lowers the floor but not a
//! tone (processing gain).
//!
//! Averaging. Segments are spread evenly over the interval and their bin
//! powers averaged (Welch). Averaging K segments reduces the floor's
//! scatter by about sqrt(K) without moving its mean.

use crate::sample::Code12;

/// In-place iterative radix-2 FFT, unnormalised (a DC input of A gives N A
/// in bin 0), negative frequencies in the upper half; two slices of one
/// power-of-two length, else `FftLen` and nothing changed.
pub fn fft(re: &mut [f32], im: &mut [f32]) -> Result<(), FftLen> {
    let n = re.len();
    if !n.is_power_of_two() || im.len() != n {
        return Err(FftLen { re: n, im: im.len() });
    }
    fft_with(&twiddles(n), re, im);
    Ok(())
}

/// An FFT's input that is not two slices of one power-of-two length.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
#[error("an FFT of {re} and {im} values: it needs two slices of one power-of-two length")]
pub struct FftLen {
    pub re: usize,
    pub im: usize,
}

#[cfg(test)]
fn fft_unchecked(re: &mut [f32], im: &mut [f32]) {
    fft(re, im).expect("a power-of-two FFT");
}

/// The twiddles of an n-point FFT, stage by stage (len = 2, 4 .. n): at stage
/// `len`, exp(-2 pi i k / len) for k < len / 2, computed directly (not by
/// recurrence, which drifts at large N).
fn twiddles(n: usize) -> Vec<Vec<(f32, f32)>> {
    (1..=n.trailing_zeros()).map(|stage| {
        let len = 1usize << stage;
        let step = -2.0 * std::f64::consts::PI / len as f64;
        (0..len / 2).map(|k| {
            let a = step * k as f64;
            (a.cos() as f32, a.sin() as f32)
        }).collect()
    }).collect()
}

fn fft_with(twiddles: &[Vec<(f32, f32)>], re: &mut [f32], im: &mut [f32]) {
    let n = re.len();
    // the callers' sizes: `fft` checks them, the plans make them
    debug_assert!(n.is_power_of_two() && im.len() == n, "power-of-two FFT");
    debug_assert!(1 << twiddles.len() == n, "the twiddles of this size");
    // bit reversal: index i is read from the index with i's bits reversed
    let mut j = 0usize;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    // each stage's halves as slices of one length: no bounds check is left in
    // the loop, so the compiler vectorises it (the arithmetic is the same)
    for tw in twiddles {
        let half = tw.len();
        for (re, im) in re.chunks_exact_mut(2 * half).zip(im.chunks_exact_mut(2 * half)) {
            let ((ra, rb), (ia, ib)) = (re.split_at_mut(half), im.split_at_mut(half));
            for ((((ra, rb), ia), ib), &(cr, ci)) in ra.iter_mut().zip(rb).zip(ia).zip(ib).zip(tw) {
                let (tr, ti) = (*rb * cr - *ib * ci, *rb * ci + *ib * cr);
                (*rb, *ib) = (*ra - tr, *ia - ti);
                (*ra, *ia) = (*ra + tr, *ia + ti);
            }
        }
    }
}

/// Bins on each side of a tone's centre that hold its main lobe: the
/// window's first zero is 7 bins out, plus one for a tone between bins.
pub const LOBE: usize = 8;

/// 7-term Blackman-Harris coefficients a_m (w = sum (-1)^m a_m cos(2 pi m t / n)).
const BH7: [f64; 7] = [0.271_051_400_693_42, 0.433_297_939_234_48, 0.218_122_999_543_11, 0.065_925_446_388_03,
                       0.010_811_742_098_37, 0.000_776_584_825_22, 0.000_013_887_217_35];

/// The periodic 7-term Blackman-Harris window of `n` points.
pub fn window(n: usize) -> Vec<f32> {
    (0..n).map(|t| {
        let x = 2.0 * std::f64::consts::PI * t as f64 / n as f64;
        BH7.iter().enumerate().map(|(m, &a)| if m % 2 == 0 { a } else { -a } * (m as f64 * x).cos()).sum::<f64>() as f32
    }).collect()
}

/// The dB of a bin-centred tone's peak bin relative to its total power:
/// (sum w)^2 / (N sum w^2) = a0^2 / (a0^2 + sum_{m>0} a_m^2 / 2). A
/// full-scale tone peaks this far below 0 dBFS in a per-bin view.
pub fn peak_bin_db() -> f64 {
    let rest: f64 = BH7[1..].iter().map(|a| a * a / 2.0).sum();
    10.0 * (BH7[0] * BH7[0] / (BH7[0] * BH7[0] + rest)).log10()
}

/// How many bins of an `n`-point spectrum of noise one independent power
/// estimate spans: bins m apart are correlated by
/// |DFT(w^2)(m) / DFT(w^2)(0)|^2, which sums over m to
/// n sum w^4 / (sum w^2)^2 = 3.67 for this window. A mean of M bins has
/// the variance of M / that independent ones.
pub fn noise_bins(n: usize) -> f64 {
    let (w2, w4) = window(n).iter().fold((0.0, 0.0), |(a, b), v| (a + (*v as f64).powi(2), b + (*v as f64).powi(4)));
    n as f64 * w4 / (w2 * w2)
}

/// A two-sided power spectrum in codes^2 per bin (see the module header).
#[derive(Clone, Debug)]
pub struct Spectrum {
    /// N bins, index N/2 = DC, index 0 = -rate/2
    pub power: Vec<f64>,
    pub rate: f64,
    /// segments averaged
    pub segments: usize,
    /// each segment's power outside DC's main lobe (codes^2, the sum of
    /// its bins there): how the power moved from segment to segment
    pub segment_power: Vec<f64>,
}

impl Spectrum {
    pub fn n(&self) -> usize {
        self.power.len()
    }
    /// Bin width, Hz.
    pub fn df(&self) -> f64 {
        self.rate / self.n() as f64
    }
    /// Frequency of bin i, Hz.
    pub fn freq(&self, i: usize) -> f64 {
        (i as f64 - (self.n() / 2) as f64) * self.df()
    }
    /// The bin holding frequency f (wrapped into -rate/2 .. rate/2, so an
    /// aliased harmonic lands where the ADC puts it).
    pub fn bin(&self, f: f64) -> usize {
        let n = self.n() as i64;
        let k = (f / self.df()).round() as i64 + n / 2;
        k.rem_euclid(n) as usize
    }
    /// Sum of the bins within `half` bins of `k` (circularly).
    pub fn band(&self, k: usize, half: usize) -> f64 {
        let n = self.n();
        (0..=2 * half).map(|d| self.power[(k + n + d - half) % n]).sum()
    }
}

/// Welch spectrum of interleaved I/Q `samples`: `n` points per segment (a
/// power of two, reduced to the largest power of two that fits), averaged
/// over at most `max_segments` segments spread over the whole interval.
/// None when fewer than 16 sample times are given.
pub fn welch(samples: &[i16], n: usize, rate: f64, max_segments: usize) -> Option<Spectrum> {
    let frames = samples.len() / 2;
    welch_read(frames, n, rate, max_segments, |start, seg| {
        seg.copy_from_slice(&samples[2 * start..2 * start + seg.len()]);
    })
}

/// `welch` over a capture that is not in memory: `frames` sample times, each
/// segment fetched by `read(first_frame, segment)`, which fills
/// `2 n` interleaved I/Q values. The segment positions, window, scaling and
/// averaging are `welch`'s, so a file and a slice analyse to the same
/// numbers; only one segment is ever held.
pub fn welch_read(
    frames: usize,
    n: usize,
    rate: f64,
    max_segments: usize,
    read: impl FnMut(usize, &mut [i16]),
) -> Option<Spectrum> {
    if frames < 16 {
        return None;
    }
    let n = n.max(16).min(1 << (usize::BITS - 1 - frames.leading_zeros()));
    Some(Plan::new(n).welch_read(frames, rate, max_segments, read))
}

/// An n-point windowed transform's constants: for a caller that takes many
/// spectra of one size (b210-live), since computing them costs more than one
/// transform does.
pub struct Plan {
    window: Vec<f32>,
    twiddles: Vec<Vec<(f32, f32)>>,
    scale: f64,
}

impl Plan {
    /// `n` points, a power of two: another `n` is reduced to the largest
    /// power of two below it, at least 16, as `welch` reduces its `n`
    /// (`Plan::n` says which).
    pub fn new(n: usize) -> Plan {
        let n = 1usize << n.max(16).ilog2();
        let window = window(n);
        let scale = 1.0 / (n as f64 * window.iter().map(|v| (*v as f64).powi(2)).sum::<f64>());
        Plan { window, twiddles: twiddles(n), scale }
    }

    pub fn n(&self) -> usize {
        self.window.len()
    }

    /// `dsp::welch_read` at this size; `frames` >= n.
    pub fn welch_read(&self, frames: usize, rate: f64, max_segments: usize, mut read: impl FnMut(usize, &mut [i16])) -> Spectrum {
        let (n, w, scale) = (self.n(), &self.window, self.scale);
        let segments = (frames / n).clamp(1, max_segments.max(1));
        // segment s starts at frame s * (frames - n) / (segments - 1): the
        // first at 0, the last ending at the last frame
        let start = |s: usize| if segments > 1 { s * (frames - n) / (segments - 1) } else { 0 };
        let mut acc = vec![0f64; n];
        let (mut re, mut im) = (vec![0f32; n], vec![0f32; n]);
        let mut seg = vec![0i16; 2 * n];
        let mut segment_power = Vec::with_capacity(segments);
        for s in 0..segments {
            read(start(s), &mut seg);
            for k in 0..n {
                re[k] = seg[2 * k] as f32 * w[k];
                im[k] = seg[2 * k + 1] as f32 * w[k];
            }
            fft_with(&self.twiddles, &mut re, &mut im);
            let mut outside_dc = 0.0;
            for k in 0..n {
                // fftshift: FFT bin k (k < n/2 positive) goes to k + n/2
                let p = (re[k] as f64).powi(2) + (im[k] as f64).powi(2);
                acc[(k + n / 2) % n] += p;
                // FFT bin k is DC's main lobe within LOBE of 0 (circularly)
                if k.min(n - k) > LOBE { outside_dc += p; }
            }
            segment_power.push(outside_dc * scale);
        }
        for a in &mut acc {
            *a *= scale / segments as f64;
        }
        Spectrum { power: acc, rate, segments, segment_power }
    }
}

/// Codes^2 -> dB relative to a full-scale complex tone (|x| = 2048,
/// `sample::FULL_SCALE`), floored so an empty bin is a finite number.
pub fn dbfs(power: f64) -> f64 {
    let fs = crate::sample::FULL_SCALE;
    (10.0 * (power / (fs * fs)).log10()).max(-200.0)
}

/// A complex test tone, coherently sampled: its frequency is snapped to
/// f = m rate / L with L = 2^16 and m odd (coprime with L, so the tone
/// passes through all L phases before it repeats), and its L complex values
/// are computed once. Sample time i is then entry (i m) mod L: exact,
/// periodic, and a table lookup - computing cos/sin per value (250 M/s at
/// 2 x 30.72 MS/s) is more than one host core can do, and a tx stream then
/// underflows. Channel 0 plays +f, channel 1 -f (the conjugate), so a
/// swapped I/Q or a swapped channel shows in the spectrum. Amplitude
/// A = 2048 x 10^(dbfs/20) codes, rounded and held to the 12-bit range.
pub struct TestTone {
    table: Vec<[Code12; 2]>,
    /// The tone's frequency, in rate / L.
    pub m: u64,
}

impl TestTone {
    pub const L: u64 = 1 << 16;

    pub fn new(f: f64, rate: f64, dbfs: f64) -> TestTone {
        // the nearest odd m: 2 round((x - 1) / 2) + 1, at most one step away
        let x = f / rate * Self::L as f64;
        let m = (2 * ((x - 1.0) / 2.0).round() as i64 + 1).rem_euclid(Self::L as i64) as u64;
        let a = crate::sample::FULL_SCALE * 10f64.powf(dbfs / 20.0);
        let code = |x: f64| Code12::saturating(a * x);
        let table = (0..Self::L)
            .map(|k| {
                let p = 2.0 * std::f64::consts::PI * k as f64 / Self::L as f64;
                [code(p.cos()), code(p.sin())]
            })
            .collect();
        TestTone { table, m }
    }

    /// The frequency actually played, Hz, in -rate/2 .. rate/2.
    pub fn freq(&self, rate: f64) -> f64 {
        let m = if self.m >= Self::L / 2 { self.m as f64 - Self::L as f64 } else { self.m as f64 };
        m * rate / Self::L as f64
    }

    /// Value v (I0 Q0 I1 Q1) of sample time i, always a 12-bit code:
    /// channel 1 is the conjugate, and the conjugate of -2048 is +2047,
    /// the nearest code to +2048 (which does not exist and would wrap to
    /// -2048 on the wire).
    pub fn value(&self, i: u64, v: usize) -> i16 {
        let [c, s] = self.table[(i.wrapping_mul(self.m) % Self::L) as usize];
        match v {
            0 | 2 => c.get(),
            1 => s.get(),
            _ => s.conj().get(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_tone_is_coherent_conjugate_on_channel_1_and_matches_direct_computation() {
        let rate = 30.72e6;
        let t = TestTone::new(1.234567e6, rate, -1.0);
        assert_eq!(t.m % 2, 1, "m odd: coprime with L");
        assert!((t.freq(rate) - 1.234567e6).abs() <= rate / TestTone::L as f64, "snapped within one step");
        let a = 2048.0 * 10f64.powf(-1.0 / 20.0);
        for i in [0u64, 1, 12345, 1 << 40] {
            let p = 2.0 * std::f64::consts::PI * (t.m * (i % TestTone::L) % TestTone::L) as f64 / TestTone::L as f64;
            assert_eq!(t.value(i, 0), (a * p.cos()).round() as i16, "i={i}");
            assert_eq!(t.value(i, 1), (a * p.sin()).round() as i16, "i={i}");
            assert_eq!((t.value(i, 2), t.value(i, 3)), (t.value(i, 0), -t.value(i, 1)));
        }
        assert!(TestTone::new(-2e6, rate, 0.0).freq(rate) < 0.0, "negative frequencies stay negative");
    }

    /// A complex tone of amplitude `a` at frequency `f` cycles per sample,
    /// rounded to codes.
    pub(crate) fn tone(n: usize, f: f64, a: f64) -> Vec<i16> {
        (0..n).flat_map(|t| {
            let p = 2.0 * std::f64::consts::PI * f * t as f64;
            [(a * p.cos()).round() as i16, (a * p.sin()).round() as i16]
        }).collect()
    }

    /// A size the transform cannot take is an error, the values
    /// untouched; a plan's size is a power of two (welch's rule).
    #[test]
    fn a_size_the_fft_cannot_take_is_refused() {
        for (r, i) in [(12, 12), (16, 8), (0, 0)] {
            let (mut re, mut im) = (vec![1.0f32; r], vec![0.0f32; i]);
            assert_eq!(fft(&mut re, &mut im), Err(FftLen { re: r, im: i }));
            assert!(re.iter().all(|&v| v == 1.0));
        }
        assert_eq!(fft(&mut [1.0; 16], &mut [0.0; 16]), Ok(()));
        for (n, planned) in [(1000, 512), (1024, 1024), (3, 16), (0, 16)] {
            assert_eq!(Plan::new(n).n(), planned, "{n}");
        }
    }

    #[test]
    fn a_tone_lands_in_its_own_bin_and_nowhere_else() {
        let n = 1024;
        for k in [0usize, 1, 7, 31, 511] {
            let (mut re, mut im): (Vec<f32>, Vec<f32>) = (0..n).map(|t| {
                let a = 2.0 * std::f64::consts::PI * (k * t % n) as f64 / n as f64;
                (a.cos() as f32, a.sin() as f32)
            }).unzip();
            fft_unchecked(&mut re, &mut im);
            for i in 0..n {
                let p = (re[i] * re[i] + im[i] * im[i]) as f64;
                if i == k { assert!((p - (n * n) as f64).abs() < 1e-3 * (n * n) as f64, "k={k}: {p}"); }
                else { assert!(p < 1e-6 * (n * n) as f64, "k={k}: bin {i} = {p}"); }
            }
        }
    }

    #[test]
    fn parseval_holds_for_the_unnormalised_transform() {
        let n = 256;
        let mut seed = 1u32;
        let mut r = || { seed = seed.wrapping_mul(1664525).wrapping_add(1013904223); (seed >> 8) as f32 / 1.6e7 };
        let (re, im): (Vec<f32>, Vec<f32>) = (0..n).map(|_| (r(), r())).unzip();
        let time: f64 = re.iter().chain(&im).map(|v| (*v as f64).powi(2)).sum();
        let (mut xr, mut xi) = (re, im);
        fft_unchecked(&mut xr, &mut xi);
        let freq: f64 = xr.iter().chain(&xi).map(|v| (*v as f64).powi(2)).sum::<f64>() / n as f64;
        assert!((time - freq).abs() < 1e-4 * time);
    }

    #[test]
    fn the_conjugate_channel_stays_inside_the_12_bit_codes() {
        // at 0 dBFS the table holds -2048, whose mathematical conjugate is
        // +2048; the wire has no such code, so the nearest one (+2047) is
        // sent and must be what value() reports
        let t = TestTone::new(1e6, 30.72e6, 0.0);
        let mut saw_min = false;
        for i in 0..TestTone::L {
            let s = t.value(i, 1);
            let c = t.value(i, 3);
            assert!((-2048..=2047).contains(&c), "i {i}: {c} outside the 12-bit codes");
            if s == -2048 {
                assert_eq!(c, 2047, "i {i}: the conjugate of -2048");
                saw_min = true;
            } else {
                assert_eq!(c, -s, "i {i}");
            }
        }
        assert!(saw_min, "the most negative code was exercised");
    }

    #[test]
    fn positive_and_negative_tones_are_told_apart() {
        let rate = 1e6;
        let n = 1024;
        for f in [100e3, -100e3, 250e3, -390.625e3] {
            let s = welch(&tone(8 * n, f / rate, 1000.0), n, rate, 8).unwrap();
            let peak = (0..n).max_by(|a, b| s.power[*a].total_cmp(&s.power[*b])).unwrap();
            assert!((s.freq(peak) - f).abs() <= s.df() / 2.0, "{f}: peak at {}", s.freq(peak));
            // the mirror bin is empty: a correct complex spectrum
            assert!(s.power[s.bin(-f)] < 1e-6 * s.power[peak], "{f}: image present");
        }
    }

    /// Unrounded complex tone as f32 pairs, for window tests below the
    /// 12-bit quantisation floor.
    fn exact(n: usize, f: f64, a: f64) -> (Vec<f32>, Vec<f32>) {
        (0..n).map(|t| { let p = 2.0 * std::f64::consts::PI * f * t as f64; ((a * p.cos()) as f32, (a * p.sin()) as f32) }).unzip()
    }

    #[test]
    fn a_tone_of_amplitude_a_carries_power_a_squared() {
        // bin-centred and half-way between bins: the main lobe holds A^2
        // either way
        let (rate, n, a) = (1e6, 2048, 1500.0);
        for f in [125e3, 125e3 + rate / n as f64 / 2.0] {
            let s = welch(&tone(16 * n, f / rate, a), n, rate, 16).unwrap();
            let p = s.band(s.bin(f), LOBE);
            assert!((10.0 * (p / (a * a)).log10()).abs() < 0.01, "{f}: {} dB", 10.0 * (p / (a * a)).log10());
        }
    }

    #[test]
    fn leakage_outside_the_main_lobe_is_below_a_12_bit_floor() {
        // the worst case, a tone half-way between bins: every bin beyond
        // LOBE must be > 140 dB down (Hann gives ~-40 dB at 4 bins: fails)
        let n = 1024;
        let w = window(n);
        let f = 100.5 / n as f64;
        let (mut re, mut im) = exact(n, f, 1.0);
        for t in 0..n { re[t] *= w[t]; im[t] *= w[t]; }
        fft_unchecked(&mut re, &mut im);
        let p: Vec<f64> = (0..n).map(|k| (re[k] as f64).powi(2) + (im[k] as f64).powi(2)).collect();
        let peak = p.iter().cloned().fold(0.0, f64::max);
        for (k, v) in p.iter().enumerate() {
            let d = (k as i64 - 100).unsigned_abs().min((k as i64 - 101).unsigned_abs()) as usize;
            if d > LOBE { assert!(*v < peak * 1e-14, "bin {k}: {} dB", 10.0 * (v / peak).log10()); }
        }
        // the per-bin peak of a bin-centred tone matches the closed form
        let (mut re, mut im) = exact(n, 100.0 / n as f64, 1.0);
        for t in 0..n { re[t] *= w[t]; im[t] *= w[t]; }
        fft_unchecked(&mut re, &mut im);
        let sw2: f64 = w.iter().map(|v| (*v as f64).powi(2)).sum();
        let peak_db = 10.0 * (((re[100] as f64).powi(2) + (im[100] as f64).powi(2)) / (n as f64 * sw2)).log10();
        assert!((peak_db - peak_bin_db()).abs() < 1e-3, "{peak_db} vs {}", peak_bin_db());
    }

    /// The noise rule's limits: the bins' correlations in power, summed, are
    /// `noise_bins` (3.67), not 1 / the peak bin's share (2.63, which the
    /// first rule used).
    #[test]
    fn noise_bins_is_the_sum_of_the_bins_power_correlations() {
        let n = 4096;
        let (mut re, mut im): (Vec<f32>, Vec<f32>) = window(n).iter().map(|v| (v * v, 0.0)).unzip();
        fft_unchecked(&mut re, &mut im);
        let at = |m: usize| (re[m] as f64).powi(2) + (im[m] as f64).powi(2);
        let sum: f64 = (0..n).map(|m| at(m) / at(0)).sum();
        assert!((sum - noise_bins(n)).abs() < 1e-4, "{sum} vs {}", noise_bins(n));
        assert!((noise_bins(n) - 3.6728).abs() < 1e-3, "{}", noise_bins(n));
        assert!((1.0 / 10f64.powf(peak_bin_db() / 10.0) - 2.632).abs() < 1e-3);
    }

    #[test]
    fn white_noise_puts_its_power_spread_evenly() {
        // uniform +-q codes on I and Q: power 2 q^2 / 3 in total
        let (n, q) = (512, 1000.0f64);
        let mut seed = 7u64;
        let s: Vec<i16> = (0..64 * n * 2).map(|_| {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((((seed >> 33) as f64 / (1u64 << 31) as f64) * 2.0 - 1.0) * q) as i16
        }).collect();
        let sp = welch(&s, n, 1e6, 64).unwrap();
        let total: f64 = sp.power.iter().sum();
        assert!((total / (2.0 * q * q / 3.0) - 1.0).abs() < 0.03, "total {total}");
    }

    #[test]
    fn too_short_or_all_zero_is_handled() {
        assert!(welch(&[0; 20], 256, 1e6, 4).is_none());
        let s = welch(&[0; 4096], 256, 1e6, 4).unwrap();
        assert!(s.power.iter().all(|p| *p == 0.0) && dbfs(0.0) == -200.0);
    }

    // -- the transform against its definition ------------------------------

    /// X_k = sum_t x_t exp(-2 pi i k t / n), in f64, term by term.
    fn dft(re: &[f64], im: &[f64]) -> (Vec<f64>, Vec<f64>) {
        let n = re.len();
        (0..n).map(|k| (0..n).fold((0.0, 0.0), |(a, b), t| {
            let p = -2.0 * std::f64::consts::PI * ((k * t) % n) as f64 / n as f64;
            (a + re[t] * p.cos() - im[t] * p.sin(), b + re[t] * p.sin() + im[t] * p.cos())
        })).unzip()
    }

    /// Codes from a fixed sequence, every value -2048 ..= 2047.
    fn codes(n: usize, seed: u64) -> Vec<i16> {
        let mut x = seed | 1;
        (0..n).map(|_| {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            (x >> 52) as i16 - 2048
        }).collect()
    }

    /// The root of the summed squared differences over the root of the
    /// summed squares of `want`.
    fn relative(got: impl Iterator<Item = f64>, want: impl Iterator<Item = f64>) -> f64 {
        let (d, w) = got.zip(want).fold((0.0, 0.0), |(d, w), (g, x)| (d + (g - x).powi(2), w + x * x));
        (d / w).sqrt()
    }

    /// The fast transform is the transform: for every size up to 2048
    /// points, within f32 rounding, which grows with the stages.
    #[test]
    fn the_fft_is_the_dft() {
        for stages in 0..=11 {
            let n = 1usize << stages;
            for seed in [1, 0x5EED] {
                let x = codes(2 * n, seed + stages as u64);
                let (re0, im0): (Vec<f64>, Vec<f64>) = x.chunks(2).map(|p| (f64::from(p[0]), f64::from(p[1]))).unzip();
                let (want_re, want_im) = dft(&re0, &im0);
                let (mut re, mut im): (Vec<f32>, Vec<f32>) = re0.iter().zip(&im0).map(|(a, b)| (*a as f32, *b as f32)).unzip();
                fft(&mut re, &mut im).unwrap();
                let err = relative(re.iter().chain(&im).map(|v| f64::from(*v)), want_re.iter().chain(&want_im).copied());
                // measured: 1.2e-7 at most, at 2048 points
                assert!(err < 2e-7 * f64::from(stages + 1), "{n} points: {err:.2e}");
            }
        }
    }

    /// A plan's spectrum is the windowed transform's power, scaled and
    /// shifted as the module header says: one segment, every bin.
    #[test]
    fn a_plans_spectrum_is_the_windowed_dft() {
        for stages in [4, 7, 10] {
            let plan = Plan::new(1 << stages);
            let n = plan.n();
            let x = codes(2 * n, 7 + stages as u64);
            let sp = plan.welch_read(n, 1e6, 1, |start, seg| seg.copy_from_slice(&x[2 * start..2 * start + seg.len()]));
            let w = window(n);
            let (re, im): (Vec<f64>, Vec<f64>) = x.chunks(2).zip(&w)
                .map(|(p, w)| (f64::from(p[0]) * f64::from(*w), f64::from(p[1]) * f64::from(*w))).unzip();
            let (xr, xi) = dft(&re, &im);
            let scale = 1.0 / (n as f64 * w.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>());
            let want: Vec<f64> = (0..n).map(|i| {
                let k = (i + n / 2) % n; // bin i holds frequency i - n/2
                (xr[k].powi(2) + xi[k].powi(2)) * scale
            }).collect();
            let err = relative(sp.power.iter().copied(), want.iter().copied());
            // measured: 1.5e-7 at most, at 1024 points
            assert!(err < 4e-7 * f64::from(stages + 1), "{n} points: {err:.2e}");
            assert_eq!(sp.segments, 1);
        }
    }

}
