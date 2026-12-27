// SPDX-License-Identifier: GPL-3.0-or-later

//! Quantities. What the hardware counts is an integer type here, built only
//! in its range: whole hertz (`Hz` and the ranged `LoHz`, `RateHz`,
//! `RxBandwidthHz`, `TxBandwidthHz`), a gain-table index (`RxGainIndex`),
//! quarter-dB attenuation steps (`TxAtten`), a channel (`Ch`, `Chans`). What a
//! PLL's words produce is an exact rational (`Reached`); floats remain only
//! in the driver's UHD-parity arithmetic and in measurements.
//!
//! Each type's text is what a reader writes: "2.45 GHz", "800 kHz",
//! "55.5 dB", not raw floats or Rust syntax (U24): `hz` and `quantity`,
//! which the types' `Display` use.
//!
//! The ranges are the chip's, with their sources at the constants
//! (`ad9361`'s f64 limits are the same numbers; a test binds the two).

use std::fmt;

/// A number with no trailing zeros: up to 9 decimals, as exact as an f64
/// of a configuration needs (6000000001 Hz is "6.000000001 GHz").
fn trimmed(v: f64) -> String {
    let s = format!("{v:.9}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.into() }
}

/// A frequency in Hz, kHz, MHz or GHz, whichever puts it at 1 or more.
pub fn hz(v: f64) -> String {
    let a = v.abs();
    let (scale, unit) = if a >= 1e9 { (1e9, "GHz") } else if a >= 1e6 { (1e6, "MHz") } else if a >= 1e3 { (1e3, "kHz") } else { (1.0, "Hz") };
    format!("{} {unit}", trimmed(v / scale))
}

/// `v` in `unit`: Hz as `hz`, anything else as the number and the unit.
pub fn quantity(v: f64, unit: &str) -> String {
    if unit == "Hz" { hz(v) } else { format!("{} {unit}", trimmed(v)) }
}

/// Why a value is not a quantity of its type. The value is the one given,
/// so the message names it as written; a caller with a key prefixes it
/// ("rx.lo_hz = ...").
#[derive(Clone, Copy, Debug, PartialEq, thiserror::Error)]
pub enum UnitError {
    /// Not a whole number of hertz from 0 to 2^53: NaN, negative, with a
    /// fraction, or beyond the integers an f64 (a TOML number) holds exactly.
    #[error("{0}: not a whole number of hertz from 0 to 2^53")]
    NotWholeHz(f64),
    /// Outside `min` ..= `max`, in `unit`.
    #[error("{}: outside {} to {}", quantity(*.value, .unit), quantity(*.min, .unit), quantity(*.max, .unit))]
    Range { value: f64, min: f64, max: f64, unit: &'static str },
    /// Not a multiple of `step` `unit`.
    #[error("{value}: not a multiple of {step} {unit}")]
    Step { value: f64, step: f64, unit: &'static str },
}

fn in_range<T: PartialOrd + Copy + Into<f64>>(v: T, min: T, max: T, unit: &'static str) -> Result<T, UnitError> {
    if min <= v && v <= max { Ok(v) } else { Err(UnitError::Range { value: v.into(), min: min.into(), max: max.into(), unit }) }
}

// -- frequencies -------------------------------------------------------------------

/// The largest integer below which every integer is an f64: a whole number
/// of hertz read from a float (TOML numbers are f64) is exact up to here.
pub const MAX_EXACT_HZ: u64 = 1 << 53;

/// Whole hertz.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Hz(u64);

impl Hz {
    pub const fn new(hz: u64) -> Hz {
        Hz(hz)
    }

    /// `v` if it is a whole number of hertz in 0 ..= 2^53: `2.45e9` passes,
    /// `2.45e9 + 0.5`, NaN, negative values and values above 2^53 do not.
    pub fn from_f64(v: f64) -> Result<Hz, UnitError> {
        // written so that NaN fails
        if v >= 0.0 && v <= MAX_EXACT_HZ as f64 && v.fract() == 0.0 { Ok(Hz(v as u64)) } else { Err(UnitError::NotWholeHz(v)) }
    }

    pub const fn get(self) -> u64 {
        self.0
    }

    /// As an f64: exact up to 2^53.
    pub fn as_f64(self) -> f64 {
        self.0 as f64
    }
}

impl fmt::Display for Hz {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(&hz(self.as_f64()))
    }
}

/// A whole-hertz frequency in a range; each one's range and its source at
/// the type.
macro_rules! ranged_hz {
    ($(#[$doc:meta])* $name:ident, $min:expr, $max:expr) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub struct $name(u64);

        impl $name {
            pub const MIN: $name = $name($min);
            pub const MAX: $name = $name($max);

            pub fn new(hz: u64) -> Result<$name, UnitError> {
                in_range(hz as f64, Self::MIN.0 as f64, Self::MAX.0 as f64, "Hz").map(|_| $name(hz))
            }

            pub fn from_hz(hz: Hz) -> Result<$name, UnitError> {
                Self::new(hz.get())
            }

            /// `v` if it is whole hertz (`Hz::from_f64`) and in range.
            pub fn from_f64(v: f64) -> Result<$name, UnitError> {
                Self::from_hz(Hz::from_f64(v)?)
            }

            pub const fn get(self) -> u64 {
                self.0
            }

            pub const fn hz(self) -> Hz {
                Hz(self.0)
            }

            /// As an f64: exact (every range here lies below 2^53).
            pub fn as_f64(self) -> f64 {
                self.0 as f64
            }
        }

        impl fmt::Display for $name {
            fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
                f.write_str(&hz(self.as_f64()))
            }
        }
    };
}

ranged_hz!(
    /// An LO: 70 MHz ..= 6 GHz, the AD9361's and the B210's specified tuning
    /// range (UHD accepts 50 MHz .. 6 GHz, ad9361_ctrl.hpp, unspecified below
    /// 70 MHz). One per direction: one synthesizer each.
    LoHz, 70_000_000, 6_000_000_000
);

ranged_hz!(
    /// A sample rate: 520 834 ..= 61 440 000 Hz, one per chip (one BBPLL, one
    /// data port). Lower: ADI's least ADC clock 25 MHz over the largest
    /// decimation 48, rounded up (no-OS MIN_ADC_CLK; UHD's 220 kHz runs the
    /// ADC at 10.6 MHz, so ours is stricter on purpose). Upper: DATA_CLK <=
    /// 61.44 MHz (UG-570 p. 92, Table 48; UHD AD9361_MAX_CLOCK_RATE). Two
    /// channels in a direction share the data port: `MAX_2CH`.
    RateHz, 520_834, 61_440_000
);

impl RateHz {
    /// The most with two channels in a direction: the data clock carries
    /// both interleaved (UHD b200_impl.cpp enforce_tick_rate_limits).
    pub const MAX_2CH: RateHz = RateHz(30_720_000);
}

ranged_hz!(
    /// An rx RF bandwidth: 800 kHz ..= 56 MHz, twice the intersection of the
    /// rx filters' one-sided clamps (BB 0.143 .. 28 MHz, TIA 0.4 .. 28 MHz:
    /// UHD ad9361_device.cpp). A configuration also needs it <= the rate.
    RxBandwidthHz, 800_000, 56_000_000
);

ranged_hz!(
    /// A tx RF bandwidth: 1.08 MHz ..= 40 MHz, twice the intersection of the
    /// tx filters' one-sided clamps (BB 0.391 .. 20 MHz, secondary 0.54 .. 20
    /// MHz: UHD ad9361_device.cpp). A configuration also needs it <= the rate.
    TxBandwidthHz, 1_080_000, 40_000_000
);

/// What a PLL's words produce, in hertz: an exact rational, kept reduced
/// (so equal values compare equal). RF: 80 MHz x (N + f / 8 388 593) /
/// 2^(k + 1); BB: 40 MHz x (N + f / 2 088 960) / 2^k / D. `to_f64` and
/// `round_hz` (ties up) are the only ways out, so a rounding is always named.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Reached {
    num: u128,
    den: u64,
}

fn gcd(mut a: u128, mut b: u128) -> u128 {
    while b != 0 {
        (a, b) = (b, a % b);
    }
    a
}

impl Reached {
    /// `num / den` hertz, reduced. Panics on `den = 0`.
    pub fn new(num: u128, den: u64) -> Reached {
        assert!(den != 0, "Reached: zero denominator");
        let g = gcd(num, den as u128).max(1);
        Reached { num: num / g, den: (den as u128 / g) as u64 }
    }

    pub const fn num(self) -> u128 {
        self.num
    }

    pub const fn den(self) -> u64 {
        self.den
    }

    /// The nearest whole hertz, a tie rounded up.
    pub fn round_hz(self) -> Hz {
        let den = self.den as u128;
        Hz(((2 * self.num + den) / (2 * den)) as u64)
    }

    /// As an f64: the whole hertz exactly (below 2^53), the fraction to the
    /// nearest f64.
    pub fn to_f64(self) -> f64 {
        let den = self.den as u128;
        (self.num / den) as f64 + (self.num % den) as f64 / self.den as f64
    }

    /// How this compares with `f`, exactly.
    pub fn cmp_hz(self, f: Hz) -> std::cmp::Ordering {
        self.num.cmp(&(f.get() as u128 * self.den as u128))
    }
}

impl fmt::Display for Reached {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(&hz(self.to_f64()))
    }
}

/// A sample rate as the FPGA's rate register counts it: whole kS/s, +-1
/// (board::sample_rate). A measurement, never a configured rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct MeasuredKsps(pub u32);

// -- control-operation times (proto::Op) ---------------------------------------------

/// A WAIT operation's time, microseconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Micros(pub u32);

/// A POLL operation's time limit, milliseconds; 0 is one try. A longer
/// limit is a chain of POLLs (ad9361::Bus).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PollMs(pub u8);

// -- gains -------------------------------------------------------------------------

/// An rx gain: the index into the AD9361's full gain table, 0 ..= 76 (UG-570
/// p. 37-38; UHD get_gain_range("RX") = 0 .. 76 step 1). **An index, not
/// dB:** its nominal dB depends on the gain table's band, about i - 3 below
/// 1.3 GHz, i - 5 for 1.3 .. 4 GHz, i - 14 above 4 GHz (theory-ad9361 3.1);
/// a step is 1 dB, so index and dB agree in steps, and the configuration's
/// key is `rx.chN.gain_db` (as UHD's `set_gain` names it). Registers 0x109
/// (rx1) and 0x10C (rx2), bits 6:0.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct RxGainIndex(u8);

impl RxGainIndex {
    pub const MAX: RxGainIndex = RxGainIndex(76);

    pub fn new(index: u8) -> Result<RxGainIndex, UnitError> {
        in_range(index, 0, Self::MAX.0, "dB").map(RxGainIndex)
    }

    /// The index a configuration's `gain_db` names: a whole number in 0 ..= 76.
    pub fn from_gain_db(db: f64) -> Result<RxGainIndex, UnitError> {
        in_range(db, 0.0, Self::MAX.0 as f64, "dB")?;
        if db.fract() != 0.0 {
            return Err(UnitError::Step { value: db, step: 1.0, unit: "dB" });
        }
        Ok(RxGainIndex(db as u8))
    }

    pub const fn get(self) -> u8 {
        self.0
    }

    /// The index as the configuration writes it (`gain_db`): exact.
    pub fn gain_db(self) -> f64 {
        self.0 as f64
    }
}

impl fmt::Display for RxGainIndex {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(&quantity(self.gain_db(), "dB"))
    }
}

/// A tx attenuation: the 9-bit word of 0.25 dB steps, 0 ..= 359 (a 360-entry
/// table, UG-570 p. 55; UHD get_gain_range("TX") = 0 .. 89.75 step 0.25).
/// The configuration writes it as a gain, 89.75 dB minus the attenuation, so
/// `MUTE` (359, 89.75 dB) is gain 0 dB. Registers 0x073/0x074 (TX1, bits 7:0
/// and 8), 0x075/0x076 (TX2).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct TxAtten(u16);

impl TxAtten {
    /// The most attenuation: 89.75 dB, gain 0 dB.
    pub const MUTE: TxAtten = TxAtten(359);
    /// The gain of no attenuation, dB.
    pub const MAX_GAIN_DB: f64 = 89.75;

    /// `word` quarter-dB steps of attenuation.
    pub fn new(word: u16) -> Result<TxAtten, UnitError> {
        in_range(word, 0, Self::MUTE.0, "quarter dB").map(TxAtten)
    }

    /// The attenuation of a configuration's gain: exact, or an error (the
    /// gain in 0 ..= 89.75 and (89.75 - gain) x 4 an integer).
    pub fn from_gain_db(db: f64) -> Result<TxAtten, UnitError> {
        in_range(db, 0.0, Self::MAX_GAIN_DB, "dB")?;
        // exact: every multiple of 0.25 in range is an f64, and so is x 4
        let quarters = (Self::MAX_GAIN_DB - db) * 4.0;
        if quarters.fract() != 0.0 {
            return Err(UnitError::Step { value: db, step: 0.25, unit: "dB" });
        }
        Ok(TxAtten(quarters as u16))
    }

    /// The word: quarter-dB steps of attenuation.
    pub const fn get(self) -> u16 {
        self.0
    }

    /// The gain as the configuration writes it, dB: exact.
    pub fn gain_db(self) -> f64 {
        Self::MAX_GAIN_DB - self.0 as f64 / 4.0
    }
}

/// The gain, as the configuration writes it.
impl fmt::Display for TxAtten {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(&quantity(self.gain_db(), "dB"))
    }
}

// -- channels ----------------------------------------------------------------------

/// One of the two channels of a direction: indexes per-channel arrays and
/// is never out of range.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Ch {
    Ch0 = 0,
    Ch1 = 1,
}

impl Ch {
    pub const ALL: [Ch; 2] = [Ch::Ch0, Ch::Ch1];

    pub const fn index(self) -> usize {
        self as usize
    }
}

impl fmt::Display for Ch {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        write!(f, "ch{}", self.index())
    }
}

/// The channels of a direction in use, each with its setting: channel 0
/// alone, or both. "No channel" and "channel 1 alone" cannot be written: a
/// one-channel data port carries channel 0 (PROTOCOL.md, channel mask).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Chans<G> {
    One(G),
    Both([G; 2]),
}

/// Why two optional channels are not a `Chans`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChansError {
    /// Neither channel.
    NoChannel,
    /// Channel 1 without channel 0.
    OnlyChannel1,
}

impl<G> Chans<G> {
    /// Channel 0 alone or both; anything else is the reason it is not.
    pub fn from_options(ch0: Option<G>, ch1: Option<G>) -> Result<Chans<G>, ChansError> {
        match (ch0, ch1) {
            (Some(a), None) => Ok(Chans::One(a)),
            (Some(a), Some(b)) => Ok(Chans::Both([a, b])),
            (None, None) => Err(ChansError::NoChannel),
            (None, Some(_)) => Err(ChansError::OnlyChannel1),
        }
    }

    pub fn count(&self) -> usize {
        match self {
            Chans::One(_) => 1,
            Chans::Both(_) => 2,
        }
    }

    /// Channel `c`'s setting, None when it is not in use.
    pub fn get(&self, c: Ch) -> Option<&G> {
        match (self, c) {
            (Chans::One(g), Ch::Ch0) => Some(g),
            (Chans::One(_), Ch::Ch1) => None,
            (Chans::Both(gs), c) => Some(&gs[c.index()]),
        }
    }

    pub fn get_mut(&mut self, c: Ch) -> Option<&mut G> {
        match (self, c) {
            (Chans::One(g), Ch::Ch0) => Some(g),
            (Chans::One(_), Ch::Ch1) => None,
            (Chans::Both(gs), c) => Some(&mut gs[c.index()]),
        }
    }

    /// The channels in use, in order, with their settings.
    pub fn iter(&self) -> impl Iterator<Item = (Ch, &G)> {
        Ch::ALL.into_iter().filter_map(move |c| self.get(c).map(|g| (c, g)))
    }

    pub fn map<H>(&self, mut f: impl FnMut(&G) -> H) -> Chans<H> {
        match self {
            Chans::One(g) => Chans::One(f(g)),
            Chans::Both([a, b]) => Chans::Both([f(a), f(b)]),
        }
    }

    /// The two channels' settings, None where one is not in use.
    pub fn to_options(&self) -> [Option<&G>; 2] {
        Ch::ALL.map(|c| self.get(c))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ad9361;

    #[test]
    fn frequencies_and_levels_read_as_written() {
        assert_eq!(hz(2.45e9), "2.45 GHz");
        assert_eq!(hz(30.72e6), "30.72 MHz");
        assert_eq!(hz(800e3), "800 kHz");
        assert_eq!(hz(1e3), "1 kHz");
        assert_eq!(hz(12.0), "12 Hz");
        assert_eq!(hz(6_000_000_001.0), "6.000000001 GHz");
        assert_eq!(hz(-1.5e6), "-1.5 MHz");
        assert_eq!(quantity(55.5, "dB"), "55.5 dB");
        assert_eq!(quantity(0.0, "dB"), "0 dB");
        // the types say the same
        assert_eq!(LoHz::new(2_450_000_000).unwrap().to_string(), "2.45 GHz");
        assert_eq!(TxAtten::from_gain_db(55.5).unwrap().to_string(), "55.5 dB");
        assert_eq!(RxGainIndex::new(60).unwrap().to_string(), "60 dB");
        assert_eq!(Ch::Ch1.to_string(), "ch1");
    }

    #[test]
    fn whole_hz_from_floats() {
        assert_eq!(Hz::from_f64(2.45e9), Ok(Hz::new(2_450_000_000)));
        assert_eq!(Hz::from_f64(2_450_000_000.0), Ok(Hz::new(2_450_000_000)));
        assert_eq!(Hz::from_f64(0.0), Ok(Hz::new(0)));
        assert_eq!(Hz::from_f64(MAX_EXACT_HZ as f64), Ok(Hz::new(MAX_EXACT_HZ)));
        for v in [2_450_000_000.5, -1.0, 0.5, f64::NAN, f64::INFINITY, -f64::INFINITY, MAX_EXACT_HZ as f64 + 2.0] {
            assert!(matches!(Hz::from_f64(v), Err(UnitError::NotWholeHz(_))), "{v}");
        }
        assert_eq!(Hz::from_f64(2_450_000_000.5).unwrap_err().to_string(),
                   "2450000000.5: not a whole number of hertz from 0 to 2^53");
    }

    /// Each range at both ends, and the same numbers as the driver's limits.
    #[test]
    fn frequency_ranges_at_both_ends() {
        fn ends<T: PartialEq + std::fmt::Debug>(new: fn(u64) -> Result<T, UnitError>, min: u64, max: u64) {
            assert!(new(min).is_ok(), "{min}");
            assert!(new(max).is_ok(), "{max}");
            assert_eq!(new(min - 1), Err(UnitError::Range { value: (min - 1) as f64, min: min as f64, max: max as f64, unit: "Hz" }));
            assert_eq!(new(max + 1), Err(UnitError::Range { value: (max + 1) as f64, min: min as f64, max: max as f64, unit: "Hz" }));
        }
        ends(LoHz::new, 70_000_000, 6_000_000_000);
        ends(RateHz::new, 520_834, 61_440_000);
        ends(RxBandwidthHz::new, 800_000, 56_000_000);
        ends(TxBandwidthHz::new, 1_080_000, 40_000_000);
        assert_eq!((LoHz::MIN.as_f64(), LoHz::MAX.as_f64()), (ad9361::MIN_LO, ad9361::MAX_LO));
        assert_eq!((RateHz::MIN.as_f64(), RateHz::MAX.as_f64()), (ad9361::MIN_RATE, ad9361::MAX_RATE));
        assert_eq!(RateHz::MAX_2CH.as_f64(), ad9361::MAX_RATE_2CH);
        assert_eq!((RxBandwidthHz::MIN.as_f64(), RxBandwidthHz::MAX.as_f64()),
                   (ad9361::MIN_RX_BANDWIDTH, ad9361::MAX_RX_BANDWIDTH));
        assert_eq!((TxBandwidthHz::MIN.as_f64(), TxBandwidthHz::MAX.as_f64()),
                   (ad9361::MIN_TX_BANDWIDTH, ad9361::MAX_TX_BANDWIDTH));
        // from floats: whole first, then the range
        assert_eq!(LoHz::from_f64(2.45e9).map(LoHz::get), Ok(2_450_000_000));
        assert!(matches!(LoHz::from_f64(2.45e9 + 0.5), Err(UnitError::NotWholeHz(_))));
        assert!(matches!(LoHz::from_f64(6.5e9), Err(UnitError::Range { .. })));
        assert_eq!(LoHz::new(6_000_000_001).unwrap_err().to_string(), "6.000000001 GHz: outside 70 MHz to 6 GHz");
    }

    /// All 77 indices, and nothing else.
    #[test]
    fn every_rx_gain_index() {
        for i in 0..=76u8 {
            let g = RxGainIndex::new(i).unwrap();
            assert_eq!((g.get(), g.gain_db()), (i, i as f64));
            assert_eq!(RxGainIndex::from_gain_db(g.gain_db()), Ok(g));
        }
        assert_eq!(RxGainIndex::MAX.get(), 76);
        assert_eq!(RxGainIndex::MAX.gain_db(), ad9361::MAX_RX_GAIN);
        for i in 77..=u8::MAX {
            assert!(RxGainIndex::new(i).is_err(), "{i}");
        }
        for db in [-1.0, 77.0, f64::NAN] {
            assert!(matches!(RxGainIndex::from_gain_db(db), Err(UnitError::Range { .. })), "{db}");
        }
        for db in [30.5, 0.25, 75.75] {
            assert_eq!(RxGainIndex::from_gain_db(db), Err(UnitError::Step { value: db, step: 1.0, unit: "dB" }));
        }
    }

    /// All 360 attenuation words, each exact as a gain and back.
    #[test]
    fn every_tx_attenuation() {
        for w in 0..=359u16 {
            let t = TxAtten::new(w).unwrap();
            assert_eq!(t.get(), w);
            assert_eq!(t.gain_db(), 89.75 - w as f64 * 0.25);
            assert_eq!(TxAtten::from_gain_db(t.gain_db()), Ok(t), "{w}");
        }
        assert_eq!(TxAtten::MUTE.get(), 359);
        assert_eq!(TxAtten::MUTE.gain_db(), 0.0);
        assert_eq!(TxAtten::from_gain_db(0.0), Ok(TxAtten::MUTE));
        assert_eq!(TxAtten::from_gain_db(89.75).map(TxAtten::get), Ok(0));
        assert_eq!(TxAtten::MAX_GAIN_DB, ad9361::MAX_TX_GAIN);
        for w in 360..=511u16 {
            assert!(TxAtten::new(w).is_err(), "{w}");
        }
        for db in [-0.25, 90.0, f64::NAN] {
            assert!(matches!(TxAtten::from_gain_db(db), Err(UnitError::Range { .. })), "{db}");
        }
        for db in [0.1, 30.3, 89.7] {
            assert_eq!(TxAtten::from_gain_db(db), Err(UnitError::Step { value: db, step: 0.25, unit: "dB" }));
        }
        assert_eq!(TxAtten::from_gain_db(0.1).unwrap_err().to_string(), "0.1: not a multiple of 0.25 dB");
    }

    #[test]
    fn reached_is_exact_and_rounds_by_name() {
        assert_eq!(Reached::new(4, 2), Reached::new(2, 1));
        assert_eq!((Reached::new(6, 4).num(), Reached::new(6, 4).den()), (3, 2));
        assert_eq!(Reached::new(0, 7), Reached::new(0, 1));
        // ties up, below and above a half
        assert_eq!(Reached::new(5, 2).round_hz(), Hz::new(3));
        assert_eq!(Reached::new(3, 2).round_hz(), Hz::new(2));
        assert_eq!(Reached::new(7, 5).round_hz(), Hz::new(1));
        assert_eq!(Reached::new(8, 5).round_hz(), Hz::new(2));
        assert_eq!(Reached::new(5, 2).to_f64(), 2.5);
        use std::cmp::Ordering::*;
        assert_eq!(Reached::new(5, 2).cmp_hz(Hz::new(2)), Greater);
        assert_eq!(Reached::new(4, 2).cmp_hz(Hz::new(2)), Equal);
        assert_eq!(Reached::new(3, 2).cmp_hz(Hz::new(2)), Less);
        // the largest RF value: 6 GHz at k = 0 is (80e6 x N x MOD) / (2 MOD), exact
        let m = 8_388_593u128;
        let r = Reached::new(80_000_000 * 150 * m, (2 * m) as u64);
        assert_eq!((r.round_hz(), r.to_f64()), (Hz::new(6_000_000_000), 6e9));
    }

    #[test]
    fn channels_are_ch0_alone_or_both() {
        assert_eq!(Chans::from_options(Some(1), None), Ok(Chans::One(1)));
        assert_eq!(Chans::from_options(Some(1), Some(2)), Ok(Chans::Both([1, 2])));
        assert_eq!(Chans::<u8>::from_options(None, None), Err(ChansError::NoChannel));
        assert_eq!(Chans::from_options(None, Some(2)), Err(ChansError::OnlyChannel1));
        let one = Chans::One(7);
        let both = Chans::Both([7, 8]);
        assert_eq!((one.count(), both.count()), (1, 2));
        assert_eq!((one.get(Ch::Ch0), one.get(Ch::Ch1)), (Some(&7), None));
        assert_eq!((both.get(Ch::Ch0), both.get(Ch::Ch1)), (Some(&7), Some(&8)));
        assert_eq!(both.iter().collect::<Vec<_>>(), [(Ch::Ch0, &7), (Ch::Ch1, &8)]);
        assert_eq!(one.iter().collect::<Vec<_>>(), [(Ch::Ch0, &7)]);
        assert_eq!(both.map(|g| g * 2), Chans::Both([14, 16]));
        assert_eq!(one.to_options(), [Some(&7), None]);
        let mut m = both;
        *m.get_mut(Ch::Ch1).unwrap() = 9;
        assert_eq!(m, Chans::Both([7, 9]));
        assert_eq!(Chans::One(7).get_mut(Ch::Ch1), None);
        assert_eq!(Ch::ALL.map(Ch::index), [0, 1]);
    }
}
