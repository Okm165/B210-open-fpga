// SPDX-License-Identifier: GPL-3.0-or-later

//! Samples: the converter's 12-bit codes, I/Q pairs of them, and the
//! channels a stream carries. The one statement of the code range: the
//! wire's packers (`proto`), the files (`capture`), the analyses (`dsp`,
//! `quality`) and the tools take it from here.

use crate::proto::Channels;
use std::ops::RangeInclusive;

/// Significant bits of the converter's values (UG-570 p. 103: 12-bit two's
/// complement). A file holds each code left-justified in its i16 (code
/// << 4), SigMF's ci16 at full scale.
pub const ADC_BITS: u32 = 12;

/// The codes: -2048 ..= 2047.
pub const CODES: RangeInclusive<i16> = -(1 << (ADC_BITS - 1))..=(1 << (ADC_BITS - 1)) - 1;

/// Full scale of the codes, |x| of a full-scale complex tone: 2048. Both
/// wire formats carry 12-bit codes (sc16 has them in its top 12 bits); every
/// analysis here works in them.
pub const FULL_SCALE: f64 = (1 << (ADC_BITS - 1)) as f64;

/// One 12-bit code.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Code12(i16);

impl Code12 {
    pub const MIN: Code12 = Code12(*CODES.start());
    pub const MAX: Code12 = Code12(*CODES.end());
    /// The number of codes: a histogram's bins (`index`).
    pub const LEVELS: usize = 1 << ADC_BITS;

    /// The code `v`, or None outside `CODES`.
    pub const fn new(v: i16) -> Option<Code12> {
        if v >= *CODES.start() && v <= *CODES.end() { Some(Code12(v)) } else { None }
    }

    /// The nearest code to `x`: rounded, and held to the range (a value
    /// past full scale clips, as the converter's would).
    pub fn saturating(x: f64) -> Code12 {
        Code12(x.round().clamp(Self::MIN.0 as f64, Self::MAX.0 as f64) as i16)
    }

    pub const fn get(self) -> i16 {
        self.0
    }

    /// 0 for `MIN` .. `LEVELS - 1` for `MAX`: a histogram's bin, never out
    /// of range.
    pub const fn index(self) -> usize {
        (self.0 as i32 - Self::MIN.0 as i32) as usize
    }

    /// The nearest code to -self: the negation of `MIN` (+2048) does not
    /// exist, so it is `MAX`.
    pub fn conj(self) -> Code12 {
        Code12::saturating(-(self.0 as f64))
    }
}

/// Whether a value is at (or past) either end of the codes: clipping.
pub fn at_rail(v: i16) -> bool {
    v <= Code12::MIN.0 || v >= Code12::MAX.0
}

/// One sample time of one channel: I and Q.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Iq {
    pub i: Code12,
    pub q: Code12,
}

/// A value that is no code: the first, and its index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
#[error("value {value} at index {index} is no 12-bit code, expected {} to {}", CODES.start(), CODES.end())]
pub struct OutOfRange {
    pub index: usize,
    pub value: i16,
}

/// Every value a code, or the first that is not.
pub fn check(values: &[i16]) -> Result<(), OutOfRange> {
    match values.iter().position(|v| !CODES.contains(v)) {
        None => Ok(()),
        Some(index) => Err(OutOfRange { index, value: values[index] }),
    }
}

/// Interleaved I, Q, I, Q, ... values, every one checked to be a code once,
/// where they were read (`capture::read_range`): whoever holds them indexes
/// a histogram by code without a check of their own. A slice of them is
/// still `&[i16]` (Deref), what the analyses take.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Codes(Vec<i16>);

impl Codes {
    pub fn new(values: Vec<i16>) -> Result<Codes, OutOfRange> {
        check(&values)?;
        Ok(Codes(values))
    }

    /// The whole sample times, in order (a trailing half pair is none).
    pub fn iq(&self) -> impl Iterator<Item = Iq> + '_ {
        // every value was checked in `new`
        self.0.as_chunks::<2>().0.iter().map(|&[i, q]| Iq { i: Code12(i), q: Code12(q) })
    }

    pub fn into_vec(self) -> Vec<i16> {
        self.0
    }
}

impl std::ops::Deref for Codes {
    type Target = [i16];

    fn deref(&self) -> &[i16] {
        &self.0
    }
}

/// The channels a stream carries: the data port's, channel 0 alone in 1R1T
/// or both in 2R2T. "No channel" and "channel 1 alone" are no stream
/// (ledger K8, HDR-1), unlike the wire's `Channels`, which is read from the
/// device and holds whatever it sends.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum StreamChannels {
    Ch0,
    Both,
}

impl StreamChannels {
    /// 1 or 2.
    pub const fn count(self) -> usize {
        match self {
            StreamChannels::Ch0 => 1,
            StreamChannels::Both => 2,
        }
    }

    /// The wire's mask: a header's [25:24], rx_ctrl [9:8].
    pub const fn wire(self) -> Channels {
        match self {
            StreamChannels::Ch0 => Channels::CH0,
            StreamChannels::Both => Channels::BOTH,
        }
    }

    /// The stream of a wire mask: None for no channel or channel 1 alone.
    pub const fn of(channels: Channels) -> Option<StreamChannels> {
        match channels.bits() {
            1 => Some(StreamChannels::Ch0),
            3 => Some(StreamChannels::Both),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// UG-570 p. 103: 12-bit two's complement, so -2048 ..= 2047 and full
    /// scale 2048; every bin of a histogram is one code.
    #[test]
    fn the_codes_are_twelve_bit_twos_complement() {
        assert_eq!(CODES, -2048..=2047);
        assert_eq!(FULL_SCALE, 2048.0);
        assert_eq!((Code12::MIN.get(), Code12::MAX.get(), Code12::LEVELS), (-2048, 2047, 4096));
        assert_eq!([-2049, -2048, 2047, 2048].map(|v| Code12::new(v).map(Code12::get)), [None, Some(-2048), Some(2047), None]);
        assert_eq!((Code12::MIN.index(), Code12::new(0).unwrap().index(), Code12::MAX.index()), (0, 2048, 4095));
        assert_eq!([-1e9, -2048.4, 0.5, 2046.6, 1e9].map(|x| Code12::saturating(x).get()), [-2048, -2048, 1, 2047, 2047]);
        assert_eq!((Code12::MIN.conj(), Code12::MAX.conj()), (Code12::MAX, Code12::new(-2047).unwrap()));
        assert_eq!([-2049, -2048, -2047, 2046, 2047].map(at_rail), [true, true, false, false, true]);
    }

    #[test]
    fn codes_are_checked_once() {
        let c = Codes::new(vec![1, -2, 2047, -2048]).unwrap();
        assert_eq!(c.iq().map(|p| (p.i.get(), p.q.get())).collect::<Vec<_>>(), [(1, -2), (2047, -2048)]);
        assert_eq!(&c[..2], [1, -2]);
        assert_eq!(Codes::new(vec![1, -2, 300, -4000]), Err(OutOfRange { index: 3, value: -4000 }));
        assert_eq!(OutOfRange { index: 2, value: 3000 }.to_string(), "value 3000 at index 2 is no 12-bit code, expected -2048 to 2047");
    }

    /// K8, HDR-1: a stream's channels are channel 0 or both; the wire's
    /// other two masks are no stream.
    #[test]
    fn a_stream_carries_channel_0_or_both() {
        use StreamChannels::*;
        assert_eq!([Ch0, Both].map(StreamChannels::count), [1, 2]);
        assert_eq!([Ch0, Both].map(StreamChannels::wire), [Channels::CH0, Channels::BOTH]);
        assert_eq!([Channels::NONE, Channels::CH0, Channels::CH1, Channels::BOTH].map(StreamChannels::of), [None, Some(Ch0), None, Some(Both)]);
    }
}
