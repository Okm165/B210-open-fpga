// SPDX-License-Identifier: GPL-3.0-or-later

//! What a configuration sets, as register words, and what the registers
//! hold, decoded: two pure values. `Target::of(cfg)` is the
//! end state a configuration's `apply` leaves, from any state before it;
//! `Readback::decode` reads the same words back from register values.
//! After `apply(cfg)` the registers read back as `Target::of(cfg)`
//! (`Readback::seen_as`). Neither is the SPI sequence, which stays the
//! driver's (UHD's order and f64 arithmetic, pinned by the golden traces):
//! `Target` is built from the deciders the sequence uses (`RfWords::for_lo`,
//! `BbWords::for_adc`, the rate bands of `filters`), so the two cannot
//! disagree on a word without that failing.
//!
//! The bandwidth registers are not here: they hold calibration results,
//! not words a configuration names.

use super::{filters, AdReg, BbWords, Dir, RfWords, RxBand, TxBand, CHAIN1, CHAIN2};
use crate::config::RadioConfig;
use crate::proto::Channels;
use crate::regs::{Bands, RadioReg};
use crate::units::{Reached, TxAtten};

/// The registers a configuration sets after its `apply`, as words. None:
/// a value the configuration leaves as it was (the LO and port of a
/// direction it does not use, the gain of an rx channel it does not use).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Target {
    /// The rx and tx synthesizers' words, by `Dir`.
    pub rf: [Option<RfWords>; 2],
    /// The BBPLL's words.
    pub bb: BbWords,
    /// 0x003 and 0x002: the rx and tx filter stages of the rate's band
    /// (bits 5:0) and the chains on (bits 7:6).
    pub rxfilt: u8,
    pub txfilt: u8,
    /// The rx gain indices (0x109, 0x10C).
    pub rx_gain: [Option<u8>; 2],
    /// The tx attenuation words (0x073 + 0x074 bit 0, 0x075 + 0x076 bit 0):
    /// a channel the configuration does not transmit on is at the most.
    pub tx_atten: [u16; 2],
    /// The chip's input and output ports (0x004 bits 5:0 and 6), as bands.
    pub rx_port: Option<RxBand>,
    pub tx_port: Option<TxBand>,
    /// The FPGA's band-select switches (BANDS): the same bands.
    pub switch_rx: Option<RxBand>,
    pub switch_tx: Option<TxBand>,
    /// The FPGA's RADIO: out of reset, the data port in the configuration's
    /// mode. A configuration with no chain on sets no mode (nothing
    /// streams; the device leaves the port as it was).
    pub radio: RadioReg,
}

/// 0x002/0x003 bits 7:6 for the channels on.
fn chain_bits(c: Channels) -> u8 {
    let on = |ch: usize, bit: u8| if c.contains(ch) { bit } else { 0 };
    on(0, CHAIN1) | on(1, CHAIN2)
}

impl Target {
    /// The registers `cfg` sets. Its rate, LOs and gains are whole numbers,
    /// each exact in the f64 the driver's deciders take.
    pub fn of(cfg: &RadioConfig) -> Target {
        let rate = cfg.rate().get();
        let (rx_stages, tx_stages, _) = filters(rate as f64);
        // the ADC clock: rate x the rx decimation, exact (below 2^53)
        let adc = rate * super::rate_change(rx_stages) as u64;
        let bb = BbWords::for_adc(adc as f64).expect("a configuration's rate has its ADC clock in range");
        let words = |lo: Option<crate::units::LoHz>| lo.map(|f| RfWords::for_lo(f.as_f64()).expect("an LoHz has a divider"));
        let rf = [words(cfg.rx().map(|r| r.lo())), words(cfg.tx().map(|t| t.lo()))];
        let chains = cfg.chains();
        let mut rx_gain = [None; 2];
        if let Some(rx) = cfg.rx() {
            for (c, g) in rx.chans().iter() {
                rx_gain[c.index()] = Some(g.get());
            }
        }
        let mut tx_atten = [TxAtten::MUTE.get(); 2];
        if let Some(tx) = cfg.tx() {
            for (c, a) in tx.chans().iter() {
                tx_atten[c.index()] = a.get();
            }
        }
        let (rx_band, tx_band) = (rf[0].map(RfWords::rx_band), rf[1].map(RfWords::tx_band));
        Target {
            rf,
            bb,
            rxfilt: rx_stages | chain_bits(chains.rx),
            txfilt: tx_stages | chain_bits(chains.tx),
            rx_gain,
            tx_atten,
            rx_port: rx_band,
            tx_port: tx_band,
            switch_rx: rx_band,
            switch_tx: tx_band,
            radio: RadioReg { resetb: true, port: cfg.port_mode() },
        }
    }
}

/// What the registers hold, decoded.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Readback {
    /// The rx and tx synthesizers' words, by `Dir`; None: words this driver
    /// never writes (a chip in reset reads 0).
    pub rf: [Option<RfWords>; 2],
    /// The BBPLL's words; None likewise, or a reference scaler (0x045) this
    /// driver never sets.
    pub bb: Option<BbWords>,
    pub rxfilt: u8,
    pub txfilt: u8,
    pub rx_gain: [u8; 2],
    pub tx_atten: [u16; 2],
    /// None: an input port value the driver never writes.
    pub rx_port: Option<RxBand>,
    pub tx_port: TxBand,
    /// The FPGA's BANDS; None: not one switch on per direction.
    pub switches: Option<Bands>,
    pub radio: RadioReg,
}

impl Readback {
    /// The AD9361 registers `decode` takes, in its order.
    pub const AD_REGS: [AdReg; 26] = {
        const R: [u16; 26] = [
            0x002, 0x003, 0x004, 0x005, 0x00A, 0x041, 0x042, 0x043, 0x044, 0x045, 0x073, 0x074, 0x075, 0x076, 0x109,
            0x10C, 0x231, 0x232, 0x233, 0x234, 0x235, 0x271, 0x272, 0x273, 0x274, 0x275,
        ];
        let mut out = [AdReg::new(0); 26];
        let mut i = 0;
        while i < 26 {
            out[i] = AdReg::new(R[i]);
            i += 1;
        }
        out
    };

    /// From the values of `AD_REGS` and the FPGA's RADIO and BANDS words.
    pub fn decode(ad: [u8; 26], radio: u32, bands: u32) -> Readback {
        let [txfilt, rxfilt, port, divs, bbpll, f2, f1, f0, nint, scaler, a0, a0h, a1, a1h, g0, g1, r @ ..] = ad;
        let [ri0, ri1, rf0, rf1, rf2, ti0, ti1, tf0, tf1, tf2] = r;
        Readback {
            rf: [
                RfWords::decode([ri0, ri1, rf0, rf1, rf2], divs & 0x0F),
                RfWords::decode([ti0, ti1, tf0, tf1, tf2], divs >> 4),
            ],
            bb: if scaler == 0 { BbWords::decode([f2, f1, f0, nint], bbpll & 0x07) } else { None },
            rxfilt,
            txfilt,
            rx_gain: [g0 & 0x7F, g1 & 0x7F],
            tx_atten: [a0 as u16 | ((a0h & 1) as u16) << 8, a1 as u16 | ((a1h & 1) as u16) << 8],
            rx_port: match port & 0x3F {
                0x30 => Some(RxBand::C),
                0x0C => Some(RxBand::B),
                0x03 => Some(RxBand::A),
                _ => None,
            },
            tx_port: if port & 0x40 != 0 { TxBand::B } else { TxBand::A },
            switches: Bands::decode(bands),
            radio: RadioReg::decode(radio),
        }
    }

    /// The LO of `dir` the words reach, exactly.
    pub fn lo(&self, dir: Dir) -> Option<Reached> {
        self.rf[dir as usize].map(RfWords::reached)
    }

    /// The rx sample rate, exactly: the ADC clock over the rx decimation.
    pub fn rate(&self) -> Option<Reached> {
        self.bb.map(|b| b.rate(self.rxfilt))
    }

    /// What `t` sets, as these registers hold it: `Some(t)` exactly when
    /// they hold every value `t` sets. None: the BBPLL words do
    /// not decode.
    pub fn seen_as(&self, t: &Target) -> Option<Target> {
        Some(Target {
            rf: [0, 1].map(|d| t.rf[d].and(self.rf[d])),
            bb: self.bb?,
            rxfilt: self.rxfilt,
            txfilt: self.txfilt,
            rx_gain: [0, 1].map(|c| t.rx_gain[c].map(|_| self.rx_gain[c])),
            tx_atten: self.tx_atten,
            rx_port: t.rx_port.and(self.rx_port),
            tx_port: t.tx_port.map(|_| self.tx_port),
            switch_rx: t.switch_rx.and(self.switches.map(|b| b.rx)),
            switch_tx: t.switch_tx.and(self.switches.map(|b| b.tx)),
            radio: if t.rxfilt & 0xC0 == 0 && t.txfilt & 0xC0 == 0 { RadioReg { port: t.radio.port, ..self.radio } } else { self.radio },
        })
    }
}

#[cfg(test)]
mod tests {
    use super::super::{BB_MOD, BB_REF, MAX_LO, MAX_RATE, MIN_LO, RF_MOD, RF_REF};
    use super::*;

    /// A xorshift stream: the same spread every run.
    fn spread(n: usize, lo: u64, hi: u64) -> Vec<u64> {
        let mut x = 0x9E37_79B9_7F4A_7C15u64;
        (0..n)
            .map(|_| {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                lo + x % (hi - lo + 1)
            })
            .collect()
    }

    /// Words <-> registers. For valid words (nfrac below the
    /// modulus, k in range, nint as the PLL takes it) decode(encode(w)) =
    /// w, and the registers read back give exactly what the words reach;
    /// words this driver never writes do not decode.
    #[test]
    fn words_and_registers_are_one_value() {
        let fracs = [0, 1, RF_MOD as u32 / 2, RF_MOD as u32 - 1].into_iter().chain(spread(40, 0, RF_MOD as u64 - 1).into_iter().map(|f| f as u32));
        let fracs: Vec<u32> = fracs.collect();
        for k in 0..=6 {
            for nint in [1, 75, 150, 0x7FF] {
                for &nfrac in &fracs {
                    let w = RfWords { nint, nfrac, k };
                    let (bytes, kk) = w.encode();
                    assert_eq!(RfWords::decode(bytes, kk), Some(w), "{w:?}");
                    // into the registers of each direction, and read back
                    let mut ad = [0u8; 26];
                    let o = [16, 21];
                    for dir in [Dir::Rx, Dir::Tx] {
                        ad[o[dir as usize]..o[dir as usize] + 5].copy_from_slice(&bytes);
                    }
                    ad[3] = k | k << 4;
                    let r = Readback::decode(ad, 0, 0);
                    assert_eq!((r.lo(Dir::Rx), r.lo(Dir::Tx)), (Some(w.reached()), Some(w.reached())), "{w:?}");
                }
            }
        }
        assert_eq!(RfWords::decode([0, 0, 5, 0, 0], 0), None, "nint 0");
        assert_eq!(RfWords::decode([1, 0, 0xF1, 0xFF, 0x7F], 0), None, "nfrac = RF_MOD");
        assert_eq!(RfWords::decode([1, 0, 0, 0, 0], 7), None, "k 7");

        let fracs: Vec<u32> = [0, 1, BB_MOD as u32 / 2, BB_MOD as u32 - 1]
            .into_iter()
            .chain(spread(40, 0, BB_MOD as u64 - 1).into_iter().map(|f| f as u32))
            .collect();
        for k in 1..=6 {
            for nint in [1, 17, 35, 0xFF] {
                for &nfrac in &fracs {
                    let w = BbWords { nint, nfrac, k };
                    let (bytes, kk) = w.encode();
                    assert_eq!(BbWords::decode(bytes, kk), Some(w), "{w:?}");
                    let mut ad = [0u8; 26];
                    ad[5..9].copy_from_slice(&bytes);
                    ad[4] = k;
                    ad[1] = 0x5E; // 0x003: HB3 HB2 HB1, FIR x2: decimation 16
                    let r = Readback::decode(ad, 0, 0);
                    assert_eq!(r.rate(), Some(Reached::new(w.adc().num(), w.adc().den() * 16)), "{w:?}");
                    ad[9] = 1;
                    assert_eq!(Readback::decode(ad, 0, 0).rate(), None, "a reference scaler this driver never sets");
                }
            }
        }
        for (bytes, k) in [([0, 0, 1, 0], 1), ([0x1F, 0xE0, 0x00, 1], 1), ([0, 0, 0, 1], 0), ([0, 0, 0, 1], 7)] {
            assert_eq!(BbWords::decode(bytes, k), None, "{bytes:?} k {k}");
        }
    }

    /// What the words reach is within half a step of the request,
    /// exactly (rationals; a tie reaches the upper words). LOs: 70 MHz,
    /// 6 GHz, every divider's octave edge +-2 Hz and a spread; ADC clocks of
    /// every whole-hertz rate band edge and a spread of rates.
    #[test]
    fn words_reach_within_half_a_step() {
        let mut los = vec![MIN_LO as u64, MAX_LO as u64];
        for k in 0..7 {
            let e = 6_000_000_000u64 >> k;
            los.extend((e - 2..=e + 2).filter(|f| (MIN_LO as u64..=MAX_LO as u64).contains(f)));
        }
        los.extend(spread(2000, MIN_LO as u64, MAX_LO as u64));
        for f in los {
            let w = RfWords::for_lo(f as f64).unwrap();
            let div = 2u128 << w.k;
            let n = w.nint as i128 * RF_MOD as i128 + w.nfrac as i128;
            // reached - f in units of 1 / (RF_MOD div): RF_REF n - f RF_MOD div;
            // half a step is RF_REF / 2 in the same units
            let d = RF_REF as i128 * n - (f as u128 * RF_MOD as u128 * div) as i128;
            assert!(2 * d.abs() <= RF_REF as i128, "LO {f}: {w:?} is {d} / {} Hz off", RF_MOD as u128 * div);
            assert!(2 * d != -(RF_REF as i128), "LO {f}: a tie reaches the upper words");
            assert_eq!(w.reached().cmp_hz(crate::units::Hz::new(f)), d.cmp(&0), "LO {f}");
        }
        let mut rates: Vec<u64> = vec![800_000, 781_250, 1_562_500, 20_000_000, 23_000_000, 40_000_000, 53_333_333, 58_000_000];
        rates.extend(spread(500, 800_000, MAX_RATE as u64));
        rates.push(MAX_RATE as u64);
        for r in rates {
            let (rx, _, _) = filters(r as f64);
            let adc = r * super::super::rate_change(rx) as u64;
            let w = BbWords::for_adc(adc as f64).unwrap();
            let n = w.nint as i128 * BB_MOD as i128 + w.nfrac as i128;
            let d = BB_REF as i128 * n - (adc as u128 * BB_MOD as u128 * (1u128 << w.k)) as i128;
            assert!(2 * d.abs() <= BB_REF as i128, "rate {r}: ADC clock {adc}: {w:?} is {d} / {} Hz off", BB_MOD as u128 * (1u128 << w.k));
            assert!(2 * d != -(BB_REF as i128), "rate {r}: a tie reaches the upper words");
        }
    }
}
