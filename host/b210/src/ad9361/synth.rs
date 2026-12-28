// SPDX-License-Identifier: GPL-3.0-or-later

//! The RF synthesizers: the LOs: methods of `Session`, the driver at work on a bus.

use super::*;

impl<B: Bus> Session<'_, B> {
    /// UHD _tune_helper(): the rx or tx synthesizer for the LO `value`; the LO
    /// reached.
    pub(super) fn tune_lo(&mut self, dir: Dir, value: f64) -> Result<f64, B::Error> {
        let what = ["rx LO", "tx LO"][dir as usize];
        let range = Error::Range { what, value, min: RF_VCO_MIN / 128.0, max: MAX_LO };
        // the nearest words (UHD 3.15 truncates the fraction: module header,
        // changes from UHD)
        let words = RfWords::for_lo(value).ok_or(range)?;
        let RfWords { nint, nfrac, k } = words;
        let div = (2 << k) as f64;
        let actual_vco = RF_REF * (nint as f64 + nfrac as f64 / RF_MOD as f64);
        let lo = actual_vco / div;
        // the tx registers are the rx ones + 0x40
        let o = 0x40 * dir as u16;
        self.st.staged.lo[dir as usize] = Some(value);
        // The port by the LO these words reach, not by the request (UHD
        // chooses it from the request): a request within half a step below
        // an edge reaches the edge, and the board's band switches
        // (`rx_band`, `tx_band`) follow this one decision.
        match dir {
            Dir::Rx => {
                // input port (0x004 bits 5:0): C 0x30, B 0x0C, A 0x03, balanced
                let port = match words.rx_band() {
                    RxBand::C => 0x30,
                    RxBand::B => 0x0C,
                    RxBand::A => 0x03,
                };
                self.st.inputsel = self.st.inputsel & 0xC0 | port;
                self.st.vcodivs = self.st.vcodivs & 0xF0 | k;
            }
            Dir::Tx => {
                // output port (0x004 bit 6): 1 B, 0 A
                self.st.inputsel = match words.tx_band() {
                    TxBand::B => self.st.inputsel | 0x40,
                    TxBand::A => self.st.inputsel & 0xBF,
                };
                self.st.vcodivs = self.st.vcodivs & 0x0F | k << 4;
            }
        }
        self.w(0x004, self.st.inputsel)?;
        self.setup_synth(o, actual_vco)?;
        self.writes(&[
            (0x233 + o, nfrac as u8),
            (0x234 + o, (nfrac >> 8) as u8),
            (0x235 + o, (nfrac >> 16) as u8),
            (0x232 + o, (nint >> 8) as u8),
            (0x231 + o, nint as u8),
            (0x005, self.st.vcodivs), // VCO dividers 2^(k + 1): rx bits 3:0, tx 7:4
        ])?;
        // 2 ms to lock (UHD), then the lock bit (0x247 bit 1), polled (ADI)
        self.wait_ms(2)?;
        self.poll_reg(0x247 + o, 0x02, 0x02, PLL_LOCK_MS)?;
        self.st.lo[dir as usize] = lo;
        self.st.rf_words[dir as usize] = Some(words);
        Ok(lo)
    }

    /// UHD _setup_synth(): VCO and loop filter settings for the VCO band of
    /// `vco` (rx registers + `o`); the fixed upper bits are UHD's.
    pub(super) fn setup_synth(&mut self, o: u16, vco: f64) -> Result<(), B::Error> {
        let band = tables::VCO_BAND.iter().position(|&edge| vco > edge).unwrap_or(tables::VCO_BAND.len() - 1);
        let [level, varactor, bias_ref, bias_tcf, cal_offset, varactor_ref, icp, c2, c1, r1, c3, r3] = tables::SYNTH[band];
        self.writes(&[
            (0x23A + o, 0x40 | level),
            (0x239 + o, 0xC0 | varactor),
            (0x242 + o, bias_ref | bias_tcf << 3),
            (0x238 + o, cal_offset << 3),
            (0x245 + o, 0x00),
            (0x251 + o, varactor_ref),
            (0x250 + o, 0x70),
            (0x23B + o, 0x80 | icp),
            (0x23E + o, c1 | c2 << 4),
            (0x23F + o, c3 | r1 << 4),
            (0x240 + o, r3),
        ])
    }

    /// UHD _calibrate_synth_charge_pumps(), in ALERT: rx, then tx; UHD checks
    /// the done bit (0x244 / 0x284 bit 7) 6 times, 1 ms apart.
    pub(super) fn calibrate_charge_pumps(&mut self) -> Result<(), B::Error> {
        self.check(ENSM_STATE, 0x0F, STATE_ALERT)?;
        for o in [0, 0x40] {
            self.w(0x23D + o, 0x04)?;
            self.poll_reg(0x244 + o, 0x80, 0x80, uhd_limit(6, 1))?;
            self.w(0x23D + o, 0x00)?;
        }
        Ok(())
    }
}
