// SPDX-License-Identifier: GPL-3.0-or-later

//! Clocks and rates: the BBPLL, the converters, the filter chain: methods of `Session`, the driver at work on a bus.

use super::*;

impl<B: Bus> Session<'_, B> {
    /// UHD _setup_rates(): the filter stages for the rate band, the BBPLL for
    /// f_adc = rate x D_rx, the DAC divider, the FIRs.
    pub(super) fn setup_rates(&mut self, rate: f64) -> Result<(), B::Error> {
        self.st.staged.rate = Some(rate);
        let all = CHAIN1 | CHAIN2; // every chain on for the calibrations
        let (rx, tx, fir) = filters(rate);
        (self.st.rxfilt, self.st.txfilt, self.st.fir) = (all | rx, all | tx, Some(fir));
        let d_rx = rate_change(rx) as f64;
        let adc = self.adc_clock(rate * d_rx)?;
        let dac = if adc > DAC_MAX {
            self.st.bbpll |= 0x08; // DAC clock = ADC clock / 2
            adc / 2.0
        } else {
            self.st.bbpll &= 0xF7;
            adc
        };
        self.writes(&[(0x002, self.st.txfilt), (0x003, self.st.rxfilt), (0x004, self.st.inputsel), (0x00A, self.st.bbpll)])?;
        self.st.rate = adc / d_rx;
        // the FIRs compute 16 taps per clock: 16 x (clock / rate) taps, at most
        // 128 (UG-671); the tx FIR's 64-tap limit applies at x1, never used
        let tx_taps = num_taps(16 * (dac / rate + 0.5) as usize);
        let rx_taps = num_taps(16 * (adc / rate + 0.5) as usize);
        self.program_fir(Dir::Tx, fir, tx_taps)?;
        self.program_fir(Dir::Rx, fir, rx_taps)
    }

    /// UHD _tune_bbvco(): the BBPLL for ADC clock `f`; the ADC clock reached.
    pub(super) fn adc_clock(&mut self, f: f64) -> Result<f64, B::Error> {
        if nearly_equal(f, self.st.staged.adc) {
            return Ok(self.st.adc_freq);
        }
        self.st.staged.adc = Some(f);
        let range = Error::Range { what: "ADC clock", value: f, min: BB_VCO_MIN / 64.0, max: BB_VCO_MAX / 2.0 };
        let words = BbWords::for_adc(f).ok_or(range)?;
        let BbWords { nint, nfrac, k } = words;
        let actual = BB_REF * (nint as f64 + nfrac as f64 / BB_MOD as f64);
        // charge pump current 150 uA at 1280 MHz, proportional to the VCO;
        // register: 25 uA steps from 25 uA
        let icp = 150e-6 * (actual / 1280e6);
        let icp_reg = (icp / 25e-6) as i32 - 1;
        self.writes(&[
            (0x045, 0x00), // REFCLK / 1 to the BBPLL
            (0x046, icp_reg as u8 & 0x3F),
            (0x048, 0xE8), // loop filter (UHD's values)
            (0x049, 0x5B),
            (0x04A, 0x35),
            (0x04B, 0xE0),
            (0x04E, 0x10), // maximum accuracy
            (0x043, nfrac as u8),
            (0x042, (nfrac >> 8) as u8),
            (0x041, (nfrac >> 16) as u8),
            (0x044, nint),
        ])?;
        // calibrate (0x03F bit 2 starts it), raise the KV and phase margin,
        // wait for lock (0x05E bit 7): UHD checks 1001 times, 2 ms apart
        self.writes(&[(0x03F, 0x05), (0x03F, 0x01), (0x04C, 0x86), (0x04D, 0x01), (0x04D, 0x05)])?;
        self.poll_reg(0x05E, 0x80, 0x80, uhd_limit(1001, 2))?;
        self.st.bbpll = self.st.bbpll & 0xF8 | k;
        self.st.bb_words = Some(words);
        self.st.bbpll_freq = actual;
        self.st.adc_freq = actual / (1 << k) as f64;
        Ok(self.st.adc_freq)
    }

    /// UHD _program_fir_filter() for both chains of `dir`, with the
    /// coefficients of `fir` for at most `max_taps` (UG-671 "FIR", the
    /// indirect programming ADI recommends).
    pub(super) fn program_fir(&mut self, dir: Dir, fir: Fir, max_taps: usize) -> Result<(), B::Error> {
        let coeffs = tables::fir(fir, max_taps);
        let taps = coeffs.len();
        let base = [0x0F0, 0x060][dir as usize];
        // base + 5: bits 7:5 taps / 16 - 1, bits 4:3 chains (3: both), bit 2
        // write, bit 1 clock on; base + 0 address, base + 1/2 coefficient low
        // and high byte, base + 4 strobed twice to store it
        let cfg = ((taps / 16 - 1) as u8 & 7) << 5 | 3 << 3;
        let (clock, write) = (1 << 1, 1 << 2);
        self.w(base + 5, cfg | clock)?;
        self.wait_ms(1)?;
        // the unused taps first (zeroed, "in case they have stale data")
        let taps_written = (taps..128).map(|a| (a, 0)).chain(coeffs.iter().enumerate().map(|(a, &c)| (a, c as u16)));
        for (addr, c) in taps_written {
            self.writes(&[
                (base, addr as u8),
                (base + 1, c as u8),
                (base + 2, (c >> 8) as u8),
                (base + 5, cfg | clock | write),
                (base + 4, 0),
                (base + 4, 0),
            ])?;
        }
        // write bit off with the clock on, then the clock off (UG-671 p. 25)
        self.w(base + 5, cfg | clock)?;
        self.w(base + 5, cfg)?;
        if dir == Dir::Rx {
            // rx FIR gain -6 dB against overflow (0x0F6: 0 +6, 1 0, 2 -6, 3 -12 dB)
            self.w(base + 6, 0x02)?;
        }
        Ok(())
    }
}
