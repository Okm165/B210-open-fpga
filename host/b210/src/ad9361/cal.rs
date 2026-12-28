// SPDX-License-Identifier: GPL-3.0-or-later

//! The calibrations: baseband and RF DC offset, quadrature, charge pumps: methods of `Session`, the driver at work on a bus.

use super::*;

impl<B: Bus> Session<'_, B> {
    /// UHD _calibrate_baseband_dc_offset(): RF DC tracking flag reset (0x18B),
    /// settings, tracking coefficient; UHD checks 101 times, 5 ms apart.
    pub(super) fn calibrate_bb_dc(&mut self) -> Result<(), B::Error> {
        self.writes(&[(0x18B, 0x83), (0x193, 0x3F), (0x190, 0x0F), (0x194, 0x01)])?;
        self.calibrate(CAL_BB_DC, uhd_limit(101, 5))
    }

    /// UHD _calibrate_rf_dc_offset(): counts by band (below / from 4 GHz),
    /// wait count, tracking off; UHD checks 201 times, 50 ms apart; then RF DC
    /// tracking on.
    pub(super) fn calibrate_rf_dc(&mut self) -> Result<(), B::Error> {
        let counts = if self.st.lo[0] < 4e9 { [0x32, 0x24, 0x05] } else { [0x28, 0x34, 0x06] };
        self.writes(&[(0x186, counts[0]), (0x187, counts[1]), (0x188, counts[2])])?;
        self.writes(&[(0x185, 0x20), (0x18B, 0x83), (0x189, 0x30)])?;
        self.calibrate(CAL_RF_DC, uhd_limit(201, 50))?;
        self.st.rf_dc_at = self.st.gain_table.map(|band| (self.st.inputsel & 0x3F, band));
        self.w(0x18B, 0x8D)
    }

    /// UHD _calibrate_rx_quadrature(): tone level, gain index, Kexp phase and
    /// amplitude, tx mixer down (0x057), tracking off; the tx LO moved into
    /// the rx passband (rx LO + rx filter bandwidth / 2) for the calibration;
    /// UHD checks 1001 times, 5 ms apart.
    pub(super) fn calibrate_rx_quadrature(&mut self) -> Result<(), B::Error> {
        self.writes(&[(0x168, 0x03), (0x16E, 0x25), (0x16A, 0x75), (0x16B, 0x95), (0x057, 0x33), (0x169, 0xC0)])?;
        let tx = self.st.lo[1];
        self.tune_lo(Dir::Tx, self.st.lo[0] + self.st.rx_bb_bw / 2.0)?;
        self.calibrate(CAL_RX_QUAD, uhd_limit(1001, 5))?;
        self.w(0x057, 0x30)?; // tx mixers on
        self.tune_lo(Dir::Tx, tx)?;
        Ok(())
    }

    /// Run `f`, a calibration observing through the receive path, with
    /// both rx chains on (0x003 bits 7:6), and for `Dir::Tx` both tx chains
    /// too (0x002 bits 7:6); the chains as they were afterwards. A chain
    /// that is off calibrates nothing: UHD's init and rate change run every
    /// calibration with the four chains on (setup_rates), UHD after 3.15
    /// enables the rx chains around tune()'s RF DC calibration
    /// (2e56d3f858), and the TX quadrature calibration measures its tone
    /// through the rx path (UG-570 p. 13: the tone must lie in the rx
    /// filter). On an error nothing is restored: the chip is then reset
    /// before its next use (`device`).
    /// Only a register with a chain off is written.
    pub(super) fn with_chains_on(&mut self, dir: Dir, f: impl FnOnce(&mut Self) -> Result<(), B::Error>) -> Result<(), B::Error> {
        let all = CHAIN1 | CHAIN2;
        let mut off: Vec<(u16, u8)> = Vec::with_capacity(2);
        if dir == Dir::Tx && self.st.txfilt & all != all {
            off.push((0x002, self.st.txfilt));
        }
        if self.st.rxfilt & all != all {
            off.push((0x003, self.st.rxfilt));
        }
        for &(reg, filt) in &off {
            self.w(reg, filt | all)?;
        }
        f(self)?;
        self.writes(&off)
    }

    /// UHD _calibrate_tx_quadrature(), in ALERT: tracking off, then TX A and
    /// TX B (0x004 bit 6) each calibrated, the port restored; with every
    /// chain on (`with_chains_on`). Judged, when `need` is `Converge`: the
    /// port in use at the tx LO (0x004 bit 6 on entry), on the tx channels
    /// on; it must converge, ADI's phase search if it did not at UHD's
    /// phase, `Error::TxQuadCal` if none does. Every other calibration is
    /// UHD's one, and the first that missed is recorded
    /// (`tx_quadrature_miss`).
    pub(super) fn calibrate_tx_quadrature(&mut self, need: Need) -> Result<(), B::Error> {
        self.check(ENSM_STATE, 0x0F, STATE_ALERT)?;
        self.st.tx_quad_miss = None;
        let in_use = self.st.inputsel & 0x40;
        let on = if self.st.channels[1].is_empty() { Channels::BOTH } else { self.st.channels[1] };
        self.with_chains_on(Dir::Tx, |d| {
            d.w(0x169, 0xC0)?;
            let inputsel = d.st.inputsel;
            for port in [d.st.inputsel & 0xBF, d.st.inputsel | 0x40] {
                d.st.inputsel = port;
                d.w(0x004, port)?;
                let judged = need == Need::Converge && port & 0x40 == in_use;
                let status = d.tx_quadrature_routine(on, judged)?;
                if !converged(status, on) {
                    let port = if port & 0x40 != 0 { 'B' } else { 'A' };
                    if judged {
                        return Err(Error::TxQuadCal { port, status });
                    }
                    let why = if need == Need::Report { Unjudged::NothingTransmits } else { Unjudged::OtherPort };
                    d.st.tx_quad_miss.get_or_insert(TxQuadMiss { port, status, why });
                }
            }
            d.st.inputsel = inputsel;
            d.w(0x004, inputsel)?;
            if need == Need::Converge {
                d.st.tx_quad_port = Some(in_use);
            }
            Ok(())
        })
    }

    /// UHD _tx_quadrature_cal_routine(): the calibrated NCO frequency bits
    /// (0x0A3 bits 7:6) copied to the rx NCO (0x0A0) and back into 0x0A3,
    /// the two calibration tones checked against the rx filter, settings,
    /// the calibration (UHD checks 101 times, 10 ms apart). Then, not in
    /// UHD: the status on the tx channels `on`, and if `judged` and not
    /// converged ADI's search over the RX NCO phase (module header,
    /// changes from UHD). The status of the last calibration run.
    pub(super) fn tx_quadrature_routine(&mut self, on: Channels, judged: bool) -> Result<[u8; 2], B::Error> {
        let nco = self.read_regs([0x0A3])?[0] & 0xC0;
        // 0x0A0: rx NCO frequency bits 6:5, phase offset bits 4:0
        let phase_word = |phase: u8| phase | nco >> 1;
        self.w(0x0A0, phase_word(TX_QUAD_PHASE))?;
        let reg0a3 = self.read_regs([0x0A3])?[0];
        self.w(0x0A3, reg0a3 & 0x3F | nco)?;
        // tone = rate x FIR factor x (NCO + 1) / 32 x 2; the rx filter
        // passes rate / 2, within [200 kHz, 28 MHz]
        let fir = self.st.fir.expect("init sets a rate before any TX quadrature calibration");
        let tone = self.st.rate * fir.factor() as f64 * ((nco >> 6) + 1) as f64 / 32.0 * 2.0;
        let bandwidth = (self.st.rate / 2.0).clamp(0.20e6, 28e6);
        if tone > bandwidth {
            return Err(Error::CalTone { tone, bandwidth });
        }
        self.writes(&[
            (0x0A1, 0x7B), // tracking coefficient
            (0x0A9, 0xFF), // count
            (0x0A2, 0x7F), // Kexp
            (0x0A5, 0x01), // magnitude thresholds
            (0x0A6, 0x01),
            // gain table index giving TIA index 1, LPF index 0 in the band's table
            (0x0AA, if self.st.lo[0] < 1300e6 { 0x22 } else { 0x25 }),
            (0x0A4, 0xF0), // setting count
            (0x0AE, 0x00), // LPF gain index (split mode)
        ])?;
        let limit = uhd_limit(101, 10);
        self.calibrate(CAL_TX_QUAD, limit)?;
        let status = self.tx_quadrature_status()?;
        if !judged || converged(status, on) {
            return Ok(status);
        }
        // ADI ad9361_tx_quad_phase_search: every phase, then the middle of
        // the longest run that converged (circular: 31 is next to 0)
        let mut ok = [false; 32];
        for (phase, ok) in (0..32u8).zip(&mut ok) {
            self.w(0x0A0, phase_word(phase))?;
            self.calibrate(CAL_TX_QUAD, limit)?;
            *ok = converged(self.tx_quadrature_status()?, on);
        }
        match middle_of_longest_run(&ok) {
            Some(phase) => {
                self.w(0x0A0, phase_word(phase))?;
                self.calibrate(CAL_TX_QUAD, limit)?;
                self.tx_quadrature_status()
            }
            None => self.tx_quadrature_status(),
        }
    }

    /// The TX quadrature calibration's outcome per tx channel: 0x0A7 (TX1),
    /// 0x0A8 (TX2), bit 1 LO leakage converged, bit 0 sideband (quadrature)
    /// converged (UG-671 via ADI's ad9361_regs.h REG_QUAD_CAL_STATUS_TX1/2,
    /// TX1_LO_CONV, TX1_SSB_CONV). Both channels are on while it runs
    /// (`with_chains_on`), so both are read, as ADI does with two.
    pub(super) fn tx_quadrature_status(&mut self) -> Result<[u8; 2], B::Error> {
        self.read_regs([0x0A7, 0x0A8])
    }
}
