// SPDX-License-Identifier: GPL-3.0-or-later

//! The bring-up sequence (UHD initialize()) and the register writes every step uses: methods of `Session`, the driver at work on a bus.

use super::*;

impl<B: Bus> Session<'_, B> {
    pub(super) fn w(&mut self, reg: u16, value: u8) -> Result<(), B::Error> {
        self.bus.write(AdReg::new(reg), value)
    }

    pub(super) fn poll_reg(&mut self, reg: u16, mask: u8, want: u8, ms: u32) -> Result<(), B::Error> {
        self.bus.poll(AdReg::new(reg), mask, want, ms)
    }

    pub(super) fn read_regs<const N: usize>(&mut self, regs: [u16; N]) -> Result<[u8; N], B::Error> {
        self.bus.read(regs.map(AdReg::new))
    }

    pub(super) fn writes(&mut self, list: &[(u16, u8)]) -> Result<(), B::Error> {
        list.iter().try_for_each(|&(reg, value)| self.w(reg, value))
    }

    pub(super) fn wait_ms(&mut self, ms: u32) -> Result<(), B::Error> {
        self.bus.wait(ms * 1000)
    }

    /// Fail unless `reg & mask == want` now (a single-try POLL).
    pub(super) fn check(&mut self, reg: u16, mask: u8, want: u8) -> Result<(), B::Error> {
        self.poll_reg(reg, mask, want, 0)
    }

    /// Start a calibration and wait for its bit in 0x016 to clear.
    pub(super) fn calibrate(&mut self, bit: u8, limit_ms: u32) -> Result<(), B::Error> {
        self.w(CAL_CTRL, bit)?;
        self.poll_reg(CAL_CTRL, bit, 0, limit_ms)
    }

    pub(super) fn ensm_state(&mut self) -> Result<u8, B::Error> {
        Ok(self.read_regs([ENSM_STATE])?[0] & 0x0F)
    }

    /// UHD initialize(), from the reset on.
    pub(super) fn initialize(&mut self, rx: DataPortDelays, tx: DataPortDelays) -> Result<(), B::Error> {
        // soft reset (0x000 bit 0), UHD's; kept for the golden traces, the
        // RESETB pulse before init (device::reset) being the reset that
        // counts: ADI's driver writes 0x81 here (bits 7 and 0, mirrored) and
        // only without a RESETB pin, warning that the SPI soft reset "doesn't
        // work reliably" (no-OS ad9361.c ad9361_reset). Then the product id
        // (0x037 bits 7:3; bits 2:0 are the revision: this board read 0x0A
        // over the FPGA's SPI master)
        self.writes(&[(0x000, 0x01), (0x000, 0x00)])?;
        self.wait_ms(20)?;
        ProductId::parse(self.read_regs([PRODUCT_ID.get()])?[0]).map_err(Error::on)?;
        self.writes(&[
            (0x3DF, 0x01), // undocumented; UHD: "There is not a WAT big enough for this."
            (0x2A6, 0x0E), // enable master bias
            (0x2A8, 0x0E), // bandgap trim
            (0x2AB, 0x07), // RF PLL reference = REFCLK x 2
            (0x2AC, 0xFF),
            (0x009, 0x17), // clocks on, external reference on XTAL_N (the B210's)
        ])?;
        self.wait_ms(20)?;
        self.setup_rates(50e6)?;
        // CMOS dual-port full duplex: swap I and Q on tx and rx, toggling
        // frame sync (0x010); 0x012 = 0x02: CMOS, during and after the
        // calibrations (UHD AD9361_DDR_FDD_LVCMOS); the data port delays
        self.writes(&[(0x010, 0xC8), (0x011, 0x00), (0x012, 0x02), (0x006, rx.register()), (0x007, tx.register())])?;
        // AuxDAC 1/2 words and configuration, manual control, rx/tx delays
        self.writes(&[(0x018, 0x00), (0x019, 0x00), (0x01A, 0x00), (0x01B, 0x00), (0x023, 0xFF), (0x026, 0x00)])?;
        self.writes(&[(0x030, 0x00), (0x031, 0x00), (0x032, 0x00), (0x033, 0x00)])?;
        // LNA bypass polarity inversion off (UHD: measured to align the bypass
        // and LNA phases, against the register map)
        self.w(0x022, 0x0A)?;
        // AuxADC / temperature sensor: offset, window, manual measure,
        // decimation, clock divider, enable
        self.writes(&[(0x00B, 0x00), (0x00C, 0x00), (0x00D, 0x00), (0x00F, 0x04), (0x01C, 0x10), (0x01D, 0x01)])?;
        // control outputs
        self.writes(&[(0x035, 0x01), (0x036, 0xFF)])?;
        // GPO: delay, auto enable, manual / ALERT values, rx delays, tx delays
        self.writes(&[(0x03A, 0x27), (0x020, 0x00), (0x027, 0x03)])?;
        self.writes(&[(0x028, 0x00), (0x029, 0x00), (0x02A, 0x00), (0x02B, 0x00)])?;
        self.writes(&[(0x02C, 0x00), (0x02D, 0x00), (0x02E, 0x00), (0x02F, 0x00)])?;
        // synthesizers, rx then tx: LO power, VCO LDO on, calibration Tcf
        // powered down, VCO calibration length, charge pump MSB, prescaler
        // bias, half VCO calibration clock off
        self.writes(&[(0x261, 0x00), (0x2A1, 0x00), (0x248, 0x0B), (0x288, 0x0B), (0x246, 0x02), (0x286, 0x02)])?;
        self.writes(&[(0x249, 0x8E), (0x289, 0x8E), (0x23B, 0x80), (0x27B, 0x80), (0x243, 0x0D), (0x283, 0x0D)])?;
        self.writes(&[(0x23D, 0x00), (0x27D, 0x00)])?;
        // UHD: "The order of the following process is EXTREMELY important."
        self.enter_alert()?;
        self.calibrate_charge_pumps()?;
        self.tune_lo(Dir::Rx, self.st.lo[0])?;
        self.tune_lo(Dir::Tx, self.st.lo[1])?;
        self.program_mixer_gm()?;
        self.program_gain_table()?;
        self.setup_gain_control()?;
        self.bw_filter(Dir::Rx, self.st.rate)?;
        self.bw_filter(Dir::Tx, self.st.rate)?;
        self.setup_adc()?;
        self.calibrate_bb_dc()?;
        self.calibrate_rf_dc()?;
        self.calibrate_rx_quadrature()?;
        self.after_calibrations()?;
        // the change from UHD (module header): maximum attenuation, not 0 dB
        let a = atten_word(0.0);
        self.writes(&[(0x073, a as u8), (0x074, (a >> 8) as u8 & 1), (0x075, a as u8), (0x076, (a >> 8) as u8 & 1)])?;
        // RSSI: measurement durations, weighted multipliers, delay, wait,
        // mode, power measurement duration
        self.writes(&[(0x150, 0x0E), (0x151, 0x00), (0x152, 0xFF), (0x153, 0x00), (0x154, 0x00), (0x155, 0x00)])?;
        self.writes(&[(0x156, 0x00), (0x157, 0x00), (0x158, 0x0D), (0x15C, 0x67)])?;
        // TX1 on (UHD set_active_chains(true, false, false, false)), FDD;
        // its TX quadrature calibration runs, as UHD's does, but nothing
        // transmits yet (the tx at maximum attenuation, no configuration):
        // reported, not fatal (on the board it never converges here)
        self.chains_with(Channels::NONE, Channels::CH0, Need::Report)?;
        self.w(ENSM_CTRL, TO_FDD)
    }

    /// Dual synthesizer mode with synthesizer enable control (0x015), the
    /// ENSM forced to ALERT with TX on (0x014), the ENSM enabled in FDD mode
    /// (0x013), 1 ms to settle.
    pub(super) fn enter_alert(&mut self) -> Result<(), B::Error> {
        self.writes(&[(0x015, 0x04), (ENSM_CTRL, FORCE_ALERT), (0x013, 0x01)])?;
        self.wait_ms(1)
    }

    /// The end of every full calibration: rx DC offset (0x18B) and IQ
    /// (0x169) tracking on, calibration points noted, the port in CMOS
    /// (0x012), FDD mode (0x013), dual synthesizers (0x015).
    pub(super) fn after_calibrations(&mut self) -> Result<(), B::Error> {
        self.w(0x18B, 0xAD)?;
        self.w(0x169, 0xCF)?;
        self.st.cal_lo = self.st.lo;
        self.writes(&[(0x012, 0x02), (0x013, 0x01), (0x015, 0x04)])
    }

    /// UHD set_clock_rate(), past its range check.
    pub(super) fn clock_rate(&mut self, rate: f64) -> Result<f64, B::Error> {
        if nearly_equal(rate, self.st.staged.rate) {
            return Ok(self.st.rate);
        }
        // to SLEEP/WAIT (0x014 = 0) for the BBPLL change
        let state = self.ensm_state()?;
        match state {
            STATE_ALERT => {
                self.w(ENSM_CTRL, TO_FDD)?;
                self.wait_ms(5)?;
                self.w(ENSM_CTRL, 0x00)?;
            }
            STATE_FDD => self.w(ENSM_CTRL, 0x00)?,
            s => return Err(Error::State(s)),
        }
        let chains = (self.st.txfilt & 0xC0, self.st.rxfilt & 0xC0);
        self.setup_rates(rate)?;
        self.enter_alert()?;
        self.calibrate_charge_pumps()?;
        self.tune_lo(Dir::Rx, self.st.lo[0])?;
        self.tune_lo(Dir::Tx, self.st.lo[1])?;
        self.program_mixer_gm()?;
        self.program_gain_table()?;
        self.setup_gain_control()?;
        self.reprogram_gains()?;
        self.bw_filter(Dir::Rx, self.st.rate)?;
        self.bw_filter(Dir::Tx, self.st.rate)?;
        self.setup_adc()?;
        self.calibrate_bb_dc()?;
        self.calibrate_rf_dc()?;
        self.calibrate_rx_quadrature()?;
        self.after_calibrations()?;
        if state == STATE_FDD {
            // back to FDD with the chains as they were (setup_rates enabled all)
            self.st.txfilt = self.st.txfilt & 0x3F | chains.0;
            self.st.rxfilt = self.st.rxfilt & 0x3F | chains.1;
            self.writes(&[(0x002, self.st.txfilt), (0x003, self.st.rxfilt), (ENSM_CTRL, TO_FDD)])?;
        }
        Ok(self.st.rate)
    }

    /// UHD set_active_chains(tx1, tx2, rx1, rx2), for a configuration: tx
    /// channels on need a TX quadrature calibration that converges.
    pub(super) fn chains(&mut self, rx: Channels, tx: Channels) -> Result<(), B::Error> {
        self.chains_with(rx, tx, Need::Converge)
    }

    /// `chains`, the calibration's need given.
    pub(super) fn chains_with(&mut self, rx: Channels, tx: Channels, need: Need) -> Result<(), B::Error> {
        self.st.channels = [rx, tx];
        let bits = |c: Channels| if c.contains(0) { CHAIN1 } else { 0 } | if c.contains(1) { CHAIN2 } else { 0 };
        self.st.txfilt = self.st.txfilt & 0x3F | bits(tx);
        self.st.rxfilt = self.st.rxfilt & 0x3F | bits(rx);
        let state = self.ensm_state()?;
        if state == STATE_FDD {
            self.w(ENSM_CTRL, TO_ALERT)?; // through the FDD flush state
        }
        if state == STATE_FDD || state == STATE_FLUSH {
            // UHD waits without a limit; the flush takes six ADC_CLK / 64
            // periods (UG-570 as UHD's ad936x_manager quotes it), under 40 us
            // at the slowest ADC clock (10.56 MHz)
            self.poll_reg(ENSM_STATE, 0x0F, STATE_ALERT, 1)?;
        }
        self.w(0x002, self.st.txfilt)?;
        self.w(0x003, self.st.rxfilt)?;
        if !tx.is_empty() {
            self.calibrate_tx_quadrature(need)?;
        }
        if state == STATE_FDD {
            self.w(ENSM_CTRL, TO_FDD)?;
        }
        Ok(())
    }

    /// UHD tune().
    pub(super) fn tune(&mut self, dir: Dir, value: f64) -> Result<f64, B::Error> {
        let d = dir as usize;
        if nearly_equal(value, self.st.staged.lo[d]) {
            return Ok(self.st.lo[d]);
        }
        let last_cal = self.st.cal_lo[d];
        let not_in_alert = self.ensm_state()? != STATE_ALERT;
        if not_in_alert {
            self.w(ENSM_CTRL, TO_ALERT)?;
        }
        let f = self.tune_lo(dir, value)?;
        if dir == Dir::Rx {
            self.program_gain_table()?;
        }
        self.reprogram_gains()?;
        // also on a port or gain table change, however small the move
        // (module header, changes from UHD)
        let rf_dc_stale = dir == Dir::Rx && self.st.rf_dc_at != self.st.gain_table.map(|band| (self.st.inputsel & 0x3F, band));
        // likewise a tx output port change with a tx channel on: the port
        // now in use was not the one judged
        let tx_port_stale = dir == Dir::Tx && !self.st.channels[1].is_empty()
            && self.st.tx_quad_port.is_some_and(|p| p != self.st.inputsel & 0x40);
        if (last_cal - f).abs() > CAL_WINDOW || rf_dc_stale || tx_port_stale {
            match dir {
                Dir::Rx => self.with_chains_on(Dir::Rx, |d| {
                    // the single-shot rx quadrature calibration is left out
                    // while IQ tracking runs (always, here)
                    d.calibrate_rf_dc()?;
                    d.w(0x18B, 0xAD) // rx BB DC tracking on
                })?,
                // no tx channel on: nothing transmits with it yet
                Dir::Tx => self.calibrate_tx_quadrature(if self.st.channels[1].is_empty() { Need::Report } else { Need::Converge })?,
            }
            self.st.cal_lo[d] = f;
            self.w(0x169, 0xCF)?; // rx IQ tracking on
        }
        if not_in_alert {
            self.w(ENSM_CTRL, TO_FDD)?;
        }
        Ok(self.st.lo[d])
    }

    /// UHD set_gain().
    pub(super) fn gain(&mut self, dir: Dir, channel: usize, value: f64) -> Result<f64, B::Error> {
        self.st.gain[dir as usize][channel] = value;
        match dir {
            Dir::Rx => {
                let index = (value as i32).clamp(0, MAX_RX_GAIN as i32);
                self.w([0x109, 0x10C][channel], index as u8)?;
                Ok(index as f64)
            }
            Dir::Tx => {
                // The word is two registers: applied one write at a time it
                // passes through a mix of old and new (0x0EF -> 0x100 through
                // 0x000, 0 dB). So it is latched and applied whole (ADI
                // ad9361_set_tx_atten; UHD after 3.15, 6c8f24a9ca): the clear
                // of "Mask Clr Atten Update" (0x077 bit 6) lets the chip end
                // an update, "Immediately Update TPC Atten" (0x07C bit 6) is
                // cleared so that the two writes only latch, and set to apply
                // them (UG-570 p. 55; module header, changes from UHD).
                self.writes(&[(0x077, 0x00), (0x07C, 0x00)])?;
                let a = atten_word(value);
                let reg = [0x073, 0x075][channel];
                self.writes(&[(reg, a as u8), (reg + 1, (a >> 8) as u8 & 1), (0x07C, 0x40)])?;
                Ok(MAX_TX_GAIN - a as f64 / 4.0)
            }
        }
    }

    /// The stored gains again (the gain table may have changed).
    pub(super) fn reprogram_gains(&mut self) -> Result<(), B::Error> {
        for (dir, ch) in [(Dir::Rx, 0), (Dir::Rx, 1), (Dir::Tx, 0), (Dir::Tx, 1)] {
            self.gain(dir, ch, self.st.gain[dir as usize][ch])?;
        }
        Ok(())
    }

    /// UHD set_bw_filter(), the bandwidth clamped to its range.
    pub(super) fn bw_filter(&mut self, dir: Dir, rf_bw: f64) -> Result<f64, B::Error> {
        let bw = rf_bw.clamp(MIN_BANDWIDTH, MAX_BANDWIDTH);
        match dir {
            Dir::Rx => {
                self.st.rx_bb_bw = self.calibrate_rx_bb_filter(bw)?;
                self.calibrate_rx_tia(bw)?;
            }
            Dir::Tx => {
                self.calibrate_tx_bb_filter(bw)?;
                self.calibrate_tx_secondary_filter(bw)?;
            }
        }
        Ok(bw)
    }

    /// The one-sided bandwidth of a filter for the RF bandwidth `rf_bw`: half
    /// of it, at most rate / 2, in [min, max] (each filter's range).
    pub(super) fn bbbw(&self, rf_bw: f64, (min, max): (f64, f64)) -> f64 {
        (rf_bw / 2.0).min(self.st.rate / 2.0).clamp(min, max)
    }
}
