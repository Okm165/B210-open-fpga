// SPDX-License-Identifier: GPL-3.0-or-later

//! The analog filters: rx and tx baseband, their tuning: methods of `Session`, the driver at work on a bus.

use super::*;

impl<B: Bus> Session<'_, B> {
    /// UHD _calibrate_baseband_rx_analog_filter(): corner 1.4 bbbw, bbbw in
    /// [143 kHz, 28 MHz] (the filter's 200 kHz .. 39.2 MHz / 1.4); the bbbw.
    pub(super) fn calibrate_rx_bb_filter(&mut self, rf_bw: f64) -> Result<f64, B::Error> {
        let bbbw = self.bbbw(rf_bw, RX_BB_BBBW);
        let tune_clk = 1.4 * bbbw * 2.0 * PI / LN_2;
        self.st.rx_tune_div = c_u16((self.st.bbpll_freq / tune_clk).ceil()).min(511);
        self.st.bbftune_config = self.st.bbftune_config & 0xFE | (self.st.rx_tune_div >> 8) as u8 & 1;
        // bbbw in whole MHz (0x1FB) and the fraction in 7.8125 kHz steps (0x1FC)
        let mhz = bbbw / 1e6;
        let frac = (mhz - mhz.floor()) * 1000.0 / 7.8125;
        let khz = c_u8((frac + 0.5).floor()).min(127);
        self.writes(&[
            (0x1FB, c_u8(mhz)),
            (0x1FC, khz),
            (0x1F8, self.st.rx_tune_div as u8), // tune divider bits 7:0; bit 8 in 0x1F9 bit 0
            (0x1F9, self.st.bbftune_config),
            (0x1D5, 0x3F), // rx mix voltage (UHD: "only change with apps engineer help")
            (0x1C0, 0x03),
            (0x1E2, 0x02), // rx1, rx2 filter tuners on
            (0x1E3, 0x02),
        ])?;
        // UHD checks 101 times, 1 ms apart
        self.calibrate(CAL_RX_BB, uhd_limit(101, 1))?;
        self.writes(&[(0x1E2, 0x03), (0x1E3, 0x03)])?;
        Ok(bbbw)
    }

    /// UHD _calibrate_rx_TIAs(): the TIA capacitor from the calibrated rx
    /// filter's R and C, so that its corner is at 2.5 bbbw where the filter's
    /// is at 1.4 bbbw; bbbw in [400 kHz, 28 MHz] (1 .. 70 MHz / 2.5).
    pub(super) fn calibrate_rx_tia(&mut self, rf_bw: f64) -> Result<(), B::Error> {
        let [c3_msb, c3_lsb, r2346] = self.read_regs([0x1EB, 0x1EC, 0x1E6])?;
        let bbbw = self.bbbw(rf_bw, RX_TIA_BBBW);
        let ceil_mhz = (bbbw / 1e6).ceil();
        // filter C in fF: 160 fF x msb + 10 fF x lsb + 140 fF; R in ohms: 18.3 k x code
        let c_bbf = (c3_msb & 0x3F) as i32 * 160 + (c3_lsb & 0x7F) as i32 * 10 + 140;
        let r_bbf = 18300 * (r2346 & 0x07) as i32;
        // C_TIA x 3500 ohm = C_bbf x R_bbf x 1.4 / 2.5 (0.56)
        let c_tia = (c_bbf * r_bbf) as f64 * 0.56 / 3500.0;
        let reg1db = if ceil_mhz <= 3.0 {
            0xE0
        } else if ceil_mhz <= 10.0 {
            0x60
        } else {
            0x20
        };
        // above 2920 fF: coarse steps of 320 fF over 400 fF (0x1DD/0x1DF),
        // fine part 0x40; else fine steps of 40 fF over 400 fF, | 0x40
        let (fine, coarse) = if c_tia > 2920.0 {
            (0x40, c_u8((0.5 + (c_tia - 400.0) / 320.0).floor()).min(127))
        } else {
            (c_u8((0.5 + (c_tia - 400.0) / 40.0).floor() + 64.0), 0)
        };
        self.writes(&[(0x1DB, reg1db), (0x1DD, coarse), (0x1DF, coarse), (0x1DC, fine), (0x1DE, fine)])
    }

    /// UHD _calibrate_baseband_tx_analog_filter(): corner 1.6 bbbw, bbbw in
    /// [391 kHz, 20 MHz] (625 kHz .. 32 MHz / 1.6).
    pub(super) fn calibrate_tx_bb_filter(&mut self, rf_bw: f64) -> Result<(), B::Error> {
        let bbbw = self.bbbw(rf_bw, TX_BB_BBBW);
        let tune_clk = 1.6 * bbbw * 2.0 * PI / LN_2;
        let div = c_u16((self.st.bbpll_freq / tune_clk).ceil()).min(511);
        self.st.bbftune_mode = self.st.bbftune_mode & 0xFE | (div >> 8) as u8 & 1;
        // divider bits 7:0 (0x0D6), bit 8 (0x0D7 bit 0); tuner on (0x0CA)
        self.writes(&[(0x0D6, div as u8), (0x0D7, self.st.bbftune_mode), (0x0CA, 0x22)])?;
        self.calibrate(CAL_TX_BB, uhd_limit(101, 1))?;
        self.w(0x0CA, 0x26) // tuner off
    }

    /// UHD _calibrate_secondary_tx_filter(): corner 5 bbbw, bbbw in
    /// [540 kHz, 20 MHz] (2.7 .. 100 MHz / 5). The RC: R from 100 ohms
    /// doubling until C = 1 / (2 pi corner R) fits the 12 .. 75 pF array
    /// (code C / 1 pF - 12, at most 63).
    pub(super) fn calibrate_tx_secondary_filter(&mut self, rf_bw: f64) -> Result<(), B::Error> {
        let bbbw = self.bbbw(rf_bw, TX_SECONDARY_BBBW);
        let mhz = bbbw / 1e6;
        let corner = 5.0 * mhz * 2.0 * PI; // rad/us
        let mut res = 100;
        let mut cap = 0;
        for _ in 0..=3 {
            cap = (0.5 + (1.0 / (corner * res as f64 * 1e6)) * 1e12).floor() as i32 - 12;
            if cap <= 63 {
                break;
            }
            res *= 2;
        }
        let cap = cap.min(63);
        let reg0d0 = if mhz * 2.0 <= 9.0 {
            0x59
        } else if mhz * 2.0 <= 24.0 {
            0x56
        } else {
            0x57
        };
        let reg0d1 = match res {
            200 => 0x04,
            400 => 0x03,
            800 => 0x01,
            _ => 0x0C, // 100 ohms (and UHD's fallback)
        };
        self.writes(&[(0x0D2, cap as u8), (0x0D1, reg0d1), (0x0D0, reg0d0)])
    }

    /// UHD _setup_adc(): the 40 ADC settings (0x200 .. 0x227), from the ADC
    /// clock and the rx filter's bandwidth and R, C. UHD: "DO NOT TOUCH THIS
    /// UNLESS YOU KNOW EXACTLY WHAT YOU ARE DOING"; the formulas are ADI's,
    /// kept operation for operation.
    pub(super) fn setup_adc(&mut self) -> Result<(), B::Error> {
        // the rx filter's bandwidth as tuned: f_bbpll / div x ln 2 / (1.4 x 2 pi), MHz
        let bbbw_mhz = ((self.st.bbpll_freq / 1e6) / self.st.rx_tune_div as f64 * LN_2 / (1.4 * 2.0 * PI)).clamp(0.20, 28.0);
        let [c3_msb, c3_lsb, r2346] = self.read_regs([0x1EB, 0x1EC, 0x1E6])?;
        let (c3_msb, c3_lsb, r2346) = ((c3_msb & 0x3F) as f64, (c3_lsb & 0x7F) as f64, r2346 & 0x07);
        let fsadc = self.st.adc_freq / 1e6;
        // 1 / (2 pi x 1.4 bbbw x R x C), the filter's RC against the corner,
        // derated by 1 % per MHz above 18 MHz
        let r = (18300 * r2346 as i32) as f64;
        let c = 160e-15 * c3_msb + 10e-15 * c3_lsb + 140e-15;
        let rc = if bbbw_mhz < 18.0 {
            1.0 / (1.4 * 2.0 * PI * r * c * (bbbw_mhz * 1e6))
        } else {
            1.0 / (1.4 * 2.0 * PI * r * c * (bbbw_mhz * 1e6) * (1.0 + 0.01 * (bbbw_mhz - 18.0)))
        };
        let scale_res = (1.0 / rc).sqrt();
        let scale_cap = (1.0 / rc).sqrt();
        let scale_snr = if self.st.adc_freq < 80e6 { 1.0 } else { 1.584893192 }; // +2 dB = 10^0.2
        let maxsnr = 4.0; // 640 / 160 (an integer division in UHD)
        let s = (maxsnr * fsadc / 640.0).sqrt().min(1.0);
        let slope = 0.98 + 0.02 * ((640.0 / fsadc) / maxsnr).max(1.0);
        let mut d = [0u8; 40];
        d[3] = 0x24;
        d[4] = 0x24;
        d[7] = c_u8((-0.5 + 80.0 * scale_snr * scale_res * s).floor()).min(124);
        let d7 = d[7] as f64;
        d[8] = c_u8((0.5 + 20.0 * (640.0 / fsadc) * (d7 / 80.0) / (scale_res * scale_cap)).floor());
        d[10] = c_u8((-0.5 + 77.0 * scale_res * s).floor()).min(127);
        let d10 = d[10] as f64;
        d[9] = c_u8((0.8 * d10).floor()).min(127);
        d[11] = c_u8((0.5 + 20.0 * (640.0 / fsadc) * ((d10 / 77.0) / (scale_res * scale_cap))).floor());
        d[12] = c_u8((-0.5 + 80.0 * scale_res * s).floor()).min(127);
        let d12 = d[12] as f64;
        d[13] = c_u8((-1.5 + 20.0 * (640.0 / fsadc) * ((d12 / 80.0) / (scale_res * scale_cap))).floor());
        d[14] = (21 * c_u8((0.1 * 640.0 / fsadc).floor()) as u32) as u8;
        d[15] = c_u8(1.025 * d7).min(127);
        d[16] = c_u8((d[15] as f64 * slope).floor()).min(127);
        d[17] = d[15];
        d[18] = c_u8(0.975 * d10).min(127);
        d[19] = c_u8((d[18] as f64 * slope).floor()).min(127);
        d[20] = d[18];
        d[21] = c_u8(0.975 * d12).min(127);
        d[22] = c_u8((d[21] as f64 * slope).floor()).min(127);
        d[23] = d[21];
        d[24] = 0x2E;
        for k in [25, 28, 31] {
            d[k] = c_u8((128.0 + (63.0 * (fsadc / 640.0)).min(63.0)).floor());
            d[k + 1] = c_u8((63.0 * (fsadc / 640.0) * (0.92 + 0.08 * (640.0 / fsadc))).min(63.0).floor());
        }
        d[27] = c_u8((32.0 * (fsadc / 640.0).sqrt()).min(63.0).floor());
        d[30] = d[27];
        d[33] = c_u8((63.0 * (fsadc / 640.0).sqrt()).min(63.0).floor());
        d[34] = c_u8((64.0 * (fsadc / 640.0).sqrt()).floor()).min(127);
        d[35] = 0x40;
        d[36] = 0x40;
        d[37] = 0x2C;
        for (i, &v) in d.iter().enumerate() {
            self.w(0x200 + i as u16, v)?;
        }
        Ok(())
    }
}
