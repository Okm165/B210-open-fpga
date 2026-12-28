// SPDX-License-Identifier: GPL-3.0-or-later

//! Gain: rx gain indices and tx attenuation: methods of `Session`, the driver at work on a bus.

use super::*;

impl<B: Bus> Session<'_, B> {
    /// UHD _program_mixer_gm_subtable().
    pub(super) fn program_mixer_gm(&mut self) -> Result<(), B::Error> {
        self.w(0x13F, 0x02)?; // table clock on
        for (index, &(gain, gm)) in (0..16u8).rev().zip(&tables::MIXER_GM) {
            // index, gain, 0, GM, clock + write, two strobes
            self.writes(&[(0x138, index), (0x139, gain), (0x13A, 0x00), (0x13B, gm), (0x13F, 0x06), (0x13C, 0x00), (0x13C, 0x00)])?;
        }
        // write bit off, strobes, clock off
        self.writes(&[(0x13F, 0x02), (0x13C, 0x00), (0x13C, 0x00), (0x13F, 0x00)])
    }

    /// UHD _program_gain_table(): the rx LO's band's table, if not loaded;
    /// rows 77 .. 90 zero.
    pub(super) fn program_gain_table(&mut self) -> Result<(), B::Error> {
        let band = GainBand::of(self.st.lo[0]);
        if self.st.gain_table == Some(band) {
            return Ok(());
        }
        self.st.gain_table = Some(band);
        let table = band.table();
        self.w(0x137, 0x1A)?; // table clock on
        for index in 0..91u8 {
            let [a, b, c] = table.get(index as usize).copied().unwrap_or([0; 3]);
            // index, the three words, clock + write, two strobes
            self.writes(&[(0x130, index), (0x131, a), (0x132, b), (0x133, c), (0x137, 0x1E), (0x134, 0x00), (0x134, 0x00)])?;
        }
        self.writes(&[(0x137, 0x1A), (0x134, 0x00), (0x134, 0x00), (0x137, 0x00)])
    }

    /// UHD _setup_gain_control(false): manual gain, both channels.
    pub(super) fn setup_gain_control(&mut self) -> Result<(), B::Error> {
        self.writes(&[
            (0x0FA, 0xE0), // gain control mode: manual
            (0x0FB, 0x08), // table, digital gain, manual gain control
            (0x0FC, 0x23), // increment step, ADC overrange size
            (0x0FD, 0x4C), // maximum full/LMT table index
            (0x0FE, 0x44), // decrement step, peak overload time
            (0x100, 0x6F), // maximum digital gain
            (0x104, 0x2F), // ADC small overload threshold
            (0x105, 0x3A), // ADC large overload threshold
            (0x107, 0x31), // large LMT overload threshold
            (0x108, 0x39), // small LMT overload threshold
            (0x109, 0x23), // rx1 full/LMT gain index
            (0x10A, 0x58), // rx1 LPF gain index
            (0x10B, 0x00), // rx1 digital gain index
            (0x10C, 0x23), // rx2 full/LMT gain index
            (0x10D, 0x18), // rx2 LPF gain index
            (0x10E, 0x00), // rx2 digital gain index
            (0x114, 0x30), // low power threshold
            (0x11A, 0x27), // initial LMT gain limit
            (0x081, 0x00), // tx symbol gain control
        ])
    }
}
