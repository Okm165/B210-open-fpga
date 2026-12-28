// SPDX-License-Identifier: GPL-3.0-or-later

//! The chip's state in words, for a reader: its status registers, and what
//! each of the driver's polls waits for.

use std::fmt;

use super::AdReg;

/// BBPLL lock (0x05E bit 7), rx and tx RF PLL lock (0x247, 0x287 bit 1),
/// ENSM state (0x017 bits 3:0), calibrations running (0x016): read in this
/// order into a [`Status`].
pub const STATUS_REGS: [AdReg; 5] = [AdReg::new(0x05E), AdReg::new(0x247), AdReg::new(0x287), AdReg::new(0x017), AdReg::new(0x016)];

/// The values of [`STATUS_REGS`], in their order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status(pub [u8; 5]);

impl fmt::Display for Status {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let [bb, rx, tx, ensm, cal] = self.0;
        let lock = |v: u8, bit: u8| if v & bit != 0 { "locked" } else { "UNLOCKED" };
        write!(f, "BBPLL {} ({bb:#04x}), rx PLL {} ({rx:#04x}), tx PLL {} ({tx:#04x}), ENSM {:#x}, cal {cal:#04x}",
               lock(bb, 0x80), lock(rx, 0x02), lock(tx, 0x02), ensm & 0x0F)
    }
}

/// What a poll of register `reg` for `(value & mask) == want` waits for.
pub fn poll_name(reg: u16, mask: u8, want: u8) -> String {
    let cal = |m: u8| match m {
        0x01 => "BB DC offset cal",
        0x02 => "RF DC offset cal",
        0x10 => "TX quadrature cal",
        0x20 => "RX quadrature cal",
        0x40 => "TX BB filter cal",
        0x80 => "RX BB filter cal",
        _ => "cal",
    };
    match reg {
        0x05E => "BBPLL lock".into(),
        0x244 => "rx charge pump cal".into(),
        0x284 => "tx charge pump cal".into(),
        0x247 => "rx RF PLL lock".into(),
        0x287 => "tx RF PLL lock".into(),
        0x016 => cal(mask).into(),
        0x017 => format!("ENSM state {want:#x}"),
        r => format!("reg {r:#05x}"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_status_says_each_lock_and_the_state() {
        assert_eq!(Status([0x80, 0x02, 0x00, 0x1A, 0x00]).to_string(),
                   "BBPLL locked (0x80), rx PLL locked (0x02), tx PLL UNLOCKED (0x00), ENSM 0xa, cal 0x00");
        assert_eq!(Status([0x7F, 0xFD, 0x02, 0x05, 0x20]).to_string(),
                   "BBPLL UNLOCKED (0x7f), rx PLL UNLOCKED (0xfd), tx PLL locked (0x02), ENSM 0x5, cal 0x20");
    }

    /// Every poll the driver makes has a name; a register it does not
    /// know is named by its address.
    #[test]
    fn every_poll_of_the_driver_is_named() {
        use super::super::mock::{Access, Chip, Mock};
        let mut d = Chip::init(Mock::settled()).unwrap();
        d.on().uhd_set_rate(30.72e6).unwrap();
        // a poll's condition follows the read it judged
        let polls: Vec<(u16, u8, u8)> = d.bus.log.windows(2).filter_map(|w| match (w[0], w[1]) {
            (Access::Read { reg, .. }, Access::Poll { mask, want, .. }) => Some((reg, mask, want)),
            _ => None,
        }).collect();
        assert!(polls.len() > 5, "{polls:?}");
        for (reg, mask, want) in polls {
            assert!(!poll_name(reg, mask, want).starts_with("reg "), "{reg:#05x}");
        }
        assert_eq!(poll_name(0x016, 0x20, 0), "RX quadrature cal");
        assert_eq!(poll_name(0x017, 0x0F, 0x0A), "ENSM state 0xa");
        assert_eq!(poll_name(0x123, 0x01, 0x01), "reg 0x123");
    }
}
