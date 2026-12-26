// SPDX-License-Identifier: GPL-3.0-or-later

//! Quantities as a reader writes them: "2.45 GHz", "800 kHz", "55.5 dB",
//! not raw floats or Rust syntax (U24).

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

#[cfg(test)]
mod tests {
    use super::*;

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
    }
}
