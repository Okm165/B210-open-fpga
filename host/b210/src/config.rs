// SPDX-License-Identifier: GPL-3.0-or-later

//! The radio's configuration: one declarative TOML file holding the whole
//! radio state (docs/DESIGN.md: applied whole, only differences written),
//! parsed once into a `RadioConfig` that keeps the hardware's limits (its
//! fields private: there is no other way to make one), and the minimal
//! ordered list of operations that takes the radio from one state to
//! another.
//! Example, every key used: host/b210/examples/config.toml.
//!
//! # Schema
//!
//! | Key | Unit, range | Meaning |
//! | --- | --- | --- |
//! | `rate_hz` | whole Hz, 520834 ..= 61.44e6 (30.72e6 with 2 channels in a direction) | sample rate of every channel |
//! | `reference` | `"internal"` (default); `"external"` is rejected: not built yet | the 40 MHz TCXO free-running (external: locked by the ADF4001 to 10 MHz at REF) |
//! | `[rx]`, `[tx]` | present = in use | a direction; absent = both its channels off |
//! | `lo_hz` | whole Hz, 70e6 ..= 6e9 (rx: ..= 5.986e9) | the direction's one synthesizer |
//! | `bandwidth_hz` | whole Hz, rx 800e3 ..= 56e6, tx 1.08e6 ..= 40e6, and <= `rate_hz` | the direction's one analog filter setting |
//! | `ch0`, `ch1` | present = enabled | a channel (bit c of PROTOCOL.md's channel mask); rx and tx may differ; one channel of a direction is `ch0` |
//! | `rx.chC.gain_db` | index, 0 ..= 76, whole | the AD9361's gain-table index (`RxGainIndex`), not dB: one step is about 1 dB, and index i is about i - 3 dB below 1.3 GHz, i - 5 dB for 1.3 .. 4 GHz, i - 14 dB above 4 GHz (the table follows the rx LO). The key keeps UHD's name (`set_gain`) |
//! | `tx.chC.gain_db` | dB, 0 ..= 89.75 in 0.25 dB steps | attenuation = 89.75 dB - gain_db |
//!
//! # Shape, and why
//!
//! - What the AD9361 has once is written once: one sample rate (one
//!   baseband PLL, one data port), and per direction one LO synthesizer
//!   and one analog filter setting, shared by both channels; gains are per
//!   channel.
//! - A channel is enabled by being present, a direction by its section:
//!   a disabled channel has no settings, so no key in a file is without
//!   effect (DESIGN.md: nothing kept "for later"). For the same reason a
//!   section without a channel is rejected.
//! - A stream's wire format (sc12/sc16), channel mask and packet size are
//!   not radio state: they travel with every stream (`b210 --format`,
//!   `--channels`; a full packet), so the file has no key for them. The bus
//!   limit follows: it is checked when a stream starts against the rate the
//!   board reports (proto::BUS_BYTES_PER_SEC), not at apply time.
//! - Defaults only where the board has a natural state: reference internal
//!   (needs no cable). Everything else must be written. AGC is out of
//!   scope: gains are manual only.
//! - Only what this FPGA image can run. `reference = "external"` is
//!   rejected: the ADF4001 is reached (the SPI operation, device 1: every
//!   bring-up programs it for the internal reference, `device::ADF4001_INTERNAL`),
//!   and ref_sel, tied low in b210.v, already selects the REF input as
//!   UHD's "external" does (high is UHD's GPSDO); what is missing is (1)
//!   the ADF4001's lock output (MUXOUT, digital lock detect), which no FPGA
//!   input reads in this image (Ettus's b200.v: pll_lock), so a lock cannot
//!   be confirmed, (2) the host writing the function and initialization
//!   latches with the charge pump in normal mode (bit 8 clear), and (3) a 10
//!   MHz signal at REF. Nor are the antenna switches driven, so there is no
//!   antenna key (the port the switches' reset state selects is the one used).
//!
//! # Limits
//!
//! The chip's limits are `ad9361`'s constants (one source, their reasons
//! there), the bus's and the packet's are `proto`'s. With n = the larger
//! number of enabled channels in a direction and b(k) = bytes per sample
//! time of k channels (sc16: 4 k, sc12: 3 k):
//!
//! - 520834 <= rate_hz <= 61.44e6 / (1 if n <= 1 else 2). Lower: the
//!   AD9361's least ADC clock (ADI: 25 MHz) over its largest decimation 48
//!   (`ad9361::MIN_RATE`). Upper: the data clock is at most 61.44 MHz and
//!   carries the two channels of a direction interleaved (UHD
//!   b200_impl.cpp enforce_tick_rate_limits, AD9361_MAX_CLOCK_RATE).
//! - 70e6 <= lo_hz <= 6e9; rx lo_hz <= 5.986e9 (`ad9361::MAX_RX_LO`): the
//!   rx quadrature calibration tunes the tx LO up to 14 MHz above the rx
//!   LO (half the rx baseband filter's widest setting, as UHD does), and
//!   the synthesizer stops at 6 GHz.
//! - bandwidth_hz within what every analog filter of the direction is set
//!   to exactly (each clamps its one-sided bandwidth to its own range):
//!   rx 800e3 ..= 56e6, tx 1.08e6 ..= 40e6 (`ad9361::MIN_RX_BANDWIDTH` ..);
//!   and bandwidth_hz <= rate_hz: UHD's filter calibration clips the
//!   baseband bandwidth to the sample rate (ad9361_device.cpp
//!   _calibrate_baseband_rx_analog_filter). Together: an rx section needs
//!   rate_hz >= 800e3, a tx section rate_hz >= 1.08e6; below that no filter
//!   setting would be what the file says.
//! - Every frequency a whole number of hertz (`units::Hz`): what the chip
//!   is asked for exactly; a fraction would be truncated unseen.
//! - rx gain_db in 0 ..= 76, integral: the gain table index (UHD
//!   get_gain_range: step 1.0; set_gain truncates to an integer index),
//!   about 1 dB a step; its dB at index 0 depends on the band (schema). The chip's own output floor (-62 dBFS rms) hides
//!   everything below about 45: a lower index buys headroom, not
//!   sensitivity (DESIGN.md, Configuration). No gain protects the
//!   receiver: the RX inputs' absolute maximum is +2.5 dBm peak (AD9361
//!   data sheet Rev. F, p. 15), and a stronger signal must be attenuated
//!   before the port.
//! - tx gain_db in 0 ..= 89.75, a multiple of 0.25: the attenuation word
//!   counts 0.25 dB (UHD set_gain, AD9361_MAX_GAIN = 89.75).
//!
//! # The plan
//!
//! `RadioConfig::changes(old, new)` returns the operations (`Change`) that take
//! a radio configured as `old` (or in an unknown state: `None`) to `new`;
//! `board::Radio::apply` runs them on the chip. The radio state a configuration
//! means is `State::of`: every value it sets, a tx chain that is off at
//! gain 0 dB (maximum attenuation), everything else unknown. The plan
//! writes a value only where it differs from what the radio already
//! holds, and only the values `new` sets.
//!
//! It relies on what each operation does (`State::apply`, which the device
//! keeps): it changes only what it names, except a rate change, after which
//! both bandwidths are unknown (UHD's set_clock_rate recalibrates the
//! filters to the new rate, retunes the stored LOs, reprograms the stored
//! gains and restores the enabled chains).
//!
//! Order, each step skipped when nothing in it differs:
//!
//! 1. **Mute**: every tx gain to 0 dB (89.75 dB attenuation) when the plan
//!    holds an operation that could make a tx chain emit something other
//!    than its samples at its gain (below); otherwise only the tx chains
//!    about to be switched off. Reason: TX attenuation at maximum before
//!    anything that could transmit.
//! 2. **Chains off**: enabled := old AND new, switching off only. Reason:
//!    a chain going away does not run through the calibrations below; and
//!    the channel count only falls before the rate changes and only rises
//!    after, so every intermediate state keeps the 2-channel rate limit
//!    (old and new each do).
//! 3. **Reference**. Reason: every clock below derives from it.
//! 4. **Rate**. Reason: the filter calibrations depend on it (UHD:
//!    "must be re-done after any change to the sample rate").
//! 5. **Bandwidth**, rx then tx (UHD's set_clock_rate order). Reason: the
//!    calibrations an LO change runs (DC offset, quadrature) use the
//!    current filters.
//! 6. **LO**, rx then tx (UHD's set_clock_rate order). Reason: the gain
//!    table follows the LO band (UHD _tune_helper reprograms it).
//! 7. **Chains on**: enabled := new. Reason: a chain is switched on into
//!    a finished path, a tx chain at maximum attenuation. With tx and rx
//!    both on this step runs the TX quadrature calibration, which turns RX
//!    IQ tracking off (0x169 = 0xC0); the plan re-enables it right after
//!    (0xCF), the step UHD's tune() performs in its order (chains before
//!    tune). Measured: IRR 49.3 dB without it, 78.9 .. 93.2 dB with it.
//! 8. **Gains**, rx then tx. Reason: tx gain last, so that nothing above
//!    runs while a tx chain is loud.
//!
//! Operations that could transmit (the plan mutes every tx chain first):
//!
//! - reference: the synthesizers relock, the LOs move meanwhile;
//! - rate: UHD's set_clock_rate switches every chain on and calibrates
//!   with TX on;
//! - tx bandwidth: the tx filters are recalibrated while a chain may carry
//!   signal;
//! - rx LO: the rx quadrature calibration moves the tx LO into the rx band;
//! - tx LO: the synthesizer relocks, and a jump over 100 MHz runs the tx
//!   quadrature calibration;
//! - a chains change that leaves any tx chain on, even one of rx chains
//!   only: set_channels runs the tx quadrature calibration;
//! - the data port changing between 1 and 2 channels at step 2 or 7: the
//!   tx samples are undefined while it switches (1 rx + 2 tx to 2 rx + 1 tx
//!   is 2-channel at both ends but 1-channel between).
//!
//! An rx bandwidth change only recalibrates rx filters and does not mute.

use serde::{Deserialize, Serialize};

use crate::ad9361::{self, Dir};
use crate::proto::Channels;
use crate::regs::PortMode;
use crate::units::{self, Ch, Chans, ChansError, LoHz, RateHz, RxBandwidthHz, RxGainIndex, TxAtten, TxBandwidthHz, UnitError};

// -- the file, as written (private) -------------------------------------------

/// The file as TOML has it, before any rule: what serde reads and writes.
/// Only `RadioConfig::try_from` turns it into a configuration.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct RawConfig {
    rate_hz: f64,
    #[serde(default)]
    reference: Reference,
    #[serde(skip_serializing_if = "Option::is_none")]
    rx: Option<Rx>,
    #[serde(skip_serializing_if = "Option::is_none")]
    tx: Option<Tx>,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Rx {
    lo_hz: f64,
    bandwidth_hz: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    ch0: Option<RxChannel>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ch1: Option<RxChannel>,
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct RxChannel {
    gain_db: f64,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Tx {
    lo_hz: f64,
    bandwidth_hz: f64,
    #[serde(skip_serializing_if = "Option::is_none")]
    ch0: Option<TxChannel>,
    #[serde(skip_serializing_if = "Option::is_none")]
    ch1: Option<TxChannel>,
}

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct TxChannel {
    gain_db: f64,
}

/// The source of the AD9361's 40 MHz reference.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Reference {
    /// The 40 MHz TCXO, free-running: every bring-up programs the ADF4001 with
    /// UHD's internal-reference words, its charge pump three-state, so nothing
    /// drives the TCXO's tuning input (`device::ADF4001_INTERNAL`). Writing
    /// those words was measured to leave the clock error unchanged (+3.35 ppm
    /// before and 3 min after, on one board): the offset is the TCXO's own.
    #[default]
    Internal,
    /// The TCXO locked by the ADF4001 to 10 MHz at the REF input
    /// (R = 1, N = 4, charge pump normal: UHD adf4001_ctrl.cpp). Not built
    /// yet: refused by `RadioConfig::try_from` (module doc, "Shape, and
    /// why": the lock output is not read by this FPGA image).
    External,
}

// -- the configuration ----------------------------------------------------------

/// The whole radio state, parsed and checked: every value in its range and
/// every rule between values kept (module doc). Its fields are private: it
/// is made only by `parse` (through `try_from`) and the edits, which go
/// through the same function, so no half-valid configuration exists.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RadioConfig {
    rate: RateHz,
    reference: Reference,
    rx: Option<RxDirection>,
    tx: Option<TxDirection>,
}

/// A direction in use: its one synthesizer, its one analog filter setting,
/// and its channels (channel 0, or both) each with its gain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Direction<B, G> {
    lo: LoHz,
    bandwidth: B,
    chans: Chans<G>,
}

/// The receiver: rx gains are gain-table indices (`RxGainIndex`, written
/// `gain_db`).
pub type RxDirection = Direction<RxBandwidthHz, RxGainIndex>;
/// The transmitter: tx gains are attenuation words (`TxAtten`, written as
/// the gain 89.75 dB minus the attenuation).
pub type TxDirection = Direction<TxBandwidthHz, TxAtten>;

impl<B: Copy, G: Copy> Direction<B, G> {
    pub fn lo(&self) -> LoHz {
        self.lo
    }

    pub fn bandwidth(&self) -> B {
        self.bandwidth
    }

    pub fn chans(&self) -> &Chans<G> {
        &self.chans
    }

    /// The channels in use, as the wire's mask.
    pub fn channels(&self) -> Channels {
        match self.chans {
            Chans::One(_) => Channels::CH0,
            Chans::Both(_) => Channels::BOTH,
        }
    }
}

/// Which chains are on: the channels of each direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Chains {
    pub rx: Channels,
    pub tx: Channels,
}

impl Chains {
    pub const NONE: Chains = Chains { rx: Channels::NONE, tx: Channels::NONE };

    fn and(self, o: Chains) -> Chains {
        Chains { rx: self.rx & o.rx, tx: self.tx & o.tx }
    }

    pub fn rx_count(self) -> usize {
        self.rx.count()
    }

    pub fn tx_count(self) -> usize {
        self.tx.count()
    }

    /// Whether tx channel `c` is on.
    pub fn tx_on(self, c: usize) -> bool {
        self.tx.contains(c)
    }

    /// The data port carries two channels of a direction.
    pub fn dual(self) -> bool {
        self.rx_count() == 2 || self.tx_count() == 2
    }

    /// The data port's mode these chains need: 2R2T iff a direction has two.
    pub fn port_mode(self) -> PortMode {
        PortMode::for_channels(self.dual())
    }

    /// The highest sample rate these chains allow.
    pub fn max_rate(self) -> RateHz {
        if self.dual() { RateHz::MAX_2CH } else { RateHz::MAX }
    }
}

/// The present channels.
fn present(ch0: bool, ch1: bool) -> Channels {
    let one = |on: bool, ch: Channels| if on { ch } else { Channels::NONE };
    one(ch0, Channels::CH0) | one(ch1, Channels::CH1)
}

// -- the rules ----------------------------------------------------------------

/// Why a configuration is refused: where in the file, or which keys, and
/// the rule. The messages are in words and units a reader uses.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
pub enum ConfigError {
    /// Not TOML, or not this schema (unknown key, wrong type, missing key):
    /// where (line and column from 1, the column in characters; 0 when
    /// the parser gives no position) and what.
    #[error("configuration{}: {message}", at(*.line, *.column))]
    Syntax { line: usize, column: usize, message: String },
    /// The value at `path` breaks a rule of its own.
    #[error("{path} = {}", rule.said(*.value))]
    Field { path: String, value: f64, rule: FieldRule },
    /// The values at `paths` break a rule between them.
    #[error("{}", rule.said(.paths))]
    Cross { paths: [&'static str; 2], rule: CrossRule },
    /// `key` = `value` names something this FPGA image cannot do yet.
    #[error("{key} = \"{value}\": not built yet ({why})")]
    NotBuilt { key: &'static str, value: &'static str, why: &'static str },
    /// An edit of a channel or section the configuration does not have.
    #[error("{0}: not in the configuration")]
    NotInConfig(String),
}

/// A rule of one value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FieldRule {
    /// From `min` to `max` (inclusive), in `unit`.
    Range { min: f64, max: f64, unit: &'static str },
    /// A multiple of `step` dB.
    Step { step: f64 },
    /// A whole number of hertz (every frequency the chip is asked for is:
    /// a fraction would be truncated unseen).
    WholeHz,
    /// An rx LO at most `max` (`ad9361::MAX_RX_LO`): above it the rx
    /// quadrature calibration would move the tx LO past the synthesizer's
    /// range.
    RxLoCalibration { max: f64 },
}

impl FieldRule {
    /// `value` and how it breaks the rule.
    fn said(self, value: f64) -> String {
        match self {
            FieldRule::Range { min, max, unit } => format!("{}: outside {} to {}", units::quantity(value, unit),
                                                           units::quantity(min, unit), units::quantity(max, unit)),
            FieldRule::Step { step } => format!("{value}: not a multiple of {step} dB"),
            FieldRule::WholeHz => format!("{value}: not a whole number of hertz"),
            FieldRule::RxLoCalibration { max } => format!(
                "{}: above {}, the highest rx LO that can be applied: the rx quadrature calibration (as UHD's) tunes \
                 the tx LO up to {} above the rx LO, and the synthesizer stops at {}",
                units::hz(value), units::hz(max), units::hz(ad9361::MAX_LO - max), units::hz(ad9361::MAX_LO)),
        }
    }
}

/// A rule between two keys.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CrossRule {
    /// rate_hz above what two channels in a direction allow (paths:
    /// rate_hz, the direction's ch1).
    RateForChannels { rate_hz: f64, max_hz: f64 },
    /// A bandwidth above rate_hz (paths: the bandwidth, rate_hz).
    BandwidthAboveRate { bandwidth_hz: f64, rate_hz: f64 },
    /// A section with neither channel (paths: its ch0, ch1).
    NoChannel,
    /// ch1 alone: a one-channel direction carries channel 0 (paths: its
    /// ch0, ch1).
    OnlyChannel1,
}

impl CrossRule {
    fn said(self, paths: &[&'static str; 2]) -> String {
        let section = paths[0].split('.').next().unwrap_or(paths[0]);
        match self {
            CrossRule::RateForChannels { rate_hz, max_hz } => format!(
                "rate_hz = {rate_hz}: above {max_hz} Hz, the most with two channels in a direction (one data port carries both)"),
            CrossRule::BandwidthAboveRate { bandwidth_hz, rate_hz } => format!(
                "{} = {bandwidth_hz}: above rate_hz = {rate_hz}; the AD9361's filter is clipped to the sample rate", paths[0]),
            CrossRule::NoChannel => format!("[{section}] has no channel: add ch0 and/or ch1, or remove the section"),
            CrossRule::OnlyChannel1 => format!(
                "[{section}] enables only ch1, but a one-channel direction carries channel 0: use ch0, or ch0 and ch1"),
        }
    }
}

/// ", line L, column C", or nothing for no position.
fn at(line: usize, column: usize) -> String {
    if line == 0 { String::new() } else { format!(", line {line}, column {column}") }
}

/// toml's refusal of `text`, at the line and column its span begins.
fn syntax(text: &str, e: &toml::de::Error) -> ConfigError {
    let (line, column) = e.span().map_or((0, 0), |span| {
        let before = &text[..span.start.min(text.len())];
        let line_start = before.rfind('\n').map_or(0, |k| k + 1);
        (before.matches('\n').count() + 1, before[line_start..].chars().count() + 1)
    });
    ConfigError::Syntax { line, column, message: e.message().trim_end().to_string() }
}

/// A direction's ch0 and ch1 keys.
fn channel_paths(dir: &'static str) -> [&'static str; 2] {
    if dir == "rx" { ["rx.ch0", "rx.ch1"] } else { ["tx.ch0", "tx.ch1"] }
}

/// A unit's refusal, under the key that holds the value.
fn field<T>(key: &str, r: Result<T, UnitError>) -> Result<T, ConfigError> {
    r.map_err(|e| match e {
        UnitError::Range { value, min, max, unit } => ConfigError::Field { path: key.into(), value, rule: FieldRule::Range { min, max, unit } },
        UnitError::Step { value, step, .. } => ConfigError::Field { path: key.into(), value, rule: FieldRule::Step { step } },
        UnitError::NotWholeHz(value) => ConfigError::Field { path: key.into(), value, rule: FieldRule::WholeHz },
    })
}

/// A direction's channels from the file's two keys: channel 0 alone or
/// both, each gain through `gain`; the shape is judged before the gains.
fn chans<G>(dir: &'static str, ch: [Option<f64>; 2], gain: impl Fn(f64) -> Result<G, UnitError>)
    -> Result<impl FnOnce() -> Result<Chans<G>, ConfigError>, ConfigError> {
    let shape = Chans::from_options(ch[0], ch[1]).map_err(|e| match e {
        ChansError::NoChannel => ConfigError::Cross { paths: channel_paths(dir), rule: CrossRule::NoChannel },
        ChansError::OnlyChannel1 => ConfigError::Cross { paths: channel_paths(dir), rule: CrossRule::OnlyChannel1 },
    })?;
    Ok(move || {
        let g = |c: Ch, db: f64| field(&format!("{dir}.{c}.gain_db"), gain(db));
        Ok(match shape {
            Chans::One(a) => Chans::One(g(Ch::Ch0, a)?),
            Chans::Both([a, b]) => Chans::Both([g(Ch::Ch0, a)?, g(Ch::Ch1, b)?]),
        })
    })
}

/// The one place the rules are checked, in the module doc's order; the
/// first one broken. `parse` and every edit come through here.
impl TryFrom<RawConfig> for RadioConfig {
    type Error = ConfigError;

    fn try_from(r: RawConfig) -> Result<RadioConfig, ConfigError> {
        let rate = field("rate_hz", RateHz::from_f64(r.rate_hz))?;
        if r.reference == Reference::External {
            return Err(ConfigError::NotBuilt {
                key: "reference",
                value: "external",
                why: "the ADF4001's lock output reaches no FPGA input in this image, so a lock to REF cannot be confirmed; the host does not yet write its charge pump to normal mode",
            });
        }
        let on = |ch0: Option<f64>, ch1: Option<f64>| present(ch0.is_some(), ch1.is_some());
        let chains = Chains {
            rx: r.rx.as_ref().map_or(Channels::NONE, |d| on(d.ch0.map(|c| c.gain_db), d.ch1.map(|c| c.gain_db))),
            tx: r.tx.as_ref().map_or(Channels::NONE, |d| on(d.ch0.map(|c| c.gain_db), d.ch1.map(|c| c.gain_db))),
        };
        if rate > chains.max_rate() {
            let two = if chains.rx_count() == 2 { "rx.ch1" } else { "tx.ch1" };
            return Err(ConfigError::Cross {
                paths: ["rate_hz", two],
                rule: CrossRule::RateForChannels { rate_hz: rate.as_f64(), max_hz: chains.max_rate().as_f64() },
            });
        }
        let below_rate = |key: &'static str, hz: u64| {
            if hz > rate.get() {
                return Err(ConfigError::Cross {
                    paths: [key, "rate_hz"],
                    rule: CrossRule::BandwidthAboveRate { bandwidth_hz: hz as f64, rate_hz: rate.as_f64() },
                });
            }
            Ok(())
        };
        let rx = match r.rx {
            None => None,
            Some(d) => {
                let gains = chans("rx", [d.ch0.map(|c| c.gain_db), d.ch1.map(|c| c.gain_db)], RxGainIndex::from_gain_db)?;
                let lo = field("rx.lo_hz", LoHz::from_f64(d.lo_hz))?;
                if lo.as_f64() > ad9361::MAX_RX_LO {
                    return Err(ConfigError::Field { path: "rx.lo_hz".into(), value: lo.as_f64(),
                                                    rule: FieldRule::RxLoCalibration { max: ad9361::MAX_RX_LO } });
                }
                let bandwidth = field("rx.bandwidth_hz", RxBandwidthHz::from_f64(d.bandwidth_hz))?;
                below_rate("rx.bandwidth_hz", bandwidth.get())?;
                Some(Direction { lo, bandwidth, chans: gains()? })
            }
        };
        let tx = match r.tx {
            None => None,
            Some(d) => {
                let gains = chans("tx", [d.ch0.map(|c| c.gain_db), d.ch1.map(|c| c.gain_db)], TxAtten::from_gain_db)?;
                let lo = field("tx.lo_hz", LoHz::from_f64(d.lo_hz))?;
                let bandwidth = field("tx.bandwidth_hz", TxBandwidthHz::from_f64(d.bandwidth_hz))?;
                below_rate("tx.bandwidth_hz", bandwidth.get())?;
                Some(Direction { lo, bandwidth, chans: gains()? })
            }
        };
        Ok(RadioConfig { rate, reference: r.reference, rx, tx })
    }
}

/// The file a configuration is written as: `parse` of it gives the same
/// configuration (every value exact in f64).
impl From<&RadioConfig> for RawConfig {
    fn from(c: &RadioConfig) -> RawConfig {
        let [rx0, rx1] = c.rx.as_ref().map_or([None; 2], |d| d.chans.to_options().map(|g| g.map(|g| RxChannel { gain_db: g.gain_db() })));
        let [tx0, tx1] = c.tx.as_ref().map_or([None; 2], |d| d.chans.to_options().map(|g| g.map(|g| TxChannel { gain_db: g.gain_db() })));
        RawConfig {
            rate_hz: c.rate.as_f64(),
            reference: c.reference,
            rx: c.rx.map(|d| Rx { lo_hz: d.lo.as_f64(), bandwidth_hz: d.bandwidth.as_f64(), ch0: rx0, ch1: rx1 }),
            tx: c.tx.map(|d| Tx { lo_hz: d.lo.as_f64(), bandwidth_hz: d.bandwidth.as_f64(), ch0: tx0, ch1: tx1 }),
        }
    }
}

impl RadioConfig {
    /// A configuration from TOML text: the file's shape (serde), then the
    /// rules (`try_from`).
    pub fn parse(text: &str) -> Result<RadioConfig, ConfigError> {
        let raw: RawConfig = toml::from_str(text).map_err(|e| syntax(text, &e))?;
        RadioConfig::try_from(raw)
    }

    /// The configuration as a file: `parse(&c.to_toml()) == Ok(c)`.
    pub fn to_toml(&self) -> String {
        toml::to_string(&RawConfig::from(self)).expect("a configuration's file has only numbers, strings and tables")
    }

    pub fn rate(&self) -> RateHz {
        self.rate
    }

    pub fn reference(&self) -> Reference {
        self.reference
    }

    pub fn rx(&self) -> Option<&RxDirection> {
        self.rx.as_ref()
    }

    pub fn tx(&self) -> Option<&TxDirection> {
        self.tx.as_ref()
    }

    pub fn chains(&self) -> Chains {
        Chains {
            rx: self.rx.as_ref().map_or(Channels::NONE, Direction::channels),
            tx: self.tx.as_ref().map_or(Channels::NONE, Direction::channels),
        }
    }

    /// The data port's mode (replaces `Chains::dual` at its users).
    pub fn port_mode(&self) -> PortMode {
        self.chains().port_mode()
    }

    /// An edit of the file, through the rules again.
    fn edit(&self, f: impl FnOnce(&mut RawConfig) -> Result<(), ConfigError>) -> Result<RadioConfig, ConfigError> {
        let mut raw = RawConfig::from(self);
        f(&mut raw)?;
        RadioConfig::try_from(raw)
    }

    /// Another rate: refused when the channels or a bandwidth do not allow it.
    pub fn with_rate(&self, rate: RateHz) -> Result<RadioConfig, ConfigError> {
        self.edit(|r| {
            r.rate_hz = rate.as_f64();
            Ok(())
        })
    }

    /// Another rx LO; an error without an `[rx]`.
    pub fn with_rx_lo(&self, lo: LoHz) -> Result<RadioConfig, ConfigError> {
        self.edit(|r| {
            r.rx.as_mut().ok_or_else(|| ConfigError::NotInConfig("[rx]".into()))?.lo_hz = lo.as_f64();
            Ok(())
        })
    }

    /// Another rx filter setting: refused above the rate.
    pub fn with_rx_bandwidth(&self, bandwidth: RxBandwidthHz) -> Result<RadioConfig, ConfigError> {
        self.edit(|r| {
            r.rx.as_mut().ok_or_else(|| ConfigError::NotInConfig("[rx]".into()))?.bandwidth_hz = bandwidth.as_f64();
            Ok(())
        })
    }

    /// Another gain of rx channel `c`; an error for a channel not in use.
    pub fn with_rx_gain(&self, c: Ch, gain: RxGainIndex) -> Result<RadioConfig, ConfigError> {
        self.edit(|r| {
            let rx = r.rx.as_mut().ok_or_else(|| ConfigError::NotInConfig("[rx]".into()))?;
            let ch = match c { Ch::Ch0 => &mut rx.ch0, Ch::Ch1 => &mut rx.ch1 };
            ch.as_mut().ok_or_else(|| ConfigError::NotInConfig(format!("rx.{c}")))?.gain_db = gain.gain_db();
            Ok(())
        })
    }

    /// The receiver alone: no `[tx]`, both tx chains off.
    pub fn receive_only(&self) -> RadioConfig {
        RadioConfig { tx: None, ..self.clone() }
    }

    /// Each direction on channel 0 alone (channel 1 off): fewer channels
    /// break no rule (the rate limit only rises), so this edit is total.
    pub fn ch0_only(&self) -> RadioConfig {
        fn first<B: Copy, G: Copy>(d: Direction<B, G>) -> Direction<B, G> {
            let g = match d.chans { Chans::One(g) | Chans::Both([g, _]) => g };
            Direction { chans: Chans::One(g), ..d }
        }
        RadioConfig { rx: self.rx.map(first), tx: self.tx.map(first), ..self.clone() }
    }

    /// Every tx channel at the most attenuation (`TxAtten::MUTE`, gain 0 dB):
    /// the transmitter's state after bring-up.
    pub fn muted(&self) -> RadioConfig {
        let tx = self.tx.map(|d| Direction { chans: d.chans.map(|_| TxAtten::MUTE), ..d });
        RadioConfig { tx, ..self.clone() }
    }

    /// The operations that take a radio configured as `old` (None: in an
    /// unknown state) to `new`, in the order of the module doc.
    pub fn changes(old: Option<&RadioConfig>, new: &RadioConfig) -> Vec<Change> {
        let want = State::of(new);
        let mut p = Plan { now: old.map_or_else(State::default, State::of), changes: Vec::new() };
        let new_chains = new.chains();
        let now_chains = p.now.chains;
        let on = |c: Option<Chains>, tx: usize| c.is_some_and(|c| c.tx_on(tx));
        // the chains between steps 2 and 7
        let kept = now_chains.map_or(Chains::NONE, |n| n.and(new_chains));

        // whether steps 2 and 7 switch chains
        let chains_off = now_chains != Some(kept);
        let chains_on = kept != new_chains;

        // 1. mute; the port's mode may change at step 2 or 7 (1 rx + 2 tx
        // to 2 rx + 1 tx passes through 1 + 1); a chains change with a tx
        // chain on runs the tx quadrature calibration
        let could_transmit = differs(p.now.reference, want.reference).is_some()
            || differs(p.now.rate, want.rate).is_some()
            || differs(p.now.tx_bandwidth, want.tx_bandwidth).is_some()
            || (0..2).any(|d| differs(p.now.lo[d], want.lo[d]).is_some())
            || (chains_off && !kept.tx.is_empty())
            || (chains_on && !new_chains.tx.is_empty())
            || now_chains.is_none_or(|n| n.dual() != kept.dual() || kept.dual() != new_chains.dual());
        for c in Ch::ALL {
            let switched_off = on(now_chains, c.index()) && !new_chains.tx_on(c.index());
            if (could_transmit || switched_off) && p.now.tx_atten[c.index()] != Some(TxAtten::MUTE) {
                p.emit(Change::Gain(Gain::Tx(c, TxAtten::MUTE)));
            }
        }
        // 2. chains off
        if chains_off {
            p.emit(Change::Chains(kept));
        }
        // 3, 4. reference, rate
        if let Some(r) = differs(p.now.reference, want.reference) {
            p.emit(Change::Reference(r));
        }
        if let Some(rate) = differs(p.now.rate, want.rate) {
            p.emit(Change::Rate(rate));
        }
        // 5, 6. bandwidth, LO
        if let Some(b) = differs(p.now.rx_bandwidth, want.rx_bandwidth) {
            p.emit(Change::Bandwidth(Bandwidth::Rx(b)));
        }
        if let Some(b) = differs(p.now.tx_bandwidth, want.tx_bandwidth) {
            p.emit(Change::Bandwidth(Bandwidth::Tx(b)));
        }
        for direction in [Dir::Rx, Dir::Tx] {
            if let Some(hz) = differs(p.now.lo[direction as usize], want.lo[direction as usize]) {
                p.emit(Change::Lo { direction, hz });
            }
        }
        // 7. chains on
        if chains_on {
            p.emit(Change::Chains(new_chains));
        }
        // 8. gains, tx last
        for c in Ch::ALL {
            if let Some(g) = differs(p.now.rx_gain[c.index()], want.rx_gain[c.index()]) {
                p.emit(Change::Gain(Gain::Rx(c, g)));
            }
        }
        for c in Ch::ALL {
            if let Some(a) = differs(p.now.tx_atten[c.index()], want.tx_atten[c.index()]) {
                p.emit(Change::Gain(Gain::Tx(c, a)));
            }
        }
        p.changes
    }
}

// -- the plan -----------------------------------------------------------------

/// One operation on the radio, in the configuration's own units: integers,
/// so two operations compare exactly (`Eq`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Change {
    Reference(Reference),
    /// Sample rate.
    Rate(RateHz),
    /// A direction's analog filter.
    Bandwidth(Bandwidth),
    /// A direction's synthesizer.
    Lo { direction: Dir, hz: LoHz },
    /// Which chains are on (the data port's channel count follows).
    Chains(Chains),
    /// A channel's gain.
    Gain(Gain),
}

/// A direction's analog filter setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Bandwidth {
    Rx(RxBandwidthHz),
    Tx(TxBandwidthHz),
}

impl Bandwidth {
    pub fn direction(self) -> Dir {
        match self {
            Bandwidth::Rx(_) => Dir::Rx,
            Bandwidth::Tx(_) => Dir::Tx,
        }
    }

    pub fn hz(self) -> units::Hz {
        match self {
            Bandwidth::Rx(b) => b.hz(),
            Bandwidth::Tx(b) => b.hz(),
        }
    }
}

/// A channel's gain: an rx gain-table index, or a tx attenuation word.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Gain {
    Rx(Ch, RxGainIndex),
    Tx(Ch, TxAtten),
}

impl Gain {
    pub fn direction(self) -> Dir {
        match self {
            Gain::Rx(..) => Dir::Rx,
            Gain::Tx(..) => Dir::Tx,
        }
    }

    pub fn channel(self) -> Ch {
        match self {
            Gain::Rx(c, _) | Gain::Tx(c, _) => c,
        }
    }

    /// As the configuration writes it, dB (exact): rx the index, tx 89.75 dB
    /// minus the attenuation (what the driver's `set_gain` takes).
    pub fn gain_db(self) -> f64 {
        match self {
            Gain::Rx(_, g) => g.gain_db(),
            Gain::Tx(_, a) => a.gain_db(),
        }
    }
}

/// A change as a reader says it: "rx LO 2.45 GHz", "tx ch1 gain 55.5 dB",
/// "chains: rx ch0+ch1, tx off".
impl std::fmt::Display for Change {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        let dir = |d: Dir| match d { Dir::Rx => "rx", Dir::Tx => "tx" };
        let channels = |c: Channels| match (c.contains(0), c.contains(1)) {
            (false, false) => "off", (true, false) => "ch0", (false, true) => "ch1", (true, true) => "ch0+ch1",
        };
        match self {
            Change::Reference(Reference::Internal) => write!(f, "reference internal (the TCXO, free-running)"),
            Change::Reference(Reference::External) => write!(f, "reference external (10 MHz at REF)"),
            Change::Rate(r) => write!(f, "rate {r}"),
            Change::Bandwidth(b) => write!(f, "{} bandwidth {}", dir(b.direction()), b.hz()),
            Change::Lo { direction, hz } => write!(f, "{} LO {hz}", dir(*direction)),
            Change::Chains(c) => write!(f, "chains: rx {}, tx {}", channels(c.rx), channels(c.tx)),
            Change::Gain(g) => write!(f, "{} {} gain {}", dir(g.direction()), g.channel(), units::quantity(g.gain_db(), "dB")),
        }
    }
}

/// What the radio holds; None: unknown (or, for a target, left as it is).
#[derive(Clone, Debug, Default, PartialEq)]
struct State {
    reference: Option<Reference>,
    rate: Option<RateHz>,
    rx_bandwidth: Option<RxBandwidthHz>,
    tx_bandwidth: Option<TxBandwidthHz>,
    /// Index: Dir.
    lo: [Option<LoHz>; 2],
    chains: Option<Chains>,
    rx_gain: [Option<RxGainIndex>; 2],
    tx_atten: [Option<TxAtten>; 2],
}

impl State {
    /// The state `c` means: what it sets, a tx chain that is off at the
    /// most attenuation.
    fn of(c: &RadioConfig) -> State {
        let mut s = State {
            reference: Some(c.reference),
            rate: Some(c.rate),
            chains: Some(c.chains()),
            tx_atten: [Some(TxAtten::MUTE); 2],
            ..State::default()
        };
        if let Some(rx) = &c.rx {
            s.rx_bandwidth = Some(rx.bandwidth);
            s.lo[Dir::Rx as usize] = Some(rx.lo);
            s.rx_gain = Ch::ALL.map(|k| rx.chans.get(k).copied());
        }
        if let Some(tx) = &c.tx {
            s.tx_bandwidth = Some(tx.bandwidth);
            s.lo[Dir::Tx as usize] = Some(tx.lo);
            for (k, a) in tx.chans.iter() {
                s.tx_atten[k.index()] = Some(*a);
            }
        }
        s
    }

    /// What a change does to the radio (module doc, the plan): only what
    /// it names, except a rate change, after which both bandwidths are
    /// unknown.
    fn apply(&mut self, change: &Change) {
        match *change {
            Change::Reference(r) => self.reference = Some(r),
            Change::Rate(r) => {
                self.rate = Some(r);
                self.rx_bandwidth = None;
                self.tx_bandwidth = None;
            }
            Change::Bandwidth(Bandwidth::Rx(b)) => self.rx_bandwidth = Some(b),
            Change::Bandwidth(Bandwidth::Tx(b)) => self.tx_bandwidth = Some(b),
            Change::Lo { direction, hz } => self.lo[direction as usize] = Some(hz),
            Change::Chains(c) => self.chains = Some(c),
            Change::Gain(Gain::Rx(c, g)) => self.rx_gain[c.index()] = Some(g),
            Change::Gain(Gain::Tx(c, a)) => self.tx_atten[c.index()] = Some(a),
        }
    }
}

/// The target value when it is set and the radio holds another.
fn differs<T: PartialEq + Copy>(now: Option<T>, want: Option<T>) -> Option<T> {
    want.filter(|w| now != Some(*w))
}

struct Plan {
    now: State,
    changes: Vec<Change>,
}

impl Plan {
    fn emit(&mut self, c: Change) {
        self.now.apply(&c);
        self.changes.push(c);
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::ad9361::MIN_RATE;
    use Dir::{Rx as DRx, Tx as DTx};

    // The tests build and edit the file's form (`RawConfig`, the fields as
    // written) and check it through the one rule function, `try_from`;
    // plans are compared in the plain units the expectations are written in.
    type Config = RawConfig;

    impl RawConfig {
        fn parse(text: &str) -> Result<RawConfig, ConfigError> {
            let r: RawConfig = toml::from_str(text).map_err(|e| syntax(text, &e))?;
            r.validate()?;
            Ok(r)
        }

        fn validate(&self) -> Result<(), ConfigError> {
            RadioConfig::try_from(self.clone()).map(drop)
        }

        fn typed(&self) -> RadioConfig {
            RadioConfig::try_from(self.clone()).expect("a valid file")
        }

        fn chains(&self) -> Chains {
            self.typed().chains()
        }

        fn changes(old: Option<&RawConfig>, new: &RawConfig) -> Vec<C> {
            RadioConfig::changes(old.map(RawConfig::typed).as_ref(), &new.typed()).iter().map(plain).collect()
        }
    }

    /// A change in plain units: what the expectations below are written in.
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum C {
        Reference(Reference),
        Rate { hz: f64 },
        Bandwidth { direction: Dir, hz: f64 },
        Lo { direction: Dir, hz: f64 },
        Chains(Chains),
        Gain { direction: Dir, channel: usize, db: f64 },
    }

    fn plain(c: &Change) -> C {
        match *c {
            Change::Reference(r) => C::Reference(r),
            Change::Rate(r) => C::Rate { hz: r.as_f64() },
            Change::Bandwidth(b) => C::Bandwidth { direction: b.direction(), hz: b.hz().as_f64() },
            Change::Lo { direction, hz } => C::Lo { direction, hz: hz.as_f64() },
            Change::Chains(c) => C::Chains(c),
            Change::Gain(g) => C::Gain { direction: g.direction(), channel: g.channel().index(), db: g.gain_db() },
        }
    }

    const EXAMPLE: &str = include_str!("../examples/config.toml");
    const MINIMAL: &str = "rate_hz = 1e6\n\
                           [rx]\nlo_hz = 100e6\nbandwidth_hz = 1e6\nch0 = { gain_db = 30 }\n";

    fn example() -> Config {
        Config::parse(EXAMPLE).unwrap()
    }

    /// 1 rx + 1 tx channel, sc12, 10 MS/s: inside every limit, so that a
    /// test moves one value to its boundary.
    fn base() -> Config {
        Config::parse(
            "rate_hz = 10e6\n\
             [rx]\nlo_hz = 1e9\nbandwidth_hz = 5e6\nch0 = { gain_db = 30 }\n\
             [tx]\nlo_hz = 1e9\nbandwidth_hz = 5e6\nch0 = { gain_db = 30 }\n",
        )
        .unwrap()
    }

    fn with(f: impl FnOnce(&mut Config)) -> Result<(), ConfigError> {
        let mut c = base();
        f(&mut c);
        c.validate()
    }

    fn rx(c: &mut Config) -> &mut Rx {
        c.rx.as_mut().unwrap()
    }

    fn tx(c: &mut Config) -> &mut Tx {
        c.tx.as_mut().unwrap()
    }

    /// The Range error's key and value, or a panic.
    fn range_of(r: Result<(), ConfigError>) -> (String, f64) {
        match r {
            Err(ConfigError::Field { path, value, rule: FieldRule::Range { .. } }) => (path, value),
            other => panic!("expected a range error, got {other:?}"),
        }
    }

    // -- parsing ----------------------------------------------------------------

    #[test]
    fn parses_the_example() {
        let c = example();
        assert_eq!((c.rate_hz, c.reference), (30.72e6, Reference::Internal));
        let r = c.rx.as_ref().unwrap();
        assert_eq!((r.lo_hz, r.bandwidth_hz), (2.45e9, 20e6));
        assert_eq!(r.ch0, Some(RxChannel { gain_db: 60.0 }));
        assert_eq!(r.ch1, Some(RxChannel { gain_db: 55.0 }));
        let t = c.tx.as_ref().unwrap();
        assert_eq!((t.lo_hz, t.bandwidth_hz), (2.45e9, 20e6));
        assert_eq!((t.ch0, t.ch1), (Some(TxChannel { gain_db: 60.0 }), Some(TxChannel { gain_db: 55.5 })));
        assert_eq!(c.chains(), Chains { rx: Channels::BOTH, tx: Channels::BOTH });
    }

    #[test]
    fn parses_the_minimal_with_its_defaults() {
        let c = Config::parse(MINIMAL).unwrap();
        assert_eq!(c.reference, Reference::Internal);
        assert_eq!(c.tx, None);
        assert_eq!(c.chains(), Chains { rx: Channels::CH0, tx: Channels::NONE });
    }

    /// The ready-made configurations: each is accepted, and none transmits.
    #[test]
    fn every_ready_made_configuration_is_valid_and_receive_only() {
        let examples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
        for dir in ["amateur", "cellular"] {
            let mut seen = 0;
            for entry in std::fs::read_dir(examples.join(dir)).unwrap() {
                let path = entry.unwrap().path();
                if path.extension().is_some_and(|e| e == "toml") {
                    let text = std::fs::read_to_string(&path).unwrap();
                    let c = Config::parse(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
                    assert_eq!(c.tx, None, "{}", path.display());
                    seen += 1;
                }
            }
            assert!(seen > 0, "no configuration in examples/{dir}");
        }
    }

    #[test]
    fn what_this_image_cannot_run_is_rejected() {
        let external = MINIMAL.replace("rate_hz = 1e6", "rate_hz = 1e6\nreference = \"external\"");
        let e = Config::parse(&external).unwrap_err();
        assert!(matches!(e, ConfigError::NotBuilt { key: "reference", value: "external", .. }), "{e:?}");
        assert_eq!(e.to_string(),
                   "reference = \"external\": not built yet (the ADF4001's lock output reaches no FPGA input in this image, so a lock to REF cannot be confirmed; the host does not yet write its charge pump to normal mode)");
        // negative control: internal, written out, is fine
        assert!(Config::parse(&MINIMAL.replace("rate_hz = 1e6", "rate_hz = 1e6\nreference = \"internal\"")).is_ok());
        // no antenna key: the switches are not driven
        match Config::parse(&MINIMAL.replace("gain_db = 30", "gain_db = 30, antenna = \"RX2\"")) {
            Err(ConfigError::Syntax { message: m, .. }) => assert!(m.contains("unknown field `antenna`"), "{m}"),
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn rejects_unknown_misspelled_and_missing_keys() {
        let cases = [
            (MINIMAL.replace("rate_hz = 1e6", "rate_hz = 1e6\ngain = 3"), "unknown field `gain`"),
            (MINIMAL.replace("bandwidth_hz", "agc = false\nbandwidth_hz"), "unknown field `agc`"),
            (MINIMAL.replace("gain_db = 30", "gain_db = 30, agc = true"), "unknown field `agc`"),
            (MINIMAL.replace("ch0", "ch2"), "unknown field `ch2`"),
            (MINIMAL.replace("lo_hz", "freq"), "unknown field `freq`"),
            (format!("{MINIMAL}[tx]\nlo_hz = 1e9\nbandwidth_hz = 1e6\nch0 = {{ gain_db = 1, antenna = \"TX/RX\" }}\n"),
             "unknown field `antenna`"),
            (MINIMAL.replace("gain_db = 30", ""), "missing field `gain_db`"),
            (MINIMAL.replace("rate_hz = 1e6", "rate_hz = 1e6\nreference = \"gpsdo\""), "gpsdo"),
        ];
        for (text, needle) in cases {
            match Config::parse(&text) {
                Err(ConfigError::Syntax { message: m, .. }) => assert!(m.contains(needle), "{needle:?} not in {m:?}"),
                other => panic!("{text}\n-> {other:?}"),
            }
        }
    }

    /// toml's refusal keeps its place, the line and column (from
    /// 1, the column in characters) where its span begins.
    #[test]
    fn a_syntax_error_names_its_line_and_column() {
        let unknown = MINIMAL.replace("rate_hz = 1e6", "rate_hz = 1e6\ngain = 3");
        let Err(ConfigError::Syntax { line, column, message }) = RadioConfig::parse(&unknown) else { panic!("accepted") };
        assert_eq!((line, column), (2, 1), "{message}");
        assert!(message.starts_with("unknown field `gain`"), "{message}");
        let e = RadioConfig::parse(&unknown).unwrap_err().to_string();
        assert!(e.starts_with("configuration, line 2, column 1: unknown field `gain`"), "{e}");
        // a value of the wrong type, inside an inline table: its column
        let typed = MINIMAL.replace("gain_db = 30", "gain_db = \"thirty\"");
        let Err(ConfigError::Syntax { line, column, message }) = RadioConfig::parse(&typed) else { panic!("accepted") };
        assert_eq!((line, column), (5, 19), "{message}");
        // a column counts characters, not bytes: two-byte characters before
        // the error, on its line, move it as far as ASCII ones do
        let at = |key: &str| {
            let text = MINIMAL.replace("rate_hz = 1e6", &format!("rate_hz = 1e6\n\"{key}\" = 1 2"));
            let Err(ConfigError::Syntax { line, column, .. }) = RadioConfig::parse(&text) else { panic!("accepted") };
            (line, column)
        };
        assert_eq!(at("\u{b5}\u{b5}"), at("uu"));
        assert_eq!(at("uu").0, 2);
    }

    // -- limits, each at its boundary ---------------------------------------

    #[test]
    fn rate_limits() {
        // 1 channel per direction: 61.44 MS/s (sc12: 61.44e6 x 6 = 369 MB/s)
        assert_eq!(with(|c| c.rate_hz = 61.44e6), Ok(()));
        assert_eq!(range_of(with(|c| c.rate_hz = 61_440_001.0)), ("rate_hz".into(), 61_440_001.0));
        // the lowest rate, without sections (their filters need more)
        let low = |c: &mut Config, hz| {
            c.rate_hz = hz;
            c.rx = None;
            c.tx = None;
        };
        assert_eq!(with(|c| low(c, MIN_RATE)), Ok(()));
        assert_eq!(range_of(with(|c| low(c, MIN_RATE - 1.0))), ("rate_hz".into(), MIN_RATE - 1.0));
        assert!(matches!(with(|c| c.rate_hz = f64::NAN), Err(ConfigError::Field { rule: FieldRule::WholeHz, .. })));
        // 2 channels in either direction: 30.72 MS/s
        let two_rx = |c: &mut Config| rx(c).ch1 = Some(RxChannel { gain_db: 0.0 });
        let two_tx = |c: &mut Config| tx(c).ch1 = Some(TxChannel { gain_db: 0.0 });
        for (two, ch1) in [(two_rx as fn(&mut Config), "rx.ch1"), (two_tx, "tx.ch1")] {
            assert_eq!(with(|c| { two(c); c.rate_hz = 30.72e6 }), Ok(()));
            assert_eq!(
                with(|c| { two(c); c.rate_hz = 30_720_001.0 }),
                Err(ConfigError::Cross { paths: ["rate_hz", ch1],
                                         rule: CrossRule::RateForChannels { rate_hz: 30_720_001.0, max_hz: 30.72e6 } })
            );
        }
    }

    #[test]
    fn lo_limits() {
        for (key, set, max) in [
            ("rx.lo_hz", (|c: &mut Config, hz| rx(c).lo_hz = hz) as fn(&mut Config, f64), ad9361::MAX_RX_LO),
            ("tx.lo_hz", |c, hz| tx(c).lo_hz = hz, 6e9),
        ] {
            assert_eq!(with(|c| set(c, 70e6)), Ok(()));
            assert_eq!(with(|c| set(c, max)), Ok(()));
            assert_eq!(range_of(with(|c| set(c, 69_999_999.0))), (key.into(), 69_999_999.0));
            assert_eq!(range_of(with(|c| set(c, 6_000_000_001.0))), (key.into(), 6_000_000_001.0));
        }
    }

    #[test]
    fn bandwidth_limits_are_what_the_filters_reach() {
        for (key, set, min, max) in [
            ("rx.bandwidth_hz", (|c: &mut Config, hz| rx(c).bandwidth_hz = hz) as fn(&mut Config, f64), 800e3, 56e6),
            ("tx.bandwidth_hz", |c, hz| tx(c).bandwidth_hz = hz, 1.08e6, 40e6),
        ] {
            assert_eq!(with(|c| set(c, min)), Ok(()));
            assert_eq!(range_of(with(|c| set(c, min - 1.0))), (key.into(), min - 1.0));
            assert_eq!(with(|c| { c.rate_hz = 61.44e6; set(c, max) }), Ok(()));
            assert_eq!(range_of(with(|c| { c.rate_hz = 61.44e6; set(c, max + 1.0) })), (key.into(), max + 1.0));
            // the old limits (UHD's 200e3 ..= 56e6) are not all reachable
            assert!(with(|c| set(c, 200e3)).is_err());
            // no wider than the rate (10 MS/s in base)
            assert_eq!(with(|c| set(c, 10e6)), Ok(()));
            assert_eq!(
                with(|c| set(c, 10_000_001.0)),
                Err(ConfigError::Cross { paths: [key, "rate_hz"], rule: CrossRule::BandwidthAboveRate { bandwidth_hz: 10_000_001.0, rate_hz: 10e6 } })
            );
        }
        // the tx maximum below the rx one: 41 MHz is rx-only
        assert_eq!(with(|c| { c.rate_hz = 61.44e6; rx(c).bandwidth_hz = 41e6 }), Ok(()));
    }

    #[test]
    fn rx_gain_limits_and_step() {
        let set = |db| move |c: &mut Config| rx(c).ch0.as_mut().unwrap().gain_db = db;
        for db in [0.0, 1.0, 75.0, 76.0] {
            assert_eq!(with(set(db)), Ok(()), "{db}");
        }
        for db in [-1.0, 77.0] {
            assert_eq!(range_of(with(set(db))), ("rx.ch0.gain_db".into(), db));
        }
        for db in [30.5, 0.25, 75.75] {
            assert_eq!(with(set(db)), Err(ConfigError::Field { path: "rx.ch0.gain_db".into(), value: db, rule: FieldRule::Step { step: 1.0 } }));
        }
        // the key names the channel
        let ch1 = with(|c| rx(c).ch1 = Some(RxChannel { gain_db: 77.0 }));
        assert_eq!(range_of(ch1).0, "rx.ch1.gain_db");
    }

    #[test]
    fn tx_gain_limits_and_step() {
        let set = |db| move |c: &mut Config| tx(c).ch0.as_mut().unwrap().gain_db = db;
        for db in [0.0, 0.25, 89.5, 89.75] {
            assert_eq!(with(set(db)), Ok(()), "{db}");
        }
        for db in [-0.25, 90.0] {
            assert_eq!(range_of(with(set(db))), ("tx.ch0.gain_db".into(), db));
        }
        for db in [0.1, 30.3, 89.7] {
            assert_eq!(with(set(db)), Err(ConfigError::Field { path: "tx.ch0.gain_db".into(), value: db, rule: FieldRule::Step { step: 0.25 } }));
        }
    }

    #[test]
    fn a_section_needs_a_channel_and_a_one_channel_direction_is_channel_0() {
        assert_eq!(with(|c| rx(c).ch0 = None), Err(ConfigError::Cross { paths: ["rx.ch0", "rx.ch1"], rule: CrossRule::NoChannel }));
        assert_eq!(with(|c| tx(c).ch0 = None), Err(ConfigError::Cross { paths: ["tx.ch0", "tx.ch1"], rule: CrossRule::NoChannel }));
        assert_eq!(with(|c| c.tx = None), Ok(())); // the whole section away: tx off
        // ch1 alone would run as a one-channel port carrying channel 0
        assert_eq!(with(|c| { let ch0 = rx(c).ch0.take(); rx(c).ch1 = ch0; }), Err(ConfigError::Cross { paths: ["rx.ch0", "rx.ch1"], rule: CrossRule::OnlyChannel1 }));
        assert_eq!(with(|c| { let ch0 = tx(c).ch0.take(); tx(c).ch1 = ch0; }), Err(ConfigError::Cross { paths: ["tx.ch0", "tx.ch1"], rule: CrossRule::OnlyChannel1 }));
        // ch0 alone, or both, are the one- and two-channel cases
        assert_eq!(with(|c| rx(c).ch1 = None), Ok(()));
        assert_eq!(with(|c| { rx(c).ch1 = Some(RxChannel { gain_db: 0.0 }); }), Ok(()));
    }

    #[test]
    fn messages_name_the_key_the_value_and_the_way_out() {
        let text = |r: Result<(), ConfigError>| r.unwrap_err().to_string();
        assert_eq!(text(with(|c| rx(c).lo_hz = 6_000_000_001.0)), "rx.lo_hz = 6.000000001 GHz: outside 70 MHz to 6 GHz");
        assert_eq!(text(with(|c| tx(c).ch0.as_mut().unwrap().gain_db = 0.1)), "tx.ch0.gain_db = 0.1: not a multiple of 0.25 dB");
        assert_eq!(text(with(|c| rx(c).ch0 = None)), "[rx] has no channel: add ch0 and/or ch1, or remove the section");
    }

    // -- the plan: exact plans --------------------------------------------------

    fn mute(c: usize) -> C {
        C::Gain { direction: DTx, channel: c, db: 0.0 }
    }

    #[test]
    fn from_unknown_everything_in_order() {
        let all = Chains { rx: Channels::BOTH, tx: Channels::BOTH };
        assert_eq!(Config::changes(None, &example()), [
            mute(0), mute(1), C::Chains(Chains::NONE),
            C::Reference(Reference::Internal), C::Rate { hz: 30.72e6 },
            C::Bandwidth { direction: DRx, hz: 20e6 }, C::Bandwidth { direction: DTx, hz: 20e6 },
            C::Lo { direction: DRx, hz: 2.45e9 }, C::Lo { direction: DTx, hz: 2.45e9 },
            C::Chains(all),
            C::Gain { direction: DRx, channel: 0, db: 60.0 }, C::Gain { direction: DRx, channel: 1, db: 55.0 },
            C::Gain { direction: DTx, channel: 0, db: 60.0 }, C::Gain { direction: DTx, channel: 1, db: 55.5 },
        ]);
    }

    #[test]
    fn identical_configs_need_nothing() {
        for text in [EXAMPLE, MINIMAL] {
            let c = Config::parse(text).unwrap();
            assert_eq!(Config::changes(Some(&c), &c), []);
        }
    }

    #[test]
    fn one_value_one_change() {
        let old = example();
        let one = |f: fn(&mut Config), want: C| {
            let mut new = old.clone();
            f(&mut new);
            new.validate().unwrap();
            assert_eq!(Config::changes(Some(&old), &new), [want]);
        };
        one(|c| rx(c).ch1.as_mut().unwrap().gain_db = 36.0, C::Gain { direction: DRx, channel: 1, db: 36.0 });
        one(|c| tx(c).ch0.as_mut().unwrap().gain_db = 61.25, C::Gain { direction: DTx, channel: 0, db: 61.25 });
        // an rx filter change does not transmit: no mute
        one(|c| rx(c).bandwidth_hz = 10e6, C::Bandwidth { direction: DRx, hz: 10e6 });
    }

    #[test]
    fn transmit_risks_are_muted_and_gains_restored_last() {
        let old = example();
        let unmute = [C::Gain { direction: DTx, channel: 0, db: 60.0 }, C::Gain { direction: DTx, channel: 1, db: 55.5 }];
        // an rx LO change moves the tx LO during calibration
        let mut new = old.clone();
        rx(&mut new).lo_hz = 915e6;
        assert_eq!(Config::changes(Some(&old), &new), [mute(0), mute(1), C::Lo { direction: DRx, hz: 915e6 }, unmute[0], unmute[1]]);
        // a rate change recalibrates; both filters are set again
        let mut new = old.clone();
        new.rate_hz = 25e6;
        assert_eq!(Config::changes(Some(&old), &new), [
            mute(0), mute(1), C::Rate { hz: 25e6 },
            C::Bandwidth { direction: DRx, hz: 20e6 }, C::Bandwidth { direction: DTx, hz: 20e6 },
            unmute[0], unmute[1],
        ]);
        // without tx there is nothing to mute
        let old = Config::parse(MINIMAL).unwrap();
        let mut new = old.clone();
        rx(&mut new).lo_hz = 433e6;
        assert_eq!(Config::changes(Some(&old), &new), [C::Lo { direction: DRx, hz: 433e6 }]);
    }

    #[test]
    fn tx_chains_off_muted_first_on_at_maximum_attenuation() {
        let both = example();
        let mut one = both.clone();
        tx(&mut one).ch1 = None;
        let rx2_tx1 = Chains { rx: Channels::BOTH, tx: Channels::CH0 };
        // off: tx 0 stays on, so set_channels calibrates it: both muted
        assert_eq!(Config::changes(Some(&both), &one), [
            mute(0), mute(1), C::Chains(rx2_tx1), C::Gain { direction: DTx, channel: 0, db: 60.0 },
        ]);
        // with no tx chain left on, only the one switched off is muted
        let mut rx_only = both.clone();
        rx_only.tx = None;
        let mut one_tx = rx_only.clone();
        one_tx.tx = Some(Tx { lo_hz: 2.45e9, bandwidth_hz: 20e6, ch0: Some(TxChannel { gain_db: 60.0 }), ch1: None });
        assert_eq!(Config::changes(Some(&one_tx), &rx_only), [mute(0), C::Chains(Chains { rx: Channels::BOTH, tx: Channels::NONE })]);
        // on: a new transmitter mutes the running one; gains last
        assert_eq!(Config::changes(Some(&one), &both), [
            mute(0), C::Chains(Chains { rx: Channels::BOTH, tx: Channels::BOTH }),
            C::Gain { direction: DTx, channel: 0, db: 60.0 }, C::Gain { direction: DTx, channel: 1, db: 55.5 },
        ]);
    }

    #[test]
    fn channel_count_falls_before_a_rate_rise_and_rises_after_a_rate_fall() {
        // 2 rx at 30.72 MS/s <-> 1 rx at 61.44 MS/s (sc12, rx only)
        let two = Config::parse("rate_hz = 30.72e6\n[rx]\nlo_hz = 1e9\nbandwidth_hz = 20e6\n\
                                 ch0 = { gain_db = 10 }\nch1 = { gain_db = 10 }\n").unwrap();
        let mut one = two.clone();
        one.rate_hz = 61.44e6;
        rx(&mut one).ch1 = None;
        let rx0 = Chains { rx: Channels::CH0, tx: Channels::NONE };
        let rx01 = Chains { rx: Channels::BOTH, tx: Channels::NONE };
        assert_eq!(Config::changes(Some(&two), &one), [
            C::Chains(rx0), C::Rate { hz: 61.44e6 }, C::Bandwidth { direction: DRx, hz: 20e6 },
        ]);
        assert_eq!(Config::changes(Some(&one), &two), [
            C::Rate { hz: 30.72e6 }, C::Bandwidth { direction: DRx, hz: 20e6 }, C::Chains(rx01),
            // a channel switched on gets every setting
            C::Gain { direction: DRx, channel: 1, db: 10.0 },
        ]);
    }

    #[test]
    fn a_port_mode_dip_between_the_ends_is_muted() {
        // 1 rx + 2 tx -> 2 rx + 1 tx: 2-channel at both ends, 1 + 1 after
        // step 2 (found by the generated pairs)
        let old = Config::parse("rate_hz = 25e6\n[rx]\nlo_hz = 1e9\nbandwidth_hz = 1e6\n\
                                 ch0 = { gain_db = 0 }\n[tx]\nlo_hz = 1e9\nbandwidth_hz = 2e6\n\
                                 ch0 = { gain_db = 40 }\nch1 = { gain_db = 40 }\n").unwrap();
        let mut new = old.clone();
        rx(&mut new).ch1 = Some(RxChannel { gain_db: 0.0 });
        tx(&mut new).ch1 = None;
        assert_eq!(Config::changes(Some(&old), &new), [
            mute(0), mute(1),
            C::Chains(Chains { rx: Channels::CH0, tx: Channels::CH0 }),
            C::Chains(Chains { rx: Channels::BOTH, tx: Channels::CH0 }),
            C::Gain { direction: DRx, channel: 1, db: 0.0 },
            C::Gain { direction: DTx, channel: 0, db: 40.0 },
        ]);
    }

    #[test]
    fn an_rx_chain_change_with_tx_on_is_muted() {
        // set_channels runs the tx quadrature calibration whenever a tx
        // chain is on, so dropping an rx channel under a running tx mutes it
        let old = example();
        let mut new = old.clone();
        rx(&mut new).ch1 = None;
        let rx1_tx2 = C::Chains(Chains { rx: Channels::CH0, tx: Channels::BOTH });
        let plan = Config::changes(Some(&old), &new);
        assert_eq!(plan, [
            mute(0), mute(1), rx1_tx2,
            C::Gain { direction: DTx, channel: 0, db: 60.0 }, C::Gain { direction: DTx, channel: 1, db: 55.5 },
        ]);
        assert!(check_plan(Some(&old), &new, &plan).is_ok());
        // negative control: the plan without the mute is caught by the model
        let e = check_plan(Some(&old), &new, &[rx1_tx2]).unwrap_err();
        assert!(e.starts_with("chains with tx gains"), "{e}");
        // and without tx the same rx change needs no mute
        let (mut old, mut new) = (old, new);
        old.tx = None;
        new.tx = None;
        assert_eq!(Config::changes(Some(&old), &new), [C::Chains(Chains { rx: Channels::CH0, tx: Channels::NONE })]);
    }

    // -- the plan: properties over generated pairs --------------------------------

    /// A radio that holds what it was told and checks, independently of
    /// `changes`, the rules a plan must keep: TX muted before anything that
    /// could transmit, a tx chain off only at 0 dB, the filters after the
    /// rate, the rate limit in every intermediate state, no write of a
    /// value already held.
    #[derive(Clone, Debug, Default)]
    struct Model {
        reference: Option<Reference>,
        rate_hz: Option<f64>,
        bandwidth_hz: [Option<f64>; 2],
        lo_hz: [Option<f64>; 2],
        chains: Option<Chains>,
        rx_gain_db: [Option<f64>; 2],
        tx_gain_db: [Option<f64>; 2],
    }

    fn put<T: PartialEq + Copy + std::fmt::Debug>(slot: &mut Option<T>, v: T, what: &str) -> Result<(), String> {
        if *slot == Some(v) {
            return Err(format!("{what} := {v:?}: the value already held"));
        }
        *slot = Some(v);
        Ok(())
    }

    fn dual(c: Chains) -> bool {
        c.rx == Channels::BOTH || c.tx == Channels::BOTH
    }

    impl Model {
        fn muted(&self, what: &str) -> Result<(), String> {
            if self.tx_gain_db == [Some(0.0); 2] { Ok(()) } else { Err(format!("{what} with tx gains {:?}", self.tx_gain_db)) }
        }

        fn rate_fits(&self) -> Result<(), String> {
            if let (Some(r), Some(c)) = (self.rate_hz, self.chains) {
                let max = if dual(c) { 30.72e6 } else { 61.44e6 };
                if r > max {
                    return Err(format!("rate {r} with chains {c:?}"));
                }
            }
            Ok(())
        }

        fn apply(&mut self, change: &C) -> Result<(), String> {
            match *change {
                C::Reference(r) => {
                    self.muted("reference")?;
                    put(&mut self.reference, r, "reference")
                }
                C::Rate { hz } => {
                    self.muted("rate")?;
                    if self.chains.is_none() {
                        return Err("rate with unknown chains".into());
                    }
                    put(&mut self.rate_hz, hz, "rate")?;
                    self.bandwidth_hz = [None; 2]; // what a rate change does
                    self.rate_fits()
                }
                C::Bandwidth { direction, hz } => {
                    if direction == DTx {
                        self.muted("tx bandwidth")?;
                    }
                    match self.rate_hz {
                        None => return Err("bandwidth before rate".into()),
                        Some(r) if hz > r => return Err(format!("bandwidth {hz} above rate {r}")),
                        _ => {}
                    }
                    put(&mut self.bandwidth_hz[direction as usize], hz, "bandwidth")
                }
                C::Lo { direction, hz } => {
                    self.muted("lo")?;
                    put(&mut self.lo_hz[direction as usize], hz, "lo")
                }
                C::Chains(c) => {
                    let old = self.chains;
                    // any tx chain on: set_channels calibrates it
                    if !c.tx.is_empty() || old.is_none_or(|o| dual(o) != dual(c)) {
                        self.muted("chains")?;
                    }
                    for k in 0..2 {
                        if !c.tx_on(k) && self.tx_gain_db[k] != Some(0.0) {
                            return Err(format!("tx chain {k} off at gain {:?}", self.tx_gain_db[k]));
                        }
                    }
                    put(&mut self.chains, c, "chains")?;
                    self.rate_fits()
                }
                C::Gain { direction: DRx, channel, db } => put(&mut self.rx_gain_db[channel], db, "rx gain"),
                C::Gain { direction: DTx, channel, db } => {
                    if db != 0.0 && !self.chains.is_some_and(|c| c.tx_on(channel)) {
                        return Err(format!("tx gain {db} on tx chain {channel}, which is off"));
                    }
                    put(&mut self.tx_gain_db[channel], db, "tx gain")
                }
            }
        }
    }

    /// The model holds what `c` says, read from `c` directly.
    fn holds(m: &Model, c: &Config) -> Result<(), String> {
        let mut bad = Vec::new();
        let mut check = |ok: bool, what: &str| if !ok { bad.push(what.to_string()) };
        check(m.reference == Some(c.reference), "reference");
        check(m.rate_hz == Some(c.rate_hz), "rate");
        let present = |a: bool, b: bool| Channels::new(a as u8 | (b as u8) << 1).unwrap();
        let rx_on = c.rx.as_ref().map_or(Channels::NONE, |r| present(r.ch0.is_some(), r.ch1.is_some()));
        let tx_on = c.tx.as_ref().map_or(Channels::NONE, |t| present(t.ch0.is_some(), t.ch1.is_some()));
        check(m.chains == Some(Chains { rx: rx_on, tx: tx_on }), "chains");
        if let Some(r) = &c.rx {
            check(m.bandwidth_hz[0] == Some(r.bandwidth_hz), "rx bandwidth");
            check(m.lo_hz[0] == Some(r.lo_hz), "rx lo");
            for (k, ch) in [r.ch0, r.ch1].into_iter().enumerate() {
                if let Some(ch) = ch {
                    check(m.rx_gain_db[k] == Some(ch.gain_db), "rx gain");
                }
            }
        }
        if let Some(t) = &c.tx {
            check(m.bandwidth_hz[1] == Some(t.bandwidth_hz), "tx bandwidth");
            check(m.lo_hz[1] == Some(t.lo_hz), "tx lo");
        }
        let tx = c.tx.as_ref();
        for (k, ch) in [tx.and_then(|t| t.ch0), tx.and_then(|t| t.ch1)].into_iter().enumerate() {
            check(m.tx_gain_db[k] == Some(ch.map_or(0.0, |ch| ch.gain_db)), "tx gain (0 when off)");
        }
        if bad.is_empty() { Ok(()) } else { Err(format!("model differs in {bad:?}: {m:?}")) }
    }

    /// What a plan did, for the coverage check.
    #[derive(Debug, Default)]
    struct Seen {
        mute: bool,
        chains_off: bool,
        chains_on: bool,
        reference: bool,
        rate: bool,
        bandwidth: bool,
        lo: bool,
        gain: bool,
    }

    /// Runs `plan` on a model configured as `old` (by the plan from
    /// unknown) and checks every rule: the model's, the order of the module
    /// doc, each value written at most once (a tx gain: mute, then its
    /// value), a mute only when the plan could transmit or switches that
    /// chain off, and the model holding `new` at the end.
    fn check_plan(old: Option<&Config>, new: &Config, plan: &[C]) -> Result<Seen, String> {
        let mut m = Model::default();
        if let Some(old) = old {
            for ch in Config::changes(None, old) {
                m.apply(&ch).map_err(|e| format!("configuring old: {e}"))?;
            }
            holds(&m, old)?;
        }
        let mut seen = Seen::default();
        let (mut last, mut prefix, mut could_transmit) = (-1, true, false);
        let mut muted = [false; 2];
        let mut switched_off = [false; 2];
        let mut writes = std::collections::HashMap::new();
        for ch in plan {
            let before = m.chains;
            let class = match *ch {
                C::Gain { direction: DTx, channel, db } if prefix && db == 0.0 => {
                    muted[channel] = true;
                    seen.mute = true;
                    -1
                }
                C::Chains(c) => {
                    let sub = Channels::is_subset;
                    let off = before.is_none_or(|o| sub(c.rx, o.rx) && sub(c.tx, o.tx));
                    let on = before.is_some_and(|o| sub(o.rx, c.rx) && sub(o.tx, c.tx));
                    if !c.tx.is_empty() || before.is_none_or(|o| dual(o) != dual(c))
                    {
                        could_transmit = true;
                    }
                    for (k, off) in switched_off.iter_mut().enumerate() {
                        *off |= !c.tx_on(k) && before.is_none_or(|o| o.tx_on(k));
                    }
                    if off {
                        seen.chains_off = true;
                        0
                    } else if on {
                        seen.chains_on = true;
                        7
                    } else {
                        return Err(format!("{ch:?} switches chains both on and off"));
                    }
                }
                C::Reference(_) => { could_transmit = true; seen.reference = true; 1 }
                C::Rate { .. } => { could_transmit = true; seen.rate = true; 2 }
                C::Bandwidth { direction: DRx, .. } => { seen.bandwidth = true; 3 }
                C::Bandwidth { direction: DTx, .. } => { could_transmit = true; seen.bandwidth = true; 4 }
                C::Lo { direction, .. } => { could_transmit = true; seen.lo = true; 5 + direction as i32 }
                C::Gain { direction, .. } => { seen.gain = true; 8 + direction as i32 }
            };
            if class != -1 {
                prefix = false;
            }
            if class < last {
                return Err(format!("{ch:?} after an operation of a later step"));
            }
            last = class;
            let key = match *ch {
                C::Gain { direction, channel, .. } => format!("gain {direction:?} {channel}"),
                C::Bandwidth { direction, .. } => format!("bandwidth {direction:?}"),
                C::Lo { direction, .. } => format!("lo {direction:?}"),
                C::Chains(_) => format!("chains {class}"),
                _ => format!("{:?}", std::mem::discriminant(ch)),
            };
            let n = writes.entry(key.clone()).or_insert(0);
            *n += 1;
            if *n > if key.starts_with("gain Tx") { 2 } else { 1 } {
                return Err(format!("{key} written {n} times"));
            }
            m.apply(ch)?;
        }
        // a mute is a 0 dB written first and undone later (a single 0 dB is
        // just the gain new asks for)
        for k in 0..2 {
            let undone = writes.get(&format!("gain Tx {k}")) == Some(&2);
            if muted[k] && undone && !could_transmit && !switched_off[k] {
                return Err(format!("tx {k} muted without a reason"));
            }
        }
        holds(&m, new)?;
        Ok(seen)
    }

    /// xorshift64*: deterministic, so a failure reproduces.
    struct Rng(u64);

    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
        }
        fn below(&mut self, n: usize) -> usize {
            (self.next() % n as u64) as usize
        }
        fn pick<T: Copy>(&mut self, xs: &[T]) -> T {
            xs[self.below(xs.len())]
        }
        fn coin(&mut self) -> bool {
            self.below(2) == 0
        }
    }

    // Few values per key, the limits among them, so that generated
    // configurations often share values and differ in few.
    const RATES: [f64; 6] = [MIN_RATE, 1e6, 10e6, 25e6, 30.72e6, 61.44e6];
    const LOS: [f64; 4] = [70e6, 915e6, 2.45e9, 6e9];
    const RX_BANDWIDTHS: [f64; 4] = [800e3, 1e6, 20e6, 56e6];
    const TX_BANDWIDTHS: [f64; 4] = [1.08e6, 2e6, 20e6, 40e6];
    const RX_GAINS: [f64; 3] = [0.0, 31.0, 76.0];
    const TX_GAINS: [f64; 3] = [0.0, 40.25, 89.75];

    fn rx_channel(r: &mut Rng) -> Option<RxChannel> {
        r.coin().then(|| RxChannel { gain_db: r.pick(&RX_GAINS) })
    }

    fn tx_channel(r: &mut Rng) -> Option<TxChannel> {
        r.coin().then(|| TxChannel { gain_db: r.pick(&TX_GAINS) })
    }

    fn random_rx(r: &mut Rng) -> Rx {
        Rx { lo_hz: r.pick(&LOS), bandwidth_hz: r.pick(&RX_BANDWIDTHS), ch0: rx_channel(r), ch1: rx_channel(r) }
    }

    fn random_tx(r: &mut Rng) -> Tx {
        Tx { lo_hz: r.pick(&LOS), bandwidth_hz: r.pick(&TX_BANDWIDTHS), ch0: tx_channel(r), ch1: tx_channel(r) }
    }

    fn random_config(r: &mut Rng) -> Config {
        loop {
            let c = Config {
                rate_hz: r.pick(&RATES),
                reference: Reference::Internal,
                rx: (r.below(5) != 0).then(|| random_rx(r)),
                tx: (r.below(3) != 0).then(|| random_tx(r)),
            };
            if c.validate().is_ok() {
                return c;
            }
        }
    }

    /// `c` with one to three keys changed, valid.
    fn mutate(r: &mut Rng, c: &Config) -> Config {
        loop {
            let mut m = c.clone();
            for _ in 0..1 + r.below(3) {
                match r.below(10) {
                    0 => m.rate_hz = r.pick(&RATES),
                    1 => {}
                    2 => m.rx = if m.rx.is_some() { None } else { Some(random_rx(r)) },
                    3 => m.tx = if m.tx.is_some() { None } else { Some(random_tx(r)) },
                    4 => if let Some(x) = &mut m.rx { x.lo_hz = r.pick(&LOS) },
                    5 => if let Some(x) = &mut m.tx { x.lo_hz = r.pick(&LOS) },
                    6 => if let Some(x) = &mut m.rx { x.bandwidth_hz = r.pick(&RX_BANDWIDTHS) },
                    7 => if let Some(x) = &mut m.tx { x.bandwidth_hz = r.pick(&TX_BANDWIDTHS) },
                    8 => if let Some(x) = &mut m.rx {
                        if r.coin() { x.ch0 = rx_channel(r) } else { x.ch1 = rx_channel(r) }
                    },
                    _ => if let Some(x) = &mut m.tx {
                        if r.coin() { x.ch0 = tx_channel(r) } else { x.ch1 = tx_channel(r) }
                    },
                }
            }
            if m.validate().is_ok() {
                return m;
            }
        }
    }

    #[test]
    fn plans_keep_every_rule_over_generated_pairs() {
        const PAIRS: usize = 5000;
        let mut r = Rng(0x9E37_79B9_7F4A_7C15);
        let mut counts = [0usize; 8];
        let (mut empty, mut identical) = (0, 0);
        for i in 0..PAIRS {
            let a = random_config(&mut r);
            let b = if r.coin() { mutate(&mut r, &a) } else { random_config(&mut r) };
            for old in [Some(&a), None] {
                let plan = Config::changes(old, &b);
                let seen = check_plan(old, &b, &plan)
                    .unwrap_or_else(|e| panic!("pair {i}: {e}\nold {old:?}\nnew {b:?}\nplan {plan:?}"));
                let flags = [seen.mute, seen.chains_off, seen.chains_on, seen.reference, seen.rate,
                             seen.bandwidth, seen.lo, seen.gain];
                for (n, f) in counts.iter_mut().zip(flags) {
                    *n += f as usize;
                }
                if old.is_some() && plan.is_empty() {
                    empty += 1;
                }
            }
            if a == b {
                identical += 1;
                assert_eq!(Config::changes(Some(&a), &b), [], "pair {i}");
            }
            assert_eq!(Config::changes(Some(&b), &b), [], "pair {i}");
        }
        // coverage: every kind of step occurred often, so no rule held vacuously
        assert!(counts.iter().all(|&n| n > PAIRS / 20), "{counts:?}");
        assert!(identical > 0 && empty >= identical, "{identical} identical, {empty} empty plans");
    }

    #[test]
    fn the_checker_rejects_broken_plans() {
        let old = example();
        let mut new = old.clone();
        new.rate_hz = 25e6;
        rx(&mut new).bandwidth_hz = 10e6;
        tx(&mut new).ch0.as_mut().unwrap().gain_db = 61.0;
        let good = Config::changes(Some(&old), &new);
        assert_eq!(good, [
            mute(0), mute(1), C::Rate { hz: 25e6 },
            C::Bandwidth { direction: DRx, hz: 10e6 }, C::Bandwidth { direction: DTx, hz: 20e6 },
            C::Gain { direction: DTx, channel: 0, db: 61.0 }, C::Gain { direction: DTx, channel: 1, db: 55.5 },
        ]);
        assert!(check_plan(Some(&old), &new, &good).is_ok());
        let broken = |f: &dyn Fn(&mut Vec<C>)| {
            let mut p = good.clone();
            f(&mut p);
            check_plan(Some(&old), &new, &p).unwrap_err()
        };
        // no mute before the rate change
        assert!(broken(&|p| { p.drain(..2); }).starts_with("rate with tx gains"));
        // a gain first
        assert!(broken(&|p| { let g = p.pop().unwrap(); p.insert(2, g) }).contains("later step"));
        // a filter before the rate (rate known from old: caught by order)
        assert!(broken(&|p| p.swap(2, 3)).contains("later step"));
        // a value written twice
        assert!(broken(&|p| p.insert(3, C::Rate { hz: 25e6 })).contains("written 2 times"));
        // an operation missing: the model does not reach new
        assert!(broken(&|p| { p.remove(4); }).contains("model differs"));
        // a value written that the radio already holds
        let mut g = old.clone();
        rx(&mut g).ch0.as_mut().unwrap().gain_db = 41.0;
        let one = Config::changes(Some(&old), &g);
        assert_eq!(one, [C::Gain { direction: DRx, channel: 0, db: 41.0 }]);
        let mut p = one.clone();
        p.push(C::Gain { direction: DRx, channel: 1, db: 55.0 });
        assert!(check_plan(Some(&old), &g, &p).unwrap_err().contains("already held"));
        // a mute without a reason
        let mut p = one.clone();
        p.insert(0, mute(0));
        p.push(C::Gain { direction: DTx, channel: 0, db: 60.0 });
        assert!(check_plan(Some(&old), &g, &p).unwrap_err().contains("without a reason"));
    }

    /// apply's plan printed Rust's Debug ("Chains(Chains { rx:
    /// Channels(0), tx: Channels(0) })") and a range error raw Hz in range
    /// syntax ("outside 70000000 ..= 6000000000 Hz"): both in words and
    /// units a reader uses.
    #[test]
    fn changes_and_ranges_read_as_words() {
        let plan = RadioConfig::changes(None, &RadioConfig::parse(include_str!("../examples/config.toml")).unwrap());
        let words: Vec<String> = plan.iter().map(|c| c.to_string()).collect();
        for w in &words {
            assert!(!w.contains('{') && !w.contains("Channels(") && !w.contains("hz:"), "{w}");
        }
        assert!(words.contains(&"rx LO 2.45 GHz".to_string()), "{words:?}");
        assert!(words.contains(&"rate 30.72 MHz".to_string()), "{words:?}");
        assert_eq!(Change::Chains(Chains::NONE).to_string(), "chains: rx off, tx off");
        assert_eq!(Change::Gain(Gain::Tx(Ch::Ch1, TxAtten::from_gain_db(55.5).unwrap())).to_string(), "tx ch1 gain 55.5 dB");
        let e = Config::parse("rate_hz = 30.72e6\n[rx]\nlo_hz = 1e3\nbandwidth_hz = 10e6\nch0 = { gain_db = 40 }\n").unwrap_err();
        assert_eq!(e.to_string(), "rx.lo_hz = 1 kHz: outside 70 MHz to 6 GHz");
    }

    // -- the typed configuration ------------------------------------------------

    /// Every frequency is whole hertz, refused under its key
    /// otherwise (the chip would truncate it unseen); NaN is no frequency.
    #[test]
    fn frequencies_are_whole_hertz() {
        for (key, set) in [
            ("rate_hz", (|c: &mut Config, hz| c.rate_hz = hz) as fn(&mut Config, f64)),
            ("rx.lo_hz", |c, hz| rx(c).lo_hz = hz),
            ("tx.lo_hz", |c, hz| tx(c).lo_hz = hz),
            ("rx.bandwidth_hz", |c, hz| rx(c).bandwidth_hz = hz),
            ("tx.bandwidth_hz", |c, hz| tx(c).bandwidth_hz = hz),
        ] {
            assert_eq!(with(|c| set(c, 2e6 + 0.5)), Err(ConfigError::Field { path: key.into(), value: 2e6 + 0.5, rule: FieldRule::WholeHz }), "{key}");
            assert!(matches!(with(|c| set(c, f64::NAN)), Err(ConfigError::Field { rule: FieldRule::WholeHz, .. })), "{key}");
        }
        let e = Config::parse(&MINIMAL.replace("lo_hz = 100e6", "lo_hz = 100000000.5")).unwrap_err();
        assert_eq!(e.to_string(), "rx.lo_hz = 100000000.5: not a whole number of hertz");
    }

    /// Every shipped file: a configuration written and parsed again is the
    /// same, `reference` included.
    #[test]
    fn a_written_configuration_parses_to_itself() {
        let examples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
        let mut files = vec![examples.join("config.toml")];
        for dir in ["amateur", "cellular"] {
            files.extend(std::fs::read_dir(examples.join(dir)).unwrap().map(|e| e.unwrap().path()));
        }
        for path in files.iter().filter(|p| p.extension().is_some_and(|e| e == "toml")) {
            let c = RadioConfig::parse(&std::fs::read_to_string(path).unwrap()).unwrap();
            let text = c.to_toml();
            assert!(text.contains("reference = \"internal\""), "{}: {text}", path.display());
            assert_eq!(RadioConfig::parse(&text).as_ref(), Ok(&c), "{}: {text}", path.display());
        }
    }

    /// An edit goes through the same rules as a file; the
    /// edits keep everything they do not name.
    #[test]
    fn edits_keep_the_rules() {
        let two = RadioConfig::parse("rate_hz = 30.72e6\n[rx]\nlo_hz = 145e6\nbandwidth_hz = 20e6\n\
                                      ch0 = { gain_db = 35 }\nch1 = { gain_db = 76 }\n").unwrap();
        let rate = |hz| RateHz::new(hz).unwrap();
        assert_eq!(two.with_rate(rate(30_720_001)), Err(ConfigError::Cross { paths: ["rate_hz", "rx.ch1"], rule: CrossRule::RateForChannels { rate_hz: 30_720_001.0, max_hz: 30.72e6 } }));
        assert_eq!(two.with_rate(rate(15_360_000)).unwrap_err(),
                   ConfigError::Cross { paths: ["rx.bandwidth_hz", "rate_hz"], rule: CrossRule::BandwidthAboveRate { bandwidth_hz: 20e6, rate_hz: 15.36e6 } });
        let half = two.with_rx_bandwidth(RxBandwidthHz::new(15_360_000).unwrap()).unwrap().with_rate(rate(15_360_000)).unwrap();
        assert_eq!((half.rate().get(), half.rx().unwrap().bandwidth().get(), half.rx().unwrap().lo()), (15_360_000, 15_360_000, two.rx().unwrap().lo()));
        assert!(matches!(two.with_rx_bandwidth(RxBandwidthHz::new(30_720_001).unwrap()), Err(ConfigError::Cross { rule: CrossRule::BandwidthAboveRate { .. }, .. })));
        let g = two.with_rx_gain(Ch::Ch1, RxGainIndex::new(34).unwrap()).unwrap();
        assert_eq!(g.rx().unwrap().chans(), &Chans::Both([RxGainIndex::new(35).unwrap(), RxGainIndex::new(34).unwrap()]));
        let lo = two.with_rx_lo(LoHz::new(433_000_000).unwrap()).unwrap();
        assert_eq!((lo.rx().unwrap().lo().get(), lo.rate()), (433_000_000, two.rate()));
        // what the configuration does not have is not created by an edit
        let one = RadioConfig::parse(MINIMAL).unwrap();
        assert_eq!(one.with_rx_gain(Ch::Ch1, RxGainIndex::new(1).unwrap()), Err(ConfigError::NotInConfig("rx.ch1".into())));
        let none = RadioConfig::parse("rate_hz = 1e6\n").unwrap();
        assert_eq!(none.with_rx_lo(LoHz::MIN), Err(ConfigError::NotInConfig("[rx]".into())));
        // muted: every tx channel at the most attenuation; receive_only: no tx
        let ex = RadioConfig::parse(EXAMPLE).unwrap();
        assert_eq!(ex.muted().tx().unwrap().chans(), &Chans::Both([TxAtten::MUTE; 2]));
        assert_eq!((ex.muted().rx(), ex.muted().rate()), (ex.rx(), ex.rate()));
        assert_eq!((ex.receive_only().tx(), ex.receive_only().rx()), (None, ex.rx()));
        assert_eq!(ex.port_mode(), PortMode::TwoRTwoT);
        let ch0 = ex.ch0_only();
        assert_eq!((ch0.chains(), ch0.port_mode()), (Chains { rx: Channels::CH0, tx: Channels::CH0 }, PortMode::OneROneT));
        assert_eq!(ch0.rx().unwrap().chans(), &Chans::One(RxGainIndex::new(60).unwrap()));
        assert_eq!(ch0.tx().unwrap().chans(), &Chans::One(TxAtten::from_gain_db(60.0).unwrap()));
        assert_eq!(RadioConfig::parse(&ch0.to_toml()), Ok(ch0.clone()), "an edit is a configuration a file can hold");
        assert_eq!(one.port_mode(), PortMode::OneROneT);
    }

    // -- the laws over generated configurations (proptest: a failure is
    // shrunk to the smallest configuration that shows it) ----------------------

    use proptest::prelude::*;

    /// A whole number of hertz in `lo..=hi`, its ends often.
    pub(crate) fn hz(lo: u64, hi: u64) -> impl Strategy<Value = u64> {
        prop_oneof![1 => Just(lo), 1 => Just(hi), 4 => lo..=hi]
    }

    /// An rx LO the rx quadrature calibration cannot apply is refused at
    /// parse, with the limit and the reason; the edge, 5.986 GHz, is
    /// accepted, and a tx LO keeps the synthesizer's whole range.
    #[test]
    fn an_rx_lo_above_what_the_calibration_allows_is_refused() {
        let cfg = |rx_lo: &str, tx_lo: &str| RadioConfig::parse(&format!(
            "rate_hz = 30.72e6\n[rx]\nlo_hz = {rx_lo}\nbandwidth_hz = 20e6\nch0 = {{ gain_db = 30 }}\n\
             [tx]\nlo_hz = {tx_lo}\nbandwidth_hz = 20e6\nch0 = {{ gain_db = 0 }}\n"));
        assert_eq!(ad9361::MAX_RX_LO, 5.986e9);
        assert!(cfg("5986000000", "6e9").is_ok());
        let e = cfg("5986000001", "1e9").unwrap_err();
        assert_eq!(e, ConfigError::Field { path: "rx.lo_hz".into(), value: 5_986_000_001.0,
                                           rule: FieldRule::RxLoCalibration { max: ad9361::MAX_RX_LO } });
        assert_eq!(e.to_string(), "rx.lo_hz = 5.986000001 GHz: above 5.986 GHz, the highest rx LO that can be applied: \
                                   the rx quadrature calibration (as UHD's) tunes the tx LO up to 14 MHz above the rx LO, \
                                   and the synthesizer stops at 6 GHz");
        // an edit is refused the same way
        let ok = cfg("5.9e9", "1e9").unwrap();
        assert!(matches!(ok.with_rx_lo(LoHz::new(6_000_000_000).unwrap()),
                         Err(ConfigError::Field { rule: FieldRule::RxLoCalibration { .. }, .. })));
    }


    pub(crate) const RX_LO_APPLIES: u64 = ad9361::MAX_RX_LO as u64;

    fn any_rx() -> impl Strategy<Value = Rx> {
        (hz(70_000_000, RX_LO_APPLIES), hz(800_000, 56_000_000), 0..=76u8, proptest::option::of(0..=76u8)).prop_map(|(lo, bw, g0, g1)| {
            let ch = |g: u8| RxChannel { gain_db: g as f64 };
            Rx { lo_hz: lo as f64, bandwidth_hz: bw as f64, ch0: Some(ch(g0)), ch1: g1.map(ch) }
        })
    }

    fn any_tx() -> impl Strategy<Value = Tx> {
        (hz(70_000_000, 6_000_000_000), hz(1_080_000, 40_000_000), 0..=359u16, proptest::option::of(0..=359u16)).prop_map(|(lo, bw, a0, a1)| {
            let ch = |a: u16| TxChannel { gain_db: TxAtten::new(a).unwrap().gain_db() };
            Tx { lo_hz: lo as f64, bandwidth_hz: bw as f64, ch0: Some(ch(a0)), ch1: a1.map(ch) }
        })
    }

    /// Any configuration the rules accept: a bandwidth wider than the rate
    /// is narrowed to it, the rest of what the rules refuse is skipped.
    pub(crate) fn any_config(tx: bool) -> impl Strategy<Value = RadioConfig> {
        let tx = if tx { proptest::option::of(any_tx()).boxed() } else { Just(None).boxed() };
        (hz(MIN_RATE as u64, 61_440_000), proptest::option::of(any_rx()), tx).prop_filter_map("the cross-field rules", |(rate, rx, tx)| {
            let mut raw = Config { rate_hz: rate as f64, reference: Reference::Internal, rx, tx };
            if let Some(d) = &mut raw.rx { d.bandwidth_hz = d.bandwidth_hz.min(raw.rate_hz) }
            if let Some(d) = &mut raw.tx { d.bandwidth_hz = d.bandwidth_hz.min(raw.rate_hz) }
            RadioConfig::try_from(raw).ok()
        })
    }

    /// Two configurations: independent, or the second an edit of the first
    /// (so that pairs often agree on most keys).
    fn any_pair() -> impl Strategy<Value = (RadioConfig, RadioConfig)> {
        let edited = (any_config(true), hz(70_000_000, RX_LO_APPLIES), 0..=76u8, any::<bool>()).prop_map(|(a, lo, g, ch1)| {
            let b = a.with_rx_lo(LoHz::new(lo).unwrap()).unwrap_or_else(|_| a.clone());
            let ch = if ch1 { Ch::Ch1 } else { Ch::Ch0 };
            let b = b.with_rx_gain(ch, RxGainIndex::new(g).unwrap()).unwrap_or(b);
            (a, b)
        });
        prop_oneof![(any_config(true), any_config(true)), edited, any_config(true).prop_map(|a| (a.clone(), a.receive_only()))]
    }

    fn written(c: &RadioConfig) -> RadioConfig {
        RadioConfig::parse(&c.to_toml()).unwrap()
    }

    /// Every configuration in examples/, by file name.
    fn shipped() -> Vec<(String, RadioConfig)> {
        let examples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
        let mut files = vec![examples.join("config.toml")];
        for dir in ["amateur", "cellular"] {
            files.extend(std::fs::read_dir(examples.join(dir)).unwrap().map(|e| e.unwrap().path()));
        }
        files.retain(|p| p.extension().is_some_and(|e| e == "toml"));
        files.sort();
        files.iter().map(|p| (p.display().to_string(), RadioConfig::parse(&std::fs::read_to_string(p).unwrap()).unwrap())).collect()
    }

    /// The radio `old` holds, after `plan`: what each change does, in order.
    fn after(old: Option<&RadioConfig>, plan: &[Change]) -> State {
        let mut s = old.map_or_else(State::default, State::of);
        for c in plan {
            s.apply(c);
        }
        s
    }

    /// Every value `want` sets is held by `got`.
    fn sets(want: &State, got: &State) -> Result<(), String> {
        fn same<T: PartialEq + std::fmt::Debug>(what: &str, want: &Option<T>, got: &Option<T>) -> Result<(), String> {
            if want.is_some() && want != got { Err(format!("{what}: want {want:?}, holds {got:?}")) } else { Ok(()) }
        }
        same("reference", &want.reference, &got.reference)?;
        same("rate", &want.rate, &got.rate)?;
        same("rx bandwidth", &want.rx_bandwidth, &got.rx_bandwidth)?;
        same("tx bandwidth", &want.tx_bandwidth, &got.tx_bandwidth)?;
        same("chains", &want.chains, &got.chains)?;
        for k in 0..2 {
            same("LO", &want.lo[k], &got.lo[k])?;
            same("rx gain", &want.rx_gain[k], &got.rx_gain[k])?;
            same("tx attenuation", &want.tx_atten[k], &got.tx_atten[k])?;
        }
        Ok(())
    }

    proptest! {
        #![proptest_config(crate::laws(512))]

        /// The plan is a function of the two values alone: the same for
        /// configurations written out and parsed again, and none from a
        /// configuration to itself.
        #[test]
        fn the_plan_depends_only_on_the_two_configurations((a, b) in any_pair()) {
            let plan = RadioConfig::changes(Some(&a), &b);
            prop_assert_eq!(&plan, &RadioConfig::changes(Some(&written(&a)), &written(&b)));
            prop_assert_eq!(RadioConfig::changes(None, &b), RadioConfig::changes(None, &written(&b)));
            prop_assert_eq!(RadioConfig::changes(Some(&b), &b), vec![]);
            prop_assert_eq!(RadioConfig::changes(Some(&a), &a), vec![]);
        }

        /// A configuration written out parses to itself, every key exact.
        #[test]
        fn a_written_configuration_is_the_same_configuration(c in any_config(true)) {
            prop_assert_eq!(RadioConfig::parse(&c.to_toml()), Ok(c));
        }

        /// The plan's changes, done in order from what `old` holds (or from
        /// nothing known), hold every value `new` sets.
        #[test]
        fn the_plan_reaches_what_the_new_configuration_sets((a, b) in any_pair()) {
            for old in [Some(&a), None] {
                let plan = RadioConfig::changes(old, &b);
                prop_assert_eq!(sets(&State::of(&b), &after(old, &plan)), Ok(()), "plan {:?}", plan);
            }
        }
    }

    /// The plan laws' edges: every pair of shipped configurations, and a
    /// change of the data port's mode and back (two rx channels, one, two).
    #[test]
    fn the_plan_laws_hold_for_every_shipped_pair_and_a_port_mode_dip() {
        let shipped = shipped();
        assert_eq!(shipped.len(), 13);
        for (an, a) in &shipped {
            assert_eq!(RadioConfig::changes(Some(a), a), [], "{an}");
            for (bn, b) in &shipped {
                let plan = RadioConfig::changes(Some(a), b);
                assert_eq!(plan, RadioConfig::changes(Some(&written(a)), &written(b)), "{an} -> {bn}");
                assert_eq!(sets(&State::of(b), &after(Some(a), &plan)), Ok(()), "{an} -> {bn}");
            }
        }
        let two = RadioConfig::parse("rate_hz = 30.72e6\n[rx]\nlo_hz = 915e6\nbandwidth_hz = 20e6\n\
                                      ch0 = { gain_db = 30 }\nch1 = { gain_db = 40 }\n").unwrap();
        let one = two.ch0_only();
        let mut held = Some(&two);
        for next in [&one, &two, &one] {
            let plan = RadioConfig::changes(held, next);
            assert!(plan.iter().any(|c| matches!(c, Change::Chains(_))), "{plan:?}");
            assert_eq!(sets(&State::of(next), &after(held, &plan)), Ok(()), "{plan:?}");
            held = Some(next);
        }
    }

    /// The round trip's edges: the highest rate with one channel and with
    /// two, a bandwidth equal to the rate, the highest LOs and the extreme
    /// gains.
    #[test]
    fn a_written_configuration_is_the_same_at_the_edges() {
        for text in [
            "rate_hz = 61440000\n[rx]\nlo_hz = 5986e6\nbandwidth_hz = 56e6\nch0 = { gain_db = 76 }\n",
            "rate_hz = 30720000\n[rx]\nlo_hz = 70e6\nbandwidth_hz = 30720000\nch0 = { gain_db = 0 }\nch1 = { gain_db = 76 }\n\
             [tx]\nlo_hz = 6e9\nbandwidth_hz = 30720000\nch0 = { gain_db = 0 }\nch1 = { gain_db = 89.75 }\n",
            "rate_hz = 1080000\n[tx]\nlo_hz = 2.45e9\nbandwidth_hz = 1080000\nch0 = { gain_db = 0.25 }\n",
        ] {
            let c = RadioConfig::parse(text).unwrap();
            assert_eq!(RadioConfig::parse(&c.to_toml()).as_ref(), Ok(&c), "{text}");
        }
        // one hertz over the two-channel limit is refused, not rounded
        assert!(RadioConfig::parse("rate_hz = 30720001\n[rx]\nlo_hz = 70e6\nbandwidth_hz = 1e6\n\
                                    ch0 = { gain_db = 0 }\nch1 = { gain_db = 0 }\n").is_err());
    }

}
