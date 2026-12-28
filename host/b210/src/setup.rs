// SPDX-License-Identifier: GPL-3.0-or-later

//! What a tool runs with besides its radio configuration: which board
//! ([`DeviceSelector`]), the transfer depth, the board's own measurements
//! ([`BoardProfile`]) and the FX3 firmware's path. Each value comes with
//! where it came from ([`Origin`]): the tool's flag, else the environment,
//! else the documented default. A tool's `--verbose` prints it ([`Setup`]'s
//! `Display`).

use std::ffi::OsString;
use std::fmt;
use std::path::PathBuf;
use std::str::FromStr;

use crate::ad9361::{self, DataPortDelays};
use crate::usb;

/// The environment variable that names the board ([`DeviceSelector`]).
pub const DEVICE_ENV: &str = "B210_DEVICE";
/// The environment variable of the transfer depth, in ms.
pub const DEPTH_ENV: &str = "B210_DEPTH_MS";
/// The environment variable of the board's profile ([`BoardProfile`]).
pub const PROFILE_ENV: &str = "B210_PROFILE";

/// Where a value of the setup came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Origin {
    /// The tool's flag of this name.
    Flag(&'static str),
    /// The environment variable of this name.
    Environment(&'static str),
    /// Neither given: the documented default.
    Default,
}

impl fmt::Display for Origin {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Origin::Flag(name) => write!(f, "{name}"),
            Origin::Environment(name) => write!(f, "{name}"),
            Origin::Default => write!(f, "default"),
        }
    }
}

/// A value and where it came from.
#[derive(Clone, Debug, PartialEq)]
pub struct Sourced<T> {
    pub value: T,
    pub origin: Origin,
}

// -- which board -------------------------------------------------------------

/// Which board to open. With none named, two boards on the bus are refused
/// rather than one of them taken.
///
/// Text: `serial=NUMBER` (the USB serial number) or `port=BUS-PORT.PORT..`
/// (the bus and the port chain, as Linux names the device in
/// /sys/bus/usb/devices: `port=3-1.2` is bus 3, port 1, then port 2).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum DeviceSelector {
    /// The one board there is.
    #[default]
    Only,
    /// The board with this USB serial number.
    Serial(String),
    /// The board on this bus, at this chain of ports.
    Port { bus: u8, ports: Vec<u8> },
}

impl DeviceSelector {
    /// Whether `c` is a board this selects.
    pub fn matches(&self, c: &Candidate) -> bool {
        match self {
            DeviceSelector::Only => true,
            DeviceSelector::Serial(s) => c.serial.as_deref() == Some(s.as_str()),
            DeviceSelector::Port { bus, ports } => c.bus == *bus && c.ports == *ports,
        }
    }

    /// The index in `found` of the one board this selects: none on the
    /// bus, none of those selected, or two selected is the error.
    pub fn pick(&self, found: &[Candidate]) -> usb::Result<usize> {
        let hits: Vec<usize> = (0..found.len()).filter(|&i| self.matches(&found[i])).collect();
        match hits[..] {
            [one] => Ok(one),
            [] if found.is_empty() => Err(usb::Error::NotFound),
            [] => Err(usb::Error::NotSelected { selector: self.clone(), found: found.to_vec() }),
            _ => Err(usb::Error::TwoBoards(hits.iter().map(|&i| found[i].clone()).collect())),
        }
    }
}

impl fmt::Display for DeviceSelector {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DeviceSelector::Only => write!(f, "the only board on the bus"),
            DeviceSelector::Serial(s) => write!(f, "serial={s}"),
            DeviceSelector::Port { bus, ports } => write!(f, "port={}", port_text(*bus, ports)),
        }
    }
}

impl FromStr for DeviceSelector {
    type Err = String;

    fn from_str(s: &str) -> Result<DeviceSelector, String> {
        let shape = "serial=NUMBER or port=BUS-PORT.PORT.. (as /sys/bus/usb/devices names it, e.g. port=3-1.2)";
        if let Some(serial) = s.strip_prefix("serial=") {
            if serial.is_empty() || serial.chars().any(char::is_whitespace) {
                return Err(format!("{s:?}: a serial number has no blanks and is not empty"));
            }
            return Ok(DeviceSelector::Serial(serial.to_string()));
        }
        let Some(port) = s.strip_prefix("port=") else { return Err(format!("{s:?}: not {shape}")) };
        let bad = || format!("{s:?}: not {shape}");
        let (bus, chain) = port.split_once('-').ok_or_else(bad)?;
        let number = |t: &str| if t.bytes().all(|b| b.is_ascii_digit()) { t.parse::<u8>().ok() } else { None };
        let bus = number(bus).ok_or_else(bad)?;
        let ports = chain.split('.').map(number).collect::<Option<Vec<u8>>>().ok_or_else(bad)?;
        Ok(DeviceSelector::Port { bus, ports })
    }
}

/// A board on the bus, as a selector sees it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Candidate {
    pub serial: Option<String>,
    pub bus: u8,
    pub ports: Vec<u8>,
}

impl fmt::Display for Candidate {
    /// The selectors that name it, to paste into `--device`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "port={}", port_text(self.bus, &self.ports))?;
        match &self.serial {
            Some(s) => write!(f, " (serial={s})"),
            None => write!(f, " (no serial number)"),
        }
    }
}

fn port_text(bus: u8, ports: &[u8]) -> String {
    let chain: Vec<String> = ports.iter().map(u8::to_string).collect();
    format!("{bus}-{}", chain.join("."))
}

// -- what one unit is ----------------------------------------------------------

/// What one unit is beyond what the chip family guarantees: its data port
/// delays, measured on it (`b210-radio scan` prints a profile line). The
/// default is the board these were measured on (`ad9361::RX_DELAYS`,
/// `ad9361::TX_DELAYS`).
///
/// Text: `rx_delays=0x09 tx_delays=0x0f`, each the register value
/// `clock << 4 | data` (0x.. or decimal), both given.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BoardProfile {
    pub rx: DataPortDelays,
    pub tx: DataPortDelays,
}

impl Default for BoardProfile {
    fn default() -> BoardProfile {
        BoardProfile { rx: ad9361::RX_DELAYS, tx: ad9361::TX_DELAYS }
    }
}

impl fmt::Display for BoardProfile {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "rx_delays={:#04x} tx_delays={:#04x}", self.rx.register(), self.tx.register())
    }
}

impl FromStr for BoardProfile {
    type Err = String;

    fn from_str(s: &str) -> Result<BoardProfile, String> {
        let (mut rx, mut tx) = (None, None);
        for item in s.split_whitespace() {
            let (key, value) = item.split_once('=').ok_or_else(|| format!("{item:?}: not key=value"))?;
            let slot = match key {
                "rx_delays" => &mut rx,
                "tx_delays" => &mut tx,
                _ => return Err(format!("{key:?}: not a key of a profile (rx_delays, tx_delays)")),
            };
            if slot.is_some() {
                return Err(format!("{key} given twice"));
            }
            let parsed = match value.strip_prefix("0x") {
                Some(hex) => u8::from_str_radix(hex, 16),
                None => value.parse::<u8>(),
            };
            let v = parsed.map_err(|_| format!("{key}={value}: not a register value from 0 to 0xff"))?;
            *slot = Some(DataPortDelays::of_register(v));
        }
        match (rx, tx) {
            (Some(rx), Some(tx)) => Ok(BoardProfile { rx, tx }),
            _ => Err(format!("{s:?}: a profile gives rx_delays and tx_delays")),
        }
    }
}

/// The rx delays in the middle of a scanned eye (`pass[clock][data]`: zero
/// errors at those delays): the longest run of passing data delays at one
/// clock delay, the first such clock delay, and the middle of the run,
/// rounded down (ADI AN-1441: the middle of the passing range). None: no
/// point passed.
pub fn middle_of_eye(pass: &[[bool; 16]; 16]) -> Option<DataPortDelays> {
    let mut best: Option<(u8, u8, u8)> = None; // (clock, first data, run)
    for (clock, row) in (0u8..).zip(pass) {
        let mut data = 0u8;
        while data < 16 {
            let run = (data..16).take_while(|&d| row[usize::from(d)]).count() as u8;
            if run > best.map_or(0, |b| b.2) {
                best = Some((clock, data, run));
            }
            data += run.max(1);
        }
    }
    best.and_then(|(clock, first, run)| DataPortDelays::new(clock, first + (run - 1) / 2))
}

// -- the setup -------------------------------------------------------------------

/// The values given on the tool's command line; None: not given.
#[derive(Clone, Debug, Default)]
pub struct Flags {
    pub device: Option<DeviceSelector>,
    pub depth_ms: Option<f64>,
    pub profile: Option<BoardProfile>,
    pub firmware: Option<PathBuf>,
}

/// What a tool runs with, each value with its origin.
#[derive(Clone, Debug, PartialEq)]
pub struct Setup {
    pub device: Sourced<DeviceSelector>,
    /// Buffering per data direction, ms (`usb::open` clamps it).
    pub depth_ms: Sourced<f64>,
    pub profile: Sourced<BoardProfile>,
    /// The FX3 firmware (Intel HEX); None: not given, which only `b210
    /// load` from the FX3 bootloader needs. No default: the path is the
    /// user's, never one compiled into the binary.
    pub firmware: Option<Sourced<PathBuf>>,
}

/// A value of the environment that does not parse.
#[derive(Debug, PartialEq, thiserror::Error)]
#[error("{origin}: {why}")]
pub struct SetupError {
    pub origin: Origin,
    pub why: String,
}

impl Setup {
    /// Each value from its flag, else from the environment (`var`: a
    /// variable's value; set but empty counts as not set), else its
    /// default.
    pub fn resolve(flags: Flags, var: impl Fn(&str) -> Option<OsString>) -> Result<Setup, SetupError> {
        let var = |name: &'static str| var(name).filter(|v| !v.is_empty());
        // a variable's value parsed, read only where its flag is not given
        fn env<T>(var: &dyn Fn(&'static str) -> Option<OsString>, name: &'static str,
                  parse: impl FnOnce(String) -> Result<T, String>) -> Option<Result<T, String>> {
            var(name).map(|v| v.into_string().map_err(|v| format!("{v:?}: not UTF-8")).and_then(parse))
        }
        fn pick<T>(flag: Option<T>, name: &'static str, env_name: &'static str, env: impl FnOnce() -> Option<Result<T, String>>,
                   default: T) -> Result<Sourced<T>, SetupError> {
            if let Some(value) = flag {
                return Ok(Sourced { value, origin: Origin::Flag(name) });
            }
            match env() {
                Some(Ok(value)) => Ok(Sourced { value, origin: Origin::Environment(env_name) }),
                Some(Err(why)) => Err(SetupError { origin: Origin::Environment(env_name), why }),
                None => Ok(Sourced { value: default, origin: Origin::Default }),
            }
        }
        let depth = |s: String| match s.parse::<f64>() {
            Ok(ms) if ms.is_finite() && ms > 0.0 => Ok(ms),
            _ => Err(format!("{s:?}: not a depth in ms (a number above 0)")),
        };
        Ok(Setup {
            device: pick(flags.device, "--device", DEVICE_ENV, || env(&var, DEVICE_ENV, |s| s.parse()), DeviceSelector::Only)?,
            depth_ms: pick(flags.depth_ms, "--depth-ms", DEPTH_ENV, || env(&var, DEPTH_ENV, depth), usb::DEPTH_MS_DEFAULT)?,
            profile: pick(flags.profile, "--profile", PROFILE_ENV, || env(&var, PROFILE_ENV, |s| s.parse()), BoardProfile::default())?,
            firmware: match (flags.firmware, var(usb::FIRMWARE_ENV)) {
                (Some(value), _) => Some(Sourced { value, origin: Origin::Flag("--firmware") }),
                (None, Some(v)) => Some(Sourced { value: PathBuf::from(v), origin: Origin::Environment(usb::FIRMWARE_ENV) }),
                (None, None) => None,
            },
        })
    }

    /// No flags: the environment of this process, else the defaults.
    pub fn from_env() -> Result<Setup, SetupError> {
        Setup::resolve(Flags::default(), |name| std::env::var_os(name))
    }
}

impl fmt::Display for Setup {
    /// The lines `--verbose` prints.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(f, "setup: device   {} ({})", self.device.value, self.device.origin)?;
        writeln!(f, "setup: depth    {} ms ({})", self.depth_ms.value, self.depth_ms.origin)?;
        writeln!(f, "setup: profile  {} ({})", self.profile.value, self.profile.origin)?;
        match &self.firmware {
            Some(fw) => write!(f, "setup: firmware {} ({})", fw.value.display(), fw.origin),
            None => write!(f, "setup: firmware not given (--firmware or {})", usb::FIRMWARE_ENV),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn candidate(serial: Option<&str>, bus: u8, ports: &[u8]) -> Candidate {
        Candidate { serial: serial.map(str::to_string), bus, ports: ports.to_vec() }
    }

    fn env<'a>(vars: &'a [(&str, &str)]) -> impl Fn(&str) -> Option<OsString> + 'a {
        move |name| vars.iter().find(|(k, _)| *k == name).map(|(_, v)| OsString::from(v))
    }

    #[test]
    fn one_board_is_taken_two_are_refused_unless_one_is_named() {
        let a = candidate(Some("30B56D6"), 3, &[1]);
        let b = candidate(Some("31A0B11"), 3, &[6]);
        assert_eq!(DeviceSelector::Only.pick(std::slice::from_ref(&a)).unwrap(), 0);
        assert!(matches!(DeviceSelector::Only.pick(&[]), Err(usb::Error::NotFound)));
        let two = [a.clone(), b.clone()];
        match DeviceSelector::Only.pick(&two) {
            Err(e @ usb::Error::TwoBoards(_)) => {
                let said = e.to_string();
                assert!(said.contains("port=3-1 (serial=30B56D6)") && said.contains("port=3-6 (serial=31A0B11)"), "{said}");
            }
            other => panic!("{other:?}"),
        }
        assert_eq!(DeviceSelector::Serial("31A0B11".into()).pick(&two).unwrap(), 1);
        assert_eq!(DeviceSelector::Port { bus: 3, ports: vec![1] }.pick(&two).unwrap(), 0);
        // named but not there: the boards that are, to choose from
        match (DeviceSelector::Port { bus: 3, ports: vec![1, 2] }).pick(&two) {
            Err(e @ usb::Error::NotSelected { .. }) => assert!(e.to_string().contains("port=3-6"), "{e}"),
            other => panic!("{other:?}"),
        }
        // one serial on two boards: refused, not the first
        let twins = [a.clone(), Candidate { bus: 4, ..a.clone() }];
        assert!(matches!(DeviceSelector::Serial("30B56D6".into()).pick(&twins), Err(usb::Error::TwoBoards(t)) if t.len() == 2));
        // a board without a serial is not selected by one
        assert!(DeviceSelector::Serial("x".into()).pick(&[candidate(None, 1, &[2])]).is_err());
    }

    #[test]
    fn a_selector_reads_as_linux_names_the_port() {
        assert_eq!("port=3-1.2".parse(), Ok(DeviceSelector::Port { bus: 3, ports: vec![1, 2] }));
        assert_eq!("serial=30B56D6".parse(), Ok(DeviceSelector::Serial("30B56D6".into())));
        for bad in ["", "3-1", "port=3", "port=3-", "port=-1", "port=3-1.", "port=3-1..2", "port=256-1", "port=+3-1",
                    "serial=", "serial=a b", "bus=3"] {
            assert!(bad.parse::<DeviceSelector>().is_err(), "{bad:?}");
        }
    }

    proptest! {
        #![proptest_config(crate::laws(512))]

        /// A selector's text reads back as the same selector.
        #[test]
        fn a_selector_reads_back_from_its_text(bus in any::<u8>(), ports in proptest::collection::vec(any::<u8>(), 1..7),
                                               serial in "[0-9A-Za-z_-]{1,16}") {
            for s in [DeviceSelector::Port { bus, ports: ports.clone() }, DeviceSelector::Serial(serial.clone())] {
                prop_assert_eq!(s.to_string().parse::<DeviceSelector>(), Ok(s));
            }
        }

        /// A profile's line reads back as the same profile.
        #[test]
        fn a_profile_reads_back_from_its_line(rx in any::<u8>(), tx in any::<u8>()) {
            let p = BoardProfile { rx: DataPortDelays::of_register(rx), tx: DataPortDelays::of_register(tx) };
            prop_assert_eq!(p.to_string().parse::<BoardProfile>(), Ok(p));
        }
    }

    #[test]
    fn a_profile_line_gives_both_delays_once() {
        assert_eq!(BoardProfile::default().to_string(), "rx_delays=0x09 tx_delays=0x0f");
        assert_eq!("tx_delays=15  rx_delays=0x0A".parse(), Ok(BoardProfile {
            rx: DataPortDelays::of_register(0x0A), tx: DataPortDelays::of_register(0x0F) }));
        for bad in ["", "rx_delays=0x09", "rx_delays=0x09 tx_delays=0x0f rx_delays=1", "rx_delays=0x100 tx_delays=0",
                    "rx_delays=-1 tx_delays=0", "rx_delays=0x09 tx_delays=0x0f clock=1", "rx_delays 0x09"] {
            assert!(bad.parse::<BoardProfile>().is_err(), "{bad:?}");
        }
    }

    /// The eye measured on the board the defaults come from: data 4 .. 15
    /// pass at clock 0, nothing at a later clock; its middle is the
    /// default, 0x09.
    #[test]
    fn the_middle_of_the_measured_eye_is_the_default() {
        let mut pass = [[false; 16]; 16];
        pass[0][4..16].fill(true);
        assert_eq!(middle_of_eye(&pass), Some(ad9361::RX_DELAYS));
    }

    /// The edges: nothing passes; one point; the longest run wins over an
    /// earlier shorter one, in the same row and in another; a tie keeps the
    /// first; a full row.
    #[test]
    fn the_middle_of_an_eye_at_its_edges() {
        let mut pass = [[false; 16]; 16];
        assert_eq!(middle_of_eye(&pass), None);
        pass[7][15] = true;
        assert_eq!(middle_of_eye(&pass), DataPortDelays::new(7, 15));
        pass[2][0..3].fill(true);
        pass[2][5..9].fill(true);
        assert_eq!(middle_of_eye(&pass), DataPortDelays::new(2, 6));
        pass[3][0..4].fill(true);
        assert_eq!(middle_of_eye(&pass), DataPortDelays::new(2, 6), "a tie keeps the first clock");
        pass[9] = [true; 16];
        assert_eq!(middle_of_eye(&pass), DataPortDelays::new(9, 7));
    }

    #[test]
    fn a_flag_wins_over_the_environment_which_wins_over_the_default() {
        let vars = [(DEVICE_ENV, "serial=E"), (DEPTH_ENV, "64"), (PROFILE_ENV, "rx_delays=0x0a tx_delays=0x0f"),
                    (usb::FIRMWARE_ENV, "/fw.hex")];
        let s = Setup::resolve(Flags::default(), env(&vars)).unwrap();
        assert_eq!(s.device, Sourced { value: DeviceSelector::Serial("E".into()), origin: Origin::Environment(DEVICE_ENV) });
        assert_eq!(s.depth_ms, Sourced { value: 64.0, origin: Origin::Environment(DEPTH_ENV) });
        assert_eq!(s.profile.value.rx, DataPortDelays::of_register(0x0A));
        assert_eq!(s.firmware, Some(Sourced { value: PathBuf::from("/fw.hex"), origin: Origin::Environment(usb::FIRMWARE_ENV) }));
        let flags = Flags { device: Some(DeviceSelector::Port { bus: 1, ports: vec![2] }), depth_ms: Some(8.0),
                            profile: Some(BoardProfile::default()), firmware: Some("/f.hex".into()) };
        let s = Setup::resolve(flags, env(&vars)).unwrap();
        assert_eq!((s.device.origin, s.depth_ms.origin, s.profile.origin), (Origin::Flag("--device"), Origin::Flag("--depth-ms"), Origin::Flag("--profile")));
        assert_eq!(s.depth_ms.value, 8.0);
        assert_eq!(s.firmware.unwrap().origin, Origin::Flag("--firmware"));
        // nothing given (an empty variable is not given): the defaults
        let s = Setup::resolve(Flags::default(), env(&[(DEVICE_ENV, "")])).unwrap();
        assert_eq!(s, Setup {
            device: Sourced { value: DeviceSelector::Only, origin: Origin::Default },
            depth_ms: Sourced { value: usb::DEPTH_MS_DEFAULT, origin: Origin::Default },
            profile: Sourced { value: BoardProfile::default(), origin: Origin::Default },
            firmware: None,
        });
        let said = s.to_string();
        assert!(said.contains("the only board on the bus (default)") && said.contains("firmware not given"), "{said}");
    }

    /// A variable that does not parse is refused, named; a flag given
    /// instead is not refused for it (the variable is not read).
    #[test]
    fn a_bad_variable_is_refused_by_name_unless_its_flag_is_given() {
        for (name, value) in [(DEVICE_ENV, "3-1"), (DEPTH_ENV, "0"), (DEPTH_ENV, "inf"), (PROFILE_ENV, "rx_delays=9")] {
            let e = Setup::resolve(Flags::default(), env(&[(name, value)])).unwrap_err();
            assert_eq!(e.origin, Origin::Environment(name));
            assert!(e.to_string().starts_with(name), "{e}");
        }
        let flags = Flags { depth_ms: Some(8.0), ..Flags::default() };
        assert!(Setup::resolve(flags, env(&[(DEPTH_ENV, "0")])).is_ok());
        let not_utf8 = |name: &str| (name == DEVICE_ENV).then(|| {
            use std::os::unix::ffi::OsStringExt;
            OsString::from_vec(vec![0xFF])
        });
        assert_eq!(Setup::resolve(Flags::default(), not_utf8).unwrap_err().origin, Origin::Environment(DEVICE_ENV));
    }
}
