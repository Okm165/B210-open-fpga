// SPDX-License-Identifier: GPL-3.0-or-later

//! b210 - board access and the streaming measurements: the FPGA image's
//! registers, the rx sources with every sample checked, and captures.
//!
//!   b210 load IMAGE.bin            load the FPGA, start the bus (from power-up:
//!                                  the FX3 firmware first, --firmware FILE.hex)
//!   b210 state | read ADDR | write ADDR VALUE
//!   b210 monitor                   live health: status, rate, counters, rings
//!   b210 rx-test [options]         stream the FPGA's pattern f(t)
//!   b210 loop-test [options]       one timed tx burst through the FPGA's
//!                                  loopback, rx running the whole time
//!   b210 capture [options]         one file per channel, then b210-plot
//!
//! Every streaming command checks every sample time that arrives: its
//! values against what that tick must carry, the times contiguous (a gap is
//! counted as lost and must carry OVERFLOW), sequence +1 per packet; and
//! compares the FPGA's event counters before and after.

use anyhow::{bail, Context, Result};
use b210::ad9361::Test;
use b210::board::{self, Board, Rx};
use b210::dsp::TestTone;
use b210::image::FpgaImage;
use b210::proto::{self, Format};
use b210::regs::{self, rx_source, Counters, RxSource};
use b210::sample::{self, StreamChannels};
use b210::stream::{self, Check, Shape};
use b210::setup::Setup;
use b210::usb::{self, Nusb, OnBus};
use clap::{Args, Parser, Subcommand};
use std::sync::atomic::Ordering::Relaxed;
use std::time::{Duration, Instant};

#[derive(Parser)]
#[command(version = b210::VERSION)]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
    #[command(flatten)]
    setup: SetupArgs,
}

#[path = "shared/setup.rs"]
mod shared_setup;
use shared_setup::SetupArgs;

#[derive(Subcommand)]
enum Cmd {
    /// Load an FPGA image and start the bus; from the FX3 bootloader (after
    /// power-up), load Ettus's stock FX3 firmware first
    Load {
        image: std::path::PathBuf,
        /// stock FX3 firmware (Intel HEX), checked against the SHA-256 that
        /// scripts/env.sh pins; needed only from the bootloader
        /// (`scripts/toolchain.sh firmware` fetches it to scripts/env.sh's
        /// B210_FIRMWARE) [else B210_FIRMWARE]
        #[arg(long)]
        firmware: Option<std::path::PathBuf>,
    },
    /// The FX3 firmware's state (1 ready for an image, 2 configuring, 4 running)
    State,
    /// Read a register (hex 0x.. or decimal; 16-bit address, PROTOCOL.md 6)
    Read {
        #[arg(value_parser = number::<u16>)]
        addr: u16,
    },
    /// Write a register (16-bit address, 32-bit value)
    Write {
        #[arg(value_parser = number::<u16>)]
        addr: u16,
        #[arg(value_parser = number::<u32>)]
        value: u32,
    },
    /// Stream the pattern f(t); every sample and timestamp checked
    RxTest(StreamArgs),
    /// One timed tx burst through the FPGA loopback, back on rx at its tick
    LoopTest(StreamArgs),
    /// Live health: status, event counters, USB events, once per interval
    Monitor {
        /// ms between readings
        #[arg(long, default_value_t = 500)]
        interval_ms: u64,
    },
    /// Stream the rx source into one file per channel, every sample checked
    Capture {
        #[command(flatten)]
        stream: StreamArgs,
        #[command(flatten)]
        capture: CaptureArgs,
    },
}

/// `--source`: the three rx sources of a capture by the register's own
/// names (`regs::RxSource`'s text, which the SigMF metadata's b210:source
/// records), so the flag cannot drift from the register. `loopback` is the
/// FPGA's tx path returned on rx - it is not the AD9361's `test tone` (its
/// BIST tone, at the chip's data port) and not its `loopback` (the chip's
/// own test mode).
fn source_arg() -> impl clap::builder::TypedValueParser<Value = RxSource> {
    use clap::builder::TypedValueParser;
    clap::builder::PossibleValuesParser::new(["radio", "loopback", "pattern"])
        .map(|s| s.parse::<RxSource>().expect("a listed source"))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The metadata's b210:source is what `b210-plot` shows and what a reader
    /// will type back into --source: one name, and the parser accepts it.
    #[test]
    fn the_source_names_are_the_flag_values() {
        use clap::builder::TypedValueParser;
        let cmd = clap::Command::new("t");
        for s in RxSource::ALL {
            let parsed = source_arg().parse_ref(&cmd, None, std::ffi::OsStr::new(&s.to_string())).unwrap();
            assert_eq!(parsed, s, "{s}");
        }
        // negative control: the old name is not silently accepted
        assert!(source_arg().parse_ref(&cmd, None, std::ffi::OsStr::new("tone")).is_err());
    }

    /// A capture keeps exactly n sample times however its packets fall:
    /// the packet that crosses the end is cut, later ones give nothing. A
    /// wall-clock stop kept 16 368 of the 6 144 000 that 0.1 s at 61.44 MS/s
    /// asked for: the stream's start-up ate the whole interval.
    #[test]
    fn a_capture_keeps_n_sample_times_from_its_first_packet() {
        let (first, n, per) = (1_000_003u64, 6_144_000u64, 5456usize);
        let (lo, hi) = first_n(first, n);
        let total: usize = (0..2000u64).map(|p| stream::within(first + p * per as u64, per, lo, hi).len()).sum();
        assert_eq!(total as u64, n);
        // negative control: an unbounded window keeps every packet
        let all: usize = (0..2000u64).map(|p| stream::within(first + p * per as u64, per, 0, u64::MAX).len()).sum();
        assert_eq!(all, 2000 * per);
    }

    /// The FX3 firmware's path is the user's (`--firmware`, else
    /// `B210_FIRMWARE`, as scripts/env.sh sets it), never a path compiled
    /// into the binary: no default.
    #[test]
    fn the_firmware_path_comes_from_the_flag_or_the_environment() {
        use clap::CommandFactory;
        let cli = Cli::command();
        let load = cli.find_subcommand("load").unwrap();
        let fw = load.get_arguments().find(|a| a.get_id() == "firmware").unwrap();
        assert!(fw.get_default_values().is_empty(), "a default: {:?}", fw.get_default_values());
        assert!(!fw.is_required_set(), "only a bootloader needs it: a running FX3 does not");
        // the environment is the setup's to read, so that --verbose says
        // which one gave the path
        assert!(fw.get_env().is_none());
        let env = |name: &str| (name == usb::FIRMWARE_ENV).then(|| std::ffi::OsString::from("/env/fw.hex"));
        let cli = Cli::try_parse_from(["b210", "load", "x.bin"]).unwrap();
        let Cmd::Load { firmware, .. } = cli.cmd else { panic!("load") };
        let s = b210::setup::Setup::resolve(b210::setup::Flags { firmware, ..Default::default() }, env).unwrap();
        assert_eq!(s.firmware.map(|f| (f.value, f.origin)),
                   Some(("/env/fw.hex".into(), b210::setup::Origin::Environment(usb::FIRMWARE_ENV))));
    }

    /// The setup flags are every command's, before or after it, and the
    /// depth's help names the default that applies.
    #[test]
    fn the_setup_flags_are_every_commands() {
        use clap::CommandFactory;
        Cli::command().debug_assert();
        for argv in [&["b210", "--device", "port=3-1.2", "rx-test", "--depth-ms", "8"][..],
                     &["b210", "rx-test", "--device", "port=3-1.2", "--depth-ms", "8", "-v"]] {
            let cli = Cli::try_parse_from(argv).unwrap();
            assert_eq!(cli.setup.device, Some(b210::setup::DeviceSelector::Port { bus: 3, ports: vec![1, 2] }));
            assert_eq!(cli.setup.depth_ms, Some(8.0));
        }
        assert!(Cli::try_parse_from(["b210", "state", "--device", "3-1"]).is_err(), "a selector without its key");
        let help = Cli::command().render_long_help().to_string();
        assert!(help.contains(&format!("else {}]", usb::DEPTH_MS_DEFAULT)), "{help}");
    }

    /// No --channels: the port's; two asked of a 1R1T port: refused
    /// before the run (its header) starts.
    #[test]
    fn the_channels_follow_the_port_and_two_of_a_one_channel_port_are_refused() {
        let args = |channels| StreamArgs { seconds: 1.0, format: Format::Sc12, channels };
        use StreamChannels::{Both, Ch0};
        assert_eq!(shape(&args(None), Ch0).unwrap().count(), 1);
        assert_eq!(shape(&args(None), Both).unwrap().count(), 2);
        assert_eq!(shape(&args(Some(Ch0)), Both).unwrap().count(), 1);
        let e = shape(&args(Some(Both)), Ch0).unwrap_err();
        assert!(e.to_string().contains("the data port carries one channel"), "{e}");
    }

    /// The FX3's ROM bootloader (after a power-up) is a state, the one
    /// before `b210 load`, not an error; only an absent board is.
    #[test]
    fn the_bootloader_is_a_state() {
        let line = state(OnBus::Bootloader(usb::Bootloader::for_tests()), || panic!("no firmware to ask")).unwrap();
        assert!(line.contains("bootloader") && line.contains("b210 load"), "{line}");
        assert!(state(OnBus::Running, || Ok(4)).unwrap().starts_with('4'));
        assert!(state(OnBus::Absent, || panic!("no board")).is_err());
    }

    /// `b210 read 0xffff` printed 00000000: the image reads 0 at an
    /// address it does not decode, so a typo looked like a value. Only the
    /// map's addresses are taken, and a write only to a writable one.
    #[test]
    fn only_mapped_registers_are_read_or_written() {
        let e = register_arg(0xFFFF, false).unwrap_err().to_string();
        assert!(e.contains("0xffff") && e.contains("PROTOCOL.md"), "{e}");
        assert!(register_arg(0x006, false).is_err(), "a gap in the map");
        assert!(register_arg(0x086 + 0x10, false).is_err());
        for a in [0x000, 0x003, 0x030, 0x080, 0x085, 0x08B, 0x0F0] {
            assert_eq!(register_arg(a, false).unwrap().addr(), a);
        }
        assert_eq!(register_arg(0x003, true).unwrap(), regs::SCRATCH);
        let e = register_arg(0x000, true).unwrap_err().to_string();
        assert!(e.contains("id") && e.contains("read-only"), "{e}");
    }

    /// --seconds 0 made an empty recording and analysed it,
    /// -1 got clap's usage text with no word on what is wrong, and the
    /// option had no help line.
    #[test]
    fn seconds_are_a_positive_length_said_in_the_help() {
        use clap::CommandFactory;
        for cmd in ["rx-test", "loop-test", "capture"] {
            for bad in ["0", "-1", "nan", "inf"] {
                let e = match Cli::try_parse_from(["b210", cmd, "--seconds", bad]) {
                    Ok(_) => panic!("{cmd} --seconds {bad} taken"),
                    Err(e) => e.to_string(),
                };
                assert!(e.contains("greater than 0"), "{cmd} --seconds {bad}: {e}");
            }
            assert!(Cli::try_parse_from(["b210", cmd, "--seconds", "0.5"]).is_ok());
            let c = Cli::command();
            let help = c.find_subcommand(cmd).unwrap().get_arguments().find(|a| a.get_id() == "seconds")
                .and_then(|a| a.get_help()).map(|h| h.to_string());
            assert!(help.is_some_and(|h| h.contains("seconds")), "{cmd}: no help for --seconds");
        }
    }

    /// --out /nonexistent/dir/x.raw printed the run header, then
    /// "No such file or directory" without the path. The files are tried
    /// before the board, and the error names the path.
    #[test]
    fn the_output_is_checked_before_the_board_and_named() {
        let e = writable(std::path::Path::new("/nonexistent/dir/x.raw")).unwrap_err().to_string();
        assert!(e.contains("/nonexistent/dir/x_ch0.raw"), "{e}");
        let dir = std::env::temp_dir().join(format!("b210-out-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        writable(&dir.join("x.raw")).unwrap();
        assert!(!dir.join("x_ch0.raw").exists(), "the probe leaves nothing behind");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// rx-test stopped by Ctrl-C ended "rx-test PASSED": a shorter
    /// run than asked is no pass. It says it was interrupted, after how
    /// long of how long, and whether what ran was clean; it fails.
    #[test]
    fn an_interrupted_test_says_so_and_does_not_pass() {
        let e = verdict("rx-test", true, true, 1.25, 10.0, "every sample time checked").unwrap_err().to_string();
        assert!(e.contains("INTERRUPTED") && e.contains("1.25 s of 10 s") && e.contains("clean"), "{e}");
        let e = verdict("rx-test", false, true, 1.25, 10.0, "x").unwrap_err().to_string();
        assert!(e.contains("FAILED") && e.contains("interrupted"), "{e}");
        assert_eq!(verdict("rx-test", true, false, 10.0, 10.0, "every sample time checked").unwrap(),
                   "rx-test PASSED: every sample time checked");
        assert!(verdict("loop-test", false, false, 10.0, 10.0, "x").unwrap_err().to_string().contains("loop-test FAILED"));
    }

    /// `just load` with no image built said "build/fpga/b210.bin: No
    /// such file or directory": the file, not the next step.
    #[test]
    fn a_missing_image_says_what_makes_one() {
        let e = format!("{:#}", anyhow::Error::from(FpgaImage::open(std::path::Path::new("build/fpga/b210.bin")).unwrap_err()));
        assert!(e.contains("build/fpga/b210.bin") && e.contains("just build") && e.contains("just load PATH"), "{e}");
    }

    /// Every option says what it is.
    #[test]
    fn every_option_has_a_help_line() {
        use clap::CommandFactory;
        let c = Cli::command();
        let mut missing = Vec::new();
        for sub in c.get_subcommands() {
            for a in sub.get_arguments().filter(|a| !a.is_positional() && a.get_id() != "help") {
                if a.get_help().is_none() {
                    missing.push(format!("{} --{}", sub.get_name(), a.get_id()));
                }
            }
        }
        assert!(missing.is_empty(), "no help: {missing:?}");
    }

    #[test]
    fn a_register_address_is_16_bits_or_refused() {
        assert_eq!(super::number::<u16>("0x030").unwrap(), 0x030);
        assert_eq!(super::number::<u16>("65535").unwrap(), 0xFFFF);
        assert!(super::number::<u16>("0x10030").is_err(), "would land on 0x030");
        assert!(super::number::<u16>("65536").is_err());
        assert_eq!(super::number::<u32>("0xFFFFFFFF").unwrap(), u32::MAX);
        assert!(super::number::<u32>("0x100000000").is_err());
    }

}

#[derive(Args)]
struct CaptureArgs {
    /// file name prefix: PREFIX_ch0.raw, PREFIX_ch1.raw (+ SigMF metadata, PREFIX_chN.sigmf-meta)
    #[arg(long, default_value = "capture.raw")]
    out: std::path::PathBuf,
    /// where the sample times come from: radio (the AD9361, values not
    /// checked), loopback (the FPGA's tx path fed a host tone and returned on
    /// rx, every value checked) or pattern (the FPGA's f(t), every value
    /// checked)
    #[arg(long, default_value_t = RxSource::Radio, value_parser = source_arg())]
    source: RxSource,
    /// radio only: check every word's bit 0 (data line 0) against the
    /// AD9361's BIST pseudo-random sequence (`b210-radio test CONFIG prbs`
    /// first) instead of keeping the sample times unchecked; lines 1..11
    /// are measured and reported, not judged
    #[arg(long)]
    prbs: bool,
    /// tone frequency, Hz (channel 0 at +f, channel 1 at -f)
    #[arg(long, default_value_t = 1.234_567e6, allow_hyphen_values = true)]
    tone_hz: f64,
    /// tone level, dBFS (0 = full scale)
    #[arg(long, default_value_t = -1.0, allow_hyphen_values = true)]
    tone_dbfs: f64,
}

#[derive(Args)]
struct StreamArgs {
    /// seconds to stream, counted in sample times (a capture's length);
    /// greater than 0
    #[arg(long, default_value_t = 10.0, allow_hyphen_values = true, value_parser = stream::seconds)]
    seconds: f64,
    /// sample format on the bus: sc12 (12-bit codes packed, 3 bytes per
    /// I/Q pair) or sc16 (each code in 16 bits, 4 bytes)
    #[arg(long, default_value_t = Format::Sc12, value_parser = format_arg())]
    format: Format,
    /// 1 or 2 (one channel is channel 0) [default: what the data port
    /// carries, as the last configuration applied set it: 2 in 2R2T, 1 in
    /// 1R1T]
    #[arg(long, value_parser = channel_count)]
    channels: Option<StreamChannels>,
}

/// Seconds from reading the time to a burst's first tick: the tx thread has
/// started and the first transfers are queued well before it.
const LEAD: f64 = 0.3;
/// Seconds rx keeps streaming past a burst's end, so that the zeros after it
/// are checked too.
const TAIL: f64 = 0.02;

/// `--channels`: a count, 1 or 2.
fn channel_count(s: &str) -> std::result::Result<StreamChannels, String> {
    match s {
        "1" => Ok(StreamChannels::Ch0),
        "2" => Ok(StreamChannels::Both),
        _ => Err("1 or 2".into()),
    }
}

/// A stream's shape: the channels asked for, else the data port's
/// (`port`, `Rx::port_channels`); two from a port that carries one are
/// refused before anything runs.
fn shape(a: &StreamArgs, port: StreamChannels) -> Result<Shape> {
    let channels = a.channels.unwrap_or(port);
    if channels.count() > port.count() {
        bail!("--channels {}: the data port carries one channel (1R1T: the configuration applied last has one \
               channel a direction); --channels 1, or apply a two-channel configuration", channels.count());
    }
    Ok(Shape::new(a.format, channels))
}

fn mbytes(s: Shape, rate: f64) -> f64 {
    rate * s.bytes_per_time() as f64 / 1e6
}

/// A hex (0x..) or decimal number that fits T: a register address wider
/// than 16 bits is refused, not truncated onto another register.
fn number<T: TryFrom<u64>>(s: &str) -> Result<T> {
    let n = match s.strip_prefix("0x") {
        Some(h) => u64::from_str_radix(h, 16)?,
        None => s.parse()?,
    };
    T::try_from(n).map_err(|_| anyhow::anyhow!("{s} does not fit {} bits", 8 * std::mem::size_of::<T>()))
}

/// The files a capture to `out` writes (each channel's and its metadata;
/// two channels, the most a stream has) can be written: each is opened for
/// writing as it is (an existing one) or created and removed again, so a
/// bad path is named before the board is touched and nothing is left.
fn writable(out: &std::path::Path) -> Result<()> {
    use b210::capture;
    for ch in 0..2 {
        let data = capture::channel_path(out, ch);
        for path in [data.clone(), capture::meta_path(&data)] {
            let tried = if path.exists() {
                std::fs::OpenOptions::new().append(true).open(&path).map(drop)
            } else {
                std::fs::OpenOptions::new().write(true).create_new(true).open(&path)
                    .and_then(|f| { drop(f); std::fs::remove_file(&path) })
            };
            tried.with_context(|| format!("--out {}: cannot write {}", out.display(), path.display()))?;
        }
    }
    Ok(())
}

/// `b210 state`'s line, by what is on the bus: the FX3's ROM bootloader
/// (after a power-up, before `b210 load`) is a state, not an error; with the
/// firmware running, `fx3` reads its state (the number first, as before).
fn state(on_bus: OnBus, fx3: impl FnOnce() -> Result<u8>) -> Result<String> {
    Ok(match on_bus {
        OnBus::Absent => bail!(
            "no B210 on USB: neither the firmware ({:04x}:{:04x}) nor the FX3 bootloader ({:04x}:{:04x})",
            usb::VID, usb::PID, usb::BOOT_VID, usb::BOOT_PID
        ),
        OnBus::Bootloader(_) => format!("bootloader: the FX3's ROM ({:04x}:{:04x}), no firmware yet; `b210 load IMAGE` \
                                      loads the firmware, then the image", usb::BOOT_VID, usb::BOOT_PID),
        OnBus::Running => match fx3()? {
            n @ 1 => format!("{n}: firmware running, ready for an FPGA image (`b210 load IMAGE`)"),
            n @ 2 => format!("{n}: firmware running, an FPGA image being configured"),
            n @ 4 => format!("{n}: firmware running, the FPGA configured"),
            n => format!("{n}: firmware running, a state this host does not know (1 ready, 2 configuring, 4 running)"),
        },
    })
}

/// `--format`: the wire formats by name (`proto::Format`'s text), each
/// listed in the help.
fn format_arg() -> impl clap::builder::TypedValueParser<Value = Format> {
    use clap::builder::TypedValueParser;
    const NAMES: [&str; 2] = ["sc16", "sc12"];
    debug_assert_eq!(Format::ALL.map(|f| f.to_string()), NAMES);
    clap::builder::PossibleValuesParser::new(NAMES).map(|s| s.parse::<Format>().expect("a listed format"))
}

/// The address `b210 read` (`write`: false) or `b210 write` takes: one in
/// the register map (`regs::MAP`), writable for a write. The image reads 0
/// at an address it does not decode, which would pass for a value.
fn register_arg(addr: u16, write: bool) -> Result<regs::FpgaReg> {
    match regs::register(addr) {
        None => bail!("no register at {addr:#06x}: the map (docs/PROTOCOL.md section 6) has {}",
                      regs::MAP.iter().map(|(a, n, _)| format!("{a:#05x} {n}")).collect::<Vec<_>>().join(", ")),
        Some((_, name, regs::Access::Read)) if write => bail!("{name} ({addr:#05x}) is read-only: a write does nothing"),
        Some((reg, _, _)) => Ok(reg),
    }
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    // `load` starts from whatever the FX3 runs, possibly its bootloader, so
    // it opens the board itself once the firmware is up.
    let firmware = match &cli.cmd {
        Cmd::Load { firmware, .. } => firmware.clone(),
        _ => None,
    };
    let setup = cli.setup.setup(firmware)?;
    if let Cmd::Load { image, .. } = &cli.cmd {
        return load(image, &setup);
    }
    // `state` too: from the bootloader there is no firmware to open
    if let Cmd::State = cli.cmd {
        println!("{}", state(usb::on_bus()?, || Ok(Board::open_unidentified(&setup)?.raw().fx3_state()?))?);
        return Ok(());
    }
    // the files a capture writes, before the board: a path that cannot be
    // written must not cost a run
    if let Cmd::Capture { capture: c, .. } = &cli.cmd {
        writable(&c.out)?;
    }
    // raw register access works on any image, on a board not identified;
    // everything else needs an image of this host's protocol
    if let Cmd::Read { addr } | Cmd::Write { addr, .. } = cli.cmd {
        let mut board = Board::open_unidentified(&setup)?;
        for w in board.warnings() {
            eprintln!("b210: warning: {w}");
        }
        match cli.cmd {
            Cmd::Write { value, .. } => board.raw().write(register_arg(addr, true)?, value)?,
            _ => println!("{:08x}", board.raw().read(register_arg(addr, false)?)?),
        }
        return Ok(());
    }
    let mut board = Board::open(&setup)?;
    for w in board.warnings() {
        eprintln!("b210: warning: {w}");
    }
    if matches!(cli.cmd, Cmd::RxTest(_) | Cmd::LoopTest(_) | Cmd::Capture { .. }) {
        // (realtime priority: the stream layer's, around each loop)
        // Ctrl-C ends the stream as its time does: STOP, the files closed
        stream::sigint();
    }
    match cli.cmd {
        Cmd::Load { .. } => unreachable!("handled above"),
        Cmd::State => unreachable!("handled above"),
        Cmd::Read { .. } | Cmd::Write { .. } => unreachable!("handled above"),
        Cmd::RxTest(a) => rx_test(&mut board, &a)?,
        Cmd::LoopTest(a) => loop_test(&mut board, &a)?,
        Cmd::Monitor { interval_ms } => monitor(&mut board, interval_ms)?,
        Cmd::Capture { stream, capture: c } => capture(&mut board, &stream, &c)?,
    }
    Ok(())
}

/// `b210 load`: from the FX3 bootloader or a running firmware to a running
/// FPGA image, each step printed with its duration.
fn load(image: &std::path::Path, setup: &Setup) -> Result<()> {
    // Read the image and check it against its record first: a wrong path,
    // or an image its record does not describe, fails before the board is
    // touched.
    let image = FpgaImage::open(image)?;
    match image.record() {
        Some(r) => println!("FPGA image: {}, SHA-256 as its record {} says; built as {}", image.path().display(),
                            r.path.display(), r.identity),
        None => println!("FPGA image: {}, no record beside it: loaded unchecked", image.path().display()),
    }
    match usb::on_bus()? {
        OnBus::Running => println!("FX3 firmware: already running ({:04x}:{:04x})", usb::VID, usb::PID),
        OnBus::Bootloader(boot) => {
            let Some(firmware) = setup.firmware.as_ref().map(|f| f.value.as_path()) else {
                bail!("the FX3 runs its ROM bootloader and needs its firmware: --firmware FILE or {}=FILE \
                       (`scripts/toolchain.sh firmware` fetches it; `just load` passes scripts/env.sh's path)",
                      usb::FIRMWARE_ENV);
            };
            let t = Instant::now();
            let fw = usb::read_firmware(firmware)?;
            println!("FX3 firmware: {} verified (SHA-256 {}), {} bytes in {} writes, entry {:#010x} ({:.3} s)",
                     firmware.display(), usb::FIRMWARE_SHA256, fw.bytes(), fw.chunks.len(), fw.entry,
                     t.elapsed().as_secs_f64());
            let t = Instant::now();
            boot.download_firmware(&fw)?;
            println!("FX3 firmware: written to the bootloader and started ({:.2} s)", t.elapsed().as_secs_f64());
            let t = Instant::now();
            usb::wait_firmware(usb::FIRMWARE_BOOT_WAIT)?;
            println!("FX3 firmware: running as {:04x}:{:04x} ({:.2} s)", usb::VID, usb::PID, t.elapsed().as_secs_f64());
        }
        OnBus::Absent => bail!(
            "no B210 on USB: neither the firmware ({:04x}:{:04x}) nor the FX3 bootloader ({:04x}:{:04x})",
            usb::VID, usb::PID, usb::BOOT_VID, usb::BOOT_PID
        ),
    }
    // the FPGA may hold no image, or one of another protocol: not identified
    let board = Board::open_unidentified(setup)?;
    for w in board.warnings() {
        eprintln!("b210: warning: {w}");
    }
    let start = Instant::now();
    // identified once loaded: refused if not this project's or protocol
    let i = board.load(&image).map_err(|(e, _)| e)?.image();
    println!("loaded {} ({} bytes) in {:.1} s; {i}{}", image.path().display(), image.bytes().len(),
             start.elapsed().as_secs_f64(), if image.record().is_some() { ", as its record says" } else { "" });
    Ok(())
}

// -- printing ---------------------------------------------------------------------------------

/// Every counter rose by exactly what `want` says (BURST_ACK and the rest).
fn check_counters(before: &Counters, after: &Counters, want: Counters) -> bool {
    let mut ok = true;
    for ((name, d), (_, w)) in after.since(*before).named().zip(want.named()) {
        if d != w {
            println!("  FPGA {name}: +{d}, expected +{w}");
            ok = false;
        }
    }
    ok
}

/// Every counter's increase, pass or fail. No ring-fill register exists in
/// docs/PROTOCOL.md section 6, so there is none to report.
fn report_counters(before: &Counters, after: &Counters) {
    let rises: Vec<String> = after.since(*before).named().map(|(name, d)| format!("{name} +{d}")).collect();
    println!("counters: {}", rises.join(" "));
}

/// Events met on the result endpoint, for information only: every count is
/// also in the registers printed above and accumulating there is lossless.
fn report_events(rx: &mut Rx<'_, Nusb>) {
    let n = rx.drain_events().len();
    if n > 0 {
        println!("usb events: {n} records (informational; the registers above are authoritative)");
    }
}

fn report_mismatches(c: &Check) {
    for m in &c.mismatches {
        println!("time {} value {}: {}, expected {}", m.time, m.value, m.got, m.want);
    }
}

/// Say so when Ctrl-C ended the stream before its time.
/// A test's verdict line, or its failure. A run stopped before the length
/// asked (Ctrl-C) is no pass, clean or not: it says so, and how long it
/// ran of how long.
fn verdict(test: &str, ok: bool, interrupted: bool, ran_s: f64, asked_s: f64, passed: &str) -> Result<String> {
    let ran = format!("after {ran_s:.2} s of {}", b210::units::quantity(asked_s, "s"));
    match (ok, interrupted) {
        (true, false) => Ok(format!("{test} PASSED: {passed}")),
        (false, false) => bail!("{test} FAILED"),
        (true, true) => bail!("{test} INTERRUPTED (Ctrl-C) {ran}: what ran was clean, but a shorter run than asked \
                               is no pass"),
        (false, true) => bail!("{test} FAILED (interrupted, Ctrl-C, {ran})"),
    }
}

fn report_interrupted() {
    if stream::sigint().load(Relaxed) {
        println!("interrupted (Ctrl-C): the stream was stopped early, everything up to its end checked");
    }
}

/// A refused realtime priority, said on stderr beside a summary.
fn report_not_realtime(c: &Check) {
    if let Some(w) = &c.not_realtime {
        eprintln!("b210: warning: {w}");
    }
}

fn report_rx(c: &Check, seconds: f64, rate: f64) {
    report_not_realtime(c);
    report_mismatches(c);
    println!("rx: {} packets, {} sample times in {seconds:.2} s = {:.3} MS/s", c.packets, c.sample_times,
             c.sample_times as f64 / seconds / 1e6);
    println!("rx: lost {} sample times ({} packets flagged OVERFLOW); bad values {}, bad headers {}, bad transfers {}",
             c.lost, c.overflow_flags, c.bad_values, c.bad_headers, c.bad_transfers);
    if let Some(t) = c.loss_timing(rate) { println!("rx: {t}"); }
}

// -- the tests ----------------------------------------------------------------------------------

fn rx_test(board: &mut Board, a: &StreamArgs) -> Result<()> {
    let mut rx = board.rx();
    let s = shape(a, rx.port_channels()?)?;
    let rate = board::sample_rate(&mut rx)?;
    s.check_bus(rate)?;
    println!("rx-test {} x{}: {:.3} MS/s, {:.1} MB/s", a.format, s.count(), rate / 1e6, mbytes(s, rate));
    let pattern = |t: u64| std::array::from_fn(|k| rx_source::pattern(t, k));
    let begin = Instant::now();
    let mut check = Check::default();
    let run = rx.stream(s, RxSource::Pattern)?.stop_on(stream::sigint());
    let before = run.before();
    let seconds = run.run(&mut check, &pattern, |_, _| Ok(begin.elapsed().as_secs_f64() >= a.seconds))?;
    report_interrupted();
    report_rx(&check, seconds, rate);
    let after = board::counters(&mut rx)?;
    let counters_ok = check_counters(&before, &after, Counters::default());
    report_counters(&before, &after);
    report_events(&mut rx);
    println!("{}", verdict("rx-test", counters_ok & check.clean(), stream::sigint().load(Relaxed), seconds, a.seconds,
                           "every sample time checked, none lost")?);
    Ok(())
}

/// The value k (I0 Q0 I1 Q1) of burst sample i: 12 bits of a 64-bit hash,
/// never 0, so a sample missing from the burst cannot pass as idle.
fn burst_value(i: u64, k: usize) -> i16 {
    let x = i.wrapping_add(1).wrapping_mul(0x9E37_79B9_7F4A_7C15) >> (12 * k + 8);
    proto::sext12((x as u16 & 0xFFF).max(1))
}

/// One BURST_ACK, nothing else.
const BURST_COUNTERS: Counters = Counters { burst_ack: 1, overflow: 0, underflow: 0, late: 0, seq_error: 0, bad_packet: 0, rx_cdc_lost: 0 };

fn loop_test(board: &mut Board, a: &StreamArgs) -> Result<()> {
    let (mut rx, mut tx) = board.split_unowned();
    let s = shape(a, rx.port_channels()?)?;
    let rate = board::sample_rate(&mut rx)?;
    s.check_bus_full_duplex(rate)?;
    println!("loop-test {} x{}: {:.3} MS/s, {:.1} MB/s each way", a.format, s.count(), rate / 1e6, mbytes(s, rate));
    let at = board::now(&mut rx)? + (LEAD * rate) as u64;
    let n = (a.seconds * rate) as u64;
    let end = at + n;
    let tail = (TAIL * rate) as u64;
    let expect = move |t: u64| -> [i16; 4] {
        if t >= at && t < end { std::array::from_fn(|k| burst_value(t - at, k)) } else { [0; 4] }
    };
    let mut check = Check::default();
    // rx runs before the burst is queued, so it covers the burst's start
    let run = rx.stream(s, RxSource::Loopback)?.stop_on(stream::sigint());
    let before = run.before();
    let (rx_result, tx_result) = std::thread::scope(|scope| {
        let sender = scope.spawn(move || {
            // Ctrl-C ends the burst too: the packets stop, the burst is closed
            let packets = stream::burst(s, at, n, burst_value).take_while(|_| !stream::sigint().load(Relaxed));
            tx.send(packets, Duration::from_secs_f64(LEAD))
        });
        let r = run.run(&mut check, &expect, |_, c| Ok(c.next.is_some_and(|(time, _)| time >= end + tail)));
        (r, sender.join().expect("tx thread"))
    });
    let seconds = rx_result?;
    let packets = tx_result?;
    report_interrupted();
    report_rx(&check, seconds, rate);
    println!("tx: {n} sample times in {packets} packets, burst at tick {at}");
    let covered = check.first.is_some_and(|f| f <= at) && check.next.is_some_and(|(t, _)| t >= end);
    if !covered {
        println!("  rx did not cover the whole burst");
    }
    let after = board::counters(&mut rx)?;
    let counters_ok = check_counters(&before, &after, BURST_COUNTERS);
    report_counters(&before, &after);
    report_events(&mut rx);
    println!("{}", verdict("loop-test", counters_ok & check.clean() & covered, stream::sigint().load(Relaxed), seconds,
                           a.seconds, &format!("all {n} tx sample times back on rx at exactly their ticks, zeros around them"))?);
    Ok(())
}

// -- live health ---------------------------------------------------------------------------------

/// Watch the board until interrupted. Each line: status (clocks locked,
/// sample clock running), the measured sample rate, both rings' fill now
/// and at most since the last line (the marks are cleared after each read),
/// and how much every counter rose. Every counter rising except BURST_ACK
/// is trouble: OVERFLOW = rx sample times dropped, UNDERFLOW = tx ran dry in a
/// burst, LATE = a burst came after its time, SEQ_ERR / BAD_PKT = broken tx
/// packets, cdc_lost = a design error, cmd_drop = malformed commands.
fn monitor(board: &mut Board, interval_ms: u64) -> Result<()> {
    // fast enough to see a burst or a fault; the 17 reads per line take a
    // few microseconds of the bus, so even 50 ms costs nothing
    let interval = Duration::from_millis(interval_ms.max(50));
    let ring = |used: u32, words: u32| 100.0 * used as f64 / words as f64;
    let mut last = board.health()?;
    board.clear_ring_marks()?;
    println!("lock clk  rate MS/s  rx ring % (max)  tx ring % (max)  OVERFLOW UNDERFLOW LATE SEQ_ERR BURST_ACK BAD_PKT cdc_lost cmd_drop");
    loop {
        std::thread::sleep(interval);
        let h = board.health()?;
        board.clear_ring_marks()?;
        let rise = h.counters.since(last.counters).words();
        let d: [u32; 8] = std::array::from_fn(|i| if i < 7 { rise[i] } else { h.cmd_dropped.wrapping_sub(last.cmd_dropped) });
        println!("{:>4} {:>3}  {:>9.3}  {:>6.1} ({:>5.1})   {:>6.1} ({:>5.1})   {:>8} {:>9} {:>4} {:>7} {:>9} {:>7} {:>8} {:>8}{}",
                 if h.status.locked() { "ok" } else { "NO" }, if h.status.sample_running() { "ok" } else { "NO" },
                 h.sample_ksps.0 as f64 / 1e3,
                 ring(h.rx_used, regs::RX_RING_WORDS), ring(h.rx_hwm, regs::RX_RING_WORDS),
                 ring(h.tx_used, regs::TX_RING_WORDS), ring(h.tx_hwm, regs::TX_RING_WORDS),
                 d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7],
                 if h.rx_running { "  rx streaming" } else { "" });
        if h.time <= last.time && h.status.sample_running() {
            println!("  the sample tick did not advance ({} -> {}) with the clock reported running", last.time, h.time);
        }
        for e in board.rx().drain_events() {
            println!("  event {} +{} at tick {}", e.code, e.count, e.time);
        }
        last = h;
    }
}

// -- capture -------------------------------------------------------------------------------------

/// Bytes of samples the rx loop may queue for the file writer: 1 GiB, 4.4 s
/// at the highest rate. The radio cannot wait and the disk can, so what the
/// disk has not taken waits in memory: a capture up to this size is whole
/// however slow the disk, a longer one rides out a stall this long.
const WRITE_QUEUE: usize = 1 << 30;

/// FFT points of the per-channel summary: 16 384 bins at 30.72 MS/s is
/// 1.875 kHz, fine enough to separate close carriers in one line. The plot
/// view defaults to 4096 (a wider lobe, fewer bins); each prints its size,
/// since SFDR and the strongest bin depend on it.
const SUMMARY_FFT: usize = 16_384;

/// The sample times a capture of `n` keeps when its first packet starts at
/// tick `first`: [first, first + n).
fn first_n(first: u64, n: u64) -> (u64, u64) {
    (first, first + n)
}

/// Stream the rx source into one file per channel (interleaved i16 I, Q;
/// capture::channel_path names them; left-justified, SigMF ci16_le) with its
/// SigMF metadata each (.sigmf-meta), and print each
/// channel's level and quality.
///
/// radio:    the AD9361's output; its values have no closed form. The
///           first `seconds x rate` sample times are kept.
/// pattern:  the FPGA's f(t), every value checked.
/// loopback: the host sends a tone burst (`dsp::TestTone`) through the
///           FPGA's tx path and back; only the burst's sample times are
///           kept, each checked bit for bit against what was sent. A
///           perfect chain gives the quantised tone: SNR at the 12-bit limit.
///
/// The digital sources (pattern, loopback, and radio while the AD9361 drives
/// its data port with a test mode: tone, prbs, loopback, read back from the
/// chip) span the code range by construction, so their CLIPPING note reports
/// the rails without refusing; only the ADC's saturation refuses a capture,
/// because only there is the data a measurement of an input.
/// A stream that lost sample times is not analysed at all: the file is a
/// splice, and its metadata (b210:lost) says so for `b210-plot`.
/// The capture's file writer ended before the stream (its own error is
/// the one `capture` returns).
#[derive(Debug, thiserror::Error)]
#[error("the file writer stopped")]
struct WriterStopped;

fn capture(board: &mut Board, a: &StreamArgs, c: &CaptureArgs) -> Result<()> {
    use b210::{capture, quality};
    use std::io::Write;
    let s = shape(a, board.rx().port_channels()?)?;
    let nv = 2 * s.count();
    let paths: Vec<_> = (0..s.count()).map(|ch| capture::channel_path(&c.out, ch)).collect();
    let src = c.source;
    // The rate the AD9361 runs at, read back from its registers: what the
    // metadata records and the analysis uses. The FPGA's count (whole kS/s,
    // up to 1 kS/s off) must agree with it: the clock runs at that rate.
    let rate = board.configured_rate()?;
    // What a radio stream carries: the ADC, or the test mode the chip drives
    // its data port with (b210-radio test): no antenna signal, so no level
    // advice and no clipping refusal applies to it (quality::Origin::of)
    let chip_test = if c.source == RxSource::Radio { board.chip_test()? } else { Test::None };
    // what the recording states of the radio: the LO, gains and bandwidth
    // the chip holds, read back (not the configuration asked for)
    let rx_back = if c.source == RxSource::Radio { Some(board.rx_readback()?) } else { None };
    let hw = format!("Ettus Research USRP B210 (AD9361), open FPGA image {}", board.image());
    if c.prbs && chip_test != Test::Prbs {
        bail!("--prbs checks the AD9361's BIST PRBS, but its test mode is {}: `b210-radio test CONFIG prbs` first",
              chip_test.name().unwrap_or("none"));
    }
    let origin = quality::Origin::of(&c.source.to_string(), chip_test.name());
    let (mut rx, mut tx) = board.split_unowned();
    let measured = board::settled_rate(&mut rx, rate)?;
    s.check_bus(rate)?;
    println!("sample rate {rate:.3} Hz (the AD9361's registers); the FPGA counts {:.0} kS/s", measured / 1e3);
    if c.source == RxSource::Loopback && !(c.tone_hz.abs() < rate / 2.0 && c.tone_dbfs <= 0.0) {
        bail!("--tone-hz within +-rate/2 ({:.0} Hz), --tone-dbfs <= 0", rate / 2.0);
    }
    println!("capture {} x{} from {}{}: {:.3} MS/s -> {}", a.format, s.count(), c.source,
             chip_test.name().map_or(String::new(), |t| format!(" (the AD9361's test mode {t}, not the ADC)")), rate / 1e6,
             paths.iter().map(|p| p.display().to_string()).collect::<Vec<_>>().join(", "));
    // sample times, not wall time: the stream's start must not shorten the
    // record
    let n = (a.seconds * rate).round() as u64;
    let tone = TestTone::new(c.tone_hz, rate, c.tone_dbfs);
    if c.source == RxSource::Loopback {
        println!("tone {:+.6} MHz (snapped to {} / {} of the rate) at {:.1} dBFS; channel 1 at the negative frequency",
                 tone.freq(rate) / 1e6, tone.m, TestTone::L, c.tone_dbfs);
    }
    let tone = &tone;
    // The queue's buffers, made and touched before the radio runs: the rx
    // loop then takes no new memory, only what the writer hands back. On a
    // host short of memory a fresh page cost its callback 27 .. 146 ms,
    // against the 2.8 ms the FPGA's ring holds (docs/DESIGN.md, Capture).
    // Full length, so that unpacking into one resizes nothing.
    let packet = s.spp() * nv;
    let queued = (WRITE_QUEUE / (2 * packet)).min((n as usize).div_ceil(s.spp()) + 1);
    let (give_back, spare) = std::sync::mpsc::channel::<Vec<i16>>();
    for _ in 0..queued {
        give_back.send(vec![1i16; packet]).expect("the receiver is in scope");
    }
    // The sample times kept: the burst's for a tone (known before the
    // stream starts), else the first n from the first packet (known when it
    // arrives: `first_n`).
    let burst = if src != RxSource::Loopback { None } else {
        let at = board::now(&mut rx)? + (LEAD * rate) as u64;
        Some((at, at + n))
    };
    let (from, to) = burst.unwrap_or((0, u64::MAX));
    let tail = (TAIL * rate) as u64;
    let expect = move |t: u64| -> [i16; 4] {
        if src == RxSource::Pattern { std::array::from_fn(|k| rx_source::pattern(t, k)) }
        else if t >= from && t < to { std::array::from_fn(|k| tone.value(t - from, k)) }
        else { [0; 4] }
    };
    let mut check = Check::default();
    check.check_values = src != RxSource::Radio;
    // a tx gap delays the rest of the burst: checked shifted, not all bad
    check.follow_tx_gaps = src == RxSource::Loopback;
    if c.prbs {
        if src != RxSource::Radio {
            bail!("--prbs is for --source radio (the AD9361's BIST)");
        }
        check.prbs = Some(b210::prbs::Checker::default());
    }
    // rx runs before a burst is queued, so it covers the burst's start
    let run = rx.stream(s, src)?.stop_on(stream::sigint());
    let before = run.before();
    // Three threads: the rx loop only checks and queues packets, a writer
    // splits them into the channel files, and for the loopback a sender
    // feeds the burst. Writing 2 x 123 MB/s on the thread that serves the USB
    // completions stalls it long enough to overflow the FPGA's rx ring.
    let paths_w = &paths;
    let mut arrived: Option<(u64, std::time::SystemTime)> = None;
    let kept = std::thread::scope(|scope| -> Result<u64> {
        let (queue, packets) = std::sync::mpsc::sync_channel::<(u64, Vec<i16>)>(queued);
        let writer = scope.spawn(move || -> std::io::Result<u64> {
            let mut files = Vec::with_capacity(paths_w.len());
            for p in paths_w { files.push(std::io::BufWriter::with_capacity(1 << 20, std::fs::File::create(p)?)); }
            let mut kept = 0u64;
            let mut raw = Vec::new();
            let mut window = burst;
            for (time, v) in packets {
                let (lo, hi) = *window.get_or_insert_with(|| first_n(time, n));
                let k = stream::within(time, v.len() / nv, lo, hi);
                kept += k.len() as u64;
                for (ch, file) in files.iter_mut().enumerate() {
                    raw.clear();
                    for frame in v[k.start * nv..k.end * nv].chunks(nv) {
                        // left-justified: SigMF's ci16 at full scale
                        raw.extend_from_slice(&capture::to_file(frame[2 * ch]).to_le_bytes());
                        raw.extend_from_slice(&capture::to_file(frame[2 * ch + 1]).to_le_bytes());
                    }
                    file.write_all(&raw)?;
                }
                let _ = give_back.send(v);
            }
            for f in &mut files { f.flush()?; }
            Ok(kept)
        });
        let sender = (src == RxSource::Loopback).then(|| scope.spawn(move || {
            // Ctrl-C ends the burst too: the packets stop, the burst is closed
            let packets = stream::burst(s, from, n, |i, v| tone.value(i, v)).take_while(|_| !stream::sigint().load(Relaxed));
            tx.send(packets, Duration::from_secs_f64(LEAD))
        }));
        let streamed = run.run(&mut check, &expect, |data, c| {
            if let Some((h, v)) = data {
                // the packet's last sample time had arrived by now: the
                // anchor of the record's UTC (read here, not in the writer,
                // which lags by up to the whole queue)
                arrived.get_or_insert_with(|| (h.time + (v.len() / nv) as u64, std::time::SystemTime::now()));
                // the packet's own buffer goes to the writer, a written one
                // takes its place: no copy on the thread that must keep up
                let buffer = std::mem::replace(v, spare.try_recv().unwrap_or_default());
                if queue.send((h.time, buffer)).is_err() {
                    return Err(stream::Error::Sink(Box::new(WriterStopped)));
                }
            }
            let end = match burst { Some((_, to)) => to + tail, None => c.first.map_or(u64::MAX, |f| first_n(f, n).1) };
            Ok(c.next.is_some_and(|(time, _)| time >= end))
        });
        drop(queue);
        let kept = writer.join().expect("writer thread")?;
        if let Some(sender) = sender { sender.join().expect("tx thread")?; }
        streamed?;
        Ok(kept)
    })?;
    report_interrupted();
    let after = board::counters(&mut rx)?;
    let want = if src == RxSource::Loopback { BURST_COUNTERS } else { Counters::default() };
    let counters_ok = check_counters(&before, &after, want);
    if check.tx_gap_times > 0 {
        let underflows = after.since(before).underflow;
        if underflows > 0 {
            println!("  tx gaps: zeros at {} sample times where the burst was due ({underflows} UNDERFLOW: tx was not \
                      fed in time); the burst played on shifted by them, and was checked shifted", check.tx_gap_times);
        } else {
            // zeros no tx gap announced: the data path's, so bad values
            check.bad_values += check.tx_gap_times * nv as u64;
            println!("  zeros at {} sample times where the burst was due, and no UNDERFLOW: not tx gaps but the data \
                      path's, counted as bad values", check.tx_gap_times);
        }
    }
    report_mismatches(&check);
    println!("kept {kept} sample times per channel; rx lost {}, bad values {}, bad headers {}, bad transfers {}",
             check.lost, check.bad_values, check.bad_headers, check.bad_transfers);
    if let Some(t) = check.loss_timing(rate) { println!("rx {t}"); }
    report_not_realtime(&check);
    if check.lost > 0 {
        // The protocol makes the two origins distinguishable, and they are
        // opposite diagnoses: OVERFLOW is the FPGA saying it dropped sample
        // times because the host did not read them fast enough; a gap with no
        // flag is the data path losing them silently.
        println!("  {}", if check.overflow_flags > 0 {
            format!("the FPGA announced the drop in {} OVERFLOW header(s): the host did not keep up \
                     (writes and builds compete with {:.0} MB/s)", check.overflow_flags,
                     rate * s.bytes_per_time() as f64 / 1e6)
        } else {
            "no OVERFLOW header announced the gap: the data path lost sample times, not the host".to_string()
        });
    }
    // The metadata is written before the verdict so a file that fails below can
    // still be read (and marked) by b210-plot.
    // the first kept sample time: the burst's, else the first packet's (first_n)
    let start = burst.map(|(from, _)| from).or(check.first.map(|f| first_n(f, n).0));
    let start_unix_s = start.zip(arrived).and_then(|(at, (seen, wall))| capture::unix_time_of(at, seen, wall, rate));
    for (ch, path) in paths.iter().enumerate() {
        let b210 = capture::B210 {
            channel: ch, source: c.source.to_string(), chip_test: chip_test.name().map(str::to_string),
            format: a.format.to_string(), adc_bits: sample::ADC_BITS, lost: check.lost,
            gain_db: rx_back.map(|r| r.gain_db[ch]), bandwidth_hz: rx_back.map(|r| r.bandwidth_hz),
        };
        capture::write_meta(path, &capture::Meta { rate_hz: Some(rate), lo_hz: rx_back.map(|r| r.lo_hz), start_unix_s,
                                                   hw: Some(hw.clone()), b210: Some(b210) })?;
    }
    if !check.clean() {
        bail!("capture: the stream was not clean - the files are a splice, not a continuous record; \
               b210-plot marks them, so their spectra are a diagnostic, not a measurement");
    }
    let mut reports: Vec<(usize, quality::Report)> = Vec::new();
    println!("analysis: {SUMMARY_FFT}-point spectrum per channel (b210-plot defaults to 4096)");
    for (ch, path) in paths.iter().enumerate() {
        let Some(r) = quality::analyze_file(path, rate, SUMMARY_FFT, 16 - sample::ADC_BITS)? else { continue };
        reports.push((ch, r));
        let r = &reports.last().unwrap().1;
        let l = &r.level;
        if r.floor == quality::Floor::AllZero {
            println!("  ch{ch} {}: every value 0, no level", path.display());
            continue;
        }
        print!("  ch{ch} {}: rms {:.1} dBFS, peak {:.1} dBFS, DC {:.1} dBFS", path.display(), l.rms_dbfs, l.peak_dbfs, l.dc_dbfs);
        match &r.tone {
            Some(t) => println!(", {}", quality::tone_line(t)),
            None if quality::receiver_noise_only(r, origin) => println!(", {}", quality::RECEIVER_NOISE),
            None => println!(", no tone"),
        }
    }
    if let Some(p) = &check.prbs {
        println!("PRBS: {} bits, {} mismatches, {:.1}% ones (data line 0, bit 0 of each word)", p.bits(), p.mismatches(),
                 100.0 * p.ones());
        println!("PRBS: {}", p.upper_lines_text());
    }
    // The first finding per channel (findings are ordered most serious
    // first): the same words b210-plot would give, so a capture's own summary
    // never leaves its biggest anomaly unnamed - a 42 dB-crest window is not
    // just "no tone".
    for (ch, r) in &reports {
        if let Some(note) = quality::findings(r, origin).first() {
            println!("  ch{ch}: {note}");
        }
    }
    if !counters_ok { bail!("capture: an event counter moved during the stream - the samples may be sound, \
                              the run is not (see above)"); }
    // Only an ADC's values can be helped by a gain: a digital source (the
    // FPGA's pattern or loopback, the chip's test modes) spans the codes by
    // construction, so its rails are a fact to report, not a saturation to
    // refuse.
    let refused = reports.iter().filter(|(_, r)| origin == quality::Origin::Adc && quality::clipping_refuses(&r.level)).count();
    if refused > 0 { bail!("capture: the ADC saturated on {refused} channel(s) - the sample times are not the input (see above)"); }
    println!("{}; analyse with: b210-plot {}", if check.prbs.is_some() {
        "every header and the BIST pseudo-random sequence checked"
    } else if check.check_values {
        "every sample time checked against what the source must carry"
    } else {
        "every header and the timing checked; the sample times are the radio's"
    }, paths[0].display());
    Ok(())
}

