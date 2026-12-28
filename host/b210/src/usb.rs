// SPDX-License-Identifier: GPL-3.0-or-later

//! The board on USB: the stock FX3 firmware's vendor requests (FPGA load,
//! GPIF reset) and the four bulk endpoints of docs/PROTOCOL.md section 1.
//!
//! Each endpoint is alone on its interface (1 tx, 2 rx, 3 command, 4
//! result/event). Commands are synchronous, one in flight: [`Ctrl::exec`]
//! sends the command packet on EP4, then waits on EP8, where
//! `RESULT_TRANSFERS` 1024-byte transfers stay queued for the life of the
//! device, until the result carrying the command's sequence number arrives.
//! Each EP8 transfer is framed alone by the S(L) rule of docs/PROTOCOL.md
//! section 1 (`proto::packets`: one FX3 buffer is one packet, so a transfer
//! starts with a header and holds whole packets; nothing is carried to the
//! next transfer, and one that is not whole packets fails only the command
//! waiting on it). Event
//! packets met on the way are kept for [`Ctrl::drain_events`]; a result
//! with another sequence number answers an earlier command that timed out
//! and is discarded. Completions wake the wait through the kernel's event:
//! nothing polls.
//!
//! Before any of that, [`Bootloader::load_firmware`] (on the token
//! [`on_bus`] gives) brings the FX3 from its ROM bootloader to Ettus's
//! stock firmware (section "FX3 boot" below).
//!
//! The device is reached through [`Transport`] (vendor requests, the speed)
//! and [`Pipe`] (one bulk endpoint: buffers, submit, wait, cancel): [`Nusb`]
//! is the board, and the tests' fake FX3 (`fake.rs`) the other. [`open`]
//! returns a [`Link`]: the transport and its four endpoints, not yet used.
//! [`Link::check`] refuses a link below SuperSpeed before anything is sent:
//! on USB 2 the endpoints' packets are 512 bytes and the protocol's
//! transfer sizes (PROTOCOL.md 1) do not hold.
//! After an FPGA load, [`Ctrl::sync`] waits for the image to answer.
//!
//! FPGA load, the sequence of the firmware's vendor requests
//! (b200_main.c, b200_const.h):
//!   0x55 FPGA_CONFIG, wait for state 1 (ready for an image)
//!   0x02 FPGA_START,  wait for state 2 (configuring)
//!   0x12 FPGA_DATA,   the image in pieces of the control buffer (512 bytes)
//!   wait for state 4 (running), then 0x72 GPIF_RESET: the firmware starts
//!   its bus state machine only on that request.

use crate::proto::{self, Event, Header, Kind, Op, Reply, Status};
use crate::regs::FpgaReg;
use crate::setup::{self, Candidate, DeviceSelector};
use nusb::transfer::{
    Buffer, Bulk, Completion, ControlIn, ControlOut, ControlType, EndpointDirection, In, Out, Recipient, TransferError,
};
use nusb::{Endpoint, MaybeFuture, Speed};
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

pub const VID: u16 = 0x2500;
pub const PID: u16 = 0x0020;

const VREQ_FPGA_START: u8 = 0x02;
const VREQ_FPGA_DATA: u8 = 0x12;
const VREQ_FPGA_CONFIG: u8 = 0x55;
const VREQ_GPIF_RESET: u8 = 0x72;
const VREQ_GET_STATUS: u8 = 0x83;
/// The firmware's control buffer at SuperSpeed.
const VREQ_CHUNK: usize = 512;

const STATE_FPGA_READY: u8 = 1;
const STATE_CONFIGURING: u8 = 2;
const STATE_RUNNING: u8 = 4;

/// SuperSpeed bulk maximum packet size. nusb requires every IN transfer
/// length to be a multiple of this, and `proto::DATA_BUFFER` is 16 x 1024.
const MAX_PACKET: usize = 1024;
const _: () = assert!(proto::DATA_BUFFER.is_multiple_of(MAX_PACKET));
const _: () = assert!(proto::CONTROL_BUFFER.is_multiple_of(MAX_PACKET));

/// Host buffering per direction, in milliseconds of
/// `proto::BUS_BYTES_PER_SEC`: planned at the bus ceiling because that is
/// the worst case any legal stream can ask of one direction.
/// 20 ms is the most the kernel's stock usbfs limit (16 MiB) holds for both
/// directions, so the default needs no system change. On a loaded host the
/// rx thread is now and then late by 4 .. 20 ms; at 61.44 MS/s 2 s captures
/// were whole in 98 of 100 runs with 20 ms against 86 of 100 with 8 ms
/// (docs/DESIGN.md, Transport). 1 ms is below one scheduler slice; 100 ms
/// caps the plan (80 MB for both directions) so the usbfs message stays
/// actionable.
pub const DEPTH_MS_DEFAULT: f64 = 20.0;
pub const DEPTH_MS_MIN: f64 = 1.0;
pub const DEPTH_MS_MAX: f64 = 100.0;

/// Result transfers queued on EP8. Two is the FX3 DMA channel's own
/// depth (PROTOCOL.md section 1); three means one completes while two are
/// queued for the kernel and the FX3 can fill the next, without the gaps a
/// just-completed transfer would otherwise leave. Four would add memory and
/// latency for no result the protocol needs.
const RESULT_TRANSFERS: usize = 3;

/// Event records kept for [`Ctrl::drain_events`] before new ones are
/// dropped: 64 full event packets (7 records each), ~7 KiB. Dropping is
/// safe: the same increases accumulate in the FPGA's event-counter
/// registers (docs/PROTOCOL.md sections 5 and 6), which are authoritative.
const EVENT_LIMIT: usize = 64 * 7;

// -- timeouts, each with its derivation ---------------------------------------------------

/// A command's result: one 1024-byte command packet out and one result
/// packet back. At the 400 MB/s bus ceiling either takes 2.6 us; 1 s is
/// 390 000x that, enough for usbfs scheduling behind other transfers. A
/// result that has not come in 1 s (plus the operations' own WAIT and POLL
/// time, which [`Ctrl::exec`] adds) is a stuck endpoint, not a wait. Also
/// the limit for the command packet to leave the host.
const CONTROL_TIMEOUT: Duration = Duration::from_secs(1);

/// One vendor control transfer carries at most 512 bytes (< 2 us at the
/// 400 MB/s bus ceiling). 5 s is the same order as the firmware's own
/// state-change limits below, and covers a request queued behind the FX3's
/// busy control thread; past that the firmware is not answering.
const VENDOR_TIMEOUT: Duration = Duration::from_secs(5);

/// The firmware's state changes during an FPGA load. These are firmware
/// work, not data: 5 s to accept an image and to start running, 10 s to
/// configure, the longest because it writes the whole image in 512-byte
/// requests.
const FX3_READY_WAIT: Duration = Duration::from_secs(5);
const FX3_CONFIGURE_WAIT: Duration = Duration::from_secs(10);
const FX3_RUN_WAIT: Duration = Duration::from_secs(5);
/// Interval of the state polls: 1/500 of the shortest limit above, so at
/// most 500 one-byte reads.
const FX3_STATE_POLL: Duration = Duration::from_millis(10);

/// After a load the FPGA answers once its clocks have locked and left
/// reset; a command sent earlier is lost. [`Ctrl::sync`] asks every
/// `SYNC_TRY` until `SYNC_WAIT`: 100 ms is 50 000 command packets at the bus
/// rate, so each try is far longer than a healthy answer, and 2 s covers
/// clock lock (the gate measures lock in milliseconds).
const SYNC_TRY: Duration = Duration::from_millis(100);
const SYNC_WAIT: Duration = Duration::from_secs(2);

/// Per-transfer bound of [`drain`]: a cancelled transfer comes back within
/// microseconds; 100 ms is long enough for a loaded host and short enough
/// that a stuck one ends a drain quickly.
const DRAIN_WAIT: Duration = Duration::from_millis(100);

/// One 0xA0 write to the FX3 ROM bootloader moves at most 4 KiB; the
/// bootloader runs at USB 2 high speed (64-byte control packets, 64 of them
/// at 480 Mb/s, well under a millisecond). 1 s is 1000x that and only
/// bounds a ROM that stopped answering.
const BOOT_WRITE_TIMEOUT: Duration = Duration::from_secs(1);

/// From the jump to a usable 2500:0020. UHD allows 1 s for the firmware to
/// settle (b200_iface.cpp `load_firmware`) and then 3 s to find the
/// re-enumerated device (b200_impl.cpp REENUMERATION_TIMEOUT_MS): 4 s. 10 s
/// is 2.5x UHD's budget, slack for udev applying the device's permissions.
pub const FIRMWARE_BOOT_WAIT: Duration = Duration::from_secs(10);
/// 1/10 of UHD's 1 s settle time: at most 100 sysfs enumerations in
/// [`FIRMWARE_BOOT_WAIT`], and the device is used within 100 ms of being ready.
const FIRMWARE_POLL: Duration = Duration::from_millis(100);

/// SCHED_FIFO priority of [`set_realtime_priority`]. Linux real-time
/// priorities run 1 .. 99; 50 is above every ordinary (SCHED_OTHER) thread
/// while leaving the upper half for kernel threads that must preempt it.
/// The streaming threads are not pinned to a CPU: pinning the streaming
/// process to the USB interrupt's CPU made loss worse at 2 RX x 30.72 MS/s
/// on this board.
const RT_PRIORITY: i32 = 50;

/// `usbfs_memory_mb` is counted in 2^20-byte MiB (drivers/usb/core/devio.c);
/// the parameter's 0 means unlimited.
const USBMEM_FILE: &str = "/sys/module/usbcore/parameters/usbfs_memory_mb";
const MIB: u64 = 1 << 20;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("no B210 ({VID:04x}:{PID:04x}) on USB")]
    NotFound,
    #[error("{} B210 boards on USB ({}): name one with --device or {}", .0.len(), list(.0), setup::DEVICE_ENV)]
    TwoBoards(Vec<Candidate>),
    #[error("no B210 on USB is {selector}; on USB: {}", list(.found))]
    NotSelected { selector: DeviceSelector, found: Vec<Candidate> },
    #[error("{0} FX3 bootloaders on USB: the firmware goes to one board at a time (power up one, load it, then the next)")]
    TwoBootloaders(usize),
    #[error("the FX3 is in its ROM bootloader; `b210 load IMAGE` loads its firmware first")]
    Bootloader,
    #[error("no FX3 bootloader ({BOOT_VID:04x}:{BOOT_PID:04x}) on USB")]
    NoBootloader,
    #[error("firmware {}: {source} (`scripts/toolchain.sh firmware` fetches it to the path scripts/env.sh \
             sets as B210_FIRMWARE)", path.display())]
    FirmwareFile { path: std::path::PathBuf, source: std::io::Error },
    #[error("firmware {}: SHA-256 {got}, expected {FIRMWARE_SHA256} (`scripts/toolchain.sh firmware` fetches \
             the pinned one)", path.display())]
    FirmwareHash { path: std::path::PathBuf, got: String },
    #[error("firmware HEX: {0}")]
    Hex(#[from] HexError),
    #[error("the firmware did not enumerate as {VID:04x}:{PID:04x} within {0:?}")]
    FirmwareTimeout(Duration),
    #[error("USB: {0}")]
    Usb(#[from] nusb::Error),
    /// Opening the board or claiming its interface failed, for another
    /// reason than another program holding it or a missing permission.
    #[error("USB: {0}")]
    Device(String),
    /// The board's device node may not be opened by this user: no udev
    /// rule grants it.
    #[error("no access to the board ({node}: permission denied): `just udev` installs the udev rule that grants \
             it, once (`just udev GROUP` for a group's members where no login seat grants it); then try again")]
    NoAccess { node: String },
    /// Another program holds the board's interface (EBUSY): the processes
    /// found holding its device node open, pid and command line.
    #[error("the board is in use by another program{}: wait for it to end, or stop it{}", holders_text(.holders, .node),
            stop_text(.holders))]
    Busy { node: String, holders: Vec<(u32, String)> },
    #[error("USB transfer: {0}")]
    Transfer(#[from] TransferError),
    #[error(
        "the B210 is connected at {}: this driver needs SuperSpeed (USB 3, 5 Gb/s). Below it the FX3 \
         firmware's buffers are 512 bytes, which the 1024-byte command and result packets of \
         docs/PROTOCOL.md section 1 and the FPGA load do not fit; connect it to a USB 3 port with a \
         USB 3 cable and no USB 2 hub",
        speed_name(.0)
    )]
    NotSuperSpeed(Option<Speed>),
    #[error("endpoint {ep:#04x} has {got}-byte packets, expected {MAX_PACKET} (SuperSpeed bulk), which the \
             transfer sizes of docs/PROTOCOL.md section 1 assume")]
    MaxPacket { ep: u8, got: usize },
    #[error("FX3 firmware state {state} while waiting for {want}")]
    Fx3State { state: u8, want: u8 },
    #[error("protocol: {0}")]
    Proto(proto::Error),
    /// Opening: the FPGA did not answer the identifying read.
    #[error("the FPGA does not answer ({0}): no image loaded? `b210 load IMAGE`")]
    NoImage(Box<Error>),
    /// Opening: the image's id register is not this project's.
    #[error("the FPGA image reads id {0:#010x}, not 0x42323130 (\"B210\"): not an image of this project; \
             `b210 load IMAGE` with one built from fpga/")]
    NotOurImage(u32),
    /// Opening: the image speaks a protocol version this host does not.
    /// An image of another version can ignore registers this host writes
    /// (an address it does not decode ignores writes and reads 0), so it
    /// is not used at all.
    #[error("the FPGA image speaks protocol {image}, this host speaks {host}: load the matching image with \
             `b210 load IMAGE` (image build {build}, commit {commit:08x})")]
    Protocol { image: u16, build: u16, commit: u32, host: u16 },
    /// Loading: the loaded image reports another identity than its build
    /// record (`image::FpgaImage`) gives it.
    #[error("the image loaded reports {loaded}, but its record {} says {recorded}: not the image the record \
             describes", record.display())]
    NotRecorded { loaded: crate::board::Image, record: PathBuf, recorded: crate::image::Recorded },
    #[error("command {sequence} returned {got} results for {want} operations")]
    ReplyCount { sequence: u16, got: usize, want: usize },
    #[error("a transport returned {got} results for {want} operations")]
    Replies { got: usize, want: usize },
    #[error("opcode {opcode} at {addr:#06x}: {status}")]
    Status { opcode: u8, addr: u16, status: Status },
    #[error("no result for command {0} within {1:?}")]
    Timeout(u16, Duration),
    #[error("command {0} was not taken by the board within {1:?} (EP4 OUT)")]
    NotTaken(u16, Duration),
    #[error("an rx stream left running (by a process that ended without stopping it) did not end within {0:?} \
             of its STOP: the FPGA's rx path is not answering; `b210 load` the image again")]
    LeftRunning(Duration),
    #[error(
        "USB buffering needs {need_bytes} bytes ({need_mb} MiB), more than {file} = {have_mb} MB; \
         raise the limit with `sudo modprobe usbcore usbfs_memory_mb={need_mb}` \
         (or write {need_mb} to {file})"
    )]
    Usbfs { need_bytes: usize, need_mb: u64, have_mb: u64, file: &'static str },
}

pub type Result<T> = std::result::Result<T, Error>;

fn speed_name(speed: &Option<Speed>) -> &'static str {
    match speed {
        Some(Speed::Low) => "USB 1 low speed (1.5 Mb/s)",
        Some(Speed::Full) => "USB 1 full speed (12 Mb/s)",
        Some(Speed::High) => "USB 2 high speed (480 Mb/s)",
        Some(Speed::Super | Speed::SuperPlus) => "SuperSpeed",
        _ => "a speed the system does not report",
    }
}

// -- the transport ------------------------------------------------------------------------

/// One bulk endpoint as the driver uses it: nusb's [`Endpoint`] on the
/// board, the fake FX3's in tests. nusb's contract holds for both: transfers
/// complete in the order submitted, `wait_next_complete` with none pending
/// panics, a cancelled transfer comes back with `TransferError::Cancelled`.
pub trait Pipe: Send {
    /// A transfer buffer of `len` bytes (zero-copy where the system can).
    fn allocate(&mut self, len: usize) -> Buffer;
    fn submit(&mut self, buf: Buffer);
    /// The oldest transfer once it completes, or None after `timeout`.
    fn wait_next_complete(&mut self, timeout: Duration) -> Option<Completion>;
    /// Transfers submitted and not yet returned.
    fn pending(&self) -> usize;
    fn cancel_all(&mut self);
    fn clear_halt(&mut self) -> std::result::Result<(), nusb::Error>;
    fn max_packet_size(&self) -> usize;
}

impl<D: EndpointDirection> Pipe for Endpoint<Bulk, D> {
    fn allocate(&mut self, len: usize) -> Buffer {
        Endpoint::allocate(self, len)
    }
    fn submit(&mut self, buf: Buffer) {
        Endpoint::submit(self, buf)
    }
    fn wait_next_complete(&mut self, timeout: Duration) -> Option<Completion> {
        Endpoint::wait_next_complete(self, timeout)
    }
    fn pending(&self) -> usize {
        Endpoint::pending(self)
    }
    fn cancel_all(&mut self) {
        Endpoint::cancel_all(self)
    }
    fn clear_halt(&mut self) -> std::result::Result<(), nusb::Error> {
        Endpoint::clear_halt(self).wait()
    }
    fn max_packet_size(&self) -> usize {
        Endpoint::max_packet_size(self)
    }
}

/// The board's USB device: its link speed and the FX3 firmware's vendor
/// requests. The four bulk endpoints are its [`Pipe`]s, held by their
/// users (`Ctrl` the command and result ones, `board` the data ones).
pub trait Transport: Send {
    type In: Pipe;
    type Out: Pipe;
    fn speed(&self) -> Option<Speed>;
    fn vendor_out(&self, request: u8, data: &[u8]) -> std::result::Result<(), TransferError>;
    fn vendor_in(&self, request: u8, length: u16) -> std::result::Result<Vec<u8>, TransferError>;
}

/// The board through nusb.
pub struct Nusb(nusb::Device);

impl Transport for Nusb {
    type In = Endpoint<Bulk, In>;
    type Out = Endpoint<Bulk, Out>;

    fn speed(&self) -> Option<Speed> {
        self.0.speed()
    }

    fn vendor_out(&self, request: u8, data: &[u8]) -> std::result::Result<(), TransferError> {
        let c = ControlOut { control_type: ControlType::Vendor, recipient: Recipient::Device, request, value: 0, index: 0, data };
        self.0.control_out(c, VENDOR_TIMEOUT).wait()
    }

    fn vendor_in(&self, request: u8, length: u16) -> std::result::Result<Vec<u8>, TransferError> {
        let c = ControlIn { control_type: ControlType::Vendor, recipient: Recipient::Device, request, value: 0, index: 0, length };
        self.0.control_in(c, VENDOR_TIMEOUT).wait()
    }
}

/// The board's endpoints, opened, and the transfer depth planned for each
/// data direction (see [`depth_transfers`]): what `board::Board` is made of.
pub struct Link<T: Transport> {
    pub transport: T,
    /// EP2 OUT (tx), EP6 IN (rx), EP4 OUT (commands), EP8 IN (results, events).
    pub tx: T::Out,
    pub rx: T::In,
    pub cmd: T::Out,
    pub rsp: T::In,
    pub depth: usize,
    /// What the opening found working but not as planned.
    pub warnings: Vec<Warning>,
}

impl<T: Transport> Link<T> {
    /// Refuse a link below SuperSpeed, or an endpoint whose packets are not
    /// SuperSpeed's 1024 bytes: there the firmware's buffers are 512 bytes,
    /// the protocol's transfer sizes do not hold (commands are cut in two,
    /// results overrun) and nothing works but slowly fails.
    pub fn check(&self) -> Result<()> {
        if !matches!(self.transport.speed(), Some(Speed::Super | Speed::SuperPlus)) {
            return Err(Error::NotSuperSpeed(self.transport.speed()));
        }
        let eps = [(0x02, self.tx.max_packet_size()), (0x86, self.rx.max_packet_size()),
                   (0x04, self.cmd.max_packet_size()), (0x88, self.rsp.max_packet_size())];
        match eps.into_iter().find(|&(_, got)| got != MAX_PACKET) {
            Some((ep, got)) => Err(Error::MaxPacket { ep, got }),
            None => Ok(()),
        }
    }
}

/// Open the board (2500:0020 with the stock firmware running), claim its
/// four interfaces and plan `depth_ms` of buffering per data direction:
/// the board `device` selects (two boards and none named are refused),
/// clamped to [`DEPTH_MS_MIN`] .. [`DEPTH_MS_MAX`] and converted to a
/// transfer count by [`depth_transfers`], the planned usbfs memory checked
/// before any buffer is allocated. Nothing is sent; `board::Board::open`
/// checks the link and starts the control side.
///
/// The board is opened from a thread of its own, real-time where the
/// system allows: nusb's event thread starts with the first open, inherits
/// its opener's scheduling, and delivers every completion the real-time
/// stream threads wait for, so it must not wait behind ordinary work itself.
pub fn open(device: &DeviceSelector, depth_ms: f64) -> Result<Link<Nusb>> {
    let device = device.clone();
    std::thread::spawn(move || {
        let refused = set_realtime_priority().err();
        open_here(&device, depth_ms).map(|link| with_refusal(link, refused))
    // a panic there is the caller's panic, not a second one
    }).join().unwrap_or_else(|panic| std::panic::resume_unwind(panic))
}

/// The link with the opening thread's refusal of realtime priority among
/// its warnings: the event thread it starts runs as a normal thread too.
fn with_refusal<T: Transport>(mut link: Link<T>, refused: Option<NotRealtime>) -> Link<T> {
    link.warnings.extend(refused.map(|r| Warning::NotRealtime(r.to_string())));
    link
}

/// A listed device as a selector sees it.
fn candidate(d: &nusb::DeviceInfo) -> Candidate {
    Candidate { serial: d.serial_number().map(str::to_string), bus: d.busnum(), ports: d.port_chain().to_vec() }
}

fn open_here(device: &DeviceSelector, depth_ms: f64) -> Result<Link<Nusb>> {
    let depth = depth_transfers(depth_ms, proto::BUS_BYTES_PER_SEC);
    let plan = usbfs_plan(depth);

    let mut boards: Vec<nusb::DeviceInfo> = nusb::list_devices()
        .wait()?
        .filter(|d| d.vendor_id() == VID && d.product_id() == PID)
        .collect();
    let at = device.pick(&boards.iter().map(candidate).collect::<Vec<_>>())?;
    let info = boards.swap_remove(at);
    if !firmware_running(&info) {
        return Err(Error::Bootloader);
    }
    let device = open_device(&info)?;
    check_usbfs(plan)?;
    let node = node(&info);
    let ep = |n: u8| device.detach_and_claim_interface(n).wait()
        .map_err(|e| device_failed(e.kind(), e.to_string(), &node, Path::new("/proc")));
    let (i1, i2, i3, i4) = (ep(1)?, ep(2)?, ep(3)?, ep(4)?);
    let cmd = i3.endpoint::<Bulk, Out>(0x04)?;
    // every buffer is mapped the same way: one tells whether all are
    let zero_copy = cmd.allocate(proto::CONTROL_BUFFER).is_zero_copy();
    Ok(Link {
        tx: i1.endpoint::<Bulk, Out>(0x02)?,
        rx: i2.endpoint::<Bulk, In>(0x86)?,
        cmd,
        rsp: i4.endpoint::<Bulk, In>(0x88)?,
        transport: Nusb(device),
        depth,
        warnings: if zero_copy { Vec::new() } else { vec![Warning::NotZeroCopy] },
    })
}

/// A failed open of the board or claim of its interface, the one place
/// every such error goes through: EBUSY is another program holding the
/// board, named from the processes under `proc_root` (/proc) that hold its
/// device `node` open; EACCES is no udev rule (`just udev`); any other
/// failure keeps nusb's text.
pub fn device_failed(kind: nusb::ErrorKind, text: String, node: &Path, proc_root: &Path) -> Error {
    let node_text = node.display().to_string();
    match kind {
        nusb::ErrorKind::Busy => Error::Busy { holders: holders(node, proc_root), node: node_text },
        nusb::ErrorKind::PermissionDenied => Error::NoAccess { node: node_text },
        _ => Error::Device(text),
    }
}

/// The device node of a listed device: /dev/bus/usb/BBB/DDD.
fn node(info: &nusb::DeviceInfo) -> PathBuf {
    PathBuf::from(format!("/dev/bus/usb/{:03}/{:03}", info.busnum(), info.device_address()))
}

/// Open a listed device, its failure through `device_failed`.
fn open_device(info: &nusb::DeviceInfo) -> Result<nusb::Device> {
    info.open().wait().map_err(|e| device_failed(e.kind(), e.to_string(), &node(info), Path::new("/proc")))
}

/// The processes (pid, command line) with a file descriptor on `node`,
/// this one excluded. Another user's processes cannot be read: none of
/// them is found.
fn holders(node: &Path, proc_root: &Path) -> Vec<(u32, String)> {
    let me = std::process::id();
    let Ok(dir) = std::fs::read_dir(proc_root) else { return Vec::new() };
    let mut found: Vec<(u32, String)> = dir.flatten()
        .filter_map(|e| e.file_name().to_str()?.parse::<u32>().ok().map(|pid| (pid, e.path())))
        .filter(|(pid, _)| *pid != me)
        .filter(|(_, p)| std::fs::read_dir(p.join("fd")).is_ok_and(|fds| fds.flatten()
            .any(|fd| std::fs::read_link(fd.path()).is_ok_and(|t| t == node))))
        .map(|(pid, p)| {
            let cmd = std::fs::read(p.join("cmdline")).unwrap_or_default();
            let words: Vec<String> = cmd.split(|b| *b == 0).filter(|w| !w.is_empty())
                .map(|w| String::from_utf8_lossy(w).into_owned()).collect();
            (pid, words.join(" "))
        })
        .collect();
    found.sort();
    found
}

/// Boards found, for an error: each with the selectors that name it.
fn list(found: &[Candidate]) -> String {
    found.iter().map(Candidate::to_string).collect::<Vec<_>>().join(", ")
}

fn holders_text(holders: &[(u32, String)], node: &str) -> String {
    if holders.is_empty() {
        format!(" (its interface is claimed; the process holding {node} was not found: another user's cannot be seen)")
    } else {
        format!(": {}", holders.iter().map(|(pid, cmd)| format!("pid {pid} ({cmd})")).collect::<Vec<_>>().join(", "))
    }
}

fn stop_text(holders: &[(u32, String)]) -> String {
    if holders.is_empty() { String::new() }
    else { format!(" (kill {})", holders.iter().map(|(pid, _)| pid.to_string()).collect::<Vec<_>>().join(" ")) }
}

/// Transfers per direction that hold `depth_ms` of data at
/// `bytes_per_sec`: `bytes = bytes_per_sec x depth_ms / 1000`, then
/// `total = ceil(bytes / DATA_BUFFER)`, and at least one transfer. The
/// transfer size is `proto::DATA_BUFFER` = 16 KiB = 16 x 1024, a multiple of
/// the SuperSpeed maximum packet size.
pub fn depth_transfers(depth_ms: f64, bytes_per_sec: f64) -> usize {
    let ms = if depth_ms.is_finite() {
        depth_ms.clamp(DEPTH_MS_MIN, DEPTH_MS_MAX)
    } else {
        DEPTH_MS_DEFAULT
    };
    let bytes = bytes_per_sec.max(0.0) * ms / 1000.0;
    ((bytes / proto::DATA_BUFFER as f64).ceil() as usize).max(1)
}

/// Planned usbfs memory for `depth` transfers per direction: 16 KiB
/// transfers for rx and tx (both can be in flight in loopback), the EP8
/// result transfers, one command packet, and one vendor FPGA-load chunk.
/// Each is allocated once and reused, so this is the peak.
fn usbfs_plan(depth: usize) -> usize {
    2 * depth * proto::DATA_BUFFER + (RESULT_TRANSFERS + 1) * proto::CONTROL_BUFFER + VREQ_CHUNK
}

/// The `usbfs_memory_mb` limit in bytes, or `None` if the kernel has no such
/// parameter (then there is nothing to check); 0 means unlimited.
fn usbfs_limit_bytes() -> Option<u64> {
    let text = std::fs::read_to_string(USBMEM_FILE).ok()?;
    let mb: u64 = text.trim().parse().ok()?;
    (mb != 0).then_some(mb * MIB)
}

fn check_usbfs(plan: usize) -> Result<()> {
    let Some(limit) = usbfs_limit_bytes() else { return Ok(()) };
    if plan as u64 <= limit {
        return Ok(());
    }
    let have_mb = limit / MIB;
    let need_mb = (plan as u64).div_ceil(MIB);
    Err(Error::Usbfs { need_bytes: plan, need_mb, have_mb, file: USBMEM_FILE })
}

/// What opening found that works, but not as planned: for the caller to
/// say (`board::Board::warnings`); the library prints nothing.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Warning {
    /// A transfer buffer could not be allocated zero-copy (usbfs mmap). A
    /// copying buffer still works, but the kernel copies every transfer,
    /// which is not what the usbfs plan describes.
    NotZeroCopy,
    /// The thread that opened the board was refused realtime priority (the
    /// refusal and what raises it), so the event thread that delivers
    /// every USB completion runs as a normal thread.
    NotRealtime(String),
}

impl std::fmt::Display for Warning {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Warning::NotZeroCopy => {
                write!(f, "USB buffer is not zero-copy (usbfs mmap failed or is unsupported); transfers will be copied")
            }
            Warning::NotRealtime(refused) => write!(f, "USB completions are delivered by a normal thread, and {refused}"),
        }
    }
}

/// The control side: FX3 vendor requests, the command endpoint and the
/// result/event endpoint.
pub struct Ctrl<T: Transport = Nusb> {
    transport: T,
    cmd: T::Out,
    /// The one command buffer, allocated zero-copy on first use and reused.
    cmd_buf: Option<Buffer>,
    /// The sequence number of the next command.
    sequence: u16,
    rsp: T::In,
    /// Event records met on EP8 since the last `drain_events`.
    events: Vec<Event>,
}

impl<T: Transport> Ctrl<T> {
    /// The control side of an opened board: the EP8 transfers queued.
    pub fn start(transport: T, cmd: T::Out, mut rsp: T::In) -> Ctrl<T> {
        for _ in 0..RESULT_TRANSFERS {
            let b = rsp.allocate(proto::CONTROL_BUFFER);
            rsp.submit(b);
        }
        Ctrl { transport, cmd, cmd_buf: None, sequence: 0, rsp, events: Vec::new() }
    }

    /// Event records met on EP8 since the last call, after collecting the
    /// transfers that have already completed. Losing an event record is never
    /// a correctness problem: the event counters are registers
    /// (`regs::EVENTS`) and the FPGA adds increases to them until they
    /// can be reported, so the registers, not this list, are the
    /// authoritative count.
    pub fn drain_events(&mut self) -> Vec<Event> {
        // completions that are ready now; a transfer error only ends the
        // collection, the next command reports it
        while let Ok(Some(_)) = self.collect(Duration::ZERO, None) {}
        std::mem::take(&mut self.events)
    }

    /// The firmware's state (1 ready for an image, 2 configuring, 4 running).
    pub fn fx3_state(&self) -> Result<u8> {
        Ok(self.transport.vendor_in(VREQ_GET_STATUS, 1)?.first().copied().unwrap_or(0))
    }

    /// Poll the firmware state every [`FX3_STATE_POLL`] until it reaches
    /// `want`, for at most `limit`.
    fn wait_state(&self, want: u8, limit: Duration) -> Result<()> {
        let start = Instant::now();
        loop {
            let state = self.fx3_state()?;
            if state == want {
                return Ok(());
            }
            if start.elapsed() > limit {
                return Err(Error::Fx3State { state, want });
            }
            thread::sleep(FX3_STATE_POLL);
        }
    }

    /// Load an FPGA image (the .bin the build writes) and start the bus.
    /// The image answers only once its clocks run: [`Ctrl::sync`] waits for
    /// that (`board::Board::load` does both).
    pub fn load_fpga(&mut self, image: &[u8]) -> Result<()> {
        self.transport.vendor_out(VREQ_FPGA_CONFIG, &[0])?;
        self.wait_state(STATE_FPGA_READY, FX3_READY_WAIT)?;
        self.transport.vendor_out(VREQ_FPGA_START, &[0])?;
        self.wait_state(STATE_CONFIGURING, FX3_CONFIGURE_WAIT)?;
        for chunk in image.chunks(VREQ_CHUNK) {
            self.transport.vendor_out(VREQ_FPGA_DATA, chunk)?;
        }
        self.wait_state(STATE_RUNNING, FX3_RUN_WAIT)?;
        self.gpif_reset()
    }

    /// Restart the firmware's GPIF state machine (needed after every load).
    pub fn gpif_reset(&self) -> Result<()> {
        Ok(self.transport.vendor_out(VREQ_GPIF_RESET, &[0; 4])?)
    }

    /// Wait until the FPGA answers commands: `probe` (one operation), again
    /// every [`SYNC_TRY`] that brings no answer (EP4 not taking the command
    /// or no result on EP8), for at most [`SYNC_WAIT`]; its result. Each try
    /// is a new command with its own sequence, so an earlier try's late
    /// result is discarded like any other stale result. Other errors end
    /// it.
    pub fn sync(&mut self, probe: Op) -> Result<Reply> {
        let start = Instant::now();
        loop {
            match self.run(&[probe], SYNC_TRY) {
                Ok(r) => return check_reply(r[0]),
                Err(Error::Timeout(..) | Error::NotTaken(..)) if start.elapsed() < SYNC_WAIT => {}
                Err(e) => return Err(e),
            }
        }
    }

    /// Run operations in one command packet; their results, in order, one
    /// per operation (statuses not checked: a POLL's timeout is its
    /// caller's to see). The result must arrive within `CONTROL_TIMEOUT`
    /// plus the operations' own WAIT and POLL time.
    pub fn exec(&mut self, ops: &[Op]) -> Result<Vec<Reply>> {
        let extra: Duration = ops
            .iter()
            .map(|op| match *op {
                Op::Wait { us } => Duration::from_micros(us.0 as u64),
                Op::Poll { ms, .. } => Duration::from_millis(ms.0 as u64),
                Op::Write { .. } | Op::Read { .. } | Op::Spi { .. } => Duration::ZERO,
            })
            .sum();
        self.run(ops, CONTROL_TIMEOUT.saturating_add(extra))
    }

    /// Send one command packet and wait at most `limit` for its result.
    fn run(&mut self, ops: &[Op], limit: Duration) -> Result<Vec<Reply>> {
        let sequence = self.sequence;
        self.sequence = self.sequence.wrapping_add(1);
        let packet = proto::command(sequence, ops).map_err(Error::Proto)?;
        // The command buffer is one 1024-byte transfer, reused for every
        // command: zero-copy like the streaming buffers, and no mmap per
        // command during an AD9361 bring-up.
        let mut buf = self.cmd_buf.take().unwrap_or_else(|| self.cmd.allocate(proto::CONTROL_BUFFER));
        buf.clear();
        buf.extend_from_slice(&packet);
        self.cmd.submit(buf);
        let Some(c) = self.cmd.wait_next_complete(CONTROL_TIMEOUT.min(limit)) else {
            // cancelled, the transfer comes back at once; one that does
            // not is left to the next command's wait
            self.cmd.cancel_all();
            if let Some(c) = self.cmd.wait_next_complete(DRAIN_WAIT) {
                self.cmd_buf = Some(c.buffer);
            }
            return Err(Error::NotTaken(sequence, CONTROL_TIMEOUT.min(limit)));
        };
        self.cmd_buf = Some(c.buffer);
        c.status?;
        let deadline = Instant::now() + limit;
        loop {
            // A result whose command already timed out (an earlier
            // sequence) is discarded by `collect`: no later command reuses
            // its sequence until 2^16 more have run.
            let left = deadline.saturating_duration_since(Instant::now());
            match self.collect(left, Some(sequence))? {
                Some(Some(replies)) => return exact_count(replies, ops.len(), sequence),
                Some(None) => {}
                None => return Err(Error::Timeout(sequence, limit)),
            }
        }
    }

    /// Wait at most `wait` for one EP8 transfer and frame it alone
    /// (`proto::packets`: one FX3 buffer is one packet): events are kept,
    /// results other than `sequence`'s discarded. None: no transfer
    /// completed; Some(Some(replies)): the result for `sequence` was in it.
    fn collect(&mut self, wait: Duration, sequence: Option<u16>) -> Result<Option<Option<Vec<Reply>>>> {
        // every transfer gone (each refilled but after a disconnect)
        if self.rsp.pending() == 0 {
            return Err(TransferError::Disconnected.into());
        }
        let Some(c) = self.rsp.wait_next_complete(wait) else { return Ok(None) };
        let n = c.actual_len;
        let buf = c.buffer;
        match c.status {
            Ok(()) => {}
            Err(TransferError::Disconnected) => return Err(TransferError::Disconnected.into()),
            Err(e) => {
                // Clear a halt and refill; the command fails, the next one
                // starts afresh (no spinning on a persistent fault). What a
                // failed transfer held is no packet to trust.
                if matches!(e, TransferError::Stall) {
                    let _ = self.rsp.clear_halt();
                }
                self.rsp.submit(buf);
                return Err(e.into());
            }
        }
        // a bad transfer fails this command; the next transfer is framed
        // afresh (nothing is carried across)
        let r = take(&buf[..n], sequence, &mut self.events);
        self.rsp.submit(buf);
        r.map(Some).map_err(Error::Proto)
    }

    pub fn write(&mut self, addr: FpgaReg, data: u32) -> Result<()> {
        let r = self.exec(&[Op::Write { addr, data }])?;
        check_reply(r[0]).map(|_| ())
    }

    pub fn read(&mut self, addr: FpgaReg) -> Result<u32> {
        let r = self.exec(&[Op::Read { addr }])?;
        Ok(check_reply(r[0])?.data)
    }

    /// Read registers in one command packet, so that they describe the same
    /// moment (a read takes about 100 ns on the FPGA).
    pub fn read_all(&mut self, addrs: &[FpgaReg]) -> Result<Vec<u32>> {
        let ops: Vec<Op> = addrs.iter().map(|&addr| Op::Read { addr }).collect();
        self.exec(&ops)?.into_iter().map(|r| check_reply(r).map(|r| r.data)).collect()
    }
}

impl<T: Transport> Drop for Ctrl<T> {
    fn drop(&mut self) {
        // leave no transfer queued on an endpoint about to be dropped
        drain(&mut self.rsp);
    }
}

/// The packets of one EP8 transfer (`proto::packets`): event records are
/// appended to `events` (beyond [`EVENT_LIMIT`] they are dropped), the
/// replies of the result for `sequence` are returned, every other result
/// is discarded (it answers a command that already timed out), and data or
/// command packets, which never arrive on EP8, are ignored. A transfer
/// that is not whole packets is an error, after its whole packets.
fn take(transfer: &[u8], sequence: Option<u16>, events: &mut Vec<Event>) -> std::result::Result<Option<Vec<Reply>>, proto::Error> {
    let framing = proto::packets(transfer, proto::CONTROL_BUFFER);
    let mut found = None;
    for r in framing.packets {
        let p = &transfer[r];
        let h = Header::decode(p)?;
        let body = &p[proto::HEADER..h.length.get()];
        match h.kind {
            Kind::Result if Some(h.sequence) == sequence => found = Some(proto::replies(body)),
            Kind::Event => {
                let room = EVENT_LIMIT.saturating_sub(events.len());
                events.extend(proto::events(body)?.into_iter().take(room));
            }
            Kind::Result | Kind::Rx | Kind::Tx | Kind::Command => {}
        }
    }
    framing.bad.map_or(Ok(found), Err)
}

/// A command's result must have exactly one reply per operation. A short
/// result would shift every later reply onto the wrong operation, so it is
/// an error rather than a shorter list.
fn exact_count(replies: Vec<Reply>, want: usize, sequence: u16) -> Result<Vec<Reply>> {
    if replies.len() == want {
        Ok(replies)
    } else {
        Err(Error::ReplyCount { sequence, got: replies.len(), want })
    }
}

fn check_reply(reply: Reply) -> Result<Reply> {
    if reply.status.is_ok() {
        Ok(reply)
    } else {
        Err(Error::Status { opcode: reply.opcode, addr: reply.addr, status: reply.status })
    }
}

/// Cancel every transfer queued on `ep` and collect them, discarding their
/// data. A cancelled transfer is returned at once; `DRAIN_WAIT` only bounds
/// one that is not, and the first wait that runs out ends the drain (the
/// endpoint is then dropped or reused with that transfer still pending,
/// rather than the caller hanging).
pub(crate) fn drain(ep: &mut impl Pipe) {
    ep.cancel_all();
    while ep.pending() > 0 {
        if ep.wait_next_complete(DRAIN_WAIT).is_none() {
            break;
        }
    }
}

/// Realtime priority for one streaming loop on the calling thread, held
/// while it lives: the stream layer takes it around every rx loop and tx
/// burst (`stream`), so every client, the minimal one included, gets what
/// the tools get. The thread's own policy comes back on drop, so the
/// analysis after a stream does not run at realtime priority. A refusal
/// is kept for the caller to say (`stream::Check::not_realtime`): the
/// library prints nothing.
pub(crate) struct Realtime {
    #[cfg(target_os = "linux")]
    restore: Option<(i32, libc::sched_param)>,
    /// The kernel's refusal and what raises it; None: realtime.
    pub(crate) refused: Option<String>,
}

impl Realtime {
    // a libc call; why it is sound: the SAFETY comment at the block
    #[allow(unsafe_code)]
    pub(crate) fn enter() -> Realtime {
        #[cfg(test)]
        REALTIME_REQUESTS.with(|c| c.set(c.get() + 1));
        #[cfg(target_os = "linux")]
        {
            // SAFETY: pid 0 is this thread; sched_getparam writes one
            // sched_param through the pointer, read only on success.
            let before = unsafe {
                let policy = libc::sched_getscheduler(0);
                let mut param = std::mem::MaybeUninit::<libc::sched_param>::uninit();
                (policy >= 0 && libc::sched_getparam(0, param.as_mut_ptr()) == 0).then(|| (policy, param.assume_init()))
            };
            match set_realtime_priority() {
                Ok(()) => Realtime { restore: before, refused: None },
                Err(e) => Realtime { restore: None, refused: Some(e.to_string()) },
            }
        }
        #[cfg(not(target_os = "linux"))]
        Realtime { refused: None }
    }
}

impl Drop for Realtime {
    // a libc call; why it is sound: the SAFETY comment at the block
    #[allow(unsafe_code)]
    fn drop(&mut self) {
        #[cfg(target_os = "linux")]
        if let Some((policy, param)) = self.restore.take() {
            // SAFETY: as in `realtime`; the policy and param were this
            // thread's own. A failure leaves it realtime: harmless.
            unsafe { libc::sched_setscheduler(0, policy, &param) };
        }
    }
}

#[cfg(test)]
thread_local! {
    /// Realtime requests made on this thread (tests).
    pub(crate) static REALTIME_REQUESTS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// SCHED_FIFO at `RT_PRIORITY` for the calling thread, or why not.
// a libc call; why it is sound: the SAFETY comment at the block
#[allow(unsafe_code)]
#[cfg(target_os = "linux")]
fn realtime() -> std::io::Result<()> {
    let param = libc::sched_param { sched_priority: RT_PRIORITY };
    // SAFETY: pid 0 is this thread and `param` is a valid sched_param for
    // the duration of the call.
    match unsafe { libc::sched_setscheduler(0, libc::SCHED_FIFO, &param) } {
        0 => Ok(()),
        _ => Err(std::io::Error::last_os_error()),
    }
}

/// Why a thread stays a normal one: the kernel's refusal and the process's
/// RLIMIT_RTPRIO (current, maximum) where it could be read.
#[derive(Debug)]
pub struct NotRealtime {
    pub err: std::io::Error,
    pub limit: Option<(u64, u64)>,
}

impl std::fmt::Display for NotRealtime {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "streaming threads stay normal threads ({}): on a loaded host a completion can then wait past \
                   the FPGA's ring, and sample times are lost (OVERFLOW)", self.err)?;
        match self.limit {
            Some((cur, max)) if max >= RT_PRIORITY as u64 => write!(f, "; RLIMIT_RTPRIO is {cur} of {max}: \
                `ulimit -r {RT_PRIORITY}` in the shell that runs it"),
            Some((cur, max)) => write!(f, "; RLIMIT_RTPRIO is {cur} of {max} (the hard limit): a line \
                `@GROUP - rtprio {RT_PRIORITY}` (GROUP one of yours) in /etc/security/limits.d/, then log in again; \
                a systemd service takes LimitRTPRIO={RT_PRIORITY}"),
            None => Ok(()),
        }
    }
}

/// Put the calling thread in SCHED_FIFO at `RT_PRIORITY`: for the threads
/// that serve the data endpoints while streaming, so that a loaded host does
/// not starve them of the CPU (the FPGA's rings then overflow or run dry).
/// Never fatal: without RLIMIT_RTPRIO >= the priority (or root) the kernel
/// refuses, and a normal thread is still correct, only more likely to lose
/// a completion to scheduling delay. The refusal is returned for the
/// caller to say (once: every thread of a process gets the same answer).
// a libc call; why it is sound: the SAFETY comment at the block
#[allow(unsafe_code)]
#[cfg(target_os = "linux")]
fn set_realtime_priority() -> std::result::Result<(), NotRealtime> {
    let Err(err) = realtime() else { return Ok(()) };
    let mut limit = std::mem::MaybeUninit::<libc::rlimit>::uninit();
    // SAFETY: getrlimit writes one `rlimit` through the pointer on
    // success; it is only assumed initialised in that branch.
    let limit = unsafe {
        if libc::getrlimit(libc::RLIMIT_RTPRIO, limit.as_mut_ptr()) == 0 { Some(limit.assume_init()) } else { None }
    };
    Err(NotRealtime { err, limit: limit.map(|l| (l.rlim_cur, l.rlim_max)) })
}

#[cfg(not(target_os = "linux"))]
fn set_realtime_priority() -> std::result::Result<(), NotRealtime> {
    Ok(())
}

// -- FX3 boot: the stock firmware from the ROM bootloader -----------------------------------
//
// After power-up the FX3 runs its ROM bootloader. With no boot record in
// the board's EEPROM it enumerates with Cypress's IDs 04b4:00f3; with one it
// enumerates as 2500:0020 and only its manufacturer string tells it apart
// from the firmware (UHD, transport/libusb1_base.cpp `firmware_loaded`:
// "Ettus Research LLC", "National Instruments Corp." or "Free Software
// Folks" means the firmware runs). Both are treated as the bootloader.
//
// The download is the ROM's vendor request 0xA0 (UHD b200_iface.cpp
// FX3_FIRMWARE_LOAD, its Intel HEX reader lib/utils/ihex.cpp): host to
// device, wValue = address bits 15..0, wIndex = address bits 31..16, the data
// written to RAM at that address. A request with no data is the jump: the
// ROM starts the code at that address, which is the HEX file's start linear
// address (record 05). The firmware then re-enumerates as 2500:0020.
//
// UHD sends one request per HEX record (at most 255 bytes). This loader
// joins contiguous records and sends at most 4 KiB per request, the ROM's
// control buffer, on 4-byte-aligned addresses: the same bytes at the same
// addresses in fewer requests.

/// The FX3 ROM bootloader's own IDs (Cypress).
pub const BOOT_VID: u16 = 0x04b4;
pub const BOOT_PID: u16 = 0x00f3;
const VREQ_FX3_BOOT: u8 = 0xA0;
/// Largest 0xA0 write: the ROM bootloader's 4 KiB control buffer.
pub const BOOT_CHUNK: usize = 4096;
/// The manufacturer strings of a running firmware (UHD `firmware_loaded`).
const FIRMWARE_MANUFACTURERS: [&str; 3] = ["Ettus Research LLC", "National Instruments Corp.", "Free Software Folks"];

/// The environment variable that names Ettus's stock FX3 firmware file
/// (`b210 load --firmware` overrides it). scripts/env.sh sets it, to where
/// `scripts/toolchain.sh firmware` puts the file; the binary has no path of
/// its own.
pub const FIRMWARE_ENV: &str = "B210_FIRMWARE";
/// SHA-256 of that file: scripts/env.sh's FX3_FW_SHA256, the value
/// scripts/toolchain.sh asserts when it extracts it from Ettus's UHD
/// 4.9.0.1 archive (test the_firmware_pin_is_env_sh_s). The FX3 executes
/// whatever it is given, so a file that is not this one is never
/// downloaded.
pub const FIRMWARE_SHA256: &str = "cc8e4bc968d91d1a67c63871ce5b2c1613c49676fe363bf2f6e336059899ae5c";

/// What is on the bus.
#[derive(Debug, PartialEq, Eq)]
pub enum OnBus {
    /// 2500:0020 with the stock firmware running.
    Running,
    /// The FX3 ROM bootloader, waiting for firmware: the token that
    /// downloads it.
    Bootloader(Bootloader),
    Absent,
}

/// The FX3's ROM bootloader, as `on_bus` found it: firmware is downloaded
/// through it and nothing else. It is not made outside
/// this module, and there is no download without it:
///
/// ```compile_fail,E0603
/// let _ = b210::usb::Bootloader(());
/// ```
///
/// ```compile_fail,E0603
/// fn load(image: &b210::usb::FirmwareImage) { let _ = b210::usb::download_firmware(image); }
/// ```
#[derive(Debug, PartialEq, Eq)]
pub struct Bootloader(());

impl Bootloader {
    /// A token for tests of what is printed for each state.
    #[cfg(feature = "testing")]
    #[doc(hidden)]
    pub fn for_tests() -> Bootloader {
        Bootloader(())
    }

    /// Write `image` into the bootloader's RAM and jump to it. Returns once
    /// the jump is sent; the firmware is not up yet (see [`wait_firmware`]).
    pub fn download_firmware(self, image: &FirmwareImage) -> Result<()> {
        download_firmware(image)
    }

    /// Bring the FX3 from its ROM bootloader to the stock firmware: verify
    /// and parse `hex`, download it, start it and wait up to
    /// [`FIRMWARE_BOOT_WAIT`] for 2500:0020.
    pub fn load_firmware(self, hex: &Path) -> Result<()> {
        let image = read_firmware(hex)?;
        download_firmware(&image)?;
        wait_firmware(FIRMWARE_BOOT_WAIT)
    }
}

fn firmware_running(d: &nusb::DeviceInfo) -> bool {
    d.vendor_id() == VID
        && d.product_id() == PID
        && d.manufacturer_string().is_some_and(|m| FIRMWARE_MANUFACTURERS.contains(&m))
}

fn in_bootloader(d: &nusb::DeviceInfo) -> bool {
    (d.vendor_id() == BOOT_VID && d.product_id() == BOOT_PID)
        || (d.vendor_id() == VID && d.product_id() == PID && !firmware_running(d))
}

/// The board's state on USB; a running firmware wins over a bootloader.
pub fn on_bus() -> Result<OnBus> {
    let mut found = OnBus::Absent;
    for d in nusb::list_devices().wait()? {
        if firmware_running(&d) {
            return Ok(OnBus::Running);
        }
        if in_bootloader(&d) {
            found = OnBus::Bootloader(Bootloader(()));
        }
    }
    Ok(found)
}

/// A firmware image ready for the bootloader: the writes in order, then the
/// jump to `entry`.
#[derive(Debug, PartialEq, Eq)]
pub struct FirmwareImage {
    /// (address, bytes): each at most [`BOOT_CHUNK`] bytes, each address a
    /// multiple of 4.
    pub chunks: Vec<(u32, Vec<u8>)>,
    pub entry: u32,
}

impl FirmwareImage {
    pub fn bytes(&self) -> usize {
        self.chunks.iter().map(|(_, d)| d.len()).sum()
    }
}

#[derive(Debug, PartialEq, Eq, thiserror::Error)]
pub enum HexError {
    #[error("line {line}: {what}")]
    Line { line: usize, what: String },
    #[error("no end-of-file record")]
    NoEof,
    #[error("no start linear address record (05): nowhere to jump")]
    NoEntry,
}

/// Parse Intel HEX as the FX3 bootloader needs it. Records: 00 data, 01 end
/// of file, 04 extended linear address (bits 31..16 for the data records
/// that follow), 05 start linear address (the entry point). Every record's
/// checksum is verified (all bytes, checksum included, sum to 0 mod 256);
/// any other record type, malformed line, empty data record (a zero-length
/// 0xA0 would be a jump), text after the end-of-file record or data
/// beyond 4 GiB is an error. Contiguous data is joined and split into
/// [`BOOT_CHUNK`]-byte writes; each run of contiguous data must start on a
/// 4-byte boundary, so every write does.
pub fn parse_hex(text: &str) -> std::result::Result<FirmwareImage, HexError> {
    let mut upper: u32 = 0;
    let mut runs: Vec<(u32, Vec<u8>)> = Vec::new();
    let mut entry = None;
    let mut eof = false;
    for (i, raw) in text.lines().enumerate() {
        let line = i + 1;
        let err = |what: String| HexError::Line { line, what };
        let record = raw.trim();
        if record.is_empty() {
            continue;
        }
        if eof {
            return Err(err("text after the end-of-file record".into()));
        }
        let hex = record.strip_prefix(':').ok_or_else(|| err("does not start with ':'".into()))?;
        if !hex.is_ascii() || hex.len() % 2 != 0 || hex.len() < 10 {
            return Err(err("not a record (odd length, too short or not ASCII)".into()));
        }
        let bytes = (0..hex.len())
            .step_by(2)
            .map(|k| u8::from_str_radix(&hex[k..k + 2], 16))
            .collect::<std::result::Result<Vec<u8>, _>>()
            .map_err(|_| err("not hexadecimal".into()))?;
        let count = bytes[0] as usize;
        if bytes.len() != count + 5 {
            return Err(err(format!("length field says {count} data bytes, the record holds {}", bytes.len() - 5)));
        }
        if bytes.iter().fold(0u8, |s, &b| s.wrapping_add(b)) != 0 {
            return Err(err("checksum mismatch".into()));
        }
        let addr = u16::from_be_bytes([bytes[1], bytes[2]]);
        let data = &bytes[4..4 + count];
        match bytes[3] {
            0x00 => {
                if count == 0 {
                    return Err(err("empty data record".into()));
                }
                let at = upper | addr as u32;
                if at as u64 + count as u64 > 1 << 32 {
                    return Err(err(format!("data at {at:#010x} runs past 4 GiB")));
                }
                match runs.last_mut() {
                    Some((start, run)) if *start as u64 + run.len() as u64 == at as u64 => run.extend_from_slice(data),
                    _ => {
                        if !at.is_multiple_of(4) {
                            return Err(err(format!("data at {at:#010x} is not 4-byte aligned")));
                        }
                        runs.push((at, data.to_vec()));
                    }
                }
            }
            0x01 => {
                if addr != 0 || count != 0 {
                    return Err(err("end-of-file record with address or data".into()));
                }
                eof = true;
            }
            0x04 => {
                if addr != 0 || count != 2 {
                    return Err(err("extended linear address record must have address 0 and 2 bytes".into()));
                }
                upper = (u16::from_be_bytes([data[0], data[1]]) as u32) << 16;
            }
            0x05 => {
                if addr != 0 || count != 4 {
                    return Err(err("start linear address record must have address 0 and 4 bytes".into()));
                }
                if entry.is_some() {
                    return Err(err("second start linear address record".into()));
                }
                entry = Some(u32::from_be_bytes([data[0], data[1], data[2], data[3]]));
            }
            kind => return Err(err(format!("unsupported record type {kind:02x}"))),
        }
    }
    if !eof {
        return Err(HexError::NoEof);
    }
    let entry = entry.ok_or(HexError::NoEntry)?;
    let chunks = runs
        .iter()
        .flat_map(|(start, run)| {
            run.chunks(BOOT_CHUNK)
                .enumerate()
                .map(move |(k, c)| (start + (k * BOOT_CHUNK) as u32, c.to_vec()))
        })
        .collect();
    Ok(FirmwareImage { chunks, entry })
}

/// Lowercase hex SHA-256. The `sha2` crate is a dependency for this alone:
/// nothing else in the dependency tree computes SHA-256, the pin in
/// scripts/env.sh is a SHA-256 (so a weaker or different hash cannot check
/// it), and a hand-written SHA-256 would be unreviewed crypto code.
pub(crate) fn sha256_hex(bytes: &[u8]) -> String {
    use sha2::{Digest, Sha256};
    Sha256::digest(bytes).iter().map(|b| format!("{b:02x}")).collect()
}

/// Read the firmware file, check it is the pinned one and parse it.
pub fn read_firmware(hex: &Path) -> Result<FirmwareImage> {
    let path = hex.to_path_buf();
    let bytes = std::fs::read(hex).map_err(|source| Error::FirmwareFile { path: path.clone(), source })?;
    let got = sha256_hex(&bytes);
    if got != FIRMWARE_SHA256 {
        return Err(Error::FirmwareHash { path, got });
    }
    let text = std::str::from_utf8(&bytes).map_err(|_| HexError::Line { line: 0, what: "not text".into() })?;
    Ok(parse_hex(text)?)
}

fn boot_write(device: &nusb::Device, addr: u32, data: &[u8]) -> Result<()> {
    let c = ControlOut {
        control_type: ControlType::Vendor,
        recipient: Recipient::Device,
        request: VREQ_FX3_BOOT,
        value: addr as u16,
        index: (addr >> 16) as u16,
        data,
    };
    Ok(device.control_out(c, BOOT_WRITE_TIMEOUT).wait()?)
}

/// `Bootloader::download_firmware`.
fn download_firmware(image: &FirmwareImage) -> Result<()> {
    let mut found: Vec<nusb::DeviceInfo> = nusb::list_devices().wait()?.filter(in_bootloader).collect();
    if found.len() > 1 {
        return Err(Error::TwoBootloaders(found.len()));
    }
    let info = found.pop().ok_or(Error::NoBootloader)?;
    let device = open_device(&info)?;
    for (addr, data) in &image.chunks {
        boot_write(&device, *addr, data)?;
    }
    // The ROM leaves the bus as it jumps, so the status stage may fail;
    // UHD ignores this request's result too. Success shows as the firmware
    // enumerating.
    let _ = boot_write(&device, image.entry, &[]);
    Ok(())
}

/// Poll every `FIRMWARE_POLL` until 2500:0020 with the firmware is listed
/// and can be opened (udev may apply its permissions a little after the
/// device appears), for at most `limit`.
pub fn wait_firmware(limit: Duration) -> Result<()> {
    let start = Instant::now();
    loop {
        if let Some(info) = nusb::list_devices().wait()?.find(firmware_running)
            && info.open().wait().is_ok()
        {
            return Ok(());
        }
        if start.elapsed() >= limit {
            return Err(Error::FirmwareTimeout(limit));
        }
        thread::sleep(FIRMWARE_POLL);
    }
}


#[cfg(test)]
mod tests {
    /// The refusal said "raise it with `ulimit -r 50`", which fails
    /// for a normal user when the hard limit is 0 (a default account). It
    /// names what works for the limits it read, and what is at stake.
    #[test]
    fn a_refusal_at_open_is_a_warning_of_the_link() {
        let (link, _) = crate::fake::link(crate::fake::Faults::default(), 4);
        assert_eq!(with_refusal(link, None).warnings, []);
        let (link, _) = crate::fake::link(crate::fake::Faults::default(), 4);
        let refused = NotRealtime { err: std::io::Error::from_raw_os_error(libc::EPERM), limit: Some((0, 0)) };
        let said = refused.to_string();
        let w = with_refusal(link, Some(refused)).warnings;
        assert_eq!(w, [Warning::NotRealtime(said.clone())]);
        assert!(w[0].to_string().ends_with(&said) && w[0].to_string().starts_with("USB completions"), "{}", w[0]);
    }

    #[test]
    fn a_refused_priority_says_what_raises_it() {
        let refused = |limit| NotRealtime { err: std::io::Error::from_raw_os_error(libc::EPERM), limit }.to_string();
        let hard0 = refused(Some((0, 0)));
        assert!(hard0.contains("/etc/security/limits.d/") && hard0.contains("rtprio 50") && hard0.contains("log in again")
                && hard0.contains("LimitRTPRIO=50") && !hard0.contains("ulimit"), "{hard0}");
        assert!(hard0.contains("OVERFLOW"), "what it costs: {hard0}");
        let soft0 = refused(Some((0, 99)));
        assert!(soft0.contains("ulimit -r 50") && !soft0.contains("limits.d"), "{soft0}");
    }

    /// Without the udev rule, opening the board failed with nusb's
    /// text behind "USB: ", no pointer to the remedy. A permission error,
    /// on the open or the claim, names the device node and `just udev`.
    #[test]
    fn no_access_names_just_udev() {
        let node = Path::new("/dev/bus/usb/002/005");
        let e = device_failed(nusb::ErrorKind::PermissionDenied, "permission denied (os error 13)".into(), node,
                             Path::new("/proc")).to_string();
        assert!(e.contains("no access to the board") && e.contains("/dev/bus/usb/002/005") && e.contains("just udev"),
                "{e}");
    }

    /// With another program holding the board every command failed
    /// with "USB: interface is busy (errno 16)". The error says another
    /// program uses the board, which (pid and command line, from the
    /// processes holding its device node open) and what to do.
    #[test]
    fn a_busy_board_names_the_program_holding_it() {
        let root = std::env::temp_dir().join(format!("b210-busy-{}", std::process::id()));
        let node = root.join("dev/bus/usb/002/005");
        std::fs::create_dir_all(node.parent().unwrap()).unwrap();
        std::fs::write(&node, b"").unwrap();
        let proc_root = root.join("proc");
        for (pid, holds, cmdline) in [(4242u32, true, &b"b210\0capture\0--seconds\x0010\0"[..]), (77, false, b"bash\0")] {
            let fd = proc_root.join(pid.to_string()).join("fd");
            std::fs::create_dir_all(&fd).unwrap();
            std::fs::write(proc_root.join(pid.to_string()).join("cmdline"), cmdline).unwrap();
            std::os::unix::fs::symlink(if holds { node.clone() } else { root.join("elsewhere") }, fd.join("5")).unwrap();
        }
        let e = device_failed(nusb::ErrorKind::Busy, "interface is busy (errno 16)".into(), &node, &proc_root).to_string();
        assert!(e.contains("another program") && e.contains("pid 4242") && e.contains("b210 capture --seconds 10"), "{e}");
        assert!(!e.contains("pid 77") && e.contains("wait") && e.contains("kill 4242"), "{e}");
        // none found (another user's process cannot be read): said so
        let e = device_failed(nusb::ErrorKind::Busy, "busy".into(), &root.join("dev/bus/usb/002/006"), &proc_root).to_string();
        assert!(e.contains("another program") && e.contains("not found"), "{e}");
        // another failure keeps its own text
        let e = device_failed(nusb::ErrorKind::Other, "something else".into(), &node, &proc_root).to_string();
        assert_eq!(e, "USB: something else");
        std::fs::remove_dir_all(&root).unwrap();
    }

    use super::*;


    fn reply(status: Status, data: u32) -> Reply {
        Reply { opcode: 2, status, addr: 3, data }
    }

    /// A result or event packet of `length` bytes on the wire, padded to S(L).
    fn packet(kind: Kind, sequence: u16, body: &[u8]) -> Vec<u8> {
        let length = proto::HEADER + body.len();
        let flags = if kind == Kind::Event { proto::Flags::HAS_TIME } else { proto::Flags::empty() };
        let h = Header { length: proto::Length::new(length).unwrap(), kind, format: None,
                         channels: proto::Channels::NONE, sequence, flags, time: 0 };
        let mut p = h.encode().to_vec();
        p.extend_from_slice(body);
        p.resize(proto::transfer_size(length, proto::CONTROL_BUFFER), 0);
        p
    }

    /// One result record: opcode 2 (READ), status ok, `data`.
    fn result(data: u32) -> Vec<u8> {
        let mut b = (2u32 << 24 | 3).to_le_bytes().to_vec();
        b.extend_from_slice(&data.to_le_bytes());
        b
    }

    /// One event record: OVERFLOW, `count` samples.
    fn event(count: u32) -> Vec<u8> {
        let mut b = vec![1, 0b01, 0, 0];
        b.extend_from_slice(&count.to_le_bytes());
        b.extend_from_slice(&0u64.to_le_bytes());
        b
    }

    #[test]
    fn take_returns_our_result_keeps_events_and_discards_stale_results() {
        let mut events = Vec::new();
        // a timed-out command's late answer, events, ours: one transfer each
        assert_eq!(take(&packet(Kind::Result, 9, &result(99)), Some(10), &mut events).unwrap(), None);
        assert_eq!(take(&packet(Kind::Event, 0, &event(5)), Some(10), &mut events).unwrap(), None);
        let r = take(&packet(Kind::Result, 10, &result(10)), Some(10), &mut events).unwrap();
        assert_eq!(r.map(|r| r.iter().map(|r| r.data).collect::<Vec<_>>()), Some(vec![10]));
        assert_eq!(take(&packet(Kind::Event, 0, &[event(6), event(7)].concat()), Some(10), &mut events).unwrap(), None);
        assert_eq!(events.iter().map(|e| e.count).collect::<Vec<_>>(), [5, 6, 7], "events before and after the result");
        // with no command in flight every result is discarded
        assert_eq!(take(&packet(Kind::Result, 10, &result(10)), None, &mut events).unwrap(), None);
    }

    #[test]
    fn take_caps_the_events_and_rejects_a_bad_transfer() {
        let mut events = Vec::new();
        for _ in 0..EVENT_LIMIT / 7 + 2 {
            let p = packet(Kind::Event, 0, &[event(1), event(1), event(1), event(1), event(1), event(1), event(1)].concat());
            take(&p, None, &mut events).unwrap();
        }
        assert_eq!(events.len(), EVENT_LIMIT);
        let mut bad = packet(Kind::Result, 1, &result(1));
        bad[3] = 0x20 | (bad[3] & 0x0F); // version 2
        assert_eq!(take(&bad, Some(1), &mut events), Err(proto::Error::Version(2)));
        // a transfer cut short: no carrying over to the next one
        let p = packet(Kind::Result, 1, &result(1));
        assert!(matches!(take(&p[..20], Some(1), &mut events), Err(proto::Error::Truncated { .. })));
        assert!(take(&p, Some(1), &mut events).unwrap().is_some(), "the next transfer frames afresh");
    }

    #[test]
    fn reply_count_must_match_the_operations() {
        let one = reply(Status::Ok, 1);
        assert_eq!(exact_count(vec![one], 1, 5).unwrap(), vec![one]);
        let err = exact_count(vec![one], 2, 5).unwrap_err();
        assert!(matches!(err, Error::ReplyCount { sequence: 5, got: 1, want: 2 }));
        // Negative control: too many is an error as well, not ignored.
        let err = exact_count(vec![one, one, one], 2, 5).unwrap_err();
        assert!(matches!(err, Error::ReplyCount { got: 3, want: 2, .. }));
    }

    #[test]
    fn read_and_write_reject_non_ok_results() {
        let ok = check_reply(reply(Status::Ok, 7)).unwrap();
        assert_eq!(ok.data, 7);
        let err = check_reply(reply(Status::Timeout, 0)).unwrap_err();
        assert!(matches!(err, Error::Status { status: Status::Timeout, .. }));
        assert_eq!(err.to_string(), "opcode 2 at 0x0003: timeout (poll)");
    }

    #[test]
    fn the_default_depth_fits_the_stock_usbfs_limit() {
        let stock = 16 * MIB as usize;
        assert!(usbfs_plan(depth_transfers(DEPTH_MS_DEFAULT, proto::BUS_BYTES_PER_SEC)) <= stock);
        assert!(usbfs_plan(depth_transfers(DEPTH_MS_DEFAULT + 1.0, proto::BUS_BYTES_PER_SEC)) > stock,
                "the default is the deepest the stock limit holds");
    }

    #[test]
    fn depth_ms_to_transfer_count_boundaries() {
        let total = |ms: f64| depth_transfers(ms, proto::BUS_BYTES_PER_SEC);
        assert_eq!(total(1.0), 25, "400000 B / 16384 = 24.4 -> 25");
        assert_eq!(total(8.0), 196, "3200000 B / 16384 = 195.3 -> 196");
        assert_eq!(total(20.0), 489, "default: 8000000 B / 16384 = 488.3 -> 489");
        assert_eq!(total(100.0), 2442, "40000000 B / 16384 = 2441.4 -> 2442");
        // Clamps: below 1 ms is 1 ms, above 100 ms is 100 ms, NaN is default.
        assert_eq!(total(0.0), total(1.0));
        assert_eq!(total(0.5), total(1.0));
        assert_eq!(total(101.0), total(100.0));
        assert_eq!(total(f64::NAN), total(DEPTH_MS_DEFAULT));
        // Exact boundary: one transfer holds exactly 1 ms at this rate.
        let one = proto::DATA_BUFFER as f64 * 1000.0;
        assert_eq!(depth_transfers(1.0, one), 1);
        assert_eq!(depth_transfers(1.0, one + 1.0), 2);
    }

    // -- Intel HEX ------------------------------------------------------------------------

    /// One record with its checksum (two's complement of the byte sum).
    fn rec(kind: u8, addr: u16, data: &[u8]) -> String {
        let mut bytes = vec![data.len() as u8, (addr >> 8) as u8, addr as u8, kind];
        bytes.extend_from_slice(data);
        let sum = bytes.iter().fold(0u8, |s, &b| s.wrapping_add(b));
        bytes.push(sum.wrapping_neg());
        format!(":{}", bytes.iter().map(|b| format!("{b:02X}")).collect::<String>())
    }

    const EOF: &str = ":00000001FF";
    /// The stock firmware's own start record: entry 0x40019DEC.
    const START: &str = ":0400000540019DEC2D";

    fn line_err(line: usize, what: &str) -> HexError {
        HexError::Line { line, what: what.into() }
    }

    #[test]
    fn hex_record_helper_matches_known_records() {
        assert_eq!(rec(0x01, 0, &[]), EOF);
        assert_eq!(rec(0x05, 0, &[0x40, 0x01, 0x9D, 0xEC]), START);
        assert_eq!(rec(0x00, 0x0010, &[1, 2, 3, 4]), ":0400100001020304E2");
    }

    #[test]
    fn hex_valid_file() {
        // Two contiguous records join into one write; CRLF and blank lines pass.
        let text = format!(":0400100001020304E2\r\n:0400140005060708CE\r\n\r\n{START}\r\n{EOF}\r\n");
        assert_eq!(
            parse_hex(&text),
            Ok(FirmwareImage { chunks: vec![(0x10, vec![1, 2, 3, 4, 5, 6, 7, 8])], entry: 0x4001_9DEC })
        );
    }

    #[test]
    fn hex_bad_checksum() {
        let text = format!(":0400100001020304E2\n:0400140005060708CF\n{START}\n{EOF}\n");
        assert_eq!(parse_hex(&text), Err(line_err(2, "checksum mismatch")));
    }

    #[test]
    fn hex_unknown_record_types() {
        // 02 extended segment address and 03 start segment address are x86
        // real-mode records; the FX3 file has neither.
        for kind in [0x02, 0x03, 0x06, 0xFF] {
            let data: &[u8] = if kind == 0x03 { &[0, 0, 0, 0] } else { &[0, 0] };
            let text = format!("{}\n{START}\n{EOF}\n", rec(kind, 0, data));
            assert_eq!(parse_hex(&text), Err(line_err(1, &format!("unsupported record type {kind:02x}"))));
        }
    }

    #[test]
    fn hex_extended_addresses() {
        // Contiguous across a 64 KiB boundary set by two 04 records: one write.
        // A later run elsewhere: a second write.
        let a: Vec<u8> = (0..16).collect();
        let b: Vec<u8> = (16..32).collect();
        let c: Vec<u8> = vec![0xAA; 8];
        let text = [
            rec(0x04, 0, &[0x40, 0x00]),
            rec(0x00, 0xFFF0, &a),
            rec(0x04, 0, &[0x40, 0x01]),
            rec(0x00, 0x0000, &b),
            rec(0x04, 0, &[0x10, 0x00]),
            rec(0x00, 0x0100, &c),
            START.into(),
            EOF.into(),
        ]
        .join("\n");
        let ab: Vec<u8> = (0..32).collect();
        assert_eq!(
            parse_hex(&text),
            Ok(FirmwareImage { chunks: vec![(0x4000_FFF0, ab), (0x1000_0100, c)], entry: 0x4001_9DEC })
        );
    }

    #[test]
    fn hex_data_split_across_chunks() {
        // 300 records of 16 bytes = 4800 contiguous bytes at 0x40000000:
        // 4096 bytes at 0x40000000, then 704 at 0x40001000.
        let all: Vec<u8> = (0..4800u32).map(|i| (i * 7 + i / 256) as u8).collect();
        let mut lines = vec![rec(0x04, 0, &[0x40, 0x00])];
        for (k, piece) in all.chunks(16).enumerate() {
            lines.push(rec(0x00, (k * 16) as u16, piece));
        }
        lines.push(START.into());
        lines.push(EOF.into());
        let image = parse_hex(&lines.join("\n")).unwrap();
        assert_eq!(
            image,
            FirmwareImage {
                chunks: vec![(0x4000_0000, all[..4096].to_vec()), (0x4000_1000, all[4096..].to_vec())],
                entry: 0x4001_9DEC,
            }
        );
        assert_eq!(image.bytes(), 4800);
    }

    #[test]
    fn hex_rejects_malformed_files() {
        let d = rec(0x00, 0x0010, &[1, 2, 3, 4]);
        let cases: Vec<(String, HexError)> = vec![
            (format!("{d}\n{START}\n"), HexError::NoEof),
            (format!("{d}\n{EOF}\n"), HexError::NoEntry),
            (format!("{d}\n{START}\n{EOF}\n{d}\n"), line_err(4, "text after the end-of-file record")),
            (format!("0400100001020304E2\n{START}\n{EOF}\n"), line_err(1, "does not start with ':'")),
            (format!(":0400100001020304E\n{START}\n{EOF}\n"), line_err(1, "not a record (odd length, too short or not ASCII)")),
            (format!(":04001000010203G4E2\n{START}\n{EOF}\n"), line_err(1, "not hexadecimal")),
            (format!(":05001000010203041D\n{START}\n{EOF}\n"), line_err(1, "length field says 5 data bytes, the record holds 4")),
            (format!("{}\n{START}\n{EOF}\n", rec(0x00, 0x0010, &[])), line_err(1, "empty data record")),
            (format!("{}\n{START}\n{EOF}\n", rec(0x00, 0x0012, &[1, 2])), line_err(1, "data at 0x00000012 is not 4-byte aligned")),
            (
                format!("{}\n{}\n{START}\n{EOF}\n", rec(0x04, 0, &[0xFF, 0xFF]), rec(0x00, 0xFFFC, &[0; 8])),
                line_err(2, "data at 0xfffffffc runs past 4 GiB"),
            ),
            (format!("{d}\n{START}\n{START}\n{EOF}\n"), line_err(3, "second start linear address record")),
            (format!("{}\n{START}\n{EOF}\n", rec(0x04, 0, &[0x40])), line_err(1, "extended linear address record must have address 0 and 2 bytes")),
            (format!("{d}\n{START}\n{}\n", rec(0x01, 1, &[])), line_err(3, "end-of-file record with address or data")),
        ];
        for (text, want) in cases {
            assert_eq!(parse_hex(&text), Err(want), "{text}");
        }
    }

    /// The firmware pin is one value: scripts/env.sh's FX3_FW_SHA256, which
    /// scripts/toolchain.sh checks on download, is the loader's.
    #[test]
    fn the_firmware_pin_is_env_sh_s() {
        let env = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../scripts/env.sh")).unwrap();
        let pins: Vec<&str> = env.lines().filter_map(|l| l.strip_prefix("FX3_FW_SHA256=")).collect();
        assert_eq!(pins, [FIRMWARE_SHA256]);
        // and env.sh names the variable the loader reads
        assert!(env.lines().any(|l| l.starts_with(&format!("{FIRMWARE_ENV}=\"${{{FIRMWARE_ENV}:-"))));
    }

    /// The real firmware, where $B210_FIRMWARE says it is (`just
    /// test-firmware`: scripts/env.sh's path, where `scripts/toolchain.sh
    /// firmware` puts it): the pinned hash matches and the image parses into
    /// valid writes. Ignored when B210_FIRMWARE was not set at build time
    /// (build.rs: `just check` needs no `just setup`); when it is set, a
    /// missing or wrong file fails, it is never skipped.
    #[test]
    #[cfg_attr(not(b210_firmware), ignore = "B210_FIRMWARE not set: `just test-firmware` runs it")]
    fn stock_firmware_parses() {
        let path = std::env::var_os(FIRMWARE_ENV).expect("B210_FIRMWARE is not set: `just test-firmware`");
        let image = read_firmware(Path::new(&path)).unwrap_or_else(|e| panic!("{e}"));
        assert_eq!(image.entry, 0x4001_9DEC);
        assert!(image.chunks.iter().all(|(a, d)| a.is_multiple_of(4) && !d.is_empty() && d.len() <= BOOT_CHUNK));
    }

    #[test]
    fn firmware_hash_is_checked() {
        let dir = std::env::temp_dir().join(format!("b210-fw-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("fw.hex");
        std::fs::write(&file, format!("{START}\n{EOF}\n")).unwrap();
        let r = read_firmware(&file);
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(matches!(r, Err(Error::FirmwareHash { .. })), "{r:?}");
    }
}
