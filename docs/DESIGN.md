# Design

Two products, nothing else: the **FPGA image** and the **Rust driver**. The
FPGA moves samples bit exact and executes control operations; the driver
owns everything with logic (AD9361 setup, configuration, streams). Thin
binaries on the driver stream, check, capture and analyse. The wire
between them is docs/PROTOCOL.md.

Scope (definition of done): receive now: 2 RX at 2 x 30.72 MS/s and
1 x 61.44 MS/s, lossless; every setting over USB through one configuration;
clocks with measured margin; LEDs; stock FX3 firmware unchanged; no UHD,
no Ettus RTL, no Python. TX stays in the code and the image as an option,
unexercised (PAs held off).

This file is the record of *why* - decisions and the measurements that
back them. It is not a manual: the code's module headers state each
unit's contract, `--help` is the command reference, and README.md is the
way in.

## Decisions

| Question | Decision |
| --- | --- |
| Protocol | ours: packets, control operations, register map (PROTOCOL.md) |
| FPGA DSP | none; the AD9361 filters and decimates (0.22 to 61.44 MS/s) |
| Wire formats | sc12 (lossless; required for full duplex) and sc16 (code x 16) |
| Host | one Rust crate; no Python |
| Configuration | one declarative TOML, applied whole, only differences written |
| AD9361 driver | UHD 3.15's GPL-3 sequence (ad9361_device.cpp), rewritten minimal in Rust for the B210 alone; compared access for access with traces of UHD's own C++ (tests/ad9361_golden.rs: translation fidelity, not correctness), differing only where UHD 3.15 is wrong, each difference an entry of the test's exception table; ADI's rules checked as laws (tx attenuation monotone, PLL words nearest, calibrations with their chains on) |
| Sample clock | the AD9361 data clock alone (61.44 MHz in both modes) with a sample strobe in 2-channel mode, as ADI's Pluto and Ettus' e310_io; each sample time crosses to the bus clock in a 16-entry FIFO with its 64-bit time; framing, rings and stream control run at 100 MHz; the bus side counts data-clock edges to see it alive |
| Rings | packet FIFOs of whole packets: rx 2^17 words (512 KiB), tx 2^16 words (256 KiB) |
| Events | counter increases, sent as event packets at most every 100 us; never lost, never blocking data |
| USB crate | nusb (pure Rust usbfs, many transfers in flight, zero-copy buffers) |

## FPGA

```text
 host <-USB-> FX3 <-GPIF-> fx3_pads, fx3_master
   thread 0 tx      -> tx ring  -> tx_deframer -> cdc_fifo -> sample_domain -> DAC
   thread 1 rx      <- rx ring  <- rx_framer   <- cdc_fifo <- sample_domain <- ADC
   thread 2 command -> cmd fifo -> command -> regs, spi_master (AD9361, ADF4001)
   thread 3 result  <- packet_mux <- result fifo (command), event fifo (events)
```

- **fx3_master**: master of the FX3 slave-FIFO bus, one FX3 buffer (one
  packet) per visit, round robin over the four threads.
- **rx_framer**: sample times into rx packets, both channels
  sample-interleaved; drops a packet that does not fit the ring, counts it,
  flags the next; stream start (now or timed), count, stop. Refuses a
  start it could not keep up with (sc16, two channels, 1R1T: 122.9 M
  words/s against one word per bus cycle). When the sample path is lost
  it abandons the packet in progress (the ring's write pointer goes back)
  and closes the stream with a header-only END_OF_BURST (OVERFLOW if a
  packet was abandoned; a timed start not yet reached sends nothing): no
  sample time the radio did not deliver reaches the host.
- **tx_deframer**: tx packets into sample times (the inverse of
  rx_framer); checks every header, the sequence within a burst. A
  sample-path reset ends its burst too, so nothing of a burst plays after
  the clock comes back.
- **sample_domain**: everything on the sample clock: the 64-bit time
  counter, the rx source (radio, pattern, tx loopback), tx bursts played at
  their time or at once; 0 to the DAC when idle and in an underflow gap.
- **command**: executes a command packet's operations (WRITE, READ, SPI,
  WAIT, POLL), one result per operation.
- **regs**: the register map, all on the always-running bus clock.
- **events**: counter increases into event packets.
- **Benches**: one file per module in fpga/tests, each case stating the
  result it must give (`fpga/tests/run.sh`, 102 cases). Cases run JOBS at
  a time (default: the CPU count), longest first, so each has a CPU and
  LIMIT, the wall-clock seconds per case (default 1500), bounds the
  design's cost rather than the host's load: it is the longest case's CPU
  time (tb_b210, 756 CPU-s measured) with 2x to spare. The suite is ~2200
  CPU-s in all: 912 s wall on 4 jobs, bounded by tb_b210. On a slower CPU
  or a busy host raise LIMIT. Every bench fails fast: its
  first error prints `FAIL: first error ...` and `RESULT: FAIL` and ends the
  run (`PLUSARGS=+FAIL_ALL fpga/tests/run.sh` runs to the end and counts
  every error). A bench that cannot fail is not a test: gray_sync's case
  also sends the *binary* counter through a 2 ns skew between its low bits,
  which the bench must catch (874 errors when run to the end with
  +FAIL_ALL) and the Gray code must survive. It starts the counter with the low bit of every 16-bit
  chunk set, because from zero every cross-chunk parity is zero and a
  broken parity stage is invisible (found by the mutation campaign).
- **The build's record** is build/fpga/NAME.txt (`b210.txt` by default;
  no record of the current tree exists until its next build): the image
  hash, the commit (a dirty tree is marked), the tool and chipdb hashes,
  the CDC lint's verdict, and the timing sign-off: Fmax per clock against
  its constraint and the two crossing bounds. A timing claim cites it, never a log in
  build/fpga/logs/, which an earlier attempt may have left. Its `protocol`,
  `build` and `commit` lines are the identity the image reports, from the
  parameters the build passed; `image::FpgaImage::open` checks the image's
  SHA-256 and protocol against them before a load, `Board::load` the
  identity after (a record older than the build and commit lines is checked
  for what it has).

Clocks (`b210.v`): one MMCM from the 40 MHz reference, VCO 1200 MHz:
bus clock 100 MHz, IFCLK 100 MHz lagging it by 66 steps of 45 / 12
degrees, and 200 MHz for the IDELAYCTRL (its reset held past lock,
DS182 >= 52 ns). The sample clock is the AD9361's own DATA_CLK (61.44 MHz
in both modes: 2 x 30.72 or 1 x 61.44 MS/s), taken through one BUFG; the
sample domain runs on it, one sample every period (1R1T) or every other
period (2R2T, the strobe). The bus clock counts DATA_CLK edges to see it
alive; the rate register differences a strobe counter that nothing resets
or sets (not the time, which jumps at a set). The sample domain is held in
reset until DATA_CLK runs. A time set is a handshake: 0x014 copies the
value at the write it accepts, accepts none while one is pending or the
sample path is in reset, and a sample-path reset cancels a pending one.

Clock-domain crossings are checked on the synthesised netlist, not by
reading the RTL: `scripts/cdc_lint.py` (run by `scripts/build.sh` after
synthesis) follows every flop whose clock differs from its source's and
accepts it only as an entry of `fpga/crossings.txt`: a two-flop
synchroniser fed by one register (nothing combinational, no SRL), a reset
pin, or a bundle whose sources are all named (held stable by a
handshake). An unlisted crossing or a stale entry fails the build. It also
fails a multi-bit register that loads from a reset asserted from another
clock and is not reset by it: srst rises at any moment of DATA_CLK, and
an event counter that loaded from it could take a half-done increment, so
each counter adds a one-bit event register instead. Its own negative
controls (`scripts/test_cdc_lint.py`, tiny hand-made netlists) run first.
Every packet_fifo also checks its writer's promise in simulation (at most
depth - MAX words in at a packet's first word, no packet over MAX) and
ends the bench with a FAIL if it is broken, in every bench.

Formal proofs (`scripts/formal.sh`, SymbiYosys, fpga/formal; run with
Yosys 0.72+120, which the synthesis image does not carry: the script's
header says how to add sby and a solver). A proof holds for the
parameters it was run at, and only those:

| Module | Proved | Parameters | Engine | Shipped instances |
| --- | --- | --- | --- | --- |
| gray_sync | b = gray2bin(input 4 clocks earlier), every input sequence | W = 16, W = 64 | k-induction (smtbmc, yices), depth 6 | W = 64 (now), W = 16 (counters): proved |
| cdc_fifo | never over DEPTH entries; no read of nothing; the k-th entry written is the k-th read, unchanged; under every ratio and phase of two free clocks, reset as b210 gives it | W = 2, AW = 2 | PDR (abc pdr), unbounded | W = 112 / 116, AW = 4: not proved |
| packet_fifo | no word lost (a slot for every word of a writer that keeps the contract: w_room at a packet's first word, at most MAX words, cancel anywhere); r_avail never withdrawn, steady inside a packet | (AW, MAX) = (3, 8), (3, 5), (4, 11), (3, 4), (4, 4) | PDR, unbounded | (16, 4096), (17, 4096), (9, 256) x 2, (7, 32): not proved |

Each module also has a cover task (smtbmc: depth 6, 80 and 40), which
reaches every cover statement, so no proof holds vacuously. After the
proofs, `scripts/formal.sh` runs each one's negative control, one
deliberate error in a copy of the sources under build/formal/neg, and
requires it to FAIL: gray_sync claimed at latency 3 (k-induction fails
in the base case), cdc_fifo's full test by the binary rule on Gray
pointers (PDR: a counterexample at frame 19), packet_fifo with the ROOM
rule it had before this change (BMC depth 12 at (3, 8): the no-loss
assertion fails).

- The shipped widths and depths are not among the proved ones, except
  gray_sync's. What carries over is an argument, not a proof. The FIFOs'
  data are stored and passed on, never inspected (data independence:
  tracking one entry with 2 data bits stands for any width). Their logic
  is the same at every AW: pointers modulo 2^(AW+1), Gray-coded in
  cdc_fifo. packet_fifo's MAX enters only through ROOM, and the
  parameter sets take each branch of its rule: depth = MAX, MAX < depth <
  2 MAX, depth = 2 MAX, depth > 2 MAX. The shipped instances are all in
  the last two classes.
- PDR's run time depends heavily on the host's load: (4, 11) took 4:20
  alone at load ~115 and 18:35 beside the other tasks; a first attempt at
  load ~300 was stopped unproved after 60 minutes.
- Not proved: packet_fifo's word order and data (the bench checks them);
  a writer that checks w_room with one word of its previous packet still
  in flight, as rx_framer and command do (safe while depth >= 2 MAX; the
  simulation check in packet_fifo covers it in every bench).

Sources:

```text
fpga/
  b210.xdc          pins and clocks
  rtl/
    b210.v          top: clocks, resets, wiring, LEDs
    fx3_pads.v      FX3 pad registers in the I/O blocks
    fx3_master.v    FX3 slave-FIFO bus master, one buffer per visit
    packet_fifo.v   FIFO of whole packets: rings, command, result, event FIFOs
    packet_mux.v    results and events onto one IN thread
    tx_deframer.v   tx packets -> sample times
    rx_framer.v     sample times -> rx packets
    cdc_fifo.v      sample times across bus clock <-> sample clock
    gray_sync.v     Gray-coded counters to the bus clock
    sample_domain.v the sample clock side: time, rx source, tx bursts
    command.v       executes command packets
    regs.v          the register map
    spi_master.v    AD9361 and ADF4001 SPI
    events.v        event packets from counters
    ad9361_io.v     the AD9361 data port: DATA_CLK through one BUFG, the
                    sample strobe, rx/tx words, frames, FB_CLK (RX_IDELAY taps)
    protocol.vh     packet constants (PROTOCOL.md 2), the protocol version
  tests/            tb_<block>.v per block, tb_b210.v end to end, device
                    models (FX3, SPI, AD9361 port), run.sh
  formal/           SymbiYosys proofs: NAME.sby + NAME_props.sv for
                    gray_sync, cdc_fifo, packet_fifo (scripts/formal.sh)
  crossings.txt     every clock-domain crossing the netlist may have
                    (scripts/cdc_lint.py)
```

## Rust crate (`host/b210`)

```text
src/
  lib.rs          the crate
  board.rs        the board's life as types: Board (the link checked), Radio (the AD9361 up), Rx and Tx, each closing what it opened
  proto.rs        PROTOCOL.md: headers, S(L) and the packet splitter, sc12/sc16 packing, operations, results, events, the bus limit
  usb.rs          the FX3's boot and vendor requests (firmware, FPGA load, GPIF reset), the transport (nusb, or the tests' fake), the link check (SuperSpeed), the four endpoints, commands one at a time (result and events from EP8), drain, real-time priority
  regs.rs         register addresses and fields (PROTOCOL.md 6), typed reads (time, counters, health)
  stream.rs       the rx stream from START to END_OF_BURST, the checker of every packet, tx bursts closed on any error, SIGINT
  config.rs       the TOML schema, its limits, and the ordered operations from one state to another
  device.rs       the AD9361 on the board: its Bus over the FPGA's operations (a failed command never resent), the RESETB bring-up, a configuration applied, down after any error, the transmitter muted
  fake.rs         tests only: the FX3 and the FPGA as a model (registers, rx_ctrl, the AD9361's registers and PLL locks) with faults injected
  ad9361/         the AD9361 driver over a Bus of SPI, WAIT, POLL, and the chip's limits (mod.rs), its steps by subject (sequence.rs, clocks.rs, synth.rs, gain.rs, filters.rs, cal.rs), UHD's tables (tables.rs), what a configuration sets as register words and its readback (target.rs), the status registers and polls in words (diag.rs), a recording Bus for tests (mock.rs)
  units.rs        the typed quantities: whole hertz, rates, bandwidths, gain index, attenuation, channels, each built only in its range
  sample.rs       the converter's 12-bit codes, I/Q pairs of them, and the channels a stream carries
  prbs.rs         the AD9361's BIST pseudo-random sequence, checked against what the chip must have sent
  image.rs        an FPGA image and its build record: the SHA-256 and protocol checked before a load, the identity after
  dsp.rs          spectra: window, scaling, Welch averaging, dBFS; the coherent test tone
  capture.rs      one channel of I/Q on disk (i16 interleaved), per-channel files, their SigMF metadata
  quality.rs      signal quality: level, DC, I/Q balance, SNR, SINAD, SFDR, ENOB, findings
  setup.rs        what a tool runs with besides its configuration: which board (two refused unless one is named), the depth, the board's profile (its data port delays), the firmware's path, each with where it came from (flag, environment, default)
  bin/b210.rs     binary `b210`: load, state, read, write, monitor, rx-test, loop-test, capture
  bin/b210-plot.rs binary `b210-plot`: a capture's report, spectrum, waterfall, time, histogram, constellation in the terminal, and as PNG images (`--png`, with `--sheet` composing them into one image)
  bin/b210-live.rs binary `b210-live`: the rx stream as a live spectrum and waterfall in the terminal, every sample analysed
  bin/b210-radio.rs binary `b210-radio`: the AD9361 from a configuration file (id, apply, peek, reset)
tests/ad9361_golden.rs   the driver against UHD's C++ traces
examples/config.toml     every configuration key
examples/stream.rs       the minimal end-to-end client: bring-up, apply, stream, Check
examples/rf_tone.rs      the duplex client: a tone through the RF TX port, measured on rx
examples/amateur/        receive windows: the 2 m band, the ISS on 2 m and 70 cm
examples/cellular/       receive windows: mobile-network downlinks band by band, and their decoding
```

### Lifecycle

The board's states are values (`board.rs`); each exists only once the
hardware has confirmed it, and each closes what it opened when dropped,
on the way out of an error or a panic as on success.

```text
  usb::on_bus()      Bootloader (the token that loads the FX3 firmware),
                     Running or Absent
  Board::open_unidentified
                     USB 3 checked: SuperSpeed and 1024-byte packets, else
                     refused before anything is sent (a USB 2 port gives
                     512-byte packets, and the protocol's sizes do not hold);
                     raw register access only
    .identify() / .load(image)
                 ->  Board<Identified>: this project's image, this host's
                     protocol (Board::open does both steps), or the
                     unidentified board back with the error
    .bring_up(cfg) -> Radio: RESETB, product id, init (every calibration),
                     cfg applied; on an error the chip held in reset and
                     the identified board back
      .apply(cfg)    only the differences; recorded once the chip answered
      drop           the transmitter muted (tx attenuation at maximum)
    .rx()            Rx, from a Board (the CLI: b210-radio configured the
                     chip in another process) or from a Radio
      .stream()  ->  RxStream: one command sets source, packet size, count,
                     reads the counters and the time, writes START
        .run()       confirmed by the first packet (START_OF_BURST, sequence
                     0, not before the START's time); STOP when the consumer
                     or SIGINT asks; read to the END_OF_BURST
        drop         STOP if not sent, the endpoint read out (bounded),
                     every transfer collected: the next stream starts idle
    .split()         Rx and Tx from a Radio, which mutes on drop
                     (split_unowned from a Board: nothing mutes); Tx::send
                     closes a broken or cut-short burst with a header-only
                     END_OF_BURST
```

- What the driver remembers (the requested LO, rate, ADC clock: the skips
  that avoid rewriting the same value) is recorded only after the chip
  confirmed it; any error forgets it. A PLL that did not lock is tuned
  again by the next request for the same frequency, never reported as set.
- Any AD9361 error leaves the radio down: the next `apply` starts from the
  RESETB pulse, not from a state half written.
- A command packet with no result may or may not have run: it is never
  sent again, and the error names the operations lost.
- A stream left running by a process that died is stopped and read to its
  END_OF_BURST before the next START and before any AD9361 reset; its
  packets, and a stopped stream's leftovers, are counted as stale, not as
  data. Before a reset this is not optional: a reset ends the stream, but
  a stream whose ring nobody read has no room for its END_OF_BURST (the
  ring keeps one whole packet's room), and the FPGA holds the sample path
  in reset until the stream has closed: the rate reads 0 and nothing
  streams.
- Ctrl-C (SIGINT) sets one flag that the stream checks between packets: it
  ends the stream through the same STOP as its time running out, and the
  capture's files are closed whole. The handler stays installed: one
  Ctrl-C can arrive twice (`timeout -s INT` signals the process and its
  group; a user presses twice), and only the third ends the process at
  once.

## Code standard (Rust and Verilog alike)

- Each module's header says what it computes, in mathematics with units:
  the formula, its domain, the invariant it keeps.
- No unexplained constant: every number is derived in a comment or named
  from a datasheet section (UG-570/UG-671 page, FX3 firmware line) or a
  board measurement with its conditions.
- Every stated property has a test that would fail without it, and a
  negative control where a check could pass vacuously.
- One name per concept across FPGA, protocol, Rust and docs (rx/tx,
  start/stop, time in ticks, lost in samples).
- Nothing kept "for later": unused types, options and code paths go.
- Documentation lives in the code (module headers, comments), PROTOCOL.md
  and this file; nothing else.

## Measured on the board

Each entry is a property the code relies on and the measurement behind it.

### Transport

- The pattern stream is lossless at 2 x 30.72 MS/s (sc12 and sc16) and at
  1 x 61.44 MS/s, and the full-duplex loopback returns every sample at its
  tick (`b210 rx-test`, `b210 loop-test`).
- Soak, 2 x 30.72 MS/s sc12: 300 s of the pattern is 9,212,807,912 sample
  times, 0 lost, every counter 0; 120 s of the full-duplex loopback is
  3,686,400,000 samples back at exactly their ticks; a 30 s radio capture
  keeps 918,449,400 sample times per channel, 0 lost. The radio floor and
  RX IQ tracking are unchanged across it.
- A tx packet with samples but neither START_OF_BURST nor an open burst is
  malformed (PROTOCOL.md 3.3): playing it left the sample side in a burst
  the deframer could not end.
- Mixed channel counts work: 2 rx + 1 tx at 30.72 MS/s applies in 2R2T,
  streams clean, and a 1-channel tx burst loops back exact (153.6 M
  samples). A one-channel direction is channel 0: `ch1` alone is rejected.
- 20 ms of transfers in flight (`usb::DEPTH_MS_DEFAULT`, the most the stock
  16 MiB usbfs limit holds). On a host at load 100 .. 170 and swapping, 2 s
  at 61.44 MS/s into memory was whole in 98 of 100 runs at 20 ms and 86 of
  100 at 8 ms (interleaved). Timed per transfer, the rx thread waits
  4 .. 20 ms for a completion a few times a capture; what remains past
  20 ms are stretches of 20 .. 90 ms in which the thread, real-time, is
  neither running nor runnable: the host's, and no queue depth bounds them
 .
- nusb's event thread, which delivers every completion, inherits its
  opener's scheduling, so `usb::open` opens from a real-time thread. In
  captures it made no measurable difference (26 of 30 whole without, 23
  of 30 with); it stays because the stream's real-time threads wait on it.

### The AD9361's pins

- The chip's BIST tone (fs/32, -6.02 dBFS) reads SNR 67.9 dB, ENOB 11.70
  on both channels in both modes; the 12-bit limit at that level is
  68.0 dB, so the pin capture is bit exact (`b210-radio test CONFIG tone`).
- The BIST PRBS is checked bit by bit (`prbs.rs`: taps {2,3,5..16}, each
  data line obeys s[n] = s[n-2]^...^s[n-16]): 110,320,320 bits at
  2 x 30.72 MS/s and 110,276,672 at 1 x 61.44 MS/s, 0 mismatches. A
  one-channel read of a 2R2T stream also passes (a maximal-length sequence
  decimated by 2 is itself, shifted), so that is no error detector.
- The rx eye (`b210-radio scan`: the PRBS at every clock/data delay) is
  clock 0, data 4 .. 15 in both modes. UHD's 0xF sat one 0.24 ns step from
  the failing edge; the shipped value is the midpoint 0x9 (ADI AN-1441),
  1.44 and 1.68 ns from the edges: 1,216,224,240 bits, 0 mismatches. It is
  one of the golden test's exceptions (`init_rx_delay`). Points at the
  window's edge pass or fail by chance at a short dwell (146 .. 149 of 256
  at 0.02 s a point), so the tool prints the bits a point. These delays
  were measured on one board: the scan prints another unit's as a profile
  line (`--profile`, `B210_PROFILE`; `setup::BoardProfile`), the middle of
  its longest passing run, which every bring-up then sets.

### Configuration

- The incremental plan was checked on the chip: apply B from A, then read
  every register 0x000 .. 0x2FF, against a fresh apply of B. The one real
  difference was 0x169: the TX quadrature calibration of the chains step
  leaves RX IQ tracking off. The plan re-enables it after every chains
  change with rx on: image rejection 49.3 dB off, 78.9 .. 93.2 dB on. A
  driver test pins the calibration's 0xC0, a device test the plan's 0xCF.
  What else differs is the disabled direction's gain, TIA and filter
  values, the TX VCO divider with TX off, calibration scratch and
  readback, and the LO fractional word by one LSB (4.8 Hz) after a rate
  change.
- The rx gain index runs 0 .. 76 at every band. ADI's per-band maximum
  (73 / 71 / 62 dB) is not a clamp: at 2.45 GHz the floor rose 5.3 dB from
  index 70 to 76. UHD clamps at 76 only, and so does the driver.
- The gain is 1:1 on a signal (a station rose 65 dB for 70 dB), but the
  chip has its own output floor: an empty channel is -62 dBFS rms for
  every index 0 .. 40 (1 x 30.72 MS/s, 20 MHz filter), then follows the
  input at 0.9 dB a step. It is inside the chip: the same at 1.5 and
  2.45 GHz, 2.8 dB for a bandwidth of 2 -> 30 MHz (thermal noise would
  move 11.8), 1.4 dB for 30.72 -> 3.84 MS/s; not the gain table and not
  the IQ tracking. So below about 45 dB the index buys headroom, not
  sensitivity. That is ~10 effective bits through the analog path against
  11.7 through the digital one, an open number: ADI specifies no ENOB for
  the sigma-delta ADC (EngineerZone 80646).
- Both ports receive, and differ by band (ch1 8 dB hotter at 100 MHz, ch0
  6.4 dB hotter at 2.45 GHz): coupling, not the data path.
- The TX RF path (`examples/rf_tone.rs`): a +1 MHz tone at -10 dBFS and
  full tx gain arrives at +1.000 MHz (the two LOs agree within a
  1.875 kHz bin) and follows the rx gain at 0.91 .. 0.96 dB per dB over
  20 .. 70. A burst needs a 0.3 s lead: 0.1 s underflowed the tx ring.

### Capture

- A clipped ADC is refused (exit 1) at 1e-6 of the I/Q values or more
  (`quality::CLIP_REFUSE`); below that the note says "isolated" and the
  capture is kept, without gain advice (one rail code in 1.84 G values
  once advised a 47 dB cut). The FM band at 70 dB exits 1 (9.7 % / 11.4 %
  clipped), at 30 dB exits 0.
- The refusal is the ADC's alone. A digital source spans the code range by
  construction and is checked bit for bit: the pattern (0.0488 % at the
  rails) and a 0 dBFS tone (1.92 %) exit 0.
- The test tone's conjugate channel clamps to +2047: -(-2048) wraps on the
  wire (216,090 mismatched values at 0 dBFS before).
- A stream that lost sample times is a splice and is not analysed.
  `capture` says whether the FPGA announced the drop (OVERFLOW headers:
  the host fell behind) or not (the data path lost it), writes the count
  into the SigMF metadata (`b210:lost`) and exits 1; `b210-plot` marks such a file SPLICE.
- A capture is `seconds x rate` sample times counted from its first
  packet, not a stretch of wall time: the stream's start (the endpoint
  flush alone waited up to 100 ms) otherwise shortens the record. 0.1 s at
  61.44 MS/s kept 16,368 of 6,144,000 sample times by the clock, and
  keeps exactly 6,144,000 now.
- The rate in the metadata is the median of 7 one-millisecond windows
  (`board::sample_rate`). One window read 61,441 kS/s for 61.44 MS/s:
  16 ppm wrong in every frequency computed from the file.
- The disk never stops the radio. The rx loop queues up to 1 GiB of
  packets for the file writer (4.4 s at the highest rate) and reuses the
  written buffers, so it allocates only while the queue grows. With the
  file stalled for 2 s during a 4 s capture at 61.44 MS/s: a 67 MB queue
  lost 92.6 M sample times, 1 GiB with fresh buffers 4.9 .. 6.3 M, 1 GiB
  with reused buffers 0 (3 of 3). A disk that stays slower than the
  stream needs a capture that fits the queue, or a file in memory
  (`--out /dev/shm/...`).
- The queue's buffers are made and touched before the stream starts (as
  many as the capture needs, up to the 1 GiB). Taking them as the queue
  grew, on a host short of memory, stalled the rx callback 27 .. 146 ms in
  8 of the 13 lost captures of 90; with them made first, no callback took
  more than 0.1 ms.
- The rx loop copies nothing for the writer: the callback gets the loop's
  own unpacked buffer and swaps a written one in. With other jobs taking
  the memory bandwidth every copy ran 10x slower and the thread, busy 1.9
  .. 3.2 s of a 2 s capture, fell behind with no wait over 4 ms (5 losses
  of 40). Interleaved, 20 ms deep: 40 of 40 whole with the swap, 39 of 40
  with the copy; pattern and loopback at 15.36 MS/s, 6 of 6 with every
  value right.
- The file is analysed in bounded memory (`quality::analyze_file`): a 30 s
  2 x 30.72 MS/s capture (3.7 GB a channel) peaks at 9.9 MB RSS, and a
  test requires the file path's report to equal the in-memory one.
  `b210-plot` reads only the selected interval.
- `b210-plot --png PREFIX --sheet` composes the views into one image with
  no font and no dependency: the fixed layout is the caption.

### Analysis (`quality.rs`)

- A spur is a peak 10 dB over the floor (`SPUR_DB`): with 64 averaged
  segments the largest noise bin already sits 4 .. 5 dB over the median.
- A tone's mirror is measured only where its main lobe is clear of the
  tone's and of DC's; otherwise the report says "mirror not measurable"
  (a tone 9.4 bins from DC with a DC offset read as a -17.5 dBc mirror).
  On the board: 70.8 kHz is not measurable, 1.2342 MHz reads -99.4 dBc.
  The kind is `Mirror`, not `Image`: an I/Q image and a real signal there
  cannot be told apart in one capture; the LO-shift test decides.
- The level carries the longest clipped run, counted per sample time: a
  burst edge and a one-sample excursion differ.
- IMPULSIVE is a crest factor over 20 dB without clipping (noise is
  10 .. 12 dB; acoustics uses 15 dB, which a modulated carrier exceeds).
- Window and metrics follow IEEE 1241-2010 8.8.1.2: 7-term
  Blackman-Harris, ENOB = (SINAD - 1.76 - tone dBFS) / 6.02, harmonics
  folded like the signal. One tone read at 1024 .. 16384 points and three
  offsets gives the same frequency (a bin), level (0.05 dB) and SNR (2 dB).
- No internal spur: with the LO stepped over 2.40 .. 2.50 GHz (21
  captures) the floor stays within 0.9 dB (-133.4 .. -134.3 dBFS/Hz) and
  nothing stands 10 dB over it. A strong tx tone on air shows spurs at
  -32.6 .. -35.5 dBc and a mirror at -34.8 dBc; with the transmitter off
  they are gone, and the digital path measures 70 .. 93 dBc, so they are
  the transmitter's spectrum, not the receiver's or the analysis's.
- Tone figures (SNR, SFDR) mean nothing in a crowded band; the SEVERAL
  COMPONENTS finding says so.

## Live view (`b210-live`), measured

On the board at 1 x 61.44 MS/s, sc12, on a 32-core host:

- The DC removal hides a signal on the LO: a narrow 2 m carrier is absent
  with the LO on it and 7 dB over the floor (117 Hz bins) with the LO at
  149 MHz. So the view moves digitally and a retune puts the LO aside of
  the view's centre.
- The FFT's butterflies as equal slices, with twiddles and window computed
  once per size (`dsp::Plan`): 16384 points went from 76 to 112 MS/s a core
  (loop alone), bit-identical output. The transform is checked against
  its definition, a direct DFT in f64, at every size up to 2048 points
  (`dsp` tests).
- With the device opened from a real-time thread (Transport), the default
  view lost samples in 0 of 15 runs on a loaded host, 2 of 15 before:
  suggestive, not proof.
- 2^20-point FFTs overran the rx ring before that loop change; 2^19 is the
  limit offered.
- `rx_cdc_lost` (and OVERFLOW with it) moves during an apply, with no stream
  running, and the rate register can read wrong in the window it falls into
  (114.689 and 49.152 for 61.44 MS/s): counters are compared around one
  stream, and `board::settled_rate` waits for the configured rate.

## Not built

- tx stream-control registers (tx packets describe themselves).
- AT (opcode 6) and result status 2: reserved in PROTOCOL.md 4.
- Results carrying the tick an operation took effect.
- PPS: time set at the next PPS, the time of the last PPS.
- Antenna switches follow a stream (ATR): they are driven to UHD's off
  state 1010_0101 and the PA enables stay low; switching per state is not
  built (no configuration key until it is).

## Mutation campaign

`scripts/mutate.sh` (378 mutants: an operator swapped, a bit operation
changed, a shift reversed, a constant flipped, one place at a time; comments
skipped) runs the benches that read the mutated file. Measured on this tree:
**366 of 378 killed (96.8 %)**, 0 build errors. The 12 survivors, each read
and classified:

- 8 in `ad9361_io.v`: the IDELAYE2's control inputs (DATAIN, C, CE, INC, LD,
  LDPIPEEN, CINVCTRL, REGRST) inverted. With `IDELAY_TYPE("FIXED")` and
  `DELAY_SRC("IDATAIN")` the primitive uses none of them, and the bench's
  IDELAYE2 model models only IDATAIN -> DATAOUT, so the change cannot show.
  REGRST is not modelled at all; that is a limit of the model, noted.
- `rx_framer.v` `if (state == START) acc <= 0` inverted: `acc` is assigned
  again later in the same always block whenever `in_body` (state == BODY),
  which overrides it there; in the other states the value is unused.
- `spi_master.v` the bit shifted into the SPI word after the last bit of a
  24-bit frame: it would reach the output 22 shifts later, past the frame.
- `tx_deframer.v` the EOB-only entry's `!s_valid || !s_full` made `&&`:
  when a previous entry is consumed in the same cycle, the entry is emitted
  one cycle later - latency only.
- `command.v` `hw != 0 || w_room` made `hw == 0 || w_room`: after the first
  header word the room was already reserved for the whole result, so the
  change can only delay a header word while the host is not draining, never
  reorder or corrupt it.

## Risks

- Full duplex sc12 is 92 % of the 400 MB/s bus. On a host loaded by other
  work (load 90 on 64 threads) 2 x 30.72 MS/s lost sample times in most 2 s
  runs, to memory as to disk, while 1 x 61.44 MS/s (46 % of the bus) lost
  none.
- Ring size against host service gaps: rx_hwm / tx_hwm (PROTOCOL.md 6)
  measure the margin.
