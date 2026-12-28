# Cellular downlinks

A base station broadcasts who it is, unencrypted and without pause, so that
a phone that knows nothing can find it. These configurations put a band's
downlink in one receive window: to watch it, to capture it, and to decode
that broadcast from the capture. Every file is receive-only. The antenna
goes on **RX2**.

## The files

| File | Band | Downlink, MHz | LO, MHz | On the air |
| --- | --- | --- | --- | --- |
| `b28.toml` | 28, n28 | 758 .. 788 | 773 | LTE, NR |
| `b20.toml` | 20 | 791 .. 821 | 806 | LTE |
| `b8.toml` | 8 | 925 .. 960 | 942.5 | GSM, UMTS, LTE |
| `b3.toml` | 3 | 1805 .. 1880 | 1842.5 | LTE, GSM |
| `b1.toml` | 1 | 2110 .. 2170 | 2140 | UMTS, LTE, NR |
| `b7.toml` | 7 | 2620 .. 2690 | 2655 | LTE |
| `b38.toml` | 38, n38 | 2570 .. 2620 | 2600 | NR or LTE, TDD |
| `n78.toml` | n78 | 3300 .. 3800 | 3600 | NR, TDD |
| `carrier.toml` | | | a carrier's centre | one LTE carrier at LTE's own rate |

A band file is one channel at 61.44 MS/s behind the 56 MHz filter: the
widest window the AD9361 gives, flat over LO +- 28 MHz. Bands 3, 7 and n78
are wider than that; each file says which `lo_hz` reaches the rest. The
bands are Europe's. Which operator and which technology sits where inside
one is national (the regulator publishes the blocks), and the window shows
it. Another band is a copy with its own `lo_hz`.

## Watch

```sh
b210-live host/b210/examples/cellular/b20.toml
b210-live host/b210/examples/cellular/b8.toml --center-hz 950e6 --span-hz 600e3      # one GSM channel (n = 75)
b210-live host/b210/examples/cellular/b1.toml --seconds 3 > b1.txt                   # no terminal: one mean picture
```

**Gain** is the one number to find, per band and per place. In a 56 MHz
window the ADC sees the sum of every carrier, so near a base station the
limit is clipping, not noise: raise the gain (up arrow) until the header
says `CLIPPING`, then go 6 dB down (12 dB on TDD, whose bursts a short
look can miss). Past about 20 dB of band over floor more gain buys
nothing: cells sharing the carrier, not the receiver, limit a decoder.
Still clipping at gain 0 means the port is near its +2.5 dBm limit: use an
attenuator.

What the picture says, before any decoder:

- **LTE** is a flat block 4.5, 9, 13.5 or 18 MHz wide (a 5, 10, 15 or
  20 MHz carrier: 15 kHz subcarriers, a tenth left as guard). Its centre
  1.08 MHz carries the synchronisation signals and the MIB and never goes
  quiet.
- **GSM** is 200 kHz carriers at 935 + 0.2 n MHz (band 8, n = 1 .. 124) and
  1805.2 + 0.2 (n - 512) MHz (band 3). The carrier with the broadcast
  channel sends every timeslot at one power, so it is the one that does not
  flicker in the waterfall.
- **UMTS** is a rounded block about 4 MHz wide (3.84 Mchip/s), level whatever
  the load.
- **NR** shows its SSB: a block 3.6 MHz wide (15 kHz subcarriers, below
  3 GHz) or 7.2 MHz (30 kHz, n78) that keeps its level while the carrier
  around it follows the load. It need not be at the carrier's centre.

**The receiver's clock, from a GSM tower.** The frequency-correction burst
is a pure tone 67.708 kHz (1625/24) above its carrier, five times per
235 ms, and a base station is within 0.05 ppm. On a broadcast carrier f:

```sh
b210-live host/b210/examples/cellular/b8.toml --center-hz 950.0677e6 --span-hz 100e3 --fft 65536   # f = 950 MHz: use one you see
```

The tone is the spike on the hump; `p` centres it and the header reads its
frequency. (measured - f - 67 708 Hz) / f is the board's clock error. The
TCXO runs free, so that one number, in ppm, holds on every band at one
moment. Within a recording it holds: frame timing from base stations through
recordings of 4 to 42 s is a straight line to a few nanoseconds (at most
0.006 ppm of change). Between recordings it moves: on one board, between
night and the next day's noon, by 0.008 to 0.015 ppm (depending on which
cells measure it; the cells of one recording disagree by 0.01). Measure it
on every recording.

**A TDD frame** is shorter than a waterfall line, so it needs a capture:

```sh
b210-radio apply host/b210/examples/cellular/n78.toml
b210 capture --channels 1 --seconds 0.2 --out /tmp/n78.raw
b210-plot /tmp/n78_ch0.raw --view report,time --span 20e-3 --width 200     # downlink slots are the tall bursts
```

What to expect: Europe's 3.4 .. 3.8 GHz networks share one of two frames
(ECC/REC/(20)03), in 0.5 ms slots: `DDDSU` every 2.5 ms or `DDDSUUDDDD`
every 5 ms, the special slot S starting with downlink symbols (10, 6 or
4 of 14). The recommendation puts every frame's start on the UTC second
(+-1.5 us), so that neighbouring networks switch together and their gaps
line up. A capture without a microsecond time reference sees only the
second part: in one, two networks' carriers stopped and resumed in the
same 18 us step. SIB1 of a non-standalone cell
does not say which: the power does. An idle downlink slot is as empty as
an uplink one (NR has no always-on reference signal), so look at the
busiest of many frames, and date the slots by the SSB, not the capture's
first sample.

## Capture

```sh
b210-radio apply host/b210/examples/cellular/b20.toml
b210 capture --channels 1 --seconds 3 --out /tmp/b20.raw                   # 246 MB a second
b210-plot /tmp/b20_ch0.raw --view report,spectrum
b210-plot /tmp/b20_ch0.raw --view spectrum --lo -15e6 --hi -5e6            # 791 .. 801 MHz, as offsets from the LO
```

The file is little-endian i16 I, Q pairs, each 12-bit code (-2048 .. 2047)
shifted left by 4 (SigMF's `ci16_le`); its `.sigmf-meta` has the rate, the
LO read back and `core:datetime`, the UTC of the first sample by the host
clock (from the first packet's arrival: milliseconds late). `b210 capture` refuses a clipped ADC and a stream that lost sample
times (exit 1), so a capture that exists is whole. On a host loaded with
other work a stream can still lose sample times now and then: take it
again.

A band window is 246 MB every second. The writer may fall 1 GiB behind
the radio, so a capture up to 4 s is whole however slow the disk; a longer
one on a disk busy with other work belongs in memory first
(`--out /dev/shm/b20.raw`, then move it).

How long: LTE repeats its MIB every 10 ms and SIB1 every 20 ms, the other
SIBs every 80 .. 640 ms; UMTS sends its neighbour list in up to 13
segments every 0.64 .. 1.28 s; GSM cycles its System Information in 1.9 s
(8 x 51 frames) and some messages take turns in one slot of the cycle; NR
repeats its SSB every 20 ms. 3 s holds an LTE band's broadcast, 4 s
UMTS's, 8 s four GSM cycles, 1 s every beam's MIB.

Except the slow lists. GSM's SI2quater (where a phone goes next: the UMTS
scrambling codes and LTE carriers with their priorities and thresholds)
comes in up to 16 parts, one per 1.9 .. 3.8 s as it takes turns in its
slot: a cell sending 10 parts needs about 40 s. A weak UMTS cell's 13
segment neighbour list completes only over many repetitions. For those,
record long but narrow: a rate that covers just the carriers wanted
(15.36 MS/s holds 75 GSM channels at 61 MB/s; 7.68 MS/s one UMTS carrier),
so 40 s stays a few GB and within what the writer keeps up with.

## Decode

| | Finding the cell | What it says of itself | Where |
| --- | --- | --- | --- |
| GSM | FCCH tone; SCH: colour code, frame number | BCCH System Information: country, network, area, cell id, neighbours | timeslot 0 of the broadcast carrier |
| UMTS | P-SCH, S-SCH, CPICH: scrambling code | BCH: MIB and SIBs | P-CCPCH, the whole carrier |
| LTE | PSS, SSS: cell id; PBCH: MIB (width, frame number) | SIB1: network, tracking area, cell id; SIB2 ..: access, neighbours | MIB: the centre 1.08 MHz; SIBs: the whole carrier, SI-RNTI FFFF |
| LTE-M | the LTE cell's PSS, SSS and MIB (SIB1-BR's size and repetitions) | SIB1-BR: SIB1 plus coverage enhancement; SI messages: access (CE levels, repetitions), neighbours | 6 PRB (a narrowband), hopping on a schedule the MIB and cell id fix: no control channel |
| NR | SSB: PSS, SSS, PBCH: MIB | SIB1 | SSB: 240 subcarriers on the sync raster |
| NB-IoT | NPSS (one for every cell): timing; NSSS: cell id; NPBCH: MIB-NB (mode, SIB1-NB's schedule) | SIB1-NB: network, tracking area, cell id; SIB2-NB, SIB3-NB: access, reselection | one 180 kHz block: in a GSM channel (stand-alone, its own timing), just past an LTE carrier's edge (guard band) or inside it |

One band capture holds every carrier in the window. A decoder cuts its
carrier out (mix to DC, low-pass, resample to the standard's rate), so the
band files serve every standard; `carrier.toml` is for a tool that
wants an LTE carrier already at DC at LTE's rate.

Decoders read files; none drives this board live, because they speak UHD
and this image does not. Most want complex float:

```sh
python3 -c 'import numpy as n,sys; (n.fromfile(sys.argv[1],"<i2").astype("f4")/2048).tofile(sys.argv[2])' /tmp/b20_ch0.raw /tmp/b20.cf32
```

- Messages, any standard: [pycrate](https://github.com/pycrate-org/pycrate)
  holds 3GPP's RRC grammars and GSM layer 3, bytes to named fields.
- LTE SIBs: srsRAN 4G's `pdsch_ue -i FILE`, given the cell id, width and
  ports from the MIB. In file mode the file must begin on a frame boundary
  and the PHICH resource is assumed to be one, and it reads SIB1's subframe
  only: the SI messages need SIB1's schedule (36.331 5.2.3), each in its own
  window. It has also been seen to miss SIB1 grants on 20 MHz carriers and
  to map distributed (gap) allocations unlike 36.211 6.2.3.2: check what
  it does not decode before concluding a cell sends nothing.
- GSM: gr-gsm's `grgsm_decode`.

Notes for writing a decoder for these captures. They come from captures
of these windows decoded with tools that are not part of this repository:
read them as observations to check, not as results this repository
reproduces.

- **The clock first.** Every carrier of every standard shows the same
  error at a given moment: the board's free-running TCXO (a few ppm). At
  2.6 GHz, 3 ppm is 7.8 kHz, over half an LTE subcarrier; measure it once
  per recording on any carrier (above), from a signal the cell repeats
  exactly: a GSM frequency-correction burst, a UMTS pilot, LTE reference
  signals. Give it to every decoder. An LTE estimate from the cyclic prefix
  alone can be 0.3 ppm off for a whole capture. A 20 s recording cut 0.09
  ppm off walks 1.8 us, enough to lose 43 % of its LTE SIB1s. Each 3 s slice
  of it, walking less, gave all of them, and for a while that read as a
  drifting clock.
- **A synchronisation match is not a cell, and its absence is no proof.**
  A bursty carrier correlates with LTE's PSS better than a weak real cell
  unless the correlation is divided by the energy under it, and a GSM
  neighbour's frequency burst poses as a carrier. The other way round, a
  pre-filter costs cells: a GSM broadcast carrier beside a busy traffic
  carrier is the quieter of the two half the time, and a real LTE cell's
  SSS can score no better than chance does. Nominate generously and count
  a cell when its checksummed block decodes twice (MIB, SCH): the same
  captures then gave the same cells.
- **A weak cell needs the whole recording.** Under a co-channel neighbour
  an LTE MIB may pass in a few frames of a hundred, far apart: count the
  passes that agree on one frame-number timeline, over seconds. Averaged
  over a hundred frames its reference signals show the cell first.
- **Cut GSM narrow.** 250 kHz around the carrier: at 1 MHz the neighbours'
  bursts cost 3 .. 8 dB.
- **Cells on one carrier limit each other.** Two cells of one LTE carrier
  were each other's noise floor (SINR 0 .. -6 dB whatever the gain) and
  send SIB1 in the same subframe. A cell repeats its SIB1 unchanged every
  20 ms, so the repeats add: a cell that gave no SIB1 from single blocks
  gave one every 100 ms once they were combined. Combine one message only:
  two SI messages often share a size and a grant, and a buffer keyed by
  those mixes them for good. SIB1's grant also repeats, so it serves the
  transmissions whose control channel did not decode.
- **How strong is enough.** LTE: the MIB in 98 .. 100 % of frames and SIB1
  every 20 ms from each carrier's strongest cell; a second cell 6 dB under
  it still names itself. GSM: every block from about 3 dB SNR up with a
  soft-output equaliser (log-likelihoods scaled by each burst's noise;
  every block of 42 s on two carriers at 3.3 and 4.2 dB), about 7 dB with
  hard decisions. UMTS: every
  BCH block down to -16 dB Ec/Io, a fifth at -20. NR: the MIB of every
  beam above -3 dB.
- **Gain is forgiving.** Over 30 dB of gain no decode rate moved, even in
  the captures `b210` refused for clipping; only the lowest 10 dB cost the
  weakest carriers 1 .. 4 dB. A weak cell captured alone (`carrier.toml`,
  its own filter, 1 .. 4 dB more gain) decoded no better than in its band
  window: what holds it down is on the air.
- **Keep the LO off a narrow carrier.** The chip removes DC: a GSM carrier
  under the LO lost 3 dB. An LTE carrier has nothing at its centre.
- **An LTE MIB says whether LTE-M is served:** `schedulingInfoSIB1-BR-r13`
  non-zero schedules a SIB1 for LTE-M devices (36.213 Tables 7.1.6-1,
  7.1.7.2.7-1); which bands carry it is the operator's choice. LTE-M's
  broadcast needs no control channel: SIB1-BR's subframes, narrowbands and
  redundancy versions follow from that field and the cell id, and SIB1-BR
  schedules the SI messages in the same way. Two traps: an SI message keeps
  one scrambling sequence for 4 subframes (FDD; SIB1-BR for 1), and
  `si-Narrowband` counts from 1. Both need the turbo code.
- **The network keeps time for you.** SIB1-BR carries the hyper frame
  number, so (H-SFN x 1024 + SFN) x 10 ms is the network's clock mod
  10485.76 s. A network that counts GPS time (frame 0 at the GPS epoch,
  GPS = UTC + 18 s) gives a check of a capture's own timestamp to the
  millisecond, and of the host clock with it.
- **NB-IoT sits at the edges.** One 180 kHz block, stand-alone in a GSM
  channel or in an LTE carrier's guard band, megahertz from that carrier's
  centre: search its NPSS at every 100 kHz raster point of the window, not
  near LTE centres only. A guard-band block keeps the LTE grid, so its
  centre is the LTE carrier's plus (j + 1/2) x 15 kHz. Everything up to
  SIB3-NB uses LTE's PBCH convolutional code, no turbo code; on stand-alone
  and guard-band carriers data starts at symbol 0 (in-band: 3). Trust the
  NSSS id once the NPBCH's CRC, scrambled by it, passes.
- **An NR MIB says whether there is more.** A cell that only serves as an
  LTE cell's second carrier says so (k_SSB 31: no SIB1 to look for); one
  that points at a CORESET 0 sends SIB1 there, even when it bars phones
  from camping. Every SIB1 observed came as RV 0, the redundancy version
  that decodes alone. A SIB1 without a tracking area
  code says the same as k_SSB 31: "the cell only supports PSCell/SCell
  functionality" (38.331, PLMN-IdentityInfo), a carrier to add under LTE,
  never one to camp on. From the LTE side, SIB2's optional
  `upperLayerIndication-r15` marks the cells NR may be added under; a
  network may leave it out and still run NR.

Stay with what a cell says of itself. Paging and dedicated channels carry
subscribers' identities, which telecommunications secrecy protects
whatever a radio can hear.
