// SPDX-License-Identifier: GPL-3.0-or-later
//
// regs - the register map (docs/PROTOCOL.md 6), on the register bus of
// command: reg_we / reg_re are one-cycle strobes with reg_addr; a read's value
// is on reg_rdata in the next cycle (0 for an address not listed).
//
//   0x000 id          r   0x42323130 "B210"
//   0x001 version     r   protocol version [31:16]; [15:0] the image's RTL
//                         hash, first 16 bits (the build record's `rtl`
//                         line; 0: not stamped)
//   0x002 build       r   first 32 bits of the source commit
//   0x003 scratch     rw  free, for bus tests
//   0x004 status      r   [0] clocks locked, [1] sample clock running,
//                         [2] input delays calibrated (IDELAYCTRL ready),
//                         [3] sample path out of reset: streams and bursts
//                         can run (b210.v, x_rst low)
//   0x005 sample_rate r   sample strobes in the last 1 ms of the bus clock,
//                         i.e. the sample rate in kS/s, counted from a
//                         strobe counter that is never reset or set (a
//                         time set or a sample-path reset does not disturb
//                         it)
//   0x010 time_lo     r   time now [31:0]; reading it latches time_hi
//   0x011 time_hi     r   time [63:32] as of the last time_lo read
//   0x012 time_set_lo rw  \ the time to set
//   0x013 time_set_hi rw  /
//   0x014 time_ctrl   w   1: set the time now     r: [0] a set is pending
//                         A set is taken only while none is pending and the
//                         sample path is out of reset (sample_ready); it
//                         copies 0x012/0x013 into time_set, the value that
//                         crosses, and toggles time_req, in one edge. So
//                         time_set changes only together with a time_req
//                         toggle: it is stable while time_req != time_ack,
//                         whatever the host writes to 0x012/0x013 meanwhile.
//                         A sample-path reset cancels a pending set (the
//                         sample side's reset acknowledges it without
//                         applying it); pending reads 0 while the sample
//                         path is in reset.
//   0x020 rx_ctrl     rw  w: [0] start, [1] stop (strobes); [3] timed start,
//                         [7:4] format (1 sc16, 2 sc12), [9:8] channels
//                         r: [9:8], [7:4] and [3] as written, [0] = a stream
//                         runs, [2] = the last start was refused. An invalid
//                         format (not 1 or 2), channel mask 0, or sc16 with
//                         two channels in 1R1T (over the framer's word rate)
//                         makes start do nothing but set [2].
//   0x021 rx_count    rw  sample times in the stream, 0 = until stopped
//   0x022 rx_at_lo    rw  \ start time (with rx_ctrl[3])
//   0x023 rx_at_hi    rw  /
//   0x024 rx_spp      rw  sample times per packet: values above 8191 are
//                         saturated to 8191, and rx_framer clamps them to
//                         16 .. the full packet of the running format
//   0x030 radio       rw  [0] AD9361 RESETB: 0 holds the AD9361 in reset,
//                         1 releases it (reset value 0)
//                         [1] 2R2T: 0 the data port carries one channel
//                         (1R1T), 1 two (2R2T); change it only while no
//                         stream or burst runs (reset value 0)
//   0x031 bands       rw  band-select switches, straight to the pins:
//                         [0] rx_bandsel_a, [1] rx_bandsel_b, [2] rx_bandsel_c,
//                         [3] tx_bandsel_a, [4] tx_bandsel_b (reset value 0)
//   0x080 + k - 1     r   event counter of code k (PROTOCOL.md 5): 1
//                         OVERFLOW, 2 UNDERFLOW, 3 LATE, 4 SEQ_ERROR,
//                         5 BURST_ACK, 6 BAD_PACKET
//   0x086 rx_cdc_lost r   sample times lost crossing to the bus clock (a
//                         design error if ever nonzero); it is also part of
//                         event 1 (OVERFLOW), which is rx_framer's overflows
//                         + rx_cdc_lost
//   0x087 cmd_dropped r   command packets dropped as malformed
//   0x088 rx_used     r   words (4 bytes) now in the rx ring, 0 .. 131072
//                         (2^17 words = 512 KiB; 131072 = full)
//   0x089 rx_hwm      rw  most words ever in the rx ring; write any value to
//                         clear it before a run
//   0x08A tx_used     r   words (4 bytes) now in the tx ring, 0 .. 65536
//                         (2^16 words = 256 KiB; 65536 = full)
//   0x08B tx_hwm      rw  as rx_hwm, for the tx ring
//   0x0F0 rx_source   rw  0 radio, 1 pattern f(t), 2 tx loopback
`default_nettype none

module regs #(
  parameter [15:0] BUILD_NUMBER = 0,
  parameter [31:0] BUILD_COMMIT = 0
) (
  input  wire         clk, rst,
  input  wire         reg_we, reg_re,
  input  wire [15:0]  reg_addr,
  input  wire [31:0]  reg_wdata,
  output reg  [31:0]  reg_rdata = 0,
  // status
  input  wire         locked, sample_running, delay_ready, sample_ready,
  // time
  input  wire [63:0]  now,
  output reg  [63:0]  time_set = 0,      // changes only with a time_req toggle
  output reg          time_req = 0,      // toggles: set the time
  input  wire         time_ack,          // equals time_req when done
  // rx stream
  output reg          rx_start = 0,
  output reg          rx_stop = 0,
  output reg          rx_timed = 0,      // start at rx_at, else at once
  output reg  [3:0]   rx_format = 1,
  output reg  [1:0]   rx_channels = 1,
  output reg  [31:0]  rx_count = 0,
  output reg  [63:0]  rx_at = 0,
  output reg  [12:0]  rx_spp = 4096,
  input  wire         rx_running,
  input  wire         rx_refused,
  // counters
  input  wire [191:0] counts,            // event code k in bits 32 k - 1 : 32 (k - 1)
  input  wire [31:0]  rx_cdc_lost, cmd_dropped,
  // live statistics
  input  wire [17:0]  rx_used,           // words in the rx ring (AW = 17: 0 .. 2^17)
  input  wire [16:0]  tx_used,           // words in the tx ring (AW = 16: 0 .. 2^16)
  input  wire [16:0]  sample_ksps,       // strobes in the last 1 ms
  // radio
  output reg          resetb = 0,        // AD9361 RESETB pin
  output reg          two = 0,           // 2R2T
  output reg  [4:0]   bands = 0,         // {tx_bandsel_b, tx_bandsel_a, rx_bandsel_c, rx_bandsel_b, rx_bandsel_a}
  // rx sample source
  output reg  [1:0]   rx_source = 0
);
  `include "protocol.vh"                 // PROTOCOL_VERSION (0x001)
  reg [31:0] scratch = 0, time_hi = 0;
  reg [63:0] time_set_w = 0;             // 0x012 / 0x013, the host's copy
  // the set handshake: idle (time_req == time_ack) and a sample path to set
  wire       set_idle = time_req == time_ack && sample_ready;
  reg [17:0] rx_hwm = 0;
  reg [16:0] tx_hwm = 0;

  always @(posedge clk) begin
    rx_start <= 0; rx_stop <= 0;
    reg_rdata <= 0;
    if (rst) begin
      // every writable register starts at its safe value: no stream, no
      // time set, radio in reset
      rx_timed <= 0; rx_format <= 1; rx_channels <= 1; rx_count <= 0; rx_at <= 0;
      rx_spp <= 4096; rx_source <= 0; resetb <= 0; two <= 0; bands <= 0; time_set_w <= 0; time_set <= 0;
      time_req <= 0; rx_hwm <= 0; tx_hwm <= 0;
    end else begin
      if (rx_used > rx_hwm) rx_hwm <= rx_used;
      if (tx_used > tx_hwm) tx_hwm <= tx_used;
      if (reg_we) case (reg_addr)
        16'h003: scratch <= reg_wdata;
        16'h012: time_set_w[31:0] <= reg_wdata;
        16'h013: time_set_w[63:32] <= reg_wdata;
        16'h014: if (reg_wdata[0] && set_idle) begin time_set <= time_set_w; time_req <= !time_req; end
        16'h020: begin
          rx_start <= reg_wdata[0]; rx_stop <= reg_wdata[1]; rx_timed <= reg_wdata[3];
          rx_format <= reg_wdata[7:4]; rx_channels <= reg_wdata[9:8];
        end
        16'h021: rx_count <= reg_wdata;
        16'h022: rx_at[31:0] <= reg_wdata;
        16'h023: rx_at[63:32] <= reg_wdata;
        // saturate, never wrap: 8192 would otherwise read as 0
        16'h024: rx_spp <= |reg_wdata[31:13] ? 13'h1FFF : reg_wdata[12:0];
        16'h030: begin resetb <= reg_wdata[0]; two <= reg_wdata[1]; end
        16'h031: bands <= reg_wdata[4:0];
        16'h089: rx_hwm <= 0;
        16'h08B: tx_hwm <= 0;
        16'h0F0: rx_source <= reg_wdata[1:0];
        default: ;
      endcase
      if (reg_re) case (reg_addr)
        16'h000: reg_rdata <= 32'h4232_3130;
        16'h001: reg_rdata <= {PROTOCOL_VERSION, BUILD_NUMBER};
        16'h002: reg_rdata <= BUILD_COMMIT;
        16'h003: reg_rdata <= scratch;
        16'h004: reg_rdata <= {28'd0, sample_ready, delay_ready, sample_running, locked};
        16'h005: reg_rdata <= {15'd0, sample_ksps};
        16'h010: begin reg_rdata <= now[31:0]; time_hi <= now[63:32]; end
        16'h011: reg_rdata <= time_hi;
        16'h012: reg_rdata <= time_set_w[31:0];
        16'h013: reg_rdata <= time_set_w[63:32];
        16'h014: reg_rdata <= {31'd0, time_req != time_ack && sample_ready};
        16'h020: reg_rdata <= {22'd0, rx_channels, rx_format, rx_timed, rx_refused, 1'b0, rx_running};
        16'h021: reg_rdata <= rx_count;
        16'h022: reg_rdata <= rx_at[31:0];
        16'h023: reg_rdata <= rx_at[63:32];
        16'h024: reg_rdata <= {19'd0, rx_spp};
        16'h030: reg_rdata <= {30'd0, two, resetb};
        16'h031: reg_rdata <= {27'd0, bands};
        16'h080, 16'h081, 16'h082, 16'h083, 16'h084, 16'h085:
                 reg_rdata <= counts[32 * (reg_addr - 16'h080) +: 32];
        16'h086: reg_rdata <= rx_cdc_lost;
        16'h087: reg_rdata <= cmd_dropped;
        16'h088: reg_rdata <= {14'd0, rx_used};
        16'h089: reg_rdata <= {14'd0, rx_hwm};
        16'h08A: reg_rdata <= {15'd0, tx_used};
        16'h08B: reg_rdata <= {15'd0, tx_hwm};
        16'h0F0: reg_rdata <= {30'd0, rx_source};
        default: ;
      endcase
    end
  end
endmodule

`default_nettype wire
