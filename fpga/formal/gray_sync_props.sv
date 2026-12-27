// SPDX-License-Identifier: GPL-3.0-or-later
//
// gray_sync_props - gray_sync's latency, exactly: `b` is the binary value of
// the Gray input as it was 4 clocks earlier, for every input sequence (no
// assumption on the input at all: this is the decoder and its pipeline,
// not the crossing). b210 relies on the number: the time-set acknowledge is
// delayed so that it rises no earlier than `now`'s bus copy.
//
// The crossing itself (a source that changes one bit at a time, sampled
// mid-change) is not provable here: metastability is not logic. That part
// is the netlist lint (scripts/cdc_lint.py: the source is a register) and
// tb_gray_sync's skew negative control.
`default_nettype none

module gray_sync_props (
  input wire           clk,
  input wire [`W_-1:0] g_in
);
  localparam W = `W_;
  localparam LATENCY = 4;
  wire [W-1:0] b;
  gray_sync #(.W(W)) dut (.clk(clk), .g_in(g_in), .b(b));

  function [W-1:0] g2b(input [W-1:0] g);
    integer i;
    begin
      g2b[W-1] = g[W-1];
      for (i = W - 2; i >= 0; i = i - 1) g2b[i] = g2b[i + 1] ^ g[i];
    end
  endfunction

  // the input as it was 1 .. 4 clocks ago (power-up 0, as the module's)
  reg [W-1:0] h1 = 0, h2 = 0, h3 = 0, h4 = 0;
  always @(posedge clk) begin h1 <= g_in; h2 <= h1; h3 <= h2; h4 <= h3; end

  always @(*) assert (b == g2b(h4));     // h4: LATENCY = 4
  // and not vacuous: b reaches a value whose top and bottom bits are set
  always @(*) cover (b[W-1] && b[0]);
endmodule

`default_nettype wire
