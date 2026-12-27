// SPDX-License-Identifier: GPL-3.0-or-later
//
// cdc_fifo_props - the two-clock FIFO under every clock ratio and phase.
//
// Multiclock (sby `multiclock on`): one global step `gclk`; wclk and rclk
// toggle at steps the solver chooses, so every ratio, phase and stall of
// either clock is covered. The writer's and reader's inputs are free.
// Reset as b210 gives it (b210.v header): both sides held in reset
// together until each clock has had 3 edges in it, then released for good.
//
// Shadow counters, each in its own domain: wn = entries accepted
// (w_valid && !w_full), rn = entries taken (r_valid && r_take).
//   C1 never more than DEPTH entries in:   wn - rn <= DEPTH
//   C2 never a take of nothing:            r_valid -> wn - rn >= 1
//   C3 data: the k-th entry accepted (k chosen by the solver) is the k-th
//      entry taken, unchanged (the Wolper one-symbolic-entry method)
// Covers: the FIFO full, and an entry taken, so none of the above holds
// vacuously.
//
// Not covered: metastability (the synchroniser flops are ordinary flops
// here: a register samples the old or the new value, never a mix, which is
// what the Gray pointers guarantee in hardware) and the bound on the
// pointers' skew (b210.xdc / build.sh). The netlist lint checks that the
// pointers cross from registers into two-flop chains.
`default_nettype none

module cdc_fifo_props (
  (* gclk *) input wire gclk
);
  localparam W = 2, AW = 2, DEPTH = 1 << AW;

  // the two clocks, toggled when the solver says
  (* anyseq *) wire wtog, rtog;
  reg wclk = 0, rclk = 0;
  always @(posedge gclk) begin
    if (wtog) wclk <= !wclk;
    if (rtog) rclk <= !rclk;
  end

  // reset: both sides together, until each clock has had 3 rising edges
  reg [1:0] we = 0, re = 0;
  always @(posedge wclk) if (we != 3) we <= we + 1;
  always @(posedge rclk) if (re != 3) re <= re + 1;
  wire rst = we != 3 || re != 3;

  (* anyseq *) wire         w_valid, r_take;
  (* anyseq *) wire [W-1:0] w_data;
  wire         w_full, r_valid;
  wire [W-1:0] r_data;
  cdc_fifo #(.W(W), .AW(AW)) dut (.wclk(wclk), .w_rst(rst), .w_valid(w_valid), .w_data(w_data), .w_full(w_full),
    .rclk(rclk), .r_rst(rst), .r_valid(r_valid), .r_data(r_data), .r_take(r_take));

  // shadow counters, modulo 16: they are never more than DEPTH = 4 apart,
  // so the difference is exact, and the entry tracked for C3 (index k mod
  // 16) cannot be overwritten before it is read: the next entry with that
  // index is 16 writes later, and at most 4 are in
  reg [3:0] wn = 0, rn = 0;
  always @(posedge wclk) if (!rst && w_valid && !w_full) wn <= wn + 1;
  always @(posedge rclk) if (!rst && r_valid && r_take) rn <= rn + 1;
  wire [3:0] used = wn - rn;

  // C3: the k-th accepted entry
  (* anyconst *) wire [3:0] k;
  reg [W-1:0] kd = 0;
  reg         kseen = 0;
  always @(posedge wclk) if (!rst && w_valid && !w_full && wn == k) begin kd <= w_data; kseen <= 1; end

  always @(*) begin
    assert (used <= DEPTH);                                   // C1
    if (!rst && r_valid) assert (used >= 1);                  // C2
  end
  always @(posedge rclk)
    if (!rst && r_valid && r_take && rn == k) assert (kseen && r_data == kd);   // C3

  always @(*) begin
    cover (!rst && used == DEPTH && w_full);
    cover (!rst && rn == 4'd9);                           // past a pointer wrap (2^(AW+1) = 8)
  end
endmodule

`default_nettype wire
