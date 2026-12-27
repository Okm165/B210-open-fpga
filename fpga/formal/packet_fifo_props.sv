// SPDX-License-Identifier: GPL-3.0-or-later
//
// packet_fifo_props - packet_fifo's promises for every writer that keeps
// the module's contract (packet_fifo.v header) and no more:
//   the writer checks w_room in the cycle of a packet's first word, and a
//   packet has at most MAX words; w_cancel may abandon the packet being
//   written at any word. Words, gaps, reads and resets are otherwise free.
// Proved:
//   P1 never lost: every word the writer presents (outside a cancel) finds
//      a slot (w_used < 2^AW), for every depth >= MAX (the ROOM rule)
//   P3 never withdrawn: r_avail, once high, stays high until the word is
//      taken; inside a packet (a non-last word taken) it stays high, so the
//      reader moves a whole packet without waiting
// Parameters per task (packet_fifo.sby): depth == MAX, depth == 2 MAX,
// MAX not a power of two between (AW=3 MAX=5).
`default_nettype none

module packet_fifo_props (
  input wire clk
);
  localparam AW = `AW_, MAX = `MAX_, DEPTH = 1 << AW;

  reg init = 1;
  always @(posedge clk) init <= 0;
  (* anyseq *) wire rst_in, w_valid, w_last, w_cancel, r_take;
  (* anyseq *) wire [31:0] w_data;
  wire rst = init || rst_in;
  wire        w_room, r_avail, r_last;
  wire [31:0] r_data;
  wire [AW:0] w_used, r_used;
  packet_fifo #(.AW(AW), .MAX(MAX)) dut (.clk(clk), .rst(rst), .w_valid(w_valid), .w_last(w_last),
    .w_cancel(w_cancel), .w_data(w_data), .w_room(w_room), .w_used(w_used),
    .r_take(r_take), .r_avail(r_avail), .r_last(r_last), .r_data(r_data), .r_used(r_used));

  // the writer's contract
  reg        in_pkt = 0;
  reg [15:0] len = 0;           // words of this packet written so far
  always @(posedge clk)
    if (rst || w_cancel) begin in_pkt <= 0; len <= 0; end
    else if (w_valid) begin in_pkt <= !w_last; len <= w_last ? 16'd0 : len + 16'd1; end
  always @(*) begin
    if (!rst && w_valid && !in_pkt) assume (w_room);          // room checked with the first word
    if (!rst && w_valid && len == MAX - 1) assume (w_last);   // at most MAX words
  end

  // P1
  always @(*) if (!rst && w_valid && !w_cancel) assert (w_used < DEPTH);

  // P3
  reg past_ok = 0, past_avail_kept = 0, past_inside = 0;
  always @(posedge clk) begin
    past_ok <= !rst;
    past_avail_kept <= r_avail && !r_take;
    past_inside <= r_avail && r_take && !r_last;
  end
  always @(*) if (past_ok && !rst) begin
    if (past_avail_kept) assert (r_avail);
    if (past_inside) assert (r_avail);
  end

  always @(*) begin
    cover (!rst && w_used == DEPTH - 1);
    cover (!rst && r_avail && r_take && r_last);
  end
endmodule

`default_nettype wire
