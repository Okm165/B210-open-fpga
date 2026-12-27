// SPDX-License-Identifier: GPL-3.0-or-later
//
// tb_packet_fifo - packet_fifo against a reference queue, one clock.
//
// The bench keeps the stream of words it offered, {last, data}, in a software
// queue and compares it with the module every cycle:
//   w_room   with "fewer than MAX words in"
//   w_used, r_used with the queue's length
//   r_avail  safety: high only while a complete packet is in and its words
//            are not all read; latency: high whenever words of complete
//            packets committed 3 or more cycles ago are unread (the stated
//            bound - one cycle more or less and this fails)
//   r_data, r_last with the oldest unread word of a complete packet
// Nothing of the module's pointers, memory or read path enters the
// expectation: the reference queue counts the words offered and the packets
// closed by a `last` mark.
//
// The writer is exactly as strict as the module's contract and no more: it
// checks w_room only in the cycle of a packet's first word, then writes the
// whole packet (up to MAX words) whatever the room says. The bench fails if
// a packet is begun without room (the writer's side of the promise) or if a
// word is ever lost because the memory is full (the module's side: such a
// packet always fits, for every depth >= MAX).
// Every eighth random packet is abandoned part-way with w_cancel (on some a
// word is presented at the cancelling edge too): its words must vanish, the
// whole packets before it stay. The reader behaves like fx3_master: it
// starts only on r_avail, then takes a packet one word per cycle to its
// `last`, never pausing inside one - a packet whose words are not all there
// when it starts, or that runs out mid-way, is a failure of the whole-packet
// promise.
//
// Corners first, once: r_take held high while empty; the FIFO filled with
// whole packets of MAX words until w_room is low (with a depth of MAX or
// 2*MAX that is one packet: w_room high before each of the MAX words, low
// right after the MAX-th; the packet stays invisible until its last word);
// w_room back in the cycle after one read; the rest drained back to back and
// compared word by word; empty again with r_take high (ignored). Then a
// writer that breaks its promise: DEPTH + 4 one-word packets back to back,
// no reads, words offered past w_room. The memory takes DEPTH of them and
// the rest are lost (packet_fifo's header: the word is lost, not an unread
// one written over): w_used == DEPTH, and draining yields the first DEPTH
// words unchanged - 4 lost words, so a slot overwritten past the 3 the read
// path prefetches shows as wrong data, not only as a wrong count.
// Then N random packets of 1..MAX words, words and packets separated by
// gaps, and long random read stalls, so the FIFO fills and empties
// throughout while packets arrive in pieces.
//
// Halfway through the random packets, in the middle of writing one, with
// whole packets queued and unread, rst is held for 2 cycles: then
// w_used == r_used == 0 and r_avail == 0, the reference queue is cleared, and
// the traffic continues from a fresh packet and is checked as before.
//
// GAPS = 1 gives the writer gaps inside and between packets and the reader
// random long stalls; GAPS = 0 runs both back to back.
//
// FAULT 1 flips a data bit of an unread word in the memory     (data)
// FAULT 2 sets the last bit of a packet's third word              (last)
// FAULT 3 makes the module believe one more word fits           (room off by one)
// FAULT 4 makes r_avail high with no packet in the FIFO and takes (read when empty)
// Each must make the bench FAIL.
`timescale 1ns/1ps
`default_nettype none

module tb_packet_fifo;
  parameter AW = 9, MAX = 256, N = 300, SEED = 1, GAPS = 1, FAULT = 0;
  localparam DEPTH = 1 << AW;
  // as the module's header states it
  localparam ROOM  = (DEPTH - MAX) >= MAX ? (DEPTH - MAX) : (DEPTH - MAX + 1);
  localparam QN    = 1 << 16;         // reference queue, more than 2 * depth

  reg clk = 0;
  always #5 clk = ~clk;
  reg rst = 1;

  reg         w_valid = 0, w_last = 0, r_take = 0, w_cancel = 0;
  reg  [31:0] w_data = 0;
  wire        w_room, r_avail, r_last;
  wire [31:0] r_data;
  wire [AW:0] w_used, r_used;

  packet_fifo #(.AW(AW), .MAX(MAX)) dut (.clk(clk), .rst(rst),
    .w_cancel(w_cancel), .w_valid(w_valid), .w_last(w_last), .w_data(w_data), .w_room(w_room), .w_used(w_used),
    .r_take(r_take), .r_avail(r_avail), .r_last(r_last), .r_data(r_data), .r_used(r_used));

  integer errors = 0, seed = SEED, rseed = SEED + 1000;
  function integer rnd(input integer m); rnd = ($random(seed) & 32'h7fffffff) % m; endfunction
  function integer rrnd(input integer m); rrnd = ($random(rseed) & 32'h7fffffff) % m; endfunction

  task err(input [8*48-1:0] msg);
    begin
      errors = errors + 1;
      if (errors < 12) $display("%0t %0s", $time, msg);
    end
  endtask

  // -- the reference queue ------------------------------------------------------
  reg [32:0] mq [0:QN-1];             // {last, data}, as offered
  integer    mw = 0, mr = 0, mn = 0;  // words written, read, in the queue
  integer    mc = 0;                  // words of complete packets
  integer    held_max = 0;
  integer    phase = 0;               // 0 corners, 1 random packets, 2 done
  reg        busy = 0;                // the reader is inside a packet
  reg        overrun = 0;             // the writer breaks its room promise on purpose
  integer    resets = 0, reset_lost = 0, cancels = 0;
  integer    mc1 = 0, mc2 = 0, mc3 = 0; // mc as it was 1, 2, 3 samples ago
  localparam LATENCY = 3;             // packet_fifo's header: commit, fetch, buffer

  always @(posedge clk) if (!rst) begin
    // what the module must show in this cycle, before this edge's transfers
    if (w_room !== (mn < ROOM)) begin err("w_room"); $display("  %0d words in, w_room %b", mn, w_room); end
    if (w_used !== mn)         begin err("w_used"); $display("  w_used %0d, %0d expected", w_used, mn); end
    if (r_used !== mn)         begin err("r_used"); $display("  r_used %0d, %0d expected", r_used, mn); end
    if (r_avail && mc == mr) begin err("r_avail with no complete packet"); $display("  %0d words of complete packets", mc - mr); end
    if (!r_avail && mc3 != mr) begin err("r_avail late"); $display("  %0d words committed %0d cycles ago unread", mc3 - mr, LATENCY); end
    if (r_avail && mc2 == mr && mc != mr && mc3 == mr) begin err("r_avail early"); $display("  shown before the stated %0d cycles", LATENCY); end
    if (r_avail) begin
      if (r_data !== mq[mr % QN][31:0]) begin
        err("r_data"); $display("  word %0d: %h, expected %h", mr, r_data, mq[mr % QN][31:0]);
      end
      if (r_last !== mq[mr % QN][32]) begin
        err("r_last"); $display("  word %0d: last %b, expected %b", mr, r_last, mq[mr % QN][32]);
      end
    end
    if (busy && !r_avail) err("the reader ran out of words inside a packet");
    // the transfers at this edge
    if (w_valid && mn >= ROOM && !overrun && mw == mc) err("a packet was begun with no room left for it");
    if (w_valid && mn >= DEPTH && !overrun && !w_cancel) err("a word was lost: the packet did not fit");
    if (w_valid && mn < DEPTH && !w_cancel) begin
      mq[mw % QN] = {w_last, w_data}; mw = mw + 1; mn = mn + 1;
      if (w_last) mc = mw;
    end
    if (w_cancel) begin mn = mn - (mw - mc); mw = mc; cancels = cancels + 1; end
    if (r_take && r_avail) begin
      if (mr == mc) begin err("a read was taken with no word of a complete packet"); end
      else begin mr = mr + 1; mn = mn - 1; end
    end
    if (mn > held_max && !overrun) held_max = mn;
    mc3 = mc2; mc2 = mc1; mc1 = mc;
  end

  // -- reader: whole packets, one word per cycle, with random long stalls ------
  integer pause = 0;
  always @(negedge clk) if (!rst && phase == 1) begin
    if (pause != 0) begin pause = pause - 1; r_take = 0; end
    else if (busy) begin
      r_take = 1;
      if (r_last) busy = 0;                 // this take ends the packet
    end else if (r_avail) begin
      if (GAPS && rrnd(8) == 0) begin pause = 50 + rrnd(200); r_take = 0; end
      else begin busy = !r_last; r_take = 1; end     // a one-word packet ends here
    end else r_take = 0;
  end

  // -- stimulus -----------------------------------------------------------------
  integer i, j, sent, w, len, pseq = 0, filled = 0, wordn = 0;

  initial begin
    repeat (4) @(posedge clk);
    @(negedge clk);
    rst = 0;

    // empty: a take with no word must do nothing
    for (i = 0; i < 4; i = i + 1) begin
      @(negedge clk);
      r_take = 1;
      if (w_used !== 0 || w_room !== 1 || r_avail !== 0) err("empty FIFO corner");
    end
    r_take = 0;

    // fill until the room is used up: whole packets of MAX words, then
    // single words, every one checked against the model; the first packet
    // stays invisible until its last word. A depth of MAX or 2*MAX fills
    // with exactly one packet of MAX words, so w_room goes low on the
    // MAX-th word; a deeper one holds several packets.
    filled = 0;
    while (mn + MAX <= ROOM) begin
      for (j = 0; j < MAX; j = j + 1) begin
        @(negedge clk);
        if (w_room !== 1) begin err("w_room low inside a packet that fit"); $display("  word %0d", filled + j); end
        if (filled == 0 && r_avail !== 0) begin err("a packet is visible before its last word"); $display("  word %0d of %0d", j + 1, MAX); end
        wordn = filled + j;
        w_valid = 1; w_last = j == MAX - 1; w_data = {16'hF100, wordn[15:0]};
      end
      @(negedge clk);                   // the packet's last word is in
      w_valid = 0; w_last = 0;          // and a gap before the next packet
      filled = filled + MAX;
    end
    w_valid = 0; w_last = 0; w_data = 0;
    while (w_room === 1) begin          // the room's last words, one-word packets
      @(negedge clk);
      if (w_room !== 1) begin err("w_room low before a word that fit"); $display("  word %0d", filled); end
      w_valid = 1; w_last = 1; w_data = {16'hF100, filled[15:0]};
      filled = filled + 1;
      @(negedge clk);
      w_valid = 0; w_last = 0;
    end
    if (w_room !== 0) err("w_room still high with the room used up");
    if (w_used !== filled || r_used !== filled) begin err("used after filling"); $display("  %0d, %0d expected", w_used, filled); end
    repeat (LATENCY) @(negedge clk);
    if (r_avail !== 1) err("r_avail low with a complete packet in");

    // break one unread word: the read path must not repair it
    if (FAULT == 1) dut.mem[3][7] = !dut.mem[3][7];
    if (FAULT == 2) dut.mem[3][32] = 1'b1;      // word 3 claims to end the packet
    if (FAULT == 3) begin               // the room says one more word fits
      force w_room = 1'b1;
      @(negedge clk);
      release w_room;
    end

    // one read: w_room must be back in the next cycle
    r_take = 1;
    @(negedge clk);
    r_take = 0;
    if (w_room !== 1) err("w_room did not come back after one read");
    if (w_used !== filled - 1) begin err("w_used after one read"); $display("  %0d, %0d expected", w_used, filled - 1); end

    // drain back to back
    for (j = 1; j < filled; j = j + 1) begin
      if (r_avail !== 1) err("r_avail low while draining");
      r_take = 1;
      @(negedge clk);
    end
    r_take = 0;
    if (w_used !== 0 || r_avail !== 0) err("not empty after draining");
    if (w_room !== 1) err("w_room low after draining");

    // empty again: a take with no word must do nothing
    r_take = 1;
    @(negedge clk);
    if (w_used !== 0 || r_avail !== 0) err("empty FIFO corner after draining");
    if (FAULT == 4) begin               // avail says a packet is there
      force r_avail = 1'b1;
      @(negedge clk);
      release r_avail;
    end
    r_take = 0;

    // overrun: DEPTH + 4 one-word packets, no reads; the memory keeps DEPTH
    // (the writer breaks its promise on purpose: packet_fifo's own
    // simulation check of it is off for this phase)
    overrun = 1; dut.sim_contract_off = 1;
    for (j = 0; j < DEPTH + 4; j = j + 1) begin
      @(negedge clk);
      w_valid = 1; w_last = 1; w_data = {16'hF200, j[15:0]};
    end
    @(negedge clk);
    w_valid = 0; w_last = 0;
    overrun = 0; dut.sim_contract_off = 0;
    @(negedge clk);
    if (w_used !== DEPTH || r_used !== DEPTH) begin err("used after an overrun"); $display("  %0d, %0d expected", w_used, DEPTH); end
    if (mn != DEPTH) err("the reference queue after an overrun");
    while (mn != 0) begin               // the DEPTH words kept, oldest first, compared by the checker
      r_take = r_avail;
      @(negedge clk);
    end
    r_take = 0;
    repeat (LATENCY + 1) @(negedge clk);
    if (w_used !== 0 || r_avail !== 0) err("not empty after draining an overrun");

    // -- random packets ---------------------------------------------------------
    phase = 1;
    for (sent = 0; sent < N; sent = sent + 1) begin
      len = rnd(4) == 0 ? MAX : rnd(4) == 0 ? 1 + rnd(3) : 1 + rnd(MAX);
      @(negedge clk);
      // the contract: room in the cycle of the first word, nothing more
      while (!w_room) @(negedge clk);
      for (w = 0; w < len; w = w + 1) begin
        if (GAPS && rnd(3) == 0) begin
          w_valid = 0;
          repeat (1 + rnd(3)) @(negedge clk);
        end
        // (a depth of MAX takes a packet only when empty: none is queued)
        if (resets == 0 && sent >= N / 2 && w == len / 2 && (mc > mr || DEPTH == MAX)) begin
          // reset mid-packet, whole packets queued: the FIFO and the
          // reference queue empty, this packet is abandoned
          rst = 1; w_valid = 0; w_last = 0; r_take = 0; phase = 3;
          reset_lost = mn;
          mr = mw; mc = mw; mn = 0; mc1 = mw; mc2 = mw; mc3 = mw; busy = 0; pause = 0;
          repeat (2) @(negedge clk);
          rst = 0;
          if (w_used !== 0 || r_used !== 0 || r_avail !== 0) begin
            err("not empty after a reset"); $display("  w_used %0d r_used %0d r_avail %b", w_used, r_used, r_avail);
          end
          phase = 1; resets = 1;
          w = len;                      // the next packet starts fresh
        end else if (sent % 8 == 3 && w == len / 2) begin
          // abandon this packet: its words so far vanish (a word presented
          // at the cancelling edge too, on every other one)
          w_valid = sent % 16 == 3; w_last = 0; w_data = {pseq[15:0], 16'hCCCC}; w_cancel = 1;
          @(negedge clk);
          w_cancel = 0;
          w = len;
        end else begin
          w_valid = 1; w_last = w == len - 1; w_data = {pseq[15:0], w[15:0]};
          @(negedge clk);
        end
      end
      w_valid = 0; w_last = 0;
      if (GAPS) repeat (rnd(8)) @(negedge clk);
      pseq = pseq + 1;
    end
    while (mn != 0) @(negedge clk);               // the reader drains the rest
    repeat (20) @(negedge clk);
    r_take = 0;
    phase = 2;

    if (mn != 0) err("words left in the FIFO");
    if (mw != mr) err("words written and read differ");
    if (resets != 1) err("the mid-packet reset never happened");
    if (cancels == 0) err("no packet was cancelled");
    $display("%0d packets, %0d words, most held %0d of %0d (room %0d), reset with %0d words in, %0d cancelled",
             sent, mw, held_max, DEPTH, ROOM, reset_lost, cancels);
    $display("RESULT: %0s", errors == 0 ? "PASS" : "FAIL");
    $finish;
  end

  // -- timeout ------------------------------------------------------------------
  initial begin
    repeat (N * (MAX + 40) * 8 + 20000) @(posedge clk);
    errors = errors + 1; $display("%0t timeout at word %0d", $time, mw);
    $display("RESULT: %0s", errors == 0 ? "PASS" : "FAIL");
    $finish;
  end
  // -- fail fast ----------------------------------------------------------------------------
  // The first error ends the run, once the messages of its time step are
  // out: a broken design (a killed mutant) costs only the time to its first
  // error, not a whole run, and always ends with a RESULT line. With the
  // plusarg +FAIL_ALL the run goes on to the end and counts every error.
  initial begin : fail_fast
    time t_err;
    wait ((errors) != 0);
    t_err = $time;
    #1;
    $display("FAIL: first error at %0t", t_err);
    if (!$test$plusargs("FAIL_ALL")) begin
      $display("RESULT: FAIL (first error)");
      $finish;
    end
  end
endmodule

`default_nettype wire
