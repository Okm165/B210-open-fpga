// SPDX-License-Identifier: GPL-3.0-or-later
//
// sample_domain - everything that must happen on the sample clock: the time
// counter, rx sample times out with their time, tx sample times played at
// theirs. Everything else runs on the bus clock (rx_framer, tx_deframer).
//
// Clock and strobe: sclk is the radio's data clock; stb marks the cycles
// that carry a sample time (every cycle with 1 channel, every other with
// 2). "Time" counts strobes: one tick per sample time.
//
// Time: now += 1 per strobe. To set it, the bus side puts the new value on
// time_set, keeps it there and toggles time_req; at the next strobe now
// becomes time_set and time_ack takes time_req's value. The handshake has
// one reset, the sample path's: srst acknowledges a pending request without
// applying it (time_ack <= time_req), so a set the bus side asked for
// before or during a sample-path reset never lands on the restarted time
// (srst is held for many running sclk cycles, so time_ack has caught up
// with time_req when it falls; regs takes no set while it is high).
//
// rx: at every strobe {now, sample} goes into the rx cdc_fifo; the sample
// is the radio's (rx_source 0), the pattern f(now) (rx_source 1: I0 = t,
// Q0 = ~t, I1 = 7 t, Q1 = 13 t + 5, 12 bits each) or the tx sample of this
// strobe (rx_source 2, loopback). An entry the FIFO cannot take counts in
// cdc_lost.
//
// tx: entries from tx_deframer through the tx cdc_fifo, one per strobe:
//   idle    the DAC gets 0. An entry with START_OF_BURST and a time waits
//           for the strobe where now == time; if now has passed it, the
//           burst is LATE and discarded up to its END_OF_BURST (or the next
//           START_OF_BURST) entry. Any other entry plays at once.
//   burst   one entry per strobe; END_OF_BURST ends the burst after its
//           sample (or before the strobe for an entry without a sample) and
//           counts one BURST_ACK - but only if a burst was playing: a
//           header-only END_OF_BURST in idle counts nothing. A burst of a
//           single sample (START_ and END_OF_BURST on one entry) counts
//           one.
//           No entry at a strobe: UNDERFLOW (counted once per gap), the DAC
//           gets 0, no BURST_ACK is possible for this burst any more, and
//           the burst goes on when entries come. Because a packet carries a
//           time only at START_OF_BURST, every sample after the gap plays
//           shifted by the gap; the host must therefore treat an UNDERFLOW
//           as "this burst's timeline is broken" and start a new burst.
//           Any START_OF_BURST during a burst starts a new burst: the old
//           one ends with no BURST_ACK (it never got its END_OF_BURST) and
//           the new one's ack state starts clean (an underflow of the old
//           burst does not cost the new one its ack). Timed with its time
//           ahead, it ends the old burst at once and waits for its time
//           (DAC 0, tx_active low); with its time passed it is LATE.
// Abort entry {present 0, sob 1, eob 1} (tx_deframer makes it, only while
// a burst is open, and no other case makes it; it never appears on the
// wire): the burst ends at once, no BURST_ACK, DAC 0. It is taken at its
// strobe like a header-only END_OF_BURST (in idle it does nothing; in
// DISCARD it is a START_OF_BURST: left at the head, taken in idle).
// Discard: entries are taken until END_OF_BURST, or until a START_OF_BURST
// of the next burst, which is left at the head and starts it.
// Event counts leave Gray-coded (gray_sync on the bus side), so do now.
// ticks: the radio's strobes (`tick`, before the reset gate), counted by a
// register that nothing resets or sets, Gray-coded the same way: the bus
// side's sample-rate register differences it, so a time set or a reset
// (which make `now` jump) cannot disturb the rate.
// Reset (srst): from the edge it is seen at, idle (no burst, no gap), now
// 0, time_ack = time_req (a pending set cancelled), tx_active 0 and dac 0;
// the event counts keep counting (not cleared).
`default_nettype none

module sample_domain (
  input  wire         sclk, srst,
  input  wire         stb,
  input  wire         tick,          // the radio's strobe, also in reset (sample-rate count)
  input  wire [47:0]  adc,           // radio sample, {Q1, I1, Q0, I0}
  output reg  [47:0]  dac = 0,       // valid at the strobe after a tx strobe
  input  wire [1:0]   rx_source_async, // 0 radio, 1 pattern, 2 loopback (static)
  // time
  input  wire [63:0]  time_set,      // stable while time_req != time_ack
  input  wire         time_req,
  output reg          time_ack = 0,
  output wire [63:0]  now_gray,
  // rx: to the rx cdc_fifo
  output wire         rx_valid,
  output wire [111:0] rx_entry,      // {time, sample}
  input  wire         rx_full,
  // tx: from the tx cdc_fifo, {present, sob, eob, timed, at, sample}
  input  wire         tx_valid,
  input  wire [115:0] tx_entry,
  output wire         tx_take,
  // events, Gray-coded counts
  output wire [15:0]  cdc_lost_gray, underflow_gray, late_gray, burst_ack_gray,
  output wire [15:0]  ticks_gray,     // strobes, never reset, Gray-coded
  output reg          tx_active = 0, // in a burst (for antenna switches and LEDs)
  output wire         sclk_alive      // toggles every 2 sclk cycles: the bus side checks the clock, not the strobes
);
  function [15:0] gray16(input [15:0] b); gray16 = b ^ (b >> 1); endfunction

  // -- configuration from the bus side ------------------------------------------------
  (* ASYNC_REG = "TRUE", keep *) reg [1:0] rx_source1 = 0, rx_source = 0;
  (* ASYNC_REG = "TRUE", keep *) reg time_req1 = 0, time_req2 = 0;
  always @(posedge sclk) begin
    rx_source1 <= rx_source_async; rx_source <= rx_source1; time_req1 <= time_req; time_req2 <= time_req1;
  end

  // -- time ------------------------------------------------------------------------------
  reg [63:0] now = 0, now_g = 0;
  assign now_gray = now_g;
  wire [63:0] now_n = time_req2 != time_ack ? time_set : now + 1;
  always @(posedge sclk)
    if (srst) begin now <= 0; now_g <= 0; time_ack <= time_req2; end
    else if (stb) begin
      now <= now_n; now_g <= now_n ^ (now_n >> 1);
      if (time_req2 != time_ack) time_ack <= time_req2;
    end
  // Setting the time jumps the counter: its Gray copy then changes in many
  // bits at once and the bus side may see one mixed value. The bus side
  // reads the time only after time_ack, 4 bus clocks later (see regs).

  // -- tx ----------------------------------------------------------------------------------
  wire        e_present = tx_entry[115], e_sob = tx_entry[114], e_eob = tx_entry[113], e_timed = tx_entry[112];
  wire [63:0] e_at      = tx_entry[111:48];
  wire [47:0] e_data    = tx_entry[47:0];
  localparam IDLE = 0, BURST = 1, DISCARD = 2;
  reg [1:0]  state = IDLE;
  reg        gap = 0;                  // in an underflow: the DAC is silent
  reg        gapped = 0;               // this burst had an underflow: no BURST_ACK
  reg [15:0] underflows = 0, lates = 0, burst_acks = 0, cdc_lost = 0;

  // At a strobe, in IDLE or BURST, the entry at the head decides:
  //   timed START_OF_BURST, time ahead   wait (a burst in progress ends)
  //   timed START_OF_BURST, time passed  LATE: discard to END_OF_BURST
  //   no sample                          END_OF_BURST or abort: the burst ends
  //   else                               play it; END_OF_BURST ends the burst
  // `fresh`: the head starts a new burst (none is playing, or it carries
  // START_OF_BURST), so the old burst's gap does not count against it.
  wire timed = tx_valid && e_sob && e_timed;
  wire fresh = state != BURST || e_sob;
  wire early = timed && e_at > now;
  wire late  = timed && e_at < now;
  wire live  = stb && state != DISCARD && tx_valid && !early;   // the head is used now
  wire play  = live && !late && e_present;
  wire resync = state == DISCARD && tx_valid && e_sob;     // next burst's start, left in place
  assign tx_take = live || (state == DISCARD && tx_valid && !resync);

  always @(posedge sclk) begin
    if (srst) begin
      state <= IDLE; gap <= 0; gapped <= 0;
    end else begin
      if (live) begin
        gap <= 0;
        if (late) begin state <= e_eob ? IDLE : DISCARD; gapped <= 0; end
        else if (!e_present || e_eob) begin
          // one ack per burst that played through without a gap. A burst
          // starting at this entry (fresh) had no gap: acked if the entry
          // has a sample. One that started earlier: acked unless gapped
          // (its samples after the underflow played shifted). So an entry
          // without a sample acks nothing in idle, and the abort entry
          // (sob = 1, no sample) ends the open burst with no ack.
          state <= IDLE; gapped <= 0;
        end else begin
          if (fresh) gapped <= 0;               // a new burst starts here
          state <= BURST;
        end
      end
      if (stb && state == BURST && early) begin state <= IDLE; gap <= 0; gapped <= 0; end
      if (stb && state == BURST && !tx_valid) begin gap <= 1; gapped <= 1; end
      if (state == DISCARD && tx_valid && (e_eob || e_sob)) state <= IDLE;
    end
    // a gap means the DAC is silent: antenna switches and the PA follow
    tx_active <= !srst && state == BURST && !gap;
  end
  // one wire for the DAC and for the loopback source, so a bench checks
  // what the DAC really gets
  wire [47:0] dac_now = play ? e_data : 48'd0;
  always @(posedge sclk) if (srst) dac <= 0; else if (stb) dac <= dac_now;

  // -- rx ----------------------------------------------------------------------------------
  wire [11:0] t = now[11:0];
  wire [47:0] pattern = {t * 12'd13 + 12'd5, t * 12'd7, ~t, t};
  wire [47:0] rx_sample = rx_source == 2'd1 ? pattern : rx_source == 2'd2 ? dac_now : adc;
  assign rx_valid = stb;
  assign rx_entry = {now, rx_sample};

  // The event counters. srst rises at any moment of sclk (b210's reset
  // bridge asserts it asynchronously, so that it acts with the clock
  // stopped), and nothing resets these counters: a multi-bit register that
  // loaded from srst could take an edge in the middle of srst's change and
  // update some bits and not others - a half-done increment, a value the
  // count never had, which its Gray code would carry as a many-bit jump.
  // So each event is first a one-bit register (ev_*: it may resolve late,
  // as a synchroniser's first stage does) and the counters add those bits
  // one clock later: a counter's D and enable come from flip-flops only,
  // it moves by exactly 0 or 1 per edge, and its registered Gray code by
  // at most one bit. scripts/cdc_lint.py checks this on the netlist (no
  // multi-bit register loads from an asynchronously asserted reset).
  reg ev_late = 0, ev_ack = 0, ev_under = 0, ev_lost = 0;
  always @(posedge sclk) begin
    ev_late  <= !srst && live && late;
    ev_ack   <= !srst && live && !late && (!e_present || e_eob) && (fresh ? e_present : !gapped);
    ev_under <= !srst && stb && state == BURST && !tx_valid && !gap;
    ev_lost  <= stb && rx_full;
    lates      <= lates      + {15'd0, ev_late};
    burst_acks <= burst_acks + {15'd0, ev_ack};
    underflows <= underflows + {15'd0, ev_under};
    cdc_lost   <= cdc_lost   + {15'd0, ev_lost};
  end

  // the clock itself, not the strobe: a slow strobe divider must not look
  // like a stopped clock
  reg [1:0] hb = 0;
  always @(posedge sclk) hb <= hb + 1;
  assign sclk_alive = hb[1];

  // The counters cross to the bus clock as gray_sync requires: Gray-coded in a
  // register, as `now` is. Gray computed by gates (gray16 of the count) can
  // glitch while the count carries, and a synchroniser that samples the
  // glitch holds a value the counter never had. Each counter moves by at most
  // 1 per sclk, so its registered Gray code changes one bit at a time.
  reg [15:0] cdc_lost_g = 0, underflow_g = 0, late_g = 0, burst_ack_g = 0;
  reg [15:0] ticks = 0, ticks_g = 0;
  always @(posedge sclk) begin
    cdc_lost_g <= gray16(cdc_lost); underflow_g <= gray16(underflows);
    late_g <= gray16(lates); burst_ack_g <= gray16(burst_acks);
    ticks <= ticks + {15'd0, tick}; ticks_g <= gray16(ticks);
  end
  assign ticks_gray     = ticks_g;
  assign cdc_lost_gray  = cdc_lost_g;
  assign underflow_gray = underflow_g;
  assign late_gray      = late_g;
  assign burst_ack_gray = burst_ack_g;
endmodule

`default_nettype wire
