// SPDX-License-Identifier: GPL-3.0-or-later
//
// protocol.vh - the packet constants of docs/PROTOCOL.md 2, shared by every
// block that builds or checks a packet header (command, events, rx_framer,
// tx_deframer), and the protocol version regs.v reports. Included inside a
// module body: `include "protocol.vh".
//
// Header word 0: version [31:28], [27:26] zero, channels [25:24],
// format [23:20], type [19:16], length [15:0]. Header word 1: [31:20] zero,
// flags [19:16], sequence [15:0].

// packet header version, header word 0 bits 31:28 (the packet layout)
localparam [3:0] VERSION   = 4'd1;
// The protocol's version as a whole (registers, rules), register 0x001
// [31:16] (regs.v): what a host can check before it uses an image (the
// host does not check it yet).
//   2: a start of sc16 with two channels in 1R1T is refused and rx_ctrl
//      bit 2 says so; a lost sample path abandons the rx packet in
//      progress (1 sent it zero-filled) and ends any tx burst; a time set
//      copies its value when accepted, and a sample-path reset cancels it;
//      0x005 counts strobes, undisturbed by a time set (PROTOCOL.md 6)
localparam [15:0] PROTOCOL_VERSION = 16'd2;
// packet types, header word 0 bits 19:16
localparam [3:0] T_RX      = 4'd0;
localparam [3:0] T_TX      = 4'd1;
localparam [3:0] T_COMMAND = 4'd2;
localparam [3:0] T_RESULT  = 4'd3;
localparam [3:0] T_EVENT   = 4'd4;
// flag bit positions in header word 1
localparam integer HAS_TIME       = 16;   // words 2-3 are valid
localparam integer START_OF_BURST = 17;
localparam integer END_OF_BURST   = 18;
localparam integer OVERFLOW       = 19;   // rx samples were dropped before this packet
