`timescale 1ns/1ps
//==============================================================================
// msg_buffer : message buffer with static TX / RX split   (spec PE-ARCH-001 s10, s12.4)
//
// One memory array of 2**BUF_AW words.  TX region = [0, split), RX region =
// [split, DEPTH).  Each region is a circular FIFO with its own relative read /
// write pointers and occupancy counter.
//
//  Host side  : register bus (offsets, word addressed inside the block)
//      0x0 BUF_TXDATA  W  push to TX region.  Full -> word dropped, tx_overflow pulse.
//                      R  reads 0.
//      0x1 BUF_RXDATA  R  pop RX head (empty -> reads 0, no pop).  Write ignored.
//      0x2 BUF_STATUS  RO [4:0] tx_count [9:5] rx_count [10] tx_full [11] tx_empty
//                         [12] rx_full [13] rx_empty   (counts are 5 bits wide; the
//                         layout is fixed for BUF_AW <= 4)
//      0x3 BUF_SPLIT   RW TX region size (reset DEPTH/2).  Reads back the stored
//                      (clamped) programmed value, NOT necessarily the active one.
//                      Writes of 0 are clamped to 1, writes >= DEPTH to DEPTH-1.
//                      The programmed value becomes the active split only when
//                      flush_tx and flush_rx are both high in the same cycle (or reset).
//  Engine side: eng_tx_pop / eng_tx_data (head, combinational, 0 when empty),
//               eng_rx_push / eng_rx_data.
//
// Ports
//   clk, rst_n        : clock, async active-low reset (split := DEPTH/2, both empty)
//   soft_rst          : synchronous, empties both regions, keeps the active split (a
//                       double flush in the same cycle still applies BUF_SPLIT: the supervisor
//                       holds soft_rst while GEN = 0, and the host must be able to program the
//                       split before setting GEN)
//   reg_sel           : 1-cycle strobe for this slave
//   reg_we            : 1 = write, 0 = read
//   reg_addr[7:0]     : offset inside the block
//   reg_wdata         : write data
//   reg_rdata         : COMBINATIONAL read data, valid in the reg_sel cycle, shows the state
//                       before the access (0 when reg_sel = 0).  RX pop happens at the clock edge
//                       that ends the reg_sel cycle.
//   flush_tx/flush_rx : 1-cycle pulses; each empties its region.  Both in the same
//                       cycle also loads the BUF_SPLIT value as the active split.
//   tx_empty/tx_full/rx_empty/rx_full, tx_count/rx_count [BUF_AW:0] : status (current state)
//   tx_became_empty   : TX region went non-empty -> empty by a pop (not by flush/soft_rst)
//   rx_became_nonempty: RX region went empty -> non-empty by an accepted push
//   rx_overrun        : engine pushed while RX full (word dropped)
//   tx_overflow       : host pushed while TX full (word dropped)
//
// Timing conventions / decisions
//   * All four event pulses are REGISTERED: they are high for one cycle, in the cycle
//     after the clock edge at which the event happened (i.e. aligned with the new
//     tx_empty / rx_empty state).
//   * Precedence per region: soft_rst > flush > push/pop.  A push/pop coinciding
//     with a flush of its region is ignored (no overflow/overrun pulse either).
//   * Full/empty are judged on the state BEFORE the edge: a push into a full region is
//     dropped (and pulses) even if a pop happens in the same cycle; a pop of an empty
//     region is ignored even if a push happens in the same cycle.  Simultaneous push
//     and pop on a region that is neither full nor empty leaves the count unchanged.
//   * BUS_W: data width, must be >= 16.
//==============================================================================
module msg_buffer #(
  parameter BUS_W  = 16,
  parameter BUF_AW = 4
) (
  input  wire              clk,
  input  wire              rst_n,
  input  wire              soft_rst,
  // register bus
  input  wire              reg_sel,
  input  wire              reg_we,
  input  wire [7:0]        reg_addr,
  input  wire [BUS_W-1:0]  reg_wdata,
  output reg  [BUS_W-1:0]  reg_rdata,
  // control
  input  wire              flush_tx,
  input  wire              flush_rx,
  // engine TX side
  input  wire              eng_tx_pop,
  output wire [BUS_W-1:0]  eng_tx_data,
  output wire              tx_empty,
  output wire              tx_full,
  // engine RX side
  input  wire              eng_rx_push,
  input  wire [BUS_W-1:0]  eng_rx_data,
  output wire              rx_full,
  output wire              rx_empty,
  // occupancy
  output wire [BUF_AW:0]   tx_count,
  output wire [BUF_AW:0]   rx_count,
  // event pulses (registered)
  output reg               tx_became_empty,
  output reg               rx_became_nonempty,
  output reg               rx_overrun,
  output reg               tx_overflow
);

  localparam DEPTH = (1 << BUF_AW);
  // sized copies of the depth constants (keep the 32-bit integer math out of the 5-bit datapath)
  localparam [BUF_AW:0] DEPTH_W    = {1'b1, {BUF_AW{1'b0}}};            // DEPTH
  localparam [BUF_AW:0] DEPTH_HALF = {2'b01, {(BUF_AW-1){1'b0}}};      // DEPTH / 2
  localparam [BUF_AW:0] DEPTH_M1   = {1'b0, {BUF_AW{1'b1}}};            // DEPTH - 1

  reg [BUS_W-1:0] mem [0:DEPTH-1];

  reg [BUF_AW:0]   split_act;   // active TX region size
  reg [BUF_AW:0]   split_reg;   // programmed (BUF_SPLIT)
  reg [BUF_AW-1:0] tx_rp, tx_wp, rx_rp, rx_wp;   // relative pointers
  reg [BUF_AW:0]   tx_cnt, rx_cnt;

  wire [BUF_AW:0] tx_size = split_act;
  wire [BUF_AW:0] rx_size = DEPTH_W - split_act;

  assign tx_count = tx_cnt;
  assign rx_count = rx_cnt;
  assign tx_empty = (tx_cnt == {(BUF_AW+1){1'b0}});
  assign rx_empty = (rx_cnt == {(BUF_AW+1){1'b0}});
  assign tx_full  = (tx_cnt == tx_size);
  assign rx_full  = (rx_cnt == rx_size);

  // physical addresses
  wire [BUF_AW-1:0] tx_raddr = tx_rp;
  wire [BUF_AW-1:0] tx_waddr = tx_wp;
  wire [BUF_AW-1:0] rx_raddr = split_act[BUF_AW-1:0] + rx_rp;
  wire [BUF_AW-1:0] rx_waddr = split_act[BUF_AW-1:0] + rx_wp;

  assign eng_tx_data = tx_empty ? {BUS_W{1'b0}} : mem[tx_raddr];
  wire [BUS_W-1:0] rx_head = rx_empty ? {BUS_W{1'b0}} : mem[rx_raddr];

  // ---- decode --------------------------------------------------------------
  wire host_push     = reg_sel &  reg_we & (reg_addr == 8'h00);
  wire host_pop      = reg_sel & ~reg_we & (reg_addr == 8'h01);
  wire host_split_wr = reg_sel &  reg_we & (reg_addr == 8'h03);

  wire tx_clr = soft_rst | flush_tx;
  wire rx_clr = soft_rst | flush_rx;

  wire tx_push = host_push   & ~tx_full  & ~tx_clr;
  wire tx_pop  = eng_tx_pop  & ~tx_empty & ~tx_clr;
  wire rx_push = eng_rx_push & ~rx_full  & ~rx_clr;
  wire rx_pop  = host_pop    & ~rx_empty & ~rx_clr;

  function [BUF_AW-1:0] nxt;
    input [BUF_AW-1:0] p;
    input [BUF_AW:0]   size;
    begin
      if (({1'b0, p} + 1) >= size) nxt = {BUF_AW{1'b0}};
      else                         nxt = p + 1'b1;
    end
  endfunction

  function [BUF_AW:0] clamp_split;
    input [BUS_W-1:0] v;
    begin
      if (v == {BUS_W{1'b0}})  clamp_split = 1;
      else if (v >= DEPTH)     clamp_split = DEPTH_M1;
      else                     clamp_split = v[BUF_AW:0];
    end
  endfunction

  // ---- storage (no reset) ----------------------------------------------------
  always @(posedge clk) begin
    if (tx_push) mem[tx_waddr] <= reg_wdata;
    if (rx_push) mem[rx_waddr] <= eng_rx_data;
  end

  // ---- control state -----------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      split_act          <= DEPTH_HALF;
      split_reg          <= DEPTH_HALF;
      tx_rp <= {BUF_AW{1'b0}}; tx_wp <= {BUF_AW{1'b0}};
      rx_rp <= {BUF_AW{1'b0}}; rx_wp <= {BUF_AW{1'b0}};
      tx_cnt <= {(BUF_AW+1){1'b0}};
      rx_cnt <= {(BUF_AW+1){1'b0}};
      tx_became_empty    <= 1'b0;
      rx_became_nonempty <= 1'b0;
      rx_overrun         <= 1'b0;
      tx_overflow        <= 1'b0;
    end else begin
      tx_became_empty    <= 1'b0;
      rx_became_nonempty <= 1'b0;
      rx_overrun         <= 1'b0;
      tx_overflow        <= 1'b0;

      if (host_split_wr) split_reg <= clamp_split(reg_wdata);

      if (flush_tx && flush_rx) split_act <= split_reg;   // also while soft_rst (GEN=0): spec 8.2

      // TX region
      if (tx_clr) begin
        tx_rp <= {BUF_AW{1'b0}}; tx_wp <= {BUF_AW{1'b0}};
        tx_cnt <= {(BUF_AW+1){1'b0}};
      end else begin
        if (tx_push) tx_wp <= nxt(tx_wp, tx_size);
        if (tx_pop)  tx_rp <= nxt(tx_rp, tx_size);
        if (tx_push & ~tx_pop)      tx_cnt <= tx_cnt + 1'b1;
        else if (~tx_push & tx_pop) tx_cnt <= tx_cnt - 1'b1;
        if (host_push & tx_full)                       tx_overflow     <= 1'b1;
        if (tx_pop & ~tx_push & (tx_cnt == 1))         tx_became_empty <= 1'b1;
      end

      // RX region
      if (rx_clr) begin
        rx_rp <= {BUF_AW{1'b0}}; rx_wp <= {BUF_AW{1'b0}};
        rx_cnt <= {(BUF_AW+1){1'b0}};
      end else begin
        if (rx_push) rx_wp <= nxt(rx_wp, rx_size);
        if (rx_pop)  rx_rp <= nxt(rx_rp, rx_size);
        if (rx_push & ~rx_pop)      rx_cnt <= rx_cnt + 1'b1;
        else if (~rx_push & rx_pop) rx_cnt <= rx_cnt - 1'b1;
        if (eng_rx_push & rx_full)                     rx_overrun         <= 1'b1;
        if (rx_push & rx_empty)                        rx_became_nonempty <= 1'b1;
      end
    end
  end

  // ---- register read (combinational) -------------------------------------------
  wire [4:0] txc5 = tx_cnt;   // truncated / zero-extended to the fixed 5-bit field
  wire [4:0] rxc5 = rx_cnt;
  wire [13:0] status14 = {rx_empty, rx_full, tx_empty, tx_full, rxc5, txc5};

  always @* begin
    reg_rdata = {BUS_W{1'b0}};
    if (reg_sel) begin
      case (reg_addr)
        8'h01:   reg_rdata = rx_head;
        8'h02:   reg_rdata[13:0]       = status14;
        8'h03:   reg_rdata[BUF_AW:0]   = split_reg;
        default: reg_rdata = {BUS_W{1'b0}};
      endcase
    end
  end

endmodule
