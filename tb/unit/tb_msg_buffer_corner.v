`timescale 1ns/1ps
// Adversarial corner-case tests for msg_buffer (review pass).
//  C1  spec 8.2/10: "Writing FLUSH_TX and FLUSH_RX together re-applies BUF_SPLIT" - must also hold
//      while soft_rst (GEN = 0, the reset state of the supervisor) is high.
//  C2  soft_rst held: host pushes are dropped silently (no overflow pulse), BUF_SPLIT writes still work,
//      flush + soft_rst keep both regions empty.
//  C3  supervisor-style sequence: GEN|FLUSH_TX|FLUSH_RX written in one go -> soft_rst falls in the same
//      cycle as the double flush; split applied, push in the cycle right after the flush is accepted.
//  C4  BUS_W = 32: upper data bits preserved in both regions, status layout, split readback and clamp.
//  C5  BUF_AW = 1 and BUF_AW = 2 (smallest arrays): reset split, capacities, ordering, wraps.
//  C6  no X on any output after reset (storage is not reset) and before data is written.
//  C7  continuous (back-to-back) host reads of BUF_RXDATA pop one word per cycle, continuous engine pushes.
//  C8  split write in the same cycle as the double flush uses the OLD programmed value (documented).
module tb_msg_buffer_corner;
  integer errors = 0;
  integer seed = 32'h0C0F4E55;
  `include "tb_utils.vh"

  reg clk = 0, rst_n = 0, soft_rst = 0;
  always #5 clk = ~clk;

  // ------------------------------------------------------------ DUT A : BUS_W=32, BUF_AW=4
  reg         sel = 0, we = 0, ftx = 0, frx = 0, epop = 0, epush = 0;
  reg  [7:0]  addr = 0;
  reg  [31:0] wd = 0, erxd = 0;
  wire [31:0] rd, etxd;
  wire        te, tf, rf, re, tbe, rbn, ovr, tov;
  wire [4:0]  tc, rc;
  msg_buffer #(.BUS_W(32), .BUF_AW(4)) dut (
    .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst), .reg_sel(sel), .reg_we(we), .reg_addr(addr),
    .reg_wdata(wd), .reg_rdata(rd), .flush_tx(ftx), .flush_rx(frx),
    .eng_tx_pop(epop), .eng_tx_data(etxd), .tx_empty(te), .tx_full(tf),
    .eng_rx_push(epush), .eng_rx_data(erxd), .rx_full(rf), .rx_empty(re),
    .tx_count(tc), .rx_count(rc),
    .tx_became_empty(tbe), .rx_became_nonempty(rbn), .rx_overrun(ovr), .tx_overflow(tov));

  // ------------------------------------------------------------ DUT B : BUF_AW=1 (DEPTH 2)
  reg         b_sel = 0, b_we = 0, b_ftx = 0, b_frx = 0, b_pop = 0, b_push = 0;
  reg  [7:0]  b_addr = 0;
  reg  [15:0] b_wd = 0, b_rxd = 0;
  wire [15:0] b_rd, b_txd;
  wire        b_te, b_tf, b_rf, b_re, b_tbe, b_rbn, b_ovr, b_tov;
  wire [1:0]  b_tc, b_rc;
  msg_buffer #(.BUS_W(16), .BUF_AW(1)) dut_b (
    .clk(clk), .rst_n(rst_n), .soft_rst(1'b0), .reg_sel(b_sel), .reg_we(b_we), .reg_addr(b_addr),
    .reg_wdata(b_wd), .reg_rdata(b_rd), .flush_tx(b_ftx), .flush_rx(b_frx),
    .eng_tx_pop(b_pop), .eng_tx_data(b_txd), .tx_empty(b_te), .tx_full(b_tf),
    .eng_rx_push(b_push), .eng_rx_data(b_rxd), .rx_full(b_rf), .rx_empty(b_re),
    .tx_count(b_tc), .rx_count(b_rc),
    .tx_became_empty(b_tbe), .rx_became_nonempty(b_rbn), .rx_overrun(b_ovr), .tx_overflow(b_tov));

  // ------------------------------------------------------------ DUT C : BUF_AW=2 (DEPTH 4)
  reg         c_sel = 0, c_we = 0, c_ftx = 0, c_frx = 0, c_pop = 0, c_push = 0;
  reg  [7:0]  c_addr = 0;
  reg  [15:0] c_wd = 0, c_rxd = 0;
  wire [15:0] c_rd, c_txd;
  wire        c_te, c_tf, c_rf, c_re, c_tbe, c_rbn, c_ovr, c_tov;
  wire [2:0]  c_tc, c_rc;
  msg_buffer #(.BUS_W(16), .BUF_AW(2)) dut_c (
    .clk(clk), .rst_n(rst_n), .soft_rst(1'b0), .reg_sel(c_sel), .reg_we(c_we), .reg_addr(c_addr),
    .reg_wdata(c_wd), .reg_rdata(c_rd), .flush_tx(c_ftx), .flush_rx(c_frx),
    .eng_tx_pop(c_pop), .eng_tx_data(c_txd), .tx_empty(c_te), .tx_full(c_tf),
    .eng_rx_push(c_push), .eng_rx_data(c_rxd), .rx_full(c_rf), .rx_empty(c_re),
    .tx_count(c_tc), .rx_count(c_rc),
    .tx_became_empty(c_tbe), .rx_became_nonempty(c_rbn), .rx_overrun(c_ovr), .tx_overflow(c_tov));

  // ------------------------------------------------------------ helpers (DUT A) : all start/end 1 ns after an edge
  task idle_a; begin sel = 0; we = 0; ftx = 0; frx = 0; epop = 0; epush = 0; soft_rst = 0; end endtask
  task step; begin @(posedge clk); #1; idle_a; end endtask
  task hpush(input [31:0] d); begin sel = 1; we = 1; addr = 0; wd = d; step; end endtask
  task hpop(output [31:0] d); begin sel = 1; we = 0; addr = 1; #1; d = rd; step; end endtask
  task hwr(input [7:0] a, input [31:0] d); begin sel = 1; we = 1; addr = a; wd = d; step; end endtask
  task hrd(input [7:0] a, output [31:0] d); begin sel = 1; we = 0; addr = a; #1; d = rd; step; end endtask
  task epu(input [31:0] d); begin epush = 1; erxd = d; step; end endtask
  task epo(output [31:0] d); begin epop = 1; #1; d = etxd; step; end endtask

  // capacity probes (leave both regions full)
  integer cap_t, cap_r, q;
  task probe_caps;
    begin
      cap_t = 0; cap_r = 0;
      for (q = 0; q < 20; q = q + 1) begin hpush(32'hA0000000 + q); if (!tov) cap_t = cap_t + 1; end
      for (q = 0; q < 20; q = q + 1) begin epu(32'hB0000000 + q);   if (!ovr) cap_r = cap_r + 1; end
    end
  endtask

  reg [31:0] d, d2;
  integer i, k;
  reg [15:0] bd;
  initial begin
    if ($value$plusargs("seed=%d", seed)) ;
    $display("tb_msg_buffer_corner seed=%0d", seed);
    #22 rst_n = 1;
    @(posedge clk); #1;

    // ---- C6: no X on outputs after reset, mem still uninitialised
    `CHECK(^{rd, etxd, te, tf, rf, re, tc, rc, tbe, rbn, ovr, tov} !== 1'bx, "C6 no X on A outputs after reset")
    `CHECK(etxd === 32'h0, "C6 empty TX head reads 0 although storage is X")
    sel = 1; we = 0; addr = 1; #1;
    `CHECK(rd === 32'h0, "C6 empty RX head reads 0 although storage is X")
    step;
    `CHECK(^{b_rd, b_txd, b_te, b_tf, b_rf, b_re, b_tc, b_rc} !== 1'bx, "C6 no X on B outputs after reset")
    `CHECK(^{c_rd, c_txd, c_te, c_tf, c_rf, c_re, c_tc, c_rc} !== 1'bx, "C6 no X on C outputs after reset")

    // ---- C4: BUS_W = 32
    hrd(3, d);  `CHECK(d === 32'd8, "C4 reset split 8")
    hrd(2, d);  `CHECK(d === 32'h0000_2800, "C4 reset status 0x2800")
    for (i = 0; i < 8; i = i + 1) hpush(32'hCAFE0000 + (i << 24) + i);
    for (i = 0; i < 8; i = i + 1) epu(32'hF00D0000 + (i << 24) + i);
    hrd(2, d);
    `CHECK(d[4:0] === 5'd8 && d[9:5] === 5'd8 && d[10] === 1'b1 && d[11] === 1'b0 && d[12] === 1'b1 && d[13] === 1'b0 && d[31:14] === 18'b0,
           "C4 status fields tx8 rx8 txfull rxfull, upper bits zero")
    for (i = 0; i < 8; i = i + 1) begin
      epo(d);  `CHECK(d === 32'hCAFE0000 + (i << 24) + i, "C4 TX data keeps all 32 bits")
      hpop(d); `CHECK(d === 32'hF00D0000 + (i << 24) + i, "C4 RX data keeps all 32 bits")
    end
    hwr(3, 32'h0001_0003); hrd(3, d);
    `CHECK(d === 32'd15, "C4 split write with upper bits set (value > DEPTH) clamps to 15")
    hwr(3, 32'h8000_0000); hrd(3, d);
    `CHECK(d === 32'd15, "C4 split write 0x80000000 clamps to 15 (not truncated to 0 -> 1)")
    hwr(3, 32'h0001_0000); hrd(3, d);
    `CHECK(d === 32'd15, "C4 split write 0x00010000 clamps to 15 (low 16 bits are zero)")
    hwr(3, 32'd8);

    // ---- C1: split re-applied by a double flush while soft_rst is high
    hwr(3, 32'd12);
    soft_rst = 1; ftx = 1; frx = 1; step;
    probe_caps;
    `CHECK(cap_t === 12, "C1 soft_rst + double flush applies programmed split 12 (TX capacity)")
    `CHECK(cap_r === 4,  "C1 soft_rst + double flush applies programmed split 12 (RX capacity 4)")
    soft_rst = 1; ftx = 1; frx = 1; step;     // leave empty, same split
    hwr(3, 32'd3);
    soft_rst = 1; step;                       // soft_rst alone must NOT apply it
    probe_caps;
    `CHECK(cap_t === 12 && cap_r === 4, "C1 soft_rst alone keeps the active split")
    ftx = 1; frx = 1; step;
    probe_caps;
    `CHECK(cap_t === 3 && cap_r === 13, "C1 plain double flush applies 3")
    ftx = 1; frx = 1; step;

    // ---- C2: soft_rst held for several cycles (GEN = 0): pushes dropped silently, split writes still work
    soft_rst = 1; sel = 1; we = 1; addr = 0; wd = 32'h1111; @(posedge clk); #1;
    `CHECK(tov === 1'b0 && tc === 0, "C2 host push during soft_rst: dropped, no overflow pulse")
    sel = 1; we = 1; addr = 3; wd = 32'd5; @(posedge clk); #1;
    epush = 1; erxd = 32'h2222; @(posedge clk); #1;
    `CHECK(ovr === 1'b0 && rc === 0 && rbn === 1'b0, "C2 engine push during soft_rst: dropped, no pulses")
    soft_rst = 1; ftx = 1; frx = 1; @(posedge clk); #1;       // flush pair under soft_rst: split 5 applied
    idle_a;
    hrd(3, d); `CHECK(d === 32'd5, "C2 BUF_SPLIT write accepted during soft_rst")
    probe_caps;
    `CHECK(cap_t === 5 && cap_r === 11, "C2 split written + flushed under soft_rst takes effect after GEN=1")
    ftx = 1; frx = 1; step;

    // ---- C3: supervisor style: BUF_SPLIT then GEN=1|FLUSH_TX|FLUSH_RX; flush pulse arrives 1 cycle after the write
    hwr(3, 32'd6);
    soft_rst = 1; step;                        // GEN=0 holds
    // cycle with flush pulses AND soft_rst already released (gen_q and flush_q rise on the same edge)
    ftx = 1; frx = 1; step;
    hpush(32'h77);                              // push in the cycle right after the flush
    `CHECK(tc === 1 && tov === 1'b0, "C3 push right after the double flush accepted")
    epu(32'h88);
    `CHECK(rc === 1 && rbn === 1'b1, "C3 engine push right after flush accepted")
    ftx = 1; frx = 1; sel = 1; we = 1; addr = 0; wd = 32'h99; epush = 1; erxd = 32'h9A; step;
    `CHECK(tc === 0 && rc === 0 && tov === 1'b0 && ovr === 1'b0 && rbn === 1'b0 && tbe === 1'b0,
           "C3 push in the same cycle as the double flush: dropped, no pulses")
    probe_caps;
    `CHECK(cap_t === 6 && cap_r === 10, "C3 capacity 6/10")
    ftx = 1; frx = 1; step;

    // ---- C8: BUF_SPLIT write in the same cycle as the double flush -> old programmed value used
    hwr(3, 32'd9); ftx = 1; frx = 1; step;     // active 9
    sel = 1; we = 1; addr = 3; wd = 32'd2; ftx = 1; frx = 1; step;
    hrd(3, d); `CHECK(d === 32'd2, "C8 write in flush cycle is stored")
    probe_caps;
    `CHECK(cap_t === 9 && cap_r === 7, "C8 split written in the flush cycle is applied only by the NEXT double flush")
    ftx = 1; frx = 1; step; probe_caps;
    `CHECK(cap_t === 2 && cap_r === 14, "C8 next double flush applies 2")
    hwr(3, 32'd8); ftx = 1; frx = 1; step;

    // ---- C7: back-to-back host reads pop one word per cycle, back-to-back engine pushes
    for (i = 0; i < 8; i = i + 1) begin epush = 1; erxd = 32'h500 + i; @(posedge clk); #1; end
    idle_a;
    `CHECK(rc === 8 && rf === 1'b1, "C7 eight consecutive pushes accepted")
    sel = 1; we = 0; addr = 1;
    for (i = 0; i < 8; i = i + 1) begin
      #1; `CHECK(rd === 32'h500 + i, "C7 consecutive RX reads return successive words")
      @(posedge clk); #1;
      `CHECK(rc === 7 - i, "C7 count decrements each cycle")
    end
    idle_a;
    `CHECK(re === 1'b1, "C7 RX empty after 8 back-to-back reads")
    // consecutive engine pops with a host push stream behind it
    for (i = 0; i < 8; i = i + 1) begin sel = 1; we = 1; addr = 0; wd = 32'h700 + i; @(posedge clk); #1; end
    idle_a;
    for (i = 0; i < 8; i = i + 1) begin
      epop = 1; #1; `CHECK(etxd === 32'h700 + i, "C7 consecutive TX pops return successive words")
      @(posedge clk); #1;
    end
    idle_a;
    `CHECK(te === 1'b1 && tbe === 1'b1, "C7 TX empty after the last back-to-back pop, pulse present")
    step;
    `CHECK(tbe === 1'b0, "C7 became_empty pulse is a single cycle")

    // ---- C5: BUF_AW = 1  (TX 1 word, RX 1 word)
    b_sel = 1; b_we = 0; b_addr = 3; #1;
    `CHECK(b_rd === 16'd1, "C5 AW=1 reset split = 1")
    @(posedge clk); #1; b_sel = 0;
    b_sel = 1; b_we = 1; b_addr = 0; b_wd = 16'h1A; @(posedge clk); #1; b_sel = 0;
    `CHECK(b_tf === 1'b1 && b_tc === 1 && b_tov === 1'b0, "C5 AW=1 TX holds 1 word")
    b_sel = 1; b_we = 1; b_addr = 0; b_wd = 16'h1B; @(posedge clk); #1; b_sel = 0;
    `CHECK(b_tov === 1'b1 && b_tc === 1, "C5 AW=1 second push overflows")
    b_pop = 1; #1; bd = b_txd; @(posedge clk); #1; b_pop = 0;
    `CHECK(bd === 16'h1A && b_te === 1'b1 && b_tbe === 1'b1, "C5 AW=1 TX pop returns the first word, empty")
    b_push = 1; b_rxd = 16'h2A; @(posedge clk); #1; b_push = 0;
    `CHECK(b_rf === 1'b1 && b_rc === 1 && b_rbn === 1'b1, "C5 AW=1 RX holds 1 word")
    b_push = 1; b_rxd = 16'h2B; @(posedge clk); #1; b_push = 0;
    `CHECK(b_ovr === 1'b1 && b_rc === 1, "C5 AW=1 RX overrun")
    b_sel = 1; b_we = 0; b_addr = 1; #1; bd = b_rd; @(posedge clk); #1; b_sel = 0;
    `CHECK(bd === 16'h2A && b_re === 1'b1, "C5 AW=1 RX pop")
    for (i = 0; i < 10; i = i + 1) begin           // wraps of the 1-entry regions
      b_sel = 1; b_we = 1; b_addr = 0; b_wd = 16'h100 + i; @(posedge clk); #1; b_sel = 0;
      b_pop = 1; #1; bd = b_txd; @(posedge clk); #1; b_pop = 0;
      `CHECK(bd === 16'h100 + i, "C5 AW=1 TX wrap data")
      b_push = 1; b_rxd = 16'h200 + i; @(posedge clk); #1; b_push = 0;
      b_sel = 1; b_we = 0; b_addr = 1; #1; bd = b_rd; @(posedge clk); #1; b_sel = 0;
      `CHECK(bd === 16'h200 + i, "C5 AW=1 RX wrap data")
    end
    b_sel = 1; b_we = 1; b_addr = 3; b_wd = 16'd7; @(posedge clk); #1; b_sel = 0;
    b_sel = 1; b_we = 0; b_addr = 3; #1; `CHECK(b_rd === 16'd1, "C5 AW=1 split clamps to DEPTH-1 = 1")
    @(posedge clk); #1; b_sel = 0;

    // ---- C5: BUF_AW = 2 (DEPTH 4), every split 1..3, 3 passes to wrap
    for (k = 1; k < 4; k = k + 1) begin
      c_sel = 1; c_we = 1; c_addr = 3; c_wd = k; @(posedge clk); #1; c_sel = 0;
      c_ftx = 1; c_frx = 1; @(posedge clk); #1; c_ftx = 0; c_frx = 0;
      for (i = 0; i < 3 * k + 1; i = i + 1) begin
        c_sel = 1; c_we = 1; c_addr = 0; c_wd = 16'h300 + 16'h10 * k + i; @(posedge clk); #1; c_sel = 0;
        if (i % k == k - 1) begin
          `CHECK(c_tf === 1'b1, "C5 AW=2 TX full at k words")
          for (q = 0; q < k; q = q + 1) begin
            c_pop = 1; #1; `CHECK(c_txd === 16'h300 + 16'h10 * k + i - (k - 1) + q, "C5 AW=2 TX order")
            @(posedge clk); #1; c_pop = 0;
          end
        end
      end
      for (i = 0; i < 4 - k; i = i + 1) begin c_push = 1; c_rxd = 16'h400 + i; @(posedge clk); #1; c_push = 0; end
      `CHECK(c_rf === 1'b1 && c_rc === 4 - k, "C5 AW=2 RX full at 4-k words")
      for (i = 0; i < 4 - k; i = i + 1) begin
        c_sel = 1; c_we = 0; c_addr = 1; #1; `CHECK(c_rd === 16'h400 + i, "C5 AW=2 RX order")
        @(posedge clk); #1; c_sel = 0;
      end
    end

    `TB_SUMMARY
    $finish;
  end
endmodule
