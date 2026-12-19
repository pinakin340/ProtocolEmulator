`timescale 1ns/1ps
// Adversarial corner-case tests for irq_aggregator (review pass).
//  Q1  N_SRC = 1 (degenerate), BUS_W = 16
//  Q2  BUS_W = 64, N_SRC = 16: upper write bits ignored, upper read bits zero, IRQ_ID bit 15 position
//  Q3  event in the same cycle as an IRQ_ENABLE write: irq reflects both one cycle later, no loss
//  Q4  W1C and IRQ_ENABLE writes never touch each other's register
//  Q5  every pair (i, j) of simultaneously pending+enabled sources: IRQ_ID = min(i, j)
//  Q6  no X on any output after reset, before any access
module tb_irq_aggregator_corner;
  integer errors = 0;
  integer seed = 32'h51C0DE01;
  `include "tb_utils.vh"

  reg clk = 0, rst_n = 0;
  always #5 clk = ~clk;
  reg         sel = 0, we = 0;
  reg  [7:0]  addr = 0;
  reg  [63:0] wd = 0;
  reg  [15:0] ss = 0;

  wire [63:0] rd64;
  wire        irq64;
  wire [15:0] st64;
  irq_aggregator #(.BUS_W(64), .N_SRC(16)) d64 (
    .clk(clk), .rst_n(rst_n), .reg_sel(sel), .reg_we(we), .reg_addr(addr), .reg_wdata(wd),
    .reg_rdata(rd64), .src_set(ss), .irq(irq64), .status(st64));

  wire [15:0] rd1;
  wire        irq1;
  wire [0:0]  st1;
  irq_aggregator #(.BUS_W(16), .N_SRC(1)) d1 (
    .clk(clk), .rst_n(rst_n), .reg_sel(sel), .reg_we(we), .reg_addr(addr), .reg_wdata(wd[15:0]),
    .reg_rdata(rd1), .src_set(ss[0]), .irq(irq1), .status(st1));

  task step; begin @(posedge clk); #1; sel = 0; we = 0; end endtask
  task wr(input [7:0] a, input [63:0] d); begin sel = 1; we = 1; addr = a; wd = d; step; end endtask
  task rdg(input [7:0] a, output [63:0] d, output [15:0] d1); begin sel = 1; we = 0; addr = a; #1; d = rd64; d1 = rd1; step; end endtask
  task pulse(input [15:0] m); begin ss = m; step; ss = 0; end endtask

  reg [63:0] v; reg [15:0] v1;
  integer i, j;
  initial begin
    if ($value$plusargs("seed=%d", seed)) ;
    $display("tb_irq_aggregator_corner seed=%0d", seed);
    #12;
    `CHECK(^{rd64, irq64, st64, rd1, irq1, st1} !== 1'bx, "Q6 no X in reset")
    rst_n = 1; @(posedge clk); #1;
    `CHECK(^{rd64, irq64, st64, rd1, irq1, st1} !== 1'bx, "Q6 no X after reset")
    sel = 1; we = 0; addr = 2; #1;
    `CHECK(^{rd64, rd1} !== 1'bx, "Q6 no X on reads after reset")
    step;

    // Q1: N_SRC = 1
    wr(1, 64'hFFFF_FFFF_FFFF_FFFF);
    rdg(1, v, v1); `CHECK(v1 === 16'h0001, "Q1 N=1 enable 1 bit")
    pulse(16'h0001);
    `CHECK(irq1 === 1'b1 && st1 === 1'b1, "Q1 N=1 pulse -> irq")
    rdg(2, v, v1); `CHECK(v1 === 16'h8000, "Q1 N=1 IRQ_ID = valid, id 0")
    rdg(3, v, v1); `CHECK(v1 === 16'h0001, "Q1 N=1 IRQ_PEND")
    wr(0, 64'h0000_0000_0000_FFFE);
    `CHECK(irq1 === 1'b1, "Q1 N=1 W1C of other bits keeps it")
    wr(0, 64'h1);
    `CHECK(irq1 === 1'b0 && st1 === 1'b0, "Q1 N=1 W1C clears")
    rdg(2, v, v1); `CHECK(v1 === 16'h0000, "Q1 N=1 IRQ_ID invalid")
    wr(1, 0); wr(0, 16'hFFFF);

    // Q2: BUS_W=64
    wr(1, 64'hFFFF_FFFF_FFFF_A5C3);
    rdg(1, v, v1); `CHECK(v === 64'h0000_0000_0000_A5C3, "Q2 enable keeps 16 bits only")
    pulse(16'h8000);
    rdg(2, v, v1); `CHECK(v === 64'h0000_0000_0000_800F, "Q2 IRQ_ID = 0x800F for source 15")
    wr(0, 64'hFFFF_FFFF_FFFF_0000);
    `CHECK(st64 === 16'h8000, "Q2 W1C upper bits and zeros ignored")
    wr(0, 64'h0000_0001_0000_8000);
    `CHECK(st64 === 16'h0000, "Q2 W1C bit 15 clears; bit 32 write has no effect on status")

    // Q3: event concurrent with an enable write
    wr(1, 0); wr(0, 16'hFFFF);
    sel = 1; we = 1; addr = 1; wd = 64'h0004; ss = 16'h0004; @(posedge clk); #1; sel = 0; we = 0; ss = 0;
    `CHECK(st64 === 16'h0004 && irq64 === 1'b1, "Q3 event + enable write in the same cycle -> irq next cycle")
    wr(0, 16'hFFFF); wr(1, 0);

    // Q4: W1C does not touch ENABLE, ENABLE write does not touch STATUS
    wr(1, 16'h1234); pulse(16'h00F0);
    wr(0, 16'h0030);
    rdg(1, v, v1); `CHECK(v === 64'h1234, "Q4 W1C left ENABLE alone")
    wr(1, 16'hFFFF);
    rdg(0, v, v1); `CHECK(v === 64'h00C0, "Q4 ENABLE write left STATUS alone")
    wr(0, 16'hFFFF); wr(1, 16'hFFFF);

    // Q5: every pair of pending sources
    for (i = 0; i < 16; i = i + 1)
      for (j = 0; j < 16; j = j + 1) begin
        pulse((16'h1 << i) | (16'h1 << j));
        rdg(2, v, v1);
        `CHECK(v === (64'h8000 | ((i < j) ? i : j)), "Q5 IRQ_ID is the lower of the pair")
        wr(0, 16'hFFFF);
      end

    `TB_SUMMARY
    $finish;
  end
endmodule
