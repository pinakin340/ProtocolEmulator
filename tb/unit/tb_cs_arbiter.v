`timescale 1ns/1ps
// Unit test for cs_arbiter: exhaustive over cfg, x_sel, assert, drive (N_CS = 7 and a second N_CS = 4 instance).
module tb_cs_arbiter;
  integer errors = 0;
  integer seed = 32'h0C5A5B17;
  `include "tb_utils.vh"

  reg  [4:0] cfg;
  reg  [2:0] xs;
  reg        asrt, drv;
  wire [6:0] lvl7, oe7;
  wire [3:0] lvl4, oe4;

  cs_arbiter #(.BUS_W(16), .N_CS(7)) dut7 (
    .cs_cfg(cfg), .x_sel(xs), .cs_assert(asrt), .cs_drive(drv), .cs_lvl(lvl7), .cs_oe(oe7));
  cs_arbiter #(.BUS_W(16), .N_CS(4)) dut4 (
    .cs_cfg(cfg), .x_sel(xs), .cs_assert(asrt), .cs_drive(drv), .cs_lvl(lvl4), .cs_oe(oe4));

  integer n, i, tgt;
  reg ah;
  reg [6:0] e7;
  reg [3:0] e4;
  initial begin
    if ($value$plusargs("seed=%d", seed)) ;
    $display("tb_cs_arbiter seed=%0d", seed);
    for (n = 0; n < 1024; n = n + 1) begin
      {cfg, xs, asrt, drv} = n[9:0];
      #1;
      ah  = cfg[3];
      tgt = cfg[4] ? xs : cfg[2:0];
      for (i = 0; i < 7; i = i + 1)
        e7[i] = (asrt && tgt == i) ? ah : ~ah;
      for (i = 0; i < 4; i = i + 1)
        e4[i] = (asrt && tgt == i) ? ah : ~ah;
      `CHECK(lvl7 === e7, "cs_lvl (N_CS=7) matches model")
      `CHECK(lvl4 === e4, "cs_lvl (N_CS=4) matches model")
      `CHECK(oe7 === {7{drv}}, "cs_oe (N_CS=7) all = cs_drive")
      `CHECK(oe4 === {4{drv}}, "cs_oe (N_CS=4) all = cs_drive")
      // explicit properties
      if (asrt && tgt < 7)
        `CHECK(lvl7[tgt] === ah && ((lvl7 & ~(7'd1 << tgt)) === (ah ? 7'd0 : 7'h7F & ~(7'd1 << tgt))), "only target active")
      if (!asrt || tgt >= 7)
        `CHECK(lvl7 === (ah ? 7'd0 : 7'h7F), "nothing selected -> all inactive")
    end
    `TB_SUMMARY
    $finish;
  end
endmodule
