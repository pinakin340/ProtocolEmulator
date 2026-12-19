`timescale 1ns/1ps
// Unit test for clk_out_arbiter: all sources, both levels of every input, clk_oe pass-through.
module tb_clk_out_arbiter;
  integer errors = 0;
  integer seed = 32'h0C10A5B1;
  `include "tb_utils.vh"

  reg  [2:0] clk_src;
  reg        fl, foe, bc, bcn, sc, x16, x16n;
  wire       clk_lvl, clk_oe;

  clk_out_arbiter #(.BUS_W(16)) dut (
    .clk_src(clk_src), .framer_clk_lvl(fl), .framer_clk_oe(foe), .baud_clk(bc),
    .baud_clk_n(bcn), .sclk(sc), .clk_x16(x16), .clk_x16_n(x16n),
    .clk_lvl(clk_lvl), .clk_oe(clk_oe));

  reg exp;
  integer n, s, k;
  initial begin
    if ($value$plusargs("seed=%d", seed)) ;
    $display("tb_clk_out_arbiter seed=%0d", seed);
    // exhaustive: 3 src bits + 6 other inputs = 512 combinations
    for (n = 0; n < 512; n = n + 1) begin
      {clk_src, fl, foe, bc, bcn, sc, x16, x16n} = n[8:0];
      #1;
      case (clk_src)
        0: exp = fl;  1: exp = bc;  2: exp = bcn; 3: exp = sc;
        4: exp = x16; 5: exp = x16n; 6: exp = 1'b0; default: exp = 1'b1;
      endcase
      `CHECK(clk_lvl === exp, "clk_lvl matches selected source")
      `CHECK(clk_oe === foe, "clk_oe follows framer_clk_oe")
    end
    // sanity: switching a non-selected input never disturbs the output
    clk_src = 3'd3; sc = 1'b1; fl = 0; bc = 0; bcn = 0; x16 = 0; x16n = 0; #1;
    `CHECK(clk_lvl === 1'b1, "sclk selected high")
    for (k = 0; k < 20; k = k + 1) begin
      fl = $random(seed); bc = $random(seed); bcn = $random(seed); x16 = $random(seed); x16n = $random(seed); #1;
      `CHECK(clk_lvl === 1'b1, "unselected inputs do not affect output")
    end
    `TB_SUMMARY
    $finish;
  end
endmodule
