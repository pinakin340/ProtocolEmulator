`timescale 1ns/1ps
//==============================================================================
// clk_out_arbiter : selects the waveform that drives logical line L2 (CLK)  (spec s9, s12.7)
//
// Purely combinational.
//   clk_src[2:0]  : 0 framer CLK line, 1 baud_clk, 2 baud_clk_n, 3 sclk,
//                   4 clk_x16, 5 clk_x16_n, 6 const 0, 7 const 1
//   framer_clk_lvl/framer_clk_oe : L2 level / output enable from the Tx framer
//   baud_clk, baud_clk_n, sclk, clk_x16, clk_x16_n : BRG waveforms (pin placeholders)
//   clk_lvl       : selected level
//   clk_oe        : always framer_clk_oe (the engine's SET on L2 gates the output
//                   whichever source is selected)
// BUS_W is unused (kept for uniformity).
//==============================================================================
module clk_out_arbiter #(
  parameter BUS_W = 16
) (
  input  wire [2:0] clk_src,
  input  wire       framer_clk_lvl,
  input  wire       framer_clk_oe,
  input  wire       baud_clk,
  input  wire       baud_clk_n,
  input  wire       sclk,
  input  wire       clk_x16,
  input  wire       clk_x16_n,
  output reg        clk_lvl,
  output wire       clk_oe
);

  assign clk_oe = framer_clk_oe;

  always @* begin
    case (clk_src)
      3'd0:    clk_lvl = framer_clk_lvl;
      3'd1:    clk_lvl = baud_clk;
      3'd2:    clk_lvl = baud_clk_n;
      3'd3:    clk_lvl = sclk;
      3'd4:    clk_lvl = clk_x16;
      3'd5:    clk_lvl = clk_x16_n;
      3'd6:    clk_lvl = 1'b0;
      default: clk_lvl = 1'b1;
    endcase
  end

endmodule
