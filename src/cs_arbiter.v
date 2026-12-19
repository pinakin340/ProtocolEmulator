`timescale 1ns/1ps
//==============================================================================
// cs_arbiter : routes the engine's CS line (L3) to one of N_CS chip selects  (spec s9, s12.7)
//
// Purely combinational.
//   cs_cfg[4:0]  : [2:0] target, [3] active_high, [4] use_x
//   x_sel[2:0]   : engine X[2:0], used as target when use_x = 1
//   cs_assert    : engine L3 level (1 = chip select asserted)
//   cs_drive     : engine L3 output enable
//   cs_lvl[N_CS-1:0] : per-CS level.  Selected target = active level (= active_high)
//                      while cs_assert = 1; every other output, and every output while
//                      cs_assert = 0, is at the inactive level (= ~active_high).
//   cs_oe[N_CS-1:0]  : all bits = cs_drive
// A target >= N_CS selects nothing (all outputs inactive).
// BUS_W is unused (kept for uniformity).
//==============================================================================
module cs_arbiter #(
  parameter BUS_W = 16,
  parameter N_CS  = 7
) (
  input  wire [4:0]       cs_cfg,
  input  wire [2:0]       x_sel,
  input  wire             cs_assert,
  input  wire             cs_drive,
  output reg  [N_CS-1:0]  cs_lvl,
  output wire [N_CS-1:0]  cs_oe
);

  assign cs_oe = {N_CS{cs_drive}};

  wire       active_high = cs_cfg[3];
  wire [2:0] target      = cs_cfg[4] ? x_sel : cs_cfg[2:0];
  integer    i;

  always @* begin
    for (i = 0; i < N_CS; i = i + 1)
      if (cs_assert && (target == i)) cs_lvl[i] = active_high;
      else                            cs_lvl[i] = ~active_high;
  end

endmodule
