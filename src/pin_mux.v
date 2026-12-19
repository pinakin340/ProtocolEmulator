`timescale 1ns/1ps
//==============================================================================
// pin_mux : per-pad function select, open-drain, invert, 2-FF input synchronizers
//           (spec s9, s12.6)
//
// Register map (reg_addr offsets).  NOTE: the map is fixed by the spec, so
// N_PADS must be <= 12 (PAD0..PAD11 at 0x0..0xB) and N_CS <= 7.  Only a simulation-only
// check ($finish, `ifndef SYNTHESIS) guards N_PADS; there is no synthesised check, respect it.
//   0x0..N_PADS-1  PADn   [3:0] fsel  [4] open_drain  [5] invert      reset 0 (Hi-Z)
//   0xC IN_SEL     [3:0] dat_in pad, [7:4] aux_in pad, [11:8] clk_in pad;
//                  a value >= N_PADS gives a constant 1.            reset 0xFFF
//   0xD CLK_SRC    [2:0] -> clk_src output                          reset 0
//   0xE CS_CFG     [4:0] -> cs_cfg output                           reset 0
//   0xF PAD_IN     RO: pad_in_sync (synchronized, NOT inverted)
//   Unmapped offsets (PAD index >= N_PADS, 0x10..0xFF) read 0 and ignore writes.
//
// Ports
//   clk, rst_n           : clock, async active-low reset
//   reg_sel/we/addr/wdata: register bus; reg_rdata is COMBINATIONAL (0 when !reg_sel)
//   line_lvl/line_oe[3:0]: logical lines L0 DAT, L1 AUX, L2 CLK (already the Clk_out
//                          arbiter output), L3 CS (unused here, CS comes via cs_lvl/cs_oe)
//   cs_lvl/cs_oe         : chip-select levels / enables from the CS arbiter
//   pad_out/pad_oe       : to the pads (combinational from line/cs inputs and registers)
//   pad_in               : raw asynchronous pad inputs
//   dat_in/aux_in/clk_in : synchronized (and optionally inverted) inputs for the framers
//   pad_in_sync          : synchronized raw pad inputs
//   clk_src, cs_cfg      : register values for the arbiters
//
// fsel: 0 Hi-Z, 1 DAT(L0), 2 AUX(L1), 3 CLK(L2), 4..4+N_CS-1 CS0.., 11 drive 0,
//       12 drive 1 (oe=1), anything else Hi-Z (oe = 0).
// Drive: v = lvl ^ invert (applies to every function, including drive 0/1).
//   push-pull  : pad_out = v, pad_oe = oe
//   open-drain : pad_out = 0, pad_oe = oe & ~v   (v = 1 releases the pad)
//   When oe = 0 pad_out is a don't-care (it is v of lvl 0 for Hi-Z functions).
// Inputs: every pad passes a 2-flop synchronizer, reset value 1.  Timing: if pad_in
//   changes after edge E0 and is stable at edge E1, sync1 takes it at E1 and sync2
//   (= pad_in_sync, and dat_in/aux_in/clk_in which are combinational from it) at E2.
//   A flop/testbench sampling at edge E2 still sees the old value, at E3 the new one:
//   exactly 2 clock cycles of latency, no extra logic delay.
//==============================================================================
module pin_mux #(
  parameter BUS_W  = 16,
  parameter N_PADS = 12,
  parameter N_CS   = 7
) (
  input  wire                clk,
  input  wire                rst_n,
  input  wire                reg_sel,
  input  wire                reg_we,
  input  wire [7:0]          reg_addr,
  input  wire [BUS_W-1:0]    reg_wdata,
  output reg  [BUS_W-1:0]    reg_rdata,
  input  wire [3:0]          line_lvl,
  input  wire [3:0]          line_oe,
  input  wire [N_CS-1:0]     cs_lvl,
  input  wire [N_CS-1:0]     cs_oe,
  output reg  [N_PADS-1:0]   pad_out,
  output reg  [N_PADS-1:0]   pad_oe,
  input  wire [N_PADS-1:0]   pad_in,
  output reg                 dat_in,
  output reg                 aux_in,
  output reg                 clk_in,
  output wire [N_PADS-1:0]   pad_in_sync,
  output wire [2:0]          clk_src,
  output wire [4:0]          cs_cfg
);

  reg [6*N_PADS-1:0] pad_cfg;     // per pad: {invert, open_drain, fsel[3:0]}
  reg [11:0]         in_sel;
  reg [2:0]          clk_src_r;
  reg [4:0]          cs_cfg_r;
  reg [N_PADS-1:0]   sync1, sync2;

  assign clk_src     = clk_src_r;
  assign cs_cfg      = cs_cfg_r;
  assign pad_in_sync = sync2;

  wire wr = reg_sel & reg_we;
  integer iw, ir, io, ii;   // separate loop variable per process

  // simulation-only elaboration check (the register map fixes N_PADS <= 12)
`ifndef SYNTHESIS
  initial if (N_PADS > 12) begin
    $display("pin_mux: N_PADS must be <= 12 (PAD0..PAD11 at 0x0..0xB)");
    $finish;
  end
`endif

  // ---- registers ---------------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pad_cfg   <= {(6*N_PADS){1'b0}};
      in_sel    <= 12'hFFF;
      clk_src_r <= 3'd0;
      cs_cfg_r  <= 5'd0;
    end else if (wr) begin
      for (iw = 0; iw < N_PADS; iw = iw + 1)
        if (reg_addr == iw) pad_cfg[6*iw +: 6] <= reg_wdata[5:0];
      if (reg_addr == 8'h0C) in_sel    <= reg_wdata[11:0];
      if (reg_addr == 8'h0D) clk_src_r <= reg_wdata[2:0];
      if (reg_addr == 8'h0E) cs_cfg_r  <= reg_wdata[4:0];
    end
  end

  // ---- synchronizers -----------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sync1 <= {N_PADS{1'b1}};
      sync2 <= {N_PADS{1'b1}};
    end else begin
      sync1 <= pad_in;
      sync2 <= sync1;
    end
  end

  // ---- register read -------------------------------------------------------------
  always @* begin
    reg_rdata = {BUS_W{1'b0}};
    ir        = 0;               // loop variable defined on every path (no inferred latch)
    if (reg_sel) begin
      if (reg_addr < N_PADS) begin
        for (ir = 0; ir < N_PADS; ir = ir + 1)
          if (reg_addr == ir) reg_rdata[5:0] = pad_cfg[6*ir +: 6];
      end else begin
        case (reg_addr)
          8'h0C:   reg_rdata[11:0]      = in_sel;
          8'h0D:   reg_rdata[2:0]       = clk_src_r;
          8'h0E:   reg_rdata[4:0]       = cs_cfg_r;
          8'h0F:   reg_rdata[N_PADS-1:0] = sync2;
          default: reg_rdata = {BUS_W{1'b0}};
        endcase
      end
    end
  end

  // ---- pad drive -------------------------------------------------------------------
  reg [3:0] f;
  reg       lv, oe, v;
  reg [5:0] cfg;
  always @* begin
    pad_out = {N_PADS{1'b0}};
    pad_oe  = {N_PADS{1'b0}};
    f = 4'd0; lv = 1'b0; oe = 1'b0; v = 1'b0; cfg = 6'd0;
    for (io = 0; io < N_PADS; io = io + 1) begin
      cfg = pad_cfg[6*io +: 6];
      f   = cfg[3:0];
      lv  = 1'b0;
      oe  = 1'b0;
      case (f)
        4'd1:  begin lv = line_lvl[0]; oe = line_oe[0]; end
        4'd2:  begin lv = line_lvl[1]; oe = line_oe[1]; end
        4'd3:  begin lv = line_lvl[2]; oe = line_oe[2]; end
        4'd11: begin lv = 1'b0;        oe = 1'b1;       end
        4'd12: begin lv = 1'b1;        oe = 1'b1;       end
        default: begin
          if (f >= 4 && f <= 10 && (f - 4) < N_CS) begin
            lv = cs_lvl[f-4];
            oe = cs_oe[f-4];
          end
        end
      endcase
      v = lv ^ cfg[5];
      if (cfg[4]) begin
        pad_out[io] = 1'b0;
        pad_oe[io]  = oe & ~v;
      end else begin
        pad_out[io] = v;
        pad_oe[io]  = oe;
      end
    end
  end

  // ---- synchronized inputs (select, invert) -------------------------------------------
  always @* begin
    dat_in = 1'b1;
    aux_in = 1'b1;
    clk_in = 1'b1;
    for (ii = 0; ii < N_PADS; ii = ii + 1) begin
      if (in_sel[3:0]  == ii) dat_in = sync2[ii] ^ pad_cfg[6*ii+5];
      if (in_sel[7:4]  == ii) aux_in = sync2[ii] ^ pad_cfg[6*ii+5];
      if (in_sel[11:8] == ii) clk_in = sync2[ii] ^ pad_cfg[6*ii+5];
    end
  end

endmodule
