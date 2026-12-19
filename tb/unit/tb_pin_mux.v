`timescale 1ns/1ps
// Unit test for pin_mux (N_PADS=12, N_CS=7 main DUT; N_PADS=8, N_CS=4 second DUT on the same bus).
//  * reset values, register read/write, field masking
//  * every fsel x open-drain x invert, all line patterns (explicit truth tables + model)
//  * CS0..CS6 routing, drive 0 / drive 1, Hi-Z for fsel 13..15
//  * synchronizer: reset value 1, latency exactly 2 clock cycles, both directions
//  * IN_SEL select / invert / out-of-range -> 1, PAD_IN raw read
module tb_pin_mux;
  integer errors = 0;
  integer seed = 32'h91A5F00D;
  `include "tb_utils.vh"

  reg         clk = 0, rst_n = 0;
  reg         reg_sel = 0, reg_we = 0;
  reg  [7:0]  reg_addr = 0;
  reg  [15:0] reg_wdata = 0;
  wire [15:0] reg_rdata, reg_rdata_s;
  reg  [3:0]  line_lvl = 0, line_oe = 0;
  reg  [6:0]  cs_lvl = 0, cs_oe = 0;
  wire [11:0] pad_out, pad_oe, pad_in_sync;
  reg  [11:0] pad_in = 12'hFFF;
  wire        dat_in, aux_in, clk_in;
  wire [2:0]  clk_src;
  wire [4:0]  cs_cfg;

  pin_mux #(.BUS_W(16), .N_PADS(12), .N_CS(7)) dut (
    .clk(clk), .rst_n(rst_n), .reg_sel(reg_sel), .reg_we(reg_we), .reg_addr(reg_addr),
    .reg_wdata(reg_wdata), .reg_rdata(reg_rdata), .line_lvl(line_lvl), .line_oe(line_oe),
    .cs_lvl(cs_lvl), .cs_oe(cs_oe), .pad_out(pad_out), .pad_oe(pad_oe), .pad_in(pad_in),
    .dat_in(dat_in), .aux_in(aux_in), .clk_in(clk_in), .pad_in_sync(pad_in_sync),
    .clk_src(clk_src), .cs_cfg(cs_cfg));

  // small instance
  wire [7:0] pad_out_s, pad_oe_s, pad_in_sync_s;
  wire       dat_in_s, aux_in_s, clk_in_s;
  wire [2:0] clk_src_s;
  wire [4:0] cs_cfg_s;
  pin_mux #(.BUS_W(16), .N_PADS(8), .N_CS(4)) dut_s (
    .clk(clk), .rst_n(rst_n), .reg_sel(reg_sel), .reg_we(reg_we), .reg_addr(reg_addr),
    .reg_wdata(reg_wdata), .reg_rdata(reg_rdata_s), .line_lvl(line_lvl), .line_oe(line_oe),
    .cs_lvl(cs_lvl[3:0]), .cs_oe(cs_oe[3:0]), .pad_out(pad_out_s), .pad_oe(pad_oe_s),
    .pad_in(pad_in[7:0]), .dat_in(dat_in_s), .aux_in(aux_in_s), .clk_in(clk_in_s),
    .pad_in_sync(pad_in_sync_s), .clk_src(clk_src_s), .cs_cfg(cs_cfg_s));

  always #5 clk = ~clk;

  task wr(input [7:0] a, input [15:0] d);
    begin
      @(posedge clk); #1; reg_sel = 1; reg_we = 1; reg_addr = a; reg_wdata = d;
      @(posedge clk); #1; reg_sel = 0; reg_we = 0;
    end
  endtask
  task rd(input [7:0] a, output [15:0] d);
    begin
      @(posedge clk); #1; reg_sel = 1; reg_we = 0; reg_addr = a;
      #2; d = reg_rdata;
      @(posedge clk); #1; reg_sel = 0;
    end
  endtask
  // read both DUTs
  task rd2(input [7:0] a, output [15:0] d, output [15:0] ds);
    begin
      @(posedge clk); #1; reg_sel = 1; reg_we = 0; reg_addr = a;
      #2; d = reg_rdata; ds = reg_rdata_s;
      @(posedge clk); #1; reg_sel = 0;
    end
  endtask

  // expected pad drive: {valid_out, oe, out}
  function [2:0] pad_exp;
    input [5:0] cfg;
    input [3:0] ll, le;
    input [6:0] cl, ce;
    input integer ncs;
    reg [3:0] f; reg lv, oe, v;
    begin
      f = cfg[3:0]; lv = 0; oe = 0;
      case (f)
        0: begin lv = 0; oe = 0; end
        1: begin lv = ll[0]; oe = le[0]; end
        2: begin lv = ll[1]; oe = le[1]; end
        3: begin lv = ll[2]; oe = le[2]; end
        11: begin lv = 0; oe = 1; end
        12: begin lv = 1; oe = 1; end
        default: if (f >= 4 && f <= 10 && (f - 4) < ncs) begin lv = cl[f-4]; oe = ce[f-4]; end
      endcase
      v = lv ^ cfg[5];
      if (cfg[4]) pad_exp = {1'b1, oe & ~v, 1'b0};
      else        pad_exp = {oe, oe, v};          // out only valid when oe
    end
  endfunction

  reg [5:0] cfgm [0:11];       // testbench copy of PAD registers
  reg [11:0] in_sel_m;
  integer p;
  reg [2:0] e;

  task check_pads;
    begin
      for (p = 0; p < 12; p = p + 1) begin
        e = pad_exp(cfgm[p], line_lvl, line_oe, cs_lvl, cs_oe, 7);
        `CHECK(pad_oe[p] === e[1], "pad_oe matches model")
        if (e[2]) `CHECK(pad_out[p] === e[0], "pad_out matches model")
        if (p < 8) begin
          e = pad_exp(cfgm[p], line_lvl, line_oe, cs_lvl, cs_oe, 4);
          `CHECK(pad_oe_s[p] === e[1], "small: pad_oe matches model")
          if (e[2]) `CHECK(pad_out_s[p] === e[0], "small: pad_out matches model")
        end
      end
    end
  endtask

  task set_cfg(input integer pad, input [5:0] c);
    begin
      wr(pad[7:0], {10'b0, c}); cfgm[pad] = c;
    end
  endtask

  task rand_inputs;
    begin
      line_lvl = $random(seed); line_oe = $random(seed);
      cs_lvl = $random(seed);   cs_oe = $random(seed);
      #1;
    end
  endtask

  reg [15:0] v, vs;
  integer i, j, k, n, f, od, inv, sel;
  reg [3:0] ll, le;
  reg expv;
  reg [11:0] pm;

  initial begin
    if ($value$plusargs("seed=%d", seed)) ;
    $display("tb_pin_mux seed=%0d", seed);
    for (i = 0; i < 12; i = i + 1) cfgm[i] = 0;
    in_sel_m = 12'hFFF;
    pad_in = 12'h000;        // pads LOW during reset: synchronizers must still read 1
    #12; 
    `CHECK(pad_in_sync === 12'hFFF && pad_in_sync_s === 8'hFF, "synchronizers reset to 1 (pad_in = 0 during reset)")
    `CHECK(pad_oe === 12'h000 && pad_oe_s === 8'h00, "all pads Hi-Z in reset")
    `CHECK(dat_in === 1'b1 && aux_in === 1'b1 && clk_in === 1'b1, "inputs read 1 in reset")
    rst_n = 1;
    @(posedge clk); #1;
    `CHECK(pad_in_sync === 12'hFFF, "sync still 1 right after reset release (first edge captures into stage 1)")
    @(posedge clk); #1;
    `CHECK(pad_in_sync === 12'h000 && pad_in_sync_s === 8'h00, "after reset, pad_in=0 appears on pad_in_sync after 2 edges")
    pad_in = 12'hFFF;
    repeat (3) @(posedge clk); #1;

    // ---- reset register values
    for (i = 0; i < 12; i = i + 1) begin
      rd(i[7:0], v); `CHECK(v === 16'h0, "PADn reset 0")
    end
    rd2(8'h0C, v, vs); `CHECK(v === 16'h0FFF && vs === 16'h0FFF, "IN_SEL reset 0xFFF")
    rd(8'h0D, v); `CHECK(v === 16'h0 && clk_src === 3'd0, "CLK_SRC reset 0")
    rd(8'h0E, v); `CHECK(v === 16'h0 && cs_cfg === 5'd0, "CS_CFG reset 0")
    rd(8'h0F, v); `CHECK(v === 16'h0FFF, "PAD_IN reads all ones")

    // ---- register read/write masking
    wr(8'h00, 16'hFFFF); rd(8'h00, v); `CHECK(v === 16'h003F, "PAD0 keeps 6 bits")  cfgm[0] = 6'h3F;
    wr(8'h00, 16'h0000); cfgm[0] = 0;
    wr(8'h0B, 16'h0025); rd(8'h0B, v); `CHECK(v === 16'h0025, "PAD11 write/read") cfgm[11] = 6'h25;
    wr(8'h0B, 16'h0000); cfgm[11] = 0;
    wr(8'h0C, 16'hFFFF); rd(8'h0C, v); `CHECK(v === 16'h0FFF, "IN_SEL 12 bits")
    wr(8'h0C, 16'h0321); rd(8'h0C, v); `CHECK(v === 16'h0321, "IN_SEL rw")
    wr(8'h0D, 16'hFFFD); rd(8'h0D, v); `CHECK(v === 16'h0005 && clk_src === 3'd5, "CLK_SRC 3 bits -> output")
    wr(8'h0E, 16'hFFF3); rd(8'h0E, v); `CHECK(v === 16'h0013 && cs_cfg === 5'h13, "CS_CFG 5 bits -> output")
    wr(8'h0F, 16'hFFFF); rd(8'h0F, v); `CHECK(v === 16'h0FFF, "PAD_IN is read-only")
    wr(8'h10, 16'hFFFF); wr(8'h5C, 16'hFFFF); wr(8'hFF, 16'hFFFF);
    rd(8'h10, v); `CHECK(v === 16'h0, "offset 0x10 reads 0")
    rd(8'hFF, v); `CHECK(v === 16'h0, "offset 0xFF reads 0")
    rd(8'h0C, v); `CHECK(v === 16'h0321, "stray writes did not touch IN_SEL")
    rd(8'h0, v);  `CHECK(v === 16'h0, "stray writes did not touch PAD0")
    // reg_sel / reg_we gating
    @(posedge clk); #1; reg_sel = 0; reg_we = 1; reg_addr = 8'h0D; reg_wdata = 16'h0002;
    @(posedge clk); #1; reg_we = 0;
    `CHECK(clk_src === 3'd5, "write without reg_sel ignored")
    @(posedge clk); #1; reg_sel = 1; reg_we = 0; reg_addr = 8'h0D; reg_wdata = 16'h0002;
    @(posedge clk); #1; reg_sel = 0;
    `CHECK(clk_src === 3'd5, "read with data on wdata does not write")
    reg_addr = 8'h0D; #1; `CHECK(reg_rdata === 16'h0, "reg_rdata 0 without reg_sel")
    wr(8'h0D, 0); wr(8'h0E, 0); wr(8'h0C, 16'h0FFF);

    // ---- small instance register map: offsets 8..B are unmapped there
    wr(8'h09, 16'h003F);
    rd2(8'h09, v, vs); `CHECK(v === 16'h003F && vs === 16'h0000, "N_PADS=8: offset 9 unmapped (reads 0, write ignored)")
    wr(8'h09, 16'h0000); cfgm[9] = 0;
    rd2(8'h0F, v, vs); `CHECK(vs === 16'h00FF, "N_PADS=8: PAD_IN is 8 bits wide")

    // ---- explicit push-pull truth table, fsel DAT/AUX/CLK on pads 0,1,2
    // pad0 DAT, pad1 AUX, pad2 CLK, each non-inverted push-pull
    set_cfg(0, {1'b0, 1'b0, 4'd1}); set_cfg(1, {1'b0, 1'b0, 4'd2}); set_cfg(2, {1'b0, 1'b0, 4'd3});
    for (n = 0; n < 64; n = n + 1) begin
      line_lvl = {1'b0, n[5], n[4], n[3]}; line_oe = {1'b0, n[2], n[1], n[0]}; #1;
      `CHECK(pad_oe[2:0] === n[2:0], "pp: pad_oe follows line_oe")
      for (j = 0; j < 3; j = j + 1) if (n[j]) `CHECK(pad_out[j] === n[3+j], "pp: pad_out follows line_lvl")
    end
    // L3 never reaches a pad directly
    set_cfg(3, 6'd1); line_lvl = 4'b1000; line_oe = 4'b1000; #1;
    `CHECK(pad_oe[3] === 1'b0 && pad_out[3] === 1'b0, "pp DAT pad ignores L3")
    set_cfg(3, 0);
    // inverted push-pull
    set_cfg(0, {1'b1, 1'b0, 4'd1});
    line_oe = 4'b0001; line_lvl = 4'b0000; #1; `CHECK(pad_oe[0] === 1'b1 && pad_out[0] === 1'b1, "pp invert: lvl0 -> 1")
    line_lvl = 4'b0001; #1;                    `CHECK(pad_oe[0] === 1'b1 && pad_out[0] === 1'b0, "pp invert: lvl1 -> 0")
    line_oe = 4'b0000; #1;                     `CHECK(pad_oe[0] === 1'b0, "pp invert: oe 0 -> Hi-Z")
    // open-drain truth table (non-inverted): drives only low
    set_cfg(0, {1'b0, 1'b1, 4'd1});
    line_oe = 4'b0001; line_lvl = 4'b0000; #1; `CHECK(pad_oe[0] === 1'b1 && pad_out[0] === 1'b0, "od: lvl0 oe1 -> drive low")
    line_lvl = 4'b0001; #1;                    `CHECK(pad_oe[0] === 1'b0 && pad_out[0] === 1'b0, "od: lvl1 oe1 -> released")
    line_oe = 4'b0000; line_lvl = 4'b0000; #1; `CHECK(pad_oe[0] === 1'b0 && pad_out[0] === 1'b0, "od: lvl0 oe0 -> released")
    line_lvl = 4'b0001; #1;                    `CHECK(pad_oe[0] === 1'b0 && pad_out[0] === 1'b0, "od: lvl1 oe0 -> released")
    // open-drain + invert
    set_cfg(0, {1'b1, 1'b1, 4'd1});
    line_oe = 4'b0001; line_lvl = 4'b0001; #1; `CHECK(pad_oe[0] === 1'b1 && pad_out[0] === 1'b0, "od+inv: lvl1 -> v=0 -> drive low")
    line_lvl = 4'b0000; #1;                    `CHECK(pad_oe[0] === 1'b0 && pad_out[0] === 1'b0, "od+inv: lvl0 -> v=1 -> released")
    line_oe = 4'b0000; line_lvl = 4'b0001; #1; `CHECK(pad_oe[0] === 1'b0, "od+inv: oe0 -> released")
    // drive 0 / drive 1 (fsel 11, 12)
    set_cfg(4, {1'b0, 1'b0, 4'd11}); set_cfg(5, {1'b0, 1'b0, 4'd12});
    set_cfg(6, {1'b1, 1'b0, 4'd11}); set_cfg(7, {1'b1, 1'b0, 4'd12});
    set_cfg(8, {1'b0, 1'b1, 4'd11}); set_cfg(9, {1'b0, 1'b1, 4'd12});
    set_cfg(10, {1'b1, 1'b1, 4'd11}); set_cfg(11, {1'b1, 1'b1, 4'd12});
    line_lvl = 4'hF; line_oe = 4'h0; cs_oe = 7'h0; #1;
    `CHECK(pad_oe[4] === 1'b1 && pad_out[4] === 1'b0, "drive0 pp")
    `CHECK(pad_oe[5] === 1'b1 && pad_out[5] === 1'b1, "drive1 pp")
    `CHECK(pad_oe[6] === 1'b1 && pad_out[6] === 1'b1, "drive0 pp inverted -> 1")
    `CHECK(pad_oe[7] === 1'b1 && pad_out[7] === 1'b0, "drive1 pp inverted -> 0")
    `CHECK(pad_oe[8] === 1'b1 && pad_out[8] === 1'b0, "drive0 od -> pulls low")
    `CHECK(pad_oe[9] === 1'b0 && pad_out[9] === 1'b0, "drive1 od -> released")
    `CHECK(pad_oe[10] === 1'b0, "drive0 od inverted -> released")
    `CHECK(pad_oe[11] === 1'b1 && pad_out[11] === 1'b0, "drive1 od inverted -> pulls low")
    for (i = 0; i < 12; i = i + 1) set_cfg(i, 0);
    `CHECK(pad_oe === 12'h0, "all Hi-Z again")

    // ---- fsel 13..15 and 0 are Hi-Z whatever the inputs
    line_lvl = 4'hF; line_oe = 4'hF; cs_lvl = 7'h7F; cs_oe = 7'h7F; #1;
    for (f = 13; f < 16; f = f + 1) begin
      for (od = 0; od < 2; od = od + 1) for (inv = 0; inv < 2; inv = inv + 1) begin
        set_cfg(0, {inv[0], od[0], f[3:0]}); set_cfg(1, {inv[0], od[0], 4'd0});
        `CHECK(pad_oe[1:0] === 2'b00, "fsel 0/13..15 Hi-Z")
      end
    end
    set_cfg(0, 0); set_cfg(1, 0);

    // ---- CS routing: each CS on each pad, distinct one-hot cs_lvl, oe pattern
    for (k = 0; k < 7; k = k + 1) begin
      set_cfg(k, {1'b0, 1'b0, 4'd4 + k[3:0]});         // pad k <- CSk
    end
    for (n = 0; n < 128; n = n + 1) begin
      cs_lvl = n[6:0]; cs_oe = ~n[6:0]; line_oe = 4'hF; line_lvl = 4'h0; #1;
      for (k = 0; k < 7; k = k + 1) begin
        `CHECK(pad_oe[k] === cs_oe[k], "CSk pad_oe")
        `CHECK(pad_out[k] === cs_lvl[k], "CSk pad_out")
      end
      `CHECK(pad_oe[11:7] === 5'b0, "unconfigured pads Hi-Z")
    end
    for (k = 0; k < 7; k = k + 1) set_cfg(k, 0);
    // small instance: CS4..CS6 (fsel 8..10) do not exist -> Hi-Z; CS0..3 work
    cs_lvl = 7'h7F; cs_oe = 7'h7F; #1;
    for (k = 0; k < 8; k = k + 1) set_cfg(k, {1'b0, 1'b0, 4'd4 + k[3:0]});   // pad k <- fsel 4+k  (k>=7: fsel 11,12.. ignored here)
    // pads 0..3 -> CS0..3 ; pads 4..6 -> fsel 8..10 (CS4..6, Hi-Z in the small DUT); pad 7 -> fsel 11 (drive 0)
    `CHECK(pad_oe_s[3:0] === 4'hF && pad_out_s[3:0] === 4'hF, "small: CS0..3 routed")
    `CHECK(pad_oe_s[6:4] === 3'b000, "small: CS4..6 do not exist -> Hi-Z")
    `CHECK(pad_oe_s[7] === 1'b1 && pad_out_s[7] === 1'b0, "small: fsel 11 drive 0")
    `CHECK(pad_oe[6:0] === 7'h7F, "big: CS0..6 routed")
    for (k = 0; k < 12; k = k + 1) set_cfg(k, 0);

    // ---- exhaustive: one pad, every fsel x od x inv, every line pattern; others Hi-Z
    for (f = 0; f < 16; f = f + 1)
      for (od = 0; od < 2; od = od + 1)
        for (inv = 0; inv < 2; inv = inv + 1) begin
          set_cfg(5, {inv[0], od[0], f[3:0]});
          for (n = 0; n < 256; n = n + 1) begin
            line_lvl = n[3:0]; line_oe = n[7:4];
            cs_lvl = $random(seed); cs_oe = $random(seed); #1;
            check_pads;
          end
        end
    set_cfg(5, 0);

    // ---- random configuration of all pads
    for (n = 0; n < 150; n = n + 1) begin
      for (i = 0; i < 12; i = i + 1) set_cfg(i, $random(seed));
      for (k = 0; k < 8; k = k + 1) begin rand_inputs; check_pads; end
      // readback
      for (i = 0; i < 12; i = i + 1) begin
        rd2(i[7:0], v, vs);
        `CHECK(v === {10'b0, cfgm[i]}, "PADn readback")
        if (i < 8) `CHECK(vs === {10'b0, cfgm[i]}, "small PADn readback")
      end
    end
    for (i = 0; i < 12; i = i + 1) set_cfg(i, 0);

    // ---- synchronizer latency: exactly 2 cycles, both directions, pad 3
    pad_in = 12'hFFF; repeat (4) @(posedge clk); #1;
    @(posedge clk); #1;                     // after E0
    pad_in[3] = 1'b0;
    @(posedge clk); #1;                     // E1 captured into stage 1
    `CHECK(pad_in_sync[3] === 1'b1, "sync: still old value after 1 edge")
    @(negedge clk);
    `CHECK(pad_in_sync[3] === 1'b1, "sync: old value at mid-cycle after E1")
    @(posedge clk); #1;                     // E2 captured into stage 2
    `CHECK(pad_in_sync[3] === 1'b0, "sync: new value visible after 2 edges (2-cycle latency)")
    `CHECK(pad_in_sync_s[3] === 1'b0, "sync (small): same latency")
    @(posedge clk); #1;
    pad_in[3] = 1'b1;
    @(posedge clk); #1;
    `CHECK(pad_in_sync[3] === 1'b0, "sync rising: old after 1 edge")
    @(posedge clk); #1;
    `CHECK(pad_in_sync[3] === 1'b1, "sync rising: new after 2 edges")
    // a one-cycle low pulse comes out as a one-cycle low pulse, 2 cycles later
    @(posedge clk); #1; pad_in[7] = 1'b0;
    @(posedge clk); #1; pad_in[7] = 1'b1;
    `CHECK(pad_in_sync[7] === 1'b1, "pulse: not yet (1 edge)")
    @(posedge clk); #1;
    `CHECK(pad_in_sync[7] === 1'b0, "pulse: low for exactly one cycle (start)")
    @(posedge clk); #1;
    `CHECK(pad_in_sync[7] === 1'b1, "pulse: back high after 1 cycle")
    // PAD_IN register shows synced value, raw (no invert)
    set_cfg(7, 6'b100000);   // invert, Hi-Z
    pad_in = 12'hA5C; repeat (3) @(posedge clk); #1;
    rd2(8'h0F, v, vs); `CHECK(v === 12'hA5C && vs === 16'h005C, "PAD_IN reads synced raw value (no invert)")
    `CHECK(pad_in_sync === 12'hA5C, "pad_in_sync output")
    set_cfg(7, 0);

    // ---- IN_SEL: select every pad for each input, with and without invert
    pad_in = 12'hFFF; repeat (3) @(posedge clk); #1;
    for (n = 0; n < 12; n = n + 1) begin
      pad_in = 12'hFFF; pad_in[n] = 1'b0;   // only pad n low
      repeat (3) @(posedge clk); #1;
      wr(8'h0C, {4'h0, n[3:0], n[3:0], n[3:0]});   // all three inputs -> pad n
      `CHECK(dat_in === 1'b0 && aux_in === 1'b0 && clk_in === 1'b0, "IN_SEL picks the low pad for all 3 inputs")
      `CHECK(dat_in_s === (n < 8 ? 1'b0 : 1'b1), "small: IN_SEL pad>=8 -> 1")
      // other pad selected -> 1
      wr(8'h0C, {4'h0, (n[3:0] == 4'd0 ? 4'd1 : 4'd0), n[3:0], (n[3:0] == 4'd0 ? 4'd1 : 4'd0)});
      `CHECK(dat_in === 1'b1 && aux_in === 1'b0 && clk_in === 1'b1, "IN_SEL independent fields")
      // invert of the selected pad flips the result
      set_cfg(n, 6'b100000);
      `CHECK(aux_in === 1'b1, "invert flips aux_in")
      wr(8'h0C, {4'h0, n[3:0], 4'd15, 4'd15});
      `CHECK(dat_in === 1'b1 && aux_in === 1'b1 && clk_in === 1'b1 , "unselected fields read 1")
      wr(8'h0C, {4'h0, 4'd15, 4'd15, n[3:0]});
      `CHECK(dat_in === 1'b1, "dat_in inverted low pad -> 1")
      set_cfg(n, 0);
      `CHECK(dat_in === 1'b0, "dat_in low pad, no invert -> 0")
    end
    // out-of-range selects (12..15) -> constant 1, even when "inverted" pads exist
    pad_in = 12'h000; repeat (3) @(posedge clk); #1;
    for (i = 0; i < 12; i = i + 1) set_cfg(i, 6'b100000);   // invert everything (all pads read 0 -> inverted 1)
    for (n = 12; n < 16; n = n + 1) begin
      wr(8'h0C, {4'h0, n[3:0], n[3:0], n[3:0]});
      `CHECK(dat_in === 1'b1 && aux_in === 1'b1 && clk_in === 1'b1, "IN_SEL >= N_PADS -> 1")
    end
    for (i = 0; i < 12; i = i + 1) set_cfg(i, 0);
    wr(8'h0C, 16'h0000);
    `CHECK(dat_in === 1'b0, "IN_SEL 0 with pad 0 low -> 0")
    wr(8'h0C, 16'h0FFF);
    `CHECK(dat_in === 1'b1 && aux_in === 1'b1 && clk_in === 1'b1, "IN_SEL reset value -> 1")

    // ---- random input test with model (sync delay modelled explicitly)
    for (i = 0; i < 12; i = i + 1) set_cfg(i, ($random(seed) & 1) ? 6'b100000 : 6'b000000);
    for (n = 0; n < 400; n = n + 1) begin
      wr(8'h0C, $random(seed));
      in_sel_m = reg_wdata[11:0];
      pad_in = $random(seed);
      repeat (3) @(posedge clk); #1;
      pm = pad_in;
      sel = in_sel_m[3:0];  expv = (sel < 12) ? (pm[sel] ^ cfgm[sel][5]) : 1'b1;
      `CHECK(dat_in === expv, "rand dat_in")
      sel = in_sel_m[7:4];  expv = (sel < 12) ? (pm[sel] ^ cfgm[sel][5]) : 1'b1;
      `CHECK(aux_in === expv, "rand aux_in")
      sel = in_sel_m[11:8]; expv = (sel < 12) ? (pm[sel] ^ cfgm[sel][5]) : 1'b1;
      `CHECK(clk_in === expv, "rand clk_in")
      `CHECK(pad_in_sync === pm, "rand pad_in_sync")
      if ((n % 50) == 49) for (i = 0; i < 12; i = i + 1) set_cfg(i, ($random(seed) & 1) ? 6'b100000 : 6'b000000);
    end

    // ---- async reset mid-run
    set_cfg(0, 6'd12); wr(8'h0C, 16'h0000); wr(8'h0D, 3); wr(8'h0E, 5);
    pad_in = 12'h000; repeat (4) @(posedge clk); #1;
    #2 rst_n = 0; #1;
    `CHECK(pad_oe === 12'h0 && pad_in_sync === 12'hFFF && clk_src === 3'd0 && cs_cfg === 5'd0, "async reset clears regs and syncs")
    rst_n = 1; #12;
    rd(8'h0C, v); `CHECK(v === 16'h0FFF, "IN_SEL reset after async reset")

    `TB_SUMMARY
    $finish;
  end
endmodule
