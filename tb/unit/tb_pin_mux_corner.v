`timescale 1ns/1ps
// Adversarial corner-case tests for pin_mux (review pass).
//  P1  BUS_W = 32: upper write bits ignored, upper read bits zero, all registers.
//  P2  register cross-talk: every writable register holds its own value when any other one is written.
//  P3  degenerate geometry N_PADS = 1 / N_CS = 1 compiles and works (IN_SEL >= 1 -> constant 1).
//  P4  no X on pad_out / pad_oe / inputs after reset and with defined line inputs (all pads, random config).
//  P5  address boundaries: offset 0x0B (last pad) vs 0x0C (IN_SEL), 0x0F (PAD_IN, read-only) vs 0x10.
//  P6  write with reg_sel=1 & reg_we=0 never modifies registers, write with reg_sel=0 never either.
//  P7  pad function follows the register immediately after the write edge (no extra latency), CLK_SRC/CS_CFG too.
module tb_pin_mux_corner;
  integer errors = 0;
  integer seed = 32'h0B1D0C0F;
  `include "tb_utils.vh"

  reg clk = 0, rst_n = 0;
  always #5 clk = ~clk;

  reg         sel = 0, we = 0;
  reg  [7:0]  addr = 0;
  reg  [31:0] wd = 0;
  reg  [3:0]  ll = 4'h0, lo = 4'h0;
  reg  [6:0]  cl = 0, co = 0;
  reg  [11:0] pin = 12'hFFF;
  wire [31:0] rd;
  wire [11:0] po, poe, psync;
  wire        di, ai, ci;
  wire [2:0]  csrc;
  wire [4:0]  ccfg;
  pin_mux #(.BUS_W(32), .N_PADS(12), .N_CS(7)) dut (
    .clk(clk), .rst_n(rst_n), .reg_sel(sel), .reg_we(we), .reg_addr(addr), .reg_wdata(wd), .reg_rdata(rd),
    .line_lvl(ll), .line_oe(lo), .cs_lvl(cl), .cs_oe(co), .pad_out(po), .pad_oe(poe), .pad_in(pin),
    .dat_in(di), .aux_in(ai), .clk_in(ci), .pad_in_sync(psync), .clk_src(csrc), .cs_cfg(ccfg));

  // minimal geometry
  wire [31:0] rd1;
  wire [0:0]  po1, poe1, ps1;
  wire        di1, ai1, ci1;
  wire [2:0]  csrc1;
  wire [4:0]  ccfg1;
  pin_mux #(.BUS_W(16), .N_PADS(1), .N_CS(1)) dut1 (
    .clk(clk), .rst_n(rst_n), .reg_sel(sel), .reg_we(we), .reg_addr(addr), .reg_wdata(wd[15:0]), .reg_rdata(rd1[15:0]),
    .line_lvl(ll), .line_oe(lo), .cs_lvl(cl[0]), .cs_oe(co[0]), .pad_out(po1), .pad_oe(poe1), .pad_in(pin[0]),
    .dat_in(di1), .aux_in(ai1), .clk_in(ci1), .pad_in_sync(ps1), .clk_src(csrc1), .cs_cfg(ccfg1));
  assign rd1[31:16] = 16'h0;

  task step; begin @(posedge clk); #1; sel = 0; we = 0; end endtask
  task wr(input [7:0] a, input [31:0] d); begin sel = 1; we = 1; addr = a; wd = d; step; end endtask
  task rdg(input [7:0] a, output [31:0] d); begin sel = 1; we = 0; addr = a; #1; d = rd; step; end endtask

  reg [31:0] v, v1;
  reg [31:0] exp_pad [0:11];
  reg [11:0] exp_insel;
  reg [2:0]  exp_csrc;
  reg [4:0]  exp_ccfg;
  integer i, j, n;
  reg [11:0] msk;

  initial begin
    if ($value$plusargs("seed=%d", seed)) ;
    $display("tb_pin_mux_corner seed=%0d", seed);
    pin = 12'h000;
    #12;
    // P4: reset values, no X on anything
    `CHECK(^{po, poe, di, ai, ci, psync, csrc, ccfg} !== 1'bx, "P4 no X on outputs in reset")
    rst_n = 1;
    repeat (3) @(posedge clk); #1;
    `CHECK(^{po, poe, di, ai, ci, psync, csrc, ccfg} !== 1'bx, "P4 no X on outputs after reset (pad_in = 0)")
    pin = 12'hFFF; repeat (3) @(posedge clk); #1;

    // P1: BUS_W = 32 upper bits
    for (i = 0; i < 12; i = i + 1) begin
      wr(i, 32'hFFFF_FFC0 | (i & 6'h3F));   // low 6 bits = i, everything above set
      rdg(i, v);
      `CHECK(v === (i & 32'h3F), "P1 PADn upper write bits ignored, read upper zero")
    end
    for (i = 0; i < 12; i = i + 1) wr(i, 0);
    wr(8'h0C, 32'hFFFF_F321); rdg(8'h0C, v); `CHECK(v === 32'h0000_0321, "P1 IN_SEL 12 bits, upper zero")
    wr(8'h0D, 32'hFFFF_FFFB); rdg(8'h0D, v); `CHECK(v === 32'h0000_0003 && csrc === 3'd3, "P1 CLK_SRC 3 bits")
    wr(8'h0E, 32'hFFFF_FFF5); rdg(8'h0E, v); `CHECK(v === 32'h0000_0015 && ccfg === 5'h15, "P1 CS_CFG 5 bits")
    pin = 12'hA55; repeat (3) @(posedge clk); #1;
    rdg(8'h0F, v); `CHECK(v === 32'h0000_0A55, "P1 PAD_IN zero extended")
    wr(8'h0C, 32'h0FFF); wr(8'h0D, 0); wr(8'h0E, 0);

    // P2 / P5: cross-talk and boundaries. unique pattern in each register, then verify nothing leaked
    for (i = 0; i < 12; i = i + 1) begin exp_pad[i] = 32'h0; end
    exp_insel = 12'hFFF; exp_csrc = 0; exp_ccfg = 0;
    for (n = 0; n < 300; n = n + 1) begin
      j = $random(seed) & 15;
      if (j < 12)        begin exp_pad[j] = $random(seed) & 32'h3F; wr(j, exp_pad[j] | ($random(seed) & 32'hFFFF_FFC0)); end
      else if (j == 12)  begin exp_insel = $random(seed); wr(8'h0C, {20'h5A5A5, exp_insel}); end
      else if (j == 13)  begin exp_csrc = $random(seed); wr(8'h0D, {29'h1FFFFFFF, exp_csrc}); end
      else               begin exp_ccfg = $random(seed); wr(8'h0E, {27'h7FFFFFF, exp_ccfg}); end
      if ((n % 10) == 9) begin
        for (i = 0; i < 12; i = i + 1) begin rdg(i, v); `CHECK(v === exp_pad[i], "P2 PADn holds value") end
        rdg(8'h0C, v); `CHECK(v === {20'h0, exp_insel}, "P2 IN_SEL holds value")
        rdg(8'h0D, v); `CHECK(v === {29'h0, exp_csrc} && csrc === exp_csrc, "P2 CLK_SRC holds value")
        rdg(8'h0E, v); `CHECK(v === {27'h0, exp_ccfg} && ccfg === exp_ccfg, "P2 CS_CFG holds value")
        // read-only / unmapped offsets also leave everything alone
        wr(8'h0F, 32'hFFFFFFFF); wr(8'h10, 32'hFFFFFFFF); wr(8'h20, 32'hFFFFFFFF); wr(8'h8C, 32'hFFFFFFFF);
        rdg(8'h0C, v); `CHECK(v === {20'h0, exp_insel}, "P5 IN_SEL untouched by writes to 0x0F/0x10/0x20/0x8C")
        rdg(8'h00, v); `CHECK(v === exp_pad[0], "P5 PAD0 untouched by writes to 0x10/0x20/0x8C")
      end
    end
    // P6: read strobes and strobe-less writes do not write
    sel = 1; we = 0; addr = 8'h0D; wd = 32'h7; step;
    `CHECK(csrc === exp_csrc, "P6 read cycle with write data does not modify CLK_SRC")
    sel = 0; we = 1; addr = 8'h0D; wd = 32'h7; step;
    `CHECK(csrc === exp_csrc, "P6 we without sel does not modify CLK_SRC")
    for (i = 0; i < 12; i = i + 1) wr(i, 0);
    wr(8'h0C, 32'h0FFF); wr(8'h0D, 0); wr(8'h0E, 0);

    // P7: pad function changes with the write edge
    ll = 4'b0001; lo = 4'b0001; #1;
    `CHECK(poe[4] === 1'b0, "P7 pad Hi-Z before configuration")
    sel = 1; we = 1; addr = 4; wd = 32'd1;      // DAT on pad 4
    @(posedge clk); #1; sel = 0; we = 0;
    `CHECK(poe[4] === 1'b1 && po[4] === 1'b1, "P7 pad 4 drives immediately after the write edge")
    // P4: no X with random configuration and defined line inputs
    for (n = 0; n < 100; n = n + 1) begin
      for (i = 0; i < 12; i = i + 1) wr(i, $random(seed));
      for (i = 0; i < 8; i = i + 1) begin
        ll = $random(seed); lo = $random(seed); cl = $random(seed); co = $random(seed); #1;
        `CHECK(^{po, poe} !== 1'bx, "P4 no X on pad_out/pad_oe with defined inputs")
        `CHECK(^{di, ai, ci} !== 1'bx, "P4 no X on dat/aux/clk_in")
      end
    end
    for (i = 0; i < 12; i = i + 1) wr(i, 0);

    // P3: N_PADS = 1, N_CS = 1
    pin = 12'hFFF; repeat (3) @(posedge clk); #1;
    sel = 1; we = 0; addr = 8'h0C; #1; `CHECK(rd1[15:0] === 16'h0FFF, "P3 N=1 IN_SEL reset 0xFFF")
    step;
    sel = 1; we = 0; addr = 8'h0F; #1; `CHECK(rd1[15:0] === 16'h0001, "P3 N=1 PAD_IN 1 bit wide, reads 1")
    step;
    wr(0, 32'h0000_0004);                                       // PAD0 <- CS0
    cl = 7'b0000001; co = 7'b0000001; #1;
    `CHECK(po1 === 1'b1 && poe1 === 1'b1, "P3 N=1 CS0 routed")
    wr(0, 32'h0000_0005);                                       // fsel 5 = CS1 which does not exist -> Hi-Z
    #1; `CHECK(poe1 === 1'b0, "P3 N=1 CS1 absent -> Hi-Z")
    wr(0, 32'h0000_0001);
    ll = 4'b0001; lo = 4'b0001; #1; `CHECK(po1 === 1'b1 && poe1 === 1'b1, "P3 N=1 DAT routed")
    wr(8'h0C, 32'h0FF0);                                        // dat_in <- pad 0, aux/clk absent
    pin[0] = 1'b0; repeat (3) @(posedge clk); #1;
    `CHECK(di1 === 1'b0 && ai1 === 1'b1 && ci1 === 1'b1, "P3 N=1 dat_in follows pad 0, others constant 1")
    wr(8'h0C, 32'h0FF1);                                        // dat_in <- pad 1 (absent)
    `CHECK(di1 === 1'b1 && ai1 === 1'b1 && ci1 === 1'b1, "P3 N=1 select of absent pad reads 1")
    wr(0, 32'h0020);
    wr(8'h0C, 32'h0FF0);
    `CHECK(di1 === 1'b1, "P3 N=1 invert applies to pad 0 input")

    `TB_SUMMARY
    $finish;
  end
endmodule
