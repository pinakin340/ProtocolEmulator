`timescale 1ns/1ps
// Unit testbench for crc_unit: standard catalogue vectors (CRC-16/USB, CRC-5/USB,
// CRC-8/SMBUS), init/soft_rst/priority behaviour and a randomised comparison against
// an independent software model (normal-form algorithm on a bit-reversed register).
module tb_crc_unit;
  parameter BUS_W = 16;

  integer errors = 0;
  `include "tb_utils.vh"

  reg         clk = 1'b0;
  reg         rst_n = 1'b0;
  reg         soft_rst = 1'b0;
  reg         init = 1'b0;
  reg  [3:0]  width_m1 = 4'd15;
  reg         reflect = 1'b1;
  reg  [15:0] poly = 16'h8005, init_val = 16'hFFFF, xorout = 16'hFFFF, residue = 16'hB001;
  reg         bit_valid = 1'b0;
  reg         bit_in = 1'b0;
  wire [15:0] crc, crc_out;
  wire        crc_ok;

  crc_unit #(.BUS_W(BUS_W)) dut (
    .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst), .init(init),
    .width_m1(width_m1), .reflect(reflect),
    .poly(poly), .init_val(init_val), .xorout(xorout), .residue(residue),
    .bit_valid(bit_valid), .bit_in(bit_in),
    .crc(crc), .crc_out(crc_out), .crc_ok(crc_ok)
  );

  always #5 clk = ~clk;

  integer seed = 32'h1234_5678;
  integer i, k, iter, nb, wv;
  reg [15:0] mask_t;

  // ---------------- helpers ----------------
  task cfg;
    input [3:0] wm1; input refl; input [15:0] p, iv, xo, res;
    begin
      width_m1 = wm1; reflect = refl; poly = p; init_val = iv; xorout = xo; residue = res;
    end
  endtask

  task do_init;
    begin
      @(negedge clk); init = 1'b1;
      @(negedge clk); init = 1'b0;
    end
  endtask

  // Feed nb bits of val back-to-back (bit_valid held high), lsb_first selects order.
  task feed_bits;
    input [31:0] val; input integer n; input lsbf;
    integer b;
    begin
      for (b = 0; b < n; b = b + 1) begin
        @(negedge clk);
        bit_valid = 1'b1;
        bit_in = lsbf ? val[b] : val[n - 1 - b];
      end
      @(negedge clk);
      bit_valid = 1'b0;
      bit_in = 1'b0;
    end
  endtask

  // software reference -------------------------------------------------------
  function [15:0] sw_rev;
    input [15:0] v; input integer w;
    integer q;
    begin
      sw_rev = 16'h0;
      for (q = 0; q < w; q = q + 1) sw_rev[q] = v[w - 1 - q];
    end
  endfunction

  reg [15:0] sw_n;     // normal-domain register
  task sw_init;
    input integer w; input refl; input [15:0] iv;
    reg [15:0] m;
    begin
      m = (w == 16) ? 16'hFFFF : ((16'd1 << w) - 16'd1);
      sw_n = refl ? sw_rev(iv & m, w) : (iv & m);
    end
  endtask
  task sw_step;
    input integer w; input [15:0] p; input b;
    reg [15:0] m; reg fb;
    begin
      m = (w == 16) ? 16'hFFFF : ((16'd1 << w) - 16'd1);
      fb = sw_n[w - 1] ^ b;
      sw_n = ((sw_n << 1) ^ (fb ? (p & m) : 16'h0)) & m;
    end
  endtask
  function [15:0] sw_val;   // register value in dut orientation
    input integer w; input refl;
    begin
      sw_val = refl ? sw_rev(sw_n, w) : sw_n;
    end
  endfunction

  reg [7:0] vec9 [0:8];
  reg [7:0] vecd [0:7];

  initial begin
    $display("tb_crc_unit seed=%0d", seed);
    if ($value$plusargs("seed=%d", seed)) $display("tb_crc_unit seed override=%0d", seed);

    vec9[0]="1"; vec9[1]="2"; vec9[2]="3"; vec9[3]="4"; vec9[4]="5";
    vec9[5]="6"; vec9[6]="7"; vec9[7]="8"; vec9[8]="9";
    vecd[0]=8'h80; vecd[1]=8'h06; vecd[2]=8'h00; vecd[3]=8'h01;
    vecd[4]=8'h00; vecd[5]=8'h00; vecd[6]=8'h40; vecd[7]=8'h00;

    repeat (3) @(negedge clk);
    rst_n = 1'b1;
    @(negedge clk);

    // reset value
    `CHECK(crc == 16'h0000, "crc cleared by reset")

    // ---------------- CRC-16/USB ----------------
    cfg(4'd15, 1'b1, 16'h8005, 16'hFFFF, 16'hFFFF, 16'hB001);
    do_init;
    `CHECK(crc == 16'hFFFF, "init loads 0xFFFF (crc16)")
    `CHECK(crc_out == 16'h0000, "crc_out after init = FFFF^FFFF")
    for (i = 0; i < 9; i = i + 1) feed_bits(vec9[i], 8, 1'b1);
    @(negedge clk);
    `CHECK(crc_out == 16'hB4C8, "CRC-16/USB check value 123456789 = B4C8")

    do_init;
    for (i = 0; i < 8; i = i + 1) feed_bits(vecd[i], 8, 1'b1);
    @(negedge clk);
    `CHECK(crc_out == 16'h94DD, "CRC-16/USB of GET_DESCRIPTOR setup data = 94DD")
    `CHECK(crc_ok == 1'b0, "crc_ok low before CRC appended")
    feed_bits({16'h0, crc_out}, 16, 1'b1);
    @(negedge clk);
    `CHECK(crc == 16'hB001, "CRC-16/USB residue after appending 94DD = B001")
    `CHECK(crc_ok == 1'b1, "crc_ok high at residue (crc16)")
    // corrupt one bit -> not ok
    do_init;
    for (i = 0; i < 8; i = i + 1) feed_bits(vecd[i], 8, 1'b1);
    feed_bits(32'h0000_94DC, 16, 1'b1);
    @(negedge clk);
    `CHECK(crc_ok == 1'b0, "crc_ok low with corrupted CRC")

    // streaming without a gap between bytes (continuous bit_valid)
    do_init;
    begin : stream_blk
      integer bb;
      for (bb = 0; bb < 72; bb = bb + 1) begin   // 9 bytes * 8 bits
        @(negedge clk);
        bit_valid = 1'b1;
        bit_in = vec9[bb / 8] >> (bb % 8);
      end
      @(negedge clk); bit_valid = 1'b0;
    end
    @(negedge clk);
    `CHECK(crc_out == 16'hB4C8, "CRC-16/USB continuous stream = B4C8")

    // ---------------- CRC-5/USB ----------------
    cfg(4'd4, 1'b1, 16'h0005, 16'h001F, 16'h001F, 16'h0006);
    do_init;
    `CHECK(crc == 16'h001F, "crc5 init 1F")
    for (i = 0; i < 9; i = i + 1) feed_bits(vec9[i], 8, 1'b1);
    @(negedge clk);
    `CHECK(crc_out == 16'h0019, "CRC-5/USB check value 123456789 = 19")
    do_init;
    feed_bits(32'h0, 11, 1'b1);
    @(negedge clk);
    `CHECK(crc_out == 16'h0002, "CRC-5/USB of 11 zero bits = 02")
    feed_bits({16'h0, crc_out}, 5, 1'b1);
    @(negedge clk);
    `CHECK(crc == 16'h0006, "CRC-5/USB residue = 06")
    `CHECK(crc_ok == 1'b1, "crc_ok high at residue (crc5)")
    // init value is masked to W bits
    cfg(4'd4, 1'b1, 16'h0005, 16'hFFFF, 16'hFFFF, 16'hFFE6);
    do_init;
    `CHECK(crc == 16'h001F, "init_val masked to 5 bits")
    `CHECK(crc_out == 16'h0000, "crc_out masked to 5 bits")

    // ---------------- CRC-8/SMBUS ----------------
    cfg(4'd7, 1'b0, 16'h0007, 16'h0000, 16'h0000, 16'h0000);
    do_init;
    for (i = 0; i < 9; i = i + 1) feed_bits(vec9[i], 8, 1'b0);
    @(negedge clk);
    `CHECK(crc_out == 16'h00F4, "CRC-8/SMBUS check value 123456789 = F4")
    feed_bits({24'h0, crc_out[7:0]}, 8, 1'b0);
    @(negedge clk);
    `CHECK(crc == 16'h0000, "CRC-8/SMBUS register is 0 after appending CRC")
    `CHECK(crc_ok == 1'b1, "crc_ok high (residue 0)")

    // ---------------- control behaviour ----------------
    cfg(4'd15, 1'b1, 16'h8005, 16'hFFFF, 16'hFFFF, 16'hB001);
    do_init;
    feed_bits(32'h55, 8, 1'b1);
    // bit_valid low holds the value
    begin : hold_blk
      reg [15:0] snap;
      snap = crc;
      repeat (5) @(negedge clk);
      bit_in = 1'b1;
      repeat (3) @(negedge clk);
      `CHECK(crc == snap, "crc holds while bit_valid = 0")
      bit_in = 1'b0;
    end
    // init has priority over bit_valid
    @(negedge clk); init = 1'b1; bit_valid = 1'b1; bit_in = 1'b1;
    @(negedge clk); init = 1'b0; bit_valid = 1'b0; bit_in = 1'b0;
    @(negedge clk);
    `CHECK(crc == 16'hFFFF, "init wins over bit_valid")
    // soft_rst clears and wins over init
    @(negedge clk); soft_rst = 1'b1; init = 1'b1; bit_valid = 1'b1;
    @(negedge clk); soft_rst = 1'b0; init = 1'b0; bit_valid = 1'b0;
    @(negedge clk);
    `CHECK(crc == 16'h0000, "soft_rst clears crc (wins over init)")
    // async reset clears
    do_init;
    #1 rst_n = 1'b0;
    #1;
    `CHECK(crc == 16'h0000, "async reset clears crc")
    @(negedge clk); rst_n = 1'b1;
    @(negedge clk);

    // ---------------- width reduced without init: outputs stay inside the W-bit mask ----------------
    cfg(4'd15, 1'b1, 16'h8005, 16'hFFFF, 16'hFFFF, 16'hB001);
    do_init;
    @(negedge clk);
    `CHECK(crc == 16'hFFFF, "width test setup: crc = FFFF")
    width_m1 = 4'd4;                              // W = 5, register not re-initialised
    @(negedge clk);
    `CHECK((crc & ~16'h001F) == 16'h0000, "crc output is masked to the current width (header: always within mask)")
    `CHECK((crc_out & ~16'h001F) == 16'h0000, "crc_out masked after width reduction")
    width_m1 = 4'd0;                              // W = 1
    @(negedge clk);
    `CHECK((crc & ~16'h0001) == 16'h0000, "crc masked at W = 1")
    width_m1 = 4'd15;

    // ---------------- randomised comparison with the software model ----------------
    for (iter = 0; iter < 400; iter = iter + 1) begin
      wv = 1 + (($random(seed) & 32'h7fffffff) % 16);
      mask_t = (wv == 16) ? 16'hFFFF : ((16'd1 << wv) - 16'd1);
      cfg(wv - 1, $random(seed), $random(seed), $random(seed), $random(seed), $random(seed));
      do_init;
      sw_init(wv, reflect, init_val);
      @(negedge clk);
      `CHECK(crc == sw_val(wv, reflect), "random: init value")
      nb = 1 + (($random(seed) & 32'h7fffffff) % 40);
      for (k = 0; k < nb; k = k + 1) begin
        @(negedge clk);
        bit_valid = 1'b1; bit_in = $random(seed);
        sw_step(wv, poly, bit_in);
        @(negedge clk);
        bit_valid = 1'b0;
        `CHECK(crc == sw_val(wv, reflect), "random: crc register after bit")
        `CHECK(crc_out == ((sw_val(wv, reflect) ^ xorout) & mask_t), "random: crc_out")
        `CHECK(crc_ok == (sw_val(wv, reflect) == (residue & mask_t)), "random: crc_ok")
        if (errors > 20) begin `TB_SUMMARY $finish; end
      end
    end

    `TB_SUMMARY
    $finish;
  end

  initial begin
    #50_000_000;
    $display("FAIL: watchdog timeout");
    $finish;
  end
endmodule
