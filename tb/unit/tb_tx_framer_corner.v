`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_tx_framer_corner : adversarial corner-case testbench for tx_framer
//
// Complements tb_tx_framer (which is reference-model driven).  Every check here has
// an analytically derived expectation (no shared reference model), so an
// interpretation error common to RTL and the main tb cannot hide:
//   K1  start in the very cycle of the tick that ends the active frame (seamless
//       promotion path), one cycle earlier (slot path) and one cycle later (idle path)
//   K2  start held high continuously: accepted-command count == done count, data
//       order preserved (1-cell frames, many R/CELL)
//   K3  CRC chain at the exact documented timing boundary R*(CELL-dout_t) == 2
//   K4  stretch stall that never ends: abort / soft_rst break it; long stall resumes
//   K5  arbitration loss in the same cycle as a start: command dropped
//   K6  asynchronous reset in the middle of a frame (also clears the stuff counter)
//   K7  X monitor on every output for the whole run
//   K8  abort/soft_rst/SET/start simultaneous events
//   K9  start while the slot is full in the promotion cycle is ignored
//   K10 literal 23-cell frame: 16 bits + start + parity + 2 stop + 3 stuff cells
//   K13 timing-position boundaries (CELL = 32 with all positions 31, CELL = 1)
//   K16 crc_word is captured exactly in the accept / promotion cycle
//   BUS_W 8 / 32 instances run in lock-step with the BUS_W=16 one (K1, K2).
// Timing reference: tick in cycle N -> effect visible in cycle N+1.
// -----------------------------------------------------------------------------
module tb_tx_framer_corner;
  parameter BUS_W = 16;

  integer errors = 0;
  `include "tb_utils.vh"

  // ------------------------------------------------------------------ DUT I/O
  reg         clk = 1'b0;
  reg         rst_n = 1'b0;
  reg         soft_rst = 1'b0;
  reg         tick = 1'b0;
  reg         abort = 1'b0;
  reg  [4:0]  cell_len_m1 = 5'd15, dout_t = 5'd0, samp_t = 5'd8, cka_t = 5'd0, cki_t = 5'd0;
  reg         ck_base = 1'b0, ck_en = 1'b0, stretch_en = 1'b0, diff_en = 1'b0, nrzi_en = 1'b0, arb_en = 1'b0;
  reg  [2:0]  stuff_n = 3'd0;
  reg         coding_reset = 1'b0;
  reg         start = 1'b0;
  reg  [15:0] data16 = 16'h0000;
  wire [BUS_W-1:0] data = data16;
  reg  [3:0]  nbits_m1 = 4'd7;
  reg         lsb_first = 1'b1, start_bit_en = 1'b0;
  reg  [1:0]  parity = 2'd0, stop_bits = 2'd0;
  reg         crc_en = 1'b0, use_crc = 1'b0;
  reg  [15:0] crc_word_r = 16'h0000;
  reg         crc_from_unit = 1'b0;
  reg         crc_cnt_en = 1'b0;
  wire [15:0] crc_out_w, crc_w;
  wire        crc_ok_w;
  wire [15:0] crc_word = crc_from_unit ? crc_out_w : crc_word_r;
  wire        ready, idle, done, samp_strobe, arb_lost, crc_valid, crc_bit;
  reg         set_we = 1'b0;
  reg  [3:0]  set_mask = 4'd0, set_lvl = 4'd0, set_oe = 4'd0;
  wire [3:0]  line_lvl, line_oe;
  reg         dat_pull = 1'b0;
  reg         clk_hold = 1'b0;                 // 1 = a slave holds CLK low
  wire        dat_in = line_lvl[0] & ~dat_pull;
  wire        clk_in = line_lvl[2] & ~clk_hold;

  tx_framer #(.BUS_W(BUS_W)) dut (
    .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst), .tick(tick), .abort(abort),
    .cell_len_m1(cell_len_m1), .dout_t(dout_t), .samp_t(samp_t), .cka_t(cka_t), .cki_t(cki_t),
    .ck_base(ck_base), .ck_en(ck_en), .stretch_en(stretch_en), .diff_en(diff_en),
    .nrzi_en(nrzi_en), .arb_en(arb_en), .no_arb(1'b0), .stuff_n(stuff_n), .coding_reset(coding_reset),
    .start(start), .data(data), .nbits_m1(nbits_m1), .lsb_first(lsb_first),
    .start_bit_en(start_bit_en), .parity(parity), .stop_bits(stop_bits),
    .crc_en(crc_en), .use_crc(use_crc), .crc_word(crc_word),
    .ready(ready), .idle(idle), .done(done), .samp_strobe(samp_strobe),
    .arb_lost(arb_lost), .crc_valid(crc_valid), .crc_bit(crc_bit),
    .set_we(set_we), .set_mask(set_mask), .set_lvl(set_lvl), .set_oe(set_oe),
    .dat_in(dat_in), .clk_in(clk_in), .line_lvl(line_lvl), .line_oe(line_oe)
  );

  // BUS_W variants running in lock-step (zero-extended / truncated data)
  wire        r8_ready, r8_idle, r8_done, r8_samp, r8_arb, r8_crcv, r8_crcb;
  wire [3:0]  r8_lvl, r8_oe;
  wire        r32_ready, r32_idle, r32_done, r32_samp, r32_arb, r32_crcv, r32_crcb;
  wire [3:0]  r32_lvl, r32_oe;
  tx_framer #(.BUS_W(8)) dut8 (
    .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst), .tick(tick), .abort(abort),
    .cell_len_m1(cell_len_m1), .dout_t(dout_t), .samp_t(samp_t), .cka_t(cka_t), .cki_t(cki_t),
    .ck_base(ck_base), .ck_en(ck_en), .stretch_en(stretch_en), .diff_en(diff_en),
    .nrzi_en(nrzi_en), .arb_en(arb_en), .no_arb(1'b0), .stuff_n(stuff_n), .coding_reset(coding_reset),
    .start(start), .data(data16[7:0]), .nbits_m1(nbits_m1), .lsb_first(lsb_first),
    .start_bit_en(start_bit_en), .parity(parity), .stop_bits(stop_bits),
    .crc_en(crc_en), .use_crc(use_crc), .crc_word(crc_word),
    .ready(r8_ready), .idle(r8_idle), .done(r8_done), .samp_strobe(r8_samp),
    .arb_lost(r8_arb), .crc_valid(r8_crcv), .crc_bit(r8_crcb),
    .set_we(set_we), .set_mask(set_mask), .set_lvl(set_lvl), .set_oe(set_oe),
    .dat_in(dat_in), .clk_in(clk_in), .line_lvl(r8_lvl), .line_oe(r8_oe)
  );
  tx_framer #(.BUS_W(32)) dut32 (
    .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst), .tick(tick), .abort(abort),
    .cell_len_m1(cell_len_m1), .dout_t(dout_t), .samp_t(samp_t), .cka_t(cka_t), .cki_t(cki_t),
    .ck_base(ck_base), .ck_en(ck_en), .stretch_en(stretch_en), .diff_en(diff_en),
    .nrzi_en(nrzi_en), .arb_en(arb_en), .no_arb(1'b0), .stuff_n(stuff_n), .coding_reset(coding_reset),
    .start(start), .data({16'h0000, data16}), .nbits_m1(nbits_m1), .lsb_first(lsb_first),
    .start_bit_en(start_bit_en), .parity(parity), .stop_bits(stop_bits),
    .crc_en(crc_en), .use_crc(use_crc), .crc_word(crc_word),
    .ready(r32_ready), .idle(r32_idle), .done(r32_done), .samp_strobe(r32_samp),
    .arb_lost(r32_arb), .crc_valid(r32_crcv), .crc_bit(r32_crcb),
    .set_we(set_we), .set_mask(set_mask), .set_lvl(set_lvl), .set_oe(set_oe),
    .dat_in(dat_in), .clk_in(clk_in), .line_lvl(r32_lvl), .line_oe(r32_oe)
  );

  reg crc_init = 1'b0;
  crc_unit #(.BUS_W(BUS_W)) u_crc (
    .clk(clk), .rst_n(rst_n), .soft_rst(1'b0), .init(crc_init),
    .width_m1(4'd15), .reflect(1'b1),
    .poly(16'h8005), .init_val(16'hFFFF), .xorout(16'hFFFF), .residue(16'hB001),
    .bit_valid(crc_valid), .bit_in(crc_bit),
    .crc(crc_w), .crc_out(crc_out_w), .crc_ok(crc_ok_w)
  );

  always #5 clk = ~clk;

  always @(posedge clk) if (crc_cnt_en) crc_word_r <= crc_word_r + 16'd1;

  // ------------------------------------------------------------------ tick generator
  integer tick_r = 3;
  integer tcnt = 0;
  reg     tick_gate = 1'b1;
  always @(posedge clk) begin
    if (tcnt >= tick_r - 1) begin
      tick <= tick_gate;
      tcnt <= 0;
    end else begin
      tick <= 1'b0;
      tcnt <= tcnt + 1;
    end
  end

  // ------------------------------------------------------------------ logging
  integer cyc = 0;
  reg [3:0]  lvl_log [0:32767];
  reg [3:0]  oe_log  [0:32767];
  reg [7:0]  ev_log  [0:32767];   // {idle,ready,crc_bit,crc_valid,arb,samp,done,tick}
  reg [15:0] cw_log  [0:32767];
  always @(posedge clk) begin
    lvl_log[cyc & 32767] = line_lvl;
    oe_log[cyc & 32767]  = line_oe;
    ev_log[cyc & 32767]  = {idle, ready, crc_bit, crc_valid, arb_lost, samp_strobe, done, tick};
    cw_log[cyc & 32767]  = crc_word;
    cyc <= cyc + 1;
  end
  function lvb;  input integer c; input integer i; reg [3:0] t; begin t = lvl_log[c & 32767]; lvb = t[i]; end endfunction
  function [7:0] ev;  input integer c; begin ev = ev_log[c & 32767]; end endfunction
  function e_tick; input integer c; reg [7:0] t; begin t = ev(c); e_tick = t[0]; end endfunction
  function e_done; input integer c; reg [7:0] t; begin t = ev(c); e_done = t[1]; end endfunction
  function e_samp; input integer c; reg [7:0] t; begin t = ev(c); e_samp = t[2]; end endfunction
  function e_arb;  input integer c; reg [7:0] t; begin t = ev(c); e_arb  = t[3]; end endfunction
  function e_crcv; input integer c; reg [7:0] t; begin t = ev(c); e_crcv = t[4]; end endfunction

  // ------------------------------------------------------------------ K7: X monitor + BUS_W lock-step
  reg mon_en = 1'b0;
  reg eq_en  = 1'b0;
  always @(posedge clk) if (mon_en) begin
    `CHECK((^{line_lvl, line_oe, ready, idle, done, samp_strobe, arb_lost, crc_valid, crc_bit}) !== 1'bx,
           "K7: no X on tx_framer outputs")
  end
  always @(posedge clk) if (eq_en) begin
    `CHECK({r8_lvl, r8_oe, r8_ready, r8_idle, r8_done, r8_samp, r8_arb, r8_crcv, r8_crcb} ===
           {line_lvl, line_oe, ready, idle, done, samp_strobe, arb_lost, crc_valid, crc_bit},
           "BUS_W=8 instance differs from BUS_W=16/param instance")
    `CHECK({r32_lvl, r32_oe, r32_ready, r32_idle, r32_done, r32_samp, r32_arb, r32_crcv, r32_crcb} ===
           {line_lvl, line_oe, ready, idle, done, samp_strobe, arb_lost, crc_valid, crc_bit},
           "BUS_W=32 instance differs from BUS_W=16/param instance")
  end

  // ------------------------------------------------------------------ helpers
  integer seed = 32'h0BAD_CAFE;
  function integer urand;
    input integer n;
    begin
      urand = ($random(seed) & 32'h7fffffff) % n;
    end
  endfunction

  task cyc1; begin @(posedge clk); #1; end endtask
  task waitc;
    input integer n;
    integer q;
    begin for (q = 0; q < n; q = q + 1) begin @(posedge clk); #1; end end
  endtask
  task set_tick;
    input integer r;
    begin tick_r = r; tcnt = 0; cyc1; end
  endtask
  task do_soft_rst;
    begin
      soft_rst = 1'b1; cyc1; soft_rst = 1'b0; cyc1;
    end
  endtask
  task do_set;
    input [3:0] m, l, o;
    begin
      set_we = 1'b1; set_mask = m; set_lvl = l; set_oe = o;
      cyc1;
      set_we = 1'b0; set_mask = 4'd0;
    end
  endtask
  task cfg_basic;      // UART-like, strobe at phase 0 so that DAT-at-strobe decodes the bit
    input integer r; input integer cl;
    begin
      set_tick(r);
      cell_len_m1 = cl - 1; dout_t = 0; samp_t = 0; cka_t = 0; cki_t = 0;
      ck_en = 0; ck_base = 0; stretch_en = 0; diff_en = 0; nrzi_en = 0; arb_en = 0; stuff_n = 0;
      clk_hold = 1'b0; dat_pull = 1'b0;
    end
  endtask
  task put_cmd;
    input [15:0] d; input [3:0] nb; input lsb, sbe; input [1:0] par, stp; input crcen, ucrc;
    begin
      data16 = d; nbits_m1 = nb; lsb_first = lsb; start_bit_en = sbe;
      parity = par; stop_bits = stp; crc_en = crcen; use_crc = ucrc;
    end
  endtask
  task scramble_cmd;
    begin
      data16 = $random(seed); nbits_m1 = $random(seed); lsb_first = $random(seed);
      start_bit_en = $random(seed); parity = $random(seed); stop_bits = $random(seed);
      crc_en = $random(seed); use_crc = 1'b0;
    end
  endtask
  // one-cycle start pulse; returns the accept-candidate cycle in acc_c
  integer acc_c = 0;
  task pulse_start;
    begin
      acc_c = cyc; start = 1'b1; cyc1; start = 1'b0; scramble_cmd;
    end
  endtask
  task send_when_ready;     // wait for ready, then pulse start (command already in place)
    integer g;
    begin
      g = 0;
      while (!ready && g < 100000) begin cyc1; g = g + 1; end
      start = 1'b1; acc_c = cyc; cyc1; start = 1'b0;
    end
  endtask
  task wait_idle;
    integer g;
    begin
      g = 0;
      while (!idle && g < 200000) begin cyc1; g = g + 1; end
      `CHECK(g < 200000, "timeout waiting for idle")
    end
  endtask
  // first cycle with a tick strictly after cycle c
  function integer first_tick_after;
    input integer c;
    integer t;
    begin
      t = c + 1;
      while (!e_tick(t)) t = t + 1;
      first_tick_after = t;
    end
  endfunction

  // leave the tb positioned in the cycle that holds the idx-th (0-based) tick strictly
  // after cycle c (c = accept cycle); counts ticks of already logged cycles first
  integer gt_n, gt_t;
  reg     gt_found;
  task goto_tick;
    input integer c; input integer idx;
    begin
      gt_n = 0; gt_t = c + 1;
      while (gt_t < cyc) begin if (e_tick(gt_t)) gt_n = gt_n + 1; gt_t = gt_t + 1; end
      gt_found = 1'b0;
      `CHECK(gt_n <= idx, "goto_tick: requested tick already passed")
      while (!gt_found && gt_n <= idx) begin
        if (tick) begin if (gt_n == idx) gt_found = 1'b1; gt_n = gt_n + 1; end
        if (!gt_found) cyc1;
      end
    end
  endtask

  // DAT at strobe cycles collected from the log
  reg     got [0:4095];
  integer got_n;
  task collect;
    input integer from_c; input integer to_c;
    integer c;
    begin
      got_n = 0;
      for (c = from_c; c <= to_c; c = c + 1)
        if (e_samp(c) && got_n < 4096) begin got[got_n] = lvb(c, 0); got_n = got_n + 1; end
    end
  endtask
  function [15:0] got_word;    // first n collected bits, LSB first, from index base
    input integer base; input integer n;
    integer q;
    reg [15:0] w;
    begin
      w = 16'h0000;
      for (q = 0; q < n; q = q + 1) w[q] = got[base + q];
      got_word = w;
    end
  endfunction
  function integer count_done;
    input integer from_c; input integer to_c;
    integer c, n;
    begin
      n = 0;
      for (c = from_c; c <= to_c; c = c + 1) if (e_done(c)) n = n + 1;
      count_done = n;
    end
  endfunction

  // ------------------------------------------------------------------ K1
  reg         k1_es  [0:1023];
  reg         k1_eb  [0:1023];
  reg         k1_ed  [0:1023];
  integer     k1_i;
  task k1;
    input integer R; input integer CL; input integer off;
    integer T0, TB, tcount, c, j, E, idx, cell_per, accA, accB, nA;
    reg  [5:0] bitsq;
    begin
      cfg_basic(R, CL);
      do_soft_rst;
      eq_en = 1'b1;
      waitc(urand(R + 1));
      nA = 3;
      // frame A: 3 bits, 1,0,1
      put_cmd(16'h0005, 4'd2, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      pulse_start; accA = acc_c;
      // position in the cycle of the last tick of frame A (0-based tick index nA*CL-1 after accA)
      goto_tick(accA, nA * CL - 1);
      // B command
      put_cmd(16'h0003, 4'd2, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      // current cycle holds tick idx nA*CL-1 (it is the cycle we stopped in)
      waitc(R + off);
      pulse_start; accB = acc_c;
      wait_idle;
      waitc(R * 3 + 3);
      eq_en = 1'b0;
      // ---- expectations
      T0 = first_tick_after(accA);
      for (k1_i = 0; k1_i < 1024; k1_i = k1_i + 1) begin k1_es[k1_i] = 1'b0; k1_eb[k1_i] = 1'b0; k1_ed[k1_i] = 1'b0; end
      for (j = 0; j < nA; j = j + 1) begin
        idx = (T0 + j * CL * R + 1) - accA;
        k1_es[idx] = 1'b1; k1_eb[idx] = (j == 1) ? 1'b0 : 1'b1;
      end
      k1_ed[(T0 + nA * CL * R + 1) - accA] = 1'b1;
      if (off <= 0) TB = T0 + nA * CL * R;
      else          TB = first_tick_after(accB);
      for (j = 0; j < 3; j = j + 1) begin
        idx = (TB + j * CL * R + 1) - accA;
        k1_es[idx] = 1'b1; k1_eb[idx] = (j == 2) ? 1'b0 : 1'b1;   // 1,1,0
      end
      k1_ed[(TB + nA * CL * R + 1) - accA] = 1'b1;
      for (c = accA; c < accA + 400 && c < cyc - 2; c = c + 1) begin
        idx = c - accA;
        if (idx < 1024) begin
          if (e_samp(c) !== k1_es[idx]) begin
            $display("  k1 R=%0d CL=%0d off=%0d: strobe mismatch at +%0d exp=%b got=%b", R, CL, off, idx, k1_es[idx], e_samp(c));
            errors = errors + 1;
          end
          if (k1_es[idx] && lvb(c, 0) !== k1_eb[idx]) begin
            $display("  k1 R=%0d CL=%0d off=%0d: DAT mismatch at +%0d exp=%b got=%b", R, CL, off, idx, k1_eb[idx], lvb(c, 0));
            errors = errors + 1;
          end
          if (e_done(c) !== k1_ed[idx]) begin
            $display("  k1 R=%0d CL=%0d off=%0d: done mismatch at +%0d exp=%b got=%b", R, CL, off, idx, k1_ed[idx], e_done(c));
            errors = errors + 1;
          end
        end
      end
    end
  endtask

  // ------------------------------------------------------------------ K2
  reg     k2_bits [0:4095];
  integer k2_n;
  task k2;
    input integer R; input integer CL; input integer ncyc;
    integer q, c0, c1, nd;
    begin
      cfg_basic(R, CL);
      do_soft_rst;
      eq_en = 1'b1;
      put_cmd(16'h0000, 4'd0, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      waitc(urand(R + 1));
      k2_n = 0;
      c0 = cyc;
      for (q = 0; q < ncyc; q = q + 1) begin
        data16 = $random(seed); nbits_m1 = 4'd0;
        start = 1'b1;
        if (ready && k2_n < 4096) begin k2_bits[k2_n] = data16[0]; k2_n = k2_n + 1; end
        cyc1;
      end
      start = 1'b0; scramble_cmd;
      wait_idle;
      waitc(R * 3 + 3);
      eq_en = 1'b0;
      c1 = cyc - 2;
      collect(c0, c1);
      nd = count_done(c0, c1);
      `CHECK(nd == k2_n, "K2: number of done pulses equals number of accepted commands")
      `CHECK(got_n == k2_n, "K2: number of strobes equals number of accepted commands")
      if (got_n != k2_n) $display("  K2 R=%0d CL=%0d ncyc=%0d: accepted=%0d strobes=%0d dones=%0d", R, CL, ncyc, k2_n, got_n, nd);
      for (q = 0; q < k2_n && q < got_n; q = q + 1)
        if (got[q] !== k2_bits[q]) begin
          $display("  K2 R=%0d CL=%0d: bit %0d exp=%b got=%b", R, CL, q, k2_bits[q], got[q]);
          errors = errors + 1;
          q = k2_n;
        end
    end
  endtask

  // ------------------------------------------------------------------ K3
  function [15:0] sw_crc16usb_byte;
    input [15:0] crc_in; input [7:0] b;
    integer q;
    reg [15:0] cr;
    begin
      cr = crc_in ^ {8'h00, b};
      for (q = 0; q < 8; q = q + 1) cr = cr[0] ? ((cr >> 1) ^ 16'hA001) : (cr >> 1);
      sw_crc16usb_byte = cr;
    end
  endfunction
  task k3;
    input integer R; input integer CL; input integer d;
    reg [15:0] cexp;
    integer c0, c1;
    begin
      set_tick(R);
      cell_len_m1 = CL - 1; dout_t = d; samp_t = d; cka_t = 0; cki_t = 0;
      ck_en = 0; stretch_en = 0; diff_en = 0; nrzi_en = 0; arb_en = 0; stuff_n = 0;
      crc_from_unit = 1'b1;
      do_soft_rst;
      @(negedge clk); crc_init = 1'b1; @(negedge clk); crc_init = 1'b0; #1;
      cexp = 16'hFFFF;
      cexp = sw_crc16usb_byte(cexp, 8'h31);
      cexp = sw_crc16usb_byte(cexp, 8'h32);
      cexp = sw_crc16usb_byte(cexp, 8'h33);
      cexp = ~cexp;
      waitc(urand(R + 1));
      c0 = cyc;
      put_cmd(16'h0031, 4'd7, 1'b1, 1'b0, 2'd0, 2'd0, 1'b1, 1'b0); send_when_ready;
      put_cmd(16'h0032, 4'd7, 1'b1, 1'b0, 2'd0, 2'd0, 1'b1, 1'b0); send_when_ready;
      put_cmd(16'h0033, 4'd7, 1'b1, 1'b0, 2'd0, 2'd0, 1'b1, 1'b0); send_when_ready;
      put_cmd(16'h0000, 4'd15, 1'b1, 1'b0, 2'd0, 2'd0, 1'b1, 1'b1); send_when_ready;
      wait_idle;
      waitc(R * 3 + 3);
      c1 = cyc - 2;
      collect(c0, c1);
      `CHECK(got_n == 40, "K3: 3 data bytes + 16 CRC bits = 40 data cells")
      `CHECK(got_word(0, 8) == 16'h0031 && got_word(8, 8) == 16'h0032 && got_word(16, 8) == 16'h0033,
             "K3: data bytes on the wire")
      `CHECK(got_word(24, 16) == cexp, "K3: transmitted CRC equals software CRC-16/USB")
      `CHECK(crc_w == 16'hB001 && crc_ok_w === 1'b1, "K3: residue B001 after data + CRC")
      if (got_word(24, 16) != cexp)
        $display("  K3 R=%0d CL=%0d dout=%0d: sent CRC %h expected %h", R, CL, d, got_word(24, 16), cexp);
      crc_from_unit = 1'b0;
    end
  endtask

  // ------------------------------------------------------------------ main
  integer ci, ri, gi, i, g, n1, n2, c0, c1, y, T0t, tcount, acc0;
  reg [15:0] w16;
  reg [22:0] lit_exp;

  initial begin
    $display("tb_tx_framer_corner seed=%0d", seed);
    if ($value$plusargs("seed=%d", seed)) $display("tb_tx_framer_corner seed override=%0d", seed);
    rst_n = 1'b0;
    repeat (4) @(posedge clk);
    #1 rst_n = 1'b1;
    mon_en = 1'b1;
    waitc(3);

    // ============================================================ K1
    $display("K1: start at / before / after the frame-ending tick");
    for (ri = 1; ri <= 3; ri = ri + 1)
      for (ci = 1; ci <= 3; ci = ci + 1)
        for (gi = -1; gi <= 1; gi = gi + 1)
          k1(ri, ci, gi);

    // ============================================================ K2
    $display("K2: continuously asserted start (handshake consistency)");
    k2(1, 1, 300);
    k2(1, 2, 300);
    k2(2, 1, 300);
    k2(3, 1, 300);
    k2(2, 2, 300);
    k2(1, 3, 300);
    k2(5, 1, 300);
    for (ci = 0; ci < 20; ci = ci + 1) k2(1 + urand(4), 1 + urand(4), 100 + urand(200));

    // ============================================================ K3
    $display("K3: CRC chain at the documented timing boundary");
    k3(1, 2, 0);
    k3(2, 1, 0);
    k3(1, 3, 1);
    k3(1, 4, 2);
    k3(3, 1, 0);
    k3(1, 5, 0);
    k3(2, 4, 3);

    // ============================================================ K4
    $display("K4: unbounded clock stretch, abort / soft_rst / late release");
    for (ri = 1; ri <= 3; ri = ri + 2) begin
      for (ci = 0; ci < 3; ci = ci + 1) begin
        set_tick(ri);
        cell_len_m1 = 15; dout_t = 4; samp_t = 12; cka_t = 8; cki_t = 0;
        ck_en = 1; ck_base = 0; stretch_en = 1; arb_en = 0; nrzi_en = 0; diff_en = 0; stuff_n = 0;
        clk_hold = 1'b0;
        do_soft_rst;
        do_set(4'b0100, 4'b0000, 4'b0100);
        put_cmd(16'h0002, 4'd1, 1'b0, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
        pulse_start;
        put_cmd(16'h00FF, 4'd7, 1'b0, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
        pulse_start;                    // queued behind
        g = 0;
        while (!line_lvl[2] && g < 2000) begin cyc1; g = g + 1; end
        clk_hold = 1'b1;                // slave holds SCL low from now on
        waitc(30);
        c0 = cyc;
        waitc(3000);
        c1 = cyc - 1;
        `CHECK(idle === 1'b0, "K4: still busy while stretched")
        `CHECK(line_lvl[2] === 1'b1, "K4: CLK stays released while stretched")
        `CHECK(count_done(c0, c1) == 0, "K4: no done while stretched")
        y = 0;
        for (g = c0; g < c1; g = g + 1) if (lvb(g, 0) !== lvb(c0, 0) || e_samp(g) || e_crcv(g)) y = y + 1;
        `CHECK(y == 0, "K4: frame frozen during stretch")
        if (ci == 0) begin
          abort = 1'b1; cyc1; abort = 1'b0;
          `CHECK(idle === 1'b1 && ready === 1'b1, "K4: abort ends an endless stall")
        end else if (ci == 1) begin
          soft_rst = 1'b1; cyc1; soft_rst = 1'b0;
          `CHECK(idle === 1'b1 && ready === 1'b1 && line_lvl === 4'h7, "K4: soft_rst ends an endless stall")
        end else begin
          clk_hold = 1'b0;               // slave releases late: both frames complete
          wait_idle;
          waitc(5);
          `CHECK(count_done(c1, cyc - 2) == 2, "K4: both frames complete after a very late release")
        end
        clk_hold = 1'b0;
        // framer usable again after the stall episode
        waitc(10);
        do_soft_rst;
        ck_en = 1'b1;
        put_cmd(16'h0001, 4'd0, 1'b0, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
        c0 = cyc;
        pulse_start;
        wait_idle;
        waitc(5);
        `CHECK(count_done(c0, cyc - 2) == 1, "K4: framer works after stall episode")
      end
    end
    ck_en = 1'b0; stretch_en = 1'b0;

    // ============================================================ K5
    $display("K5: arbitration loss in the same cycle as a start");
    for (ri = 1; ri <= 3; ri = ri + 1) begin
      cfg_basic(ri, 8);
      samp_t = 4; arb_en = 1;
      do_soft_rst;
      dat_pull = 1'b1;
      put_cmd(16'h0001, 4'd0, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);   // one '1' bit: loses at samp_t
      c0 = cyc;
      pulse_start;
      // tick index samp_t of cell 0 is processed in the target cycle
      tcount = 0;
      while (!(tick && tcount == 4)) begin
        if (tick) tcount = tcount + 1;
        cyc1;
      end
      put_cmd(16'h00FF, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0, 1'b0);
      start = 1'b1; cyc1; start = 1'b0; scramble_cmd;
      waitc(40 * ri);
      c1 = cyc - 2;
      y = 0;
      for (g = c0; g <= c1; g = g + 1) if (e_arb(g)) y = y + 1;
      `CHECK(y == 1, "K5: exactly one arb_lost")
      `CHECK(idle === 1'b1 && ready === 1'b1, "K5: idle after loss; simultaneous start did not leak in")
      `CHECK(count_done(c0, c1) == 0, "K5: no done pulse")
      `CHECK(line_lvl[0] === 1'b1 && line_lvl[2] === 1'b1, "K5: DAT/CLK released")
      dat_pull = 1'b0;
      // next start right after the loss works
      c0 = cyc;
      put_cmd(16'h0003, 4'd1, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      pulse_start;
      wait_idle; waitc(5);
      `CHECK(count_done(c0, cyc - 2) == 1, "K5: framer usable after arbitration loss")
      arb_en = 0;
    end

    // ============================================================ K6
    $display("K6: asynchronous reset in the middle of a frame");
    for (ri = 1; ri <= 3; ri = ri + 2) begin
      cfg_basic(ri, 4);
      stuff_n = 3; nrzi_en = 1; diff_en = 1;
      do_soft_rst;
      do_set(4'b0111, 4'b0011, 4'b0111);
      put_cmd(16'hFFFF, 4'd15, 1'b1, 1'b1, 2'd1, 2'd2, 1'b0, 1'b0);
      pulse_start;
      put_cmd(16'hFFFF, 4'd15, 1'b1, 1'b1, 2'd1, 2'd2, 1'b0, 1'b0);
      pulse_start;
      waitc(23 + urand(40));
      `CHECK(idle === 1'b0, "K6: busy before reset")
      #2 rst_n = 1'b0;
      #1;
      `CHECK(line_lvl === 4'h7 && line_oe === 4'h0 && idle === 1'b1 && ready === 1'b1 &&
             done === 1'b0 && samp_strobe === 1'b0 && arb_lost === 1'b0 && crc_valid === 1'b0,
             "K6: async reset clears state immediately")
      waitc(3);
      rst_n = 1'b1;
      cyc1;
      // run counter cleared by reset: 3 ones + stuff = 4 cells; no start/stop
      stuff_n = 3; nrzi_en = 0; diff_en = 0;
      put_cmd(16'h0007, 4'd2, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);   // 1,1,1
      c0 = cyc;
      pulse_start;
      wait_idle; waitc(5);
      T0t = first_tick_after(c0);
      y = -1;
      for (g = c0; g < cyc - 2; g = g + 1) if (e_done(g)) y = g;
      `CHECK(y == T0t + 4 * 4 * ri + 1, "K6: after reset the stuff run counter starts at 0 (3 ones + 1 stuff cell)")
    end

    // ============================================================ K8
    $display("K8: simultaneous abort / soft_rst / SET / start");
    cfg_basic(2, 4);
    // (a) abort + soft_rst: soft_rst wins
    do_soft_rst;
    do_set(4'b1111, 4'b0000, 4'b1111);
    put_cmd(16'h00FF, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0, 1'b0);
    pulse_start; waitc(8);
    abort = 1'b1; soft_rst = 1'b1; cyc1; abort = 1'b0; soft_rst = 1'b0;
    `CHECK(line_lvl === 4'h7 && line_oe === 4'h0 && idle === 1'b1, "K8a: soft_rst beats abort (lines 7, oe 0)")
    // (b) abort + SET same cycle
    put_cmd(16'h0000, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0, 1'b0);
    pulse_start; waitc(8);
    set_we = 1'b1; set_mask = 4'b1111; set_lvl = 4'b0000; set_oe = 4'b1111; abort = 1'b1;
    cyc1; set_we = 1'b0; set_mask = 0; abort = 1'b0;
    `CHECK(line_lvl === 4'b0001 && line_oe === 4'hF && idle === 1'b1,
           "K8b: abort wins on DAT; AUX/CLK/CS (not framer-owned) keep the SET value; all oe set")
    // (c) abort in the frame-ending tick cycle together with a start
    do_soft_rst;
    cfg_basic(1, 1);
    put_cmd(16'h0005, 4'd2, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
    c0 = cyc;
    pulse_start;
    tcount = 0;
    while (!(tick && tcount == 3)) begin if (tick) tcount = tcount + 1; cyc1; end
    put_cmd(16'h0003, 4'd2, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
    abort = 1'b1; start = 1'b1; cyc1; abort = 1'b0; start = 1'b0; scramble_cmd;
    `CHECK(idle === 1'b1 && ready === 1'b1, "K8c: abort + start at the ending tick: nothing starts")
    y = cyc;
    waitc(30);
    `CHECK(count_done(y, cyc - 2) == 0 && lvb(cyc - 2, 0) === 1'b1, "K8c: quiet after abort")
    // (d) abort while idle: harmless, no line changes, no pulses
    do_soft_rst;
    do_set(4'b0111, 4'b0000, 4'b0111);
    y = cyc;
    abort = 1'b1; cyc1; abort = 1'b0;
    waitc(5);
    `CHECK(line_lvl[2:0] === 3'b000 && line_oe[2:0] === 3'b111 && idle === 1'b1, "K8d: abort while idle changes no line")
    `CHECK(count_done(y, cyc - 2) == 0, "K8d: no done from abort")
    // (e) abort + frame start from idle: abort wins, then a new frame works
    put_cmd(16'h0003, 4'd1, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
    abort = 1'b1; start = 1'b1; cyc1; abort = 1'b0; start = 1'b0; scramble_cmd;
    `CHECK(idle === 1'b1, "K8e: abort + start from idle -> idle")
    // (f) soft_rst + start: soft_rst wins
    put_cmd(16'h0003, 4'd1, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
    soft_rst = 1'b1; start = 1'b1; cyc1; soft_rst = 1'b0; start = 1'b0; scramble_cmd;
    `CHECK(idle === 1'b1, "K8f: soft_rst + start -> idle")
    // (g) coding_reset + abort: no effect on correctness of next frame
    stuff_n = 3;
    put_cmd(16'h0003, 4'd1, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);   // 1,1: run = 2
    pulse_start; wait_idle; waitc(3);
    coding_reset = 1'b1; cyc1; coding_reset = 1'b0;
    put_cmd(16'h0003, 4'd1, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);   // run 2 again, no stuff yet
    c0 = cyc;
    pulse_start; wait_idle; waitc(3);
    `CHECK(count_done(c0, cyc - 2) == 1, "K8g: frame after coding_reset completes")
    T0t = first_tick_after(c0);
    y = -1;
    for (g = c0; g < cyc - 2; g = g + 1) if (e_done(g)) y = g;
    `CHECK(y == T0t + 2 * 1 * 1 + 1, "K8g: coding_reset cleared the run (2 cells, no stuff)")
    stuff_n = 0;

    // ============================================================ K9
    $display("K9: start with a full slot in the promotion cycle is ignored");
    for (ri = 1; ri <= 3; ri = ri + 1) begin
      cfg_basic(ri, 2);
      do_soft_rst;
      put_cmd(16'h0005, 4'd2, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      c0 = cyc;
      pulse_start;
      put_cmd(16'h0003, 4'd2, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      pulse_start;
      `CHECK(ready === 1'b0, "K9: slot full")
      goto_tick(c0, 3 * 2);            // the tick that ends frame A (slot is full here)
      put_cmd(16'h0007, 4'd2, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      start = 1'b1; cyc1; start = 1'b0; scramble_cmd;     // promotion cycle, ready still 0
      wait_idle; waitc(5);
      `CHECK(count_done(c0, cyc - 2) == 2, "K9: only the two accepted commands ran")
    end

    // ============================================================ K10
    $display("K10: 23-cell literal frame (16 data + start + parity + 2 stop + 3 stuff)");
    for (ri = 1; ri <= 2; ri = ri + 1) begin
      cfg_basic(ri, 2);
      stuff_n = 5;
      do_soft_rst;
      put_cmd(16'hFFFF, 4'd15, 1'b1, 1'b1, 2'd2, 2'd2, 1'b0, 1'b0);
      c0 = cyc;
      pulse_start;
      wait_idle; waitc(5);
      T0t = first_tick_after(c0);
      //            S  11111 0 11111 0 11111 0 1  P  S S
      lit_exp = 23'b0_11111_0_11111_0_11111_0_1_1_11;
      for (i = 0; i < 23; i = i + 1)
        `CHECK(lvb(T0t + i * 2 * ri + 1, 0) === lit_exp[22 - i], "K10: cell value")
      y = -1;
      for (g = c0; g < cyc - 2; g = g + 1) if (e_done(g)) y = g;
      `CHECK(y == T0t + 23 * 2 * ri + 1, "K10: done after exactly 23 cells")
      stuff_n = 0;
    end

    // ============================================================ K13
    $display("K13: timing-position boundaries");
    // CELL = 32, all positions 31
    for (ri = 1; ri <= 2; ri = ri + 1) begin
      set_tick(ri);
      cell_len_m1 = 31; dout_t = 31; samp_t = 31; cka_t = 31; cki_t = 0;
      ck_en = 1; ck_base = 0; stretch_en = 0; nrzi_en = 0; diff_en = 0; stuff_n = 0; arb_en = 0;
      do_soft_rst;
      do_set(4'b0100, 4'b0000, 4'b0100);
      put_cmd(16'h0002, 4'd1, 1'b1, 1'b0, 2'd0, 2'd0, 1'b1, 1'b0);   // bits 0,1 ; crc_en
      c0 = cyc;
      pulse_start;
      wait_idle; waitc(5);
      T0t = first_tick_after(c0);
      // CLK high only in phase 31 of each cell; DAT changes at phase 31
      for (i = 0; i < 64; i = i + 1) begin
        y = T0t + i * ri + 1;
        `CHECK(lvb(y, 2) === ((i % 32) == 31), "K13: CLK active only at phase 31")
        `CHECK(lvb(y, 0) === ((i < 31) ? 1'b1 : (i < 63) ? 1'b0 : 1'b1), "K13: DAT value per phase (idle 1, cell0=0 from ph31, cell1=1 from ph63)")
      end
      y = -1;
      for (g = c0; g < cyc - 2; g = g + 1) if (e_done(g)) y = g;
      `CHECK(y == T0t + 64 * ri + 1, "K13: done after 64 ticks")
      n1 = 0; n2 = 0;
      for (g = c0; g < cyc - 2; g = g + 1) begin
        if (e_samp(g)) n1 = n1 + 1;
        if (e_crcv(g)) n2 = n2 + 1;
      end
      `CHECK(n1 == 2 && n2 == 2, "K13: 2 strobes and 2 crc_valid pulses")
      `CHECK(lvb(cyc - 3, 2) === 1'b0, "K13: CLK back at ck_base after the frame")
    end
    // CELL = 1: every tick is a cell; CLK constantly active during the frame
    for (ri = 1; ri <= 2; ri = ri + 1) begin
      set_tick(ri);
      cell_len_m1 = 0; dout_t = 0; samp_t = 0; cka_t = 0; cki_t = 0;
      ck_en = 1; ck_base = 0; nrzi_en = 0; diff_en = 0; stuff_n = 0;
      do_soft_rst;
      do_set(4'b0100, 4'b0000, 4'b0100);
      put_cmd(16'h0005, 4'd3, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      c0 = cyc;
      pulse_start;
      wait_idle; waitc(5);
      T0t = first_tick_after(c0);
      for (i = 0; i < 4; i = i + 1) begin
        y = T0t + i * ri + 1;
        `CHECK(lvb(y, 2) === 1'b1, "K13: CELL=1 CLK active")
        `CHECK(lvb(y, 0) === ((16'h0005 >> i) & 1), "K13: CELL=1 data bit")
        `CHECK(e_samp(y), "K13: CELL=1 strobe every tick")
      end
      `CHECK(lvb(T0t + 4 * ri + 1, 2) === 1'b0, "K13: CELL=1 CLK back to base after 4 cells")
    end
    ck_en = 1'b0;

    // ============================================================ K16
    $display("K16: crc_word captured exactly at accept / promotion");
    for (ri = 1; ri <= 3; ri = ri + 1) begin
      cfg_basic(ri, 3);
      do_soft_rst;
      crc_from_unit = 1'b0;
      crc_cnt_en = 1'b1;
      // idle start
      waitc(urand(5));
      put_cmd(16'h0000, 4'd15, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b1);
      c0 = cyc;
      pulse_start;
      wait_idle; waitc(5);
      collect(c0, cyc - 2);
      `CHECK(got_n == 16, "K16: 16 data cells")
      w16 = cw_log[c0 & 32767];
      `CHECK(got_word(0, 16) == w16, "K16: use_crc from idle takes crc_word of the accept cycle")
      // promotion
      put_cmd(16'h000A, 4'd3, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      c0 = cyc;
      pulse_start;
      put_cmd(16'h0000, 4'd15, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b1);
      pulse_start;
      wait_idle; waitc(5);
      collect(c0, cyc - 2);
      `CHECK(got_n == 20, "K16: 4 + 16 data cells")
      T0t = first_tick_after(c0);
      w16 = cw_log[(T0t + 4 * 3 * ri) & 32767];
      `CHECK(got_word(4, 16) == w16, "K16: queued use_crc takes crc_word of the promotion cycle")
      if (got_word(4, 16) != w16) $display("  K16 got=%h exp=%h", got_word(4, 16), w16);
      crc_cnt_en = 1'b0;
    end

    // ============================================================ K17
    $display("K17: abort must leave the lines in a legal state (CLK glitch / AUX / engine-owned lines)");
    // (a) abort in the CLK-idle part of a cell: no spurious CLK edge, CLK returns to ck_base
    for (ri = 1; ri <= 3; ri = ri + 1) begin
      for (ci = 0; ci < 2; ci = ci + 1) begin       // ci = ck_base
        set_tick(ri);
        cell_len_m1 = 15; dout_t = 0; samp_t = 8; stretch_en = 0; diff_en = 0; nrzi_en = 0;
        arb_en = 0; stuff_n = 0; ck_en = 1; ck_base = ci;
        if (ci == 0) begin cka_t = 8; cki_t = 0; end else begin cka_t = 0; cki_t = 8; end
        do_soft_rst;
        put_cmd(16'h00A5, 4'd7, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
        c0 = cyc;
        pulse_start;
        goto_tick(c0, 3);
        abort = 1'b1; cyc1; abort = 1'b0;
        `CHECK(line_lvl[2] === ci[0], "K17a: after abort CLK is at ck_base (no spurious clock edge)")
        waitc(40);
        `CHECK(line_lvl[2] === ci[0] && idle === 1'b1, "K17a: CLK stays at ck_base after abort")
      end
    end
    // (b) differential pair stays complementary after abort
    for (ri = 1; ri <= 2; ri = ri + 1) begin
      cfg_basic(ri, 8);
      diff_en = 1;
      do_soft_rst;
      put_cmd(16'h0000, 4'd7, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      c0 = cyc;
      pulse_start;
      goto_tick(c0, 3);
      `CHECK(line_lvl[0] === 1'b0 && line_lvl[1] === 1'b1, "K17b setup: DAT=0 AUX=1 while sending zeros")
      abort = 1'b1; cyc1; abort = 1'b0;
      `CHECK(line_lvl[0] === ~line_lvl[1], "K17b: DAT/AUX still complementary after abort with diff_en")
      diff_en = 0;
    end
    // (c) lines the framer does not own (AUX without diff_en, CLK without ck_en) are untouched
    for (ri = 1; ri <= 2; ri = ri + 1) begin
      cfg_basic(ri, 8);
      do_soft_rst;
      do_set(4'b0110, 4'b0000, 4'b0110);          // AUX = CLK = 0 (engine-owned)
      put_cmd(16'h0000, 4'd7, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      c0 = cyc;
      pulse_start;
      goto_tick(c0, 3);
      abort = 1'b1; cyc1; abort = 1'b0;
      `CHECK(line_lvl[1] === 1'b0 && line_lvl[2] === 1'b0, "K17c: abort does not touch AUX (diff_en=0) or CLK (ck_en=0)")
      `CHECK(line_lvl[0] === 1'b1, "K17c: DAT released by abort")
    end

    // ============================================================ K18
    $display("K18: arbitration compares the level actually driven on DAT (NRZI)");
    for (ri = 1; ri <= 3; ri = ri + 1) begin
      cfg_basic(ri, 8);
      samp_t = 4; arb_en = 1; nrzi_en = 1;
      do_soft_rst;
      // (a) bits 0,1,1: line goes 1 -> 0 and stays 0; dat_in follows the line -> no loss
      dat_pull = 1'b0;
      put_cmd(16'h0006, 4'd2, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      c0 = cyc;
      pulse_start;
      wait_idle; waitc(5);
      c1 = cyc - 2;
      y = 0;
      for (g = c0; g <= c1; g = g + 1) if (e_arb(g)) y = y + 1;
      `CHECK(y == 0, "K18a: NRZI logical 1 on a low line is not an arbitration loss")
      `CHECK(count_done(c0, c1) == 1, "K18a: frame completes")
      // (b) bits 0,0: line 1 -> 0 -> 1; DAT is pulled low externally -> loss in cell 1
      do_soft_rst;
      dat_pull = 1'b1;
      put_cmd(16'h0000, 4'd1, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      c0 = cyc;
      pulse_start;
      waitc(8 * 4 * ri + 20);
      c1 = cyc - 2;
      y = 0;
      for (g = c0; g <= c1; g = g + 1) if (e_arb(g)) y = y + 1;
      `CHECK(y == 1, "K18b: driving a 1 level (NRZI toggle) against a low line loses arbitration")
      `CHECK(count_done(c0, c1) == 0 && idle === 1'b1, "K18b: frame dropped")
      dat_pull = 1'b0; arb_en = 0; nrzi_en = 0;
    end

    // ============================================================ K19
    $display("K19: abort before the first tick of an accepted frame changes no line");
    for (ri = 2; ri <= 4; ri = ri + 1) begin
      cfg_basic(ri, 8);
      do_soft_rst;
      do_set(4'b0111, 4'b0000, 4'b0111);          // DAT = AUX = CLK = 0, oe on
      put_cmd(16'h00FF, 4'd7, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0, 1'b0);
      pulse_start;                                 // now in the cycle after accept: no tick processed yet
      `CHECK(idle === 1'b0 && ready === 1'b1, "K19: frame accepted, active")
      abort = 1'b1; cyc1; abort = 1'b0;
      `CHECK(idle === 1'b1 && line_lvl[2:0] === 3'b000 && line_oe[2:0] === 3'b111,
             "K19: abort before the first tick: idle, lines untouched")
      waitc(20);
      `CHECK(line_lvl[2:0] === 3'b000, "K19: nothing starts afterwards")
    end

    mon_en = 1'b0;
    `TB_SUMMARY
    $finish;
  end

  initial begin
    #300_000_000;
    $display("FAIL: watchdog timeout");
    $finish;
  end
endmodule
