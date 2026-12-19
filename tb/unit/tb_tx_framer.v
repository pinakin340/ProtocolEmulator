`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_tx_framer : unit testbench for tx_framer (with crc_unit in the loop)
//
// Method: every cycle the DUT outputs / tick / idle / ready are logged (cycle index
// 'cyc').  A tb-side reference model builds the expected cell list of the queued
// frames (own implementation of framing, parity, stuffing, NRZI) and the expected
// per-tick waveform; check_wave() compares it with the log cycle by cycle.
// Ticks come from a tb tick generator (one tick every tick_r clk cycles).
// Timing reference: tick seen in cycle N -> effect visible in cycle N+1.
// Directed tests cover UART formats with literal bit patterns, edge-to-edge timing,
// SPI clock windows, queued frames, NRZI + stuffing, diff, use_crc snapshot with a
// real crc_unit, clock stretching, arbitration loss, abort, SET priority.
// -----------------------------------------------------------------------------
module tb_tx_framer;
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
  reg         no_arb = 1'b0, no_arb_cmd = 1'b0;   // no_arb_cmd: value presented with the next send_frame
  reg         start = 1'b0;
  reg  [BUS_W-1:0] data = {BUS_W{1'b0}};
  reg  [3:0]  nbits_m1 = 4'd7;
  reg         lsb_first = 1'b1, start_bit_en = 1'b1;
  reg  [1:0]  parity = 2'd0, stop_bits = 2'd1;
  reg         crc_en = 1'b0, use_crc = 1'b0;
  reg  [15:0] crc_word_r = 16'h0000;
  reg         crc_from_unit = 1'b0;
  wire [15:0] crc_out_w, crc_w;
  wire        crc_ok_w;
  wire [15:0] crc_word = crc_from_unit ? crc_out_w : crc_word_r;
  wire        ready, idle, done, samp_strobe, arb_lost, crc_valid, crc_bit;
  reg         set_we = 1'b0;
  reg  [3:0]  set_mask = 4'd0, set_lvl = 4'd0, set_oe = 4'd0;
  wire [3:0]  line_lvl, line_oe;

  // pad-side models: DAT loopback with optional "slave" pulling low, CLK loopback with
  // optional stretch (hold) window
  reg         dat_pull = 1'b0;
  wire        dat_in = line_lvl[0] & ~dat_pull;
  reg         h_arm = 1'b0;
  reg  [1:0]  h_state = 2'd0;
  integer     h_cnt = 0, h_len = 0, h_c0 = 0;
  wire        h_mask = h_arm && (h_state == 2'd0 || h_state == 2'd1);
  wire        clk_in = line_lvl[2] & ~h_mask;

  tx_framer #(.BUS_W(BUS_W)) dut (
    .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst), .tick(tick), .abort(abort),
    .cell_len_m1(cell_len_m1), .dout_t(dout_t), .samp_t(samp_t), .cka_t(cka_t), .cki_t(cki_t),
    .ck_base(ck_base), .ck_en(ck_en), .stretch_en(stretch_en), .diff_en(diff_en),
    .nrzi_en(nrzi_en), .arb_en(arb_en), .no_arb(no_arb), .stuff_n(stuff_n), .coding_reset(coding_reset),
    .start(start), .data(data), .nbits_m1(nbits_m1), .lsb_first(lsb_first),
    .start_bit_en(start_bit_en), .parity(parity), .stop_bits(stop_bits),
    .crc_en(crc_en), .use_crc(use_crc), .crc_word(crc_word),
    .ready(ready), .idle(idle), .done(done), .samp_strobe(samp_strobe),
    .arb_lost(arb_lost), .crc_valid(crc_valid), .crc_bit(crc_bit),
    .set_we(set_we), .set_mask(set_mask), .set_lvl(set_lvl), .set_oe(set_oe),
    .dat_in(dat_in), .clk_in(clk_in), .line_lvl(line_lvl), .line_oe(line_oe)
  );

  // crc unit in the loop (CRC-16/USB profile)
  reg crc_init = 1'b0;
  crc_unit #(.BUS_W(BUS_W)) u_crc (
    .clk(clk), .rst_n(rst_n), .soft_rst(1'b0), .init(crc_init),
    .width_m1(4'd15), .reflect(1'b1),
    .poly(16'h8005), .init_val(16'hFFFF), .xorout(16'hFFFF), .residue(16'hB001),
    .bit_valid(crc_valid), .bit_in(crc_bit),
    .crc(crc_w), .crc_out(crc_out_w), .crc_ok(crc_ok_w)
  );

  always #5 clk = ~clk;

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
  reg [3:0] lvl_log [0:32767];
  reg [3:0] oe_log  [0:32767];
  reg [7:0] ev_log  [0:32767];   // {idle,ready,crc_bit,crc_valid,arb,samp,done,tick}
  always @(posedge clk) begin
    lvl_log[cyc & 32767] = line_lvl;
    oe_log[cyc & 32767]  = line_oe;
    ev_log[cyc & 32767]  = {idle, ready, crc_bit, crc_valid, arb_lost, samp_strobe, done, tick};
    cyc <= cyc + 1;
  end
  function [3:0] lv;  input integer c; begin lv = lvl_log[c & 32767]; end endfunction
  function [3:0] ov;  input integer c; begin ov = oe_log[c & 32767]; end endfunction
  function lvb;  input integer c; input integer i; reg [3:0] t; begin t = lvl_log[c & 32767]; lvb = t[i]; end endfunction
  function ovb;  input integer c; input integer i; reg [3:0] t; begin t = oe_log[c & 32767]; ovb = t[i]; end endfunction
  function [7:0] ev;  input integer c; begin ev = ev_log[c & 32767]; end endfunction
  // event bit accessors
  function e_tick; input integer c; begin e_tick = ev(c) >> 0; end endfunction
  function e_done; input integer c; begin e_done = ev(c) >> 1; end endfunction
  function e_samp; input integer c; begin e_samp = ev(c) >> 2; end endfunction
  function e_arb;  input integer c; begin e_arb  = ev(c) >> 3; end endfunction
  function e_crcv; input integer c; begin e_crcv = ev(c) >> 4; end endfunction
  function e_crcb; input integer c; begin e_crcb = ev(c) >> 5; end endfunction
  function e_rdy;  input integer c; begin e_rdy  = ev(c) >> 6; end endfunction
  function e_idle; input integer c; begin e_idle = ev(c) >> 7; end endfunction

  // stretch hold state machine: masks clk_in from the cycle CLK first rises
  always @(posedge clk) begin
    if (h_arm) begin
      case (h_state)
        2'd0: if (line_lvl[2]) begin
                h_c0 = cyc;
                if (h_len > 1) begin h_state <= 2'd1; h_cnt <= h_len - 1; end
                else h_state <= 2'd2;
              end
        2'd1: if (h_cnt == 1) h_state <= 2'd2; else h_cnt <= h_cnt - 1;
        default: ;
      endcase
    end
  end

  // ------------------------------------------------------------------ random
  integer seed = 32'h00C0_FFEE;
  function integer urand;
    input integer n;
    begin
      urand = ($random(seed) & 32'h7fffffff) % n;
    end
  endfunction

  // ------------------------------------------------------------------ reference model
  reg         c_bit [0:255];
  reg         c_isd [0:255];
  reg         c_crc [0:255];
  reg         c_lvl [0:255];
  reg         c_aux [0:255];
  integer     ncell = 0, nfr = 0;
  integer     fr_end [0:15];
  reg         m_dat = 1'b1, m_aux = 1'b1, pre_dat = 1'b1, pre_aux = 1'b1;
  integer     m_run = 0;

  task m_init;
    begin
      ncell = 0; nfr = 0;
      pre_dat = m_dat; pre_aux = m_aux;
    end
  endtask

  task m_push;
    input b, isd, crcen;
    begin
      c_bit[ncell] = b; c_isd[ncell] = isd; c_crc[ncell] = crcen;
      if (nrzi_en) m_dat = b ? m_dat : ~m_dat; else m_dat = b;
      if (diff_en) m_aux = ~m_dat;
      c_lvl[ncell] = m_dat; c_aux[ncell] = m_aux;
      ncell = ncell + 1;
    end
  endtask

  task m_frame;
    input [15:0] d; input [3:0] nbm1; input lsb, sbe; input [1:0] par, stp; input crcen;
    integer i, n;
    reg b, px;
    begin
      n = nbm1 + 1;
      if (sbe) m_push(1'b0, 1'b0, 1'b0);
      for (i = 0; i < n; i = i + 1) begin
        b = lsb ? d[i] : d[n - 1 - i];
        m_push(b, 1'b1, crcen);
        if (b) m_run = m_run + 1; else m_run = 0;
        if (stuff_n != 0 && m_run == stuff_n) begin
          m_push(1'b0, 1'b0, 1'b0);
          m_run = 0;
        end
      end
      if (par != 0) begin
        px = ^(d & ((1 << n) - 1));
        b = (par == 1) ? px : ~px;
        m_push(b, 1'b0, 1'b0);
      end
      for (i = 0; i < stp; i = i + 1) m_push(1'b1, 1'b0, 1'b0);
      fr_end[nfr] = ncell;
      nfr = nfr + 1;
    end
  endtask

  // ------------------------------------------------------------------ helpers
  task bail;
    begin
      if (errors > 40) begin
        `TB_SUMMARY
        $finish;
      end
    end
  endtask

  task tick_to;   // wait n clk cycles, finishing 1ns after an edge
    input integer n;
    integer q;
    begin
      for (q = 0; q < n; q = q + 1) begin @(posedge clk); #1; end
    end
  endtask

  task do_soft_rst;
    begin
      soft_rst = 1'b1; @(posedge clk); #1; soft_rst = 1'b0;
      @(posedge clk); #1;
      m_dat = 1'b1; m_aux = 1'b1; m_run = 0;
    end
  endtask

  task do_set;
    input [3:0] m, l, o;
    begin
      set_we = 1'b1; set_mask = m; set_lvl = l; set_oe = o;
      @(posedge clk); #1;
      set_we = 1'b0; set_mask = 4'd0;
    end
  endtask

  task set_tick;   // change tick period; resync generator
    input integer r;
    begin
      tick_r = r; tcnt = 0;
      @(posedge clk); #1;
    end
  endtask

  // frame descriptors for run_case
  reg  [15:0] fr_data  [0:7];
  reg  [3:0]  fr_nb    [0:7];
  reg         fr_lsb   [0:7];
  reg         fr_sbe   [0:7];
  reg  [1:0]  fr_par   [0:7];
  reg  [1:0]  fr_stp   [0:7];
  reg         fr_crc   [0:7];
  reg         fr_ucrc  [0:7];
  integer     n_send = 0;
  integer     s_first = 0;     // cycle in which the first start was presented
  integer     case_no = 0;

  task set_frame;
    input integer i; input [15:0] d; input [3:0] nbm1; input lsb, sbe; input [1:0] par, stp; input crcen;
    begin
      fr_data[i] = d; fr_nb[i] = nbm1; fr_lsb[i] = lsb; fr_sbe[i] = sbe;
      fr_par[i] = par; fr_stp[i] = stp; fr_crc[i] = crcen; fr_ucrc[i] = 1'b0;
    end
  endtask

  task send_frame;
    input integer i;
    input integer first;
    integer g;
    begin
      g = 0;
      while (!ready && g < 200000) begin @(posedge clk); #1; g = g + 1; end
      data = fr_data[i]; nbits_m1 = fr_nb[i]; lsb_first = fr_lsb[i]; start_bit_en = fr_sbe[i];
      parity = fr_par[i]; stop_bits = fr_stp[i]; crc_en = fr_crc[i]; use_crc = fr_ucrc[i];
      no_arb = no_arb_cmd;
      start = 1'b1;
      if (first) s_first = cyc;
      @(posedge clk); #1;
      start = 1'b0;
      // scramble the command inputs: the DUT must have captured them at accept
      data = $random(seed); nbits_m1 = $random(seed); lsb_first = $random(seed);
      start_bit_en = $random(seed); parity = $random(seed); stop_bits = $random(seed);
      crc_en = $random(seed); use_crc = 1'b0; no_arb = ~no_arb_cmd;
    end
  endtask

  task wait_idle;
    integer g;
    begin
      g = 0;
      while (!idle && g < 200000) begin @(posedge clk); #1; g = g + 1; end
      `CHECK(g < 200000, "timeout waiting for idle")
    end
  endtask

  integer cnt_i;
  // compare logged waveform with the model.  T0 = cycle of first processed tick.
  task check_wave;
    input integer T0;
    input integer R;
    input integer exp_samp_cnt;     // -1 = do not check
    integer clen, m, N, j, k, o, c, f, nsamp, ndone, ncrcv;
    reg ed, ea, ek, es, ecv, ecb, edn, ckact;
    reg [3:0] lvx;
    begin
      clen = cell_len_m1 + 1;
      N = ncell * clen;
      nsamp = 0; ndone = 0; ncrcv = 0;
      // before the first tick: frame active, not idle
      for (c = s_first + 1; c <= T0; c = c + 1)
        `CHECK(e_idle(c) == 1'b0, "idle must be low between accept and first tick")
      for (m = 0; m <= N; m = m + 1) begin
        j = m / clen; k = m % clen;
        if (j < ncell) begin
          if (k >= dout_t) begin ed = c_lvl[j]; ea = c_aux[j]; end
          else begin
            ed = (j == 0) ? pre_dat : c_lvl[j-1];
            ea = (j == 0) ? pre_aux : c_aux[j-1];
          end
          ckact = (k >= cka_t) && (cki_t == 0 || k < cki_t);
          ek  = ckact ? ~ck_base : ck_base;
          es  = c_isd[j] && (k == samp_t);
          ecv = c_isd[j] && c_crc[j] && (k == dout_t);
          ecb = c_bit[j];
        end else begin
          ed = c_lvl[ncell-1]; ea = c_aux[ncell-1]; ek = ck_base;
          es = 1'b0; ecv = 1'b0; ecb = 1'b0;
        end
        edn = 1'b0;
        if (k == 0) for (f = 0; f < nfr; f = f + 1) if (fr_end[f] == j) edn = 1'b1;
        for (o = 1; o <= R; o = o + 1) begin
          c = T0 + m * R + o;
          lvx = lv(c);
          if (lvx[0] !== ed) begin
            $display("  [case %0d] DAT mismatch m=%0d (cell %0d ph %0d) o=%0d cyc=%0d exp=%b got=%b", case_no, m, j, k, o, c, ed, lvx[0]);
            errors = errors + 1;
          end
          if (lvx[1] !== ea) begin
            $display("  [case %0d] AUX mismatch m=%0d (cell %0d ph %0d) o=%0d cyc=%0d exp=%b got=%b", case_no, m, j, k, o, c, ea, lvx[1]);
            errors = errors + 1;
          end
          if (ck_en && lvx[2] !== ek) begin
            $display("  [case %0d] CLK mismatch m=%0d (cell %0d ph %0d) o=%0d cyc=%0d exp=%b got=%b", case_no, m, j, k, o, c, ek, lvx[2]);
            errors = errors + 1;
          end
          if (o == 1) begin
            if (e_samp(c) !== es) begin
              $display("  [case %0d] samp_strobe mismatch m=%0d cyc=%0d exp=%b got=%b", case_no, m, c, es, e_samp(c));
              errors = errors + 1;
            end
            if (e_done(c) !== edn) begin
              $display("  [case %0d] done mismatch m=%0d cyc=%0d exp=%b got=%b", case_no, m, c, edn, e_done(c));
              errors = errors + 1;
            end
            if (e_crcv(c) !== ecv) begin
              $display("  [case %0d] crc_valid mismatch m=%0d cyc=%0d exp=%b got=%b", case_no, m, c, ecv, e_crcv(c));
              errors = errors + 1;
            end
            if (ecv && e_crcb(c) !== ecb) begin
              $display("  [case %0d] crc_bit mismatch m=%0d cyc=%0d exp=%b got=%b", case_no, m, c, ecb, e_crcb(c));
              errors = errors + 1;
            end
            if (e_samp(c)) nsamp = nsamp + 1;
            if (e_done(c)) ndone = ndone + 1;
            if (e_crcv(c)) ncrcv = ncrcv + 1;
          end else begin
            if (e_samp(c) || e_done(c) || e_crcv(c)) begin
              $display("  [case %0d] pulse wider than one cycle m=%0d o=%0d cyc=%0d", case_no, m, o, c);
              errors = errors + 1;
            end
          end
          if (e_arb(c)) begin
            $display("  [case %0d] unexpected arb_lost cyc=%0d", case_no, c);
            errors = errors + 1;
          end
          if (m < N) begin
            if (e_idle(c) !== 1'b0) begin
              $display("  [case %0d] idle high during frame m=%0d cyc=%0d", case_no, m, c);
              errors = errors + 1;
            end
          end else begin
            if (e_idle(c) !== 1'b1 || e_rdy(c) !== 1'b1) begin
              $display("  [case %0d] idle/ready not high after frame cyc=%0d", case_no, c);
              errors = errors + 1;
            end
          end
        end
        if (errors > 40) begin `TB_SUMMARY $finish; end
      end
      `CHECK(ndone == nfr, "number of done pulses equals number of frames")
      if (exp_samp_cnt >= 0) `CHECK(nsamp == exp_samp_cnt, "samp_strobe count")
    end
  endtask

  integer last_T0 = 0, last_R = 1, err_b = 0;
  reg verbose = 1'b0;
  initial verbose = $test$plusargs("verbose");

  // full case: soft reset (optional), build model from fr_* arrays, send, check
  task run_case;
    input integer nf;
    input integer do_rst;
    input integer exp_samp_cnt;
    integer i, T0, extra;
    begin
      case_no = case_no + 1;
      if (do_rst) begin
        do_soft_rst;
        if (ck_en) do_set(4'b0100, {1'b0, ck_base, 2'b00}, 4'b0100);
      end
      m_dat = line_lvl[0]; m_aux = line_lvl[1];
      m_init;
      for (i = 0; i < nf; i = i + 1)
        m_frame(fr_data[i], fr_nb[i], fr_lsb[i], fr_sbe[i], fr_par[i], fr_stp[i], fr_crc[i]);
      // random alignment against the tick phase
      tick_to(urand(2 * tick_r + 1));
      for (i = 0; i < nf; i = i + 1) send_frame(i, (i == 0));
      wait_idle;
      tick_to(tick_r + 3);
      T0 = s_first + 1;
      while (!e_tick(T0)) T0 = T0 + 1;
      last_T0 = T0; last_R = tick_r;
      err_b = errors;
      if (verbose) $display("  case %0d cfg: R=%0d CELL=%0d dout=%0d samp=%0d cka=%0d cki=%0d ck_en=%0d base=%0d diff=%0d nrzi=%0d stuff=%0d nf=%0d rst=%0d f0=%h nb=%0d lsb=%0d sbe=%0d par=%0d stp=%0d f1=%h nb=%0d lsb=%0d sbe=%0d par=%0d stp=%0d", case_no, tick_r, cell_len_m1+1, dout_t, samp_t, cka_t, cki_t, ck_en, ck_base, diff_en, nrzi_en, stuff_n, nf, do_rst, fr_data[0], fr_nb[0], fr_lsb[0], fr_sbe[0], fr_par[0], fr_stp[0], fr_data[1], fr_nb[1], fr_lsb[1], fr_sbe[1], fr_par[1], fr_stp[1]);
      check_wave(T0, tick_r, exp_samp_cnt);
      if (errors != err_b) $display("  case %0d cfg: R=%0d CELL=%0d dout=%0d samp=%0d cka=%0d cki=%0d ck_en=%0d base=%0d diff=%0d nrzi=%0d stuff=%0d nf=%0d rst=%0d f0=%h nb=%0d lsb=%0d sbe=%0d par=%0d stp=%0d", case_no, tick_r, cell_len_m1+1, dout_t, samp_t, cka_t, cki_t, ck_en, ck_base, diff_en, nrzi_en, stuff_n, nf, do_rst, fr_data[0], fr_nb[0], fr_lsb[0], fr_sbe[0], fr_par[0], fr_stp[0]);
      `CHECK(line_oe == (ck_en ? 4'b0100 : 4'b0000) || !do_rst, "line_oe untouched by framer")
      bail;
    end
  endtask

  // helper: literal bit-pattern check of the model cell list (time order, index 0 first)
  task lit_check;
    input integer n; input [31:0] pat;   // pat[n-1] is the first cell
    integer j;
    reg [31:0] got;
    begin
      `CHECK(ncell == n, "cell count of frame")
      got = 32'd0;
      for (j = 0; j < ncell; j = j + 1) got = {got[30:0], c_bit[j]};
      `CHECK(got == pat, "literal cell pattern")
      if (got != pat) $display("  literal got=%b exp=%b", got, pat);
    end
  endtask

  task cfg_uart;
    input integer r; input integer cl;
    begin
      set_tick(r);
      cell_len_m1 = cl - 1; dout_t = 0; samp_t = cl / 2; cka_t = 0; cki_t = 0;
      ck_en = 0; ck_base = 0; stretch_en = 0; diff_en = 0; nrzi_en = 0; arb_en = 0; stuff_n = 0;
    end
  endtask

  // ------------------------------------------------------------------ variables for tests
  integer ci, ri, fi, g, x, y, T0t, ne, d0, d1, expv;
  integer rr_list [0:7];
  integer cc_list [0:7];
  reg [15:0] tmpw;
  reg [15:0] crc_exp;
  integer sw_i, sw_b;
  integer edge_c [0:31];
  integer n_edge;
  integer cs_cnt, n_rise;
  integer c_a, c_b, fall_c, rise2_c, t1, ck_hi;
  integer nom_fall;

  function [15:0] sw_crc16usb_byte;   // update crc (reflected, poly A001) with one byte
    input [15:0] crc_in; input [7:0] b;
    integer q;
    reg [15:0] cr;
    begin
      cr = crc_in ^ {8'h00, b};
      for (q = 0; q < 8; q = q + 1) cr = cr[0] ? ((cr >> 1) ^ 16'hA001) : (cr >> 1);
      sw_crc16usb_byte = cr;
    end
  endfunction

  initial begin
    $display("tb_tx_framer seed=%0d", seed);
    if ($value$plusargs("seed=%d", seed)) $display("tb_tx_framer seed override=%0d", seed);
    rr_list[0] = 1; cc_list[0] = 1;
    rr_list[1] = 1; cc_list[1] = 16;
    rr_list[2] = 3; cc_list[2] = 16;
    rr_list[3] = 2; cc_list[3] = 1;
    rr_list[4] = 5; cc_list[4] = 4;
    rr_list[5] = 11; cc_list[5] = 6;
    rr_list[6] = 1; cc_list[6] = 2;
    rr_list[7] = 7; cc_list[7] = 3;

    rst_n = 1'b0;
    repeat (4) @(posedge clk);
    #1 rst_n = 1'b1;
    tick_to(3);

    // ============================================================ T1: reset state
    $display("T1: reset / idle state");
    `CHECK(line_lvl == 4'h7, "line_lvl reset value 7")
    `CHECK(line_oe == 4'h0, "line_oe reset value 0")
    `CHECK(ready === 1'b1 && idle === 1'b1, "ready and idle after reset")
    `CHECK(done === 1'b0 && samp_strobe === 1'b0 && arb_lost === 1'b0 && crc_valid === 1'b0, "pulses low after reset")
    tick_to(50);
    `CHECK(line_lvl == 4'h7, "no activity while idle")

    // ============================================================ T2: UART formats, several R / cell
    $display("T2: UART 8N1/8E1/8O1/8N2/MSB, bit timing");
    for (ci = 0; ci < 8; ci = ci + 1) begin
      cfg_uart(rr_list[ci], cc_list[ci]);
      // 8N1 0xA5 LSB first
      set_frame(0, 16'h00A5, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
      run_case(1, 1, 8);
      lit_check(10, 10'b0101001011);
      // 8E1 0x07 : parity 1
      set_frame(0, 16'h0007, 4'd7, 1'b1, 1'b1, 2'd1, 2'd1, 1'b0);
      run_case(1, 1, 8);
      lit_check(11, 11'b01110000011);
      // 8O1 0x07 : parity 0
      set_frame(0, 16'h0007, 4'd7, 1'b1, 1'b1, 2'd2, 2'd1, 1'b0);
      run_case(1, 1, 8);
      lit_check(11, 11'b01110000001);
      // 8N2 0xA5
      set_frame(0, 16'h00A5, 4'd7, 1'b1, 1'b1, 2'd0, 2'd2, 1'b0);
      run_case(1, 1, 8);
      lit_check(11, 11'b01010010111);
      // MSB first 0x35 8N1
      set_frame(0, 16'h0035, 4'd7, 1'b0, 1'b1, 2'd0, 2'd1, 1'b0);
      run_case(1, 1, 8);
      lit_check(10, 10'b0001101011);
      // LSB first 0x35 8N1
      set_frame(0, 16'h0035, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
      run_case(1, 1, 8);
      lit_check(10, 10'b0101011001);
      // 5-bit, 16-bit, 1-bit words
      set_frame(0, 16'h0015, 4'd4, 1'b1, 1'b1, 2'd1, 2'd1, 1'b0);
      run_case(1, 1, 5);
      set_frame(0, 16'hC3A5, 4'd15, 1'b0, 1'b1, 2'd2, 2'd2, 1'b0);
      run_case(1, 1, 16);
      set_frame(0, 16'h0001, 4'd0, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
      run_case(1, 1, 1);
      // dout_t = 1 variant (where it fits)
      if (cc_list[ci] > 2) begin
        dout_t = 1;
        set_frame(0, 16'h00A5, 4'd7, 1'b1, 1'b1, 2'd1, 2'd1, 1'b0);
        run_case(1, 1, 8);
      end
    end

    // ============================================================ T3: explicit edge-to-edge timing
    $display("T3: edge-to-edge bit time measurement (0x55 pattern, every cell toggles)");
    for (ci = 0; ci < 8; ci = ci + 1) begin
      cfg_uart(rr_list[ci], cc_list[ci]);
      do_soft_rst;
      // 0x55 LSB first: S0 1 0 1 0 1 0 1 0 stop1 -> 10 cells, 10 edges (idle1->0 first)
      set_frame(0, 16'h0055, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
      tick_to(urand(3));
      send_frame(0, 1);
      wait_idle;
      tick_to(tick_r + 3);
      n_edge = 0;
      for (g = s_first; g < s_first + 10 * rr_list[ci] * cc_list[ci] + 4; g = g + 1)
        if (n_edge < 32 && lvb(g, 0) !== lvb(g + 1, 0)) begin edge_c[n_edge] = g + 1; n_edge = n_edge + 1; end
      if (n_edge != 10) begin $display("  edges n=%0d R=%0d C=%0d s=%0d", n_edge, rr_list[ci], cc_list[ci], s_first); for (g = 0; g < n_edge; g = g + 1) $display("   e %0d", edge_c[g]); end
      `CHECK(n_edge == 10, "10 DAT edges for 0x55 8N1")
      for (g = 1; g < n_edge; g = g + 1)
        `CHECK(edge_c[g] - edge_c[g-1] == rr_list[ci] * cc_list[ci], "bit time = R*CELL clock cycles")
      // first edge occurs on the first tick after accept
      `CHECK(edge_c[0] - s_first >= 2 && edge_c[0] - s_first <= rr_list[ci] + 1, "start bit begins at first tick after accept")
    end

    // ============================================================ T4: SPI clock windows
    $display("T4: SPI-style clock windows");
    for (ri = 0; ri < 3; ri = ri + 1) begin
      cfg_uart(1 + ri, 16);
      ck_en = 1; samp_t = 8; dout_t = 0;
      for (ci = 0; ci < 4; ci = ci + 1) begin
        ck_base = ci[1];
        cka_t = ci[0] ? 0 : 8;
        cki_t = ci[0] ? 8 : 0;
        set_frame(0, 16'h00A5, 4'd7, 1'b0, 1'b0, 2'd0, 2'd0, 1'b0);
        run_case(1, 1, 8);
        // count clock pulses = rising edges toward the active level inside the frame
        n_rise = 0;
        for (g = last_T0; g < last_T0 + 8 * 16 * last_R + 2; g = g + 1)
          if (lvb(g, 2) == ck_base && lvb(g + 1, 2) == ~ck_base) n_rise = n_rise + 1;
        `CHECK(n_rise == 8, "SPI: exactly 8 clock pulses for 8 bits")
        repeat (16) @(posedge clk);     // the sampled cycle must already be in the log (else it reads X)
        `CHECK(lvb(last_T0 + 8 * 16 * last_R + 5, 2) == ck_base, "SPI: CLK idles at ck_base after frame")
      end
      // odd windows and 12-bit word, CELL 32
      cfg_uart(1 + ri, 32);
      ck_en = 1; samp_t = 20; dout_t = 3; cka_t = 5; cki_t = 27; ck_base = 1;
      set_frame(0, 16'h0A5C, 4'd11, 1'b0, 1'b0, 2'd0, 2'd0, 1'b0);
      run_case(1, 1, 12);
    end

    // ============================================================ T5: back-to-back queued frames
    $display("T5: back-to-back queued frames, zero gap");
    for (ci = 0; ci < 8; ci = ci + 1) begin
      cfg_uart(rr_list[ci], cc_list[ci]);
      set_frame(0, 16'h00A5, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
      set_frame(1, 16'h0F0F, 4'd11, 1'b0, 1'b1, 2'd1, 2'd2, 1'b0);
      set_frame(2, 16'h0003, 4'd1, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0);   // no start, no stop: 2 cells
      set_frame(3, 16'h3C3C, 4'd15, 1'b1, 1'b1, 2'd2, 2'd1, 1'b0);
      run_case(4, 1, 8 + 12 + 2 + 16);
    end
    // same, SPI style with CLK window across frame boundaries
    cfg_uart(2, 8);
    ck_en = 1; ck_base = 0; cka_t = 4; cki_t = 0; samp_t = 4; dout_t = 0;
    set_frame(0, 16'h00A5, 4'd7, 1'b0, 1'b0, 2'd0, 2'd0, 1'b0);
    set_frame(1, 16'h005A, 4'd7, 1'b0, 1'b0, 2'd0, 2'd0, 1'b0);
    set_frame(2, 16'h00FF, 4'd7, 1'b0, 1'b0, 2'd0, 2'd0, 1'b0);
    run_case(3, 1, 24);

    // ready / idle semantics and "start ignored while slot full"
    $display("T5b: ready/idle semantics");
    cfg_uart(2, 8); samp_t = 4;
    do_soft_rst;
    case_no = case_no + 1;
    m_dat = 1; m_aux = 1; m_init;
    set_frame(0, 16'h00C3, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
    set_frame(1, 16'h003C, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
    m_frame(fr_data[0], fr_nb[0], fr_lsb[0], fr_sbe[0], fr_par[0], fr_stp[0], fr_crc[0]);
    m_frame(fr_data[1], fr_nb[1], fr_lsb[1], fr_sbe[1], fr_par[1], fr_stp[1], fr_crc[1]);
    send_frame(0, 1);
    `CHECK(idle === 1'b0 && ready === 1'b1, "active, slot free: idle=0 ready=1")
    send_frame(1, 0);
    `CHECK(idle === 1'b0 && ready === 1'b0, "slot full: ready=0")
    // garbage start while not ready must be ignored
    data = 16'hFFFF; nbits_m1 = 4'd15; start = 1'b1;
    @(posedge clk); #1; start = 1'b0;
    wait_idle;
    tick_to(tick_r + 3);
    T0t = s_first + 1;
    while (!e_tick(T0t)) T0t = T0t + 1;
    check_wave(T0t, tick_r, 16);

    // ============================================================ T6: NRZI + stuffing + diff
    $display("T6: NRZI, bit stuffing, differential");
    cfg_uart(2, 6);
    samp_t = 3; nrzi_en = 1; stuff_n = 6; diff_en = 1;
    set_frame(0, 16'hFFFF, 4'd15, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0);
    run_case(1, 1, 16);
    `CHECK(ncell == 18, "all-ones 16 bit, stuff 6: 2 stuff cells")
    n_edge = 0;
    for (g = last_T0; g < last_T0 + 18 * 6 * last_R + 4; g = g + 1)
      if (lvb(g, 0) !== lvb(g + 1, 0)) n_edge = n_edge + 1;
    `CHECK(n_edge == 2, "NRZI all-ones: only the 2 stuff cells toggle DAT")
    n_edge = 0;
    for (g = last_T0; g < last_T0 + 18 * 6 * last_R + 4; g = g + 1)
      if (lvb(g, 1) !== lvb(g + 1, 1)) n_edge = n_edge + 1;
    `CHECK(n_edge == 3, "diff: AUX 1->0 at first update then toggles with DAT")
    for (g = last_T0 + 2; g < last_T0 + 18 * 6 * last_R; g = g + 1)
      `CHECK(lvb(g, 0) == ~lvb(g, 1), "diff: AUX = ~DAT while frame runs")
    // run counter persistence across queued frames: 16 + 16 ones => 2 + 3 stuff cells
    set_frame(0, 16'hFFFF, 4'd15, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0);
    set_frame(1, 16'hFFFF, 4'd15, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0);
    run_case(2, 1, 32);
    `CHECK(ncell == 37, "run counter persists across frames (2+3 stuff cells)")
    // persistence across an idle gap, then coding_reset clears it
    set_frame(0, 16'h000F, 4'd3, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0);   // 4 ones, run=4
    run_case(1, 1, 4);
    `CHECK(ncell == 4, "4 ones with stuff 6: no stuff")
    run_case(1, 0, 4);                                            // run 4+4: stuff after 2nd bit
    `CHECK(ncell == 5, "run persists over idle gap: one stuff cell")
    // after that: bits 3,4 ones -> run=2.  coding_reset -> run 0
    coding_reset = 1'b1; @(posedge clk); #1; coding_reset = 1'b0; m_run = 0;
    run_case(1, 0, 4);
    `CHECK(ncell == 4, "coding_reset clears run counter")
    // soft_rst clears run (run_case with do_rst performs soft_rst)
    run_case(1, 0, 4);   // run=4 now
    run_case(1, 1, 4);   // soft reset first -> no stuff
    `CHECK(ncell == 4, "soft_rst clears run counter")
    // zeros reset the run; frame with zero in the middle
    stuff_n = 3;
    set_frame(0, 16'h00EF, 4'd7, 1'b1, 1'b1, 2'd1, 2'd1, 1'b0);   // bits 1111 0111 LSB first
    run_case(1, 1, 8);
    stuff_n = 1;   // stuff after every logical 1
    set_frame(0, 16'h00F5, 4'd7, 1'b0, 1'b1, 2'd2, 2'd1, 1'b0);
    run_case(1, 1, 8);
    stuff_n = 7;
    set_frame(0, 16'hFFFF, 4'd15, 1'b1, 1'b1, 2'd2, 2'd2, 1'b0);
    run_case(2, 1, 32);
    // NRZI without stuffing on UART-like frame (zeros toggle, ones hold)
    stuff_n = 0; diff_en = 0;
    set_frame(0, 16'h00A5, 4'd7, 1'b1, 1'b1, 2'd1, 2'd1, 1'b0);
    run_case(1, 1, 8);
    nrzi_en = 0; diff_en = 1;
    run_case(1, 1, 8);

    // ============================================================ T7: CRC snapshot with real crc_unit
    $display("T7: use_crc snapshot and crc stream");
    cfg_uart(3, 4);
    samp_t = 2; crc_from_unit = 1'b1;
    for (ci = 0; ci < 3; ci = ci + 1) begin
      if (ci == 1) begin set_tick(1); cell_len_m1 = 5; samp_t = 3; end
      if (ci == 2) begin set_tick(2); cell_len_m1 = 1; samp_t = 1; end
      do_soft_rst;
      @(negedge clk); crc_init = 1'b1; @(negedge clk); crc_init = 1'b0;
      case_no = case_no + 1;
      m_dat = 1; m_aux = 1; m_init;
      crc_exp = 16'hFFFF;
      crc_exp = sw_crc16usb_byte(crc_exp, 8'h31);
      crc_exp = sw_crc16usb_byte(crc_exp, 8'h32);
      crc_exp = ~crc_exp;
      set_frame(0, 16'h0031, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b1);
      set_frame(1, 16'h0032, 4'd7, 1'b1, 1'b0, 2'd0, 2'd0, 1'b1);
      set_frame(2, crc_exp, 4'd15, 1'b1, 1'b0, 2'd0, 2'd1, 1'b1);
      fr_ucrc[2] = 1'b1;
      for (fi = 0; fi < 3; fi = fi + 1)
        m_frame(fr_data[fi], fr_nb[fi], fr_lsb[fi], fr_sbe[fi], fr_par[fi], fr_stp[fi], fr_crc[fi]);
      tick_to(urand(5));
      send_frame(0, 1);
      send_frame(1, 0);
      // third waits for the slot: it is queued behind frame 1 once frame 0 has ended
      begin : f3
        g = 0;
        while (!ready && g < 100000) begin @(posedge clk); #1; g = g + 1; end
        data = 16'h0000; nbits_m1 = 4'd15; lsb_first = 1'b1; start_bit_en = 1'b0;
        parity = 2'd0; stop_bits = 2'd1; crc_en = 1'b1; use_crc = 1'b1;
        start = 1'b1;
        @(posedge clk); #1;
        start = 1'b0; use_crc = 1'b0;
      end
      wait_idle;
      tick_to(tick_r + 3);
      T0t = s_first + 1;
      while (!e_tick(T0t)) T0t = T0t + 1;
      check_wave(T0t, tick_r, 8 + 8 + 16);
      `CHECK(crc_ok_w === 1'b1, "crc_ok at residue after data + transmitted CRC")
      `CHECK(crc_w == 16'hB001, "crc register = residue B001")
      bail;
    end
    crc_from_unit = 1'b0;

    // crc_word snapshot: value taken when the frame becomes active, not when queued
    $display("T7b: crc_word sampled at promotion");
    cfg_uart(3, 8); samp_t = 4;
    do_soft_rst;
    case_no = case_no + 1;
    m_dat = 1; m_aux = 1; m_init;
    crc_word_r = 16'h1111;
    set_frame(0, 16'h0055, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
    set_frame(1, 16'hBEEF, 4'd15, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);   // expected data = 0x2222
    set_frame(1, 16'h2222, 4'd15, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
    m_frame(fr_data[0], fr_nb[0], fr_lsb[0], fr_sbe[0], fr_par[0], fr_stp[0], fr_crc[0]);
    m_frame(fr_data[1], fr_nb[1], fr_lsb[1], fr_sbe[1], fr_par[1], fr_stp[1], fr_crc[1]);
    send_frame(0, 1);
    fr_ucrc[1] = 1'b1;
    send_frame(1, 0);
    fr_ucrc[1] = 1'b0;
    tick_to(10 * tick_r);
    crc_word_r = 16'h2222;                  // still while frame 0 is running: must be used
    // wait until frame 1 has begun, then change the word: must not matter
    g = 0;
    while (e_done(cyc - 1) == 1'b0 && g < 100000) begin @(posedge clk); #1; g = g + 1; end
    tick_to(2);
    crc_word_r = 16'h3333;
    wait_idle;
    tick_to(tick_r + 3);
    T0t = s_first + 1;
    while (!e_tick(T0t)) T0t = T0t + 1;
    check_wave(T0t, tick_r, 24);
    // use_crc from idle: word taken at accept
    do_soft_rst;
    case_no = case_no + 1;
    crc_word_r = 16'h0F0F;
    m_dat = 1; m_aux = 1; m_init;
    set_frame(0, 16'h0F0F, 4'd15, 1'b1, 1'b1, 2'd1, 2'd1, 1'b0);
    m_frame(fr_data[0], fr_nb[0], fr_lsb[0], fr_sbe[0], fr_par[0], fr_stp[0], fr_crc[0]);
    fr_ucrc[0] = 1'b1;
    send_frame(0, 1);
    fr_ucrc[0] = 1'b0;
    crc_word_r = 16'hAAAA;
    wait_idle;
    tick_to(tick_r + 3);
    T0t = s_first + 1;
    while (!e_tick(T0t)) T0t = T0t + 1;
    check_wave(T0t, tick_r, 16);

    // ============================================================ T8: clock stretching
    $display("T8: clock stretching");
    for (ri = 0; ri < 4; ri = ri + 1) begin
      for (x = 0; x < 6; x = x + 1) begin
        // R: 1,2,3,5 ; hold: 1,2,5,13,40,0
        case (ri) 0: tick_r = 1; 1: tick_r = 2; 2: tick_r = 3; default: tick_r = 5; endcase
        case (x) 0: h_len = 1; 1: h_len = 2; 2: h_len = 5; 3: h_len = 13; 4: h_len = 40; default: h_len = 0; endcase
        tcnt = 0;
        h_arm = 1'b0; h_state = 2'd0;
        cell_len_m1 = 15; dout_t = 4; samp_t = 12; cka_t = 8; cki_t = 0;
        ck_en = 1; ck_base = 0; stretch_en = (x != 5) ? 1'b1 : 1'b1; arb_en = 0; nrzi_en = 0; diff_en = 0; stuff_n = 0;
        do_soft_rst;
        do_set(4'b0100, 4'b0000, 4'b0100);      // release CLK low like a master idle
        h_arm = (h_len != 0);
        set_frame(0, 16'h0002, 4'd1, 1'b0, 1'b0, 2'd0, 2'd0, 1'b0);
        tick_to(urand(tick_r + 1));
        send_frame(0, 1);
        wait_idle;
        tick_to(tick_r + 3);
        T0t = s_first + 1;
        while (!e_tick(T0t)) T0t = T0t + 1;
        // locate first rise / fall of CLK after start
        c_a = -1; fall_c = -1; rise2_c = -1;
        for (g = s_first + 1; g < s_first + 2000; g = g + 1) begin
          if (c_a < 0 && lvb(g, 2) == 1'b1 && lvb(g - 1, 2) == 1'b0) c_a = g;
          else if (c_a >= 0 && fall_c < 0 && lvb(g, 2) == 1'b0 && lvb(g - 1, 2) == 1'b1) fall_c = g;
          else if (fall_c >= 0 && rise2_c < 0 && lvb(g, 2) == 1'b1 && lvb(g - 1, 2) == 1'b0) rise2_c = g;
        end
        // nominal: rising visible at first tick with phase 8: T0 + 8*R + 1
        `CHECK(c_a == T0t + 8 * tick_r + 1, "stretch: first CLK rise at nominal time")
        if (h_len == 0) begin
          `CHECK(fall_c == c_a + 8 * tick_r, "no stretch: CLK high lasts 8 ticks")
        end else begin
          // first tick cycle >= release cycle
          t1 = h_c0 + h_len;
          while (!e_tick(t1)) t1 = t1 + 1;
          `CHECK(fall_c == t1 + 7 * tick_r + 1, "stretch: CLK fall = first tick after release + 7 ticks")
          `CHECK(fall_c - c_a >= 8 * tick_r, "stretch: high phase not shortened")
          if (h_len > 3 * tick_r) `CHECK(fall_c - c_a > 8 * tick_r, "stretch: high phase extended")
        end
        // second bit unaffected: rise 8 ticks after phase 0 of cell 1 (= fall cycle - 1 tick)
        `CHECK(rise2_c == fall_c + 8 * tick_r, "stretch: second cell timing continues after stall")
        // frame completes: done exactly at end of second cell
        begin : dn
          integer dc;
          dc = -1;
          for (g = fall_c; g < fall_c + 40 * tick_r && dc < 0; g = g + 1) if (e_done(g)) dc = g;
          `CHECK(dc == fall_c + 16 * tick_r, "stretch: done at end of second cell")
        end
        h_arm = 1'b0; h_state = 2'd0;
        bail;
      end
    end
    // stretch_en = 0: hold must be ignored
    tick_r = 3; tcnt = 0; h_len = 40; h_arm = 1'b0; h_state = 2'd0;
    stretch_en = 1'b0;
    do_soft_rst;
    do_set(4'b0100, 4'b0000, 4'b0100);
    h_arm = 1'b1;
    set_frame(0, 16'h0002, 4'd1, 1'b0, 1'b0, 2'd0, 2'd0, 1'b0);
    send_frame(0, 1);
    wait_idle;
    tick_to(tick_r + 3);
    T0t = s_first + 1;
    while (!e_tick(T0t)) T0t = T0t + 1;
    c_a = -1; fall_c = -1;
    for (g = s_first + 1; g < s_first + 2000; g = g + 1) begin
      if (c_a < 0 && lvb(g, 2) == 1'b1 && lvb(g - 1, 2) == 1'b0) c_a = g;
      else if (c_a >= 0 && fall_c < 0 && lvb(g, 2) == 1'b0 && lvb(g - 1, 2) == 1'b1) fall_c = g;
    end
    `CHECK(fall_c == c_a + 8 * tick_r, "stretch_en=0: clk_in ignored")
    h_arm = 1'b0; h_state = 2'd0; stretch_en = 1'b0;

    // ============================================================ T9: arbitration
    $display("T9: arbitration loss");
    cfg_uart(3, 8);
    samp_t = 4; arb_en = 1;
    do_soft_rst;
    case_no = case_no + 1;
    set_frame(0, 16'h000B, 4'd3, 1'b0, 1'b0, 2'd0, 2'd0, 1'b0);   // MSB first: 1,0,1,1
    set_frame(1, 16'h00FF, 4'd7, 1'b0, 1'b1, 2'd0, 2'd1, 1'b0);
    dat_pull = 1'b0;
    send_frame(0, 1);
    send_frame(1, 0);            // queued, must be dropped
    // wait for the first samp_strobe, then the slave pulls DAT low
    g = 0;
    while (!samp_strobe && g < 10000) begin @(posedge clk); #1; g = g + 1; end
    @(posedge clk); #1;
    dat_pull = 1'b1;
    wait_idle;
    tick_to(4 * tick_r + 10);
    T0t = s_first + 1;
    while (!e_tick(T0t)) T0t = T0t + 1;
    // expected: samp strobes in cells 0,1,2 ; arb_lost at cell 2 samp_t ; no done
    ne = 0; d0 = 0; d1 = 0; y = -1;
    for (g = s_first; g < cyc - 1; g = g + 1) begin
      if (e_samp(g)) ne = ne + 1;
      if (e_done(g)) d0 = d0 + 1;
      if (e_arb(g)) begin d1 = d1 + 1; y = g; end
    end
    `CHECK(ne == 3, "arbitration: samp_strobe in cells 0..2 only")
    `CHECK(d0 == 0, "arbitration: no done pulse")
    `CHECK(d1 == 1, "arbitration: exactly one arb_lost pulse")
    `CHECK(y == T0t + (2 * 8 + 4) * tick_r + 1, "arbitration: arb_lost at samp_t of the losing cell")
    `CHECK(line_lvl[0] == 1'b1 && line_lvl[2] == 1'b1, "arbitration: DAT and CLK released")
    `CHECK(idle === 1'b1 && ready === 1'b1, "arbitration: idle, slot dropped")
    `CHECK(lvb(y, 0) == 1'b1 && lvb(y + 1, 0) == 1'b1, "arbitration: DAT 1 at arb_lost")
    tick_to(40 * tick_r);
    `CHECK(line_lvl[0] == 1'b1 && idle === 1'b1, "arbitration: nothing transmitted afterwards")
    ne = 0;
    for (g = y + 1; g < cyc - 1; g = g + 1) if (e_samp(g) || e_done(g) || lv(g) !== 4'h7) ne = ne + 1;
    `CHECK(ne == 0, "arbitration: quiet after loss")
    // a zero bit while pulled low is fine; start bit (non data) never loses
    dat_pull = 1'b1;
    set_frame(0, 16'h0000, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
    send_frame(0, 1);
    wait_idle;
    tick_to(tick_r + 3);
    d0 = 0; d1 = 0;
    for (g = s_first; g < cyc - 1; g = g + 1) begin if (e_done(g)) d0 = d0 + 1; if (e_arb(g)) d1 = d1 + 1; end
    `CHECK(d0 == 1 && d1 == 0, "arbitration: all-zero data while pulled low completes")
    // ones after a start bit: lost at first data cell (cell index 1)
    set_frame(0, 16'h0001, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
    send_frame(0, 1);
    wait_idle;
    tick_to(tick_r + 3);
    T0t = s_first + 1;
    while (!e_tick(T0t)) T0t = T0t + 1;
    y = -1;
    for (g = s_first; g < cyc - 1; g = g + 1) if (e_arb(g)) y = g;
    `CHECK(y == T0t + (1 * 8 + 4) * tick_r + 1, "arbitration: loss in first data cell after start bit")
    dat_pull = 1'b0;
    // arb_en = 0: no loss
    arb_en = 1'b0;
    do_soft_rst;
    set_frame(0, 16'h000B, 4'd3, 1'b0, 1'b0, 2'd0, 2'd0, 1'b0);
    dat_pull = 1'b1;
    send_frame(0, 1);
    wait_idle;
    tick_to(tick_r + 3);
    d0 = 0; d1 = 0;
    for (g = s_first; g < cyc - 1; g = g + 1) begin if (e_done(g)) d0 = d0 + 1; if (e_arb(g)) d1 = d1 + 1; end
    `CHECK(d0 == 1 && d1 == 0, "arb_en=0: no arbitration check")
    dat_pull = 1'b0;

    // ---- per-frame no_arb (listen-only frame, engine XF T=0): never arbitrates ----
    do_soft_rst;
    arb_en = 1'b1; samp_t = 4;
    set_frame(0, 16'h00FF, 4'd7, 1'b0, 1'b1, 2'd0, 2'd1, 1'b0);   // start bit + 8 ones + stop
    set_frame(1, 16'h00FF, 4'd7, 1'b0, 1'b1, 2'd0, 2'd1, 1'b0);
    // (a) no_arb=1, ones driven while the target pulls DAT low: completes, no arb_lost
    dat_pull = 1'b1; no_arb_cmd = 1'b1;
    send_frame(0, 1);
    wait_idle;
    tick_to(tick_r + 3);
    d0 = 0; d1 = 0;
    for (g = s_first; g < cyc - 1; g = g + 1) begin if (e_done(g)) d0 = d0 + 1; if (e_arb(g)) d1 = d1 + 1; end
    `CHECK(d0 == 1 && d1 == 0, "no_arb=1, arb_en=1: ones vs pulled-low DAT complete without arb_lost")
    // (b) no_arb=0 control: same frame loses arbitration
    no_arb_cmd = 1'b0;
    send_frame(0, 1);
    wait_idle;
    tick_to(tick_r + 3);
    d0 = 0; d1 = 0;
    for (g = s_first; g < cyc - 1; g = g + 1) begin if (e_done(g)) d0 = d0 + 1; if (e_arb(g)) d1 = d1 + 1; end
    `CHECK(d0 == 0 && d1 == 1, "no_arb=0, arb_en=1: same frame loses arbitration")
    // (c) flag follows its own frame through the slot: A (no_arb=1) completes, queued B (no_arb=0) loses
    no_arb_cmd = 1'b1;
    send_frame(0, 1);
    no_arb_cmd = 1'b0;
    send_frame(1, 0);
    wait_idle;
    tick_to(tick_r + 3);
    d0 = 0; d1 = 0;
    for (g = s_first; g < cyc - 1; g = g + 1) begin if (e_done(g)) d0 = d0 + 1; if (e_arb(g)) d1 = d1 + 1; end
    `CHECK(d0 == 1 && d1 == 1, "no_arb: A(1) done, queued B(0) arb_lost")
    // (d) opposite order: A (no_arb=0, zeros, cannot lose) then queued B (no_arb=1, ones) both complete
    set_frame(0, 16'h0000, 4'd7, 1'b0, 1'b1, 2'd0, 2'd1, 1'b0);
    no_arb_cmd = 1'b0;
    send_frame(0, 1);
    no_arb_cmd = 1'b1;
    send_frame(1, 0);
    wait_idle;
    tick_to(tick_r + 3);
    d0 = 0; d1 = 0;
    for (g = s_first; g < cyc - 1; g = g + 1) begin if (e_done(g)) d0 = d0 + 1; if (e_arb(g)) d1 = d1 + 1; end
    `CHECK(d0 == 2 && d1 == 0, "no_arb: A(0, zeros) and queued B(1, ones) both complete")
    no_arb_cmd = 1'b0; dat_pull = 1'b0; arb_en = 1'b0;

    // ============================================================ T10: abort
    $display("T10: abort");
    cfg_uart(2, 4);
    diff_en = 1; ck_en = 1; ck_base = 0; cka_t = 2; cki_t = 0; samp_t = 2;
    do_soft_rst;
    do_set(4'b0100, 4'b0000, 4'b0100);
    do_set(4'b0011, 4'b0011, 4'b0001);
    `CHECK(line_oe == 4'b0101, "abort setup: oe = 0101")
    set_frame(0, 16'h0000, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
    set_frame(1, 16'h00FF, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
    send_frame(0, 1);
    send_frame(1, 0);
    tick_to(4 * 4 * 2);      // into the first data cells (DAT low, CLK toggling)
    `CHECK(line_lvl[0] == 1'b0, "abort: DAT is low before abort")
    abort = 1'b1; @(posedge clk); #1; abort = 1'b0;
    `CHECK(line_lvl[0] == 1'b1 && line_lvl[1] == 1'b0 && line_lvl[2] == ck_base, "abort: DAT released, AUX = ~DAT (diff_en), CLK = ck_base")
    `CHECK(line_oe == 4'b0101, "abort: line_oe untouched")
    `CHECK(idle === 1'b1 && ready === 1'b1, "abort: idle and slot cleared")
    g = cyc;
    tick_to(200);
    ne = 0;
    for (x = g; x < cyc - 1; x = x + 1) if (e_done(x) || e_samp(x) || lv(x) !== lv(g)) ne = ne + 1;
    `CHECK(ne == 0, "abort: no further line activity, no done")
    // a new frame works after abort
    set_frame(0, 16'h00A5, 4'd7, 1'b1, 1'b1, 2'd1, 2'd1, 1'b0);
    run_case(1, 0, 8);
    // abort in the same cycle as start: abort wins
    abort = 1'b1; data = 16'h1234; start = 1'b1;
    @(posedge clk); #1; abort = 1'b0; start = 1'b0;
    `CHECK(idle === 1'b1, "abort+start same cycle: abort wins")
    // soft_rst in the middle of a frame
    set_frame(0, 16'h0000, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
    send_frame(0, 1);
    send_frame(0, 0);
    tick_to(30);
    soft_rst = 1'b1; @(posedge clk); #1; soft_rst = 1'b0;
    `CHECK(line_lvl == 4'h7 && line_oe == 4'h0, "soft_rst mid-frame: line_lvl 7, oe 0")
    `CHECK(idle === 1'b1 && ready === 1'b1, "soft_rst mid-frame: idle")

    // ============================================================ T11: SET
    $display("T11: engine SET and priority");
    cfg_uart(3, 4);
    do_soft_rst;
    do_set(4'b0110, 4'b0010, 4'b0100);
    `CHECK(line_lvl == 4'b0011, "SET idle: lvl bits 1,2 = 1,0")
    `CHECK(line_oe == 4'b0100, "SET idle: oe bits 1,2 = 0,1")
    set_we = 1'b0; set_mask = 4'hF; set_lvl = 4'h0; set_oe = 4'hF;
    tick_to(2);
    `CHECK(line_lvl == 4'b0011 && line_oe == 4'b0100, "SET ignored when set_we=0")
    set_mask = 4'd0;
    // SET on CS during a running frame, DAT untouched
    set_frame(0, 16'h00FF, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
    send_frame(0, 1);
    tick_to(10);
    do_set(4'b1000, 4'b0000, 4'b1000);
    `CHECK(line_lvl[3] == 1'b0 && line_oe[3] == 1'b1, "SET CS during frame")
    wait_idle;
    `CHECK(line_lvl[3] == 1'b0, "CS holds after frame")
    // framer wins over SET on the same line in the same cycle (DAT)
    do_soft_rst;
    set_tick(3);
    cell_len_m1 = 5; dout_t = 2; samp_t = 3; ck_en = 0; nrzi_en = 0; diff_en = 0; stuff_n = 0;
    set_frame(0, 16'h00FF, 4'd7, 1'b1, 1'b0, 2'd0, 2'd0, 1'b0);
    set_we = 1'b1; set_mask = 4'b0001; set_lvl = 4'b0000; set_oe = 4'b0001;
    @(posedge clk); #1;
    send_frame(0, 1);
    wait_idle;
    tick_to(tick_r + 3);
    T0t = s_first + 1;
    while (!e_tick(T0t)) T0t = T0t + 1;
    for (fi = 0; fi < 8; fi = fi + 1) begin
      c_a = T0t + (fi * 6 + 2) * tick_r + 1;
      `CHECK(lvb(c_a, 0) == 1'b1, "SET priority: framer DAT update wins in its cycle")
      `CHECK(lvb(c_a + 1, 0) == 1'b0, "SET priority: SET re-asserted next cycle")
      `CHECK(ovb(c_a, 0) == 1'b1, "SET oe applied")
    end
    set_we = 1'b0; set_mask = 4'd0;
    // framer wins on CLK (ck_en=1) but SET is effective when ck_en=0
    do_soft_rst;
    ck_en = 1; ck_base = 0; cka_t = 0; cki_t = 0;
    set_we = 1'b1; set_mask = 4'b0100; set_lvl = 4'b0000; set_oe = 4'b0100;
    @(posedge clk); #1;
    send_frame(0, 1);
    wait_idle;
    tick_to(tick_r + 3);
    T0t = s_first + 1;
    while (!e_tick(T0t)) T0t = T0t + 1;
    for (fi = 0; fi < 48; fi = fi + 3) begin
      c_a = T0t + fi * tick_r + 1;
      `CHECK(lvb(c_a, 2) == 1'b1, "SET priority: framer CLK update wins")
      `CHECK(lvb(c_a + 1, 2) == 1'b0, "SET priority: CLK pulled back by SET")
    end
    set_we = 1'b0; set_mask = 4'd0;
    ck_en = 0;

    // ============================================================ T12: tick gating
    $display("T12: no activity without ticks");
    cfg_uart(2, 4);
    do_soft_rst;
    set_frame(0, 16'h0000, 4'd7, 1'b1, 1'b1, 2'd0, 2'd1, 1'b0);
    tick_gate = 1'b0;
    tick_to(4);
    send_frame(0, 1);
    tick_to(100);
    `CHECK(line_lvl == 4'h7 && idle === 1'b0, "frame accepted but waits for the first tick")
    tick_gate = 1'b1;
    wait_idle;
    tick_to(tick_r + 3);
    T0t = s_first + 1;
    while (!e_tick(T0t)) T0t = T0t + 1;
    m_dat = 1; m_aux = 1; m_init;
    m_frame(fr_data[0], fr_nb[0], fr_lsb[0], fr_sbe[0], fr_par[0], fr_stp[0], fr_crc[0]);
    // the tick gate shifts T0: first tick after gate opened -> find it from the log
    T0t = 0;
    for (g = s_first + 100; g < s_first + 400 && T0t == 0; g = g + 1) if (e_tick(g)) T0t = g;
    case_no = case_no + 1;
    check_wave(T0t, tick_r, 8);

    // ============================================================ T13: randomised regression
    $display("T13: randomised regression");
    for (ci = 0; ci < 160; ci = ci + 1) begin
      case (urand(5)) 0: x = 1; 1: x = 2; 2: x = 3; 3: x = 5; default: x = 7; endcase
      set_tick(x);
      y = 1 + urand(10);
      cell_len_m1 = y - 1;
      dout_t = urand(y); samp_t = urand(y); cka_t = urand(y);
      cki_t = (urand(3) == 0) ? 0 : urand(y);
      ck_en = urand(2); ck_base = urand(2); diff_en = urand(2); nrzi_en = urand(2);
      stuff_n = urand(2) ? urand(8) : 0;
      stretch_en = 0; arb_en = 0;
      ne = 1 + urand(3);
      d1 = 0;
      for (fi = 0; fi < ne; fi = fi + 1) begin
        tmpw = $random(seed);
        set_frame(fi, tmpw, urand(16), urand(2), urand(2), urand(3), urand(3), urand(2));
        d1 = d1 + fr_nb[fi] + 1;
      end
      run_case(ne, (urand(4) != 0), d1);
    end

    `TB_SUMMARY
    $finish;
  end

  initial begin
    #200_000_000;
    $display("FAIL: watchdog timeout");
    $finish;
  end
endmodule
