`timescale 1ns/1ps
//==============================================================================
// tb_rx_framer_corner : adversarial / corner-case tests of rx_framer
//   Complements tb_rx_framer (which covers the mainstream protocol cases).
//   Topics:
//     [A] CELL = 1 / 2 / 3 / 4 boundary cells (samp_t = 0 / 1)
//     [B] out-of-contract samp_t / cell combinations must not hang
//     [C] arm-to-start-edge latency sweep
//     [D] D+/D- skew (transient SE0 / SE1) at the start of a packet
//     [E] 16-bit packet words, changing nbits / bit order between arms
//     [F] stuff_n = 1..7 with and without NRZI, no-NRZI raw packets
//     [G] coding_reset in the middle of a packet
//     [H] abort / soft_rst sweeps through frames and packets (state cleanup)
//     [I] arm while busy, arm together with abort / soft_rst
//     [J] timeout boundaries (1, 65535, false start, live change, periodic auto)
//     [K] auto_en across a break condition
//     [L] UART format matrix incl. 0 stop bits, parity 3, bad 2nd stop bit
//     [M] sync mode: back-to-back strobes, strobe at arm, strobes after done
//     [N] asynchronous reset in the middle of a frame
//     [O] packet arm versus word completion race sweep
//     [P] packet mode with majority sampling
//     [Q] D+/D- skew on every cell of a packet
//     [R] SE0 on the bus while hunting is not a packet start
//   Parameter BUS_W can be overridden (-gBUS_W=8 / 32); +seed=N sets the seed.
//==============================================================================
module tb_rx_framer_corner;
  parameter BUS_W = 16;
  localparam NBMAX = (BUS_W < 16) ? BUS_W : 16;

  integer errors = 0;
`include "tb_utils.vh"

  // ------------------------------------------------------------ DUT signals
  reg clk = 1'b0;
  always #5 clk = ~clk;
  reg rst_n = 1'b0;
  reg soft_rst = 1'b0, abort = 1'b0, arm = 1'b0, auto_en = 1'b0, samp_strobe = 1'b0;
  reg dat_in = 1'b1, aux_in = 1'b0;
  reg [4:0] cell_len_m1 = 5'd15, samp_t = 5'd8;
  reg idle_lvl = 1'b1, maj_en = 1'b0, resync_en = 1'b0, nrzi_en = 1'b0, se0_en = 1'b0;
  reg [2:0] stuff_n = 3'd0;
  reg [15:0] timeout = 16'd0;
  reg coding_reset = 1'b0;
  reg async_mode = 1'b1, pkt_mode = 1'b0;
  reg [3:0] nbits_m1 = 4'd7;
  reg lsb_first = 1'b1, start_bit_en = 1'b1;
  reg [1:0] parity = 2'd0, stop_bits = 2'd1;
  reg crc_en = 1'b0;
  reg tick = 1'b0;

  wire busy, done, word_valid;
  wire [BUS_W-1:0] word;
  wire parity_err, frame_err, stuff_err, timeout_err, eop, crc_valid, crc_bit;

  rx_framer #(.BUS_W(BUS_W)) dut (
    .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst), .tick(tick), .abort(abort),
    .dat_in(dat_in), .aux_in(aux_in),
    .cell_len_m1(cell_len_m1), .samp_t(samp_t),
    .idle_lvl(idle_lvl), .maj_en(maj_en), .resync_en(resync_en), .nrzi_en(nrzi_en),
    .se0_en(se0_en), .stuff_n(stuff_n), .timeout(timeout), .coding_reset(coding_reset),
    .async_mode(async_mode), .pkt_mode(pkt_mode), .nbits_m1(nbits_m1),
    .lsb_first(lsb_first), .start_bit_en(start_bit_en), .parity(parity),
    .stop_bits(stop_bits), .crc_en(crc_en),
    .arm(arm), .auto_en(auto_en), .samp_strobe(samp_strobe),
    .busy(busy), .done(done), .word_valid(word_valid), .word(word),
    .parity_err(parity_err), .frame_err(frame_err), .stuff_err(stuff_err),
    .timeout_err(timeout_err), .eop(eop), .crc_valid(crc_valid), .crc_bit(crc_bit));

  // ------------------------------------------------------------ random numbers
  integer seed = 32'h0BAD_CAFE;
  integer seed0;
  function integer rnd;
    input integer n;
    begin
      rnd = ({$random(seed)}) % n;
    end
  endfunction

  // ------------------------------------------------------------ tick generator
  integer tk_R = 1;
  integer tk_cnt = 0;
  always @(posedge clk) begin
    if (tk_cnt >= tk_R - 1) begin
      tk_cnt <= 0;
      tick   <= 1'b1;
    end else begin
      tk_cnt <= tk_cnt + 1;
      tick   <= 1'b0;
    end
  end

  // ------------------------------------------------------------ monitors
  integer cnt_done = 0, cnt_wv = 0, cnt_pe = 0, cnt_fe = 0, cnt_se = 0;
  integer cnt_te = 0, cnt_eop = 0, cnt_crc = 0;
  reg [BUS_W-1:0] wq [0:4095];
  integer wq_n = 0;
  reg busy_q = 1'b0, done_q = 1'b0;
  reg mon_x_en = 1'b1;
  always @(posedge clk) begin
    busy_q <= busy;
    done_q <= done;
    if (rst_n) begin
      if (done)        cnt_done = cnt_done + 1;
      if (word_valid) begin
        cnt_wv = cnt_wv + 1;
        wq[wq_n % 4096] = word;
        wq_n = wq_n + 1;
      end
      if (parity_err)  cnt_pe = cnt_pe + 1;
      if (frame_err)   cnt_fe = cnt_fe + 1;
      if (stuff_err)   cnt_se = cnt_se + 1;
      if (timeout_err) cnt_te = cnt_te + 1;
      if (eop)         cnt_eop = cnt_eop + 1;
      if (crc_valid)   cnt_crc = cnt_crc + 1;
      `CHECK(!(word_valid && !done), "word_valid without done")
      `CHECK(!(done && !busy_q), "done without outstanding arm")
      `CHECK(!(done && busy && !auto_en), "busy still high together with done (non-auto)")
      `CHECK(!(done && (parity_err || frame_err) && !word_valid && !eop && !timeout_err && 1'b0),
             "unused")
      `CHECK(!(timeout_err && !done), "timeout_err without done")
      `CHECK(!(timeout_err && word_valid), "timeout_err together with word_valid")
      `CHECK(!(eop && word_valid), "eop together with word_valid")
      if (mon_x_en)
        `CHECK((^{busy, done, word_valid, word, parity_err, frame_err, stuff_err,
                  timeout_err, eop, crc_valid}) !== 1'bx, "X on an output")
    end
  end

  // ------------------------------------------------------------ helpers
  task clks;
    input integer n;
    begin
      repeat (n) @(posedge clk);
    end
  endtask

  task arm_pulse;
    begin
      @(posedge clk);
      arm <= 1'b1;
      @(posedge clk);
      arm <= 1'b0;
    end
  endtask

  reg wd_to, wd_wv, wd_eop, wd_pe, wd_fe, wd_se, wd_te, wd_busy;
  reg [BUS_W-1:0] wd_word;
  integer wd_time = 0, wd_clks = 0;
  task wait_done;
    input integer maxclks;
    integer k;
    begin
      wd_to = 1'b1;
      k = 0;
      while (wd_to && (k < maxclks)) begin
        @(posedge clk);
        k = k + 1;
        if (done) begin
          wd_to = 1'b0;
          wd_wv = word_valid; wd_eop = eop; wd_pe = parity_err; wd_fe = frame_err;
          wd_se = stuff_err; wd_te = timeout_err; wd_word = word; wd_busy = busy;
          wd_clks = k; wd_time = $time;
        end
      end
      #1;
    end
  endtask

  task cfg_default;
    begin
      async_mode = 1'b1; pkt_mode = 1'b0;
      nbits_m1 = 4'd7; lsb_first = 1'b1; parity = 2'd0; stop_bits = 2'd1; start_bit_en = 1'b1;
      cell_len_m1 = 5'd15; samp_t = 5'd8; maj_en = 1'b0;
      resync_en = 1'b0; nrzi_en = 1'b0; stuff_n = 3'd0; se0_en = 1'b0;
      idle_lvl = 1'b1; crc_en = 1'b0; timeout = 16'd0; auto_en = 1'b0;
      aux_in = 1'b0; dat_in = 1'b1;
    end
  endtask

  // ------------------------------------------------------------ generic line player
  reg cl_d [0:4095];
  reg cl_a [0:4095];
  integer cln;
  reg pl_idle_d = 1'b1;
  reg pl_idle_a = 1'b0;
  reg skew_all = 1'b0;       // 1: the D+/D- skew applies to every cell, not only the first

  // start playing cl_d/cl_a immediately (caller is at a clock edge); skew > 0: aux lags dat in cell 0 (every cell if skew_all)
  task play_now;
    input real bt;
    input integer skew;
    integer i, nxt, prev, hold, as;
    begin
      prev = 0;
      for (i = 0; i < cln; i = i + 1) begin
        nxt  = $rtoi((i + 1) * bt + 0.5);
        hold = nxt - prev;
        if ((i == 0 || skew_all) && skew > 0) begin
          dat_in <= cl_d[i];
          repeat (skew) @(posedge clk);
          aux_in <= cl_a[i];
          repeat (hold - skew) @(posedge clk);
        end else if ((i == 0 || skew_all) && skew < 0) begin
          as = -skew;
          aux_in <= cl_a[i];
          repeat (as) @(posedge clk);
          dat_in <= cl_d[i];
          repeat (hold - as) @(posedge clk);
        end else begin
          dat_in <= cl_d[i]; aux_in <= cl_a[i];
          repeat (hold) @(posedge clk);
        end
        prev = nxt;
      end
      dat_in <= pl_idle_d; aux_in <= pl_idle_a;
    end
  endtask

  task play;
    input real bt;
    input integer skew;
    begin
      @(posedge clk);
      play_now(bt, skew);
    end
  endtask

  function real cellclks;
    input real scale;
    integer c;
    begin
      c = cell_len_m1;
      cellclks = tk_R * (c + 1) * scale;
    end
  endfunction

  // ------------------------------------------------------------ UART frame builder / checker
  integer g_nb = 8, g_par = 0, g_stop = 1;
  reg g_lsb = 1'b1, g_idle = 1'b1;
  real g_scale = 1.0;

  task cfg_uart;
    input integer nb;
    input integer lsb;
    input integer par;
    input integer stops;
    input integer celln;
    input integer st;
    input integer maj;
    begin
      cfg_default;
      nbits_m1 = nb - 1; lsb_first = lsb; parity = par; stop_bits = stops;
      cell_len_m1 = celln - 1; samp_t = st; maj_en = maj;
      g_nb = nb; g_lsb = lsb; g_par = par; g_stop = stops; g_idle = 1'b1; g_scale = 1.0;
      pl_idle_d = 1'b1; pl_idle_a = 1'b0;
    end
  endtask

  // bad_stopmask: bit s set -> stop cell s is driven wrong
  task uart_cells;
    input [15:0] d;
    input integer bad_par;
    input integer bad_stopmask;
    integer i, s;
    reg b, p;
    begin
      cln = 0; p = 1'b0;
      cl_d[cln] = ~g_idle; cl_a[cln] = 1'b0; cln = cln + 1;
      for (i = 0; i < g_nb; i = i + 1) begin
        b = g_lsb ? d[i] : d[g_nb-1-i];
        cl_d[cln] = b; cl_a[cln] = 1'b0; cln = cln + 1;
        p = p ^ b;
      end
      if (g_par != 0) begin
        b = (g_par == 1) ? p : ~p;
        if (bad_par) b = ~b;
        cl_d[cln] = b; cl_a[cln] = 1'b0; cln = cln + 1;
      end
      for (s = 0; s < g_stop; s = s + 1) begin
        cl_d[cln] = ((bad_stopmask >> s) & 1) ? ~g_idle : g_idle; cl_a[cln] = 1'b0;
        cln = cln + 1;
      end
    end
  endtask

  // full UART reception: optional arm, wait for done, check everything
  task rx_uart;
    input [15:0] d;
    input integer do_arm;
    input integer gap;
    input integer bad_par;
    input integer bad_stopmask;
    integer c_done, c_wv, c_pe, c_fe, maxc, cellv, exp_pe, exp_fe;
    reg [BUS_W-1:0] expw;
    begin
      c_done = cnt_done; c_wv = cnt_wv; c_pe = cnt_pe; c_fe = cnt_fe;
      cellv = cell_len_m1; cellv = cellv + 1;
      if (do_arm) begin
        arm_pulse;
        clks(2);
        `CHECK(busy === 1'b1, "uart: busy high after arm")
      end
      maxc = (g_nb + 6) * tk_R * cellv * 2 + gap + 300;
      uart_cells(d, bad_par, bad_stopmask);
      fork
        begin clks(gap); play(cellclks(g_scale), 0); end
        begin wait_done(maxc); end
      join
      clks(2);
      expw = d & ((1 << g_nb) - 1);
      exp_pe = (bad_par != 0 && g_par != 0) ? 1 : 0;
      exp_fe = (bad_stopmask != 0 && g_stop != 0 && (bad_stopmask & ((1 << g_stop) - 1)) != 0) ? 1 : 0;
      `CHECK(!wd_to, "uart: done seen")
      `CHECK(wd_wv === 1'b1, "uart: word_valid with done")
      `CHECK(wd_word === expw, "uart: received word")
      if (wd_word !== expw)
        $display("  detail: got %h expected %h (nb=%0d par=%0d stop=%0d lsb=%0d R=%0d cell=%0d samp=%0d maj=%0d)",
                 wd_word, expw, g_nb, g_par, g_stop, g_lsb, tk_R, cellv, samp_t, maj_en);
      `CHECK(wd_busy === 1'b0, "uart: busy low with done")
      `CHECK((cnt_done - c_done) == 1, "uart: exactly one done")
      `CHECK((cnt_wv - c_wv) == 1, "uart: exactly one word")
      `CHECK((cnt_pe - c_pe) == exp_pe, "uart: parity_err count")
      `CHECK((cnt_fe - c_fe) == exp_fe, "uart: frame_err count")
    end
  endtask

  // ------------------------------------------------------------ packet generator
  reg ub [0:2047];
  integer ubn;
  reg [BUS_W-1:0] cw [0:255];
  integer cwn;
  reg col_eop;
  reg [7:0] exp_b [0:63];

  task ub_clear;
    begin ubn = 0; end
  endtask

  task ub_byte;
    input [7:0] b;
    integer i;
    begin
      for (i = 0; i < 8; i = i + 1) begin
        ub[ubn] = b[i];
        ubn = ubn + 1;
      end
    end
  endtask

  // nb bits of w, lsb first or msb first on the wire
  task ub_word;
    input [15:0] w;
    input integer nb;
    input integer lsb;
    integer i;
    begin
      for (i = 0; i < nb; i = i + 1) begin
        ub[ubn] = lsb ? w[i] : w[nb-1-i];
        ubn = ubn + 1;
      end
    end
  endtask

  task ub_bit;
    input b;
    begin
      ub[ubn] = b;
      ubn = ubn + 1;
    end
  endtask

  task push_cell;
    input l;
    begin
      cl_d[cln] = l; cl_a[cln] = ~l; cln = cln + 1;
    end
  endtask

  // stuff (after stuffn ones) + optional NRZI encode ub[] into cells;
  // bad_at = index of the stuff event to corrupt (-1 none)
  task enc_pkt;
    input integer stuffn;
    input integer nrzi;
    input integer with_eop;
    input integer bad_at;
    integer i, run, sev;
    reg lvl, b, sb;
    begin
      cln = 0; run = 0; sev = 0; lvl = 1'b1;
      for (i = 0; i < ubn; i = i + 1) begin
        b = ub[i];
        if (nrzi) begin if (!b) lvl = ~lvl; end
        else lvl = b;
        push_cell(lvl);
        if (b) run = run + 1; else run = 0;
        if (stuffn != 0 && run == stuffn) begin
          sb = (sev == bad_at) ? 1'b1 : 1'b0;
          if (nrzi) begin if (!sb) lvl = ~lvl; end
          else lvl = sb;
          push_cell(lvl);
          sev = sev + 1;
          run = 0;
        end
      end
      if (with_eop) begin
        cl_d[cln] = 1'b0; cl_a[cln] = 1'b0; cln = cln + 1;
        cl_d[cln] = 1'b0; cl_a[cln] = 1'b0; cln = cln + 1;
        cl_d[cln] = 1'b1; cl_a[cln] = 1'b0; cln = cln + 1;
      end
    end
  endtask

  task cfg_usb;
    input integer celln;
    input integer st;
    begin
      cfg_default;
      async_mode = 1'b1; pkt_mode = 1'b1;
      nbits_m1 = 4'd7; lsb_first = 1'b1; parity = 2'd0; stop_bits = 2'd0; start_bit_en = 1'b0;
      cell_len_m1 = celln - 1; samp_t = st; maj_en = 1'b0;
      resync_en = 1'b1; nrzi_en = 1'b1; stuff_n = 3'd6; se0_en = 1'b1;
      idle_lvl = 1'b1; g_idle = 1'b1;
      pl_idle_d = 1'b1; pl_idle_a = 1'b0;
      dat_in = 1'b1; aux_in = 1'b0;
    end
  endtask

  // arm repeatedly (same nbits / lsb) until EOP, timeout or maxw words
  task pkt_collect;
    input integer maxw;
    reg stp;
    begin
      cwn = 0; stp = 1'b0; col_eop = 1'b0;
      while (!stp && (cwn < maxw)) begin
        arm_pulse;
        wait_done(60000);
        if (wd_to) stp = 1'b1;
        else if (wd_eop) begin stp = 1'b1; col_eop = 1'b1; end
        else begin cw[cwn] = wd_word; cwn = cwn + 1; end
      end
    end
  endtask

  // random packet through the currently configured link (SYNC + nbytes)
  task pkt_test;
    input integer nbytes;
    input real scale;
    input integer skew;
    integer i, c_eop, c_se, c_fe, c_te, k;
    reg [7:0] b;
    begin
      ub_clear;
      ub_byte(8'h80); exp_b[0] = 8'h80;
      for (i = 1; i <= nbytes; i = i + 1) begin
        k = rnd(6);
        if (k == 0) b = 8'hFF;
        else if (k == 1) b = 8'h00;
        else b = rnd(256);
        exp_b[i] = b;
        ub_byte(b);
      end
      enc_pkt(stuff_n, nrzi_en, 1, -1);
      c_eop = cnt_eop; c_se = cnt_se; c_fe = cnt_fe; c_te = cnt_te;
      fork
        begin clks(6 + rnd(20)); play(cellclks(scale), skew); end
        begin pkt_collect(nbytes + 6); end
      join
      clks(2);
      `CHECK(cwn == nbytes + 1, "pkt: number of words")
      `CHECK(col_eop === 1'b1, "pkt: ended with eop")
      `CHECK((cnt_eop - c_eop) == 1, "pkt: one eop pulse")
      `CHECK((cnt_se - c_se) == 0, "pkt: no stuff_err")
      `CHECK((cnt_fe - c_fe) == 0, "pkt: no frame_err")
      `CHECK((cnt_te - c_te) == 0, "pkt: no timeout")
      for (i = 0; i <= nbytes && i < cwn; i = i + 1)
        if (cw[i] !== exp_b[i]) begin
          `CHECK(1'b0, "pkt: word mismatch")
          $display("  detail: pkt word %0d got %h expected %h scale=%f R=%0d", i, cw[i], exp_b[i], scale, tk_R);
        end
    end
  endtask

  // ------------------------------------------------------------ test body
  integer R_i, k_i, j_i, n, off, d_i, sk;
  integer c0, c1, kc, t_a, t_b;
  integer cfgs_c [0:7];
  integer cfgs_s [0:7];
  integer cfgs_m [0:7];
  integer sn, nr;
  reg [15:0] dd;
  reg [BUS_W-1:0] ew [0:31];
  integer wnb [0:31];
  integer wlsb [0:31];
  reg kbusy;
  integer kcnt;
  integer par_i, stop_i, nb_i;
  integer nwords, dropped;
  reg bitv;

  initial begin
    if (!$value$plusargs("seed=%d", seed)) seed = 32'h0BAD_CAFE;
    seed0 = seed;
    $display("tb_rx_framer_corner: BUS_W = %0d, random seed = %0d", BUS_W, seed0);

    rst_n = 1'b0;
    clks(5);
    rst_n = 1'b1;
    clks(5);

    //------------------------------------------------------------------ A: tiny cells
    $display("[A] CELL = 1..4 boundary cells");
    tk_R = 1;
    cfg_uart(8, 1, 0, 1, 1, 0, 0);            // CELL 1, samp_t 0 : one clock per bit
    for (k_i = 0; k_i < 10; k_i = k_i + 1)
      rx_uart(rnd(256), 1, 3 + rnd(6), 0, 0);
    rx_uart(16'h00A5, 1, 3, 0, 0);
    rx_uart(16'h0000, 1, 3, 0, 0);
    rx_uart(16'h00FF, 1, 3, 0, 0);
    cfg_uart(8, 0, 1, 2, 1, 0, 0);            // CELL 1 with parity and 2 stops, msb first
    for (k_i = 0; k_i < 6; k_i = k_i + 1)
      rx_uart(rnd(256), 1, 3 + rnd(6), 0, 0);
    rx_uart(16'h0096, 1, 4, 1, 0);            // parity error at CELL 1
    rx_uart(16'h0069, 1, 4, 0, 2);            // second stop bit bad at CELL 1
    cfgs_c[0] = 2; cfgs_s[0] = 1; cfgs_m[0] = 0;
    cfgs_c[1] = 3; cfgs_s[1] = 1; cfgs_m[1] = 0;
    cfgs_c[2] = 3; cfgs_s[2] = 2; cfgs_m[2] = 0;
    cfgs_c[3] = 3; cfgs_s[3] = 1; cfgs_m[3] = 1;
    cfgs_c[4] = 4; cfgs_s[4] = 1; cfgs_m[4] = 1;
    cfgs_c[5] = 4; cfgs_s[5] = 2; cfgs_m[5] = 1;
    cfgs_c[6] = 2; cfgs_s[6] = 1; cfgs_m[6] = 0;
    cfgs_c[7] = 5; cfgs_s[7] = 1; cfgs_m[7] = 1;
    for (R_i = 1; R_i <= 3; R_i = R_i + 1)
      for (j_i = 0; j_i < 8; j_i = j_i + 1) begin
        tk_R = R_i;
        cfg_uart(8, 1, 1, 1, cfgs_c[j_i], cfgs_s[j_i], cfgs_m[j_i]);
        for (k_i = 0; k_i < 4; k_i = k_i + 1)
          rx_uart(rnd(256), 1, rnd(20), 0, 0);
      end

    //------------------------------------------------------------------ B: out-of-contract samp_t
    $display("[B] samp_t outside the cell must not hang the receiver");
    tk_R = 1;
    cfg_uart(8, 1, 0, 1, 16, 20, 0);          // samp_t > cell
    for (k_i = 0; k_i < 3; k_i = k_i + 1) rx_uart(rnd(256), 1, rnd(10), 0, 0);
    cfg_uart(8, 1, 0, 1, 16, 31, 1);          // majority, samp_t way outside
    for (k_i = 0; k_i < 3; k_i = k_i + 1) rx_uart(rnd(256), 1, rnd(10), 0, 0);
    cfg_uart(8, 1, 0, 1, 16, 15, 1);          // majority with samp_t + 1 = CELL
    for (k_i = 0; k_i < 3; k_i = k_i + 1) rx_uart(rnd(256), 1, rnd(10), 0, 0);
    cfg_uart(8, 1, 0, 1, 16, 0, 1);           // majority with samp_t = 0
    for (k_i = 0; k_i < 3; k_i = k_i + 1) rx_uart(rnd(256), 1, rnd(10), 0, 0);
    cfg_uart(8, 1, 0, 1, 2, 5, 1);            // majority with CELL 2 (not possible)
    for (k_i = 0; k_i < 3; k_i = k_i + 1) rx_uart(rnd(256), 1, rnd(10), 0, 0);
    cfg_uart(8, 1, 0, 1, 1, 7, 1);            // CELL 1, everything wrong
    for (k_i = 0; k_i < 3; k_i = k_i + 1) rx_uart(rnd(256), 1, rnd(10), 0, 0);
    cfg_uart(8, 1, 0, 1, 32, 31, 0);          // CELL 32, last phase
    for (k_i = 0; k_i < 2; k_i = k_i + 1) rx_uart(rnd(256), 1, rnd(10), 0, 0);
    cfg_uart(8, 1, 0, 1, 32, 30, 1);          // CELL 32, majority at the last decision phase
    for (k_i = 0; k_i < 2; k_i = k_i + 1) rx_uart(rnd(256), 1, rnd(10), 0, 0);

    //------------------------------------------------------------------ C: arm / edge latency
    $display("[C] arm-to-start-edge latency sweep");
    for (R_i = 1; R_i <= 2; R_i = R_i + 1) begin
      tk_R = R_i;
      for (d_i = 0; d_i <= 6; d_i = d_i + 1) begin
        cfg_uart(8, 1, 0, 1, 16, 8, 0);
        dd = rnd(256);
        c0 = cnt_done;
        uart_cells(dd, 0, 0);
        fork
          begin @(posedge clk); arm <= 1'b1; @(posedge clk); arm <= 1'b0; end
          begin @(posedge clk); repeat (d_i) @(posedge clk); play_now(cellclks(1.0), 0); end
          begin wait_done(16 * 12 * tk_R + 100); end
        join
        clks(2);
        if (d_i >= 1) begin
          `CHECK(!wd_to, "latency: frame starting after the arm cycle is received")
          `CHECK(wd_wv === 1'b1 && wd_word === (dd & 16'h00FF), "latency: word correct")
          `CHECK((cnt_done - c0) == 1, "latency: exactly one done")
        end else begin
          // start edge in the arm cycle itself: it is missed (documented); the framer then
          // locks onto a later falling edge inside the frame like any UART would, so the
          // word may be garbage, but there must be at most one done and no hang
          `CHECK((cnt_done - c0) <= 1, "latency 0: at most one done")
        end
        // whatever happened, the next frame must be received
        // a missed start leaves the framer locked onto garbage: abort, then re-arm cleanly
        @(posedge clk); abort <= 1'b1; @(posedge clk); abort <= 1'b0;
        clks(2);
        arm_pulse;
        clks(2);
        rx_uart(rnd(256), 0, 5, 0, 0);
      end
    end

    //------------------------------------------------------------------ D: D+/D- skew at packet start
    $display("[D] USB start with D+/D- skew (transient SE0 / SE1)");
    for (R_i = 1; R_i <= 3; R_i = R_i + 1)
      for (sk = -2; sk <= 2; sk = sk + 1) begin
        tk_R = R_i;
        cfg_usb(6, 3);
        pkt_test(3, 1.0, sk);
      end

    //------------------------------------------------------------------ E: 16-bit words, changing formats
    $display("[E] 16-bit packet words and nbits / bit order changing between arms");
    for (R_i = 1; R_i <= 2; R_i = R_i + 1) begin
      tk_R = R_i;
      cfg_usb(16, 8);
      for (j_i = 0; j_i < 2; j_i = j_i + 1) begin
        // word list: sizes 16, 8, 4, 16, 1, 5, 12, 16
        wnb[0] = 16; wnb[1] = 8; wnb[2] = 4; wnb[3] = 16; wnb[4] = 1; wnb[5] = 5; wnb[6] = 12; wnb[7] = 16;
        ub_clear;
        n = 8;
        for (k_i = 0; k_i < n; k_i = k_i + 1) begin
          wlsb[k_i] = (j_i == 0) ? 1 : (k_i % 2);
          dd = rnd(65536);
          if (k_i == 0) dd = {dd[15:1], 1'b0};
          if (k_i == 0 && !wlsb[0]) dd = {1'b0, dd[14:0]};   // first transmitted bit must be a 0
          if (k_i == 4) dd = (rnd(2) == 0) ? 16'hFFFF : 16'h0000;
          ub_word(dd, wnb[k_i], wlsb[k_i]);
          ew[k_i] = dd & ((1 << wnb[k_i]) - 1);
        end
        enc_pkt(6, 1, 1, -1);
        c0 = cnt_fe; c1 = cnt_se;
        fork
          begin clks(10); play(cellclks(1.0), 0); end
          begin
            for (k_i = 0; k_i < n; k_i = k_i + 1) begin
              nbits_m1 = wnb[k_i] - 1; lsb_first = wlsb[k_i];
              arm_pulse;
              wait_done(30000);
              `CHECK(!wd_to && wd_wv === 1'b1, "words: word delivered")
              `CHECK(wd_word === ew[k_i], "words: value")
              if (wd_word !== ew[k_i])
                $display("  detail: word %0d (nb=%0d lsb=%0d) got %h expected %h", k_i, wnb[k_i], wlsb[k_i], wd_word, ew[k_i]);
            end
            nbits_m1 = 4'd7; lsb_first = 1'b1;
            arm_pulse;
            wait_done(30000);
            `CHECK(!wd_to && wd_eop === 1'b1, "words: eop at the end")
          end
        join
        clks(4);
        `CHECK(cnt_fe == c0 && cnt_se == c1, "words: no frame/stuff errors")
      end
    end

    //------------------------------------------------------------------ F: stuffing variants
    $display("[F] stuff_n sweep, NRZI on/off");
    for (R_i = 1; R_i <= 2; R_i = R_i + 1)
      for (sn = 1; sn <= 7; sn = sn + 1)
        for (nr = 0; nr <= 1; nr = nr + 1) begin
          tk_R = R_i;
          cfg_usb(6, 3);
          stuff_n = sn; nrzi_en = nr;
          // the first wire bit must be a transition away from idle: with nrzi a 0, raw a 0 too
          for (k_i = 0; k_i < 4; k_i = k_i + 1) begin
            ub_clear;
            ub_byte(8'h80); exp_b[0] = 8'h80;
            for (j_i = 1; j_i <= 3; j_i = j_i + 1) begin
              case (rnd(4))
                0: exp_b[j_i] = 8'hFF;
                1: exp_b[j_i] = 8'h7F;
                default: exp_b[j_i] = rnd(256);
              endcase
              ub_byte(exp_b[j_i]);
            end
            enc_pkt(sn, nr, 1, -1);
            c0 = cnt_se; c1 = cnt_fe;
            fork
              begin clks(8); play(cellclks(1.0), 0); end
              begin pkt_collect(10); end
            join
            clks(2);
            `CHECK(cwn == 4 && col_eop === 1'b1, "stuff sweep: four words then eop")
            for (j_i = 0; j_i < 4 && j_i < cwn; j_i = j_i + 1)
              if (cw[j_i] !== exp_b[j_i]) begin
                `CHECK(1'b0, "stuff sweep: word mismatch")
                $display("  detail: stuff_n=%0d nrzi=%0d word %0d got %h expected %h", sn, nr, j_i, cw[j_i], exp_b[j_i]);
              end
            `CHECK(cnt_se == c0 && cnt_fe == c1, "stuff sweep: no errors")
          end
          // bad stuff bit (a 1 where a 0 must be)
          ub_clear;
          ub_byte(8'h80); ub_byte(8'hFF); ub_byte(8'hFF); ub_byte(8'h3C);
          enc_pkt(sn, nr, 1, 0);
          c0 = cnt_se;
          fork
            begin clks(8); play(cellclks(1.0), 0); end
            begin pkt_collect(10); end
          join
          clks(2);
          `CHECK((cnt_se - c0) == 1, "stuff sweep: one stuff_err for one bad stuff bit")
          `CHECK(col_eop === 1'b1, "stuff sweep: packet still ends with eop")
        end

    //------------------------------------------------------------------ G: coding_reset
    $display("[G] coding_reset in the middle of a packet");
    for (R_i = 1; R_i <= 1; R_i = R_i + 1) begin
      tk_R = R_i;
      cfg_usb(4, 2);
      nrzi_en = 1'b0; stuff_n = 3'd3;
      nbits_m1 = 4'd3;
      // wire bits: 0 1 1 | 1 1 1 0(stuff) 1 0 0 0 0 0
      cln = 0;
      push_cell(1'b0); push_cell(1'b1); push_cell(1'b1);
      push_cell(1'b1); push_cell(1'b1); push_cell(1'b1); push_cell(1'b0);
      push_cell(1'b1); push_cell(1'b0); push_cell(1'b0); push_cell(1'b0); push_cell(1'b0);
      push_cell(1'b0);
      cl_d[cln] = 1'b0; cl_a[cln] = 1'b0; cln = cln + 1;
      cl_d[cln] = 1'b0; cl_a[cln] = 1'b0; cln = cln + 1;
      cl_d[cln] = 1'b1; cl_a[cln] = 1'b0; cln = cln + 1;
      c0 = cnt_se;
      fork
        begin clks(8); play(cellclks(1.0), 0); end
        begin
          // reset between the third and fourth wire bit (about 11 clocks after the edge)
          clks(8 + 1 + 11);
          coding_reset <= 1'b1; @(posedge clk); coding_reset <= 1'b0;
        end
        begin pkt_collect(10); end
      join
      clks(2);
      `CHECK(cnt_se == c0, "coding_reset: no stuff_err after the reset")
      `CHECK(cwn == 3 && cw[0] === 16'h000E && cw[1] === 16'h0007 && cw[2] === 16'h0000,
             "coding_reset: run counter restarted (words E, 7, 0)")
      if (!(cwn == 3 && cw[0] === 16'h000E && cw[1] === 16'h0007 && cw[2] === 16'h0000))
        $display("  detail: coding_reset got %0d words: %h %h %h", cwn, cw[0], cw[1], cw[2]);
    end

    //------------------------------------------------------------------ H: abort / soft_rst sweeps
    $display("[H] abort and soft_rst sweeps through frames and packets");
    for (R_i = 1; R_i <= 2; R_i = R_i + 1)
      for (kc = 0; kc <= 1; kc = kc + 1) begin
        tk_R = R_i;
        for (off = 0; off <= 175 * R_i; off = off + 2 + R_i) begin
          cfg_uart(8, 1, 1, 1, 16, 8, (off % 2));
          arm_pulse; clks(3);
          c0 = cnt_done;
          uart_cells(rnd(256), 0, 0);
          kcnt = -1;
          fork
            play(cellclks(1.0), 0);
            begin
              repeat (off) @(posedge clk);
              if (kc == 0) begin abort <= 1'b1; @(posedge clk); abort <= 1'b0; end
              else begin soft_rst <= 1'b1; @(posedge clk); soft_rst <= 1'b0; end
              clks(3);
              kbusy = busy; kcnt = cnt_done;
            end
          join
          clks(3);
          `CHECK(kbusy === 1'b0, "kill: busy low shortly after abort/soft_rst")
          `CHECK(cnt_done == kcnt, "kill: no done after the kill")
          `CHECK((cnt_done - c0) <= 1, "kill: at most one done")
          rx_uart(rnd(256), 1, 4, 0, 0);          // framer must be completely clean again
        end
        for (off = 0; off <= 185; off = off + 5) begin
          cfg_usb(6, 3);
          arm_pulse; clks(2);
          ub_clear; ub_byte(8'h80); ub_byte(rnd(256)); ub_byte(rnd(256));
          enc_pkt(6, 1, 1, -1);
          kcnt = -1;
          fork
            play(cellclks(1.0), 0);
            begin
              repeat (off) @(posedge clk);
              if (kc == 0) begin abort <= 1'b1; @(posedge clk); abort <= 1'b0; end
              else begin soft_rst <= 1'b1; @(posedge clk); soft_rst <= 1'b0; end
              clks(3);
              kbusy = busy; kcnt = cnt_done;
            end
          join
          clks(3);
          `CHECK(kbusy === 1'b0, "pkt kill: busy low shortly after abort/soft_rst")
          `CHECK(cnt_done == kcnt, "pkt kill: no done after the kill")
          pkt_test(2 + rnd(3), 1.0, 0);
        end
      end

    //------------------------------------------------------------------ I: arm while busy / arm with abort
    $display("[I] arm while busy, arm together with abort / soft_rst");
    tk_R = 2;
    cfg_uart(8, 1, 0, 1, 16, 8, 0);
    c0 = cnt_done; c1 = cnt_wv;
    arm_pulse; clks(2);
    uart_cells(16'h00C5, 0, 0);
    fork
      play(cellclks(1.0), 0);
      begin
        for (k_i = 0; k_i < 9; k_i = k_i + 1) begin
          clks(20 + rnd(30));
          // only while the frame is still outstanding (a later arm is a legitimate new arm)
          if (cnt_done == c0) begin
            @(posedge clk); arm <= 1'b1; @(posedge clk); arm <= 1'b0;
          end
        end
      end
      begin wait_done(3000); end
    join
    clks(600);
    `CHECK(cnt_done - c0 == 1 && cnt_wv - c1 == 1, "arm while busy: exactly one frame, no restart")
    `CHECK(busy === 1'b0, "arm while busy: disarmed at the end")
    `CHECK(wq[(wq_n + 4095) % 4096] === 16'h00C5, "arm while busy: word value")
    // arm and abort in the same cycle: abort wins
    @(posedge clk); arm <= 1'b1; abort <= 1'b1; @(posedge clk); arm <= 1'b0; abort <= 1'b0;
    clks(3);
    `CHECK(busy === 1'b0, "arm+abort same cycle: not armed")
    @(posedge clk); arm <= 1'b1; soft_rst <= 1'b1; @(posedge clk); arm <= 1'b0; soft_rst <= 1'b0;
    clks(3);
    `CHECK(busy === 1'b0, "arm+soft_rst same cycle: not armed")
    rx_uart(16'h0033, 1, 5, 0, 0);
    // abort in the cycle after the arm (never produces a done)
    c0 = cnt_done;
    @(posedge clk); arm <= 1'b1; @(posedge clk); arm <= 1'b0; abort <= 1'b1; @(posedge clk); abort <= 1'b0;
    clks(3);
    `CHECK(busy === 1'b0 && cnt_done == c0, "arm then abort next cycle: idle, no done")

    //------------------------------------------------------------------ J: timeouts
    $display("[J] timeout boundaries");
    tk_R = 1;
    cfg_uart(8, 1, 0, 1, 16, 8, 0);
    timeout = 16'd1;
    c0 = cnt_done; c1 = cnt_te;
    arm_pulse; t_a = $time;
    wait_done(50);
    `CHECK(!wd_to && wd_te === 1'b1, "timeout=1: fires")
    `CHECK(((wd_time - t_a) / 10) <= 6, "timeout=1: fires within a few clocks")
    `CHECK(cnt_done - c0 == 1 && cnt_te - c1 == 1, "timeout=1: one done, one timeout_err")
    tk_R = 3;
    arm_pulse; t_a = $time;
    wait_done(100);
    `CHECK(!wd_to && wd_te === 1'b1, "timeout=1 R=3: fires")
    `CHECK(((wd_time - t_a) / 10) <= 3 + 6, "timeout=1 R=3: fires within one tick")
    tk_R = 1;
    timeout = 16'hFFFF;
    arm_pulse; t_a = $time;
    wait_done(70000);
    `CHECK(!wd_to && wd_te === 1'b1, "timeout=65535: fires")
    `CHECK(((wd_time - t_a) / 10) >= 65534 && ((wd_time - t_a) / 10) <= 65540, "timeout=65535: duration")
    // false start does not restart the count, and hunting ticks only
    timeout = 16'd100;
    c1 = cnt_te;
    arm_pulse; t_a = $time;
    clks(60);
    dat_in <= 1'b0; clks(4); dat_in <= 1'b1;
    wait_done(400);
    `CHECK(!wd_to && wd_te === 1'b1, "timeout with false start: fires")
    `CHECK(((wd_time - t_a) / 10) >= 100 && ((wd_time - t_a) / 10) <= 100 + 16 + 4,
           "timeout with false start: count not restarted by the glitch")
    // timeout disabled while hunting
    timeout = 16'd50;
    arm_pulse; clks(30);
    timeout = 16'd0;
    c0 = cnt_done;
    clks(2000);
    `CHECK(cnt_done == c0 && busy === 1'b1, "timeout set to 0 while hunting: stays armed")
    @(posedge clk); abort <= 1'b1; @(posedge clk); abort <= 1'b0;
    clks(3);
    // periodic timeouts in auto mode; busy never drops
    tk_R = 2; timeout = 16'd20; auto_en = 1'b1;
    c0 = cnt_te; c1 = 0;
    for (k_i = 0; k_i < 400; k_i = k_i + 1) begin
      @(posedge clk);
      if (k_i > 5 && busy !== 1'b1) c1 = c1 + 1;
    end
    `CHECK(c1 == 0, "auto timeouts: busy never drops")
    `CHECK((cnt_te - c0) >= 8 && (cnt_te - c0) <= 11, "auto timeouts: about one per 41 clocks")
    auto_en = 1'b0; timeout = 16'd0;
    @(posedge clk); abort <= 1'b1; @(posedge clk); abort <= 1'b0;
    clks(3);

    //------------------------------------------------------------------ K: auto_en across a break
    $display("[K] auto_en across a break condition");
    tk_R = 1;
    cfg_uart(8, 1, 0, 1, 16, 8, 0);
    c0 = cnt_done; kc = wq_n; c1 = cnt_fe;
    auto_en = 1'b1;
    clks(4);
    uart_cells(16'h003C, 0, 0); play(cellclks(1.0), 0);
    clks(20);
    `CHECK(busy === 1'b1, "break: still armed after good frame")
    @(posedge clk); dat_in <= 1'b0; clks(30 * 16); dat_in <= 1'b1; clks(40);
    `CHECK(busy === 1'b1, "break: still armed after the break")
    uart_cells(16'h00A7, 0, 0); play(cellclks(1.0), 0);
    clks(40);
    `CHECK(cnt_done - c0 == 3, "break: exactly three done (good, break, good)")
    `CHECK(cnt_fe - c1 == 1, "break: exactly one frame_err")
    `CHECK(wq_n - kc == 3 && wq[kc % 4096] === 16'h003C && wq[(kc + 1) % 4096] === 16'h0000
           && wq[(kc + 2) % 4096] === 16'h00A7, "break: words 3C, 00, A7")
    auto_en = 1'b0;
    @(posedge clk); abort <= 1'b1; @(posedge clk); abort <= 1'b0;
    clks(3);

    //------------------------------------------------------------------ L: UART format matrix
    $display("[L] UART format matrix (0 stop bits, parity 3, bad second stop)");
    for (R_i = 1; R_i <= 2; R_i = R_i + 1)
      for (par_i = 0; par_i <= 3; par_i = par_i + 1)
        for (stop_i = 0; stop_i <= 2; stop_i = stop_i + 1)
          for (nb_i = 5; nb_i <= 16; nb_i = nb_i + 5) begin
            tk_R = R_i;
            if (nb_i <= NBMAX) begin
              cfg_uart(nb_i, rnd(2), par_i, stop_i, 16, 8, rnd(2));
              rx_uart(rnd(65536), 1, rnd(30), 0, 0);
              rx_uart(rnd(65536), 1, rnd(30), (par_i != 0), 0);          // parity error
              if (stop_i != 0) begin
                rx_uart(rnd(65536), 1, rnd(30), 0, 1);                   // first stop bad
                if (stop_i == 2) begin
                  rx_uart(rnd(65536), 1, rnd(30), 0, 2);                 // only the second stop bad
                  rx_uart(rnd(65536), 1, rnd(30), 1, 3);                 // everything wrong
                end
              end
            end
          end

    //------------------------------------------------------------------ M: sync mode
    $display("[M] sync mode strobe corner cases");
    tk_R = 2;
    cfg_default;
    async_mode = 1'b0;
    for (k_i = 0; k_i < 12; k_i = k_i + 1) begin
      // word size 1..NBMAX, msb/lsb alternate
      n = 1 + rnd(NBMAX);
      nbits_m1 = n - 1; lsb_first = k_i % 2; crc_en = 1'b0;
      dd = rnd(65536);
      c0 = cnt_done; c1 = cnt_wv;
      // strobe in the arm cycle (ignored), then one strobe per clock
      @(posedge clk); arm <= 1'b1; samp_strobe <= 1'b1; dat_in <= ~dd[0];
      @(posedge clk); arm <= 1'b0; dat_in <= lsb_first ? dd[0] : dd[n-1];
      for (j_i = 1; j_i < n; j_i = j_i + 1) begin
        @(posedge clk);
        dat_in <= lsb_first ? dd[j_i] : dd[n-1-j_i];
      end
      // keep strobing with garbage after the last bit: must be ignored
      for (j_i = 0; j_i < 5; j_i = j_i + 1) begin
        @(posedge clk);
        dat_in <= $random(seed);
      end
      samp_strobe <= 1'b0;
      clks(3);
      `CHECK(cnt_done - c0 == 1 && cnt_wv - c1 == 1, "sync: one word")
      `CHECK(wq[(wq_n + 4095) % 4096] === (dd & ((1 << n) - 1)), "sync: back-to-back strobes, value")
      if (wq[(wq_n + 4095) % 4096] !== (dd & ((1 << n) - 1)))
        $display("  detail: sync n=%0d lsb=%0d got %h expected %h", n, lsb_first, wq[(wq_n + 4095) % 4096], dd & ((1 << n) - 1));
      `CHECK(busy === 1'b0, "sync: disarmed after the word")
    end
    // sparse strobes with random spacing, crc_en
    crc_en = 1'b1;
    for (k_i = 0; k_i < 6; k_i = k_i + 1) begin
      n = 1 + rnd(NBMAX);
      nbits_m1 = n - 1; lsb_first = 1'b1;
      dd = rnd(65536);
      c0 = cnt_crc; c1 = cnt_done;
      arm_pulse; clks(1 + rnd(3));
      for (j_i = 0; j_i < n; j_i = j_i + 1) begin
        dat_in <= dd[j_i];
        clks(1 + rnd(4));
        samp_strobe <= 1'b1; @(posedge clk); samp_strobe <= 1'b0;
        clks(rnd(4));
      end
      clks(4);
      `CHECK(cnt_crc - c0 == n, "sync: one crc bit per sample")
      `CHECK(cnt_done - c1 == 1, "sync: one done")
      `CHECK(wq[(wq_n + 4095) % 4096] === (dd & ((1 << n) - 1)), "sync: sparse strobes, value")
    end
    crc_en = 1'b0;
    // abort mid word, then a clean word (no leftover bits)
    nbits_m1 = 4'd7; lsb_first = 1'b1;
    arm_pulse; clks(2);
    for (j_i = 0; j_i < 5; j_i = j_i + 1) begin
      dat_in <= 1'b1; samp_strobe <= 1'b1; @(posedge clk); samp_strobe <= 1'b0; clks(1);
    end
    @(posedge clk); abort <= 1'b1; @(posedge clk); abort <= 1'b0; clks(2);
    c0 = cnt_done;
    arm_pulse; clks(2);
    for (j_i = 0; j_i < 8; j_i = j_i + 1) begin
      dat_in <= (8'h42 >> j_i) & 1; clks(1);
      samp_strobe <= 1'b1; @(posedge clk); samp_strobe <= 1'b0; clks(1);
    end
    clks(4);
    `CHECK(cnt_done - c0 == 1 && wq[(wq_n + 4095) % 4096] === 16'h0042, "sync: clean word after an abort")
    dat_in <= 1'b1;
    async_mode = 1'b1;

    //------------------------------------------------------------------ N: asynchronous reset
    $display("[N] asynchronous reset in the middle of a frame");
    tk_R = 1;
    cfg_uart(8, 1, 1, 1, 16, 8, 0);
    arm_pulse; clks(2);
    uart_cells(16'h00F1, 0, 0);
    fork
      play(cellclks(1.0), 0);
      begin
        clks(75);
        #3 rst_n = 1'b0;
        #1;
        `CHECK(busy === 1'b0 && done === 1'b0 && word === {BUS_W{1'b0}}, "async reset: outputs cleared at once")
        clks(3);
        rst_n = 1'b1;
        clks(2);
        `CHECK(busy === 1'b0, "async reset: still disarmed after release")
      end
    join
    clks(10);
    rx_uart(16'h00B3, 1, 6, 0, 0);

    //------------------------------------------------------------------ O: arm vs. word completion
    $display("[O] packet arm versus word completion race sweep");
    tk_R = 1;
    for (d_i = 0; d_i <= 140; d_i = d_i + 1) begin
      cfg_usb(6, 3);
      ub_clear; ub_byte(8'h80); ub_byte(8'h12); ub_byte(8'h34); ub_byte(8'h56);
      enc_pkt(6, 1, 1, -1);
      exp_b[1] = 8'h12; exp_b[2] = 8'h34; exp_b[3] = 8'h56;
      c0 = cnt_fe; nwords = 0; col_eop = 1'b0;
      fork
        begin clks(6); play(cellclks(1.0), 0); end
        begin
          arm_pulse; wait_done(5000);
          `CHECK(!wd_to && wd_wv === 1'b1 && wd_word === 16'h0080, "race: sync word")
          clks(d_i);
          begin : coll
            reg stp;
            stp = 1'b0;
            while (!stp) begin
              arm_pulse;
              wait_done(5000);
              if (wd_to) begin stp = 1'b1; `CHECK(1'b0, "race: stuck waiting (arm/word race deadlock)") end
              else if (wd_eop) begin stp = 1'b1; col_eop = 1'b1; end
              else begin cw[nwords] = wd_word; nwords = nwords + 1; end
            end
          end
        end
      join
      clks(3);
      dropped = cnt_fe - c0;
      `CHECK(col_eop === 1'b1, "race: eop seen with done")
      `CHECK(nwords + dropped == 3, "race: every word is either delivered or reported dropped")
      for (j_i = 0; j_i < nwords; j_i = j_i + 1)
        `CHECK(cw[j_i] === exp_b[3 - nwords + 1 + j_i], "race: delivered words are the tail of the packet, in order")
    end

    //------------------------------------------------------------------ P: packet mode with majority
    $display("[P] packet mode with majority sampling");
    for (R_i = 1; R_i <= 3; R_i = R_i + 1)
      for (sk = 0; sk < 3; sk = sk + 1) begin
        tk_R = R_i;
        cfg_usb(6, 3);
        maj_en = 1'b1;
        for (k_i = 0; k_i < 3; k_i = k_i + 1)
          pkt_test(2 + rnd(5), (sk == 0) ? 1.0 : ((sk == 1) ? 1.01 : 0.99), 0);
      end
    cfg_usb(8, 1); maj_en = 1'b1; tk_R = 1;          // majority, samp_t = 1
    for (k_i = 0; k_i < 4; k_i = k_i + 1) pkt_test(3, 1.0, 0);

    //------------------------------------------------------------------ Q: skew on every transition
    $display("[Q] D+/D- skew on every cell of a packet");
    skew_all = 1'b1;
    for (R_i = 1; R_i <= 3; R_i = R_i + 1)
      for (sk = -2; sk <= 2; sk = sk + 1) begin
        tk_R = R_i;
        cfg_usb(6, 3);
        abort <= 1'b1; @(posedge clk); abort <= 1'b0; clks(2);          // isolate from a failure of the previous skew
        for (k_i = 0; k_i < 3; k_i = k_i + 1) pkt_test(2 + rnd(5), 1.0, sk);
        cfg_usb(8, 4);
        pkt_test(4, 1.0, sk);
      end
    skew_all = 1'b0;

    //------------------------------------------------------------------ R: SE0 on the bus while hunting
    $display("[R] SE0 while hunting is never a packet start");
    for (R_i = 1; R_i <= 2; R_i = R_i + 1) begin
      tk_R = R_i;
      cfg_usb(6, 3);
      arm_pulse; clks(5);
      c0 = cnt_done;
      // bus reset style SE0 of various lengths, aux following dat or lagging behind
      for (k_i = 0; k_i < 6; k_i = k_i + 1) begin
        @(posedge clk); dat_in <= 1'b0; aux_in <= 1'b0;
        clks(1 + k_i * 7);
        @(posedge clk); dat_in <= 1'b1; aux_in <= 1'b0;
        clks(10 + rnd(10));
      end
      // SE0 then dat back to idle with aux briefly high (SE1-like glitch), no packet
      @(posedge clk); dat_in <= 1'b0; aux_in <= 1'b0;
      clks(3);
      @(posedge clk); dat_in <= 1'b1; aux_in <= 1'b1;
      clks(2);
      @(posedge clk); dat_in <= 1'b1; aux_in <= 1'b0;
      clks(30);
      `CHECK(cnt_done == c0 && busy === 1'b1, "SE0 while hunting: no done, still armed")
      // a real packet is still received afterwards (framer still armed)
      abort <= 1'b1; @(posedge clk); abort <= 1'b0; clks(2);
      pkt_test(3, 1.0, 0);
    end

    //------------------------------------------------------------------ done
    clks(20);
    $display("tb_rx_framer_corner: %0d words, %0d done pulses, seed %0d", wq_n, cnt_done, seed0);
    `TB_SUMMARY
    $finish;
  end

  // watchdog
  initial begin
    #900000000;
    `CHECK(1'b0, "global watchdog expired")
    `TB_SUMMARY
    $finish;
  end

endmodule
