`timescale 1ns/1ps
//==============================================================================
// tb_rx_framer : self-checking unit test of rx_framer
//   * behavioural line generators only (no tx_framer):
//       - UART frame generator (bit time in clk cycles, data/parity/stop, glitches)
//       - USB low-speed packet generator (NRZI, bit stuffing, SYNC, SE0 EOP)
//       - samp_strobe / data generator for sync mode
//   * +seed=N overrides the default random seed
//==============================================================================
module tb_rx_framer;
  parameter BUS_W = 16;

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
  integer seed = 32'h1234_5678;
  integer seed0;
  function integer rnd;
    input integer n;
    begin
      rnd = ({$random(seed)}) % n;
    end
  endfunction

  // ------------------------------------------------------------ tick generator
  integer tk_R = 1;          // clk cycles per tick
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
  reg [BUS_W-1:0] wq [0:2047];
  integer wq_n = 0;
  reg crcq [0:2047];
  integer crcq_n = 0;
  reg busy_q = 1'b0, done_q = 1'b0;
  always @(posedge clk) begin
    busy_q <= busy;
    done_q <= done;
    if (rst_n) begin
      if (done)        cnt_done = cnt_done + 1;
      if (word_valid) begin
        cnt_wv = cnt_wv + 1;
        wq[wq_n % 2048] = word;
        wq_n = wq_n + 1;
      end
      if (parity_err)  cnt_pe = cnt_pe + 1;
      if (frame_err)   cnt_fe = cnt_fe + 1;
      if (stuff_err)   cnt_se = cnt_se + 1;
      if (timeout_err) cnt_te = cnt_te + 1;
      if (eop)         cnt_eop = cnt_eop + 1;
      if (crc_valid) begin
        crcq[crcq_n % 2048] = crc_bit;
        crcq_n = crcq_n + 1;
      end
      `CHECK(!(word_valid && !done), "word_valid without done")
      `CHECK(!(done && done_q), "done pulsed on consecutive cycles")
      `CHECK(!(done && !busy_q), "done without outstanding arm")
      `CHECK(!(done && busy && !auto_en), "busy still high together with done (non-auto)")
    end
  end

  // ------------------------------------------------------------ small helpers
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

  // ------------------------------------------------------------ UART generator
  integer g_nb = 8, g_par = 0, g_stop = 1;
  reg g_lsb = 1'b1, g_idle = 1'b1;
  real g_scale = 1.0;
  reg lv [0:63];
  integer lvn;

  task cfg_uart;
    input integer nb;
    input integer lsb;
    input integer par;
    input integer stops;
    input integer celln;
    input integer st;
    input integer maj;
    begin
      async_mode = 1'b1; pkt_mode = 1'b0;
      nbits_m1 = nb - 1; lsb_first = lsb; parity = par; stop_bits = stops; start_bit_en = 1'b1;
      cell_len_m1 = celln - 1; samp_t = st; maj_en = maj;
      resync_en = 1'b0; nrzi_en = 1'b0; stuff_n = 3'd0; se0_en = 1'b0;
      idle_lvl = 1'b1; crc_en = 1'b0; timeout = 16'd0; auto_en = 1'b0;
      g_nb = nb; g_lsb = lsb; g_par = par; g_stop = stops; g_idle = 1'b1; g_scale = 1.0;
      aux_in = 1'b0;
    end
  endtask

  task uart_build;
    input [15:0] d;
    input integer bad_par;
    input integer bad_stop;
    integer i, s;
    reg b, p;
    begin
      lvn = 0; p = 1'b0;
      lv[lvn] = ~g_idle; lvn = lvn + 1;
      for (i = 0; i < g_nb; i = i + 1) begin
        b = g_lsb ? d[i] : d[g_nb-1-i];
        lv[lvn] = b; lvn = lvn + 1;
        p = p ^ b;
      end
      if (g_par != 0) begin
        b = (g_par == 1) ? p : ~p;
        if (bad_par) b = ~b;
        lv[lvn] = b; lvn = lvn + 1;
      end
      for (s = 0; s < g_stop; s = s + 1) begin
        lv[lvn] = ((bad_stop != 0) && (s == 0)) ? ~g_idle : g_idle;
        lvn = lvn + 1;
      end
    end
  endtask

  // plays lv[] on dat_in; optional glitch (inverted level) inside cell gcell
  task uart_play;
    input integer gcell;
    input integer goff;
    input integer gw;
    integer i, nxt, prev, hold, cellv;
    real bt;
    begin
      cellv = cell_len_m1;
      cellv = cellv + 1;
      bt = tk_R * cellv * g_scale;
      prev = 0;
      @(posedge clk);
      for (i = 0; i < lvn; i = i + 1) begin
        nxt  = $rtoi((i + 1) * bt + 0.5);
        hold = nxt - prev;
        if (i == gcell) begin
          dat_in <= lv[i];  repeat (goff) @(posedge clk);
          dat_in <= ~lv[i]; repeat (gw) @(posedge clk);
          dat_in <= lv[i];  repeat (hold - goff - gw) @(posedge clk);
        end else begin
          dat_in <= lv[i];
          repeat (hold) @(posedge clk);
        end
        prev = nxt;
      end
      dat_in <= g_idle;
    end
  endtask

  // one complete UART reception test
  task uart_test;
    input [15:0] d;
    input integer bad_par;
    input integer bad_stop;
    input integer gap;
    input integer gcell;
    input integer goff;
    input integer gw;
    input integer do_arm;
    integer c_done, c_pe, c_fe, c_se, c_te, c_wv, maxc, cellv;
    reg [15:0] expw;
    begin
      c_done = cnt_done; c_pe = cnt_pe; c_fe = cnt_fe; c_se = cnt_se; c_te = cnt_te; c_wv = cnt_wv;
      cellv = cell_len_m1; cellv = cellv + 1;
      if (do_arm) begin
        arm_pulse;
        clks(2);
        `CHECK(busy === 1'b1, "uart: busy high after arm")
      end
      maxc = (g_nb + 6) * tk_R * cellv * 2 + gap + 300;
      uart_build(d, bad_par, bad_stop);
      fork
        begin clks(gap); uart_play(gcell, goff, gw); end
        begin wait_done(maxc); end
      join
      clks(2);
      expw = d & ((1 << g_nb) - 1);
      `CHECK(!wd_to, "uart: done seen")
      `CHECK(wd_wv === 1'b1, "uart: word_valid with done")
      `CHECK(wd_word === expw, "uart: received word")
      if (wd_word !== expw)
        $display("  detail: got %h expected %h (nb=%0d par=%0d stop=%0d lsb=%0d R=%0d cell=%0d scale=%f)",
                 wd_word, expw, g_nb, g_par, g_stop, g_lsb, tk_R, cellv, g_scale);
      `CHECK(wd_busy === 1'b0, "uart: busy low with done")
      `CHECK((cnt_done - c_done) == 1, "uart: exactly one done")
      `CHECK((cnt_wv - c_wv) == 1, "uart: exactly one word")
      `CHECK((cnt_pe - c_pe) == ((bad_par != 0 && g_par != 0) ? 1 : 0), "uart: parity_err count")
      `CHECK((cnt_fe - c_fe) == ((bad_stop != 0 && g_stop != 0) ? 1 : 0), "uart: frame_err count")
      `CHECK((cnt_se - c_se) == 0, "uart: no stuff_err")
      `CHECK((cnt_te - c_te) == 0, "uart: no timeout_err")
    end
  endtask

  // ------------------------------------------------------------ USB generator
  reg ub [0:1023];
  integer ubn;
  reg cl_d [0:2047];
  reg cl_a [0:2047];
  integer cln;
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

  task ub_bit;
    input b;
    begin
      ub[ubn] = b;
      ubn = ubn + 1;
    end
  endtask

  // stuff + NRZI encode ub[] into cells; stuff_err_at = index of the stuff event to corrupt (-1 none)
  task usb_cells;
    input integer stuff_err_at;
    input integer with_eop;
    integer i, run, sev;
    reg lvl;
    begin
      cln = 0; run = 0; sev = 0; lvl = 1'b1;
      for (i = 0; i < ubn; i = i + 1) begin
        if (!ub[i]) lvl = ~lvl;
        cl_d[cln] = lvl; cl_a[cln] = ~lvl; cln = cln + 1;
        if (ub[i]) run = run + 1; else run = 0;
        if (run == 6) begin
          if (sev != stuff_err_at) lvl = ~lvl;      // stuff bit 0 = transition
          cl_d[cln] = lvl; cl_a[cln] = ~lvl; cln = cln + 1;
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

  task usb_play;
    input real scale;
    integer i, nxt, prev, cellv;
    real bt;
    begin
      cellv = cell_len_m1; cellv = cellv + 1;
      bt = tk_R * cellv * scale;
      prev = 0;
      @(posedge clk);
      for (i = 0; i < cln; i = i + 1) begin
        dat_in <= cl_d[i]; aux_in <= cl_a[i];
        nxt = $rtoi((i + 1) * bt + 0.5);
        repeat (nxt - prev) @(posedge clk);
        prev = nxt;
      end
      dat_in <= 1'b1; aux_in <= 1'b0;
    end
  endtask

  task cfg_usb;
    input integer celln;
    input integer st;
    input integer crc;
    begin
      async_mode = 1'b1; pkt_mode = 1'b1;
      nbits_m1 = 4'd7; lsb_first = 1'b1; parity = 2'd0; stop_bits = 2'd0; start_bit_en = 1'b0;
      cell_len_m1 = celln - 1; samp_t = st; maj_en = 1'b0;
      resync_en = 1'b1; nrzi_en = 1'b1; stuff_n = 3'd6; se0_en = 1'b1;
      idle_lvl = 1'b1; crc_en = crc; timeout = 16'd0; auto_en = 1'b0;
      g_idle = 1'b1;
      dat_in = 1'b1; aux_in = 1'b0;
    end
  endtask

  // arm repeatedly until EOP (or max words / watchdog)
  task usb_collect;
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

  // random packet: SYNC, PID, payload with FF runs; checks every word
  task usb_packet_test;
    input real scale;
    input integer nbytes;
    input integer check_crc;
    integer i, c_eop, c_se, c_fe, c_crc, c_te, k, gap;
    reg [7:0] b;
    begin
      ub_clear;
      ub_byte(8'h80); exp_b[0] = 8'h80;
      for (i = 1; i <= nbytes; i = i + 1) begin
        k = rnd(6);
        if (k == 0) b = 8'hFF;
        else if (k == 1) b = 8'h00;
        else if (k == 2) b = 8'h7F;
        else b = rnd(256);
        exp_b[i] = b;
        ub_byte(b);
      end
      c_eop = cnt_eop; c_se = cnt_se; c_fe = cnt_fe; c_crc = crcq_n; c_te = cnt_te;
      gap = 6 + rnd(40);
      fork
        begin clks(gap); usb_cells(-1, 1); usb_play(scale); end
        begin usb_collect(nbytes + 6); end
      join
      clks(2);
      `CHECK(cwn == nbytes + 1, "usb: number of words (sync + bytes)")
      `CHECK(col_eop === 1'b1, "usb: packet ended with eop")
      `CHECK((cnt_eop - c_eop) == 1, "usb: one eop pulse")
      `CHECK((cnt_se - c_se) == 0, "usb: no stuff_err")
      `CHECK((cnt_fe - c_fe) == 0, "usb: no frame_err")
      `CHECK((cnt_te - c_te) == 0, "usb: no timeout")
      for (i = 0; i <= nbytes && i < cwn; i = i + 1) begin
        if (cw[i] !== {8'h00, exp_b[i]}) begin
          `CHECK(1'b0, "usb: word mismatch")
          $display("  detail: usb word %0d got %h expected %h scale=%f R=%0d", i, cw[i], exp_b[i], scale, tk_R);
        end
      end
      if (check_crc) begin
        `CHECK((crcq_n - c_crc) == ubn, "usb: crc bit count equals decoded data bits")
        for (i = 0; i < ubn; i = i + 1)
          if (crcq[(c_crc + i) % 2048] !== ub[i]) begin
            `CHECK(1'b0, "usb: crc bit stream mismatch")
          end
      end
    end
  endtask

  // ------------------------------------------------------------ sync mode
  task sync_test;
    input integer nb;
    input integer lsb;
    input [15:0] d;
    input integer crc;
    integer i, c_done, c_crc;
    reg b;
    reg [15:0] expw;
    begin
      async_mode = 1'b0; pkt_mode = 1'b0;
      nbits_m1 = nb - 1; lsb_first = lsb; crc_en = crc;
      c_done = cnt_done; c_crc = crcq_n;
      // strobes before the arm must be ignored
      dat_in = 1'b1;
      @(posedge clk); samp_strobe <= 1'b1; @(posedge clk); samp_strobe <= 1'b0; clks(2);
      arm_pulse;
      clks(2);
      expw = d & ((1 << nb) - 1);
      fork
        begin
          for (i = 0; i < nb; i = i + 1) begin
            b = lsb ? d[i] : d[nb-1-i];
            dat_in <= b;
            clks(2);
            samp_strobe <= 1'b1;
            clks(1);
            samp_strobe <= 1'b0;
            clks(1 + rnd(3));
          end
        end
        begin wait_done(2000); end
      join
      clks(2);
      `CHECK(!wd_to, "sync: done seen")
      `CHECK(wd_wv === 1'b1, "sync: word_valid with done")
      `CHECK(wd_word === expw, "sync: word value")
      if (wd_word !== expw) $display("  detail: sync got %h expected %h nb=%0d lsb=%0d", wd_word, expw, nb, lsb);
      `CHECK((cnt_done - c_done) == 1, "sync: exactly one done")
      if (crc) begin
        `CHECK((crcq_n - c_crc) == nb, "sync: crc bit count")
        for (i = 0; i < nb; i = i + 1) begin
          b = lsb ? d[i] : d[nb-1-i];
          if (crcq[(c_crc + i) % 2048] !== b) begin
            `CHECK(1'b0, "sync: crc bit stream mismatch")
          end
        end
      end
      dat_in = 1'b1;
    end
  endtask

  // ------------------------------------------------------------ test body
  integer R_i, k_i, j_i, fm, sc, n;
  integer c0_done, c0_te, c0_fe, c0_pe, c0_eop, c0_wv, c0_se;
  integer wq0;
  reg [15:0] dd;
  reg [15:0] expq [0:127];
  integer t_a;
  real rates [0:2];
  integer par_i, stop_i, lsb_i, nb_i, maj_i, cell_i;
  integer cells [0:7];
  integer samps [0:7];

  initial begin
    if (!$value$plusargs("seed=%d", seed)) seed = 32'h1234_5678;
    seed0 = seed;
    $display("tb_rx_framer: random seed = %0d", seed0);
    rates[0] = 1.0; rates[1] = 1.02; rates[2] = 0.98;

    rst_n = 1'b0;
    clks(5);
    rst_n = 1'b1;
    clks(5);

    //------------------------------------------------------------------ A: basic 8N1
    $display("[A] UART 8N1 basic, R = 1..3");
    for (R_i = 1; R_i <= 3; R_i = R_i + 1) begin
      tk_R = R_i;
      cfg_uart(8, 1, 0, 1, 16, 8, 0);
      uart_test(16'h00A5, 0, 0, 0, -1, 0, 0, 1);
      uart_test(16'h0000, 0, 0, 3, -1, 0, 0, 1);
      uart_test(16'h00FF, 0, 0, 7, -1, 0, 0, 1);
      for (k_i = 0; k_i < 6; k_i = k_i + 1)
        uart_test(rnd(256), 0, 0, rnd(60), -1, 0, 0, 1);
    end

    //------------------------------------------------------------------ B: formats
    $display("[B] UART formats: parity/stop/lsb/nbits");
    tk_R = 2;
    for (par_i = 0; par_i <= 2; par_i = par_i + 1)
      for (stop_i = 1; stop_i <= 2; stop_i = stop_i + 1)
        for (lsb_i = 0; lsb_i <= 1; lsb_i = lsb_i + 1) begin
          cfg_uart(8, lsb_i, par_i, stop_i, 16, 8, 0);
          for (k_i = 0; k_i < 3; k_i = k_i + 1)
            uart_test(rnd(256), 0, 0, rnd(40), -1, 0, 0, 1);
        end
    for (nb_i = 1; nb_i <= 16; nb_i = nb_i + 1)
      for (lsb_i = 0; lsb_i <= 1; lsb_i = lsb_i + 1) begin
        cfg_uart(nb_i, lsb_i, (nb_i % 3), 1 + (nb_i % 2), 16, 8, 0);
        uart_test(rnd(65536), 0, 0, rnd(20), -1, 0, 0, 1);
        uart_test(16'hFFFF, 0, 0, rnd(20), -1, 0, 0, 1);
      end

    //------------------------------------------------------------------ C: cell / sample settings
    $display("[C] UART at several cell lengths / sample points, single and majority");
    cells[0] = 4;  samps[0] = 2;
    cells[1] = 5;  samps[1] = 2;
    cells[2] = 6;  samps[2] = 3;
    cells[3] = 8;  samps[3] = 4;
    cells[4] = 10; samps[4] = 5;
    cells[5] = 16; samps[5] = 8;
    cells[6] = 32; samps[6] = 16;
    cells[7] = 7;  samps[7] = 3;
    for (R_i = 1; R_i <= 3; R_i = R_i + 2)
      for (cell_i = 0; cell_i < 8; cell_i = cell_i + 1)
        for (maj_i = 0; maj_i <= 1; maj_i = maj_i + 1) begin
          tk_R = R_i;
          cfg_uart(8, 1, 1, 1, cells[cell_i], samps[cell_i], maj_i);
          for (k_i = 0; k_i < 3; k_i = k_i + 1)
            uart_test(rnd(256), 0, 0, rnd(30), -1, 0, 0, 1);
        end

    //------------------------------------------------------------------ D: +-2 % bit-rate offset
    $display("[D] UART with +-2 percent bit rate offset");
    for (R_i = 1; R_i <= 3; R_i = R_i + 1)
      for (sc = 1; sc <= 2; sc = sc + 1)
        for (fm = 0; fm < 4; fm = fm + 1)
          for (maj_i = 0; maj_i <= 1; maj_i = maj_i + 1) begin
            tk_R = R_i;
            case (fm)
              0: cfg_uart(8, 1, 0, 1, 16, 8, maj_i);
              1: cfg_uart(8, 1, 1, 1, 16, 8, maj_i);
              2: cfg_uart(8, 0, 2, 1, 16, 8, maj_i);
              default: cfg_uart(8, 1, 0, 2, 16, 8, maj_i);
            endcase
            g_scale = rates[sc];
            for (k_i = 0; k_i < 4; k_i = k_i + 1)
              uart_test(rnd(256), 0, 0, rnd(50), -1, 0, 0, 1);
            uart_test(16'h0080, 0, 0, 5, -1, 0, 0, 1);
            uart_test(16'h007F, 0, 0, 5, -1, 0, 0, 1);
          end

    //------------------------------------------------------------------ E: parity / framing errors
    $display("[E] parity error and framing error");
    tk_R = 2;
    cfg_uart(8, 1, 1, 1, 16, 8, 0);
    uart_test(16'h00C3, 1, 0, 4, -1, 0, 0, 1);
    uart_test(16'h003C, 0, 0, 4, -1, 0, 0, 1);
    cfg_uart(8, 1, 2, 1, 16, 8, 0);
    uart_test(16'h0055, 1, 0, 4, -1, 0, 0, 1);
    uart_test(16'h00F0, 0, 0, 4, -1, 0, 0, 1);
    cfg_uart(8, 1, 0, 1, 16, 8, 0);
    uart_test(16'h0096, 0, 1, 4, -1, 0, 0, 1);
    uart_test(16'h0069, 0, 0, 4, -1, 0, 0, 1);       // recovers after the framing error
    uart_test(16'h0000, 0, 1, 4, -1, 0, 0, 1);       // break-like frame (all zero data, bad stop)
    uart_test(16'h00A5, 0, 0, 4, -1, 0, 0, 1);
    cfg_uart(8, 1, 1, 2, 16, 8, 0);
    uart_test(16'h00B2, 1, 1, 6, -1, 0, 0, 1);       // both errors at once
    uart_test(16'h004D, 0, 0, 6, -1, 0, 0, 1);

    //------------------------------------------------------------------ F: false start
    $display("[F] false start (glitch shorter than half a bit)");
    for (maj_i = 0; maj_i <= 1; maj_i = maj_i + 1)
      for (R_i = 1; R_i <= 3; R_i = R_i + 1) begin
        tk_R = R_i;
        cfg_uart(8, 1, 0, 1, 16, 8, maj_i);
        c0_done = cnt_done;
        arm_pulse;
        clks(10);
        // glitch about 0.3 bit long, twice
        dat_in <= 1'b0; clks(5 * tk_R);
        dat_in <= 1'b1; clks(40 * tk_R);
        `CHECK(cnt_done == c0_done, "false start: no done for a glitch")
        `CHECK(busy === 1'b1, "false start: still armed")
        dat_in <= 1'b0; clks(3 * tk_R + 1);
        dat_in <= 1'b1; clks(30 * tk_R);
        `CHECK(cnt_done == c0_done, "false start: no done for a second glitch")
        `CHECK(busy === 1'b1, "false start: still armed after second glitch")
        uart_test(rnd(256), 0, 0, 10, -1, 0, 0, 0);
      end

    //------------------------------------------------------------------ G: majority vote
    $display("[G] majority vote rejects a one-tick glitch at the sample point");
    for (R_i = 4; R_i <= 5; R_i = R_i + 1) begin
      tk_R = R_i;
      cfg_uart(8, 1, 0, 1, 16, 8, 1);
      for (k_i = 1; k_i <= 8; k_i = k_i + 1)
        uart_test(rnd(256), 0, 0, rnd(20), k_i, 8 * tk_R - tk_R / 2, tk_R, 1);
      cfg_uart(8, 0, 1, 1, 16, 8, 1);
      for (k_i = 1; k_i <= 8; k_i = k_i + 1)
        uart_test(rnd(256), 0, 0, rnd(20), k_i, 8 * tk_R - tk_R / 2, tk_R, 1);
      // glitch on the stop bit and on the parity bit as well
      uart_test(rnd(256), 0, 0, rnd(20), 9, 8 * tk_R - tk_R / 2, tk_R, 1);
      uart_test(rnd(256), 0, 0, rnd(20), 10, 8 * tk_R - tk_R / 2, tk_R, 1);
    end

    //------------------------------------------------------------------ H: timeout
    $display("[H] hunt timeout");
    for (R_i = 1; R_i <= 3; R_i = R_i + 1) begin
      tk_R = R_i;
      cfg_uart(8, 1, 0, 1, 16, 8, 0);
      timeout = 16'd200;
      c0_done = cnt_done; c0_te = cnt_te;
      arm_pulse;
      t_a = $time;
      wait_done(200 * tk_R * 3 + 100);
      `CHECK(!wd_to, "timeout: done seen")
      `CHECK(wd_te === 1'b1, "timeout: timeout_err with done")
      `CHECK(wd_wv === 1'b0, "timeout: no word")
      `CHECK(wd_busy === 1'b0, "timeout: disarmed")
      `CHECK((cnt_done - c0_done) == 1 && (cnt_te - c0_te) == 1, "timeout: one done / one timeout_err")
      `CHECK(((wd_time - t_a) / 10) >= (199 * tk_R) && ((wd_time - t_a) / 10) <= (200 * tk_R + 4),
             "timeout: duration close to timeout ticks")
      $display("  timeout R=%0d measured %0d clks (expect ~%0d)", tk_R, (wd_time - t_a) / 10, 200 * tk_R);
      clks(2000);
      `CHECK((cnt_done - c0_done) == 1, "timeout: no further done after disarm")
      // a frame that starts in time is not timed out while it is being received
      timeout = 16'd100;
      uart_test(rnd(256), 0, 0, 30 * tk_R, -1, 0, 0, 1);
      // frame arriving after the timeout: timeout first, frame ignored (not armed)
      timeout = 16'd40;
      c0_done = cnt_done; c0_te = cnt_te;
      arm_pulse;
      wait_done(40 * tk_R * 3 + 100);
      `CHECK(!wd_to && wd_te === 1'b1, "timeout 2: timeout seen")
      timeout = 16'd0;
    end

    //------------------------------------------------------------------ I: auto_en back-to-back
    $display("[I] auto_en, 60 back-to-back frames");
    for (sc = 0; sc < 3; sc = sc + 1) begin
      tk_R = 2;
      cfg_uart(8, 1, (sc == 1) ? 1 : 0, 1, 16, 8, (sc == 2));
      g_scale = (sc == 1) ? 1.01 : ((sc == 2) ? 0.99 : 1.0);
      wq0 = wq_n; c0_done = cnt_done; c0_pe = cnt_pe; c0_fe = cnt_fe; c0_se = cnt_se;
      auto_en = 1'b1;
      clks(4);
      `CHECK(busy === 1'b1, "auto: armed automatically")
      n = 60 + sc * 5;
      for (k_i = 0; k_i < n; k_i = k_i + 1) begin
        dd = rnd(256);
        expq[k_i] = dd;
        uart_build(dd, 0, 0);
        uart_play(-1, 0, 0);
        if (rnd(3) == 0) clks(rnd(30));
        `CHECK(busy === 1'b1, "auto: busy never drops between frames")
      end
      clks(20);
      `CHECK((wq_n - wq0) == n, "auto: number of words received")
      `CHECK((cnt_done - c0_done) == n, "auto: number of done pulses")
      for (k_i = 0; k_i < n; k_i = k_i + 1)
        if (wq[(wq0 + k_i) % 2048] !== expq[k_i]) begin
          `CHECK(1'b0, "auto: word mismatch")
          $display("  detail: auto word %0d got %h expected %h", k_i, wq[(wq0 + k_i) % 2048], expq[k_i]);
        end
      `CHECK((cnt_pe - c0_pe) == 0 && (cnt_fe - c0_fe) == 0 && (cnt_se - c0_se) == 0, "auto: no error pulses")
      // auto_en cleared while still hunting: the auto-arm is cancelled (no done)
      auto_en = 1'b0;
      clks(5);
      `CHECK(busy === 1'b0, "auto: auto_en cleared while hunting cancels the arm")
      `CHECK((cnt_done - c0_done) == n, "auto: cancel gives no done")
      clks(2 * 16 * tk_R);
      `CHECK(busy === 1'b0, "auto: stays idle after cancel")
      // auto_en cleared in the middle of a frame: the frame completes (word + done), no re-arm
      wq0 = wq_n; c0_done = cnt_done;
      auto_en = 1'b1;
      clks(4);
      `CHECK(busy === 1'b1, "auto: re-armed automatically")
      dd = rnd(256);
      uart_build(dd, 0, 0);
      fork
        uart_play(-1, 0, 0);
        begin
          clks(4 * 16 * tk_R);
          auto_en = 1'b0;
          clks(4);
          `CHECK(busy === 1'b1, "auto: frame in progress keeps busy after auto_en cleared")
        end
      join
      clks(20);
      `CHECK(busy === 1'b0, "auto: no re-arm after the frame in progress completed")
      `CHECK((cnt_done - c0_done) == 1, "auto: frame in progress finishes with one done")
      `CHECK((wq_n - wq0) == 1, "auto: frame in progress delivers its word")
      if (wq[wq0 % 2048] !== dd) begin
        `CHECK(1'b0, "auto: frame in progress word mismatch")
        $display("  detail: got %h expected %h", wq[wq0 % 2048], dd);
      end
    end

    //------------------------------------------------------------------ J: abort / soft reset
    $display("[J] abort and soft_rst in the middle of a frame");
    tk_R = 2;
    cfg_uart(8, 1, 0, 1, 16, 8, 0);
    c0_done = cnt_done;
    arm_pulse;
    clks(10);
    uart_build(16'h00A5, 0, 0);
    fork
      uart_play(-1, 0, 0);
      begin
        clks(5 * 16 * tk_R);
        abort <= 1'b1; @(posedge clk); abort <= 1'b0;
        clks(2);
        `CHECK(busy === 1'b0, "abort: busy low")
      end
    join
    clks(50);
    `CHECK(cnt_done == c0_done, "abort: no done after abort")
    uart_test(16'h003C, 0, 0, 10, -1, 0, 0, 1);
    arm_pulse;
    clks(10);
    uart_build(16'h00A5, 0, 0);
    fork
      uart_play(-1, 0, 0);
      begin
        clks(3 * 16 * tk_R);
        soft_rst <= 1'b1; @(posedge clk); soft_rst <= 1'b0;
        clks(2);
        `CHECK(busy === 1'b0, "soft_rst: busy low")
      end
    join
    clks(50);
    c0_done = cnt_done;
    uart_test(16'h00C3, 0, 0, 10, -1, 0, 0, 1);

    //------------------------------------------------------------------ K: hunting needs idle first
    $display("[K] arm while the line is low (break): wait for idle first");
    tk_R = 2;
    cfg_uart(8, 1, 0, 1, 16, 8, 0);
    dat_in <= 1'b0;
    clks(20);
    c0_done = cnt_done;
    arm_pulse;
    clks(6 * 16 * tk_R);
    `CHECK(cnt_done == c0_done, "break: no frame from a held-low line")
    `CHECK(busy === 1'b1, "break: still armed")
    dat_in <= 1'b1;
    clks(40);
    uart_test(16'h005A, 0, 0, 5, -1, 0, 0, 0);

    //------------------------------------------------------------------ L: inverted idle level
    $display("[L] idle level 0");
    tk_R = 2;
    cfg_uart(8, 1, 1, 1, 16, 8, 0);
    idle_lvl = 1'b0; g_idle = 1'b0; dat_in = 1'b0;
    clks(10);
    for (k_i = 0; k_i < 6; k_i = k_i + 1)
      uart_test(rnd(256), 0, 0, rnd(30), -1, 0, 0, 1);
    uart_test(rnd(256), 0, 1, rnd(30), -1, 0, 0, 1);
    idle_lvl = 1'b1; g_idle = 1'b1; dat_in = 1'b1;
    clks(10);

    //------------------------------------------------------------------ M: crc bit stream (UART)
    $display("[M] crc_valid/crc_bit stream");
    for (lsb_i = 0; lsb_i <= 1; lsb_i = lsb_i + 1) begin
      tk_R = 2;
      cfg_uart(8, lsb_i, 1, 1, 16, 8, 0);
      crc_en = 1'b1;
      dd = rnd(256);
      t_a = crcq_n;
      uart_test(dd, 0, 0, 5, -1, 0, 0, 1);
      `CHECK((crcq_n - t_a) == 8, "crc: eight crc bits per frame")
      for (k_i = 0; k_i < 8; k_i = k_i + 1)
        `CHECK(crcq[(t_a + k_i) % 2048] === (lsb_i ? dd[k_i] : dd[7 - k_i]), "crc: bit order")
      crc_en = 1'b0;
      t_a = crcq_n;
      uart_test(rnd(256), 0, 0, 5, -1, 0, 0, 1);
      `CHECK(crcq_n == t_a, "crc: no crc bits when crc_en = 0")
    end

    //------------------------------------------------------------------ N: USB packets
    $display("[N] USB packets (NRZI, stuffing, resync, EOP)");
    for (R_i = 1; R_i <= 3; R_i = R_i + 1)
      for (sc = 0; sc < 3; sc = sc + 1) begin
        tk_R = R_i;
        cfg_usb(6, 3, (sc == 0));
        for (k_i = 0; k_i < 6; k_i = k_i + 1)
          usb_packet_test((sc == 0) ? 1.0 : ((sc == 1) ? 1.015 : 0.985), 2 + rnd(7), (sc == 0));
        // all-ones payload (maximum stuffing)
        ub_clear; ub_byte(8'h80); ub_byte(8'hFF); ub_byte(8'hFF); ub_byte(8'hFF); ub_byte(8'hFF);
        c0_eop = cnt_eop; c0_se = cnt_se; c0_fe = cnt_fe;
        fork
          begin clks(7); usb_cells(-1, 1); usb_play((sc == 0) ? 1.0 : ((sc == 1) ? 1.015 : 0.985)); end
          begin usb_collect(10); end
        join
        `CHECK(cwn == 5 && col_eop === 1'b1, "usb ff: five words then eop")
        for (k_i = 1; k_i < 5; k_i = k_i + 1)
          `CHECK(cw[k_i] === 16'h00FF, "usb ff: payload 0xFF")
        `CHECK(cw[0] === 16'h0080, "usb ff: sync")
        `CHECK(cnt_se == c0_se && cnt_fe == c0_fe, "usb ff: no errors")
      end

    //------------------------------------------------------------------ O: stuff error
    $display("[O] stuff error injection");
    tk_R = 2;
    cfg_usb(6, 3, 0);
    ub_clear; ub_byte(8'h80); ub_byte(8'hFF); ub_byte(8'h3C); ub_byte(8'hFF); ub_byte(8'h12);
    c0_se = cnt_se; c0_eop = cnt_eop;
    fork
      begin clks(5); usb_cells(0, 1); usb_play(1.0); end
      begin usb_collect(10); end
    join
    `CHECK((cnt_se - c0_se) == 1, "stuff err: exactly one stuff_err pulse")
    `CHECK(cwn == 5 && col_eop === 1'b1, "stuff err: packet still decoded to eop")
    `CHECK(cw[1] === 16'h00FF && cw[2] === 16'h003C && cw[3] === 16'h00FF && cw[4] === 16'h0012,
           "stuff err: payload intact")
    // error on the second stuff event
    c0_se = cnt_se;
    fork
      begin clks(5); usb_cells(1, 1); usb_play(1.0); end
      begin usb_collect(10); end
    join
    `CHECK((cnt_se - c0_se) == 1, "stuff err 2: exactly one stuff_err pulse")
    `CHECK(cwn == 5 && col_eop === 1'b1, "stuff err 2: packet still decoded to eop")

    //------------------------------------------------------------------ P: mid-word EOP
    $display("[P] EOP in the middle of a word");
    for (R_i = 1; R_i <= 3; R_i = R_i + 1) begin
      tk_R = R_i;
      cfg_usb(6, 3, 0);
      ub_clear; ub_byte(8'h80); ub_byte(8'hA5); ub_bit(1'b1); ub_bit(1'b0); ub_bit(1'b1);
      c0_fe = cnt_fe; c0_eop = cnt_eop;
      fork
        begin clks(9); usb_cells(-1, 1); usb_play(1.0); end
        begin usb_collect(10); end
      join
      `CHECK(cwn == 2 && cw[0] === 16'h0080 && cw[1] === 16'h00A5, "mid eop: two full words first")
      `CHECK(col_eop === 1'b1 && wd_eop === 1'b1, "mid eop: eop with done")
      `CHECK(wd_fe === 1'b1 && wd_wv === 1'b0, "mid eop: frame_err and no word")
      `CHECK((cnt_fe - c0_fe) == 1 && (cnt_eop - c0_eop) == 1, "mid eop: one frame_err, one eop")
      // a full packet afterwards works (packet was closed)
      usb_packet_test(1.0, 3, 0);
    end

    //------------------------------------------------------------------ Q: word completing while not armed
    $display("[Q] word completes while not armed, EOP while not armed");
    tk_R = 2;
    cfg_usb(6, 3, 0);
    ub_clear; ub_byte(8'h80); ub_byte(8'h11); ub_byte(8'h22); ub_byte(8'h33);
    c0_fe = cnt_fe; c0_eop = cnt_eop; c0_done = cnt_done; c0_wv = cnt_wv;
    fork
      begin clks(6); usb_cells(-1, 1); usb_play(1.0); end
      begin
        arm_pulse;
        wait_done(5000);
        `CHECK(!wd_to && wd_wv && wd_word === 16'h0080, "unarmed: sync word received")
        // do not re-arm: 0x11 completes unarmed -> dropped + frame_err
        t_a = 0;
        while ((cnt_fe == c0_fe) && (t_a < 3000)) begin @(posedge clk); t_a = t_a + 1; end
        `CHECK(cnt_fe - c0_fe == 1, "unarmed: frame_err for the dropped word")
        arm_pulse;
        wait_done(5000);
        `CHECK(!wd_to && wd_wv && wd_word === 16'h0022, "unarmed: next word after re-arm is 0x22")
        arm_pulse;
        wait_done(5000);
        `CHECK(!wd_to && wd_wv && wd_word === 16'h0033, "unarmed: following word is 0x33")
        // now let the EOP arrive while not armed
        t_a = 0;
        while ((cnt_eop == c0_eop) && (t_a < 3000)) begin @(posedge clk); t_a = t_a + 1; end
        `CHECK((cnt_eop - c0_eop) == 1, "unarmed: eop pulses even when not armed")
      end
    join
    clks(10);
    `CHECK((cnt_done - c0_done) == 3, "unarmed: done only for armed words")
    `CHECK((cnt_fe - c0_fe) == 1, "unarmed: no other frame_err")
    // after that the framer must be hunting for a new packet and receive it
    usb_packet_test(1.0, 4, 0);

    //------------------------------------------------------------------ R: USB timeout
    $display("[R] packet-mode timeout");
    tk_R = 2;
    cfg_usb(6, 3, 0);
    timeout = 16'd150;
    c0_te = cnt_te;
    arm_pulse;
    wait_done(2000);
    `CHECK(!wd_to && wd_te === 1'b1, "usb timeout: timeout_err")
    `CHECK(cnt_te - c0_te == 1, "usb timeout: one pulse")
    timeout = 16'd0;

    //------------------------------------------------------------------ S: sync mode
    $display("[S] sync mode capture");
    tk_R = 2;
    cfg_uart(8, 0, 0, 1, 16, 8, 0);
    for (k_i = 0; k_i < 10; k_i = k_i + 1) begin
      sync_test(8, 0, rnd(256), 0);
      sync_test(12, 0, rnd(4096), 0);
    end
    for (k_i = 0; k_i < 4; k_i = k_i + 1) begin
      sync_test(8, 1, rnd(256), 1);
      sync_test(12, 1, rnd(4096), 1);
      sync_test(16, 0, rnd(65536), 1);
      sync_test(1, 0, rnd(2), 0);
    end
    // abort in the middle of a sync word, then a clean word
    arm_pulse;
    clks(3);
    samp_strobe <= 1'b1; @(posedge clk); samp_strobe <= 1'b0; clks(2);
    samp_strobe <= 1'b1; @(posedge clk); samp_strobe <= 1'b0; clks(2);
    abort <= 1'b1; @(posedge clk); abort <= 1'b0; clks(3);
    `CHECK(busy === 1'b0, "sync abort: busy low")
    sync_test(12, 0, 16'h0A5C, 0);

    //------------------------------------------------------------------ done
    clks(20);
    $display("tb_rx_framer: simulated %0d words, %0d done pulses, seed %0d", wq_n, cnt_done, seed0);
    `TB_SUMMARY
    $finish;
  end

  // watchdog
  initial begin
    #400000000;
    `CHECK(1'b0, "global watchdog expired")
    `TB_SUMMARY
    $finish;
  end

endmodule
