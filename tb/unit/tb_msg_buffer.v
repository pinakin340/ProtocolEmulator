`timescale 1ns/1ps
// Unit test for msg_buffer.
//  * directed tests with hard-coded expectations (reset state, fill/drain/wrap, overflow/overrun,
//    simultaneous push+pop, status layout, split clamp/readback/activation, flush, soft_rst, pulses)
//  * cycle-accurate scoreboard (queue model) running during ALL activity, plus constrained-random
//    traffic for 15 different splits including random flushes (with and without split change)
//  * second small instance (BUF_AW=3) for parameter sanity
module tb_msg_buffer;
  integer errors = 0;
  integer seed = 32'h5EED0B0F;
  `include "tb_utils.vh"

  localparam DEPTH = 16;

  reg         clk = 0, rst_n = 0, soft_rst = 0;
  reg         reg_sel = 0, reg_we = 0;
  reg  [7:0]  reg_addr = 0;
  reg  [15:0] reg_wdata = 0;
  wire [15:0] reg_rdata;
  reg         flush_tx = 0, flush_rx = 0, eng_tx_pop = 0, eng_rx_push = 0;
  reg  [15:0] eng_rx_data = 0;
  wire [15:0] eng_tx_data;
  wire        tx_empty, tx_full, rx_full, rx_empty;
  wire [4:0]  tx_count, rx_count;
  wire        tx_became_empty, rx_became_nonempty, rx_overrun, tx_overflow;

  msg_buffer #(.BUS_W(16), .BUF_AW(4)) dut (
    .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst),
    .reg_sel(reg_sel), .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata), .reg_rdata(reg_rdata),
    .flush_tx(flush_tx), .flush_rx(flush_rx),
    .eng_tx_pop(eng_tx_pop), .eng_tx_data(eng_tx_data), .tx_empty(tx_empty), .tx_full(tx_full),
    .eng_rx_push(eng_rx_push), .eng_rx_data(eng_rx_data), .rx_full(rx_full), .rx_empty(rx_empty),
    .tx_count(tx_count), .rx_count(rx_count),
    .tx_became_empty(tx_became_empty), .rx_became_nonempty(rx_became_nonempty),
    .rx_overrun(rx_overrun), .tx_overflow(tx_overflow));

  always #5 clk = ~clk;

  // ------------------------------------------------------------------ scoreboard model
  reg [15:0] txq [0:31];
  reg [15:0] rxq [0:31];
  integer txh = 0, txc = 0, rxh = 0, rxc = 0, sp_act = 8, sp_reg = 8;
  reg e_teo = 0, e_rne = 0, e_ovr = 0, e_tov = 0;
  reg checking = 0;

  function integer clampv(input [15:0] v);
    begin
      if (v == 0) clampv = 1; else if (v >= DEPTH) clampv = DEPTH - 1; else clampv = v;
    end
  endfunction

  reg m_hpush, m_hpop, splwr, txclr, rxclr, tfull, tempty, rfull, rempty, dtpush, dtpop, drpush, drpop;
  integer new_act;
  always @(posedge clk) begin
    if (!rst_n) begin
      txh = 0; txc = 0; rxh = 0; rxc = 0; sp_act = DEPTH/2; sp_reg = DEPTH/2;
      e_teo = 0; e_rne = 0; e_ovr = 0; e_tov = 0;
    end else begin
      m_hpush = reg_sel & reg_we & (reg_addr == 0);
      m_hpop  = reg_sel & ~reg_we & (reg_addr == 1);
      splwr   = reg_sel & reg_we & (reg_addr == 3);
      txclr = soft_rst | flush_tx;  rxclr = soft_rst | flush_rx;
      tfull = (txc == sp_act);          tempty = (txc == 0);
      rfull = (rxc == DEPTH - sp_act);  rempty = (rxc == 0);
      dtpush = m_hpush & ~tfull & ~txclr;      dtpop = eng_tx_pop & ~tempty & ~txclr;
      drpush = eng_rx_push & ~rfull & ~rxclr;  drpop = m_hpop & ~rempty & ~rxclr;
      e_tov = m_hpush & tfull & ~txclr;
      e_ovr = eng_rx_push & rfull & ~rxclr;
      e_teo = dtpop & ~dtpush & (txc == 1);
      e_rne = drpush & rempty;
      new_act = sp_act;
      if (flush_tx && flush_rx) new_act = sp_reg;
      if (splwr) sp_reg = clampv(reg_wdata);
      // TX
      if (txclr) begin txh = 0; txc = 0; end
      else begin
        if (dtpush) txq[(txh + txc) % 32] = reg_wdata;
        if (dtpop) txh = (txh + 1) % 32;
        txc = txc + dtpush - dtpop;
      end
      // RX
      if (rxclr) begin rxh = 0; rxc = 0; end
      else begin
        if (drpush) rxq[(rxh + rxc) % 32] = eng_rx_data;
        if (drpop) rxh = (rxh + 1) % 32;
        rxc = rxc + drpush - drpop;
      end
      sp_act = new_act;
    end
  end

  // coverage counters
  integer cv_txfull = 0, cv_rxfull = 0, cv_txe = 0, cv_rxe = 0, cv_tov = 0, cv_ovr = 0, cv_teo = 0, cv_rne = 0, cv_both = 0, cv_flush = 0;
  reg [15:0] ex_rd, ex_st;
  always @(negedge clk) if (checking) begin
    `CHECK(tx_count === txc[4:0], "tx_count == model")
    `CHECK(rx_count === rxc[4:0], "rx_count == model")
    `CHECK(tx_empty === (txc == 0), "tx_empty == model")
    `CHECK(tx_full === (txc == sp_act), "tx_full == model")
    `CHECK(rx_empty === (rxc == 0), "rx_empty == model")
    `CHECK(rx_full === (rxc == DEPTH - sp_act), "rx_full == model")
    `CHECK(eng_tx_data === (txc == 0 ? 16'h0 : txq[txh]), "eng_tx_data == model head (0 when empty)")
    `CHECK(tx_became_empty === e_teo, "tx_became_empty == model")
    `CHECK(rx_became_nonempty === e_rne, "rx_became_nonempty == model")
    `CHECK(rx_overrun === e_ovr, "rx_overrun == model")
    `CHECK(tx_overflow === e_tov, "tx_overflow == model")
    ex_st = {2'b0, (rxc == 0), (rxc == DEPTH - sp_act), (txc == 0), (txc == sp_act), rxc[4:0], txc[4:0]};
    ex_rd = 16'h0;
    if (reg_sel) case (reg_addr)
      1: ex_rd = (rxc == 0) ? 16'h0 : rxq[rxh];
      2: ex_rd = ex_st;
      3: ex_rd = sp_reg;
      default: ex_rd = 16'h0;
    endcase
    `CHECK(reg_rdata === ex_rd, "reg_rdata == model")
    if (tx_full) cv_txfull = cv_txfull + 1;
    if (rx_full) cv_rxfull = cv_rxfull + 1;
    if (tx_empty) cv_txe = cv_txe + 1;
    if (rx_empty) cv_rxe = cv_rxe + 1;
    if (tx_overflow) cv_tov = cv_tov + 1;
    if (rx_overrun) cv_ovr = cv_ovr + 1;
    if (tx_became_empty) cv_teo = cv_teo + 1;
    if (rx_became_nonempty) cv_rne = cv_rne + 1;
    if (flush_tx | flush_rx | soft_rst) cv_flush = cv_flush + 1;
    if (eng_tx_pop && reg_sel && reg_we && reg_addr == 0 && txc != 0 && txc != sp_act) cv_both = cv_both + 1;
  end

  // ------------------------------------------------------------------ directed-test helpers
  // All tasks start and end at 1 ns after a rising edge and leave every input idle.
  task idle_inputs;
    begin
      soft_rst = 0; reg_sel = 0; reg_we = 0; flush_tx = 0; flush_rx = 0; eng_tx_pop = 0; eng_rx_push = 0;
    end
  endtask
  task idle(input integer n);
    begin repeat (n) begin @(posedge clk); #1; idle_inputs; end end
  endtask
  task h_push(input [15:0] d);
    begin reg_sel = 1; reg_we = 1; reg_addr = 0; reg_wdata = d; @(posedge clk); #1; idle_inputs; end
  endtask
  task h_pop(output [15:0] d);
    begin reg_sel = 1; reg_we = 0; reg_addr = 1; #1; d = reg_rdata; @(posedge clk); #1; idle_inputs; end
  endtask
  task h_rd(input [7:0] a, output [15:0] d);
    begin reg_sel = 1; reg_we = 0; reg_addr = a; #1; d = reg_rdata; @(posedge clk); #1; idle_inputs; end
  endtask
  task h_wr(input [7:0] a, input [15:0] d);
    begin reg_sel = 1; reg_we = 1; reg_addr = a; reg_wdata = d; @(posedge clk); #1; idle_inputs; end
  endtask
  task e_pop(output [15:0] d);
    begin eng_tx_pop = 1; #1; d = eng_tx_data; @(posedge clk); #1; idle_inputs; end
  endtask
  task e_push(input [15:0] d);
    begin eng_rx_push = 1; eng_rx_data = d; @(posedge clk); #1; idle_inputs; end
  endtask
  task flush(input ftx, input frx);
    begin flush_tx = ftx; flush_rx = frx; @(posedge clk); #1; idle_inputs; end
  endtask
  task do_soft_rst;
    begin soft_rst = 1; @(posedge clk); #1; idle_inputs; end
  endtask
  // expected BUF_STATUS word from counts and split (independent of the model)
  function [15:0] st_word(input integer tc, input integer rc, input integer split);
    reg [4:0] a, b;
    begin
      a = tc; b = rc;
      st_word = {2'b00, (rc == 0), (rc == DEPTH - split), (tc == 0), (tc == split), b, a};
    end
  endfunction

  // set split S via the bus and apply it with a simultaneous flush; verify capacities
  task apply_split(input integer s, input integer expect_s);
    reg [15:0] d; integer k, tcap, rcap;
    begin
      h_wr(3, s);
      h_rd(3, d);
      `CHECK(d === expect_s, "BUF_SPLIT readback (clamped)")
      flush(1, 1);
      // measure TX capacity with host pushes
      tcap = 0;
      for (k = 0; k < 20; k = k + 1) begin
        h_push(16'hA000 + k);
        if (!tx_overflow) tcap = tcap + 1;
      end
      `CHECK(tcap === expect_s, "TX capacity == programmed split after double flush")
      `CHECK(tx_full === 1'b1 && tx_count === expect_s, "tx_full / tx_count at capacity")
      rcap = 0;
      for (k = 0; k < 20; k = k + 1) begin
        e_push(16'hB000 + k);
        if (!rx_overrun) rcap = rcap + 1;
      end
      `CHECK(rcap === DEPTH - expect_s, "RX capacity == DEPTH - split")
      flush(1, 1);
    end
  endtask

  // ------------------------------------------------------------------ random traffic
  function integer urand(input integer n);
    begin urand = ($random(seed) & 32'h7fffffff) % n; end
  endfunction
  function [15:0] pick_split;
    input integer dummy;
    integer r;
    begin
      r = urand(10);
      case (r)
        0: pick_split = 0;
        1: pick_split = 16;
        2: pick_split = 16'hFFFF;
        3: pick_split = 17 + urand(100);
        default: pick_split = 1 + urand(15);
      endcase
    end
  endfunction

  task rnd(input integer n, input integer ph, input integer pq, input integer pe, input integer pr, input integer pfl);
    integer c, r, u;
    begin
      for (c = 0; c < n; c = c + 1) begin
        idle_inputs;
        r = urand(100);
        reg_addr = urand(256); reg_wdata = $random(seed); eng_rx_data = $random(seed);
        if (r < ph)                    begin reg_sel = 1; reg_we = 1; reg_addr = 0; end
        else if (r < ph + pq)          begin reg_sel = 1; reg_we = 0; reg_addr = 1; end
        else if (r < ph + pq + 6)      begin reg_sel = 1; reg_we = 0; reg_addr = 2; end
        else if (r < ph + pq + 8)      begin reg_sel = 1; reg_we = 0; reg_addr = 3; end
        else if (r < ph + pq + 10)     begin reg_sel = 1; reg_we = 1; reg_addr = 3; reg_wdata = pick_split(0); end
        else if (r < ph + pq + 12)     begin reg_sel = 1; reg_we = urand(2); reg_addr = (urand(2) ? 8'd1 : 8'd2); end
        else if (r < ph + pq + 13)     begin reg_sel = 1; reg_we = urand(2); reg_addr = 4 + urand(252); end
        eng_tx_pop  = (urand(100) < pe);
        eng_rx_push = (urand(100) < pr);
        u = urand(1000);
        if (u < pfl)            flush_tx = 1;
        else if (u < 2*pfl)     flush_rx = 1;
        else if (u < 3*pfl)     begin flush_tx = 1; flush_rx = 1; end
        else if (u < 3*pfl + pfl/3) soft_rst = 1;
        else if (u < 3*pfl + pfl/3 + pfl/2) begin soft_rst = 1; flush_tx = 1; flush_rx = 1; end
        @(posedge clk); #1;
      end
      idle_inputs;
    end
  endtask

  // ------------------------------------------------------------------ second instance (BUF_AW = 3)
  reg         s_sel = 0, s_we = 0, s_pop = 0, s_push = 0, s_ftx = 0, s_frx = 0;
  reg  [7:0]  s_addr = 0;
  reg  [15:0] s_wd = 0, s_rxd = 0;
  wire [15:0] s_rd, s_txd;
  wire        s_te, s_tf, s_rf, s_re, s_tbe, s_rbn, s_ovr, s_tov;
  wire [3:0]  s_tc, s_rc;
  msg_buffer #(.BUS_W(16), .BUF_AW(3)) dut_s (
    .clk(clk), .rst_n(rst_n), .soft_rst(1'b0),
    .reg_sel(s_sel), .reg_we(s_we), .reg_addr(s_addr), .reg_wdata(s_wd), .reg_rdata(s_rd),
    .flush_tx(s_ftx), .flush_rx(s_frx),
    .eng_tx_pop(s_pop), .eng_tx_data(s_txd), .tx_empty(s_te), .tx_full(s_tf),
    .eng_rx_push(s_push), .eng_rx_data(s_rxd), .rx_full(s_rf), .rx_empty(s_re),
    .tx_count(s_tc), .rx_count(s_rc),
    .tx_became_empty(s_tbe), .rx_became_nonempty(s_rbn), .rx_overrun(s_ovr), .tx_overflow(s_tov));

  task s_idle; begin s_sel = 0; s_we = 0; s_pop = 0; s_push = 0; s_ftx = 0; s_frx = 0; end endtask
  task s_hpush(input [15:0] d);  begin s_sel = 1; s_we = 1; s_addr = 0; s_wd = d; @(posedge clk); #1; s_idle; end endtask
  task s_hpop(output [15:0] d);  begin s_sel = 1; s_we = 0; s_addr = 1; #1; d = s_rd; @(posedge clk); #1; s_idle; end endtask
  task s_epush(input [15:0] d);  begin s_push = 1; s_rxd = d; @(posedge clk); #1; s_idle; end endtask
  task s_epop(output [15:0] d);  begin s_pop = 1; #1; d = s_txd; @(posedge clk); #1; s_idle; end endtask

  // ------------------------------------------------------------------ main
  reg [15:0] d, d2;
  integer i, j, k, s;
  integer splits [0:14];
  initial begin
    if ($value$plusargs("seed=%d", seed)) ;
    $display("tb_msg_buffer seed=%0d", seed);
    splits[0]=8; splits[1]=1; splits[2]=15; splits[3]=2; splits[4]=14; splits[5]=5; splits[6]=11; splits[7]=3;
    splits[8]=13; splits[9]=7; splits[10]=9; splits[11]=4; splits[12]=12; splits[13]=6; splits[14]=10;
    #22 rst_n = 1;
    @(posedge clk); #1;
    checking = 1;

    // ---- reset state
    `CHECK(tx_empty && rx_empty && !tx_full && !rx_full && tx_count === 0 && rx_count === 0, "reset: both empty")
    `CHECK(tx_became_empty === 0 && rx_became_nonempty === 0 && rx_overrun === 0 && tx_overflow === 0, "reset: no pulses")
    h_rd(3, d);  `CHECK(d === 16'd8, "reset BUF_SPLIT = DEPTH/2")
    h_rd(2, d);  `CHECK(d === 16'h2800, "reset BUF_STATUS = tx_empty|rx_empty")
    h_rd(1, d);  `CHECK(d === 16'h0, "empty RX pop reads 0")
    h_rd(0, d);  `CHECK(d === 16'h0, "BUF_TXDATA reads 0")
    h_rd(8'h04, d); `CHECK(d === 16'h0, "unmapped offset reads 0")
    `CHECK(eng_tx_data === 16'h0, "empty head = 0")
    // reg_rdata must be 0 without reg_sel
    reg_addr = 2; #1; `CHECK(reg_rdata === 16'h0, "reg_rdata 0 without reg_sel")

    // ---- TX: fill with the host, check overflow, drain with the engine (3 wraps)
    for (j = 0; j < 3; j = j + 1) begin
      for (i = 0; i < 8; i = i + 1) begin
        h_push(16'h100 * (j + 1) + i);
        `CHECK(tx_overflow === 1'b0, "no overflow while room")
        `CHECK(tx_count === i + 1, "tx_count increments")
        `CHECK(eng_tx_data === 16'h100 * (j + 1), "head stays at first word")
      end
      `CHECK(tx_full === 1'b1 && tx_empty === 1'b0, "TX full after 8")
      h_rd(2, d); `CHECK(d === st_word(8, 0, 8), "status layout: tx full")
      `CHECK(d === 16'h2408, "status literal 0x2408 (tx_count 8, tx_full, rx_empty)")
      h_push(16'hDEAD);
      `CHECK(tx_overflow === 1'b1, "overflow pulse on 9th push")
      `CHECK(tx_count === 8, "overflowing word dropped")
      idle(1);
      `CHECK(tx_overflow === 1'b0, "overflow is a 1-cycle pulse")
      for (i = 0; i < 8; i = i + 1) begin
        e_pop(d);
        `CHECK(d === 16'h100 * (j + 1) + i, "TX FIFO order")
        `CHECK(tx_count === 7 - i, "tx_count decrements")
        `CHECK(tx_became_empty === (i == 7), "tx_became_empty only on the last pop")
        `CHECK(tx_full === 1'b0, "tx_full cleared by pop")
      end
      `CHECK(tx_empty === 1'b1, "TX empty again")
      idle(1);
      `CHECK(tx_became_empty === 1'b0, "became_empty is a 1-cycle pulse")
      e_pop(d); `CHECK(tx_count === 0 && tx_became_empty === 1'b0, "pop of empty TX ignored, no pulse")
    end

    // ---- RX: fill with the engine, check overrun, drain with the host (3 wraps)
    for (j = 0; j < 3; j = j + 1) begin
      for (i = 0; i < 8; i = i + 1) begin
        e_push(16'h200 * (j + 1) + i);
        `CHECK(rx_overrun === 1'b0, "no overrun while room")
        `CHECK(rx_count === i + 1, "rx_count increments")
        `CHECK(rx_became_nonempty === (i == 0), "rx_became_nonempty only on the first push")
      end
      `CHECK(rx_full === 1'b1, "RX full after 8")
      h_rd(2, d); `CHECK(d === st_word(0, 8, 8), "status layout: rx full")
      `CHECK(d === 16'h1900, "status literal 0x1900 (rx_count 8 at [9:5], rx_full, tx_empty)")
      e_push(16'hBEEF);
      `CHECK(rx_overrun === 1'b1 && rx_count === 8, "overrun pulse, word dropped")
      idle(1);
      `CHECK(rx_overrun === 1'b0, "overrun is a 1-cycle pulse")
      for (i = 0; i < 8; i = i + 1) begin
        h_rd(1, d2);                       // read has the side effect pop (done in h_rd)
        `CHECK(d2 === 16'h200 * (j + 1) + i, "RX FIFO order")
        `CHECK(rx_count === 7 - i, "rx_count decrements on host read")
      end
      `CHECK(rx_empty === 1'b1, "RX empty again")
      h_rd(1, d); `CHECK(d === 16'h0 && rx_count === 0, "pop of empty RX reads 0")
    end
    // status literal for a mixed state: 3 TX, 5 RX, split 8 -> rx_count[9:5]=5 tx_count[4:0]=3
    for (i = 0; i < 3; i = i + 1) h_push(i);
    for (i = 0; i < 5; i = i + 1) e_push(i);
    h_rd(2, d); `CHECK(d === 16'h00A3, "status 3 TX + 5 RX = 0x00A3")
    for (i = 0; i < 3; i = i + 1) e_pop(d2);
    for (i = 0; i < 5; i = i + 1) h_pop(d2);
    h_rd(2, d); `CHECK(d === 16'h2800, "status back to empty")

    // ---- simultaneous push+pop on the same region
    for (i = 0; i < 4; i = i + 1) h_push(16'h300 + i);        // TX count 4
    for (k = 0; k < 20; k = k + 1) begin
      // host push + engine pop in one cycle
      reg_sel = 1; reg_we = 1; reg_addr = 0; reg_wdata = 16'h400 + k; eng_tx_pop = 1; #1; d = eng_tx_data;
      @(posedge clk); #1; idle_inputs;
      `CHECK(tx_count === 4, "TX push+pop same cycle: count unchanged")
      `CHECK(tx_overflow === 1'b0 && tx_became_empty === 1'b0, "TX push+pop: no pulses")
      `CHECK(d === ((k < 4) ? 16'h300 + k : 16'h400 + k - 4), "TX push+pop: data order")
    end
    for (i = 0; i < 4; i = i + 1) e_pop(d);
    for (i = 0; i < 4; i = i + 1) e_push(16'h500 + i);        // RX count 4
    for (k = 0; k < 20; k = k + 1) begin
      reg_sel = 1; reg_we = 0; reg_addr = 1; eng_rx_push = 1; eng_rx_data = 16'h600 + k; #1; d = reg_rdata;
      @(posedge clk); #1; idle_inputs;
      `CHECK(rx_count === 4, "RX push+pop same cycle: count unchanged")
      `CHECK(rx_overrun === 1'b0 && rx_became_nonempty === 1'b0, "RX push+pop: no pulses")
      `CHECK(d === ((k < 4) ? 16'h500 + k : 16'h600 + k - 4), "RX push+pop: data order")
    end
    // count 1, push+pop: stays 1, no became_empty
    flush(1, 1);
    h_push(16'h77);
    reg_sel = 1; reg_we = 1; reg_addr = 0; reg_wdata = 16'h78; eng_tx_pop = 1; @(posedge clk); #1; idle_inputs;
    `CHECK(tx_count === 1 && tx_became_empty === 1'b0 && eng_tx_data === 16'h78, "count 1: push+pop leaves 1, no became_empty")
    // full TX + simultaneous host push + engine pop: push dropped (judged on pre-edge state), pop proceeds
    flush(1, 1);
    for (i = 0; i < 8; i = i + 1) h_push(16'h900 + i);
    reg_sel = 1; reg_we = 1; reg_addr = 0; reg_wdata = 16'hFFFF; eng_tx_pop = 1; @(posedge clk); #1; idle_inputs;
    `CHECK(tx_overflow === 1'b1 && tx_count === 7 && eng_tx_data === 16'h901, "full TX: push+pop -> overflow, pop proceeds")
    // empty RX + simultaneous host pop + engine push: pop ignored (reads 0), push accepted
    flush(1, 1);
    reg_sel = 1; reg_we = 0; reg_addr = 1; eng_rx_push = 1; eng_rx_data = 16'h1234; #1; d = reg_rdata;
    @(posedge clk); #1; idle_inputs;
    `CHECK(d === 16'h0 && rx_count === 1 && rx_became_nonempty === 1'b1, "empty RX: pop+push -> read 0, word kept, nonempty pulse")
    h_rd(1, d); `CHECK(d === 16'h1234, "word pushed during empty-pop survives")
    // full RX + simultaneous pop + push: push dropped (overrun)
    flush(1, 1);
    for (i = 0; i < 8; i = i + 1) e_push(16'hA00 + i);
    reg_sel = 1; reg_we = 0; reg_addr = 1; eng_rx_push = 1; eng_rx_data = 16'hEEEE; #1; d = reg_rdata;
    @(posedge clk); #1; idle_inputs;
    `CHECK(d === 16'hA00 && rx_overrun === 1'b1 && rx_count === 7, "full RX: pop+push -> overrun, pop proceeds")
    flush(1, 1);

    // ---- flush behaviour
    for (i = 0; i < 5; i = i + 1) h_push(16'hC00 + i);
    for (i = 0; i < 5; i = i + 1) e_push(16'hD00 + i);
    flush(1, 0);
    `CHECK(tx_count === 0 && rx_count === 5 && tx_became_empty === 1'b0, "flush_tx empties TX only (no became_empty pulse)")
    h_pop(d); `CHECK(d === 16'hD00, "RX data intact after flush_tx")
    for (i = 0; i < 3; i = i + 1) h_push(16'hC10 + i);
    flush(0, 1);
    `CHECK(tx_count === 3 && rx_count === 0, "flush_rx empties RX only")
    e_pop(d); `CHECK(d === 16'hC10, "TX data intact after flush_rx")
    // flush + simultaneous push in the same region: flush wins, no overflow
    reg_sel = 1; reg_we = 1; reg_addr = 0; reg_wdata = 16'h5555; flush_tx = 1; @(posedge clk); #1; idle_inputs;
    `CHECK(tx_count === 0, "flush wins over host push")
    // soft reset empties both and keeps the (active) split
    apply_split(5, 5);
    for (i = 0; i < 3; i = i + 1) h_push(i);
    for (i = 0; i < 4; i = i + 1) e_push(i);
    h_wr(3, 12);
    do_soft_rst;
    `CHECK(tx_count === 0 && rx_count === 0 && tx_empty && rx_empty, "soft_rst empties both")
    h_rd(3, d); `CHECK(d === 16'd12, "soft_rst keeps BUF_SPLIT register")
    k = 0; for (i = 0; i < 20; i = i + 1) begin h_push(i); if (!tx_overflow) k = k + 1; end
    `CHECK(k === 5, "soft_rst keeps the ACTIVE split (5), does not apply the programmed 12")
    k = 0; for (i = 0; i < 20; i = i + 1) begin e_push(i); if (!rx_overrun) k = k + 1; end
    `CHECK(k === 11, "soft_rst keeps RX capacity 11")
    // soft_rst together with both flushes DOES apply the programmed split (spec 8.2; GEN=0 case)
    soft_rst = 1; flush_tx = 1; flush_rx = 1; @(posedge clk); #1; idle_inputs;
    k = 0; for (i = 0; i < 20; i = i + 1) begin h_push(i); if (!tx_overflow) k = k + 1; end
    `CHECK(k === 12, "soft_rst + both flushes: programmed split 12 applied")
    flush(1, 1);                                              // applies 12 again
    k = 0; for (i = 0; i < 20; i = i + 1) begin h_push(i); if (!tx_overflow) k = k + 1; end
    `CHECK(k === 12, "double flush applies programmed split 12")
    // programmed split is NOT applied by a single flush / by writing alone
    h_wr(3, 3);
    flush(1, 0); flush(0, 1);
    k = 0; for (i = 0; i < 20; i = i + 1) begin h_push(i); if (!tx_overflow) k = k + 1; end
    `CHECK(k === 12, "single flushes do not apply the split")
    flush(1, 1);

    // ---- split programming: clamp, readback, activation, capacity (hard-coded expectations)
    apply_split(0, 1);
    apply_split(16, 15);
    apply_split(17, 15);
    apply_split(100, 15);
    apply_split(16'hFFFF, 15);
    apply_split(16'h8000, 15);
    for (s = 1; s < 16; s = s + 1) apply_split(s, s);
    apply_split(8, 8);
    // write to BUF_SPLIT while another split is active: reg readback is the programmed value
    h_wr(3, 3); h_rd(3, d); `CHECK(d === 16'd3, "BUF_SPLIT reads programmed value even if not active")
    flush(1, 1);
    h_rd(2, d); `CHECK(d === st_word(0, 0, 3), "status after split 3")
    h_wr(3, 8); flush(1, 1);

    // ---- data integrity with pointer wrap, separate TX/RX storage (no aliasing between regions)
    for (s = 1; s < 16; s = s + 3) begin
      h_wr(3, s); flush(1, 1);
      for (k = 0; k < 40; k = k + 1) begin
        for (i = 0; i < s; i = i + 1) h_push(16'h1000 + 16'h100 * s + k * 16 + i);
        for (i = 0; i < DEPTH - s; i = i + 1) e_push(16'h8000 + 16'h100 * s + k * 16 + i);
        for (i = 0; i < s; i = i + 1) begin
          e_pop(d); `CHECK(d === 16'h1000 + 16'h100 * s + k * 16 + i, "no-alias TX data")
        end
        for (i = 0; i < DEPTH - s; i = i + 1) begin
          h_pop(d); `CHECK(d === 16'h8000 + 16'h100 * s + k * 16 + i, "no-alias RX data")
        end
        // stagger pointers: a partial push/pop
        h_push(16'h1); e_pop(d2); e_push(16'h2); h_pop(d2);
        `CHECK(tx_count === 0 && rx_count === 0, "staggered back to empty")
      end
    end
    h_wr(3, 8); flush(1, 1);

    // ---- random traffic with the scoreboard, 15 splits
    for (s = 0; s < 15; s = s + 1) begin
      cv_txfull = 0; cv_rxfull = 0; cv_txe = 0; cv_rxe = 0; cv_tov = 0; cv_ovr = 0; cv_teo = 0; cv_rne = 0; cv_both = 0;
      h_wr(3, splits[s]); flush(1, 1);
      rnd(400, 55, 20, 5, 5, 0);        // TX fills, RX mostly empty
      rnd(400, 5, 2, 80, 90, 0);        // RX fills (overrun), TX drains
      rnd(400, 30, 30, 40, 40, 3);      // balanced, occasional flush / split change
      rnd(400, 40, 40, 45, 45, 0);      // near boundaries
      rnd(300, 60, 60, 70, 70, 4);      // heavy simultaneous traffic with flushes
      idle(2);
      `CHECK(cv_txfull > 0 && cv_rxfull > 0, "random: TX and RX full reached")
      `CHECK(cv_txe > 0 && cv_rxe > 0, "random: TX and RX empty reached")
      `CHECK(cv_tov > 0 && cv_ovr > 0, "random: overflow and overrun happened")
      `CHECK(cv_teo > 0 && cv_rne > 0, "random: became_empty / became_nonempty happened")
      `CHECK(cv_both > 0, "random: simultaneous push+pop happened")
    end
    `CHECK(cv_flush > 0, "random: flushes happened")
    // two more long phases at the default split
    h_wr(3, 8); flush(1, 1);
    rnd(3000, 35, 35, 40, 40, 2);
    idle(2);
    checking = 0;

    // ---- async reset mid-run: split back to 8, empty, pulses cleared
    h_wr(3, 2); flush(1, 1);
    for (i = 0; i < 2; i = i + 1) h_push(i);
    #2 rst_n = 0; #1;
    `CHECK(tx_count === 0 && rx_count === 0 && tx_empty === 1'b1, "async reset empties")
    #4 rst_n = 1;
    @(posedge clk); #1;
    h_rd(3, d); `CHECK(d === 16'd8, "async reset restores BUF_SPLIT = 8")
    k = 0; for (i = 0; i < 20; i = i + 1) begin h_push(i); if (!tx_overflow) k = k + 1; end
    `CHECK(k === 8, "async reset restores active split 8")
    flush(1, 1);

    // ---- second instance, BUF_AW = 3 (DEPTH 8): reset split 4
    s_idle;
    s_sel = 1; s_we = 0; s_addr = 3; #1; `CHECK(s_rd === 16'd4, "BUF_AW=3: reset split 4")
    @(posedge clk); #1; s_idle;
    for (i = 0; i < 6; i = i + 1) begin s_hpush(16'h40 + i); end
    `CHECK(s_tov === 1'b1 && s_tc === 4 && s_tf === 1'b1, "BUF_AW=3: TX overflow at 4 words")
    for (i = 0; i < 4; i = i + 1) begin s_epop(d); `CHECK(d === 16'h40 + i, "BUF_AW=3: TX order") end
    `CHECK(s_te === 1'b1 && s_tbe === 1'b1, "BUF_AW=3: TX empty after drain")
    for (i = 0; i < 6; i = i + 1) s_epush(16'h60 + i);
    `CHECK(s_ovr === 1'b1 && s_rc === 4 && s_rf === 1'b1, "BUF_AW=3: RX overrun at 4 words")
    for (i = 0; i < 4; i = i + 1) begin s_hpop(d); `CHECK(d === 16'h60 + i, "BUF_AW=3: RX order") end
    `CHECK(s_re === 1'b1, "BUF_AW=3: RX empty after drain")
    s_sel = 1; s_we = 1; s_addr = 3; s_wd = 16'd100; @(posedge clk); #1; s_idle;
    s_sel = 1; s_we = 0; s_addr = 3; #1; `CHECK(s_rd === 16'd7, "BUF_AW=3: clamp 100 -> 7")
    @(posedge clk); #1; s_idle;
    s_ftx = 1; s_frx = 1; @(posedge clk); #1; s_idle;
    for (i = 0; i < 10; i = i + 1) s_hpush(i);
    `CHECK(s_tc === 7, "BUF_AW=3: split 7 applied")
    for (i = 0; i < 10; i = i + 1) s_epush(i);
    `CHECK(s_rc === 1, "BUF_AW=3: RX capacity 1")

    `TB_SUMMARY
    $finish;
  end
endmodule
