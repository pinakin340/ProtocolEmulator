`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_baud_rate_gen : self-checking testbench for baud_rate_gen (V3), X16_PIN = 0
//
// Method
//   * A closed-form, cycle-exact reference model (see the always block "mon")
//     predicts x16_tick, baud_tick, baud_clk(_n), sclk, sample_en and shift_en
//     for every clock cycle after an enable, from R = 2*BRGr+1 and the active
//     CPOL/CPHA/BRGH.  It does not use any state of the DUT.  Let c0 be the
//     clk edge that writes EN = 1 and d the number of edges since c0; the
//     value visible at edge c0+d was registered at edge j = d-1:
//        tc(j)        = (j >= 1) && (j % R == 0)       n(j) = j / R
//        x16_tick(d)  = tc(j)
//        div_cnt(d)   = n(j) mod 16
//        baud_raw(d)  = BRGH ? div_cnt[1] : div_cnt[3]
//        baud_tick(d) = tc(j) && (div_cnt before the tc) == 7 (BRGH=0) / 1 mod 4 (BRGH=1)
//   * Independent measurements (x16 gap, baud_tick gap, baud_clk high/low run
//     length) are collected per run and compared with R, 16R/4R, 8R/2R.
//   * Directed tests: reset, register file read/write/priority, deferred BRGr,
//     latched CPOL/CPHA/BRGH, out-enable gating, EN=0 clearing, async reset,
//     plus a seeded random bus-operation test.
//
// Timing convention: stimulus is driven 1 ns after a rising clk edge and is
// sampled by the DUT at the next rising edge.  DUT outputs are sampled at the
// rising edge (i.e. the value registered by the previous edge).
// Random seed: fixed default, override with +seed=N.
// -----------------------------------------------------------------------------
module tb_baud_rate_gen;
    parameter BUS_W = 16;

    integer errors = 0;
`include "tb_utils.vh"

    // ------------------------------------------------------------ DUT hookup
    reg  clk = 1'b0;
    always #5 clk = ~clk;

    reg  rst_n;
    reg  wr_baud, rd_baud, wr_ctrl, rd_ctrl;
    reg  [BUS_W-1:0] bus_drv;
    reg  bus_oe;
    wire [BUS_W-1:0] bus;
    assign bus = bus_oe ? bus_drv : {BUS_W{1'bz}};
    wire [BUS_W-1:0] bus_rd;  wire bus_rd_oe;     // BRG V4: split ports, shared bus rebuilt here
    assign bus = bus_rd_oe ? bus_rd : {BUS_W{1'bz}};

    wire clk_x16, clk_x16_n, x16_tick, baud_clk, baud_clk_n, baud_tick, sclk;
    wire sample_en, shift_en;

    baud_rate_gen #(.BUS_W(BUS_W), .X16_PIN(0)) dut (
        .clk(clk), .rst_n(rst_n), .bus_in(bus), .bus_out(bus_rd), .bus_oe(bus_rd_oe),
        .wr_baud(wr_baud), .rd_baud(rd_baud), .wr_ctrl(wr_ctrl), .rd_ctrl(rd_ctrl),
        .clk_x16(clk_x16), .clk_x16_n(clk_x16_n), .x16_tick(x16_tick),
        .baud_clk(baud_clk), .baud_clk_n(baud_clk_n), .baud_tick(baud_tick),
        .sclk(sclk), .sample_en(sample_en), .shift_en(shift_en));

    // ------------------------------------------------------------ random seed
    integer seed;
    integer r;

    // ------------------------------------------------------------ monitor / model
    integer cyc = 0;                 // free running clk-edge counter
    integer m_cnt = 0;               // cycles compared against the model
    reg     m_on = 1'b0;             // model/checks active
    reg     rst_seen = 1'b0;         // reset has been released once
    integer m_R = 1;
    integer m_en_cyc = 0;            // cyc value of the edge that wrote EN = 1
    reg     m_brgh = 1'b0, m_cpol = 1'b0, m_cpha = 1'b0;
    reg     m_oe_baud = 1'b0, m_oe_sclk = 1'b0;

    integer d, j, nn, pre;
    reg     tc_j, rise_j, fall_j, raw, lead_j, trail_j;
    reg     e_x16, e_bt, e_smp, e_shf, e_bc, e_bcn, e_sclk;

    // measurement statistics
    integer st_x16_cnt, st_x16_last, st_x16_min, st_x16_max;
    integer st_bt_cnt,  st_bt_last,  st_bt_min,  st_bt_max;
    integer st_hi_n, st_hi_min, st_hi_max, st_lo_n, st_lo_min, st_lo_max;
    integer st_bc_edge, gap, runlen;
    reg     st_bc_prev;

    task stats_clear;
        begin
            st_x16_cnt = 0; st_x16_last = -1; st_x16_min = 1<<30; st_x16_max = 0;
            st_bt_cnt  = 0; st_bt_last  = -1; st_bt_min  = 1<<30; st_bt_max  = 0;
            st_hi_n = 0; st_hi_min = 1<<30; st_hi_max = 0;
            st_lo_n = 0; st_lo_min = 1<<30; st_lo_max = 0;
            st_bc_edge = m_en_cyc + 1; st_bc_prev = 1'b0;
        end
    endtask

    // restart the measurements in the middle of a run (e.g. after an out-enable change);
    // the first baud_clk level after the restart is partial and therefore not measured
    task stats_rearm;
        begin
            stats_clear;
            st_bc_edge = -1;
            st_bc_prev = baud_clk;
        end
    endtask

    task oe_change;
        input b; input s;
        begin
            m_oe_baud = b; m_oe_sclk = s;
            stats_rearm;
        end
    endtask

    always @(posedge clk) begin : mon
        cyc = cyc + 1;
        if (rst_seen && errors < 60) begin
            // X16_PIN = 0 : the debug clk_x16 pair is tied low
            `CHECK(clk_x16 === 1'b0 && clk_x16_n === 1'b0, "clk_x16/clk_x16_n must be 0 when X16_PIN=0")
            // the shared bus is released unless somebody reads or the tb drives it
            if (!bus_oe && !rd_baud && !rd_ctrl)
                `CHECK(bus === {BUS_W{1'bz}}, "bus must be high-Z when not read")
        end
        if (m_on && errors < 60) begin
            m_cnt = m_cnt + 1;
            d  = cyc - m_en_cyc;
            j  = d - 1;
            nn = j / m_R;
            tc_j = (j >= 1) && ((j % m_R) == 0);
            pre  = tc_j ? ((nn - 1) % 16) : 0;
            if (m_brgh) begin
                rise_j = tc_j && ((pre % 4) == 1);
                fall_j = tc_j && ((pre % 4) == 3);
                raw    = (nn >> 1) & 1;
            end else begin
                rise_j = tc_j && (pre == 7);
                fall_j = tc_j && (pre == 15);
                raw    = (nn >> 3) & 1;
            end
            lead_j  = rise_j;               // leading sclk edge = first edge leaving the CPOL idle level = baud_raw rise
            trail_j = fall_j;
            e_x16  = tc_j;
            e_bt   = rise_j;
            e_smp  = m_cpha ? trail_j : lead_j;
            e_shf  = m_cpha ? lead_j  : trail_j;
            e_bc   = m_oe_baud ? raw  : 1'b0;
            e_bcn  = m_oe_baud ? ~raw : 1'b0;
            e_sclk = m_oe_sclk ? (raw ^ m_cpol) : m_cpol;

            `CHECK(x16_tick   === e_x16,  "x16_tick vs model")
            `CHECK(baud_tick  === e_bt,   "baud_tick vs model")
            `CHECK(baud_clk   === e_bc,   "baud_clk vs model")
            `CHECK(baud_clk_n === e_bcn,  "baud_clk_n vs model")
            `CHECK(sclk       === e_sclk, "sclk vs model")
            `CHECK(sample_en  === e_smp,  "sample_en vs model")
            `CHECK(shift_en   === e_shf,  "shift_en vs model")
            // every baud_tick coincides with an x16_tick
            if (baud_tick === 1'b1)
                `CHECK(x16_tick === 1'b1, "baud_tick must coincide with x16_tick")

            // ---- independent measurements ----
            if (x16_tick === 1'b1) begin
                if (st_x16_last >= 0) begin
                    gap = cyc - st_x16_last;
                    if (gap < st_x16_min) st_x16_min = gap;
                    if (gap > st_x16_max) st_x16_max = gap;
                end
                st_x16_last = cyc; st_x16_cnt = st_x16_cnt + 1;
            end
            if (baud_tick === 1'b1) begin
                if (st_bt_last >= 0) begin
                    gap = cyc - st_bt_last;
                    if (gap < st_bt_min) st_bt_min = gap;
                    if (gap > st_bt_max) st_bt_max = gap;
                end
                st_bt_last = cyc; st_bt_cnt = st_bt_cnt + 1;
            end
            if (m_oe_baud && (baud_clk !== st_bc_prev)) begin
                runlen = cyc - st_bc_edge;          // length of the level that just ended (skipped when st_bc_edge < 0)
                if (st_bc_edge >= 0 && st_bc_prev) begin
                    st_hi_n = st_hi_n + 1;
                    if (runlen < st_hi_min) st_hi_min = runlen;
                    if (runlen > st_hi_max) st_hi_max = runlen;
                end
                if (st_bc_edge >= 0 && !st_bc_prev) begin
                    st_lo_n = st_lo_n + 1;
                    if (runlen < st_lo_min) st_lo_min = runlen;
                    if (runlen > st_lo_max) st_lo_max = runlen;
                end
                st_bc_edge = cyc; st_bc_prev = baud_clk;
            end
        end
    end

    // ------------------------------------------------------------ bus tasks
    // All tasks are entered 1 ns after a rising clk edge and return 1 ns after one.
    task do_wr;                       // is_ctrl=0: wr_baud, 1: wr_ctrl
        input is_ctrl; input [BUS_W-1:0] val;
        begin
            bus_drv = val; bus_oe = 1'b1;
            wr_baud = ~is_ctrl; wr_ctrl = is_ctrl;
            @(posedge clk); #1;
            wr_baud = 1'b0; wr_ctrl = 1'b0; bus_oe = 1'b0; bus_drv = {BUS_W{1'b0}};
        end
    endtask

    task do_wr_both;                  // mis-operation: wr_baud and wr_ctrl together
        input [BUS_W-1:0] val;
        begin
            bus_drv = val; bus_oe = 1'b1; wr_baud = 1'b1; wr_ctrl = 1'b1;
            @(posedge clk); #1;
            wr_baud = 1'b0; wr_ctrl = 1'b0; bus_oe = 1'b0; bus_drv = {BUS_W{1'b0}};
        end
    endtask

    task do_rd;
        input is_ctrl; output [BUS_W-1:0] val;
        begin
            rd_baud = ~is_ctrl; rd_ctrl = is_ctrl;
            #3; val = bus;
            @(posedge clk); #1;
            rd_baud = 1'b0; rd_ctrl = 1'b0;
        end
    endtask

    reg [BUS_W-1:0] rdv;

    task chk_baud;                    // read BRGr, compare
        input [BUS_W-1:0] exp; input [255:0] what;
        begin
            do_rd(1'b0, rdv);
            `CHECK(rdv === exp, what)
        end
    endtask

    task chk_ctrl;
        input [BUS_W-1:0] exp; input [255:0] what;
        begin
            do_rd(1'b1, rdv);
            `CHECK(rdv === exp, what)
        end
    endtask

    // drive a combination of write/read strobes with tb data and check the bus
    task wr_rd_combo;
        input wb; input wc; input rb; input rc; input [BUS_W-1:0] val;
        begin
            bus_drv = val; bus_oe = 1'b1;
            wr_baud = wb; wr_ctrl = wc; rd_baud = rb; rd_ctrl = rc;
            #3;
            `CHECK(bus === val, "write beats read: DUT must not drive the bus during a write")
            @(posedge clk); #1;
            wr_baud = 1'b0; wr_ctrl = 1'b0; rd_baud = 1'b0; rd_ctrl = 1'b0;
            bus_oe = 1'b0; bus_drv = {BUS_W{1'b0}};
        end
    endtask

    task idle;
        input integer n;
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) begin @(posedge clk); #1; end
        end
    endtask

    // all outputs quiet while EN = 0 ; sclk rests at the latched CPOL
    task check_idle;
        input exp_cpol; input integer n;
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) begin
                `CHECK(x16_tick === 1'b0,   "idle: x16_tick")
                `CHECK(baud_tick === 1'b0,  "idle: baud_tick")
                `CHECK(sample_en === 1'b0,  "idle: sample_en")
                `CHECK(shift_en === 1'b0,   "idle: shift_en")
                `CHECK(baud_clk === 1'b0,   "idle: baud_clk")
                `CHECK(baud_clk_n === 1'b0, "idle: baud_clk_n")
                `CHECK(sclk === exp_cpol,   "idle: sclk must rest at CPOL")
                @(posedge clk); #1;
            end
        end
    endtask

    // ------------------------------------------------------------ run helpers
    reg [6:0] ctrl_v;

    // start a run : BRGr then ctrl (EN=1 included), model armed one edge later
    task case_begin;
        input integer brgr; input cpol; input cpha; input brgh; input [2:0] oe;
        begin
            ctrl_v = {brgh, oe, cpha, cpol, 1'b1};
            do_wr(1'b0, brgr);              // BRGr
            do_wr(1'b1, {{(BUS_W-7){1'b0}}, ctrl_v});
            m_R = 2*brgr + 1;
            m_cpol = cpol; m_cpha = cpha; m_brgh = brgh;
            m_oe_baud = oe[1]; m_oe_sclk = oe[2];
            m_en_cyc = cyc;                 // cyc already counted the write edge
            stats_clear;
            m_on = 1'b1;
        end
    endtask

    task case_run;
        input integer n;
        begin
            repeat (n) @(posedge clk);
            #1;
        end
    endtask

    // stop the model, disable (EN=0, other bits kept), check quiet outputs
    task case_end;
        begin
            m_on = 1'b0;
            do_wr(1'b1, {{(BUS_W-7){1'b0}}, ctrl_v & 7'h7E});
            idle(2);
            check_idle(ctrl_v[1], 4);
        end
    endtask

    // compare measurements with the expected R / baud period
    task case_report;
        input integer exp_x16_cnt_min; input integer exp_bt_cnt_min;
        integer half, bper;
        begin
            half = m_brgh ? 2*m_R : 8*m_R;
            bper = 2*half;
            `CHECK(st_x16_cnt >= exp_x16_cnt_min, "too few x16_tick pulses")
            if (st_x16_cnt >= 2) begin
                `CHECK(st_x16_min == m_R && st_x16_max == m_R, "x16_tick period != R")
            end
            `CHECK(st_bt_cnt >= exp_bt_cnt_min, "too few baud_tick pulses")
            if (st_bt_cnt >= 2) begin
                `CHECK(st_bt_min == bper && st_bt_max == bper, "baud_tick period != 16R (BRGH=0) / 4R (BRGH=1)")
            end
            if (m_oe_baud) begin
                if (st_hi_n > 0) `CHECK(st_hi_min == half && st_hi_max == half, "baud_clk high time != half period")
                if (st_lo_n > 0) `CHECK(st_lo_min == half && st_lo_max == half, "baud_clk low time != half period")
            end else begin
                `CHECK(st_hi_n == 0 && st_lo_n == 0, "baud_clk must stay low when ctrl[4]=0")
            end
        end
    endtask

    // one complete case: ~2.5 baud periods
    task full_case;
        input integer brgr; input cpol; input cpha; input brgh; input [2:0] oe;
        integer half, bper;
        begin
            half = brgh ? 2*(2*brgr+1) : 8*(2*brgr+1);
            bper = 2*half;
            case_begin(brgr, cpol, cpha, brgh, oe);
            case_run(half + 2*bper + 6);
            case_report(2, 3);
            case_end;
        end
    endtask

    // ------------------------------------------------------------ directed tests
    integer i, k, b, pol, pha, hh, oe_i;
    reg [BUS_W-1:0] t_v, t_exp;
    reg [BUS_W-1:0] bvals [0:8];
    reg [BUS_W-1:0] cvals [0:5];
    integer brg_list [0:7];
    integer rnd_brgr, rnd_cycles;
    reg [6:0] rnd_ctrl;

    // random register-file test against a scoreboard
    reg [BUS_W-1:0] mb, mc, mexp, mval;
    reg wb, wc, rb, rc;
    task t_random_regs;
        input integer nops;
        integer q;
        begin
            mb = {BUS_W{1'b0}}; mc = {BUS_W{1'b0}};
            // start from a known disabled state
            do_wr(1'b1, 0); do_wr(1'b0, 0);
            for (q = 0; q < nops; q = q + 1) begin
                r  = $random(seed);
                wb = r[0] & r[1];  wc = r[2] & r[3];
                rb = r[4] & r[5];  rc = r[6] & r[7];
                r  = $random(seed);
                mval = r[BUS_W-1:0];
                bus_drv = mval; bus_oe = wb | wc;
                wr_baud = wb; wr_ctrl = wc; rd_baud = rb; rd_ctrl = rc;
                #3;
                if (wb | wc)  mexp = mval;
                else if (rb)  mexp = mb;
                else if (rc)  mexp = mc;
                else          mexp = {BUS_W{1'bz}};
                `CHECK(bus === mexp, "random reg test: bus value")
                @(posedge clk); #1;
                if (wb & ~wc) mb = {{(BUS_W-(BUS_W-1)){1'b0}}, mval[BUS_W-2:0]};
                if (wc & ~wb) mc = {{(BUS_W-7){1'b0}}, mval[6:0]};
                wr_baud = 0; wr_ctrl = 0; rd_baud = 0; rd_ctrl = 0; bus_oe = 0;
            end
            chk_baud(mb, "random reg test: final BRGr");
            chk_ctrl(mc, "random reg test: final ctrl");
            do_wr(1'b1, 0);               // leave disabled
            idle(3);
        end
    endtask

    initial begin
        seed = 32'h0BAD_5EED;
        if ($value$plusargs("seed=%d", seed)) ;
        $display("tb_baud_rate_gen: random seed = %0d", seed);

        rst_n = 1'b0; wr_baud = 0; rd_baud = 0; wr_ctrl = 0; rd_ctrl = 0;
        bus_oe = 1'b0; bus_drv = {BUS_W{1'b0}};
        stats_clear;
        brg_list[0] = 0; brg_list[1] = 1; brg_list[2] = 2; brg_list[3] = 3;
        brg_list[4] = 5; brg_list[5] = 7; brg_list[6] = 12; brg_list[7] = 31;

        // ======== T1 : reset state ========
        repeat (4) @(posedge clk); #1;
        `CHECK(x16_tick === 1'b0 && baud_tick === 1'b0 && sample_en === 1'b0 && shift_en === 1'b0, "reset: strobes low")
        `CHECK(baud_clk === 1'b0 && baud_clk_n === 1'b0 && clk_x16 === 1'b0 && clk_x16_n === 1'b0, "reset: clock outputs low")
        `CHECK(sclk === 1'b0, "reset: sclk idles low")
        `CHECK(bus === {BUS_W{1'bz}}, "reset: bus is high-Z")
        chk_baud(16'h0000, "reset: BRGr reads 0");
        chk_ctrl(16'h0000, "reset: ctrl reads 0");
        rst_n = 1'b1; #1; rst_seen = 1'b1;
        idle(3);
        chk_baud(16'h0000, "after reset release: BRGr reads 0");
        chk_ctrl(16'h0000, "after reset release: ctrl reads 0");
        check_idle(1'b0, 10);

        // ======== T2 : BRGr / ctrl register read-write ========
        bvals[0] = 16'h0000; bvals[1] = 16'h0001; bvals[2] = 16'h7FFF; bvals[3] = 16'h5555;
        bvals[4] = 16'h2AAA; bvals[5] = 16'h1234; bvals[6] = 16'h8000; bvals[7] = 16'hFFFF;
        bvals[8] = 16'hA5A5;
        for (i = 0; i < 9; i = i + 1) begin
            do_wr(1'b0, bvals[i]);
            t_exp = bvals[i] & 16'h7FFF;                       // BRGr is BUS_W-1 bits, zero-extended
            chk_baud(t_exp, "BRGr write/read-back (zero extended)");
            idle(1);
            chk_baud(t_exp, "BRGr value stable");
            do_wr(1'b0, ~bvals[i]);                            // overwrite with the complement
            chk_baud(~bvals[i] & 16'h7FFF, "BRGr overwrite");
        end
        do_wr(1'b0, 16'h1357);
        cvals[0] = 16'h0000; cvals[1] = 16'h007E; cvals[2] = 16'h002A;
        cvals[3] = 16'h0054; cvals[4] = 16'h0040; cvals[5] = 16'hFF80;
        for (i = 0; i < 6; i = i + 1) begin
            do_wr(1'b1, cvals[i]);                             // EN (bit 0) is 0 in all of these
            chk_ctrl(cvals[i] & 16'h007F, "ctrl write/read-back (7 bits)");
            chk_baud(16'h1357, "ctrl write must not change BRGr");
        end
        do_wr(1'b1, 16'hFFFE);
        chk_ctrl(16'h007E, "ctrl keeps only 7 bits");
        do_wr(1'b1, 16'h0000);
        do_wr(1'b0, 16'h0000);
        idle(2);
        `CHECK(bus === {BUS_W{1'bz}}, "bus is high-Z when idle")

        // ======== T3 : access priority ========
        do_wr(1'b0, 16'h0123); do_wr(1'b1, 16'h002A);
        wr_rd_combo(1, 0, 1, 0, 16'h0555);      // wr_baud + rd_baud
        chk_baud(16'h0555, "wr_baud+rd_baud : write wins");
        wr_rd_combo(1, 0, 0, 1, 16'h0444);      // wr_baud + rd_ctrl
        chk_baud(16'h0444, "wr_baud+rd_ctrl : write wins");
        chk_ctrl(16'h002A, "wr_baud+rd_ctrl : ctrl untouched");
        wr_rd_combo(0, 1, 0, 1, 16'h0014);      // wr_ctrl + rd_ctrl
        chk_ctrl(16'h0014, "wr_ctrl+rd_ctrl : write wins");
        wr_rd_combo(0, 1, 1, 0, 16'h0016);      // wr_ctrl + rd_baud
        chk_ctrl(16'h0016, "wr_ctrl+rd_baud : write wins");
        chk_baud(16'h0444, "wr_ctrl+rd_baud : BRGr untouched");
        wr_rd_combo(1, 1, 1, 1, 16'h0066);      // everything at once: ignored, bus is the tb's
        chk_baud(16'h0444, "wr_baud+wr_ctrl+rd : BRGr unchanged");
        chk_ctrl(16'h0016, "wr_baud+wr_ctrl+rd : ctrl unchanged");
        // read priority : rd_baud beats rd_ctrl
        do_wr(1'b0, 16'h1234); do_wr(1'b1, 16'h002A);
        rd_baud = 1; rd_ctrl = 1; #3;
        `CHECK(bus === 16'h1234, "rd_baud beats rd_ctrl")
        @(posedge clk); #1; rd_baud = 0; rd_ctrl = 0;
        rd_ctrl = 1; #3;
        `CHECK(bus === 16'h002A, "rd_ctrl alone returns ctrl")
        @(posedge clk); #1; rd_ctrl = 0;
        // simultaneous wr_baud + wr_ctrl : both ignored
        do_wr_both(16'h0F0F);
        chk_baud(16'h1234, "simultaneous write: BRGr unchanged");
        chk_ctrl(16'h002A, "simultaneous write: ctrl unchanged");
        do_wr_both(16'h0000);
        chk_baud(16'h1234, "simultaneous write (0): BRGr unchanged");
        chk_ctrl(16'h002A, "simultaneous write (0): ctrl unchanged");
        // an ignored write must not change the latched CPOL either (sclk idle level follows CPOL=1 of 0x2A..)
        do_wr(1'b1, 16'h0000);
        `CHECK(sclk === 1'b0, "sclk idle low for CPOL=0")
        do_wr_both(16'h0002);                   // would set CPOL=1 if it were accepted
        idle(1);
        `CHECK(sclk === 1'b0, "ignored simultaneous write must not change CPOL")
        do_wr(1'b1, 16'h0002);                  // real write: CPOL=1, EN=0
        idle(1);
        `CHECK(sclk === 1'b1, "sclk idles at CPOL=1 while EN=0")
        do_wr(1'b1, 16'h0000);
        idle(1);
        `CHECK(sclk === 1'b0, "sclk idles at CPOL=0 while EN=0")
        do_wr(1'b0, 16'h0000);

        // ======== T4 : random register traffic ========
        t_random_regs(3000);

        // ======== T5 : tick / clock sweep, all CPOL/CPHA, BRGH 0/1 ========
        for (k = 0; k < 8; k = k + 1)
            for (hh = 0; hh < 2; hh = hh + 1)
                for (pol = 0; pol < 2; pol = pol + 1)
                    for (pha = 0; pha < 2; pha = pha + 1)
                        full_case(brg_list[k], pol[0], pha[0], hh[0], 3'b111);

        // ======== T6 : out-enable gating (all 8 combinations, both BRGH, both CPOL) ========
        for (oe_i = 0; oe_i < 8; oe_i = oe_i + 1)
            for (hh = 0; hh < 2; hh = hh + 1)
                for (pol = 0; pol < 2; pol = pol + 1)
                    full_case(2, pol[0], oe_i[0] ^ pol[0], hh[0], oe_i[2:0]);

        // ======== T7 : large BRGr (long counters, MSB boundary) ========
        full_case(100, 1'b0, 1'b0, 1'b1, 3'b111);
        full_case(100, 1'b1, 1'b1, 1'b0, 3'b111);
        case_begin(16'h4000, 1'b0, 1'b0, 1'b0, 3'b111);   // R = 32769
        case_run(2*32769 + 10);
        case_report(2, 0);
        case_end;
        case_begin(16'h7FFF, 1'b0, 1'b0, 1'b0, 3'b111);   // R = 65535 (max)
        case_run(2*65535 + 10);
        case_report(2, 0);
        case_end;

        // ======== T8 : BRGr only takes effect at the next enable ========
        case_begin(2, 1'b0, 1'b0, 1'b0, 3'b111);          // R = 5
        case_run(200);
        do_wr(1'b0, 6);                                   // new BRGr while running
        chk_baud(6, "BRGr read-back while running");
        case_run(400);                                    // R still 5 (model unchanged)
        case_report(2, 3);
        m_on = 1'b0;
        do_wr(1'b1, 16'h0000);                            // EN = 0
        idle(2);
        check_idle(1'b0, 3);
        ctrl_v = 7'b0111001;                              // same ctrl as before; BRGr (=6) is NOT rewritten
        do_wr(1'b1, {{(BUS_W-7){1'b0}}, ctrl_v});
        m_R = 13; m_cpol = 0; m_cpha = 0; m_brgh = 0; m_oe_baud = 1; m_oe_sclk = 1;
        m_en_cyc = cyc; stats_clear; m_on = 1'b1;         // now R = 13
        case_run(8*13 + 2*16*13 + 6);
        case_report(2, 3);
        case_end;

        // ======== T9 : ctrl write while running: CPOL/CPHA/BRGH latched, out enables live ========
        case_begin(2, 1'b0, 1'b1, 1'b0, 3'b111);          // R=5, CPOL=0 CPHA=1 BRGH=0, outs on
        case_run(100);
        do_wr(1'b1, 16'h007F);                            // CPOL=1 CPHA=1 BRGH=1 written while EN=1
        chk_ctrl(16'h007F, "ctrl reads back as written while running");
        case_run(200);                                    // model keeps CPOL=0 CPHA=1 BRGH=0
        case_report(2, 3);
        do_wr(1'b1, 16'h0047);                            // BRGH=1 CPOL/CPHA=1, all out enables off
        oe_change(1'b0, 1'b0);
        chk_ctrl(16'h0047, "ctrl reads back as written (2)");
        case_run(200);                                    // baud_clk/sclk dead, strobes keep going
        case_report(2, 2);
        do_wr(1'b1, 16'h003D);                            // CPOL/CPHA/BRGH = 0/1/0 again, outs on
        oe_change(1'b1, 1'b1);
        case_run(100);
        do_wr_both(16'h0000);                             // ignored while running
        chk_ctrl(16'h003D, "ignored simultaneous write while running: ctrl");
        case_run(100);
        do_wr(1'b0, 16'h0000);                            // BRGr := 0 while running (deferred)
        do_wr_both(16'h0001);
        chk_baud(16'h0000, "ignored simultaneous write while running: BRGr");
        case_run(300);
        case_report(2, 3);
        m_on = 1'b0;
        // the disabling write latches the new CPOL / CPHA / BRGH
        do_wr(1'b1, 16'h0046);                            // EN=0, CPOL=1, CPHA=1, BRGH=1
        idle(2);
        check_idle(1'b1, 3);
        // an enabling write with different bits wins over the earlier values
        ctrl_v = 7'b0111001;                              // EN, CPOL=0, CPHA=0, BRGH=0, outs on (bits 5:3)
        do_wr(1'b0, 3);                                   // R = 7
        do_wr(1'b1, {{(BUS_W-7){1'b0}}, ctrl_v});
        m_R = 7; m_cpol = 0; m_cpha = 0; m_brgh = 0; m_oe_baud = 1; m_oe_sclk = 1;
        m_en_cyc = cyc; stats_clear; m_on = 1'b1;
        case_run(8*7 + 2*16*7 + 6);
        case_report(2, 3);
        case_end;

        // ======== T10 : EN = 0 clears the counters (restart is aligned to the enable) ========
        for (k = 0; k < 6; k = k + 1) begin
            case_begin(3, k[0], k[1], k[2], 3'b111);      // R = 7
            case_run(37 + 29*k);                          // stop at an arbitrary phase
            case_end;
        end
        case_begin(3, 1'b1, 1'b0, 1'b1, 3'b111);          // BRGH=1, CPOL=1
        case_run(4*7*3 + 3);
        case_report(2, 3);
        // re-enable immediately, without idle time between disable and enable
        m_on = 1'b0;
        do_wr(1'b1, 16'h0000);                            // EN=0 for exactly one edge
        do_wr(1'b1, 16'h0001);
        m_R = 7; m_cpol = 0; m_cpha = 0; m_brgh = 0; m_oe_baud = 0; m_oe_sclk = 0;
        m_en_cyc = cyc; stats_clear; m_on = 1'b1;
        case_run(8*7 + 2*16*7 + 6);
        case_report(2, 3);
        m_on = 1'b0;
        do_wr(1'b1, 16'h0000);
        idle(2);
        check_idle(1'b0, 3);

        // ======== T11 : random run cases ========
        for (k = 0; k < 40; k = k + 1) begin
            r = $random(seed);
            rnd_brgr = r[3:0];
            r = $random(seed);
            rnd_ctrl = r[6:0];
            full_case(rnd_brgr, rnd_ctrl[1], rnd_ctrl[2], rnd_ctrl[6], rnd_ctrl[5:3]);
        end

        // ======== T12 : asynchronous reset while running ========
        do_wr(1'b0, 16'h0004);
        do_wr(1'b1, 16'h007B);                            // everything on, BRGH=1, CPOL=1, CPHA=0
        idle(150);
        @(negedge clk); #2;                               // not on a clock edge
        rst_n = 1'b0;
        #1;
        `CHECK(x16_tick === 1'b0 && baud_tick === 1'b0 && sample_en === 1'b0 && shift_en === 1'b0, "async reset clears strobes")
        `CHECK(baud_clk === 1'b0 && baud_clk_n === 1'b0, "async reset clears baud_clk")
        `CHECK(sclk === 1'b0, "async reset: sclk idles low")
        chk_baud(16'h0000, "async reset clears BRGr");
        chk_ctrl(16'h0000, "async reset clears ctrl");
        idle(3);
        rst_n = 1'b1;
        idle(40);
        check_idle(1'b0, 5);
        `CHECK(bus === {BUS_W{1'bz}}, "bus released after reset")

        // ======== done ========
        idle(5);
        $display("tb_baud_rate_gen: %0d clock cycles compared against the model, %0d total cycles", m_cnt, cyc);
        `TB_SUMMARY
        $finish;
    end

    // watchdog
    initial begin
        #400_000_000;
        `CHECK(1'b0, "watchdog timeout")
        `TB_SUMMARY
        $finish;
    end
endmodule
