`timescale 1ns/1ps
// Unit testbench for system_supervisor: reset sync, registers, W1 pulses,
// run/halt/step conditions, X/Y access, halt policy edge.
module tb_system_supervisor;
    parameter BUS_W = 16;
    parameter PM_AW = 7;
    parameter N_SRC = 16;
    integer errors = 0;
    `include "tb_utils.vh"

    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    reg                 reg_sel = 0, reg_we = 0;
    reg  [7:0]          reg_addr = 0;
    reg  [BUS_W-1:0]    reg_wdata = 0;
    wire [BUS_W-1:0]    reg_rdata;
    wire                rst_n_sync, soft_rst, run_start, halt_req, step, x_we, y_we;
    wire [PM_AW-1:0]    start_pc;
    wire [BUS_W-1:0]    xy_wdata;
    reg                 eng_running = 0, eng_stalled = 0, eng_fault = 0, tx_busy = 0, rx_busy = 0;
    reg  [PM_AW-1:0]    eng_pc = 0;
    reg  [BUS_W-1:0]    eng_x = 0, eng_y = 0;
    wire                flush_tx, flush_rx, abort;
    reg  [N_SRC-1:0]    irq_status = 0;

    system_supervisor #(.BUS_W(BUS_W), .PM_AW(PM_AW), .N_SRC(N_SRC)) dut (
        .clk(clk), .rst_n(rst_n), .rst_n_sync(rst_n_sync),
        .reg_sel(reg_sel), .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata),
        .reg_rdata(reg_rdata), .soft_rst(soft_rst), .run_start(run_start),
        .halt_req(halt_req), .step(step), .start_pc(start_pc),
        .x_we(x_we), .y_we(y_we), .xy_wdata(xy_wdata),
        .eng_running(eng_running), .eng_stalled(eng_stalled), .eng_fault(eng_fault),
        .eng_pc(eng_pc), .eng_x(eng_x), .eng_y(eng_y), .tx_busy(tx_busy), .rx_busy(rx_busy),
        .flush_tx(flush_tx), .flush_rx(flush_rx), .abort(abort), .irq_status(irq_status));

    //---------------- pulse monitor
    integer c_run, c_halt, c_step, c_ftx, c_frx, c_abort, c_xwe, c_ywe;
    reg p_run, p_halt, p_step, p_ftx, p_frx, p_abort, p_xwe, p_ywe;
    reg [BUS_W-1:0] x_cap, y_cap;
    integer wide = 0;
    initial begin
        c_run = 0; c_halt = 0; c_step = 0; c_ftx = 0; c_frx = 0; c_abort = 0; c_xwe = 0; c_ywe = 0;
        p_run = 0; p_halt = 0; p_step = 0; p_ftx = 0; p_frx = 0; p_abort = 0; p_xwe = 0; p_ywe = 0;
        x_cap = 0; y_cap = 0;
    end
    always @(posedge clk) begin
        if (run_start) c_run = c_run + 1;
        if (halt_req)  c_halt = c_halt + 1;
        if (step)      c_step = c_step + 1;
        if (flush_tx)  c_ftx = c_ftx + 1;
        if (flush_rx)  c_frx = c_frx + 1;
        if (abort)     c_abort = c_abort + 1;
        if (x_we) begin c_xwe = c_xwe + 1; x_cap = xy_wdata; end
        if (y_we) begin c_ywe = c_ywe + 1; y_cap = xy_wdata; end
        if ((run_start & p_run) | (halt_req & p_halt) | (step & p_step) | (flush_tx & p_ftx) |
            (flush_rx & p_frx) | (abort & p_abort) | (x_we & p_xwe) | (y_we & p_ywe))
            wide = wide + 1;
        p_run = run_start; p_halt = halt_req; p_step = step; p_ftx = flush_tx;
        p_frx = flush_rx; p_abort = abort; p_xwe = x_we; p_ywe = y_we;
    end
    task clr_cnt;
        begin
            c_run = 0; c_halt = 0; c_step = 0; c_ftx = 0; c_frx = 0; c_abort = 0;
            c_xwe = 0; c_ywe = 0;
        end
    endtask

    //---------------- bus tasks
    integer seed = 32'h5EED;
    reg [BUS_W-1:0] rd;
    task wr;
        input [7:0] a; input [BUS_W-1:0] d;
        begin
            @(negedge clk);
            reg_sel = 1; reg_we = 1; reg_addr = a; reg_wdata = d;
            @(negedge clk);
            reg_sel = 0; reg_we = 0;
            repeat (3) @(negedge clk);   // let registered pulses finish
        end
    endtask
    task rdreg;
        input [7:0] a;
        begin
            @(negedge clk);
            reg_sel = 1; reg_we = 0; reg_addr = a;
            #1 rd = reg_rdata;
            @(negedge clk);
            reg_sel = 0;
        end
    endtask
    task expect_cnt;   // run halt step ftx frx abort xwe ywe
        input integer er, eh, es, eft, efr, ea, ex, ey;
        begin
            `CHECK(c_run   == er,  "run_start pulse count")
            `CHECK(c_halt  == eh,  "halt_req pulse count")
            `CHECK(c_step  == es,  "step pulse count")
            `CHECK(c_ftx   == eft, "flush_tx pulse count")
            `CHECK(c_frx   == efr, "flush_rx pulse count")
            `CHECK(c_abort == ea,  "abort pulse count")
            `CHECK(c_xwe   == ex,  "x_we pulse count")
            `CHECK(c_ywe   == ey,  "y_we pulse count")
        end
    endtask

    integer i;
    reg [BUS_W-1:0] v;

    initial begin
        if (!$value$plusargs("seed=%d", seed)) seed = 32'h5EED;
        $display("tb_system_supervisor seed=%0d", seed);

        //---------- reset synchronizer
        rst_n = 1; #1 rst_n = 0; #2;   // a real falling edge: a level at time 0 is not an edge in every simulator
        `CHECK(rst_n_sync == 1'b0, "rst_n_sync low while rst_n low")
        // release rst_n just after a rising edge (t=10 edge, release at 11)
        @(posedge clk); #1 rst_n = 1;
        `CHECK(rst_n_sync == 1'b0, "rst_n_sync low immediately after release")
        @(posedge clk); #1;
        `CHECK(rst_n_sync == 1'b0, "rst_n_sync still low after 1 edge")
        @(posedge clk); #1;
        `CHECK(rst_n_sync == 1'b1, "rst_n_sync high after 2 edges")
        // asynchronous assertion without a clock edge
        #2 rst_n = 0; #1;
        `CHECK(rst_n_sync == 1'b0, "rst_n_sync asserts asynchronously")
        // short glitch-free re-release
        @(posedge clk); #1 rst_n = 1;
        repeat (2) @(posedge clk); #1;
        `CHECK(rst_n_sync == 1'b1, "rst_n_sync high after second release")
        @(negedge clk);

        //---------- reset values
        `CHECK(soft_rst == 1'b1, "soft_rst asserted at reset (GEN=0)")
        `CHECK(start_pc == 0, "start_pc reset 0")
        expect_cnt(0,0,0,0,0,0,0,0);
        rdreg(8'h0); `CHECK(rd == 16'h0000, "SUP_CTRL reset 0")
        rdreg(8'h1); `CHECK(rd == 16'h0002, "SUP_STATUS reset: halted only")
        rdreg(8'h2); `CHECK(rd == 0, "SUP_START_PC reset 0")
        rdreg(8'h3); `CHECK(rd == 0, "SUP_HALT_MASK reset 0")
        rdreg(8'h4); `CHECK(rd == 16'h5045, "SUP_ID")
        wr(8'h4, 16'hFFFF);
        rdreg(8'h4); `CHECK(rd == 16'h5045, "SUP_ID read-only")
        for (i = 7; i < 256; i = i + 1) begin
            rdreg(i[7:0]); `CHECK(rd == 0, "unused offset reads 0")
        end
        // writes to unused offsets have no effect
        wr(8'h07, 16'hFFFF); wr(8'h80, 16'hFFFF);
        expect_cnt(0,0,0,0,0,0,0,0);
        `CHECK(soft_rst == 1'b1, "unused write: soft_rst unchanged")

        //---------- START_PC / HALT_MASK RW
        wr(8'h2, 16'h0055);
        rdreg(8'h2); `CHECK(rd == 16'h0055, "START_PC readback")
        `CHECK(start_pc == 7'h55, "start_pc output")
        wr(8'h2, 16'hFFFF);
        rdreg(8'h2); `CHECK(rd == 16'h007F, "START_PC truncated to PM_AW bits")
        `CHECK(start_pc == 7'h7F, "start_pc output after truncation")
        wr(8'h2, 16'h0000);
        wr(8'h3, 16'hA5C3);
        rdreg(8'h3); `CHECK(rd == 16'hA5C3, "HALT_MASK readback")
        wr(8'h3, 16'h0000);
        rdreg(8'h3); `CHECK(rd == 16'h0000, "HALT_MASK cleared")
        expect_cnt(0,0,0,0,0,0,0,0);

        //---------- GEN
        wr(8'h0, 16'h0001);
        `CHECK(soft_rst == 1'b0, "GEN=1 releases soft_rst")
        rdreg(8'h0); `CHECK(rd == 16'h0001, "CTRL read GEN=1")
        expect_cnt(0,0,0,0,0,0,0,0);

        //---------- RUN: start only when not running
        wr(8'h0, 16'h0003);
        expect_cnt(1,0,0,0,0,0,0,0);
        `CHECK(soft_rst == 1'b0, "GEN kept")
        clr_cnt;
        eng_running = 1;
        rdreg(8'h0); `CHECK(rd == 16'h0003, "CTRL read running")
        wr(8'h0, 16'h0003);            // RUN=1 while running: nothing
        expect_cnt(0,0,0,0,0,0,0,0);
        wr(8'h0, 16'h0001);            // RUN=0 while running: halt_req
        expect_cnt(0,1,0,0,0,0,0,0);
        clr_cnt;
        eng_running = 0;
        wr(8'h0, 16'h0001);            // RUN=0 while halted: nothing
        expect_cnt(0,0,0,0,0,0,0,0);

        //---------- STEP, flush, abort, W1 pulses
        wr(8'h0, 16'h0005);
        expect_cnt(0,0,1,0,0,0,0,0); clr_cnt;
        wr(8'h0, 16'h0009);
        expect_cnt(0,0,0,1,0,0,0,0); clr_cnt;
        wr(8'h0, 16'h0011);
        expect_cnt(0,0,0,0,1,0,0,0); clr_cnt;
        wr(8'h0, 16'h0021);
        expect_cnt(0,0,0,0,0,1,0,0); clr_cnt;
        wr(8'h0, 16'h003D);
        expect_cnt(0,0,1,1,1,1,0,0); clr_cnt;
        wr(8'h0, 16'h0001);
        expect_cnt(0,0,0,0,0,0,0,0);
        rdreg(8'h0); `CHECK(rd == 16'h0001, "W1 bits read back 0")
        // step while running is still just a pulse (engine ignores)
        // back-to-back writes produce two pulses
        @(negedge clk); reg_sel = 1; reg_we = 1; reg_addr = 8'h0; reg_wdata = 16'h0005;
        @(negedge clk); reg_wdata = 16'h0005;
        @(negedge clk); reg_sel = 0; reg_we = 0;
        repeat (3) @(negedge clk);
        `CHECK(c_step == 2, "two consecutive writes give two step pulses")
        wide = 0;   // back-to-back pulses are legitimately adjacent
        clr_cnt;

        // GEN clear
        wr(8'h0, 16'h0000);
        `CHECK(soft_rst == 1'b1, "GEN=0 asserts soft_rst")
        wr(8'h0, 16'h0001);

        //---------- SUP_X / SUP_Y
        eng_x = 16'h1234; eng_y = 16'h4321;
        rdreg(8'h5); `CHECK(rd == 16'h1234, "SUP_X reads eng_x")
        rdreg(8'h6); `CHECK(rd == 16'h4321, "SUP_Y reads eng_y")
        wr(8'h5, 16'hABCD);
        expect_cnt(0,0,0,0,0,0,1,0);
        `CHECK(x_cap == 16'hABCD, "xy_wdata at x_we")
        clr_cnt;
        wr(8'h6, 16'h5A5A);
        expect_cnt(0,0,0,0,0,0,0,1);
        `CHECK(y_cap == 16'h5A5A, "xy_wdata at y_we")
        clr_cnt;
        rdreg(8'h5); `CHECK(rd == 16'h1234, "SUP_X still reads eng_x after write")

        //---------- STATUS bits
        eng_running = 1; eng_stalled = 1; eng_fault = 1; tx_busy = 1; rx_busy = 1; eng_pc = 7'h5A;
        rdreg(8'h1); `CHECK(rd == 16'h5A3D, "STATUS all set (pc 5A)")
        eng_running = 0; eng_stalled = 0; eng_fault = 0; tx_busy = 0; rx_busy = 0; eng_pc = 7'h7F;
        rdreg(8'h1); `CHECK(rd == 16'h7F02, "STATUS halted, pc 7F")
        eng_stalled = 1; rdreg(8'h1); `CHECK(rd == 16'h7F06, "STATUS stalled bit")
        eng_stalled = 0; tx_busy = 1; rdreg(8'h1); `CHECK(rd == 16'h7F0A, "STATUS tx_busy bit")
        tx_busy = 0; rx_busy = 1; rdreg(8'h1); `CHECK(rd == 16'h7F12, "STATUS rx_busy bit")
        rx_busy = 0; eng_fault = 1; rdreg(8'h1); `CHECK(rd == 16'h7F22, "STATUS fault bit")
        eng_fault = 0; eng_pc = 0;
        wr(8'h1, 16'hFFFF);
        rdreg(8'h1); `CHECK(rd == 16'h0002, "STATUS read-only")
        expect_cnt(0,0,0,0,0,0,0,0);

        //---------- halt policy
        wr(8'h3, 16'h0021);                // bits 0 and 5
        irq_status = 16'h0020;             // pending, but engine not running
        repeat (4) @(negedge clk);
        expect_cnt(0,0,0,0,0,0,0,0);
        eng_running = 1;                   // becomes true while running
        repeat (6) @(negedge clk);
        expect_cnt(0,1,0,0,0,1,0,0);       // exactly one pulse of each
        eng_running = 0;                   // engine halted by the pulse
        repeat (3) @(negedge clk);
        eng_running = 1;                   // restarted while still pending: fires again
        repeat (6) @(negedge clk);
        expect_cnt(0,2,0,0,0,2,0,0);
        eng_running = 0; irq_status = 0; clr_cnt;
        repeat (3) @(negedge clk);
        eng_running = 1;                   // running, nothing pending
        repeat (3) @(negedge clk);
        irq_status = 16'h0002;             // not in mask
        repeat (4) @(negedge clk);
        expect_cnt(0,0,0,0,0,0,0,0);
        irq_status = 16'h0001;             // in mask: edge
        repeat (4) @(negedge clk);
        expect_cnt(0,1,0,0,0,1,0,0);
        irq_status = 16'h0021;             // still true: no new edge
        repeat (4) @(negedge clk);
        expect_cnt(0,1,0,0,0,1,0,0);
        irq_status = 16'h0000;             // clears while running
        repeat (3) @(negedge clk);
        irq_status = 16'h0020;             // new occurrence
        repeat (4) @(negedge clk);
        expect_cnt(0,2,0,0,0,2,0,0);
        // mask cleared: no new occurrences
        eng_running = 0; irq_status = 0; wr(8'h3, 16'h0000); clr_cnt;
        eng_running = 1; irq_status = 16'hFFFF;
        repeat (4) @(negedge clk);
        expect_cnt(0,0,0,0,0,0,0,0);
        eng_running = 0; irq_status = 0;
        repeat (3) @(negedge clk);

        //---------- host halt and policy at same time stay single-cycle
        wr(8'h3, 16'h0100);
        eng_running = 1;
        @(negedge clk); reg_sel = 1; reg_we = 1; reg_addr = 8'h0; reg_wdata = 16'h0001; irq_status = 16'h0100;
        @(negedge clk); reg_sel = 0; reg_we = 0;
        repeat (4) @(negedge clk);
        `CHECK(c_halt >= 1 && c_halt <= 2, "halt pulses bounded")
        eng_running = 0; irq_status = 0; clr_cnt;
        repeat (3) @(negedge clk);

        //---------- random register traffic must not make pulses unless intended
        wr(8'h0, 16'h0001);
        for (i = 0; i < 50; i = i + 1) begin
            v = $random(seed);
            wr(8'h2, v);
            wr(8'h3, v);
        end
        expect_cnt(0,0,0,0,0,0,0,0);

        //---------- async reset in operation: registers return to reset
        wr(8'h2, 16'h0033); wr(8'h3, 16'h00FF); wr(8'h0, 16'h0001);
        #3 rst_n = 0; #1;
        `CHECK(rst_n_sync == 1'b0, "rst_n_sync low on mid-run reset")
        `CHECK(soft_rst == 1'b1, "GEN cleared by reset")
        `CHECK(start_pc == 0, "START_PC cleared by reset")
        repeat (2) @(posedge clk);
        #1 rst_n = 1;
        repeat (4) @(negedge clk);
        rdreg(8'h3); `CHECK(rd == 0, "HALT_MASK cleared by reset")
        rdreg(8'h0); `CHECK(rd == 0, "CTRL cleared by reset")

        `CHECK(wide == 0, "no pulse longer than one cycle")
        `TB_SUMMARY
        $finish;
    end

    initial begin
        #5000000;
        `CHECK(1'b0, "testbench timeout") `TB_SUMMARY
        $finish;
    end
endmodule
