`timescale 1ns/1ps
// Adversarial corner-case testbench for system_supervisor.
// Exact pulse latencies/widths, per-bit halt policy, same-cycle halt sources,
// glitchy status, reset-synchronizer glitch, reset during a pulse, X checks,
// reads/writes that must not cause side effects, back-to-back X/Y writes.
module tb_system_supervisor_corner;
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

    // cycle log: sampled at every posedge (pre-edge values = the cycle that just ended)
    integer cyc = 0;
    integer c_run, c_halt, c_step, c_ftx, c_frx, c_abort, c_xwe, c_ywe, wide;
    reg p_any;
    integer t_halt_first, t_abort_first, t_run_first, t_step_first, t_xwe_first;
    reg [BUS_W-1:0] x_cap, y_cap;
    reg [31:0] pulse_vec, prev_vec;
    always @(posedge clk) begin
        cyc = cyc + 1;
        pulse_vec = {run_start, halt_req, step, flush_tx, flush_rx, abort, x_we, y_we};
        if (run_start) begin if (c_run == 0)   t_run_first = cyc;   c_run = c_run + 1; end
        if (halt_req)  begin if (c_halt == 0)  t_halt_first = cyc;  c_halt = c_halt + 1; end
        if (step)      begin if (c_step == 0)  t_step_first = cyc;  c_step = c_step + 1; end
        if (flush_tx)  c_ftx = c_ftx + 1;
        if (flush_rx)  c_frx = c_frx + 1;
        if (abort)     begin if (c_abort == 0) t_abort_first = cyc; c_abort = c_abort + 1; end
        if (x_we) begin if (c_xwe == 0) t_xwe_first = cyc; c_xwe = c_xwe + 1; x_cap = xy_wdata; end
        if (y_we) begin c_ywe = c_ywe + 1; y_cap = xy_wdata; end
        if ((pulse_vec & prev_vec) != 0) wide = wide + 1;
        prev_vec = pulse_vec;
    end
    task clr;
        begin
            c_run = 0; c_halt = 0; c_step = 0; c_ftx = 0; c_frx = 0; c_abort = 0;
            c_xwe = 0; c_ywe = 0; wide = 0;
            t_halt_first = 0; t_abort_first = 0; t_run_first = 0; t_step_first = 0; t_xwe_first = 0;
        end
    endtask
    initial begin clr; prev_vec = 0; x_cap = 0; y_cap = 0; end

    reg [BUS_W-1:0] rd;
    integer wcyc;        // cycle number (cyc value at the posedge that ends the write cycle)
    // single-cycle bus write, driven at negedge; records the posedge count that samples it
    task wr;
        input [7:0] a; input [BUS_W-1:0] d;
        begin
            @(negedge clk);
            reg_sel = 1; reg_we = 1; reg_addr = a; reg_wdata = d;
            wcyc = cyc + 1;
            @(negedge clk);
            reg_sel = 0; reg_we = 0; reg_wdata = {BUS_W{1'b1}};   // garbage after the strobe
            repeat (3) @(negedge clk);
        end
    endtask
    task rdreg;
        input [7:0] a;
        begin
            @(negedge clk);
            reg_sel = 1; reg_we = 0; reg_addr = a; reg_wdata = {BUS_W{1'b1}};
            #1 rd = reg_rdata;
            @(negedge clk);
            reg_sel = 0;
        end
    endtask
    task expect_cnt;
        input integer er, eh, es, eft, efr, ea, ex, ey;
        begin
            `CHECK(c_run   == er,  "run_start count")
            `CHECK(c_halt  == eh,  "halt_req count")
            `CHECK(c_step  == es,  "step count")
            `CHECK(c_ftx   == eft, "flush_tx count")
            `CHECK(c_frx   == efr, "flush_rx count")
            `CHECK(c_abort == ea,  "abort count")
            `CHECK(c_xwe   == ex,  "x_we count")
            `CHECK(c_ywe   == ey,  "y_we count")
        end
    endtask

    integer i, b, seed;
    reg [N_SRC-1:0] m;

    initial begin
        if (!$value$plusargs("seed=%d", seed)) seed = 32'hC0DE;
        $display("tb_system_supervisor_corner seed=%0d BUS_W=%0d PM_AW=%0d", seed, BUS_W, PM_AW);

        //---------- reset: no X on any output after reset
        #12;
        `CHECK(^{rst_n_sync, soft_rst, run_start, halt_req, step, start_pc, x_we, y_we,
                 xy_wdata, flush_tx, flush_rx, abort} !== 1'bx, "no X on outputs in reset")
        `CHECK(soft_rst === 1'b1 && run_start === 1'b0 && halt_req === 1'b0 && abort === 1'b0,
               "reset-state outputs")
        @(posedge clk); #1 rst_n = 1;
        repeat (3) @(posedge clk); #1;
        `CHECK(rst_n_sync === 1'b1, "rst_n_sync high")
        `CHECK(^{reg_rdata, start_pc, xy_wdata} !== 1'bx, "no X on read bus after reset")
        @(negedge clk);

        //---------- reset-synchronizer glitch: release for one edge only, then re-assert
        #1 rst_n = 0; #1;
        @(posedge clk); #1 rst_n = 1;     // one edge with rst_n high
        @(posedge clk); #1;
        `CHECK(rst_n_sync === 1'b0, "rst_n_sync low after only 1 edge")
        #2 rst_n = 0; #1;                 // glitch back to reset before rs2 would rise
        repeat (3) @(posedge clk); #1;
        `CHECK(rst_n_sync === 1'b0, "rst_n_sync stays low while rst_n is low")
        @(posedge clk); #1 rst_n = 1;
        repeat (2) @(posedge clk); #1;
        `CHECK(rst_n_sync === 1'b1, "rst_n_sync high 2 edges after final release")
        @(negedge clk);

        //---------- exact latency / width: write cycle N -> pulse in cycle N+1 only
        clr;
        wr(8'h0, 16'h0001);                 // GEN
        wr(8'h0, 16'h0003);                 // RUN
        `CHECK(t_run_first == wcyc + 1, "run_start appears exactly 1 cycle after the write cycle")
        wr(8'h0, 16'h0005);
        `CHECK(t_step_first == wcyc + 1, "step appears exactly 1 cycle after the write cycle")
        wr(8'h5, 16'h1111);
        `CHECK(t_xwe_first == wcyc + 1, "x_we appears exactly 1 cycle after the write cycle")
        `CHECK(wide == 0, "all pulses 1 cycle wide")
        clr;

        //---------- RUN|STEP|FLUSH|ABORT in one write, engine halted: run + others, no halt
        wr(8'h0, 16'h003F);
        expect_cnt(1,0,1,1,1,1,0,0);
        `CHECK(soft_rst === 1'b0, "GEN stays 1")
        clr;
        // same with engine running: RUN=1 -> no run_start, no halt
        eng_running = 1;
        wr(8'h0, 16'h003F);
        expect_cnt(0,0,1,1,1,1,0,0);
        clr;
        // GEN=0 with engine running: halt_req pulses and soft_rst asserts
        wr(8'h0, 16'h0000);
        expect_cnt(0,1,0,0,0,0,0,0);
        `CHECK(soft_rst === 1'b1, "GEN=0 write asserts soft_rst")
        eng_running = 0; clr;
        wr(8'h0, 16'h0001);

        //---------- reads (any offset, garbage wdata) and reg_sel=0 writes cause nothing
        for (i = 0; i < 16; i = i + 1) rdreg(i[7:0]);
        @(negedge clk); reg_sel = 0; reg_we = 1; reg_addr = 8'h0; reg_wdata = {BUS_W{1'b1}};
        repeat (3) @(negedge clk);
        reg_addr = 8'h5; repeat (2) @(negedge clk);
        reg_addr = 8'h2; repeat (2) @(negedge clk);
        reg_addr = 8'h3; repeat (2) @(negedge clk);
        reg_we = 0; repeat (3) @(negedge clk);
        expect_cnt(0,0,0,0,0,0,0,0);
        `CHECK(soft_rst === 1'b0, "GEN unchanged by reg_sel=0 write")
        `CHECK(start_pc == 0, "START_PC unchanged by reg_sel=0 write")
        rdreg(8'h3); `CHECK(rd == 0, "HALT_MASK unchanged by reg_sel=0 write")

        //---------- X then Y then X back-to-back (consecutive cycles)
        clr;
        @(negedge clk); reg_sel = 1; reg_we = 1; reg_addr = 8'h5; reg_wdata = 16'hAAAA;
        @(negedge clk); reg_addr = 8'h6; reg_wdata = 16'h5555;
        @(negedge clk); reg_addr = 8'h5; reg_wdata = 16'h1234;
        @(negedge clk); reg_sel = 0; reg_we = 0;
        repeat (3) @(negedge clk);
        `CHECK(c_xwe == 2 && c_ywe == 1, "back-to-back X/Y writes give 2 X + 1 Y pulses")
        `CHECK(x_cap == 16'h1234 && y_cap == 16'h5555, "back-to-back X/Y data (last values)")
        clr;
        // X pulse data must be the value presented in the write cycle even though bus changes after
        @(negedge clk); reg_sel = 1; reg_we = 1; reg_addr = 8'h6; reg_wdata = 16'hC0DE;
        @(negedge clk); reg_sel = 0; reg_we = 0; reg_wdata = 16'hFFFF;
        #1;
        `CHECK(y_we === 1'b1 && xy_wdata === 16'hC0DE, "xy_wdata valid with y_we")
        @(posedge clk); #1;
        `CHECK(y_we === 1'b0, "y_we single cycle")
        repeat (2) @(negedge clk);
        clr;

        //---------- halt policy: every mask bit individually
        eng_running = 0; irq_status = 0;
        for (b = 0; b < N_SRC; b = b + 1) begin
            m = {N_SRC{1'b0}}; m[b] = 1'b1;
            wr(8'h3, {{(BUS_W-N_SRC){1'b0}}, m});
            rdreg(8'h3); `CHECK(rd == m, "HALT_MASK single-bit readback")
            // other status bits must not trigger
            clr; eng_running = 1; irq_status = ~m;
            repeat (5) @(negedge clk);
            expect_cnt(0,0,0,0,0,0,0,0);
            irq_status = 0; eng_running = 0; repeat (2) @(negedge clk);
            // the masked bit triggers, with exact latency 2 cycles after status/running
            clr; eng_running = 1; irq_status = m;
            repeat (6) @(negedge clk);
            expect_cnt(0,1,0,0,0,1,0,0);
            `CHECK(t_halt_first == t_abort_first, "halt_req and abort coincide for policy hit")
            `CHECK(wide == 0, "policy pulses 1 cycle wide")
            eng_running = 0; irq_status = 0; repeat (3) @(negedge clk);
        end

        //---------- policy latency: status asserts at a known edge
        wr(8'h3, 16'h0010);
        clr; eng_running = 1; repeat (3) @(negedge clk);
        @(negedge clk); irq_status = 16'h0010; wcyc = cyc + 1;     // seen at posedge wcyc
        repeat (5) @(negedge clk);
        `CHECK(t_halt_first == wcyc + 1, "policy halt_req 1 cycle after the sampling edge")
        eng_running = 0; irq_status = 0; repeat (3) @(negedge clk);

        //---------- one-cycle-wide status glitch fires once; re-arms after one low cycle
        clr; eng_running = 1; repeat (2) @(negedge clk);
        irq_status = 16'h0010; @(negedge clk); irq_status = 0;
        repeat (4) @(negedge clk);
        expect_cnt(0,1,0,0,0,1,0,0);
        irq_status = 16'h0010; @(negedge clk); irq_status = 0; @(negedge clk);
        irq_status = 16'h0010; @(negedge clk); irq_status = 0;      // 1 low cycle between -> 2 more hits
        repeat (5) @(negedge clk);
        expect_cnt(0,3,0,0,0,3,0,0);
        `CHECK(wide == 0, "glitch-triggered pulses are 1 cycle wide")
        // status stays high continuously for a long time while engine still 'running': single hit
        clr; irq_status = 16'h0010;
        repeat (20) @(negedge clk);
        expect_cnt(0,1,0,0,0,1,0,0);
        irq_status = 0; eng_running = 0; repeat (3) @(negedge clk);

        //---------- host halt + policy hit in the very same cycle: exactly one halt/abort pulse
        clr; eng_running = 1; repeat (2) @(negedge clk);
        @(negedge clk);
        reg_sel = 1; reg_we = 1; reg_addr = 8'h0; reg_wdata = 16'h0001; irq_status = 16'h0010;
        @(negedge clk); reg_sel = 0; reg_we = 0; reg_wdata = 0;
        repeat (5) @(negedge clk);
        `CHECK(c_halt == 1, "host halt and policy hit in same cycle merge into 1 pulse")
        `CHECK(c_abort == 1, "abort from policy only, 1 pulse")
        `CHECK(wide == 0, "merged pulse 1 cycle wide")
        irq_status = 0; eng_running = 0; repeat (3) @(negedge clk);
        // host halt one cycle before policy: two separate pulses (not merged, not lost)
        clr; eng_running = 1; repeat (2) @(negedge clk);
        @(negedge clk);
        reg_sel = 1; reg_we = 1; reg_addr = 8'h0; reg_wdata = 16'h0001;
        @(negedge clk); reg_sel = 0; reg_we = 0; irq_status = 16'h0010;
        repeat (5) @(negedge clk);
        `CHECK(c_halt == 2, "host halt and later policy hit are separate pulses")
        irq_status = 0; eng_running = 0; repeat (3) @(negedge clk);

        //---------- policy with mask written while status pending and engine running
        clr; eng_running = 1; irq_status = 16'h0200; wr(8'h3, 16'h0000);
        repeat (3) @(negedge clk);
        expect_cnt(0,0,0,0,0,0,0,0);
        wr(8'h3, 16'h0200);                  // mask now matches: rising cond -> hit
        repeat (3) @(negedge clk);
        expect_cnt(0,1,0,0,0,1,0,0);
        irq_status = 0; eng_running = 0; repeat (3) @(negedge clk);

        //---------- policy not active when engine is stopped, even with everything pending
        wr(8'h3, 16'hFFFF); clr;
        irq_status = 16'hFFFF; repeat (6) @(negedge clk);
        expect_cnt(0,0,0,0,0,0,0,0);
        irq_status = 0;

        //---------- reset in the middle of a pulse clears it; no stuck outputs
        wr(8'h0, 16'h0001);
        clr; eng_running = 1;
        @(negedge clk); reg_sel = 1; reg_we = 1; reg_addr = 8'h0; reg_wdata = 16'h003D;  // step flush abort + halt
        @(negedge clk); reg_sel = 0; reg_we = 0;
        #1; rst_n = 0; #1;                       // pulses are high now (cycle after write)
        `CHECK(halt_req === 1'b0 && step === 1'b0 && flush_tx === 1'b0 && flush_rx === 1'b0 &&
               abort === 1'b0, "pulses cleared asynchronously by reset")
        `CHECK(soft_rst === 1'b1, "soft_rst asserted by reset")
        repeat (3) @(posedge clk); #1 rst_n = 1;
        eng_running = 0;
        repeat (4) @(negedge clk);
        rdreg(8'h0); `CHECK(rd == 0, "CTRL after reset")

        //---------- STATUS PC field at PM_AW boundaries
        eng_pc = {PM_AW{1'b1}};
        rdreg(8'h1);
        `CHECK(rd[15:8] == ((PM_AW >= 8) ? 8'hFF : ((1 << PM_AW) - 1)), "STATUS PC field at max PC")
        `CHECK(rd[7:6] == 2'b00, "STATUS bits 7:6 zero")
        `CHECK((rd >> 16) == 0, "STATUS upper bits zero")
        eng_pc = 0;
        // upper read-bus bits for other registers
        wr(8'h2, {BUS_W{1'b1}});
        rdreg(8'h2); `CHECK(rd == ((1 << PM_AW) - 1), "START_PC read zero-extended")
        rdreg(8'h4); `CHECK(rd == 16'h5045, "SUP_ID zero-extended")
        eng_x = {BUS_W{1'b1}}; eng_y = {1'b1, {(BUS_W-1){1'b0}}};
        rdreg(8'h5); `CHECK(rd == {BUS_W{1'b1}}, "SUP_X full width")
        rdreg(8'h6); `CHECK(rd == {1'b1, {(BUS_W-1){1'b0}}}, "SUP_Y full width")
        wr(8'h5, {BUS_W{1'b1}});
        `CHECK(x_cap == {BUS_W{1'b1}}, "xy_wdata carries the full bus width")

        `TB_SUMMARY
        $finish;
    end
    initial begin
        #5000000;
        `CHECK(1'b0, "testbench timeout") `TB_SUMMARY
        $finish;
    end
endmodule
