`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_baud_rate_gen_x16 : debug-pin test of baud_rate_gen with X16_PIN = 1
//
// Measures the 50 % duty clk_x16 / clk_x16_n waveform with $realtime for odd
// reference values R = 2*BRGr+1 in {1, 3, 5, 7, 9, 15}:
//   * every rising-to-rising time  == R   * Tclk           (period R clk cycles)
//   * every high time              == R/2 * Tclk           (exactly 50 %)
//   * every low time               == R/2 * Tclk
//   * R > 1 : rising edges sit on clk falling edges, falling edges on clk rising
//     edges, and a rising edge follows the x16_tick strobe by exactly Tclk/2
//   * x16_tick period measured in clk cycles == R
//   * clk_x16_n == ~clk_x16 while enabled; both 0 when EN=0 or ctrl[3]=0
// The first pulse after an enable is measured too (no runt / short first pulse).
//
// Timing convention: stimulus 1 ns after a rising clk edge; clk period 10 ns,
// rising edges at 5, 15, 25 ... ns, falling edges at 10, 20, ... ns.
// Random seed: not used (fully deterministic); +seed=N is accepted and printed.
// -----------------------------------------------------------------------------
module tb_baud_rate_gen_x16;
    parameter BUS_W = 16;
    parameter real TCLK = 10.0;

    integer errors = 0;
`include "tb_utils.vh"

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

    baud_rate_gen #(.BUS_W(BUS_W), .X16_PIN(1)) dut (
        .clk(clk), .rst_n(rst_n), .bus_in(bus), .bus_out(bus_rd), .bus_oe(bus_rd_oe),
        .wr_baud(wr_baud), .rd_baud(rd_baud), .wr_ctrl(wr_ctrl), .rd_ctrl(rd_ctrl),
        .clk_x16(clk_x16), .clk_x16_n(clk_x16_n), .x16_tick(x16_tick),
        .baud_clk(baud_clk), .baud_clk_n(baud_clk_n), .baud_tick(baud_tick),
        .sclk(sclk), .sample_en(sample_en), .shift_en(shift_en));

    integer seed;

    // ------------------------------------------------------------ measurement
    reg     meas = 1'b0;             // measure clk_x16 edges
    integer R = 1;                   // expected reference
    real    t_rise, t_fall, t_x16t, t_now, dt;
    reg     have_rise = 1'b0, have_fall = 1'b0;
    integer n_per = 0, n_hi = 0, n_lo = 0;
    integer cyc = 0, last_x16 = -1, n_x16 = 0;

    function real absr;
        input real v;
        begin absr = (v < 0.0) ? -v : v; end
    endfunction

    always @(posedge x16_tick) t_x16t = $realtime;

    always @(posedge clk_x16) begin
        t_now = $realtime;
        if (meas) begin
            if (have_rise) begin
                dt = t_now - t_rise;
                `CHECK(absr(dt - R*TCLK) < 0.001, "clk_x16 rising-to-rising != R*Tclk")
                n_per = n_per + 1;
            end
            if (have_fall) begin
                dt = t_now - t_fall;
                `CHECK(absr(dt - R*TCLK/2.0) < 0.001, "clk_x16 low time != R*Tclk/2 (not 50% duty)")
                n_lo = n_lo + 1;
            end
            if (R > 1) begin
                `CHECK(($time % 10) == 0, "clk_x16 must rise on a clk falling edge")
                `CHECK(absr((t_now - t_x16t) - TCLK/2.0) < 0.001, "clk_x16 rise must lag x16_tick by Tclk/2")
            end else begin
                `CHECK(($time % 10) == 5, "R=1: clk_x16 follows clk (rises on clk rising edge)")
            end
        end
        t_rise = t_now; have_rise = 1'b1;
    end

    always @(negedge clk_x16) begin
        t_now = $realtime;
        if (meas && have_rise) begin
            dt = t_now - t_rise;
            `CHECK(absr(dt - R*TCLK/2.0) < 0.001, "clk_x16 high time != R*Tclk/2 (not 50% duty)")
            n_hi = n_hi + 1;
            if (R > 1) begin
                `CHECK(($time % 10) == 5, "clk_x16 must fall on a clk rising edge")
            end else begin
                `CHECK(($time % 10) == 0, "R=1: clk_x16 falls on clk falling edge")
            end
        end
        t_fall = t_now; have_fall = 1'b1;
    end

    // x16_tick period in clk cycles
    always @(posedge clk) begin
        cyc = cyc + 1;
        if (meas && x16_tick === 1'b1) begin
            if (last_x16 >= 0) begin
                `CHECK((cyc - last_x16) == R, "x16_tick period != R clk cycles")
            end
            last_x16 = cyc; n_x16 = n_x16 + 1;
        end
    end

    // clk_x16_n / gating, sampled 1 ns after every clk edge
    reg chk_n = 1'b0;        // 1: clk_x16_n must be ~clk_x16 ; 2 handled by chk_off
    reg chk_off = 1'b0;      // 1: both pins must be 0
    always @(clk) begin
        #1;
        if (chk_n)   `CHECK(clk_x16_n === ~clk_x16 && (clk_x16 === 1'b0 || clk_x16 === 1'b1), "clk_x16_n must be the complement of clk_x16")
        if (chk_off) `CHECK(clk_x16 === 1'b0 && clk_x16_n === 1'b0, "clk_x16/clk_x16_n must be 0 when EN=0 or ctrl[3]=0")
    end

    // ------------------------------------------------------------ tasks
    task do_wr;
        input is_ctrl; input [BUS_W-1:0] val;
        begin
            bus_drv = val; bus_oe = 1'b1;
            wr_baud = ~is_ctrl; wr_ctrl = is_ctrl;
            @(posedge clk); #1;
            wr_baud = 1'b0; wr_ctrl = 1'b0; bus_oe = 1'b0; bus_drv = {BUS_W{1'b0}};
        end
    endtask

    task idle;
        input integer n;
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) begin @(posedge clk); #1; end
        end
    endtask

    // measure a clk_x16 waveform for reference R = 2*brgr+1
    task measure_case;
        input integer brgr; input [6:0] ctrl;
        begin
            R = 2*brgr + 1;
            do_wr(1'b0, brgr);
            have_rise = 1'b0; have_fall = 1'b0;
            n_per = 0; n_hi = 0; n_lo = 0; n_x16 = 0; last_x16 = -1;
            do_wr(1'b1, {9'd0, ctrl});            // EN = 1
            meas = 1'b1; chk_n = 1'b1;
            idle(14*R + 4);
            meas = 1'b0; chk_n = 1'b0;
            `CHECK(n_hi  >= 12, "too few clk_x16 high pulses measured")
            `CHECK(n_per >= 11, "too few clk_x16 periods measured")
            `CHECK(n_lo  >= 11, "too few clk_x16 low phases measured")
            `CHECK(n_x16 >= 12, "too few x16_tick pulses measured")
            do_wr(1'b1, 16'h0000);                // EN = 0
            idle(1);
            chk_off = 1'b1;
            idle(2*R + 3);
            chk_off = 1'b0;
        end
    endtask

    integer k;
    integer brgr_list [0:5];

    initial begin
        seed = 1;
        if ($value$plusargs("seed=%d", seed)) ;
        $display("tb_baud_rate_gen_x16: random seed = %0d (unused, test is deterministic)", seed);
        rst_n = 1'b0; wr_baud = 0; rd_baud = 0; wr_ctrl = 0; rd_ctrl = 0;
        bus_oe = 1'b0; bus_drv = {BUS_W{1'b0}};
        brgr_list[0] = 0; brgr_list[1] = 1; brgr_list[2] = 2;
        brgr_list[3] = 3; brgr_list[4] = 4; brgr_list[5] = 7;   // R = 1, 3, 5, 7, 9, 15

        repeat (4) @(posedge clk); #1;
        `CHECK(clk_x16 === 1'b0 && clk_x16_n === 1'b0, "reset: clk_x16 pair low")
        rst_n = 1'b1;
        idle(3);

        // ---- 50 % duty and period for several odd R, x16 out-enable on, other outputs on too ----
        for (k = 0; k < 6; k = k + 1)
            measure_case(brgr_list[k], 7'b0111_001);     // EN, outs: x16, baud, sclk

        // ---- same with every other out enable off: clk_x16 only depends on ctrl[3] ----
        for (k = 0; k < 6; k = k + 1)
            measure_case(brgr_list[k], 7'b0001_001);     // EN + x16 out enable only

        // ---- BRGH=1 / CPOL / CPHA do not influence clk_x16 ----
        measure_case(2, 7'b1001_111);                    // BRGH, CPHA, CPOL, x16 oe, EN
        measure_case(4, 7'b1111_111);

        // ---- ctrl[3] = 0 : clk_x16 pair silent while EN = 1 ----
        do_wr(1'b0, 16'd2);
        do_wr(1'b1, 16'h0031);                           // EN, baud oe, sclk oe, no x16 oe
        chk_off = 1'b1;
        idle(60);
        chk_off = 1'b0;
        do_wr(1'b1, 16'h0039);                           // x16 oe turned on while running
        R = 5; have_rise = 1'b0; have_fall = 1'b0; n_hi = 0; n_per = 0; n_lo = 0; n_x16 = 0; last_x16 = -1;
        meas = 1'b0; chk_n = 1'b1;
        idle(40);                                        // pulse train starts mid-run; measure complete pulses
        meas = 1'b1;
        idle(14*R);
        meas = 1'b0;
        `CHECK(n_hi >= 10 && n_per >= 10, "clk_x16 measured after enabling ctrl[3] while running")
        chk_n = 1'b0;
        do_wr(1'b1, 16'h0038);                           // x16 oe off again, still enabled
        idle(1);
        chk_off = 1'b1;
        idle(30);
        chk_off = 1'b0;
        do_wr(1'b1, 16'h0000);
        idle(3);
        `CHECK(clk_x16 === 1'b0 && clk_x16_n === 1'b0, "pins low after EN=0")

        idle(5);
        `TB_SUMMARY
        $finish;
    end

    initial begin
        #50_000_000;
        `CHECK(1'b0, "watchdog timeout")
        `TB_SUMMARY
        $finish;
    end
endmodule
