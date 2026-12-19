`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_baud_rate_gen_corner : adversarial / corner-case testbench for baud_rate_gen
//
// Complements tb_baud_rate_gen (closed-form cycle model, BUS_W = 16) with checks that
// do NOT share any assumption with that model:
//
//   A. SPI semantics, model free.  With the observed sclk and the latched CPOL the
//      "leading edge" is the first sclk edge leaving the idle level and the "trailing
//      edge" the one returning to it (design doc: sample_en = leading edge for
//      CPHA = 0, trailing for CPHA = 1; shift_en the other one).  Every cycle of a run,
//      sample_en / shift_en must be high exactly on those edges, for all four
//      CPOL/CPHA combinations, BRGH 0/1 and R = 1, 3, 7.
//   B. BUS_W parameterisation.  Instances with BUS_W = 7 (minimum), 8, 32 and an
//      X16_PIN = 1 build are driven with identical stimulus (random register traffic
//      with all strobe combinations, random EN/CPOL/CPHA/BRGH/out-enable words, plus
//      directed configurations) and compared every cycle with the default BUS_W = 16
//      instance, including everything driven on the bus.  Register widths are checked
//      with all-ones writes (BRGr keeps BUS_W-1 bits, ctrl keeps 7, reads zero-extend).
//   C. Output edge alignment: baud_clk, baud_clk_n and sclk only ever change at a clk
//      rising edge (no mid-cycle glitches) while the block is out of reset.
//   D. Largest reference R = 65535 with BRGH = 1: first x16_tick, first/second
//      baud_tick and the baud_clk edges land on the exact cycles (counter MSB
//      boundary, no wrap).
//   E. BRGr written one cycle after EN is cleared and EN set again one cycle later
//      (the fastest legal reprogramming sequence) must use the new value.
//
// Timing convention: stimulus is driven 1 ns after a rising clk edge, DUT outputs are
// sampled at rising clk edges (the value registered by the previous edge).
// Random seed: fixed default, override with +seed=N.
// -----------------------------------------------------------------------------
module tb_baud_rate_gen_corner;
    parameter BUS_W = 16;

    integer errors = 0;
`include "tb_utils.vh"

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg        rst_n;
    reg        wr_baud, rd_baud, wr_ctrl, rd_ctrl;
    reg [31:0] dat;
    reg        bus_oe;

    wire [6:0]  bus7;
    wire [7:0]  bus8;
    wire [15:0] bus16;
    wire [31:0] bus32;
    wire [15:0] busx;
    assign bus7  = bus_oe ? dat[6:0]  : 7'bz;
    wire [6:0] bus7_rd;  wire bus7_rd_oe;     // BRG V4: split ports, shared bus rebuilt here
    assign bus7 = bus7_rd_oe ? bus7_rd : 7'bz;
    assign bus8  = bus_oe ? dat[7:0]  : 8'bz;
    wire [7:0] bus8_rd;  wire bus8_rd_oe;     // BRG V4: split ports, shared bus rebuilt here
    assign bus8 = bus8_rd_oe ? bus8_rd : 8'bz;
    assign bus16 = bus_oe ? dat[15:0] : 16'bz;
    wire [15:0] bus16_rd;  wire bus16_rd_oe;     // BRG V4: split ports, shared bus rebuilt here
    assign bus16 = bus16_rd_oe ? bus16_rd : 16'bz;
    assign bus32 = bus_oe ? dat[31:0] : 32'bz;
    wire [31:0] bus32_rd;  wire bus32_rd_oe;     // BRG V4: split ports, shared bus rebuilt here
    assign bus32 = bus32_rd_oe ? bus32_rd : 32'bz;
    assign busx  = bus_oe ? dat[15:0] : 16'bz;
    wire [15:0] busx_rd;  wire busx_rd_oe;     // BRG V4: split ports, shared bus rebuilt here
    assign busx = busx_rd_oe ? busx_rd : 16'bz;

    // output vectors: {x16_tick, baud_tick, baud_clk, baud_clk_n, sclk, sample_en, shift_en}
    wire [6:0] o16, o7, o8, o32, ox;
    wire       x16p_x16, x16p_x16n, x16_u16, x16_u16n, x16_u7, x16_u7n, x16_u8, x16_u8n, x16_u32, x16_u32n;

    baud_rate_gen #(.BUS_W(16), .X16_PIN(0)) u16 (
        .clk(clk), .rst_n(rst_n), .bus_in(bus16), .bus_out(bus16_rd), .bus_oe(bus16_rd_oe),
        .wr_baud(wr_baud), .rd_baud(rd_baud), .wr_ctrl(wr_ctrl), .rd_ctrl(rd_ctrl),
        .clk_x16(x16_u16), .clk_x16_n(x16_u16n), .x16_tick(o16[6]), .baud_clk(o16[4]),
        .baud_clk_n(o16[3]), .baud_tick(o16[5]), .sclk(o16[2]), .sample_en(o16[1]), .shift_en(o16[0]));
    baud_rate_gen #(.BUS_W(7), .X16_PIN(0)) u7 (
        .clk(clk), .rst_n(rst_n), .bus_in(bus7), .bus_out(bus7_rd), .bus_oe(bus7_rd_oe),
        .wr_baud(wr_baud), .rd_baud(rd_baud), .wr_ctrl(wr_ctrl), .rd_ctrl(rd_ctrl),
        .clk_x16(x16_u7), .clk_x16_n(x16_u7n), .x16_tick(o7[6]), .baud_clk(o7[4]),
        .baud_clk_n(o7[3]), .baud_tick(o7[5]), .sclk(o7[2]), .sample_en(o7[1]), .shift_en(o7[0]));
    baud_rate_gen #(.BUS_W(8), .X16_PIN(0)) u8 (
        .clk(clk), .rst_n(rst_n), .bus_in(bus8), .bus_out(bus8_rd), .bus_oe(bus8_rd_oe),
        .wr_baud(wr_baud), .rd_baud(rd_baud), .wr_ctrl(wr_ctrl), .rd_ctrl(rd_ctrl),
        .clk_x16(x16_u8), .clk_x16_n(x16_u8n), .x16_tick(o8[6]), .baud_clk(o8[4]),
        .baud_clk_n(o8[3]), .baud_tick(o8[5]), .sclk(o8[2]), .sample_en(o8[1]), .shift_en(o8[0]));
    baud_rate_gen #(.BUS_W(32), .X16_PIN(0)) u32 (
        .clk(clk), .rst_n(rst_n), .bus_in(bus32), .bus_out(bus32_rd), .bus_oe(bus32_rd_oe),
        .wr_baud(wr_baud), .rd_baud(rd_baud), .wr_ctrl(wr_ctrl), .rd_ctrl(rd_ctrl),
        .clk_x16(x16_u32), .clk_x16_n(x16_u32n), .x16_tick(o32[6]), .baud_clk(o32[4]),
        .baud_clk_n(o32[3]), .baud_tick(o32[5]), .sclk(o32[2]), .sample_en(o32[1]), .shift_en(o32[0]));
    baud_rate_gen #(.BUS_W(16), .X16_PIN(1)) ux (
        .clk(clk), .rst_n(rst_n), .bus_in(busx), .bus_out(busx_rd), .bus_oe(busx_rd_oe),
        .wr_baud(wr_baud), .rd_baud(rd_baud), .wr_ctrl(wr_ctrl), .rd_ctrl(rd_ctrl),
        .clk_x16(x16p_x16), .clk_x16_n(x16p_x16n), .x16_tick(ox[6]), .baud_clk(ox[4]),
        .baud_clk_n(ox[3]), .baud_tick(ox[5]), .sclk(ox[2]), .sample_en(ox[1]), .shift_en(ox[0]));

    integer seed;
    integer r;
    integer cyc = 0;

    // ------------------------------------------------------------ bus tasks
    task wrt;                         // is_ctrl = 0: wr_baud, 1: wr_ctrl
        input is_ctrl; input [31:0] val;
        begin
            dat = val; bus_oe = 1'b1;
            wr_baud = ~is_ctrl; wr_ctrl = is_ctrl;
            @(posedge clk); #1;
            wr_baud = 1'b0; wr_ctrl = 1'b0; bus_oe = 1'b0; dat = 32'h0;
        end
    endtask

    task idle;
        input integer n;
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) begin @(posedge clk); #1; end
        end
    endtask

    // compare the bus of the four instances (called with the strobes applied, #3 after)
    task cmp_buses;
        input [255:0] what;
        reg [15:0] b16;
        begin
            b16 = bus16;
            `CHECK(bus7  === bus16[6:0], what)
            `CHECK(bus8  === bus16[7:0], what)
            `CHECK(busx  === bus16,      what)
            `CHECK(bus32 === ((bus16 === 16'bz) ? 32'bz : {16'h0000, b16}), what)
        end
    endtask

    // ------------------------------------------------------------ per-cycle comparison
    reg cmp_on = 1'b0;
    always @(posedge clk) begin
        cyc = cyc + 1;
        if (cmp_on && errors < 60) begin
            `CHECK(o7  === o16, "BUS_W=7 instance differs from BUS_W=16")
            `CHECK(o8  === o16, "BUS_W=8 instance differs from BUS_W=16")
            `CHECK(o32 === o16, "BUS_W=32 instance differs from BUS_W=16")
            `CHECK(ox  === o16, "X16_PIN=1 instance differs from X16_PIN=0")
            `CHECK(^o16 !== 1'bx, "X on the strobe/waveform outputs")
            `CHECK(x16_u16 === 1'b0 && x16_u16n === 1'b0 && x16_u7 === 1'b0 && x16_u32n === 1'b0, "clk_x16 pair must be 0 with X16_PIN=0")
        end
    end

    // ------------------------------------------------------------ A. model-free SPI semantics
    reg     spi_on = 1'b0;
    reg     spi_cpol = 1'b0, spi_cpha = 1'b0;
    reg     prev_sclk = 1'b0;
    integer spi_lead_n = 0, spi_trail_n = 0, spi_smp_n = 0, spi_shf_n = 0;
    always @(posedge clk) begin : spi_mon
        reg lead, trail;
        lead  = (o16[2] !== spi_cpol) && (prev_sclk === spi_cpol);   // leaves the idle level
        trail = (o16[2] === spi_cpol) && (prev_sclk !== spi_cpol);   // returns to the idle level
        if (spi_on) begin
            `CHECK(o16[1] === (spi_cpha ? trail : lead), "sample_en must sit on the leading sclk edge (CPHA=0) / trailing edge (CPHA=1)")
            `CHECK(o16[0] === (spi_cpha ? lead : trail), "shift_en must sit on the trailing sclk edge (CPHA=0) / leading edge (CPHA=1)")
            if (lead)    spi_lead_n  = spi_lead_n + 1;
            if (trail)   spi_trail_n = spi_trail_n + 1;
            if (o16[1])  spi_smp_n   = spi_smp_n + 1;
            if (o16[0])  spi_shf_n   = spi_shf_n + 1;
        end
        prev_sclk = o16[2];
    end

    task spi_case;
        input integer brgr; input cpol; input cpha; input brgh;
        integer half, cycles;
        begin
            half   = (brgh ? 2 : 8) * (2*brgr + 1);
            cycles = half + 3*half + 2*half + 8;               // first edge + 2.5 baud periods
            wrt(1'b0, brgr);
            spi_cpol = cpol; spi_cpha = cpha;
            spi_lead_n = 0; spi_trail_n = 0; spi_smp_n = 0; spi_shf_n = 0;
            wrt(1'b1, {25'b0, brgh, 3'b111, cpha, cpol, 1'b1});
            idle(2);
            spi_on = 1'b1;
            idle(cycles);
            spi_on = 1'b0;
            `CHECK(spi_lead_n >= 2 && spi_trail_n >= 2, "SPI semantics: fewer than 2 leading/trailing sclk edges seen")
            `CHECK(spi_smp_n == (cpha ? spi_trail_n : spi_lead_n), "SPI semantics: sample_en count != edges of its kind")
            `CHECK(spi_shf_n == (cpha ? spi_lead_n : spi_trail_n), "SPI semantics: shift_en count != edges of its kind")
            wrt(1'b1, {25'b0, brgh, 3'b111, cpha, cpol, 1'b0});
            idle(3);
        end
    endtask

    // ------------------------------------------------------------ C. output edge alignment
    real    last_pe = 0.0;
    reg     align_on = 1'b0;
    reg [2:0] al_prev = 3'b000;
    integer align_changes = 0;
    always @(posedge clk) last_pe = $realtime;
    always @(o16) begin
        if (align_on && rst_n && (o16[4:2] !== al_prev)) begin
            align_changes = align_changes + 1;
            `CHECK($realtime == last_pe, "baud_clk/baud_clk_n/sclk changed away from a clk rising edge")
        end
        al_prev = o16[4:2];
    end

    // ------------------------------------------------------------ D/E. exact x16 / baud schedule
    // after the write of EN = 1 (just returned): x16_tick(d) = ((d-1) >= 1) && ((d-1) % R == 0)
    task chk_x16_schedule;
        input integer R; input integer ncycles;
        integer d, hits;
        begin
            hits = 0;
            for (d = 1; d <= ncycles; d = d + 1) begin
                @(posedge clk);
                `CHECK(o16[6] === (((d-1) >= 1) && (((d-1) % R) == 0)), "x16_tick schedule after enable")
                if (o16[6] === 1'b1) hits = hits + 1;
            end
            #1;
            `CHECK(hits >= 3, "x16 schedule: fewer than 3 ticks seen")
        end
    endtask

    integer big_d, big_x16_hits, big_bt_hits, big_last_x16;
    reg     big_bc_prev;
    integer BIGR;
    task big_r_case;
        begin
            BIGR = 65535;
            wrt(1'b0, 32'h7FFF);
            wrt(1'b1, 32'h79);                            // EN, BRGH=1, all out enables, CPOL=CPHA=0
            big_x16_hits = 0; big_bt_hits = 0; big_last_x16 = 0; big_bc_prev = 1'b0;
            for (big_d = 1; big_d <= 6*BIGR + 4; big_d = big_d + 1) begin
                @(posedge clk);
                if (o16[6] === 1'b1) begin
                    `CHECK((big_d - 1) % BIGR == 0 && big_d > 1, "R=65535: x16_tick not on a multiple of R")
                    if (big_last_x16 != 0) `CHECK(big_d - big_last_x16 == BIGR, "R=65535: x16_tick period != R")
                    big_last_x16 = big_d;
                    big_x16_hits = big_x16_hits + 1;
                end else begin
                    `CHECK(big_d == 1 || (big_d - 1) % BIGR != 0, "R=65535: missing x16_tick")
                end
                if (o16[5] === 1'b1) begin
                    big_bt_hits = big_bt_hits + 1;
                    `CHECK(big_d == 2*BIGR + 1 || big_d == 6*BIGR + 1, "R=65535 BRGH=1: baud_tick on the wrong cycle")
                end
                `CHECK(o16[5] === 1'b0 || o16[6] === 1'b1, "R=65535: baud_tick without x16_tick")
                // baud_clk (BRGH=1): low until 2R+1, high [2R+1,4R+1), low [4R+1,6R+1), high from 6R+1
                `CHECK(o16[4] === ((big_d >= 2*BIGR+1 && big_d < 4*BIGR+1) || (big_d >= 6*BIGR+1)),
                       "R=65535 BRGH=1: baud_clk edge on the wrong cycle")
            end
            #1;
            `CHECK(big_x16_hits == 6, "R=65535: expected 6 x16_ticks in 6R+4 cycles")
            `CHECK(big_bt_hits == 2,  "R=65535 BRGH=1: expected 2 baud_ticks")
            wrt(1'b1, 32'h78);
            idle(3);
        end
    endtask

    // ------------------------------------------------------------ B. directed + random differential
    task diff_case;
        input integer brgr; input [6:0] ctrl; input integer cycles;
        begin
            wrt(1'b0, brgr);
            wrt(1'b1, {25'b0, ctrl | 7'h01});
            idle(cycles);
            wrt(1'b1, {25'b0, ctrl & 7'h7E});
            idle(3);
        end
    endtask

    reg wb, wc, rb, rc;
    reg [31:0] rv;
    integer q, k;
    task random_diff;
        input integer nops;
        begin
            for (q = 0; q < nops; q = q + 1) begin
                r  = $random(seed);
                wb = (r[2:0] == 3'd0);  wc = (r[5:3] == 3'd0);
                rb = (r[8:6] == 3'd0);  rc = (r[11:9] == 3'd0);
                r  = $random(seed);
                rv = {25'b0, r[6:0]};
                if (wb) rv[6] = 1'b0;                          // keep BRGr inside the 6-bit range of BUS_W = 7
                if (wc & ~wb & r[10:8] != 3'd0) rv[0] = 1'b1;  // EN set most of the time so strobes keep flowing
                dat = rv; bus_oe = wb | wc;
                wr_baud = wb; wr_ctrl = wc; rd_baud = rb; rd_ctrl = rc;
                #3;
                cmp_buses("random traffic: bus differs between widths");
                if (rb & ~(wb | wc))
                    `CHECK(bus16[15:7] === 9'd0, "BRGr read must be zero-extended")
                if (rc & ~rb & ~(wb | wc))
                    `CHECK(bus16[15:7] === 9'd0, "ctrl read must be zero-extended")
                @(posedge clk); #1;
                wr_baud = 0; wr_ctrl = 0; rd_baud = 0; rd_ctrl = 0; bus_oe = 0; dat = 32'h0;
            end
        end
    endtask


    initial begin
        seed = 32'h0C0DE5ED;
        if ($value$plusargs("seed=%d", seed)) ;
        $display("tb_baud_rate_gen_corner: random seed = %0d", seed);
        rst_n = 1'b0; wr_baud = 0; rd_baud = 0; wr_ctrl = 0; rd_ctrl = 0; bus_oe = 0; dat = 0;
        repeat (4) @(posedge clk); #1;
        rst_n = 1'b1; idle(2);
        cmp_on = 1'b1; align_on = 1'b1;

        // ---- width masks (EN stays 0) ----
        wrt(1'b1, 32'hFFFFFFFE);                  // ctrl: only 7 bits kept, EN stays 0
        wrt(1'b0, 32'hFFFFFFFF);
        wrt(1'b0, 32'hFFFFFFFF);
        rd_baud = 1'b1; #3;
        `CHECK(bus7 === 7'h3F,         "BUS_W=7 : BRGr keeps 6 bits")
        `CHECK(bus8 === 8'h7F,         "BUS_W=8 : BRGr keeps 7 bits")
        `CHECK(bus16 === 16'h7FFF,     "BUS_W=16: BRGr keeps 15 bits")
        `CHECK(bus32 === 32'h7FFFFFFF, "BUS_W=32: BRGr keeps 31 bits")
        @(posedge clk); #1; rd_baud = 1'b0;
        rd_ctrl = 1'b1; #3;
        `CHECK(bus7 === 7'h7E && bus8 === 8'h7E && bus16 === 16'h007E && bus32 === 32'h0000007E, "ctrl reads 0x7E at every width")
        @(posedge clk); #1; rd_ctrl = 1'b0;
        wrt(1'b1, 32'h0);
        wrt(1'b0, 32'h0);
        idle(3);

        // ---- A. SPI semantics ----
        for (k = 0; k < 24; k = k + 1) begin
            // R = 1 (k<8), 3 (k<16), 7 ; (cpol, cpha, brgh) = k[0], k[1], k[2]
            spi_case(k < 8 ? 0 : (k < 16 ? 1 : 3), k[0], k[1], k[2]);
        end

        // ---- B. directed differential cases (BRGr <= 63 so every width can follow) ----
        diff_case(0,  7'b0111110, 200);
        diff_case(1,  7'b1111110, 300);
        diff_case(5,  7'b0101010, 1200);
        diff_case(13, 7'b1111100, 1500);
        diff_case(63, 7'b0111110, 5000);          // R = 127 : largest reference of BUS_W = 7
        diff_case(63, 7'b1111110, 1600);

        // ---- B. random register traffic, all widths + X16_PIN build ----
        random_diff(6000);
        wrt(1'b1, 32'h0);
        idle(3);

        // ---- E. fastest reprogramming sequence: EN=0 at E, BRGr at E+1, EN=1 at E+2 ----
        wrt(1'b0, 1);                              // R = 3
        wrt(1'b1, 32'h39);
        idle(40);
        wrt(1'b1, 32'h38);                         // E   : EN = 0
        wrt(1'b0, 2);                              // E+1 : BRGr = 2 (R = 5)
        wrt(1'b1, 32'h39);                         // E+2 : EN = 1
        chk_x16_schedule(5, 5*6 + 1);
        wrt(1'b1, 32'h38);
        idle(3);
        // BRGr written while EN=0 on the very cycle before EN rises (back to back)
        wrt(1'b0, 4);                              // R = 9
        wrt(1'b1, 32'h39);
        chk_x16_schedule(9, 9*5 + 1);
        wrt(1'b1, 32'h38);
        idle(3);

        // ---- C. alignment monitor must have seen real edges (not vacuous) ----
        `CHECK(align_changes > 100, "alignment monitor saw too few baud_clk/sclk edges")

        // ---- D. largest R, BRGH = 1 ----
        cmp_on = 1'b0;                              // narrower instances cannot hold BRGr = 0x7FFF
        big_r_case;

        idle(5);
        $display("tb_baud_rate_gen_corner: %0d cycles, %0d baud_clk/sclk edges checked for alignment", cyc, align_changes);
        `TB_SUMMARY
        $finish;
    end

    initial begin
        #200_000_000;
        `CHECK(1'b0, "watchdog timeout")
        `TB_SUMMARY
        $finish;
    end
endmodule
