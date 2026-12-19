`timescale 1ns/1ps
// Unit testbench for spi_wb_bridge (spec section 17.3), written from the spec only.
//   * SPI host model: programmable SCK high/low time (in clk periods), random sub-period phase per frame,
//     mode 0 and mode 3, samples MISO at the SCK rising edge.
//   * Wishbone slave model: memory + FIFO address (each read pops), 1-wait-state registered ack, garbage on
//     wb_dat_i whenever ack is low, protocol checks (cyc/stb together, adr/dat/we stable until ack).
//   * Directed tests, abort at every bit position, SCK-timing sweep with random traffic, MISO stability check.
// Two instances of the same bench body run side by side: BUS_W=16/ADR_W=10 (the chip) and BUS_W=32/ADR_W=12.
// NOTE: two modules in this file (top + parameterised bench body): the user asked for a parameterised body.

module tb_spi_wb_bridge_core #(
    parameter BUS_W     = 16,
    parameter ADR_W     = 10,
    parameter NRAND     = 45,    // random frames per SCK timing in the sweep
    parameter ABORT_ALL = 1,     // 1: abort at every bit position, 0: every 5th
    parameter TAG       = 0
) (
    output reg        done,
    output reg [31:0] err_o,
    output reg [31:0] nchk_o
);
    integer errors = 0;
    integer nchk   = 0;
    integer nmon   = 0;
    `include "tb_utils.vh"
    // counted check (use only as a full statement, no trailing semicolon needed)
    `define CK(c, m) begin nchk = nchk + 1; `CHECK(c, m) end

    localparam real TP   = 1000.0 / 60.0;          // clk period, ns (60 MHz)
    localparam real STAB = 2.0 * 1000.0 / 60.0;    // MISO stability window around SCK rise
    localparam [BUS_W-1:0] HELLO_V  = 32'h5045;
    localparam [ADR_W-1:0] FIFO_A   = 12'h25A;

    integer seed  = 32'hC0FFEE;
    integer gseed = 32'h1234567;

    reg clk = 0, rst_n = 0;
    always #(TP/2.0) clk = ~clk;

    reg  sck = 0, cs_n = 1, mosi = 0;
    wire miso;
    wire wb_cyc, wb_stb, wb_we;
    wire [ADR_W-1:0] wb_adr;
    wire [BUS_W-1:0] wb_do;
    wire [BUS_W-1:0] wb_di;
    wire             wb_ack;

    spi_wb_bridge #(.BUS_W(BUS_W), .ADR_W(ADR_W)) dut (
        .clk(clk), .rst_n(rst_n),
        .spi_sck(sck), .spi_cs_n(cs_n), .spi_mosi(mosi), .spi_miso(miso),
        .wb_cyc_o(wb_cyc), .wb_stb_o(wb_stb), .wb_we_o(wb_we),
        .wb_adr_o(wb_adr), .wb_dat_o(wb_do), .wb_dat_i(wb_di), .wb_ack_i(wb_ack));

    //------------------------------------------------------------------ Wishbone slave model
    reg [BUS_W-1:0] mem [0:(1<<ADR_W)-1];
    reg             ack_r = 0;
    reg [BUS_W-1:0] rdat_r = 0, garb = 0;
    integer         fifo_ctr = 0;
    assign wb_ack = ack_r;
    assign wb_di  = ack_r ? rdat_r : garb;

    reg [ADR_W-1:0] log_adr [0:1023];
    reg             log_we  [0:1023];
    reg [BUS_W-1:0] log_dat [0:1023];
    integer         nlog = 0;
    reg [BUS_W-1:0] v_tmp;

    always @(posedge clk) begin
        garb  <= $random(gseed);
        ack_r <= 1'b0;
        if (wb_cyc === 1'b1 && wb_stb === 1'b1 && !ack_r) begin
            ack_r <= 1'b1;
            if (wb_we) begin
                mem[wb_adr] = wb_do;
                rdat_r <= $random(gseed);
                v_tmp = wb_do;
            end else begin
                if (wb_adr == FIFO_A) begin
                    v_tmp = 32'hF1F00000 + fifo_ctr * 7 + 3;
                    fifo_ctr = fifo_ctr + 1;
                end else v_tmp = mem[wb_adr];
                rdat_r <= v_tmp;
            end
            if (nlog < 1024) begin
                log_adr[nlog] = wb_adr; log_we[nlog] = wb_we; log_dat[nlog] = v_tmp;
            end
            nlog = nlog + 1;
        end
    end

    // Wishbone protocol monitor
    reg              armed = 0;
    reg              pend = 0, p_we;
    reg [ADR_W-1:0]  p_adr;
    reg [BUS_W-1:0]  p_dat;
    always @(posedge clk) begin
        if (!rst_n) pend <= 1'b0;
        else if (armed) begin
            nmon = nmon + 1;
            `CHECK(wb_cyc === wb_stb, "wb: cyc and stb stay together")
            if (pend) begin
                `CHECK(wb_cyc === 1'b1 && wb_stb === 1'b1, "wb: request held until ack")
                `CHECK(wb_adr === p_adr, "wb: address stable until ack")
                `CHECK(wb_we === p_we, "wb: we stable until ack")
                if (p_we) `CHECK(wb_do === p_dat, "wb: write data stable until ack")
            end
            pend  <= (wb_cyc === 1'b1 && wb_stb === 1'b1 && !ack_r);
            p_adr <= wb_adr; p_we <= wb_we; p_dat <= wb_do;
        end
    end

    //------------------------------------------------------------------ MISO monitors
    reg  in_frame = 0;
    real t_rise_last = -1.0e9, t_chg_last = -1.0e9, t_fall_last = -1.0e9, t_csf = -1.0e9;
    real t_ref;
    integer cs_age = 0;

    always @(miso) if (in_frame && !cs_n) begin
        t_chg_last = $realtime;
        `CK(($realtime - t_rise_last) >= STAB - 0.01, "MISO does not change within 2T after an SCK rise")
        t_ref = (t_fall_last > t_csf) ? t_fall_last : t_csf;
        `CK(($realtime - t_ref) <= 4.0 * TP + 0.1 * TP, "MISO changes at most 4T after SCK fall / CS_n fall")
    end

    always @(posedge clk) begin
        if (cs_n) begin if (cs_age < 1000) cs_age = cs_age + 1; end
        else cs_age = 0;
        if (armed && cs_n && cs_age >= 6) begin
            nmon = nmon + 1;
            `CHECK(miso === 1'b0, "MISO is 0 while CS_n is high")
        end
    end

    //------------------------------------------------------------------ SPI host model
    integer hi = 5, lo = 5, cpol = 0;
    integer rst_at = -1;           // reset the DUT after the rising edge of this bit index (-1: never)
    integer tight  = 0;            // 1: no idle preamble, CS_n high time exactly 5T
    reg     fb [0:511];            // MOSI bits of the frame
    reg     rx [0:511];            // MISO bits sampled at the SCK rising edges
    integer fb_n = 0;

    task send_frame;
        integer i, stop;
        real ph;
        begin
            ph = 0.5 + ({$random(seed)} % 15000) / 1000.0;   // random sub-period phase, never on a clk edge
            if (!tight) begin
                @(posedge clk); #(ph);
                sck = cpol; mosi = $random(seed);
                #(5.0 * TP);
            end
            mosi = fb[0];
            t_rise_last = -1.0e9; t_chg_last = -1.0e9;
            cs_n = 0; t_csf = $realtime; t_fall_last = $realtime;
            in_frame = 1;
            stop = 0;
            if (cpol) #(TP * ({$random(seed)} % 3));          // first SCK fall 0..2T after CS_n fall
            for (i = 0; i < fb_n && !stop; i = i + 1) begin
                if (cpol) begin sck = 0; t_fall_last = $realtime; mosi = fb[i]; end
                #(lo * TP);
                sck = 1;
                rx[i] = miso;
                `CK(($realtime - t_chg_last) >= STAB - 0.01, "MISO does not change within 2T before an SCK rise")
                t_rise_last = $realtime;
                #(hi * TP);
                if (i == rst_at) begin
                    in_frame = 0;
                    rst_n = 0; repeat (3) @(posedge clk); #1 rst_n = 1;
                    stop = 1;
                end
                if (!cpol) begin
                    sck = 0; t_fall_last = $realtime;
                    if (i + 1 < fb_n) mosi = fb[i+1];
                end
            end
            #((5 + ({$random(seed)} % 4)) * TP);
            in_frame = 0;
            cs_n = 1; sck = cpol;
            if (tight) #(5.0 * TP);
            else       #((5 + ({$random(seed)} % 4)) * TP);
        end
    endtask

    //------------------------------------------------------------------ frame builder / scoreboard
    integer exp_n = 0;
    reg [ADR_W-1:0] exp_adr [0:1023];
    reg             exp_we  [0:1023];
    reg [BUS_W-1:0] exp_dat [0:1023];
    reg [BUS_W-1:0] dw [0:15];
    integer e_base = 0, e_nacc = 0;
    reg     f_wr = 0;
    integer defer = 0;
    integer f_nd, f_nbits;
    reg f_inc;
    reg [ADR_W-1:0] f_adr;

    task add_exp;
        input [ADR_W-1:0] a; input w; input [BUS_W-1:0] d;
        begin
            exp_adr[exp_n] = a; exp_we[exp_n] = w; exp_dat[exp_n] = d;
            exp_n = exp_n + 1;
        end
    endtask

    function [BUS_W-1:0] rx_word;      // data word j (0 = first word after the command) as sampled by the host
        input integer j;
        integer k;
        begin
            rx_word = 0;
            for (k = 0; k < BUS_W; k = k + 1) rx_word[BUS_W-1-k] = rx[BUS_W*(j+1)+k];
        end
    endfunction

    task check_miso;
        integer pos, j, k, bad;
        reg b;
        reg [BUS_W-1:0] lw;
        begin
            bad = 0;
            for (pos = 0; pos < fb_n; pos = pos + 1) begin
                if (pos < BUS_W) b = HELLO_V[BUS_W-1-pos];
                else if (f_wr) b = 1'b0;
                else begin
                    j = pos / BUS_W - 1; k = pos % BUS_W;
                    if (j < e_nacc) begin lw = log_dat[e_base+j]; b = lw[BUS_W-1-k]; end
                    else b = 1'b0;
                end
                if (rx[pos] !== b) bad = bad + 1;
            end
            `CK(bad == 0, "MISO bits = HELLO in command, read data in read words, 0 elsewhere")
            if (bad != 0)
                $display("   [%0d] MISO mismatch: wr=%0d inc=%0d adr=%h nd=%0d nbits=%0d hi/lo=%0d/%0d cpol=%0d bad=%0d",
                         TAG, f_wr, f_inc, f_adr, f_nd, f_nbits, hi, lo, cpol, bad);
        end
    endtask

    task check_log;
        integer i, bad;
        begin
            bad = 0;
            `CK(nlog == exp_n, "exact number of Wishbone accesses")
            if (nlog != exp_n)
                $display("   [%0d] access count got %0d expected %0d: wr=%0d inc=%0d adr=%h nd=%0d nbits=%0d hi/lo=%0d/%0d cpol=%0d",
                         TAG, nlog, exp_n, f_wr, f_inc, f_adr, f_nd, f_nbits, hi, lo, cpol);
            else begin
                for (i = 0; i < exp_n; i = i + 1) begin
                    if (log_adr[i] !== exp_adr[i]) bad = bad + 1;
                    if (log_we[i]  !== exp_we[i])  bad = bad + 1;
                    if (exp_we[i] && log_dat[i] !== exp_dat[i]) bad = bad + 1;
                end
                `CK(bad == 0, "every access has the expected address / we / write data")
                if (bad != 0)
                    $display("   [%0d] access content mismatch: wr=%0d inc=%0d adr=%h nd=%0d nbits=%0d hi/lo=%0d/%0d cpol=%0d",
                             TAG, f_wr, f_inc, f_adr, f_nd, f_nbits, hi, lo, cpol);
            end
            nlog = 0; exp_n = 0;
        end
    endtask

    // Build, send and check one frame.
    //   wr/inc/a : command fields      nd: data words in the MOSI stream
    //   askm     : bit j = last MOSI bit of data word j (read "one more")
    //   nbits    : bits actually clocked (<= BUS_W*(1+nd))    rsvm: reserved command bits 0 / random / ones
    task frame;
        input wr; input inc; input [ADR_W-1:0] a; input integer nd; input [31:0] askm;
        input integer nbits; input integer rsvm;
        reg [BUS_W-1:0] cmd, w;
        integer j, k, nc, avail, av0;
        begin
            f_wr = wr; f_inc = inc; f_adr = a; f_nd = nd; f_nbits = nbits;
            cmd = 0; cmd[BUS_W-1] = wr; cmd[BUS_W-2] = inc; cmd[ADR_W-1:0] = a;
            for (k = ADR_W; k <= BUS_W - 3; k = k + 1)
                cmd[k] = (rsvm == 0) ? 1'b0 : (rsvm == 1) ? $random(seed) : 1'b1;
            for (k = 0; k < BUS_W; k = k + 1) fb[k] = cmd[BUS_W-1-k];
            av0 = 1;
            for (j = 0; j < nd; j = j + 1) begin
                w = $random(seed);
                // a word beyond what was asked is not "being read": its last MOSI bit is kept 0 (spec 17.3
                // does not define a 1 there, see the report)
                if (!wr) begin
                    w[0] = (j < av0) ? askm[j] : 1'b0;
                    if (j < av0 && askm[j]) av0 = av0 + 1;
                end
                dw[j] = w;
                for (k = 0; k < BUS_W; k = k + 1) fb[BUS_W*(j+1)+k] = w[BUS_W-1-k];
            end
            fb_n = nbits;
            // expected accesses
            e_base = exp_n; e_nacc = 0;
            if (nbits >= BUS_W) begin
                if (wr) begin
                    nc = (nbits - BUS_W) / BUS_W;
                    if (nc > nd) nc = nd;
                    for (j = 0; j < nc; j = j + 1) add_exp(a + (inc ? j : 0), 1'b1, dw[j]);
                    e_nacc = nc;
                end else begin
                    avail = 1;
                    for (j = 0; (j + 2) * BUS_W <= nbits && j < nd; j = j + 1)
                        if (j == avail - 1 && askm[j]) avail = avail + 1;
                    for (j = 0; j < avail; j = j + 1) add_exp(a + (inc ? j : 0), 1'b0, 0);
                    e_nacc = avail;
                end
            end
            send_frame;
            if (!defer) begin
                repeat (25) @(posedge clk);
                check_miso;
                check_log;
            end else begin
                check_miso;      // only valid for write frames (no read data involved)
            end
        end
    endtask

    task probe;     // a complete, correct read frame after something odd
        reg [ADR_W-1:0] a;
        begin
            a = $random(seed);
            frame(1'b0, 1'b1, a, 2, 32'h1, 3 * BUS_W, 1);
        end
    endtask

    task noise;
        input integer n;
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) begin
                #(1.0 + ({$random(seed)} % 30000) / 1000.0);
                sck = $random(seed); mosi = $random(seed);
            end
            #(2.0 * TP); sck = cpol; mosi = 0;
            repeat (20) @(posedge clk);
            `CK(nlog == 0 && exp_n == 0, "SCK/MOSI activity while CS_n is high causes no access")
            nlog = 0;
        end
    endtask

    //------------------------------------------------------------------ directed tests
    task directed;
        integer p, v, step;
        reg [ADR_W-1:0] a, amax;
        reg [BUS_W-1:0] saved0, saved1, saved2;
        begin
            amax = {ADR_W{1'b1}};
            // ---- single write, then single read of the same word
            frame(1'b1, 1'b1, 'h123, 1, 0, 2 * BUS_W, 0);
            `CK(mem['h123] === dw[0], "single write: memory holds the word")
            saved0 = dw[0];
            frame(1'b0, 1'b1, 'h123, 1, 0, 2 * BUS_W, 0);
            `CK(rx_word(0) === saved0, "single read returns the word written")
            `CK(e_nacc == 1, "single read: one access")
            // ---- command-only frames
            frame(1'b1, 1'b1, 'h055, 1, 0, BUS_W, 0);
            `CK(e_nacc == 0, "command-only write: no access")
            frame(1'b0, 1'b1, 'h055, 1, 0, BUS_W, 0);
            `CK(e_nacc == 1, "command-only read: one access")
            // ---- burst write with INC and without
            frame(1'b1, 1'b1, 'h200, 4, 0, 5 * BUS_W, 0);
            `CK(mem['h200] === dw[0] && mem['h201] === dw[1] && mem['h202] === dw[2] && mem['h203] === dw[3],
                "burst write INC: consecutive addresses")
            saved0 = dw[0]; saved1 = dw[1]; saved2 = dw[2];
            frame(1'b1, 1'b0, 'h210, 4, 0, 5 * BUS_W, 0);
            `CK(mem['h210] === dw[3] && mem['h211] !== dw[1], "burst write no INC: same address, last word wins")
            // ---- burst read with INC (4 words) and the exact count
            frame(1'b0, 1'b1, 'h200, 4, 32'b0111, 5 * BUS_W, 0);
            `CK(e_nacc == 4, "burst read INC: 4 accesses")
            `CK(rx_word(0) === saved0 && rx_word(1) === saved1 && rx_word(2) === saved2, "burst read INC data")
            // ---- burst read no INC on the FIFO address: each word is a pop
            frame(1'b0, 1'b0, FIFO_A, 4, 32'b0111, 5 * BUS_W, 0);
            `CK(e_nacc == 4, "burst read FIFO: 4 pops")
            `CK(rx_word(0) !== rx_word(1) && rx_word(1) !== rx_word(2), "burst read FIFO: distinct words")
            // ---- last MOSI bit asks for one more word that is never clocked out: still popped
            frame(1'b0, 1'b0, FIFO_A, 2, 32'b11, 3 * BUS_W, 0);
            `CK(e_nacc == 3, "ask on the last clocked word still pops one more")
            // ---- words clocked beyond what was asked read 0, no access (ask bits ignored there)
            frame(1'b0, 1'b0, FIFO_A, 6, 32'b101011, 7 * BUS_W, 0);
            `CK(e_nacc == 3, "beyond-asked words cause no access")
            `CK(rx_word(3) === 0 && rx_word(4) === 0 && rx_word(5) === 0, "beyond-asked words read 0")
            frame(1'b0, 1'b1, 'h200, 5, 32'b00000, 6 * BUS_W, 0);
            `CK(e_nacc == 1 && rx_word(1) === 0, "read with first ask 0: only the command access")
            // ---- reserved command bits are ignored
            frame(1'b1, 1'b1, 'h0A0, 2, 0, 3 * BUS_W, 2);
            `CK(mem['h0A0] === dw[0] && mem['h0A1] === dw[1], "reserved bits all ones: write works")
            frame(1'b0, 1'b1, 'h0A0, 2, 32'b01, 3 * BUS_W, 2);
            frame(1'b1, 1'b0, 'h0A8, 1, 0, 2 * BUS_W, 1);
            frame(1'b0, 1'b1, 'h0A8, 1, 0, 2 * BUS_W, 1);
            // ---- address wrap with INC
            frame(1'b1, 1'b1, amax, 3, 0, 4 * BUS_W, 0);
            `CK(mem[amax] === dw[0] && mem[0] === dw[1] && mem[1] === dw[2], "write INC wraps at 2^ADR_W")
            saved0 = dw[0]; saved1 = dw[1]; saved2 = dw[2];
            frame(1'b0, 1'b1, amax, 3, 32'b011, 4 * BUS_W, 0);
            `CK(rx_word(0) === saved0 && rx_word(1) === saved1 && rx_word(2) === saved2, "read INC wraps at 2^ADR_W")
            // ---- SCK / MOSI toggling while CS_n is high does nothing, and the next frame is fine
            noise(40);
            probe;
            noise(40);
            frame(1'b1, 1'b1, 'h111, 1, 0, 2 * BUS_W, 1);
            // ---- frames aborted at every bit position
            step = ABORT_ALL ? 1 : 5;
            for (p = 1; p < 3 * BUS_W; p = p + step) begin
                frame(1'b1, 1'b1, 'h300 + p, 2, 0, p, 1);
                probe;
                frame(1'b0, 1'b1, 'h300 + p, 2, 32'b11, p, 1);
                probe;
                frame(1'b0, 1'b0, FIFO_A, 2, 32'b11, p, 1);
                frame(1'b0, 1'b1, 'h340 + p, 2, 32'b01, p, 2);
                `CK(1, "abort position done")
            end
            // aborts just around the word boundaries for any width
            for (v = 0; v < 3; v = v + 1) begin
                for (p = BUS_W - 2; p <= BUS_W + 2; p = p + 1) begin
                    frame(1'b0, 1'b1, 'h010, 2, 32'b11, p, 0); probe;
                    frame(1'b1, 1'b1, 'h010, 2, 0,        p, 0); probe;
                end
                for (p = 2 * BUS_W - 2; p <= 2 * BUS_W + 2; p = p + 1) begin
                    frame(1'b0, 1'b1, 'h010, 2, 32'b11, p, 0); probe;
                    frame(1'b1, 1'b1, 'h010, 2, 0,        p, 0); probe;
                end
            end
            // ---- reset in the middle of a frame (SCK stops, then CS_n goes high)
            rst_at = 5;                              // inside the command
            frame(1'b0, 1'b1, 'h020, 2, 32'b11, rst_at + 1, 0);
            rst_at = -1; probe;
            rst_at = BUS_W + 7;                      // inside the first read data word, access already done
            frame(1'b0, 1'b1, 'h020, 2, 32'b11, rst_at + 1, 0);
            rst_at = -1; probe;
            rst_at = BUS_W + 7;                      // inside the first write data word
            frame(1'b1, 1'b1, 'h020, 2, 0, rst_at + 1, 0);
            rst_at = -1; probe;
            rst_at = 2 * BUS_W + 7;                  // after one complete write word
            frame(1'b1, 1'b1, 'h020, 2, 0, rst_at + 1, 0);
            rst_at = -1; probe;
            // ---- tight spacing: CS_n high exactly 5T between a write frame and a read frame
            defer = 1; tight = 0;
            frame(1'b1, 1'b1, 'h077, 1, 0, 2 * BUS_W, 0);
            saved0 = dw[0];
            tight = 1; defer = 0;
            frame(1'b0, 1'b1, 'h077, 1, 0, 2 * BUS_W, 0);
            tight = 0;
            `CK(rx_word(0) === saved0, "back-to-back frames at minimum CS_n spacing: read sees the written word")
        end
    endtask

    //------------------------------------------------------------------ random traffic
    task rand_frames;
        input integer n;
        integer i, nd, total, nb;
        reg [ADR_W-1:0] a;
        reg wr, inc;
        reg [31:0] askm;
        begin
            for (i = 0; i < n; i = i + 1) begin
                cpol = {$random(seed)} % 2;
                wr  = $random(seed); inc = $random(seed);
                case ({$random(seed)} % 6)
                    0: a = FIFO_A;
                    1: a = {ADR_W{1'b1}} - ({$random(seed)} % 3);
                    2: a = {$random(seed)} % 4;
                    default: a = $random(seed);
                endcase
                if (a == FIFO_A && wr) a = a ^ 1;              // keep FIFO reads only (writes would be pointless)
                nd    = {$random(seed)} % 5;
                askm  = $random(seed);
                total = BUS_W * (1 + nd);
                nb    = total;
                if ({$random(seed)} % 4 == 0) nb = 1 + {$random(seed)} % total;
                if (nd == 0 && nb < BUS_W && {$random(seed)} % 2) nb = BUS_W;
                frame(wr, inc, a, (nd == 0 ? 1 : nd), askm, (nd == 0 ? BUS_W : nb), {$random(seed)} % 3);
            end
        end
    endtask

    integer si;
    integer cfg_hi [0:4];
    integer cfg_lo [0:4];
    integer i0;

    initial begin
        done = 0; err_o = 0; nchk_o = 0;
        if (!$value$plusargs("seed=%d", seed)) seed = 32'hC0FFEE;
        seed  = seed + TAG * 7919;
        gseed = seed ^ 32'h5A5A1234;
        cfg_hi[0] = 5;  cfg_lo[0] = 5;
        cfg_hi[1] = 5;  cfg_lo[1] = 9;
        cfg_hi[2] = 9;  cfg_lo[2] = 5;
        cfg_hi[3] = 6;  cfg_lo[3] = 7;
        cfg_hi[4] = 20; cfg_lo[4] = 20;
        for (i0 = 0; i0 < (1 << ADR_W); i0 = i0 + 1) mem[i0] = $random(seed);

        sck = 0; cs_n = 1; mosi = 0; rst_n = 0;
        repeat (6) @(posedge clk);
        #1 rst_n = 1;
        repeat (10) @(posedge clk);
        armed = 1;
        // reset state: no request, MISO 0
        `CK(wb_cyc === 1'b0 && wb_stb === 1'b0, "idle after reset: no Wishbone request")
        `CK(miso === 1'b0, "MISO 0 after reset")

        // directed, slowest-legal SCK, mode 0
        hi = 5; lo = 5; cpol = 0;
        directed;
        // directed again with other timing, mode 3
        hi = 7; lo = 6; cpol = 1;
        directed;

        // sweep with random traffic (mode 0 and 3 mixed per frame)
        for (si = 0; si < 5; si = si + 1) begin
            hi = cfg_hi[si]; lo = cfg_lo[si];
            rand_frames(NRAND);
        end
        repeat (30) @(posedge clk);
        `CK(nlog == 0, "no stray access at the end")
        `CHECK(1, "end")
        err_o = errors; nchk_o = nchk + nmon; done = 1;
    end
endmodule

//==========================================================================================================
module tb_spi_wb_bridge;
    integer errors = 0;
    `include "tb_utils.vh"
    integer seed = 32'hC0FFEE;

    wire d16, d32;
    wire [31:0] e16, e32, n16, n32;

    tb_spi_wb_bridge_core #(.BUS_W(16), .ADR_W(10), .NRAND(45), .ABORT_ALL(1), .TAG(0)) c16 (
        .done(d16), .err_o(e16), .nchk_o(n16));
    tb_spi_wb_bridge_core #(.BUS_W(32), .ADR_W(12), .NRAND(8), .ABORT_ALL(0), .TAG(1)) c32 (
        .done(d32), .err_o(e32), .nchk_o(n32));

    initial begin
        if (!$value$plusargs("seed=%d", seed)) seed = 32'hC0FFEE;
        $display("tb_spi_wb_bridge seed=%0d", seed);
        wait (d16 === 1'b1 && d32 === 1'b1);
        #10;
        errors = e16 + e32;
        $display("checks evaluated: BUS_W=16: %0d, BUS_W=32: %0d (errors %0d / %0d)", n16, n32, e16, e32);
        `TB_SUMMARY
        $finish;
    end

    initial begin
        #800000000;
        `CHECK(1'b0, "testbench timeout") `TB_SUMMARY
        $finish;
    end
endmodule
