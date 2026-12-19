`timescale 1ns/1ps
//==============================================================================
// tb_pe_uart - UART on the full protocol_emulator_top chip (checklist U1 .. U8)
//
// DUT pads: pad0 = TX (fsel DAT, push-pull), pad1 = RX input (IN_SEL dat_in = 1).
// A behavioural UART BFM (tb/models/uart_bfm.v) decodes pad0 and drives pad1.
// For the loopback test pad1 is wired to pad0 instead of the BFM.
//
// Firmware (firmware/uart_*.pasm, assembled with peasm.py):
//   uart_tx.hex    SET DAT=1 ; loop: XF TX=FIFO ; JMP loop
//   uart_rx.hex    CTL AUTORX_ON ; spin
//   uart_fd.hex    CTL AUTORX_ON ; SET DAT=1 ; XF TX=FIFO loop      (full duplex)
//   uart_brk.hex   break 13 bit times, byte, break 25 bit times, byte
//   uart_rx_xf.hex engine driven XF RX=FIFO P=1 loop with JMP RXERR
//
// Checklist coverage
//   U1  idle-high line, start bit, 5..16 data bits LSB first (and MSB first)
//       TX scoreboard (256 random 8N1 bytes + format sweep), RX 256 random bytes
//   U2  even / odd parity generation (TX, checked by BFM) and check (RX) +
//       injected parity error -> PARITY_ERR irq, word still delivered
//   U3  1 / 2 stop bits; bad first / second / all stop bit(s) -> FRAME_ERR irq
//   U4  bit time measured on the pad vs R*CELL*Tclk for three settings
//       (R=3/CELL=16, R=5/CELL=13, R=27/CELL=32 = 115200 baud, error < 2 %)
//   U5  start-bit detect, mid-bit sampling, majority vote: glitches on the idle
//       line (false start) and inside data bits, +-2 % rate offset on RX
//   U6  full duplex (auto-RX + TX loop), 256 random bytes each way, + loopback
//   U7  break: SET DAT=0 / WAIT CELLS 13 / 25 / SET DAT=1 (TX), break received
//       (RX) as FRAME_ERR with a zero word and recovery afterwards
//   U8  RX overrun with an un-read RX region -> RX_OVERRUN irq
//   plus TX_EMPTY / RX_AVAIL interrupts on the irq pin, XF based async RX with
//   JMP RXERR.
//   [20] FMT0 != FMT1: TX uses FMT0, auto-RX and XF RX P=1 use FMT1, XF RX P=0 uses FMT0
//        (uart_rx_xf0.hex); formats differ in parity / stop / bit order, FMT0.rx_pkt set as junk
//   [21] FMT1.stop_bits = 3 behaves as 2 stop bits on the auto-RX path (back-to-back 8N2 frames)
//   [22] auto-RX word colliding with an engine RX push (uart_rx_push.hex) -> RX_OVERRUN pulse
//
// Seed: default fixed, override with +seed=N (printed at start).
//==============================================================================
module tb_pe_uart;
    integer errors = 0;
    `include "tb_utils.vh"

    //--------------------------------------------------------------------------
    // clock, reset, bus, pads
    //--------------------------------------------------------------------------
    reg clk = 0;
    always #5 clk = ~clk;
    reg rst_n = 0;

    reg         wb_cyc = 0, wb_stb = 0, wb_we = 0;
    reg  [9:0]  wb_adr = 0;
    reg  [15:0] wb_dat_w = 0;
    wire [15:0] wb_dat_r;
    wire        wb_ack;
    wire        irq;
    reg  [15:0] prog_mem_img [0:127];

    wire [11:0] pad_out, pad_oe;
    wire [11:0] pad;
    reg         lb_en = 1'b0;          // 1: pad1 (RX) is wired to pad0 (TX)
    wire        bfm_txd;

    genvar gi;
    generate
        for (gi = 0; gi < 12; gi = gi + 1) begin : g_pad
            assign pad[gi] = pad_oe[gi] ? pad_out[gi] : 1'bz;
            pullup (pad[gi]);
        end
    endgenerate
    assign pad[1] = lb_en ? pad[0] : bfm_txd;

    protocol_emulator_top #(.BUS_W(16), .ADR_W(10), .PM_AW(7), .BUF_AW(4),
                            .N_PADS(12), .N_CS(7)) dut (
        .clk(clk), .rst_n(rst_n),
        .wb_cyc_i(wb_cyc), .wb_stb_i(wb_stb), .wb_we_i(wb_we),
        .wb_adr_i(wb_adr), .wb_dat_i(wb_dat_w), .wb_dat_o(wb_dat_r), .wb_ack_o(wb_ack),
        .irq(irq), .pad_out(pad_out), .pad_oe(pad_oe), .pad_in(pad)
    );

    uart_bfm #(.BIT_NS(480.0), .TICK_NS(30.0)) u_bfm (.rxd(pad[0]), .txd(bfm_txd));

    `include "wb_host_bfm.vh"

    //--------------------------------------------------------------------------
    // seed, cycle counter, probe counters, watchdog
    //--------------------------------------------------------------------------
    integer seed = 32'h0A27C0DE;
    integer seed0;
    integer cyc_cnt = 0;
    always @(posedge clk) cyc_cnt <= cyc_cnt + 1;

    // probes on hierarchical DUT signals (evidence for the log)
    integer pe_cnt = 0, fe_cnt = 0, ovr_cnt = 0, rxw_cnt = 0;
    integer coll_cnt = 0, ovr_all_cnt = 0, n_auto = 0;     // auto-RX word vs engine push collisions
    always @(posedge clk) begin
        if (dut.auto_collide)   coll_cnt    <= coll_cnt + 1;
        if (dut.rx_overrun_all) ovr_all_cnt <= ovr_all_cnt + 1;
        if (dut.rx_parity_err)  pe_cnt  <= pe_cnt + 1;
        if (dut.rx_frame_err)   fe_cnt  <= fe_cnt + 1;
        if (dut.buf_rx_overrun) ovr_cnt <= ovr_cnt + 1;
        if (dut.rx_word_valid)  rxw_cnt <= rxw_cnt + 1;
    end

    initial begin
        #200000000;                     // 200 ms
        errors = errors + 1;
        $display("watchdog expired");
        `TB_SUMMARY
        $finish;
    end

    //--------------------------------------------------------------------------
    // scoreboard storage and current link description
    //--------------------------------------------------------------------------
    reg [15:0] exp_tx [0:1023];
    reg [15:0] exp_rx [0:1023];
    reg [15:0] got_rx [0:1023];

    integer f_nbits, f_par, f_nstop, f_lsb;     // format of the current test
    integer chk_gap = 1;                        // 1: TX frames must be back to back
    integer x_guard;                            // cycle count limit of the current wait loop
    integer cur_brgr, cur_R, cur_cell, cur_fbits, cur_maj, cur_fidx;
    real    cur_bit_ns, cur_tick_ns;

    function real fabs;
        input real x;
        begin fabs = (x < 0.0) ? -x : x; end
    endfunction

    task fmt_get;
        input integer idx;
        begin
            f_lsb = 1; f_par = 0; f_nstop = 1; f_nbits = 8;
            case (idx)
                0: begin end                                              // 8N1
                1: begin f_par = 1; end                                   // 8E1
                2: begin f_par = 2; end                                   // 8O1
                3: begin f_nstop = 2; end                                 // 8N2
                4: begin f_nbits = 9; end                                 // 9N1
                5: begin f_nbits = 5; end                                 // 5N1
                6: begin f_nbits = 16; end                                // 16N1
                7: begin f_nbits = 7; f_par = 1; f_nstop = 2; end         // 7E2
                8: begin f_lsb = 0; end                                   // 8N1 MSB first
                default: begin f_nbits = 11; f_par = 2; f_nstop = 2; end  // 11O2
            endcase
        end
    endtask

    task get_rnd;                      // random word of f_nbits bits
        output [15:0] v;
        reg [31:0] r;
        begin
            r = $random(seed);
            v = r[15:0] & ((32'd1 << f_nbits) - 32'd1);
        end
    endtask

    //--------------------------------------------------------------------------
    // helpers
    //--------------------------------------------------------------------------
    task dut_reset;
        begin
            rst_n = 0;
            repeat (6) @(posedge clk);
            #1 rst_n = 1;
            repeat (6) @(posedge clk);
            #1;
        end
    endtask

    task load_prog;
        input [8*16-1:0] name;
        integer i;
        begin
            for (i = 0; i < 128; i = i + 1) prog_mem_img[i] = 16'h0000;
            $readmemh(name, prog_mem_img);
            pe_load_program(24);
        end
    endtask

    task wait_irq;
        input integer maxc;
        integer n;
        begin
            n = 0;
            while (irq !== 1'b1 && n < maxc) begin @(posedge clk); n = n + 1; end
            #1;
        end
    endtask

    // configure chip + BFM for one UART link
    //   brgr/cellm1/sampt : BRG register, cell_len_m1, samp_t;  maj : majority vote
    task setup_link;
        input integer brgr, cellm1, sampt, maj, fidx;
        reg [15:0] fmt;
        begin
            fmt_get(fidx);
            cur_fidx = fidx; cur_maj = maj; cur_brgr = brgr;
            cur_R = 2 * brgr + 1; cur_cell = cellm1 + 1;
            cur_fbits = 1 + f_nbits + ((f_par != 0) ? 1 : 0) + f_nstop;
            cur_bit_ns = cur_R * cur_cell * 10.0;
            cur_tick_ns = cur_R * 10.0;
            x_guard = cyc_cnt + 200000;
            while (u_bfm.tq_rd != u_bfm.tq_wr && cyc_cnt < x_guard) @(posedge clk);
            `CHECK(u_bfm.tq_rd == u_bfm.tq_wr, "BFM transmit queue drained before the next test")
            wb_write(PE_SUP_CTRL, 16'h0000);               // GEN = 0: clean slate
            pe_wait_cycles(3);
            wb_write(PE_IRQ_STATUS, 16'hFFFF);
            wb_write(PE_IRQ_ENABLE, 16'h0000);
            wb_write(PE_PAD0, 16'h0001);                   // pad0: fsel DAT, push-pull
            wb_write(PE_IN_SEL, 16'h0FF1);                 // dat_in = pad1
            wb_write(PE_BRG_CTRL, 16'h0000);               // EN = 0 so BRGr is latched
            wb_write(PE_BRG_BAUD, brgr);
            wb_write(PE_BRG_CTRL, 16'h0001);               // EN = 1
            wb_check(PE_BRG_BAUD, brgr, "BRG baud readback");
            fmt = (f_nbits - 1) | (f_lsb << 4) | (f_par << 5) | (f_nstop << 7) |
                  (16'd1 << 9) | (16'd1 << 10);
            wb_write(PE_FMT0, fmt);
            wb_write(PE_FMT1, fmt);
            wb_write(PE_TIM0, {1'b0, sampt[4:0], 5'd0, cellm1[4:0]});
            wb_write(PE_LINE, maj ? 16'h0280 : 16'h0200);
            u_bfm.set_bit_ns(cur_bit_ns);
            u_bfm.set_tick_ns(cur_tick_ns);
            u_bfm.set_rx_fmt(f_nbits, f_par, f_nstop, f_lsb);
            u_bfm.set_tx_fmt(f_nbits, f_par, f_nstop, f_lsb);
            u_bfm.tx_scale = 1.0;
            u_bfm.tx_gl_ns = 0.0;
            u_bfm.rx_clear;
            pe_wait_cycles(4);
        end
    endtask

    // verify the TX frames the BFM decoded against exp_tx[0..n-1]
    task check_tx;
        input integer n;
        integer i;
        real g;
        reg [7:0] fl;
        begin
            for (i = 0; i < n; i = i + 1) begin
                fl = u_bfm.rq_flags[i];
                if (u_bfm.rq_data[i] !== exp_tx[i])
                    $display("  TX frame %0d: got 0x%04h expected 0x%04h", i, u_bfm.rq_data[i], exp_tx[i]);
                `CHECK(u_bfm.rq_data[i] === exp_tx[i], "TX word on the pad != word pushed by the host")
                `CHECK(fl[0], "TX start bit not low at mid-bit")
                `CHECK(fl[1], "TX parity bit wrong")
                `CHECK(fl[2], "TX stop bit(s) not high")
                `CHECK(fl[3], "TX edge off the bit grid by more than one tick")
                `CHECK(!fl[4], "TX frame decoded as a break")
                if (fabs(u_bfm.rq_meas[i] - cur_bit_ns) >= 0.5)
                    $display("  TX frame %0d: measured bit %f ns expected %f ns", i, u_bfm.rq_meas[i], cur_bit_ns);
                `CHECK(fabs(u_bfm.rq_meas[i] - cur_bit_ns) < 0.5, "TX bit time != R*CELL*Tclk")
                if (i > 0) begin
                    g = u_bfm.rq_t0[i] - u_bfm.rq_t0[i-1] - cur_fbits * cur_bit_ns;
                    if (chk_gap && fabs(g) > cur_tick_ns + 0.01)
                        $display("  TX frame %0d: gap to previous frame %f ns", i, g);
                    if (chk_gap) begin
                        `CHECK(fabs(g) <= cur_tick_ns + 0.01, "TX frames not back to back (gap > 1 tick)")
                    end else begin
                        `CHECK(g >= -cur_tick_ns - 0.01, "TX frames overlap")
                    end
                end
            end
        end
    endtask

    // report the measured baud rate against the formula (U4)
    task report_baud;
        real mb, fb;
        begin
            if (u_bfm.rx_n > 0) begin
                mb = 1.0e9 / u_bfm.rq_meas[0];
                fb = 100.0e6 / (cur_R * cur_cell);
                $display("  U4: R=%0d CELL=%0d  measured bit %f ns = %f baud, formula Fclk/(R*CELL) = %f baud, error %f %%",
                         cur_R, cur_cell, u_bfm.rq_meas[0], mb, fb, 100.0 * (mb - fb) / fb);
                `CHECK(fabs(mb - fb) / fb < 0.001, "measured baud rate != Fclk/(R*CELL)")
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // streaming transfer: ntx bytes DUT -> BFM (TX FIFO), nrx bytes BFM -> DUT (RX FIFO)
    //   gapb >= 0 : idle bit times between BFM frames, < 0 : random 0..3
    //--------------------------------------------------------------------------
    integer x_sent, x_got, x_gap, x_i, frame_clk;
    reg [15:0] x_st, x_v, x_d;

    task xfer;
        input integer ntx, nrx, gapb;
        begin
            frame_clk = cur_fbits * cur_R * cur_cell;
            u_bfm.rx_clear;
            wb_write(PE_SUP_CTRL, 16'h0001);                       // GEN = 1
            if (ntx > 0 && nrx > 0) load_prog("uart_fd.hex");
            else if (ntx > 0)       load_prog("uart_tx.hex");
            else                    load_prog("uart_rx.hex");
            x_sent = 0; x_got = 0;
            while (x_sent < ntx && x_sent < 8) begin               // pre-fill the TX FIFO
                get_rnd(x_v);
                wb_write(PE_BUF_TXDATA, x_v);
                exp_tx[x_sent] = x_v;
                x_sent = x_sent + 1;
            end
            pe_start(7'd0);
            pe_wait_cycles(20);                                     // engine has executed CTL AUTORX_ON
            for (x_i = 0; x_i < nrx; x_i = x_i + 1) begin
                get_rnd(x_v);
                exp_rx[x_i] = x_v;
                x_gap = (gapb >= 0) ? gapb : ($random(seed) & 3);
                u_bfm.tx_enqueue(x_v, 1'b0, 0, x_gap);
            end
            x_guard = cyc_cnt + (ntx + nrx + 6) * frame_clk * 2 + 50000;
            while ((x_sent < ntx || x_got < nrx) && cyc_cnt < x_guard) begin
                wb_read(PE_BUF_STATUS, x_st);
                if (x_got < nrx && x_st[9:5] != 5'd0) begin
                    wb_read(PE_BUF_RXDATA, x_d);
                    got_rx[x_got] = x_d;
                    x_got = x_got + 1;
                end
                if (x_sent < ntx && !x_st[10]) begin
                    get_rnd(x_v);
                    wb_write(PE_BUF_TXDATA, x_v);
                    exp_tx[x_sent] = x_v;
                    x_sent = x_sent + 1;
                end
            end
            while (u_bfm.rx_n < ntx && cyc_cnt < x_guard) @(posedge clk);
            while (u_bfm.tq_rd != u_bfm.tq_wr && cyc_cnt < x_guard) @(posedge clk);
            pe_wait_cycles(2 * frame_clk);                          // quiet time: no stray frames
            wb_write(PE_SUP_CTRL, 16'h0001);                       // RUN = 0
            `CHECK(cyc_cnt < x_guard, "transfer timed out")
            `CHECK(x_sent == ntx, "host could not push all TX bytes")
            `CHECK(x_got == nrx, "not all RX bytes arrived in the RX FIFO")
            `CHECK(u_bfm.rx_n == ntx, "number of TX frames seen by the BFM")
            check_tx(ntx);
            for (x_i = 0; x_i < nrx; x_i = x_i + 1) begin
                if (got_rx[x_i] !== exp_rx[x_i])
                    $display("  RX word %0d: got 0x%04h expected 0x%04h", x_i, got_rx[x_i], exp_rx[x_i]);
                `CHECK(got_rx[x_i] === exp_rx[x_i], "RX FIFO word != word sent by the BFM")
            end
            wb_check_mask(PE_IRQ_STATUS, 16'h0000, 16'h0780, "no overrun/parity/frame/stuff error in clean transfer");
            wb_check_mask(PE_BUF_STATUS, 16'h2000, 16'h2000, "RX FIFO empty after the transfer");
        end
    endtask

    //--------------------------------------------------------------------------
    // FMT0 != FMT1: the TX profile (FMT0) and the RX profile (FMT1, also the auto-RX profile) are
    // set to different formats (same word length), so a profile mux that picks the wrong register
    // changes the wire format and is caught
    //--------------------------------------------------------------------------
    function [15:0] fmt_word;
        input integer par, nstop, lsb;
        begin
            fmt_word = (f_nbits - 1) | (lsb << 4) | (par << 5) | (nstop << 7) |
                       (16'd1 << 9) | (16'd1 << 10);
        end
    endfunction

    // RX profile = FMT1 and the BFM transmit format; FMT0 (TX profile) is left alone
    task set_rx_profile;
        input integer par, nstop, lsb;
        begin
            wb_write(PE_FMT1, fmt_word(par, nstop, lsb));
            u_bfm.set_tx_fmt(f_nbits, par, nstop, lsb);
        end
    endtask

    // TX profile = FMT0 and the BFM receive format; FMT1 (RX profile) is left alone.
    // junk_pkt sets the (unused for TX) FMT0.rx_pkt bit
    task set_tx_profile;
        input integer par, nstop, lsb, junk_pkt;
        begin
            wb_write(PE_FMT0, fmt_word(par, nstop, lsb) | (junk_pkt ? 16'h0800 : 16'h0000));
            u_bfm.set_rx_fmt(f_nbits, par, nstop, lsb);
            cur_fbits = 1 + f_nbits + ((par != 0) ? 1 : 0) + nstop;
        end
    endtask

    // read up to nw words from the RX FIFO into got_rx (bounded by x_guard)
    task rx_collect;
        input integer nw;
        begin
            x_got = 0;
            while (x_got < nw && cyc_cnt < x_guard) begin
                wb_read(PE_BUF_STATUS, x_st);
                if (x_st[9:5] != 5'd0) begin wb_read(PE_BUF_RXDATA, x_d); got_rx[x_got] = x_d; x_got = x_got + 1; end
            end
        end
    endtask

    task rx_verify;
        input integer nw;
        input [8*40-1:0] what;
        integer j;
        begin
            `CHECK(x_got == nw, "mixed profiles: all RX words arrived")
            for (j = 0; j < x_got; j = j + 1) begin
                if (got_rx[j] !== exp_rx[j]) $display("  %0s RX word %0d: got 0x%04h expected 0x%04h", what, j, got_rx[j], exp_rx[j]);
                `CHECK(got_rx[j] === exp_rx[j], "mixed profiles: RX word decoded with the right profile")
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // main
    //--------------------------------------------------------------------------
    integer i, k, n, nbad, c0, nerr_before, r5;
    reg [15:0] rd, v, v2;
    real tdur;
    integer fi;

    initial begin
        if ($value$plusargs("seed=%d", seed)) ;
        seed0 = seed;
        $display("tb_pe_uart: random seed = %0d", seed0);
        for (i = 0; i < 128; i = i + 1) prog_mem_img[i] = 16'h0000;
        dut_reset;
        wb_check(PE_SUP_ID, 16'h5045, "SUP_ID");

        //======================================================================
        $display("[1] U1/U4: TX 8N1, 256 random bytes, R=3 CELL=16 (48 clk/bit)");
        //======================================================================
        setup_link(1, 15, 8, 1, 0);
        // idle line check: engine drives DAT high, no frame on the line
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_tx.hex");
        pe_start(7'd0);
        pe_wait_cycles(10);
        `CHECK(pad_oe[0] === 1'b1 && pad_out[0] === 1'b1 && pad[0] === 1'b1, "U1 idle-high TX line driven by the DAT pad")
        pe_wait_cycles(8 * 48);
        `CHECK(u_bfm.rx_n == 0, "no frame on the line while the TX FIFO is empty")
        wb_write(PE_SUP_CTRL, 16'h0000);
        pe_wait_cycles(4);
        xfer(256, 0, 0);
        report_baud;
        `CHECK(pad[0] === 1'b1, "TX line idles high after the last frame")

        //======================================================================
        $display("[2] U1/U5: RX 8N1, 256 random bytes into the RX FIFO (random idle gaps 0..3 bits)");
        //======================================================================
        setup_link(1, 15, 8, 1, 0);
        xfer(0, 256, -1);

        //======================================================================
        $display("[3] U6: full duplex 8N1, 256 bytes each way");
        //======================================================================
        setup_link(1, 15, 8, 1, 0);
        xfer(256, 256, -1);

        //======================================================================
        $display("[4] U1-U3: format sweep (5..16 data bits, parity, 1/2 stop, MSB first), R=3 CELL=16");
        //======================================================================
        for (fi = 1; fi <= 9; fi = fi + 1) begin
            fmt_get(fi);
            $display("  format %0d: %0d data bits, parity %0d, %0d stop, lsb_first %0d", fi, f_nbits, f_par, f_nstop, f_lsb);
            setup_link(1, 15, 8, 1, fi);
            xfer(24, 0, 0);
            xfer(0, 24, -1);
            xfer(16, 16, -1);
        end

        //======================================================================
        $display("[5] U2: RX parity errors -> PARITY_ERR irq (8E1, 8O1), words still delivered");
        //======================================================================
        for (fi = 1; fi <= 2; fi = fi + 1) begin
            setup_link(1, 15, 8, 1, fi);
            wb_write(PE_SUP_CTRL, 16'h0001);
            load_prog("uart_rx.hex");
            wb_write(PE_IRQ_ENABLE, 16'h0100);
            pe_start(7'd0);
            pe_wait_cycles(20);
            pe_cnt = 0; fe_cnt = 0;
            `CHECK(irq === 1'b0, "irq low before the error")
            for (i = 0; i < 8; i = i + 1) begin
                get_rnd(v);
                exp_rx[i] = v;
                u_bfm.tx_enqueue(v, (i == 2 || i == 5), 0, 1);
            end
            wait_irq(20 * 48 * 12);
            `CHECK(irq === 1'b1, "irq pin high after a parity error")
            wb_check(PE_IRQ_ID, 16'h8008, "IRQ_ID = PARITY_ERR (8), valid");
            wb_check_mask(PE_IRQ_STATUS, 16'h0100, 16'h0780, "IRQ_STATUS: only PARITY_ERR set");
            x_guard = cyc_cnt + 20000;
            x_got = 0;
            while (x_got < 8 && cyc_cnt < x_guard) begin
                wb_read(PE_BUF_STATUS, x_st);
                if (x_st[9:5] != 5'd0) begin
                    wb_read(PE_BUF_RXDATA, x_d); got_rx[x_got] = x_d; x_got = x_got + 1;
                end
            end
            `CHECK(x_got == 8, "all 8 frames (also the faulty ones) reach the RX FIFO")
            for (i = 0; i < 8; i = i + 1) begin
                if (got_rx[i] !== exp_rx[i]) $display("  RX word %0d: got 0x%04h expected 0x%04h", i, got_rx[i], exp_rx[i]);
                `CHECK(got_rx[i] === exp_rx[i], "RX word with parity error still holds the sent data")
            end
            pe_wait_cycles(3 * 48);
            $display("  probe: rx_parity_err pulses = %0d, rx_frame_err pulses = %0d", pe_cnt, fe_cnt);
            `CHECK(pe_cnt == 2, "exactly 2 parity_err pulses for 2 injected errors")
            `CHECK(fe_cnt == 0, "no frame_err for parity errors")
            wb_write(PE_IRQ_STATUS, 16'h0100);
            pe_wait_cycles(3);
            `CHECK(irq === 1'b0, "irq low after W1C of PARITY_ERR")
            // a good frame afterwards: still decodes, no new error
            get_rnd(v);
            u_bfm.tx_enqueue(v, 1'b0, 0, 1);
            x_guard = cyc_cnt + 20000;
            x_st = 0;
            while (x_st[9:5] == 5'd0 && cyc_cnt < x_guard) wb_read(PE_BUF_STATUS, x_st);
            wb_read(PE_BUF_RXDATA, x_d);
            `CHECK(x_d === v, "good frame after a parity error decodes")
            `CHECK(irq === 1'b0 && pe_cnt == 2, "no new parity error for a good frame")
            wb_write(PE_SUP_CTRL, 16'h0001);
        end

        //======================================================================
        $display("[6] U3: bad stop bits -> FRAME_ERR irq (8N1 and 8N2: first / last / all stop bits low)");
        //======================================================================
        for (fi = 0; fi <= 3; fi = fi + 3) begin
            setup_link(1, 15, 8, 1, fi);
            wb_write(PE_SUP_CTRL, 16'h0001);
            load_prog("uart_rx.hex");
            wb_write(PE_IRQ_ENABLE, 16'h0200);
            pe_start(7'd0);
            pe_wait_cycles(20);
            pe_cnt = 0; fe_cnt = 0;
            n = 0;
            for (i = 0; i < 8; i = i + 1) begin
                get_rnd(v);
                exp_rx[i] = v;
                k = 0;
                if (fi == 0) begin if (i == 1 || i == 4) k = 1; end
                else         begin if (i == 1) k = 1; if (i == 4) k = 2; if (i == 6) k = 3; end
                if (k != 0) n = n + 1;
                u_bfm.tx_enqueue(v, 1'b0, k, 2);
            end
            wait_irq(20 * 48 * 12);
            `CHECK(irq === 1'b1, "irq pin high after a framing error")
            wb_check(PE_IRQ_ID, 16'h8009, "IRQ_ID = FRAME_ERR (9), valid");
            x_guard = cyc_cnt + 30000;
            x_got = 0;
            while (x_got < 8 && cyc_cnt < x_guard) begin
                wb_read(PE_BUF_STATUS, x_st);
                if (x_st[9:5] != 5'd0) begin
                    wb_read(PE_BUF_RXDATA, x_d); got_rx[x_got] = x_d; x_got = x_got + 1;
                end
            end
            `CHECK(x_got == 8, "all 8 frames reach the RX FIFO (also those with a bad stop bit)")
            for (i = 0; i < 8; i = i + 1) begin
                if (got_rx[i] !== exp_rx[i]) $display("  RX word %0d: got 0x%04h expected 0x%04h", i, got_rx[i], exp_rx[i]);
                `CHECK(got_rx[i] === exp_rx[i], "RX word with bad stop bit still holds the sent data")
            end
            pe_wait_cycles(3 * 48);
            $display("  probe: format %0d, injected %0d, rx_frame_err pulses = %0d, rx_parity_err pulses = %0d", fi, n, fe_cnt, pe_cnt);
            `CHECK(fe_cnt == n, "one frame_err pulse per corrupted stop bit")
            `CHECK(pe_cnt == 0, "no parity_err for stop errors")
            wb_check_mask(PE_IRQ_STATUS, 16'h0200, 16'h0780, "IRQ_STATUS: only FRAME_ERR set");
            wb_write(PE_IRQ_STATUS, 16'h0200);
            pe_wait_cycles(3);
            `CHECK(irq === 1'b0, "irq low after W1C of FRAME_ERR")
            wb_write(PE_SUP_CTRL, 16'h0001);
        end

        //======================================================================
        $display("[7] U8: RX overrun - 12 frames into the 8-word RX region without reading");
        //======================================================================
        setup_link(1, 15, 8, 1, 0);
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_rx.hex");
        wb_write(PE_IRQ_ENABLE, 16'h0080);
        pe_start(7'd0);
        pe_wait_cycles(20);
        ovr_cnt = 0;
        for (i = 0; i < 12; i = i + 1) begin
            get_rnd(v);
            exp_rx[i] = v;
            u_bfm.tx_enqueue(v, 1'b0, 0, 0);
        end
        wait_irq(12 * 480 * 2);
        `CHECK(irq === 1'b1, "irq pin high on RX overrun")
        while (u_bfm.tq_rd != u_bfm.tq_wr) @(posedge clk);
        pe_wait_cycles(3 * 48);
        wb_check(PE_IRQ_ID, 16'h8006 + 16'd1, "IRQ_ID = RX_OVERRUN (7), valid");
        wb_check_mask(PE_IRQ_STATUS, 16'h00C0, 16'h00C0, "IRQ_STATUS: RX_AVAIL and RX_OVERRUN set");
        wb_check_mask(PE_BUF_STATUS, 16'h1900, 16'h3FE0, "BUF_STATUS: rx_count 8, rx_full, tx empty");
        $display("  probe: rx_overrun pulses = %0d (12 frames, 8 fit)", ovr_cnt);
        `CHECK(ovr_cnt == 4, "4 overrun pulses for the 4 dropped words")
        for (i = 0; i < 8; i = i + 1) begin
            wb_read(PE_BUF_RXDATA, rd);
            if (rd !== exp_rx[i]) $display("  RX word %0d: got 0x%04h expected 0x%04h", i, rd, exp_rx[i]);
            `CHECK(rd === exp_rx[i], "oldest 8 words are kept, newest dropped")
        end
        wb_check_mask(PE_BUF_STATUS, 16'h2000, 16'h2000, "RX FIFO empty after reading 8 words");
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        pe_wait_cycles(3);
        `CHECK(irq === 1'b0, "irq low after W1C")
        // recovery: frames are received again once there is room
        for (i = 0; i < 4; i = i + 1) begin
            get_rnd(v);
            exp_rx[i] = v;
            u_bfm.tx_enqueue(v, 1'b0, 0, 1);
        end
        x_guard = cyc_cnt + 20000;
        x_got = 0;
        while (x_got < 4 && cyc_cnt < x_guard) begin
            wb_read(PE_BUF_STATUS, x_st);
            if (x_st[9:5] != 5'd0) begin wb_read(PE_BUF_RXDATA, x_d); got_rx[x_got] = x_d; x_got = x_got + 1; end
        end
        `CHECK(x_got == 4, "RX works again after an overrun")
        for (i = 0; i < 4; i = i + 1) `CHECK(got_rx[i] === exp_rx[i], "word after overrun recovery")
        wb_write(PE_SUP_CTRL, 16'h0001);

        //======================================================================
        $display("[8] U7: break - TX (SET DAT=0 / WAIT CELLS) and RX");
        //======================================================================
        setup_link(1, 15, 8, 1, 0);
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_brk.hex");
        exp_tx[0] = 16'h00A5; exp_tx[1] = 16'h005A;
        wb_write(PE_BUF_TXDATA, exp_tx[0]);
        wb_write(PE_BUF_TXDATA, exp_tx[1]);
        pe_start(7'd0);
        pe_wait_halt(40000);
        `CHECK(!pe_timed_out, "break program did not halt")
        pe_wait_cycles(4 * 48);
        `CHECK(u_bfm.rx_n == 4, "BFM saw break, byte, break, byte")
        for (i = 0; i < 4; i = i + 2) begin
            tdur = u_bfm.rq_brk_ns[i];
            $display("  break %0d: %f ns = %f bit times (program: %0d cells)", i / 2, tdur, tdur / cur_bit_ns, (i == 0) ? 13 : 25);
            `CHECK(u_bfm.rq_flags[i][4], "TX break recognised (zero word, stop bit low)")
            `CHECK(tdur / cur_bit_ns >= 12.0, "TX break lasts at least 12 bit times")
            `CHECK(fabs(tdur - ((i == 0) ? 13.0 : 25.0) * cur_bit_ns) <= cur_tick_ns + 30.0, "TX break length = WAIT CELLS n bit times (+-1 tick + 3 clk)")
        end
        for (i = 1; i < 4; i = i + 2) begin
            `CHECK(u_bfm.rq_data[i] === exp_tx[i / 2], "byte after the break")
            `CHECK(u_bfm.rq_flags[i][3:0] == 4'hF, "byte after the break is a clean frame")
        end
        `CHECK(pad[0] === 1'b1, "line high after the program")
        // RX break
        setup_link(1, 15, 8, 1, 0);
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_rx.hex");
        pe_start(7'd0);
        pe_wait_cycles(20);
        fe_cnt = 0; rxw_cnt = 0;
        u_bfm.tx_break(20.0 * cur_bit_ns, 3);
        u_bfm.tx_enqueue(16'h003C, 1'b0, 0, 2);
        x_guard = cyc_cnt + 20000;
        x_got = 0;
        while (x_got < 2 && cyc_cnt < x_guard) begin
            wb_read(PE_BUF_STATUS, x_st);
            if (x_st[9:5] != 5'd0) begin wb_read(PE_BUF_RXDATA, x_d); got_rx[x_got] = x_d; x_got = x_got + 1; end
        end
        pe_wait_cycles(3 * 48);
        `CHECK(x_got == 2, "break word and the byte after it reach the RX FIFO")
        `CHECK(got_rx[0] === 16'h0000, "received break reads as word 0")
        `CHECK(got_rx[1] === 16'h003C, "byte after the RX break")
        `CHECK(fe_cnt == 1, "one frame_err for a 20 bit break")
        `CHECK(rxw_cnt == 2, "break is delivered as exactly one word")
        wb_check_mask(PE_IRQ_STATUS, 16'h0200, 16'h0780, "RX break sets FRAME_ERR only");
        wb_write(PE_SUP_CTRL, 16'h0001);

        //======================================================================
        $display("[9] TX_EMPTY / RX_AVAIL interrupts on the irq pin");
        //======================================================================
        setup_link(1, 15, 8, 1, 0);
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_tx.hex");
        wb_write(PE_IRQ_ENABLE, 16'h0020);
        for (i = 0; i < 3; i = i + 1) begin
            get_rnd(v); exp_tx[i] = v; wb_write(PE_BUF_TXDATA, v);
        end
        `CHECK(irq === 1'b0, "irq low with TX bytes queued (not empty yet)")
        pe_start(7'd0);
        x_guard = cyc_cnt + 5000;
        while (u_bfm.rx_n < 1 && cyc_cnt < x_guard) @(posedge clk);
        `CHECK(irq === 1'b0, "TX_EMPTY not raised while byte 3 is still queued (slot full, XF stalled)")
        wait_irq(3 * 480 + 2000);
        `CHECK(irq === 1'b1, "TX_EMPTY raised when the TX FIFO runs empty")
        wb_check(PE_IRQ_ID, 16'h8005, "IRQ_ID = TX_EMPTY (5), valid");
        wb_check_mask(PE_IRQ_STATUS, 16'h0020, 16'h0020, "IRQ_STATUS TX_EMPTY");
        wb_write(PE_IRQ_STATUS, 16'h0020);
        pe_wait_cycles(3);
        `CHECK(irq === 1'b0, "irq low after W1C of TX_EMPTY")
        x_guard = cyc_cnt + 20000;
        while (u_bfm.rx_n < 3 && cyc_cnt < x_guard) @(posedge clk);
        pe_wait_cycles(2 * 48);
        `CHECK(u_bfm.rx_n == 3, "3 frames on the line")
        `CHECK(irq === 1'b0, "no second TX_EMPTY without new data")
        check_tx(3);
        wb_write(PE_SUP_CTRL, 16'h0001);
        // RX_AVAIL
        setup_link(1, 15, 8, 1, 0);
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_rx.hex");
        wb_write(PE_IRQ_ENABLE, 16'h0040);
        pe_start(7'd0);
        pe_wait_cycles(20);
        get_rnd(v); get_rnd(v2);
        u_bfm.tx_enqueue(v, 1'b0, 0, 0);
        u_bfm.tx_enqueue(v2, 1'b0, 0, 0);
        wait_irq(3 * 480 + 2000);
        `CHECK(irq === 1'b1, "RX_AVAIL raised when the first word arrives")
        wb_check(PE_IRQ_ID, 16'h8006, "IRQ_ID = RX_AVAIL (6), valid");
        wb_write(PE_IRQ_STATUS, 16'h0040);
        pe_wait_cycles(3);
        `CHECK(irq === 1'b0, "irq low after W1C of RX_AVAIL")
        pe_wait_cycles(15 * 48);                       // second word arrives, FIFO already non-empty
        wb_check_mask(PE_BUF_STATUS, 16'h0040, 16'h03E0, "two words waiting");
        `CHECK(irq === 1'b0, "RX_AVAIL only on empty -> non-empty")
        wb_read(PE_BUF_RXDATA, rd); `CHECK(rd === v,  "RX word 0")
        wb_read(PE_BUF_RXDATA, rd); `CHECK(rd === v2, "RX word 1")
        get_rnd(v);
        u_bfm.tx_enqueue(v, 1'b0, 0, 0);
        wait_irq(3 * 480 + 2000);
        `CHECK(irq === 1'b1, "RX_AVAIL again after the FIFO was emptied")
        wb_read(PE_BUF_RXDATA, rd); `CHECK(rd === v, "RX word 2")
        wb_write(PE_SUP_CTRL, 16'h0001);

        //======================================================================
        $display("[10] U5: glitch rejection (idle-line false starts, glitches inside data bits), majority vote");
        //======================================================================
        for (fi = 1; fi >= 0; fi = fi - 1) begin
            setup_link(1, 15, 8, fi, 0);
            wb_write(PE_SUP_CTRL, 16'h0001);
            load_prog("uart_rx.hex");
            pe_start(7'd0);
            pe_wait_cycles(20);
            pe_cnt = 0; fe_cnt = 0;
            u_bfm.tx_gl_ns = 30.0;                      // 3 clk wide: exactly one tick sample is hit
            n = 64;
            for (i = 0; i < n; i = i + 1) begin
                get_rnd(v);
                exp_rx[i] = v;
                // glitch position: -60 .. +60 ns around the bit centre = sample phases ~6 .. ~10
                r5 = ($random(seed) & 32'h7FFFFFFF) % 5;
                u_bfm.tx_gl_off_ns = (r5 - 2) * 30.0;
                u_bfm.tx_glitch(0.25 * cur_bit_ns, 3);  // low pulse of 1/4 bit on the idle line
                u_bfm.tx_enqueue(v, 1'b0, 0, 1);
            end
            x_guard = cyc_cnt + (n * 20 * 48) * 2;
            x_got = 0;
            while (x_got < n && cyc_cnt < x_guard) begin
                wb_read(PE_BUF_STATUS, x_st);
                if (x_st[9:5] != 5'd0) begin wb_read(PE_BUF_RXDATA, x_d); got_rx[x_got] = x_d; x_got = x_got + 1; end
            end
            pe_wait_cycles(4 * 48);
            nbad = 0;
            for (i = 0; i < x_got; i = i + 1) if (got_rx[i] !== exp_rx[i]) nbad = nbad + 1;
            $display("  maj_en=%0d: %0d words received (sent %0d), %0d wrong, parity_err=%0d frame_err=%0d",
                     fi, x_got, n, nbad, pe_cnt, fe_cnt);
            if (fi == 1) begin
                `CHECK(x_got == n, "glitchy line: every frame received exactly once (false starts rejected)")
                `CHECK(nbad == 0, "majority vote removes single-sample glitches inside data bits")
                `CHECK(pe_cnt == 0 && fe_cnt == 0, "no error pulses with majority vote")
            end else begin
                `CHECK(nbad > 0, "test power: without majority a glitch on the sampling point corrupts data")
                `CHECK(x_got == n, "false starts are rejected also without majority (start re-check)")
            end
            u_bfm.tx_gl_ns = 0.0;
            u_bfm.tx_gl_off_ns = 0.0;
            wb_write(PE_SUP_CTRL, 16'h0001);
        end

        //======================================================================
        $display("[11] U5: RX with +-2 %% bit rate offset (majority vote)");
        //======================================================================
        for (fi = 0; fi < 2; fi = fi + 1) begin
            setup_link(1, 15, 8, 1, 0);
            wb_write(PE_SUP_CTRL, 16'h0001);
            load_prog("uart_rx.hex");
            pe_start(7'd0);
            pe_wait_cycles(20);
            u_bfm.tx_scale = (fi == 0) ? 1.02 : 0.98;
            n = 64;
            for (i = 0; i < n; i = i + 1) begin
                get_rnd(v);
                exp_rx[i] = v;
                u_bfm.tx_enqueue(v, 1'b0, 0, (i % 3));
            end
            x_guard = cyc_cnt + (n * 15 * 48) * 2;
            x_got = 0;
            while (x_got < n && cyc_cnt < x_guard) begin
                wb_read(PE_BUF_STATUS, x_st);
                if (x_st[9:5] != 5'd0) begin wb_read(PE_BUF_RXDATA, x_d); got_rx[x_got] = x_d; x_got = x_got + 1; end
            end
            pe_wait_cycles(4 * 48);
            `CHECK(x_got == n, "all frames received at the rate offset")
            for (i = 0; i < x_got; i = i + 1) begin
                if (got_rx[i] !== exp_rx[i]) $display("  RX word %0d: got 0x%04h expected 0x%04h", i, got_rx[i], exp_rx[i]);
                `CHECK(got_rx[i] === exp_rx[i], "RX word at +-2 % rate offset")
            end
            wb_check_mask(PE_IRQ_STATUS, 16'h0000, 16'h0780, "no error flags at +-2 % offset");
            u_bfm.tx_scale = 1.0;
            wb_write(PE_SUP_CTRL, 16'h0001);
        end

        //======================================================================
        $display("[12] engine driven async RX (XF RX=FIFO P=1, JMP RXERR -> IRQ0), 8E1");
        //======================================================================
        setup_link(1, 15, 8, 1, 1);
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_rx_xf.hex");
        pe_start(7'd0);
        pe_wait_cycles(20);
        pe_cnt = 0;
        n = 16;
        for (i = 0; i < n; i = i + 1) begin
            get_rnd(v);
            exp_rx[i] = v;
            u_bfm.tx_enqueue(v, (i == 5), 0, 1);
        end
        x_guard = cyc_cnt + (n * 14 * 48) * 2;
        x_got = 0;
        while (x_got < n && cyc_cnt < x_guard) begin
            wb_read(PE_BUF_STATUS, x_st);
            if (x_st[9:5] != 5'd0) begin wb_read(PE_BUF_RXDATA, x_d); got_rx[x_got] = x_d; x_got = x_got + 1; end
        end
        pe_wait_cycles(4 * 48);
        `CHECK(x_got == n, "XF RX=FIFO delivered all frames")
        for (i = 0; i < x_got; i = i + 1) begin
            if (got_rx[i] !== exp_rx[i]) $display("  RX word %0d: got 0x%04h expected 0x%04h", i, got_rx[i], exp_rx[i]);
            `CHECK(got_rx[i] === exp_rx[i], "XF RX word")
        end
        `CHECK(pe_cnt == 1, "one parity error")
        wb_check_mask(PE_IRQ_STATUS, 16'h0102, 16'h0782, "PARITY_ERR and ENG_IRQ0 (from JMP RXERR) set, nothing else");
        wb_write(PE_SUP_CTRL, 16'h0001);

        //======================================================================
        $display("[13] U6: loopback pad0 -> pad1 through the chip (auto-RX + TX loop), 8E1");
        //======================================================================
        setup_link(1, 15, 8, 1, 1);
        lb_en = 1'b1;
        pe_wait_cycles(4);
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_fd.hex");
        n = 48;
        x_sent = 0; x_got = 0;
        while (x_sent < 8) begin
            get_rnd(v); wb_write(PE_BUF_TXDATA, v); exp_tx[x_sent] = v; x_sent = x_sent + 1;
        end
        pe_start(7'd0);
        x_guard = cyc_cnt + (n * 14 * 48) * 2;
        while ((x_sent < n || x_got < n) && cyc_cnt < x_guard) begin
            wb_read(PE_BUF_STATUS, x_st);
            if (x_st[9:5] != 5'd0) begin wb_read(PE_BUF_RXDATA, x_d); got_rx[x_got] = x_d; x_got = x_got + 1; end
            if (x_sent < n && !x_st[10]) begin
                get_rnd(v); wb_write(PE_BUF_TXDATA, v); exp_tx[x_sent] = v; x_sent = x_sent + 1;
            end
        end
        pe_wait_cycles(4 * 48);
        `CHECK(x_got == n, "loopback: all bytes received")
        for (i = 0; i < x_got; i = i + 1) begin
            if (got_rx[i] !== exp_tx[i]) $display("  loopback word %0d: got 0x%04h expected 0x%04h", i, got_rx[i], exp_tx[i]);
            `CHECK(got_rx[i] === exp_tx[i], "loopback RX word == TX word")
        end
        `CHECK(u_bfm.rx_n == n, "BFM sees the same number of frames on the pad")
        check_tx(n);
        wb_check_mask(PE_IRQ_STATUS, 16'h0000, 16'h0780, "no error flags in loopback");
        wb_write(PE_SUP_CTRL, 16'h0000);
        pe_wait_cycles(4);
        lb_en = 1'b0;

        //======================================================================
        $display("[14] U4: second setting R=5 CELL=13 (65 clk/bit), samp_t=6");
        //======================================================================
        for (fi = 0; fi <= 1; fi = fi + 1) begin
            setup_link(2, 12, 6, 1, (fi == 0) ? 0 : 3);
            xfer(64, 0, 0);
            report_baud;
            xfer(0, 64, -1);
            xfer(64, 64, -1);
        end

        //======================================================================
        $display("[15] U4: third setting R=27 CELL=32 (864 clk/bit = 115740 baud, 0.47 %% from 115200)");
        //======================================================================
        setup_link(13, 31, 16, 1, 0);
        xfer(6, 0, 0);
        report_baud;
        begin : b115200
            real mb;
            mb = 1.0e9 / u_bfm.rq_meas[0];
            $display("  vs 115200 baud: error %f %%", 100.0 * (mb - 115200.0) / 115200.0);
            `CHECK(fabs(mb - 115200.0) / 115200.0 < 0.02, "R=27 CELL=32 within 2 % of 115200 baud")
        end
        xfer(0, 6, -1);
        xfer(6, 6, -1);

        //======================================================================
        $display("[16] RX without majority vote (maj_en = 0): 8N1 / 8E1 / 8N2, R=3 CELL=16 and R=5 CELL=13");
        //======================================================================
        for (fi = 0; fi <= 3; fi = fi + 1) begin
            setup_link(1, 15, 8, 0, (fi == 2) ? 3 : fi);
            xfer(0, 32, -1);
        end
        setup_link(2, 12, 6, 0, 0);
        xfer(0, 32, -1);

        //======================================================================
        $display("[17] TX with the FIFO running empty: bytes pushed at random times (0..2 frame times apart)");
        //======================================================================
        setup_link(1, 15, 8, 1, 0);
        chk_gap = 0;
        u_bfm.rx_clear;
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_tx.hex");
        pe_start(7'd0);
        n = 24;
        for (i = 0; i < n; i = i + 1) begin
            get_rnd(v);
            exp_tx[i] = v;
            wb_write(PE_BUF_TXDATA, v);
            k = $random(seed) & 32'h3FF;
            pe_wait_cycles(k + 1);
        end
        x_guard = cyc_cnt + 20000;
        while (u_bfm.rx_n < n && cyc_cnt < x_guard) @(posedge clk);
        pe_wait_cycles(3 * 48);
        `CHECK(u_bfm.rx_n == n, "all sparse TX bytes appear on the pad exactly once")
        check_tx(n);
        wb_write(PE_SUP_CTRL, 16'h0001);
        chk_gap = 1;

        //======================================================================
        $display("[18] halt policy: FRAME_ERR in SUP_HALT_MASK halts the engine; restart resumes RX");
        //======================================================================
        setup_link(1, 15, 8, 1, 0);
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_rx_xf.hex");
        wb_write(PE_SUP_HMASK, 16'h0200);
        pe_start(7'd0);
        pe_wait_cycles(20);
        for (i = 0; i < 6; i = i + 1) begin
            get_rnd(v);
            exp_rx[i] = v;
            u_bfm.tx_enqueue(v, 1'b0, (i == 3) ? 1 : 0, (i == 3) ? 3 : 1);
        end
        pe_wait_cycles(8 * 12 * 48);
        wb_check_mask(PE_SUP_STATUS, 16'h0002, 16'h0023, "engine halted by the FRAME_ERR halt policy (no fault)");
        wb_check_mask(PE_BUF_STATUS, 16'h0080, 16'h03E0, "4 words in the RX FIFO: 3 good + the faulty one");
        for (i = 0; i < 4; i = i + 1) begin
            wb_read(PE_BUF_RXDATA, rd);
            if (rd !== exp_rx[i]) $display("  RX word %0d: got 0x%04h expected 0x%04h", i, rd, exp_rx[i]);
            `CHECK(rd === exp_rx[i], "RX word before/at the halt")
        end
        wb_check_mask(PE_IRQ_STATUS, 16'h0200, 16'h0200, "FRAME_ERR pending");
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        wb_write(PE_SUP_HMASK, 16'h0000);
        pe_start(7'd0);
        pe_wait_cycles(20);
        for (i = 0; i < 3; i = i + 1) begin
            get_rnd(v);
            exp_rx[i] = v;
            u_bfm.tx_enqueue(v, 1'b0, 0, 1);
        end
        pe_wait_cycles(4 * 12 * 48);
        for (i = 0; i < 3; i = i + 1) begin
            wb_read(PE_BUF_RXDATA, rd);
            `CHECK(rd === exp_rx[i], "RX word after restart")
        end
        wb_write(PE_SUP_CTRL, 16'h0001);

        //======================================================================
        $display("[19] format sweep at R=5 CELL=13 and programmable sample point samp_t (R=3 CELL=16)");
        //======================================================================
        for (fi = 1; fi <= 9; fi = fi + 1) begin
            if (fi != 3 && fi != 8) begin
                setup_link(2, 12, 6, 1, fi);
                xfer(12, 0, 0);
                xfer(0, 12, -1);
                xfer(8, 8, -1);
            end
        end
        setup_link(1, 15, 5, 1, 0);        // early sample point (majority window phases 4..6)
        xfer(0, 32, -1);
        setup_link(1, 15, 11, 1, 1);       // late sample point (phases 10..12), 8E1
        xfer(0, 32, -1);
        setup_link(1, 15, 12, 0, 0);       // late single sample, no majority
        xfer(0, 32, -1);

        //======================================================================
        $display("[20] FMT0 != FMT1: auto-RX / XF RX P=1 use FMT1, TX and XF RX P=0 use FMT0");
        //======================================================================
        // (a) full duplex: TX = 8N1 LSB (FMT0, junk rx_pkt set), RX = 8E2 MSB first (FMT1)
        setup_link(1, 15, 8, 1, 0);
        set_tx_profile(0, 1, 1, 1);
        set_rx_profile(1, 2, 0);
        xfer(24, 24, -1);
        // (b) RX only, auto-RX: 8O1 MSB first on FMT1 while FMT0 is 8N2 LSB first
        setup_link(1, 15, 8, 1, 0);
        set_tx_profile(0, 2, 1, 1);
        set_rx_profile(2, 1, 0);
        xfer(0, 24, -1);
        // (c) TX only: FMT0 = 8E2 MSB first while FMT1 is 8N1 LSB first
        setup_link(1, 15, 8, 1, 0);
        set_tx_profile(1, 2, 0, 0);
        xfer(24, 0, 0);
        // (d) engine driven async RX with P=1 (uart_rx_xf.hex) takes FMT1 (8O1 MSB first, parity
        //     error injected in word 5), FMT0 is a different format
        setup_link(1, 15, 8, 1, 0);
        set_tx_profile(0, 2, 1, 1);
        set_rx_profile(2, 1, 0);
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_rx_xf.hex");
        pe_start(7'd0);
        pe_wait_cycles(20);
        pe_cnt = 0;
        n = 16;
        for (i = 0; i < n; i = i + 1) begin
            get_rnd(v);
            exp_rx[i] = v;
            u_bfm.tx_enqueue(v, (i == 5), 0, 1);
        end
        x_guard = cyc_cnt + (n * 14 * 48) * 2;
        rx_collect(n);
        pe_wait_cycles(4 * 48);
        rx_verify(n, "XF P=1");
        `CHECK(pe_cnt == 1, "XF RX P=1: one parity error under the FMT1 profile")
        wb_write(PE_SUP_CTRL, 16'h0001);
        // (e) the same with P=0 (uart_rx_xf0.hex): the RX profile is now FMT0 (8E2 MSB first)
        //     and FMT1 is a different format (8N1 LSB first)
        setup_link(1, 15, 8, 1, 0);
        set_tx_profile(1, 2, 0, 0);
        u_bfm.set_tx_fmt(f_nbits, 1, 2, 0);
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_rx_xf0.hex");
        pe_start(7'd0);
        pe_wait_cycles(20);
        pe_cnt = 0;
        for (i = 0; i < n; i = i + 1) begin
            get_rnd(v);
            exp_rx[i] = v;
            u_bfm.tx_enqueue(v, (i == 7), 0, 1);
        end
        x_guard = cyc_cnt + (n * 14 * 48) * 2;
        rx_collect(n);
        pe_wait_cycles(4 * 48);
        rx_verify(n, "XF P=0");
        `CHECK(pe_cnt == 1, "XF RX P=0: one parity error under the FMT0 profile")
        wb_write(PE_SUP_CTRL, 16'h0001);

        //======================================================================
        $display("[21] spec-05: FMT1 stop_bits = 3 (reserved) means 2 stop bits on the auto-RX path, as for XF");
        //======================================================================
        // The BFM sends 8N2 frames back to back (no idle gap): a receiver that checked 3 stop cells
        // would sample the start bit of the next frame as the third stop bit -> FRAME_ERR.
        setup_link(1, 15, 8, 1, 3);                       // 8N2 on both profiles
        wb_write(PE_FMT1, fmt_word(0, 3, 1));             // stop field = 3
        n = 24;
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_rx.hex");
        pe_start(7'd0);
        pe_wait_cycles(20);
        fe_cnt = 0;
        for (i = 0; i < n; i = i + 1) begin
            get_rnd(v);
            exp_rx[i] = v;
            u_bfm.tx_enqueue(v, 1'b0, 0, 0);
        end
        x_guard = cyc_cnt + (n * 12 * 48) * 2;
        rx_collect(n);
        pe_wait_cycles(4 * 48);
        rx_verify(n, "stop=3");
        `CHECK(fe_cnt == 0, "no FRAME_ERR: stop_bits 3 is clamped to 2 like the XF path")
        wb_write(PE_SUP_CTRL, 16'h0001);

        //======================================================================
        $display("[22] spec-04: engine RX push in the cycle an auto-RX word completes -> RX_OVERRUN");
        //======================================================================
        // uart_rx_push.hex: auto-RX on, the engine pushes 0xC3 into the RX FIFO every 13 cycles. 5-bit
        // words (0..31) cannot be mistaken for the engine word. Every frame must either arrive in
        // the FIFO or raise an RX_OVERRUN pulse (full region or collision with an engine push).
        setup_link(1, 15, 8, 1, 5);                       // 5N1
        wb_write(PE_SUP_CTRL, 16'h0001);
        load_prog("uart_rx_push.hex");
        coll_cnt = 0; ovr_all_cnt = 0;
        pe_start(7'd0);
        pe_wait_cycles(20);
        n = 96;
        for (i = 0; i < n; i = i + 1) begin
            get_rnd(v);
            u_bfm.tx_enqueue(v, 1'b0, 0, 0);
        end
        x_guard = cyc_cnt + (n * 8 * 48) + 60000;
        n_auto = 0;
        while (cyc_cnt < x_guard && (n_auto + ovr_all_cnt) < n) begin
            wb_read(PE_BUF_STATUS, x_st);
            if (x_st[9:5] != 5'd0) begin
                wb_read(PE_BUF_RXDATA, x_d);
                if (x_d[7:0] != 8'hC3) n_auto = n_auto + 1;
            end
        end
        pe_wait_cycles(6 * 48);
        x_st = 16'h0020;
        while (x_st[9:5] != 5'd0) begin                   // drain what is left
            wb_read(PE_BUF_STATUS, x_st);
            if (x_st[9:5] != 5'd0) begin
                wb_read(PE_BUF_RXDATA, x_d);
                if (x_d[7:0] != 8'hC3) n_auto = n_auto + 1;
            end
        end
        $display("  frames %0d: auto words received %0d, RX_OVERRUN pulses %0d, same-cycle collisions %0d",
                 n, n_auto, ovr_all_cnt, coll_cnt);
        `CHECK(coll_cnt > 0, "test power: some auto words collided with an engine push")
        `CHECK(ovr_all_cnt >= coll_cnt, "every collision raised an RX_OVERRUN pulse")
        `CHECK(n_auto + ovr_all_cnt == n, "every frame is either in the RX FIFO or reported as RX_OVERRUN")
        wb_write(PE_SUP_CTRL, 16'h0001);

        //======================================================================
        $display("--- done, seed %0d ---", seed0);
        `TB_SUMMARY
        $finish;
    end

endmodule
