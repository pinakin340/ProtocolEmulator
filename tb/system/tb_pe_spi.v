`timescale 1ns/1ps
//==============================================================================
// tb_pe_spi - SPI master on the full protocol_emulator_top (checklist S1 .. S6)
//
// Pads: pad0 MOSI (DAT) | pad1 MISO (input, IN_SEL.dat_in = 1) | pad2 SCLK (CLK, framer)
//       pad3 .. pad9 = CS0 .. CS6 (fsel 4 .. 10).  A spi_slave_bfm sits on EVERY chip
//       select (7 slaves, one shared tri-state MISO net).
// Firmware: firmware/spi_master.pasm (assembled to spi_master.hex), entry 0 = CPOL 0,
//       entry 16 = CPOL 1:
//           SET idle levels; WAIT TICKS; SET CS=1; WAIT TICKS;
//           loop: XF TX=FIFO RX=FIFO; JMP TXNE loop;  WAIT TXIDLE; WAIT TICKS; SET CS=0; HALT
//       The host pushes the burst into the TX FIFO, starts the engine, waits for HALT, pops
//       the RX FIFO and checks every direction against the slave BFMs.
//
// What is proven
//   S1  SCLK only inside the CS window, idle = CPOL (BFM bus monitor, CPOL checks at CS
//       assert/deassert, exact SCLK edge count, measured period / active time vs R*CELL)
//   S2  all four modes against a real slave BFM (CELL 16 and CELL 4 = fast, more CELL / R)
//   S3  full duplex: MOSI words seen by the slave == TX words, RX FIFO == slave response
//   S4  MSB/LSB first, word length 1..16 incl. 12 bit
//   S5  chip select 0..6 by CS_CFG.target and by CS_CFG.use_x (X loaded from ADR with a
//       DIFFERENT target programmed), active low and active high; the six other slaves
//       must see nothing
//   S6  8-word bursts under one CS (engine loop on TX FIFO not empty)
//   S7  transfers longer than the 8-word FIFOs: the host tops up the TX FIFO and drains the RX FIFO
//       while the engine runs (duplex and write only), an engine whose XF stalls on an empty TX FIFO
//       mid-burst (CS asserted, SCLK idle) while the host feeds words at random times, and an
//       RX FIFO overflow through the XF path (RX_OVERRUN, extra words dropped)
//   S8  programmable CRC through the top: 10 non-default CRC8 / CRC16 profiles (reflect 0 / 1, init !=
//       xorout, init == xorout) written to CRC0 and CRC1 (the other profile holds a deliberately wrong
//       one) over the 9 bytes "123456789": TX side (XF TX=FIFO CRC, XF TX=CRC; CRC word seen by the
//       slave == the catalogue check value ^ xorout, CRC_VAL == raw register) and RX side (slave sends
//       data + CRC, XF RX=DROP CRC, residue check -> engine IRQ ok / bad, also with a corrupted bit)
//   The BFM checkers themselves are exercised first (section [0], deliberate violations).
//
// Seed: default fixed, override with +seed=N (printed at start).
//==============================================================================
module tb_pe_spi;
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

    genvar gi;
    generate
        for (gi = 0; gi < 12; gi = gi + 1) begin : g_pad
            assign pad[gi] = pad_oe[gi] ? pad_out[gi] : 1'bz;
            pullup (pad[gi]);
        end
    endgenerate

    protocol_emulator_top #(.BUS_W(16), .ADR_W(10), .PM_AW(7), .BUF_AW(4),
                            .N_PADS(12), .N_CS(7)) dut (
        .clk(clk), .rst_n(rst_n),
        .wb_cyc_i(wb_cyc), .wb_stb_i(wb_stb), .wb_we_i(wb_we),
        .wb_adr_i(wb_adr), .wb_dat_i(wb_dat_w), .wb_dat_o(wb_dat_r), .wb_ack_o(wb_ack),
        .irq(irq), .pad_out(pad_out), .pad_oe(pad_oe), .pad_in(pad)
    );

    `include "wb_host_bfm.vh"

    //--------------------------------------------------------------------------
    // seed, watchdog
    //--------------------------------------------------------------------------
    integer seed = 32'h5A17C0DE;
    integer seed0;
    integer verbose = 0;

    initial begin
        #400000000;
        errors = errors + 1;
        $display("FAIL: watchdog expired");
        `TB_SUMMARY
        $finish;
    end

    //--------------------------------------------------------------------------
    // slave BFMs on the pads
    //--------------------------------------------------------------------------
    reg         s_cpol = 0, s_cpha = 0, s_lsb = 0, s_csah = 0, s_chk = 0, s_clr = 0;
    reg  [4:0]  s_nbits = 5'd8;
    reg  [6:0]  s_resp_we = 7'd0;
    reg  [7:0]  s_resp_waddr = 8'd0;
    reg  [15:0] s_resp_wdata = 16'd0;
    reg  [7:0]  s_log_raddr = 8'd0;

    wire [7*16-1:0] f_log_word;
    wire [6:0]      s_oe, cs_on;
    wire [7*32-1:0] f_rx_cnt, f_sess_cnt, f_viol_cnt, f_lead, f_trail, f_per_n,
                    f_per_min, f_per_max, f_act_min, f_act_max, f_gap_n, f_gap_min, f_gap_max;
    wire            bus_any_cs = |cs_on;

    genvar g;
    generate
        for (g = 0; g < 7; g = g + 1) begin : g_slv
            assign cs_on[g] = (pad[3+g] === s_csah);
            spi_slave_bfm #(.ID(g), .BUS_MON(g == 0)) u (
                .sclk(pad[2]), .mosi(pad[0]), .cs(pad[3+g]), .miso(pad[1]),
                .cpol(s_cpol), .cpha(s_cpha), .lsb_first(s_lsb), .cs_active_high(s_csah),
                .nbits(s_nbits), .chk_en(s_chk), .bus_any_cs(bus_any_cs),
                .clr(s_clr), .resp_we(s_resp_we[g]), .resp_waddr(s_resp_waddr),
                .resp_wdata(s_resp_wdata), .log_raddr(s_log_raddr),
                .log_word(f_log_word[g*16 +: 16]), .miso_oe(s_oe[g]),
                .rx_cnt(f_rx_cnt[g*32 +: 32]), .sess_cnt(f_sess_cnt[g*32 +: 32]),
                .viol_cnt(f_viol_cnt[g*32 +: 32]), .lead_total(f_lead[g*32 +: 32]),
                .trail_total(f_trail[g*32 +: 32]), .per_n(f_per_n[g*32 +: 32]),
                .per_min_ps(f_per_min[g*32 +: 32]), .per_max_ps(f_per_max[g*32 +: 32]),
                .act_min_ps(f_act_min[g*32 +: 32]), .act_max_ps(f_act_max[g*32 +: 32]),
                .gap_n(f_gap_n[g*32 +: 32]), .gap_min_ps(f_gap_min[g*32 +: 32]), .gap_max_ps(f_gap_max[g*32 +: 32])
            );
        end
    endgenerate

    // at most one slave may drive the shared MISO net
    always @(s_oe) begin
        if ((s_oe & (s_oe - 7'd1)) != 7'd0) begin
            $display("  MISO driven by several slaves, s_oe = %b", s_oe);
            `CHECK(1'b0, "MISO contention: more than one slave drives the net")
        end
    end

    function [31:0] viol_total;
        input dummy;
        integer k;
        begin
            viol_total = 0;
            for (k = 0; k < 7; k = k + 1) viol_total = viol_total + f_viol_cnt[k*32 +: 32];
        end
    endfunction

    //--------------------------------------------------------------------------
    // BFM self-test fixture (a slave driven by hand, independent of the DUT)
    //--------------------------------------------------------------------------
    reg         t_sclk = 0, t_mosi = 0, t_cs = 1, t_cpol = 0, t_cpha = 0, t_lsb = 0, t_ah = 0;
    reg         t_chk = 0, t_bus = 0, t_clr = 0, t_rwe = 0;
    reg  [4:0]  t_nb = 5'd8;
    reg  [7:0]  t_rwa = 0, t_lra = 0;
    reg  [15:0] t_rwd = 0;
    wire        t_miso;
    wire [15:0] t_log;
    wire        t_oe;
    wire [31:0] t_rx, t_sess, t_viol, t_lead, t_trail, t_pn, t_pmin, t_pmax, t_amin, t_amax, t_gn, t_gmin, t_gmax;
    pullup (t_miso);
    spi_slave_bfm #(.ID(9), .BUS_MON(1)) u_self (
        .sclk(t_sclk), .mosi(t_mosi), .cs(t_cs), .miso(t_miso),
        .cpol(t_cpol), .cpha(t_cpha), .lsb_first(t_lsb), .cs_active_high(t_ah),
        .nbits(t_nb), .chk_en(t_chk), .bus_any_cs(t_bus),
        .clr(t_clr), .resp_we(t_rwe), .resp_waddr(t_rwa), .resp_wdata(t_rwd),
        .log_raddr(t_lra), .log_word(t_log), .miso_oe(t_oe),
        .rx_cnt(t_rx), .sess_cnt(t_sess), .viol_cnt(t_viol), .lead_total(t_lead),
        .trail_total(t_trail), .per_n(t_pn), .per_min_ps(t_pmin), .per_max_ps(t_pmax),
          .act_min_ps(t_amin), .act_max_ps(t_amax), .gap_n(t_gn), .gap_min_ps(t_gmin), .gap_max_ps(t_gmax)
    );

    //--------------------------------------------------------------------------
    // helpers: random, configuration
    //--------------------------------------------------------------------------
    function integer urand;                     // 0 .. n-1
        input integer n;
        reg [31:0] r;
        begin
            r = $random(seed);
            urand = r % n;
        end
    endfunction

    // current SPI configuration (module level so the burst task can use it)
    integer c_mode, c_lsb, c_nbits, c_cell, c_brgr, c_csah, c_tgt, c_usex, c_xval, c_sdly;
    integer c_cka, c_cki, c_samp, c_cpol, c_cpha;
    integer total_bytes = 0, total_bursts = 0;
    integer g_prof = 0;          // 1: the firmware's XF uses FMT1 (FMT0 then holds a deliberately wrong format)
    integer g_xfm = 0;           // 0 duplex (XF TX RX), 1 write only (queued XF TX=FIFO), 2 read only (XF RX=FIFO, Y frames)
    integer g_loop = 0;          // 1: MISO input = pad0 (MOSI) -> the RX word must equal the TX word
    integer sdly_off = 0;        // +sdly=N: shifts samp_t of every configuration (margin probing)

    task init_pins;
        integer i;
        begin
            wb_write(PE_PAD0 + 0, 16'd1);                 // pad0 MOSI  = DAT
            wb_write(PE_PAD0 + 1, 16'd0);                 // pad1 MISO  = input (Hi-Z)
            wb_write(PE_PAD0 + 2, 16'd3);                 // pad2 SCLK  = CLK
            for (i = 0; i < 7; i = i + 1)
                wb_write(PE_PAD0 + 3 + i, 16'd4 + i);     // pad3..9 = CS0..CS6
            wb_write(PE_IN_SEL,  16'h0FF1);               // dat_in = pad1, aux/clk_in = const 1
            wb_write(PE_CLK_SRC, 16'd0);                  // CLK = framer
        end
    endtask

    // Program the SPI mode (spec 5 table, any CELL: edges at CELL/2), format, CS, BRG.
    task spi_config;
        input integer mode;      // 0..3 = {CPOL, CPHA}
        input integer lsb;
        input integer nbits;     // 1..16
        input integer celln;      // 2..32 ticks per bit
        input integer brgr;      // R = 2*brgr+1
        input integer csah;      // CS active high
        input integer tgt;       // CS_CFG target
        input integer usex;      // CS_CFG use_x
        input integer xval;      // ADR (-> X in firmware)
        input integer sdly;      // extra samp_t delay (0 = spec table)
        integer half, prof1;
        begin
            prof1 = (g_prof != 0) && (g_xfm == 0);       // the write-only / read-only programs use FMT0
            c_mode = mode; c_lsb = lsb; c_nbits = nbits; c_cell = celln; c_brgr = brgr;
            c_csah = csah; c_tgt = tgt; c_usex = usex; c_xval = xval; c_sdly = sdly;
            half   = celln / 2;
            c_cpol = (mode >= 2);
            c_cpha = (mode % 2);
            if (c_cpha == 0) begin c_cka = half; c_cki = 0;    end
            else             begin c_cka = 0;    c_cki = half; end
            c_samp = half + sdly + sdly_off;
            // the profile the firmware uses gets the real format, the other one a wrong one
            // (other nbits, other bit order, parity + 2 stop bits + start bit)
            wb_write(prof1 ? PE_FMT1 : PE_FMT0, (nbits - 1) | (lsb << 4));
            wb_write(prof1 ? PE_FMT0 : PE_FMT1,
                     (((nbits - 1) ^ 5) & 15) | ((1 - lsb) << 4) | (1 << 5) | (2 << 7) | (1 << 9));
            wb_write(PE_TIM0, ((c_samp & 31) << 10) | (0 << 5) | ((celln - 1) & 31));
            wb_write(PE_TIM1, (1 << 11) | (c_cpol << 10) | (c_cki << 5) | c_cka);
            wb_write(PE_LINE, 16'h0200);
            wb_write(PE_CS_CFG, tgt | (csah << 3) | (usex << 4));
            wb_write(PE_ADR, xval);
            wb_write(PE_BRG_CTRL, 16'h0000);              // BRGr is latched while EN = 0
            wb_write(PE_BRG_BAUD, brgr);
            wb_write(PE_BRG_CTRL, 16'h0001);
            s_cpol = c_cpol; s_cpha = c_cpha; s_lsb = lsb; s_csah = csah; s_nbits = nbits;
        end
    endtask

    // write one response word into every slave's response memory
    task slv_put_resp;
        input integer idx;
        input [15:0]  w;
        begin
            s_resp_waddr = idx; s_resp_wdata = w; s_resp_we = 7'h7F;
            #1 s_resp_we = 7'h00;
            #1;
        end
    endtask

    integer dbg = 0;
    always @(dut.u_eng.pc_q) if (dbg != 0)
        $display("  PC=%0d @%0t X=%0d txf_empty=%b cs=%b pad=%b cnt=%0d", dut.u_eng.pc_q, $time, dut.u_eng.x_q,
                 dut.txf_empty, dut.line_lvl[3], pad, dut.u_buf.tx_count);
    // engine / framer snapshot for a hung program (hierarchical probes, debug only)
    task dbg_dump;
        begin
            $display("  DBG @%0t: pc=%0d running=%b stalled=%b X=%0d | tx active=%b slot=%b phase=%0d idle=%b ready=%b | rx busy=%b | txf_empty=%b",
                     $time, dut.u_eng.pc_q, dut.u_eng.running_q, dut.u_eng.stalled, dut.u_eng.x_q,
                     dut.u_txf.active, dut.u_txf.slot_v, dut.u_txf.phase, dut.u_txf.idle,
                     dut.u_txf.ready, dut.u_rxf.busy, dut.txf_empty);
            $display("  DBG line_lvl=%b line_oe=%b tick=%b pad=%b", dut.line_lvl, dut.line_oe, dut.tick, pad);
        end
    endtask

    //--------------------------------------------------------------------------
    // one burst: nw words under one CS, expected selected slave = sel
    //--------------------------------------------------------------------------
    reg [15:0] exp_tx [0:63];
    reg [15:0] exp_rx [0:63];
    reg [31:0] viol_prev = 32'd0;

    task run_burst;
        input integer nw;
        input integer sel;
        integer i, k, n, tmo, R, per_exp, act_exp, aticks;
        reg [15:0] wm, rd, got;
        reg [31:0] vt;
        begin
            R  = 2 * c_brgr + 1;
            wm = (c_nbits == 16) ? 16'hFFFF : ((16'd1 << c_nbits) - 16'd1);
            for (i = 0; i < nw; i = i + 1) begin
                exp_tx[i] = $random(seed) & wm;
                exp_rx[i] = $random(seed) & wm;
            end
            // fresh BFM state, response stream
            s_clr = 1'b1; #1 s_clr = 1'b0; #1;
            for (i = 0; i < nw; i = i + 1) slv_put_resp(i, exp_rx[i]);
            // FIFOs must be empty
            wb_read(PE_BUF_STATUS, rd);
            `CHECK(rd[4:0] == 5'd0 && rd[9:5] == 5'd0, "FIFOs empty before the burst")
            if (g_xfm != 2) for (i = 0; i < nw; i = i + 1) wb_write(PE_BUF_TXDATA, exp_tx[i]);
            if (g_xfm == 2) wb_write(PE_SUP_Y, nw - 1);            // frame count of the read-only loop (JMP Y--)
            wb_write(PE_IRQ_STATUS, 16'hFFFF);
            if (g_xfm == 2) for (i = 0; i < nw; i = i + 1) exp_tx[i] = wm;   // T=0: the master sends all ones
            wb_write(PE_IN_SEL, g_loop ? 16'h0FF0 : 16'h0FF1);    // loopback: dat_in = pad0
            if (g_loop) for (i = 0; i < nw; i = i + 1) exp_rx[i] = exp_tx[i];
            if (g_xfm == 2 && g_loop) for (i = 0; i < nw; i = i + 1) exp_rx[i] = wm;
            // go
            pe_start((c_cpol ? 7'd16 : 7'd0) + ((g_xfm == 1) ? 7'd64 : (g_xfm == 2) ? 7'd96 : ((g_prof != 0) ? 7'd32 : 7'd0)));
            // slaves are enabled once the engine has put SCLK / CS at their idle levels
            n = 0;
            while (!(pad[2] === c_cpol[0] && cs_on === 7'd0) && n < 500) begin
                @(posedge clk); n = n + 1;
            end
            `CHECK(n < 500, "SCLK / CS never reached their idle levels at program start")
            s_chk = 1'b1;
            tmo = 4000 + nw * (c_nbits + 3) * c_cell * R * 2;
            pe_wait_halt(tmo);
            if (pe_timed_out) dbg_dump;
            `CHECK(!pe_timed_out, "SPI program did not halt in time")
            repeat (4) @(posedge clk);
            #1;
            // ---- pads back at rest
            `CHECK(pad[2] === c_cpol[0], "SCLK at CPOL idle after the burst")
            `CHECK(cs_on === 7'd0, "every chip select inactive after the burst")
            // ---- slave side (direction 1: MOSI) ----
            for (k = 0; k < 7; k = k + 1) begin
                if (k == sel) begin
                    `CHECK(f_sess_cnt[k*32 +: 32] == 1, "selected slave: exactly one CS session")
                    `CHECK(f_rx_cnt[k*32 +: 32] == nw,  "selected slave: received word count")
                    `CHECK(f_lead[k*32 +: 32]  == nw * c_nbits, "selected slave: SCLK leading edge count")
                    `CHECK(f_trail[k*32 +: 32] == nw * c_nbits, "selected slave: SCLK trailing edge count")
                end else begin
                    `CHECK(f_sess_cnt[k*32 +: 32] == 0, "other slave: CS never asserted")
                    `CHECK(f_rx_cnt[k*32 +: 32] == 0,   "other slave: received nothing")
                end
            end
            for (i = 0; i < nw; i = i + 1) begin
                s_log_raddr = i; #1;
                got = f_log_word[sel*16 +: 16];
                if (got !== exp_tx[i])
                    $display("  MOSI word %0d: slave%0d got 0x%04h expected 0x%04h (mode %0d lsb %0d nb %0d cell %0d R %0d)",
                             i, sel, got, exp_tx[i], c_mode, c_lsb, c_nbits, c_cell, R);
                `CHECK(got === exp_tx[i], "MOSI word at the slave == TX FIFO word")
            end
            // ---- SCLK timing (S1): period = R*CELL clocks, active time per bit
            aticks  = ((c_cki == 0) ? c_cell : c_cki) - c_cka;
            per_exp = R * c_cell * 10000;
            act_exp = R * aticks * 10000;
            if (nw * (c_nbits - 1) > 0) begin
                `CHECK(f_per_n[sel*32 +: 32] == nw * (c_nbits - 1), "SCLK period sample count")
                if (f_per_min[sel*32 +: 32] != per_exp || f_per_max[sel*32 +: 32] != per_exp)
                    $display("  SCLK period ps: min %0d max %0d expected %0d",
                             f_per_min[sel*32 +: 32], f_per_max[sel*32 +: 32], per_exp);
                `CHECK(f_per_min[sel*32 +: 32] == per_exp && f_per_max[sel*32 +: 32] == per_exp,
                       "SCLK period == R * CELL clocks")
            end
            if (f_act_min[sel*32 +: 32] != act_exp || f_act_max[sel*32 +: 32] != act_exp)
                $display("  SCLK active ps: min %0d max %0d expected %0d",
                         f_act_min[sel*32 +: 32], f_act_max[sel*32 +: 32], act_exp);
            `CHECK(f_act_min[sel*32 +: 32] == act_exp && f_act_max[sel*32 +: 32] == act_exp,
                   "SCLK active time per bit")
            // ---- word to word spacing: queued write-only frames leave no gap at all, the
            //      lockstep XF waits for the previous frame to leave first (gap >= 0)
            if (nw > 1) begin
                `CHECK(f_gap_n[sel*32 +: 32] == nw - 1, "number of word boundaries inside the CS window")
                if (g_xfm == 1) begin
                    if (f_gap_min[sel*32 +: 32] != per_exp || f_gap_max[sel*32 +: 32] != per_exp)
                        $display("  word spacing ps: min %0d max %0d, back-to-back = %0d",
                                 f_gap_min[sel*32 +: 32], f_gap_max[sel*32 +: 32], per_exp);
                    `CHECK(f_gap_min[sel*32 +: 32] == per_exp && f_gap_max[sel*32 +: 32] == per_exp,
                           "queued write-only frames are back to back (zero gap)")
                end else begin
                    `CHECK(f_gap_min[sel*32 +: 32] >= per_exp, "word spacing >= one SCLK period")
                end
            end
            // ---- protocol violations in the BFMs
            vt = viol_total(0);
            `CHECK(vt == viol_prev, "slave BFM protocol violation(s) during the burst")
            viol_prev = vt;
            s_chk = 1'b0;
            // ---- master side (direction 2: MISO -> RX FIFO)
            wb_read(PE_BUF_STATUS, rd);
            `CHECK(rd[4:0] == 5'd0, "TX FIFO drained by the engine")
            if (g_xfm == 1) begin
                `CHECK(rd[9:5] == 5'd0, "write-only frames push nothing into the RX FIFO")
            end else begin
                `CHECK(rd[9:5] == nw[4:0], "RX FIFO holds one word per frame")
            end
            for (i = 0; i < ((g_xfm == 1) ? 0 : nw); i = i + 1) begin
                wb_read(PE_BUF_RXDATA, rd);
                if (rd !== exp_rx[i])
                    $display("  MISO word %0d: RX FIFO 0x%04h expected 0x%04h (mode %0d lsb %0d nb %0d cell %0d R %0d)",
                             i, rd, exp_rx[i], c_mode, c_lsb, c_nbits, c_cell, R);
                `CHECK(rd === exp_rx[i], "RX FIFO word == slave response word")
            end
            wb_read(PE_BUF_STATUS, rd);
            `CHECK(rd[13] == 1'b1 && rd[11] == 1'b1, "both FIFOs empty after the burst")
            // ---- interrupts: halt only, no error source
            wb_read(PE_IRQ_STATUS, rd);
            `CHECK(rd[0] == 1'b1, "ENG_HALT interrupt after HALT")
            `CHECK((rd & 16'hFF80) == 16'h0000, "no error / overrun interrupt")
            total_bytes  = total_bytes + nw;
            total_bursts = total_bursts + 1;
            if (verbose != 0)
                $display("  burst: mode %0d lsb %0d nb %0d cell %0d R %0d csah %0d sel %0d usex %0d n %0d prof %0d xfm %0d loop %0d",
                         c_mode, c_lsb, c_nbits, c_cell, R, c_csah, sel, c_usex, nw, g_prof, g_xfm, g_loop);
        end
    endtask

    //--------------------------------------------------------------------------
    // burst longer than the FIFOs (S7): the host pre-loads up to 8 words, then tops the TX FIFO
    // up and drains the RX FIFO while the engine runs.
    //   endless = 0 : the normal program (loop while the TX FIFO is not empty, then CS off, HALT)
    //   endless = 1 : the loop jump is patched to "always": the XF stalls on an empty TX FIFO with
    //                 CS asserted and SCLK idle; the host feeds a word after 0..maxgap clk and stops
    //                 the engine once every word was exchanged
    //   g_xfm = 1 (write only) / 0 (duplex) as for run_burst
    //--------------------------------------------------------------------------
    task run_long;
        input integer nw, sel, endless, maxgap;
        integer i, pushed, popped, n, tmo, R, spin, pa, ent;
        reg [15:0] wm, rd, st, got;
        reg [31:0] vt;
        begin
            R  = 2 * c_brgr + 1;
            wm = (c_nbits == 16) ? 16'hFFFF : ((16'd1 << c_nbits) - 16'd1);
            for (i = 0; i < nw; i = i + 1) begin
                exp_tx[i] = $random(seed) & wm;
                exp_rx[i] = $random(seed) & wm;
            end
            s_clr = 1'b1; #1 s_clr = 1'b0; #1;
            for (i = 0; i < nw; i = i + 1) slv_put_resp(i, exp_rx[i]);
            wb_read(PE_BUF_STATUS, rd);
            `CHECK(rd[4:0] == 5'd0 && rd[9:5] == 5'd0, "FIFOs empty before the long burst")
            wb_wrapped_irq_clear;
            ent = (c_cpol ? 16 : 0) + ((g_xfm == 1) ? 64 : 0);
            pa  = ent + 6;                                   // the "JMP TXNE" word of the burst loop
            if (endless) wb_write(PE_PM + pa, 16'h4000 | (ent + 5));       // JMP always
            pushed = 0; popped = 0;
            if (!endless) while (pushed < 8 && pushed < nw) begin wb_write(PE_BUF_TXDATA, exp_tx[pushed]); pushed = pushed + 1; end
            pe_start(ent);
            n = 0;
            while (!(pad[2] === c_cpol[0] && cs_on === 7'd0) && n < 500) begin @(posedge clk); n = n + 1; end
            `CHECK(n < 500, "long burst: SCLK / CS never reached their idle levels")
            s_chk = 1'b1;
            tmo = 4000 + nw * (c_nbits + 3) * c_cell * R * 2 + (endless ? nw * maxgap * 2 : 0);
            spin = 0;
            while ((popped < ((g_xfm == 1) ? nw : nw) || pushed < nw) && spin < tmo / 5) begin
                wb_read(PE_BUF_STATUS, st);
                if (g_xfm != 1 && st[9:5] != 5'd0 && popped < nw) begin
                    wb_read(PE_BUF_RXDATA, rd);
                    if (rd !== exp_rx[popped]) $display("  long burst MISO word %0d: got 0x%04h expected 0x%04h", popped, rd, exp_rx[popped]);
                    `CHECK(rd === exp_rx[popped], "long burst: RX FIFO word == slave response word (in order)")
                    popped = popped + 1;
                end
                if (g_xfm == 1) popped = (pushed >= nw) ? nw : popped;
                if (pushed < nw && !st[10]) begin
                    if (endless && maxgap > 0) pe_wait_cycles(urand(maxgap));
                    wb_write(PE_BUF_TXDATA, exp_tx[pushed]);
                    pushed = pushed + 1;
                end
                spin = spin + 1;
            end
            `CHECK(pushed == nw, "long burst: the host could push every word")
            if (g_xfm != 1) `CHECK(popped == nw, "long burst: every response word reached the RX FIFO")
            if (endless) begin
                // all frames must have left: wait until the slave has received them all
                n = 0;
                while (f_rx_cnt[sel*32 +: 32] < nw && n < tmo) begin @(posedge clk); n = n + 1; end
                pe_wait_cycles(20 * c_cell * R);
                wb_write(PE_SUP_CTRL, 16'h0001);              // RUN = 0: halt the stalled engine
            end else begin
                pe_wait_halt(tmo);
                `CHECK(!pe_timed_out, "long burst: program did not halt in time")
            end
            repeat (4) @(posedge clk);
            #1;
            `CHECK(f_rx_cnt[sel*32 +: 32] == nw,   "long burst: slave received every word")
            `CHECK(f_sess_cnt[sel*32 +: 32] == 1,  "long burst: one CS session for the whole burst")
            `CHECK(f_lead[sel*32 +: 32]  == nw * c_nbits, "long burst: SCLK leading edge count")
            `CHECK(f_trail[sel*32 +: 32] == nw * c_nbits, "long burst: SCLK trailing edge count")
            for (i = 0; i < nw; i = i + 1) begin
                s_log_raddr = i; #1;
                got = f_log_word[sel*16 +: 16];
                if (got !== exp_tx[i]) $display("  long burst MOSI word %0d: got 0x%04h expected 0x%04h", i, got, exp_tx[i]);
                `CHECK(got === exp_tx[i], "long burst: MOSI word at the slave == pushed word")
            end
            vt = viol_total(0);
            `CHECK(vt == viol_prev, "long burst: slave BFM protocol violation(s)")
            viol_prev = vt;
            s_chk = 1'b0;
            wb_read(PE_BUF_STATUS, rd);
            `CHECK(rd[4:0] == 5'd0, "long burst: TX FIFO drained")
            `CHECK(rd[9:5] == 5'd0, "long burst: RX FIFO empty at the end")
            wb_read(PE_IRQ_STATUS, rd);
            `CHECK((rd & 16'h8080) == 16'h0000, "long burst: no RX_OVERRUN / TX_OVERFLOW")
            if (!endless) begin
                `CHECK(rd[0] == 1'b1, "long burst: ENG_HALT")
                `CHECK(cs_on === 7'd0, "long burst: chip select released")
            end
            if (endless) begin
                wb_write(PE_PM + pa, prog_mem_img[pa]);        // restore the program
                wb_write(PE_SUP_CTRL, 16'h0000);              // GEN = 0: release the lines
                pe_wait_cycles(4);
            end
            total_bytes  = total_bytes + nw;
            total_bursts = total_bursts + 1;
        end
    endtask

    //--------------------------------------------------------------------------
    // S8: reference CRC model (bitwise, independent of crc_unit.v) and profile table
    //--------------------------------------------------------------------------
    reg [15:0] mdl_crc;
    task mdl_feed;                       // one bit, in transmission order
        input        b;
        input integer w, refl;
        input [15:0] poly;
        reg          fb;
        reg [15:0]   rp, mask;
        integer      q;
        begin
            mask = (w == 16) ? 16'hFFFF : ((16'd1 << w) - 16'd1);
            if (refl) begin
                rp = 16'd0;
                for (q = 0; q < 16; q = q + 1) if (q < w) rp[q] = poly[w - 1 - q];
                fb = mdl_crc[0] ^ b;
                mdl_crc = ((mdl_crc >> 1) ^ (fb ? rp : 16'd0)) & mask;
            end else begin
                fb = mdl_crc[w - 1] ^ b;
                mdl_crc = ((mdl_crc << 1) ^ (fb ? poly : 16'd0)) & mask;
            end
        end
    endtask
    task mdl_feed_byte;
        input [7:0]  by;
        input integer w, refl;
        input [15:0] poly;
        integer q;
        begin
            for (q = 0; q < 8; q = q + 1) mdl_feed(refl ? by[q] : by[7 - q], w, refl, poly);
        end
    endtask

    integer k_w, k_refl;
    reg [15:0] k_poly, k_init, k_xor, k_chk;
    task crc_profile;                    // catalogue CRC models, check value over "123456789"
        input integer p;
        begin
            case (p)
                0: begin k_w = 8;  k_poly = 16'h0007; k_init = 16'h0000; k_xor = 16'h0000; k_refl = 0; k_chk = 16'h00F4; end // CRC-8/SMBUS
                1: begin k_w = 8;  k_poly = 16'h009B; k_init = 16'h00FF; k_xor = 16'h0000; k_refl = 0; k_chk = 16'h00DA; end // CRC-8/CDMA2000
                2: begin k_w = 8;  k_poly = 16'h0031; k_init = 16'h0000; k_xor = 16'h0000; k_refl = 1; k_chk = 16'h00A1; end // CRC-8/MAXIM
                3: begin k_w = 8;  k_poly = 16'h0007; k_init = 16'h00FF; k_xor = 16'h0000; k_refl = 1; k_chk = 16'h00D0; end // CRC-8/ROHC
                4: begin k_w = 8;  k_poly = 16'h0007; k_init = 16'h0000; k_xor = 16'h0055; k_refl = 0; k_chk = 16'h00A1; end // CRC-8/ITU (init != xorout)
                5: begin k_w = 16; k_poly = 16'h1021; k_init = 16'hFFFF; k_xor = 16'h0000; k_refl = 0; k_chk = 16'h29B1; end // CRC-16/CCITT-FALSE
                6: begin k_w = 16; k_poly = 16'h1021; k_init = 16'h0000; k_xor = 16'h0000; k_refl = 1; k_chk = 16'h2189; end // CRC-16/KERMIT
                7: begin k_w = 16; k_poly = 16'h8005; k_init = 16'hFFFF; k_xor = 16'h0000; k_refl = 1; k_chk = 16'h4B37; end // CRC-16/MODBUS
                8: begin k_w = 16; k_poly = 16'h1021; k_init = 16'hFFFF; k_xor = 16'hFFFF; k_refl = 0; k_chk = 16'hD64E; end // CRC-16/GENIBUS (init == xorout)
                default: begin k_w = 16; k_poly = 16'h1021; k_init = 16'h0000; k_xor = 16'h0000; k_refl = 0; k_chk = 16'h31C3; end // CRC-16/XMODEM
            endcase
        end
    endtask

    reg [7:0]  cb [0:15];                // data bytes + CRC bytes of the case
    reg [15:0] k_res, k_raw;
    integer    k_nd, k_nc, k_nf;

    // program CRC profile idx (0: CRC0 at CFG+5, 1: CRC1 at CFG+0xC) and make the other one wrong
    task crc_prog;
        input integer idx;
        input [15:0] res;
        integer ba, bo;
        begin
            ba = idx ? 16'h0C : 16'h05;
            bo = idx ? 16'h05 : 16'h0C;
            wb_write(PE_CFG + ba + 0, (k_w - 1) | (k_refl << 4));
            wb_write(PE_CFG + ba + 1, k_poly);
            wb_write(PE_CFG + ba + 2, k_init);
            wb_write(PE_CFG + ba + 3, k_xor);
            wb_write(PE_CFG + ba + 4, res);
            wb_write(PE_CFG + bo + 0, 16'h0003 | ((1 - k_refl) << 4));   // width 4, the other bit order
            wb_write(PE_CFG + bo + 1, 16'h0003);
            wb_write(PE_CFG + bo + 2, 16'h0005);
            wb_write(PE_CFG + bo + 3, 16'h0007);
            wb_write(PE_CFG + bo + 4, 16'h0001);
        end
    endtask

    // one TX case: 9 data bytes + CRC frame; checks the wire and CRC_VAL
    task run_crc_tx;
        input integer p, idx;
        integer i, pushed, n, spin, tmo;
        reg [15:0] rd, st, got, crcv;
        reg [31:0] vt;
        begin
            crc_profile(p);
            k_nd = 9; k_nc = k_w / 8; k_nf = k_nd + k_nc;
            for (i = 0; i < 9; i = i + 1) cb[i] = 8'h31 + i;           // "123456789"
            mdl_crc = k_init;
            for (i = 0; i < 9; i = i + 1) mdl_feed_byte(cb[i], k_w, k_refl, k_poly);
            k_raw = mdl_crc;
            `CHECK(((k_raw ^ k_xor) & ((k_w == 16) ? 16'hFFFF : 16'h00FF)) == k_chk, "CRC model reproduces the catalogue check value")
            crcv = (k_raw ^ k_xor);
            if (k_nc == 1)      cb[9] = crcv[7:0];
            else if (k_refl)  begin cb[9] = crcv[7:0];  cb[10] = crcv[15:8]; end   // LSB first
            else              begin cb[9] = crcv[15:8]; cb[10] = crcv[7:0];  end   // MSB first
            spi_config(0, k_refl, 8, 16, 0, 0, 1, 0, 0, 0);
            crc_prog(idx, 16'h0000);
            s_clr = 1'b1; #1 s_clr = 1'b0; #1;
            wb_write(PE_IRQ_STATUS, 16'hFFFF);
            wb_write(PE_SUP_Y, k_nd - 1);
            pushed = 0;
            while (pushed < 8) begin wb_write(PE_BUF_TXDATA, cb[pushed]); pushed = pushed + 1; end
            pe_start(idx ? 7'd24 : 7'd0);
            n = 0;
            while (!(pad[2] === 1'b0 && cs_on === 7'd0) && n < 500) begin @(posedge clk); n = n + 1; end
            s_chk = 1'b1;
            tmo = 4000 + k_nf * 11 * 16 * 2;
            spin = 0;
            while (pushed < 9 && spin < tmo / 5) begin
                wb_read(PE_BUF_STATUS, st);
                if (!st[10]) begin wb_write(PE_BUF_TXDATA, cb[pushed]); pushed = pushed + 1; end
                spin = spin + 1;
            end
            pe_wait_halt(tmo);
            `CHECK(!pe_timed_out, "CRC TX: program did not halt in time")
            repeat (4) @(posedge clk);
            #1;
            `CHECK(f_rx_cnt[1*32 +: 32] == k_nf, "CRC TX: slave received data + CRC words")
            for (i = 0; i < k_nf; i = i + 1) begin
                s_log_raddr = i; #1;
                got = f_log_word[1*16 +: 16];
                if (got !== {8'h00, cb[i]})
                    $display("  CRC TX p%0d word %0d: got 0x%04h expected 0x%02h (%s)", p, i, got, cb[i], (i < 9) ? "data" : "CRC");
                `CHECK(got === {8'h00, cb[i]}, "CRC TX: word on the wire (data bytes, then the CRC of the programmed profile)")
            end
            wb_read(PE_CFG + 16'h11, rd);
            if (rd !== k_raw) $display("  CRC_VAL p%0d: 0x%04h expected 0x%04h", p, rd, k_raw);
            `CHECK(rd === k_raw, "CRC TX: CRC_VAL == raw CRC register after the data bytes (CRC frame bits not fed)")
            vt = viol_total(0);
            `CHECK(vt == viol_prev, "CRC TX: slave BFM protocol violation(s)")
            viol_prev = vt;
            s_chk = 1'b0;
            total_bursts = total_bursts + 1;
        end
    endtask

    // one RX case: the slave sends the 9 data bytes + CRC; `corrupt` flips one data bit
    task run_crc_rx;
        input integer p, idx, corrupt;
        integer i, n, tmo;
        reg [15:0] rd, crcv;
        begin
            crc_profile(p);
            k_nd = 9; k_nc = k_w / 8; k_nf = k_nd + k_nc;
            for (i = 0; i < 9; i = i + 1) cb[i] = 8'h31 + i;
            mdl_crc = k_init;
            for (i = 0; i < 9; i = i + 1) mdl_feed_byte(cb[i], k_w, k_refl, k_poly);
            crcv = mdl_crc ^ k_xor;
            if (k_nc == 1)      cb[9] = crcv[7:0];
            else if (k_refl)  begin cb[9] = crcv[7:0];  cb[10] = crcv[15:8]; end
            else              begin cb[9] = crcv[15:8]; cb[10] = crcv[7:0];  end
            // residue = register after data + transmitted CRC
            for (i = 9; i < k_nf; i = i + 1) mdl_feed_byte(cb[i], k_w, k_refl, k_poly);
            k_res = mdl_crc;
            if (corrupt) cb[3] = cb[3] ^ 8'h04;                       // one wrong data bit on the wire
            spi_config(0, k_refl, 8, 16, 0, 0, 1, 0, 0, 0);
            crc_prog(idx, k_res);
            s_clr = 1'b1; #1 s_clr = 1'b0; #1;
            for (i = 0; i < k_nf; i = i + 1) slv_put_resp(i, {8'h00, cb[i]});
            wb_write(PE_IRQ_STATUS, 16'hFFFF);
            wb_write(PE_SUP_Y, k_nf - 1);
            pe_start(idx ? 7'd72 : 7'd48);
            n = 0;
            while (!(pad[2] === 1'b0 && cs_on === 7'd0) && n < 500) begin @(posedge clk); n = n + 1; end
            s_chk = 1'b1;
            tmo = 4000 + k_nf * 11 * 16 * 2;
            pe_wait_halt(tmo);
            `CHECK(!pe_timed_out, "CRC RX: program did not halt in time")
            repeat (4) @(posedge clk);
            #1;
            s_chk = 1'b0;
            wb_read(PE_IRQ_STATUS, rd);
            if (corrupt) begin
                `CHECK(rd[2] == 1'b1 && rd[1] == 1'b0, "CRC RX: a corrupted data bit -> CRC bad (engine IRQ1 only)")
            end else begin
                if (rd[1] != 1'b1) $display("  CRC RX p%0d idx %0d: IRQ_STATUS 0x%04h, CRC_VAL residue expected 0x%04h", p, idx, rd, k_res);
                `CHECK(rd[1] == 1'b1 && rd[2] == 1'b0, "CRC RX: data + CRC matches the residue (engine IRQ0 only)")
            end
            viol_prev = viol_total(0);
            total_bursts = total_bursts + 1;
        end
    endtask

    task wb_wrapped_irq_clear;
        begin wb_write(PE_IRQ_STATUS, 16'hFFFF); end
    endtask

    // XF RX=FIFO into a full RX region (read only program, Y+1 = nw frames, the host reads nothing):
    // the first 8 words stay, the others are dropped with an RX_OVERRUN pulse each (sync XF path)
    integer ovf_pulses = 0;
    always @(posedge clk) if (dut.buf_rx_overrun) ovf_pulses <= ovf_pulses + 1;

    task run_rx_overflow;
        input integer nw, sel;
        integer i, n, tmo, R;
        reg [15:0] wm, rd;
        begin
            R  = 2 * c_brgr + 1;
            wm = (c_nbits == 16) ? 16'hFFFF : ((16'd1 << c_nbits) - 16'd1);
            for (i = 0; i < nw; i = i + 1) exp_rx[i] = $random(seed) & wm;
            s_clr = 1'b1; #1 s_clr = 1'b0; #1;
            for (i = 0; i < nw; i = i + 1) slv_put_resp(i, exp_rx[i]);
            wb_read(PE_BUF_STATUS, rd);
            `CHECK(rd[4:0] == 5'd0 && rd[9:5] == 5'd0, "overflow test: FIFOs empty before the burst")
            wb_write(PE_SUP_Y, nw - 1);
            wb_wrapped_irq_clear;
            ovf_pulses = 0;
            pe_start((c_cpol ? 7'd112 : 7'd96));
            n = 0;
            while (!(pad[2] === c_cpol[0] && cs_on === 7'd0) && n < 500) begin @(posedge clk); n = n + 1; end
            s_chk = 1'b1;
            tmo = 4000 + nw * (c_nbits + 3) * c_cell * R * 2;
            pe_wait_halt(tmo);
            `CHECK(!pe_timed_out, "overflow test: program did not halt in time")
            repeat (8) @(posedge clk);
            #1;
            s_chk = 1'b0;
            `CHECK(f_rx_cnt[sel*32 +: 32] == nw, "overflow test: the slave saw every frame")
            wb_read(PE_BUF_STATUS, rd);
            `CHECK(rd[9:5] == 5'd8 && rd[12] == 1'b1, "overflow test: RX region full (8 words)")
            wb_read(PE_IRQ_STATUS, rd);
            `CHECK(rd[7] == 1'b1, "overflow test: RX_OVERRUN set by the XF path")
            `CHECK(ovf_pulses == nw - 8, "overflow test: one RX_OVERRUN pulse per dropped word")
            for (i = 0; i < 8; i = i + 1) begin
                wb_read(PE_BUF_RXDATA, rd);
                if (rd !== exp_rx[i]) $display("  overflow RX word %0d: got 0x%04h expected 0x%04h", i, rd, exp_rx[i]);
                `CHECK(rd === exp_rx[i], "overflow test: the kept words are the FIRST 8 (later ones dropped)")
            end
            wb_read(PE_BUF_STATUS, rd);
            `CHECK(rd[13] == 1'b1, "overflow test: RX region empty after reading 8 words")
            viol_prev = viol_total(0);
            total_bursts = total_bursts + 1;
        end
    endtask

    //--------------------------------------------------------------------------
    // BFM self-test: manual master + deliberate violations
    //--------------------------------------------------------------------------
    task t_wait_viol;                       // settle, return the violation count
        output [31:0] v;
        begin #5; v = t_viol; end
    endtask

    // bit-banged SPI master against u_self. Returns the word read on MISO.
    task t_xfer;
        input integer mode;
        input         lsb;
        input integer nb;
        input [15:0]  txw;
        output [15:0] rxw;
        integer b, idx;
        reg [15:0] r;
        begin
            t_cpol = (mode >= 2); t_cpha = mode % 2; t_lsb = lsb; t_nb = nb;
            t_chk = 0; t_sclk = t_cpol; t_cs = ~t_ah; #100;
            t_chk = 1; #50;
            t_cs = t_ah; #100;
            r = 16'h0000;
            for (b = 0; b < nb; b = b + 1) begin
                idx = lsb ? b : (nb - 1 - b);
                if (!t_cpha) begin
                    t_mosi = txw[idx]; #100;
                    t_sclk = ~t_cpol; r[idx] = t_miso;       // leading edge: slave samples MOSI
                    #100 t_sclk = t_cpol;                    // trailing edge: slave shifts MISO
                    #100;
                end else begin
                    t_sclk = ~t_cpol; t_mosi = txw[idx];     // leading edge: slave shifts MISO
                    #100 r[idx] = t_miso;
                    t_sclk = t_cpol;                         // trailing edge: slave samples MOSI
                    #100;
                end
            end
            #100 t_cs = ~t_ah; #100;
            t_chk = 0; #50;
            rxw = r;
        end
    endtask

    task t_idle;                            // quiet bus, mode 0, checker on
        begin
            t_chk = 0; #20;
            t_cpol = 0; t_cpha = 0; t_lsb = 0; t_nb = 8; t_sclk = 0; t_cs = 1; t_mosi = 0; #50;
            t_chk = 1; #50;
        end
    endtask

    //--------------------------------------------------------------------------
    // main
    //--------------------------------------------------------------------------
    integer i, k, m, l, it, mode_i, lsb_i, nb_i, cell_i, br_i, nw_i, sel_i, ah_i, ux_i, tg_i;
    reg [15:0] rd, rxw;
    reg [31:0] v0, v1;
    reg [15:0] txw;
    integer cells [0:9];

    initial begin
        if ($value$plusargs("seed=%d", seed)) ;
        if ($value$plusargs("v=%d", verbose)) ;
        if ($value$plusargs("dbg=%d", dbg)) ;
        if ($value$plusargs("sdly=%d", sdly_off)) ;
        $display("tb_pe_spi: random seed = %0d", seed);
        seed0 = seed;
        cells[0] = 4;  cells[1] = 5;  cells[2] = 6;  cells[3] = 7;  cells[4] = 8;
        cells[5] = 10; cells[6] = 12; cells[7] = 16; cells[8] = 20; cells[9] = 32;
        for (i = 0; i < 128; i = i + 1) prog_mem_img[i] = 16'h0000;
        $readmemh("spi_master.hex", prog_mem_img);

        //======================================================================
        $display("[0] slave BFM self-test (the checkers must fire, a clean master must pass)");
        //======================================================================
        t_clr = 1; #1 t_clr = 0; #1;
        for (i = 0; i < 4; i = i + 1) begin t_rwa = i; t_rwd = 16'h0000; t_rwe = 1; #1 t_rwe = 0; #1; end
        // clean transfers, all modes, both bit orders, 8 and 12 bits, no violation allowed
        v0 = t_viol;
        for (m = 0; m < 4; m = m + 1)
            for (l = 0; l < 2; l = l + 1)
                for (k = 0; k < 2; k = k + 1) begin
                    i = (k == 0) ? 8 : 12;
                    txw  = $random(seed) & ((16'd1 << i) - 16'd1);
                    t_rwa = 0; t_rwd = $random(seed) & ((16'd1 << i) - 16'd1);
                    t_clr = 1; #1 t_clr = 0; #1;
                    t_rwe = 1; #1 t_rwe = 0; #1;
                    t_xfer(m, l[0], i, txw, rxw);
                    `CHECK(t_log === txw, "self-test: slave received the master word")
                    if (t_log !== txw)
                        $display("  self-test mode %0d lsb %0d nb %0d: slave got 0x%04h sent 0x%04h", m, l, i, t_log, txw);
                    `CHECK(rxw === t_rwd, "self-test: master received the slave response")
                    if (rxw !== t_rwd)
                        $display("  self-test mode %0d lsb %0d nb %0d: master got 0x%04h response 0x%04h", m, l, i, rxw, t_rwd);
                    `CHECK(t_rx == 1, "self-test: one word logged")
                end
        `CHECK(t_viol == v0, "self-test: a correct master causes no violation")
        // deliberate violations, one at a time (each must be flagged; the messages below the
        // "[0]" banner are the BFM doing its job and are expected)
        t_ah = 0; t_bus = 0;
        t_idle; v0 = t_viol;                                          // A: SCLK with no CS active
        t_sclk = 1; #20 t_sclk = 0; #20;
        `CHECK(t_viol - v0 == 2, "self-test: SCLK toggling with no chip select selected is flagged")
        t_idle; `CHECK(t_oe === 1'b0, "self-test: MISO released while CS inactive")
        t_chk = 0; #20 t_sclk = 1; #20 t_chk = 1; #20;                // B: CS asserts with SCLK != CPOL
        v0 = t_viol; t_cs = 0; #50;
        `CHECK(t_viol > v0, "self-test: SCLK not at CPOL when CS asserts is flagged")
        `CHECK(t_oe === 1'b1, "self-test: MISO driven while CS active")
        t_idle; t_cs = 0; #50; v0 = t_viol;                           // C: MOSI setup
        t_mosi = 1; #2 t_sclk = 1; #50 t_sclk = 0; #50;
        `CHECK(t_viol > v0, "self-test: MOSI setup violation is flagged")
        t_idle; t_cs = 0; #50; t_mosi = 0; #100; v0 = t_viol;         // D: MOSI hold
        t_sclk = 1; #2 t_mosi = 1; #50 t_sclk = 0; #50;
        `CHECK(t_viol > v0, "self-test: MOSI hold violation is flagged")
        t_idle; t_cs = 0; #100; v0 = t_viol;                          // E: CS released mid word
        t_sclk = 1; #100 t_sclk = 0; #100 t_cs = 1; #50;
        `CHECK(t_viol > v0, "self-test: CS released in the middle of a word is flagged")
        t_idle; t_cs = 0; #100; v0 = t_viol;                          // F: SCLK high when CS released
        t_sclk = 1; #100 t_cs = 1; #50;
        `CHECK(t_viol > v0, "self-test: SCLK not at CPOL when CS deasserts is flagged")
        t_idle; t_cs = 0; #1; v0 = t_viol;                            // G: SCLK edge right after CS
        t_sclk = 1; #50;
        `CHECK(t_viol > v0, "self-test: SCLK edge too soon after CS asserted is flagged")
        t_idle;
        t_chk = 0; #50;

        //======================================================================
        $display("[1] reset, program, pin mux");
        //======================================================================
        rst_n = 0;
        repeat (6) @(posedge clk);
        #1 rst_n = 1;
        repeat (6) @(posedge clk);
        wb_check(PE_SUP_ID, 16'h5045, "SUP_ID");
        wb_write(PE_SUP_CTRL, 16'h0001);          // GEN = 1: the message buffer is in soft reset while GEN = 0
        pe_load_program(128);
        init_pins;
        wb_check(PE_IN_SEL, 16'h0FF1, "IN_SEL = dat_in pad1");
        wb_check(PE_PAD0 + 2, 16'h0003, "pad2 fsel = CLK");
        wb_check(PE_PAD0 + 9, 16'h000A, "pad9 fsel = CS6");
        viol_prev = viol_total(0);

        //======================================================================
        $display("[2] CELL=16, R=1: 4 modes x MSB/LSB first, 8-bit, 8-word bursts (spec 5 table)");
        //======================================================================
        for (mode_i = 0; mode_i < 4; mode_i = mode_i + 1)
            for (lsb_i = 0; lsb_i < 2; lsb_i = lsb_i + 1) begin
                spi_config(mode_i, lsb_i, 8, 16, 0, 0, 0, 0, 0, 0);
                for (it = 0; it < 5; it = it + 1) run_burst(8, 0);
            end
        $display("    bytes so far: %0d", total_bytes);

        //======================================================================
        $display("[3] CELL=4 (fast), R=1: 4 modes x MSB/LSB first, 8-bit");
        //======================================================================
        for (mode_i = 0; mode_i < 4; mode_i = mode_i + 1)
            for (lsb_i = 0; lsb_i < 2; lsb_i = lsb_i + 1) begin
                spi_config(mode_i, lsb_i, 8, 4, 0, 0, 0, 0, 0, 0);
                for (it = 0; it < 5; it = it + 1) run_burst(8, 0);
            end
        $display("    bytes so far: %0d", total_bytes);

        //======================================================================
        $display("[4] slower BRG (R=3,5,7) with CELL 16 / 4 / 10");
        //======================================================================
        for (mode_i = 0; mode_i < 4; mode_i = mode_i + 1)
            for (lsb_i = 0; lsb_i < 2; lsb_i = lsb_i + 1) begin
                spi_config(mode_i, lsb_i, 8, 16, 2, 0, 1, 0, 0, 0);    // R = 5
                run_burst(8, 1);
                spi_config(mode_i, lsb_i, 8, 4, 3, 0, 1, 0, 0, 0);     // R = 7
                run_burst(8, 1);
                spi_config(mode_i, lsb_i, 8, 10, 1, 0, 1, 0, 0, 0);    // R = 3
                run_burst(8, 1);
            end
        $display("    bytes so far: %0d", total_bytes);

        //======================================================================
        $display("[5] 12-bit words (S4), all modes, MSB/LSB first, CELL 16 and 4");
        //======================================================================
        for (mode_i = 0; mode_i < 4; mode_i = mode_i + 1)
            for (lsb_i = 0; lsb_i < 2; lsb_i = lsb_i + 1)
                for (k = 0; k < 2; k = k + 1) begin
                    spi_config(mode_i, lsb_i, 12, (k == 0) ? 16 : 4, 0, 0, 0, 0, 0, 0);
                    run_burst(8, 0);
                    run_burst(8, 0);
                end
        $display("    bytes so far: %0d", total_bytes);

        //======================================================================
        $display("[6] chip select selection (S5): target field and use_x, active low / high");
        //======================================================================
        for (ah_i = 0; ah_i < 2; ah_i = ah_i + 1)
            for (sel_i = 0; sel_i < 7; sel_i = sel_i + 1) begin
                // direct target
                spi_config(sel_i % 4, sel_i % 2, 8, 16, 0, ah_i, sel_i, 0, (sel_i + 2) % 7, 0);
                run_burst(8, sel_i);
                // via X: ADR/X names the slave, the CS_CFG target points somewhere else
                spi_config((sel_i + 1) % 4, (sel_i + 1) % 2, 8, 8, 0, ah_i, (sel_i + 3) % 7, 1, sel_i, 0);
                run_burst(8, sel_i);
            end
        $display("    bytes so far: %0d", total_bytes);

        //======================================================================
        $display("[7] randomized: mode, order, 1..16 bits, CELL, R, polarity, CS, burst length");
        //======================================================================
        for (it = 0; it < 90; it = it + 1) begin
            mode_i = urand(4);
            lsb_i  = urand(2);
            nb_i   = 1 + urand(16);
            cell_i = cells[urand(10)];
            br_i   = urand(4);
            ah_i   = urand(2);
            ux_i   = urand(2);
            sel_i  = urand(7);
            nw_i   = 1 + urand(8);
            tg_i   = ux_i ? urand(7) : sel_i;
            g_prof = urand(2);
            g_loop = (urand(6) == 0);
            g_xfm  = (urand(5) == 0) ? 1 : (urand(5) == 0) ? 2 : 0;
            spi_config(mode_i, lsb_i, nb_i, cell_i, br_i, ah_i, tg_i, ux_i, sel_i, 0);
            run_burst(nw_i, sel_i);
        end
        g_prof = 0; g_loop = 0; g_xfm = 0;

        //======================================================================
        $display("[8] FMT1 profile (P=1) with a wrong FMT0, and loopback (MISO = MOSI, no slave data)");
        //======================================================================
        g_prof = 1;
        for (mode_i = 0; mode_i < 4; mode_i = mode_i + 1)
            for (lsb_i = 0; lsb_i < 2; lsb_i = lsb_i + 1) begin
                spi_config(mode_i, lsb_i, 8 + 2 * mode_i, 16, 0, 0, 2, 0, 0, 0);
                run_burst(6, 2);
            end
        g_prof = 0; g_loop = 1;
        for (mode_i = 0; mode_i < 4; mode_i = mode_i + 1)
            for (lsb_i = 0; lsb_i < 2; lsb_i = lsb_i + 1)
                for (k = 0; k < 2; k = k + 1) begin
                    spi_config(mode_i, lsb_i, 8, (k == 0) ? 16 : 4, 0, 0, 5, 0, 0, 0);
                    run_burst(8, 5);
                end
        g_loop = 0;
        wb_write(PE_IN_SEL, 16'h0FF1);

        //======================================================================
        $display("[8b] write-only (queued frames, zero gap) and read-only (clock + all ones) bursts");
        //======================================================================
        for (g_xfm = 1; g_xfm <= 2; g_xfm = g_xfm + 1)
            for (mode_i = 0; mode_i < 4; mode_i = mode_i + 1)
                for (lsb_i = 0; lsb_i < 2; lsb_i = lsb_i + 1)
                    for (k = 0; k < 2; k = k + 1) begin
                        spi_config(mode_i, lsb_i, (k == 0) ? 8 : 12, (k == 0) ? 16 : 4, 0, 0, 6, 0, 0, 0);
                        run_burst(8, 6);
                    end
        g_xfm = 0;

        //======================================================================
        $display("[8c] S7: bursts longer than the FIFOs, XF stalled by an empty TX FIFO, XF RX overflow");
        //======================================================================
        g_xfm = 0;
        spi_config(0, 0, 8, 16, 0, 0, 1, 0, 0, 0);
        run_long(24, 1, 0, 0);                         // duplex, 3 FIFO fills
        spi_config(3, 1, 12, 8, 1, 0, 4, 0, 0, 0);
        run_long(20, 4, 0, 0);
        g_xfm = 1;
        spi_config(1, 0, 8, 16, 0, 0, 2, 0, 0, 0);
        run_long(32, 2, 0, 0);                         // write only, queued zero-gap frames
        spi_config(2, 1, 16, 4, 0, 0, 6, 0, 0, 0);
        run_long(18, 6, 0, 0);
        g_xfm = 0;
        spi_config(0, 0, 8, 16, 0, 0, 3, 0, 0, 0);
        run_long(14, 3, 1, 600);                       // XF stalls on an empty FIFO mid-burst (CS asserted)
        spi_config(1, 1, 8, 16, 0, 0, 5, 0, 0, 0);
        run_long(14, 5, 1, 1500);
        g_xfm = 1;
        spi_config(0, 0, 8, 16, 0, 0, 0, 0, 0, 0);
        run_long(12, 0, 1, 900);                       // the same with write-only XF TX=FIFO frames
        g_xfm = 0;
        spi_config(0, 0, 8, 16, 0, 0, 1, 0, 0, 0);
        run_rx_overflow(12, 1);                        // RX region holds 8: 4 words dropped + RX_OVERRUN
        spi_config(3, 1, 12, 8, 0, 0, 2, 0, 0, 0);
        run_rx_overflow(10, 2);
        wb_write(PE_IN_SEL, 16'h0FF1);

        //======================================================================
        $display("[8d] S8: programmable CRC profiles through the top (spi_crc.hex)");
        //======================================================================
        $readmemh("spi_crc.hex", prog_mem_img);
        pe_load_program(128);
        g_xfm = 0; g_prof = 0; g_loop = 0;
        for (k = 0; k < 10; k = k + 1) begin
            run_crc_tx(k, k % 2);
            run_crc_tx(k, 1 - (k % 2));
            run_crc_rx(k, k % 2, 0);
            run_crc_rx(k, 1 - (k % 2), 0);
            run_crc_rx(k, k % 2, 1);
        end

        //======================================================================
        $display("[9] summary");
        //======================================================================
        $display("    %0d bursts, %0d words (bytes/words) exchanged, seed %0d", total_bursts, total_bytes, seed0);
        `CHECK(total_bytes >= 1000, "at least 1000 words exchanged in total")
        `CHECK(viol_total(0) == 0, "no slave BFM protocol violation over the whole run")
        `TB_SUMMARY
        $finish;
    end

endmodule
