`timescale 1ns/1ps
//==============================================================================
// tb_pe_usb - low-speed USB (1.5 Mb/s) host packet layer on the full protocol
//             emulator chip at 100 MHz   (checklist B1 .. B10)
//
// Setup  : BRGr = 5 (R = 11), CELL = 6 (TIM0 cell_len_m1 5, dout_t 0, samp_t 3)
//          -> 66 clk/bit = 660 ns = 1.5152 Mb/s = +1.01 % (B1, measured by the BFM)
//          pad0 = D- (DAT, push-pull), pad1 = D+ (AUX), IN_SEL dat_in 0 / aux_in 1.
//          LINE: nrzi, stuff 6, diff, se0, resync, rx_idle_lvl 1.  FMT0: 8 bit LSB first,
//          rx_async, rx_pkt.  CRC0 = CRC16/USB, CRC1 = CRC5/USB (reset defaults, read back).
//          Device = tb/models/usb_ls_bfm.v (D- pull-up, D+ pull-down in this tb).
// Firmware: firmware/usb_fw.pasm (assembled by peasm.py): token, data, handshake send
//          routines and data / handshake receive routines (see the .pasm header).
// Tests  : directed - SETUP token (2D 00 10, CRC5 field 02), SETUP DATA0 80 06 00 01 00 00 40 00
//          (CRC16 DD 94) + ACK, OUT with 0xFF payload (stuffing, B4), zero length packets,
//          IN data at -1.5 % / 0 / +1.5 % device rate (B8), 0xFF payload in the receive
//          direction, corrupted CRC (CRC_ERR irq + JMP CRCBAD), stuff error (STUFF_ERR), no
//          response (RX_TMO, TIMEOUT), NAK handshake;
//          random - 30 transactions (token + data/handshake packets, random payloads,
//          offsets, turnaround, error injection).
//          B9: the RX_TMO latency (arm -> TIMEOUT pulse, 80 ticks = 880 clk) is measured by a monitor.
// Checks per host packet (BFM): SYNC, PID, CRC, stuffing, cell count, bit time, EOP (SE0 width,
//          J after EOP), bus release; per device packet: payload and CRC delivered through the
//          RX FIFO, error irq flags, bus contention monitor.
// Seed   : default fixed, override with +seed=N (printed at start).
//==============================================================================
module tb_pe_usb;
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
            if (gi == 1) begin : g_pd
                pulldown (pad[gi]);          // D+ : host pull-down
            end else begin : g_pu
                pullup (pad[gi]);            // D- : device low-speed pull-up (others: dummy)
            end
        end
    endgenerate

    protocol_emulator_top #(.BUS_W(16), .ADR_W(10), .PM_AW(7), .BUF_AW(4),
                            .N_PADS(12), .N_CS(7)) dut (
        .clk(clk), .rst_n(rst_n),
        .wb_cyc_i(wb_cyc), .wb_stb_i(wb_stb), .wb_we_i(wb_we),
        .wb_adr_i(wb_adr), .wb_dat_i(wb_dat_w), .wb_dat_o(wb_dat_r), .wb_ack_o(wb_ack),
        .irq(irq), .pad_out(pad_out), .pad_oe(pad_oe), .pad_in(pad)
    );

    usb_ls_bfm u_dev (.dm(pad[0]), .dp(pad[1]), .host_oe(pad_oe[1:0]));

    `include "wb_host_bfm.vh"

    //--------------------------------------------------------------------------
    // seed, watchdog, contention monitor
    //--------------------------------------------------------------------------
    integer seed = 32'h05B0C0DE;
    integer cyc_cnt = 0;
    always @(posedge clk) cyc_cnt <= cyc_cnt + 1;

    initial begin
        #400000000;
        errors = errors + 1;
        $display("FAIL: watchdog expired");
        `TB_SUMMARY
        $finish;
    end

    // the DUT must never drive D-/D+ while the device drives them (B10 turnaround)
    integer contention = 0;
    always @(posedge clk) begin
        if (u_dev.drv && (pad_oe[0] || pad_oe[1])) begin
            contention = contention + 1;
            `CHECK(1'b0, "bus contention: DUT drives while the device drives")
        end
    end

    // B9: RX_TMO = 80 ticks of R = 11 clk: the timeout must fire 870 .. 883 clk after the arm
    // (first tick 1..11 clk after the arm, 79 more ticks, 1 clk register stage)
    integer t_arm_cyc = 0, tmo_cnt = 0, tmo_lat_min = 100000, tmo_lat_max = 0;
    always @(posedge clk) begin
        if (dut.e_rx_arm) t_arm_cyc = cyc_cnt;
        if (dut.rx_timeout_err) begin
            tmo_cnt = tmo_cnt + 1;
            if (cyc_cnt - t_arm_cyc < tmo_lat_min) tmo_lat_min = cyc_cnt - t_arm_cyc;
            if (cyc_cnt - t_arm_cyc > tmo_lat_max) tmo_lat_max = cyc_cnt - t_arm_cyc;
            `CHECK((cyc_cnt - t_arm_cyc) >= 868 && (cyc_cnt - t_arm_cyc) <= 886,
                   "RX_TMO latency outside 80 ticks (868..886 clk)")
        end
    end

    //--------------------------------------------------------------------------
    // constants
    //--------------------------------------------------------------------------
    localparam [6:0] PC_TOK = 7'h00, PC_DAT = 7'h10, PC_HSK = 7'h20, PC_RXP = 7'h30, PC_RXH = 7'h50;
    localparam [7:0] PID_SETUP = 8'h2D, PID_IN = 8'h69, PID_OUT = 8'hE1,
                     PID_DATA0 = 8'hC3, PID_DATA1 = 8'h4B,
                     PID_ACK = 8'hD2, PID_NAK = 8'h5A;
    localparam real  BIT_NOM = 666.6667;

    //--------------------------------------------------------------------------
    // helpers
    //--------------------------------------------------------------------------
    reg [8*40-1:0] ctx;                       // test context printed with a failing check
    task ck;
        input c;
        input [8*56-1:0] msg;
        begin
            if (c !== 1'b1) $display("  context: %0s, host pkt #%0d dev pkt #%0d", ctx, u_dev.h_cnt, u_dev.d_cnt);
            `CHECK(c === 1'b1, msg)
        end
    endtask

    task irq_clear;
        begin wb_write(PE_IRQ_STATUS, 16'hFFFF); end
    endtask

    // TX region = txn words, RX region = 16 - txn; both flushed so that the split is applied
    task set_split;
        input integer txn;
        begin
            wb_write(PE_BUF_SPLIT, txn);
            wb_write(PE_SUP_CTRL, 16'h0019);         // GEN | FLUSH_TX | FLUSH_RX
            wb_check_mask(PE_BUF_STATUS, 16'h0000, 16'h03FF, "set_split: fifo counts 0");
        end
    endtask

    task push_tx;
        input [15:0] w;
        begin wb_write(PE_BUF_TXDATA, w); end
    endtask

    task run_fw;
        input [6:0] pc;
        input integer tmo;
        input [8*40-1:0] what;
        begin
            pe_start(pc);
            pe_wait_halt(tmo);
            if (pe_timed_out) begin
                $display("  engine did not halt: %0s", what);
                wb_write(PE_SUP_CTRL, 16'h0021);     // halt + abort
            end
            ck(!pe_timed_out, "engine did not halt in time");
        end
    endtask

    task wait_host_pkt;
        input integer prev;
        integer n;
        begin
            n = 0;
            while (u_dev.h_cnt == prev && n < 4000) begin pe_wait_cycles(4); n = n + 1; end
            ck(u_dev.h_cnt != prev, "BFM did not judge a host packet");
        end
    endtask

    task wait_dev_idle;
        integer n;
        begin
            n = 0;
            while ((u_dev.tx_busy || u_dev.drv) && n < 4000) begin pe_wait_cycles(4); n = n + 1; end
            ck(!u_dev.tx_busy && !u_dev.drv, "device transmitter did not finish");
            pe_wait_cycles(40);
        end
    endtask

    // statistics of the host packets (B1 / B7 / B10)
    real    st_bit_min = 1.0e9, st_bit_max = 0.0, st_se0_min = 1.0e9, st_se0_max = 0.0,
            st_j_min = 1.0e9, st_j_max = 0.0;
    integer st_hpk = 0, st_dpk = 0;

    // checks common to every host packet judged by the BFM
    task chk_host_common;
        real tm;
        begin
            ck(u_dev.h_whole,    "host packet is not a whole number of bytes");
            ck(u_dev.h_sync_ok,  "host SYNC is not 0x80");
            ck(u_dev.h_sync_line === 8'h2A, "host SYNC line symbols are not KJKJKJKK");
            ck(u_dev.h_pid_ok,   "host PID check field");
            ck(u_dev.h_len_ok,   "host packet length for its PID");
            ck(u_dev.h_crc_ok,   "host CRC (BFM computed)");
            ck(u_dev.h_stuff_ok, "host stuffing (stuff error / missing trailing stuff)");
            ck(u_dev.h_cells_ok, "host stuff bit positions (line cell count)");
            ck(u_dev.h_time_ok,  "host cell count vs time");
            ck(u_dev.h_grid_ok,  "host edges on the bit grid");
            ck(u_dev.h_eop_ok,   "host EOP: SE0 then J, J stable");
            ck(u_dev.h_rel_ok,   "host released the bus after EOP (B10)");
            // B1: bit time (66 clk = 660 ns: +1.01 % rate, inside +-1.5 % of 666.67 ns)
            tm = u_dev.h_bit_ns;
            ck(tm > BIT_NOM * 0.985 && tm < BIT_NOM * 1.015, "host bit time outside +-1.5 %");
            ck(tm > 659.5 && tm < 660.5, "host bit time is not 660 ns (66 clk)");
            // B7: SE0 about 2 bit times, J about 1 bit time
            ck(u_dev.h_se0_ns > 1.75 * tm && u_dev.h_se0_ns < 2.25 * tm, "host EOP SE0 width not 2 bit times");
            ck(u_dev.h_jdrv_ns > 0.8 * tm && u_dev.h_jdrv_ns < 1.2 * tm, "host J after EOP not 1 bit time");
            ck(pad_oe[1:0] === 2'b00, "pads still driven after the packet (B10)");
            if (tm < st_bit_min) st_bit_min = tm;
            if (tm > st_bit_max) st_bit_max = tm;
            if (u_dev.h_se0_ns < st_se0_min) st_se0_min = u_dev.h_se0_ns;
            if (u_dev.h_se0_ns > st_se0_max) st_se0_max = u_dev.h_se0_ns;
            if (u_dev.h_jdrv_ns < st_j_min) st_j_min = u_dev.h_jdrv_ns;
            if (u_dev.h_jdrv_ns > st_j_max) st_j_max = u_dev.h_jdrv_ns;
            st_hpk = st_hpk + 1;
        end
    endtask

    task chk_host_token;
        input [7:0] pidb;
        input [6:0] addr;
        input [3:0] endp;
        begin
            chk_host_common;
            ck(u_dev.h_kind == 1, "host packet is not a token");
            ck(u_dev.h_pid_byte === pidb, "host token PID byte");
            ck(u_dev.h_addr === addr, "host token address");
            ck(u_dev.h_endp === endp, "host token endpoint");
            ck(u_dev.h_nbits == 32, "host token is not 32 logical bits (SYNC PID 11+5)");
        end
    endtask

    task chk_host_handshake;
        input [7:0] pidb;
        begin
            chk_host_common;
            ck(u_dev.h_kind == 3, "host packet is not a handshake");
            ck(u_dev.h_pid_byte === pidb, "host handshake PID byte");
            ck(u_dev.h_nbits == 16, "host handshake is not 16 logical bits");
        end
    endtask

    // payload under test
    reg [7:0] pay [0:15];
    integer   plen;
    // words read from the RX FIFO
    reg [7:0] rxw [0:31];
    integer   nrx;
    reg [15:0] irq_st, rd16, x_rd;

    task rx_drain;
        integer i;
        reg [15:0] st;
        begin
            wb_read(PE_BUF_STATUS, st);
            nrx = st[9:5];
            for (i = 0; i < nrx && i < 32; i = i + 1) begin
                wb_read(PE_BUF_RXDATA, rd16);
                rxw[i] = rd16[7:0];
            end
            wb_check_mask(PE_BUF_STATUS, 16'h2000, 16'h23E0, "rx fifo empty after drain");
        end
    endtask

    // expected CRC16 field of pay[0 .. plen-1] (low byte first on the wire)
    function [15:0] pay_crc16;
        input integer n;
        integer i, k;
        reg [15:0] c;
        begin
            c = 16'hFFFF;
            for (i = 0; i < n; i = i + 1)
                for (k = 0; k < 8; k = k + 1) c = u_dev.crc16_next(c, pay[i][k]);
            pay_crc16 = u_dev.rev16(~c);
        end
    endfunction

    task fill_random;
        input integer n;
        integer i;
        begin
            plen = n;
            for (i = 0; i < 16; i = i + 1) pay[i] = 8'h00;
            for (i = 0; i < n; i = i + 1) pay[i] = $random(seed);
        end
    endtask

    task fill_const;
        input integer n;
        input [7:0] v;
        integer i;
        begin
            plen = n;
            for (i = 0; i < 16; i = i + 1) pay[i] = 8'h00;
            for (i = 0; i < n; i = i + 1) pay[i] = v;
        end
    endtask

    // ---- device response configuration
    task arm_dev;
        input integer kind;           // 0 none 1 ACK 2 NAK 3 DATA0 4 DATA1
        input integer ppm100;
        input integer turn;
        input [15:0]  cxor;
        input         sterr;
        integer i;
        begin
            u_dev.rs_kind = kind;
            u_dev.rs_len = plen;
            for (i = 0; i < 16; i = i + 1) u_dev.rs_pay[i] = pay[i];
            u_dev.rs_ppm100 = ppm100;
            u_dev.rs_turn = turn;
            u_dev.rs_crc_xor = cxor;
            u_dev.rs_stuff_err = sterr;
            u_dev.rs_oneshot = 1'b1;
        end
    endtask

    //--------------------------------------------------------------------------
    // transactions
    //--------------------------------------------------------------------------
    integer h0, d0;
    reg [7:0] exp_b;
    reg [15:0] exp_crc;

    // host handshake packet (ACK)
    task xact_hsk;
        input [7:0] pidb;
        begin
            wait_dev_idle;
            ctx = "host handshake";
            set_split(10); irq_clear;
            push_tx({8'h00, pidb});
            wb_write(PE_ADR, 16'd0);
            h0 = u_dev.h_cnt;
            run_fw(PC_HSK, 30000, "send handshake");
            wait_host_pkt(h0);
            chk_host_handshake(pidb);
            wait_dev_idle;
        end
    endtask

    // IN transaction: IN token, device answers (kind 3/4 data, 0 none), host receives.
    //  mode: 0 = good data, 1 = corrupted CRC, 2 = stuff error, 3 = no response
    task xact_in;
        input [6:0] addr;
        input [3:0] endp;
        input integer dkind;          // 3 DATA0, 4 DATA1 (ignored for mode 3)
        input integer mode;
        input integer ppm100;
        input integer turn;
        input         do_ack;
        integer i, nw;
        reg [15:0] cx, crcx;
        reg [7:0] pidb;
        begin
            wait_dev_idle;
            pidb = (dkind == 4) ? PID_DATA1 : PID_DATA0;
            cx = 16'h0000;
            if (mode == 1) begin cx = $random(seed); if (cx == 16'h0000) cx = 16'h0001; end
            arm_dev((mode == 3) ? 0 : dkind, ppm100, turn, cx, (mode == 2));
            ctx = "IN transaction";
            set_split(4); irq_clear;
            push_tx({8'h00, PID_IN});
            push_tx({5'd0, endp, addr});
            wb_write(PE_ADR, 16'd1);                       // after the token: receive data
            h0 = u_dev.h_cnt; d0 = u_dev.d_cnt;
            run_fw(PC_TOK, 120000, "IN token + data receive");
            wait_host_pkt(h0);
            chk_host_token(PID_IN, addr, endp);
            ck(pad_oe[1:0] === 2'b00, "pads driven after the receive routine (B10)");
            wait_dev_idle;                                 // the chip halts at EOP detect, the device is still ending its EOP
            wb_read(PE_IRQ_STATUS, irq_st);
            wb_read(PE_SUP_X, x_rd);
            rx_drain;
            ck(irq_st[7] === 1'b0, "RX_OVERRUN irq");
            ck(irq_st[8] === 1'b0, "PARITY_ERR irq");
            ck(irq_st[12] === 1'b0, "ARB_LOST irq");
            ck(irq_st[14] === 1'b0, "ENG_FAULT irq");
            case (mode)
            0: begin                                       // good packet
                ck(u_dev.d_cnt == d0 + 1, "device did not send the data packet");
                ck(irq_st[1] === 1'b1, "ok marker (ENG_IRQ0) not set");
                ck(irq_st[2] === 1'b0 && irq_st[3] === 1'b0 && irq_st[4] === 1'b0, "unexpected error marker");
                ck(irq_st[11] === 1'b0, "CRC_ERR irq set for a good packet");
                ck(irq_st[10] === 1'b0, "STUFF_ERR irq set for a good packet");
                ck(irq_st[9] === 1'b0, "FRAME_ERR irq set for a good packet");
                ck(irq_st[13] === 1'b0, "TIMEOUT irq set for a good packet");
                ck(x_rd === 16'h0080, "SYNC word received by the DUT is not 0x80");
                ck(nrx == plen + 3, "RX FIFO word count (PID + payload + CRC16)");
                ck(rxw[0] === pidb, "received PID byte");
                for (i = 0; i < plen; i = i + 1)
                    ck(rxw[1 + i] === pay[i], "received payload byte");
                crcx = pay_crc16(plen);
                ck(rxw[1 + plen] === crcx[7:0] && rxw[2 + plen] === crcx[15:8], "received CRC16 bytes");
                // B8: the device's bit rate offset really was applied
                ck(u_dev.d_bit_ns > BIT_NOM * 10000.0 / (10000.0 + ppm100) - 0.01 &&
                   u_dev.d_bit_ns < BIT_NOM * 10000.0 / (10000.0 + ppm100) + 0.01, "device bit time");
                st_dpk = st_dpk + 1;
                if (do_ack) xact_hsk(PID_ACK);
            end
            1: begin                                       // corrupted CRC
                ck(u_dev.d_cnt == d0 + 1, "device did not send the data packet");
                ck(irq_st[11] === 1'b1, "CRC_ERR irq not raised for a corrupted CRC");
                ck(irq_st[2] === 1'b1, "JMP CRCBAD marker (ENG_IRQ1) not set");
                ck(irq_st[1] === 1'b0, "ok marker set for a corrupted CRC");
                ck(irq_st[10] === 1'b0, "STUFF_ERR irq for a CRC-only error");
                ck(nrx == plen + 3, "RX FIFO word count (bad CRC packet)");
                for (i = 0; i < plen; i = i + 1)
                    ck(rxw[1 + i] === pay[i], "received payload byte (bad CRC packet)");
                st_dpk = st_dpk + 1;
            end
            2: begin                                       // stuff error
                ck(u_dev.d_cnt == d0 + 1, "device did not send the data packet");
                ck(u_dev.stuff_injected === 1'b1, "BFM could not inject a stuff error (payload needs 6 ones)");
                ck(irq_st[10] === 1'b1, "STUFF_ERR irq not raised");
                ck(irq_st[4] === 1'b1, "rx error marker (ENG_IRQ3) not set");
                ck(irq_st[1] === 1'b0, "ok marker set for a stuff error packet");
                st_dpk = st_dpk + 1;
            end
            default: begin                                 // no response -> timeout
                ck(u_dev.d_cnt == d0, "device responded unexpectedly");
                ck(irq_st[13] === 1'b1, "TIMEOUT irq not raised");
                ck(irq_st[3] === 1'b1, "no-response marker (ENG_IRQ2) not set");
                ck(irq_st[1] === 1'b0 && irq_st[2] === 1'b0 && irq_st[4] === 1'b0, "other marker set on timeout");
                ck(x_rd === 16'h0000, "X after timeout");
                ck(nrx == 0, "RX FIFO not empty after timeout");
            end
            endcase
            wait_dev_idle;
        end
    endtask

    // OUT / SETUP transaction: token, data packet (payload in pay[]), device handshake
    //  rkind: 1 ACK, 2 NAK, 0 none (host then times out waiting for the handshake)
    task xact_out;
        input [7:0] tokpid;
        input [6:0] addr;
        input [3:0] endp;
        input [7:0] datapid;
        input integer rkind;
        input integer ppm100;
        input integer turn;
        integer i;
        reg [15:0] crcx;
        begin
            wait_dev_idle;
            ctx = "OUT/SETUP transaction";
            arm_dev(0, 0, 3, 16'h0, 1'b0);
            set_split(10); irq_clear;
            push_tx({8'h00, tokpid});
            push_tx({5'd0, endp, addr});
            wb_write(PE_ADR, 16'd0);
            h0 = u_dev.h_cnt;
            run_fw(PC_TOK, 30000, "send token");
            wait_host_pkt(h0);
            chk_host_token(tokpid, addr, endp);
            // data packet
            arm_dev(rkind, ppm100, turn, 16'h0, 1'b0);
            irq_clear;
            push_tx({8'h00, datapid});
            for (i = 0; i < plen; i = i + 1) push_tx({8'h00, pay[i]});
            wb_write(PE_SUP_X, plen);
            wb_write(PE_ADR, 16'd2);                       // after the data packet: receive handshake
            h0 = u_dev.h_cnt; d0 = u_dev.d_cnt;
            run_fw(PC_DAT, 60000, "send data + handshake receive");
            wait_host_pkt(h0);
            chk_host_common;
            ck(u_dev.h_kind == 2, "host packet is not a data packet");
            ck(u_dev.h_pid_byte === datapid, "host data PID byte");
            ck(u_dev.h_len == plen, "host data length");
            for (i = 0; i < plen; i = i + 1)
                ck(u_dev.h_data[i] === pay[i], "host data payload byte");
            crcx = pay_crc16(plen);
            ck(u_dev.h_crc_rx === crcx, "host CRC16 field vs expected");
            ck(u_dev.h_nbits == 32 + 8 * plen, "host data packet logical bit count");
            wait_dev_idle;
            wb_read(PE_IRQ_STATUS, irq_st);
            wb_read(PE_SUP_X, x_rd);
            rx_drain;
            ck(irq_st[7] === 1'b0 && irq_st[8] === 1'b0 && irq_st[9] === 1'b0 && irq_st[10] === 1'b0 &&
               irq_st[11] === 1'b0 && irq_st[12] === 1'b0 && irq_st[14] === 1'b0, "unexpected error irq after OUT data");
            if (rkind == 0) begin
                ck(u_dev.d_cnt == d0, "device responded unexpectedly");
                ck(irq_st[13] === 1'b1, "TIMEOUT irq not raised (no handshake)");
                ck(irq_st[3] === 1'b1, "no-response marker not set (handshake)");
                ck(nrx == 0, "RX FIFO not empty after handshake timeout");
            end else begin
                ck(u_dev.d_cnt == d0 + 1, "device did not send the handshake");
                ck(irq_st[1] === 1'b1, "handshake ok marker not set");
                ck(irq_st[13] === 1'b0, "TIMEOUT irq set although the handshake arrived");
                ck(irq_st[2] === 1'b0 && irq_st[3] === 1'b0 && irq_st[4] === 1'b0, "error marker after handshake");
                ck(x_rd === 16'h0080, "SYNC word of the handshake is not 0x80");
                ck(nrx == 1, "RX FIFO word count (handshake PID only)");
                exp_b = (rkind == 1) ? PID_ACK : PID_NAK;
                ck(rxw[0] === exp_b, "received handshake PID byte");
                st_dpk = st_dpk + 1;
            end
            wait_dev_idle;
        end
    endtask

    //--------------------------------------------------------------------------
    // main sequence
    //--------------------------------------------------------------------------
    integer i, t, typ, len_r, ppm_r, turn_r;
    integer n_rand_pk;
    reg [6:0] a_r;
    reg [3:0] e_r;
    real meas_bit;

    initial begin
        ctx = "init";
        if ($value$plusargs("seed=%d", seed)) ;
        $display("tb_pe_usb: seed = %0d", seed);
        $readmemh("usb_fw.hex", prog_mem_img);
        for (i = 0; i < 16; i = i + 1) begin pay[i] = 8'h00; end
        #100 rst_n = 1;
        pe_wait_cycles(10);

        //----------------------------------------------------------------------
        $display("[1] configuration: BRG R=11, CELL=6, pads, LINE/FMT, CRC profiles, firmware");
        wb_check(PE_SUP_ID, 16'h5045, "SUP_ID");
        wb_write(PE_BRG_BAUD, 16'd5);                      // BRGr = 5 -> R = 11
        wb_write(PE_BRG_CTRL, 16'h0001);                   // EN
        wb_check(PE_BRG_BAUD, 16'd5, "BRG baud read-back");
        wb_write(PE_PAD0 + 0, 16'h0001);                   // pad0 = DAT (D-), push-pull
        wb_write(PE_PAD0 + 1, 16'h0002);                   // pad1 = AUX (D+), push-pull
        wb_write(PE_IN_SEL, 16'h0F10);                     // dat_in = pad0, aux_in = pad1, clk_in -> 1
        wb_check(PE_IN_SEL, 16'h0F10, "IN_SEL");
        wb_write(PE_TIM0, 16'h0C05);                       // cell_len_m1 5, dout_t 0, samp_t 3
        wb_write(PE_LINE, 16'h033D);                       // nrzi, stuff 6, diff, se0, resync, idle 1
        wb_write(PE_FMT0, 16'h0C17);                       // 8 bit, LSB first, rx_async, rx_pkt
        wb_write(PE_RX_TMO, 16'd80);
        wb_check(PE_TIM0, 16'h0C05, "TIM0 read-back");
        wb_check(PE_LINE, 16'h033D, "LINE read-back");
        wb_check(PE_FMT0, 16'h0C17, "FMT0 read-back");
        // CRC profiles are the reset defaults
        wb_check(10'h035, 16'h001F, "CRC0_CFG reset (CRC16 reflect)");
        wb_check(10'h036, 16'h8005, "CRC0_POLY reset");
        wb_check(10'h037, 16'hFFFF, "CRC0_INIT reset");
        wb_check(10'h038, 16'hFFFF, "CRC0_XOR reset");
        wb_check(10'h039, 16'hB001, "CRC0_RES reset");
        wb_check(10'h03C, 16'h0014, "CRC1_CFG reset (CRC5 reflect)");
        wb_check(10'h03D, 16'h0005, "CRC1_POLY reset");
        wb_check(10'h03E, 16'h001F, "CRC1_INIT reset");
        wb_check(10'h03F, 16'h001F, "CRC1_XOR reset");
        wb_check(10'h040, 16'h0006, "CRC1_RES reset");
        pe_load_program(128);
        wb_check(PE_PM + 16'h000, prog_mem_img[0], "program word 0 read-back");
        wb_check(PE_PM + 16'h068, prog_mem_img[16'h68], "program word 0x68 read-back");
        // idle bus is J: D- = 1 (pull-up), D+ = 0 (pull-down)
        pe_wait_cycles(20);
        ck(pad[0] === 1'b1 && pad[1] === 1'b0, "idle bus is not J (D- 1 / D+ 0)");
        ck(pad_oe[1:0] === 2'b00, "pads driven before the first packet");

        //----------------------------------------------------------------------
        $display("[2] SETUP token addr 0 ep 0: bytes 2D 00 10, CRC5 field 02");
        wait_dev_idle;
        h0 = u_dev.h_cnt;
        ctx = "SETUP token";
        set_split(10); irq_clear;
        push_tx({8'h00, PID_SETUP});
        push_tx(16'h0000);
        wb_write(PE_ADR, 16'd0);
        run_fw(PC_TOK, 30000, "SETUP token");
        wait_host_pkt(h0);
        chk_host_token(PID_SETUP, 7'd0, 4'd0);
        ck(u_dev.h_byte[0] === 8'h80 && u_dev.h_byte[1] === 8'h2D && u_dev.h_byte[2] === 8'h00 &&
           u_dev.h_byte[3] === 8'h10, "SETUP token bytes are not 80 2D 00 10");
        ck(u_dev.h_crc_rx === 16'h0002, "SETUP token CRC5 field is not 0x02");
        meas_bit = u_dev.h_bit_ns;
        $display("    B1 measured host bit time = %0.3f ns (nominal 666.667) -> rate offset %0.3f %%",
                 meas_bit, (BIT_NOM / meas_bit - 1.0) * 100.0);
        $display("    B7 EOP: SE0 = %0.1f ns (%0.2f bit), J driven = %0.1f ns (%0.2f bit)",
                 u_dev.h_se0_ns, u_dev.h_se0_ns / meas_bit, u_dev.h_jdrv_ns, u_dev.h_jdrv_ns / meas_bit);

        //----------------------------------------------------------------------
        $display("[3] SETUP DATA0 80 06 00 01 00 00 40 00: CRC16 DD 94, device ACK");
        pay[0] = 8'h80; pay[1] = 8'h06; pay[2] = 8'h00; pay[3] = 8'h01;
        pay[4] = 8'h00; pay[5] = 8'h00; pay[6] = 8'h40; pay[7] = 8'h00; plen = 8;
        xact_out(PID_SETUP, 7'd0, 4'd0, PID_DATA0, 1, 0, 3);
        ck(u_dev.h_byte[10] === 8'hDD && u_dev.h_byte[11] === 8'h94, "GET_DESCRIPTOR CRC16 bytes are not DD 94");
        ck(u_dev.h_crc_rx === 16'h94DD, "GET_DESCRIPTOR CRC16 field");

        //----------------------------------------------------------------------
        $display("[4] OUT with 0xFF payload (bit stuffing), ACK and NAK handshakes");
        fill_const(8, 8'hFF);
        xact_out(PID_OUT, 7'd5, 4'd2, PID_DATA1, 1, 0, 2);
        ck(u_dev.h_nstuff >= 10, "0xFF payload: fewer than 10 stuff bits");
        $display("    0xFF x8 packet: %0d stuff bits, %0d line cells", u_dev.h_nstuff, u_dev.h_nline);
        fill_const(3, 8'hFF);
        xact_out(PID_OUT, 7'd127, 4'd15, PID_DATA0, 2, 0, 7);   // NAK, max address/endpoint
        ck(u_dev.h_nstuff >= 2, "0xFF x3 payload: fewer than 2 stuff bits");
        fill_const(2, 8'hFF);                                   // 16 ones: stuff after CRC edge cases
        xact_out(PID_OUT, 7'd1, 4'd1, PID_DATA1, 1, 0, 4);
        fill_const(1, 8'h00);                                   // all zeros: transitions only
        xact_out(PID_OUT, 7'd64, 4'd8, PID_DATA0, 1, 0, 5);
        fill_const(0, 8'h00);                                   // zero length packet
        xact_out(PID_OUT, 7'd9, 4'd3, PID_DATA1, 1, 0, 3);
        ck(u_dev.h_len == 0 && u_dev.h_nbits == 32, "zero length data packet is not SYNC PID CRC16");
        ck(u_dev.h_crc_rx === 16'h0000, "zero length packet CRC16 is not 0000");

        //----------------------------------------------------------------------
        $display("[5] IN data from the device at -1.5 %%, 0, +1.5 %% (B8), CRC good");
        fill_random(8);
        xact_in(7'd3, 4'd1, 4, 0, -150, 3, 1);
        fill_random(8);
        xact_in(7'd3, 4'd1, 3, 0, 0, 3, 1);
        fill_random(8);
        xact_in(7'd3, 4'd1, 4, 0, 150, 3, 1);
        fill_const(8, 8'hFF);                                   // stuffing in the receive direction
        xact_in(7'd4, 4'd2, 3, 0, 150, 4, 1);
        fill_const(8, 8'hFF);
        xact_in(7'd4, 4'd2, 4, 0, -150, 7, 1);
        fill_const(0, 8'h00);                                   // zero length
        xact_in(7'd4, 4'd2, 3, 0, 0, 2, 1);
        fill_random(1);
        xact_in(7'd4, 4'd2, 4, 0, 75, 5, 1);

        //----------------------------------------------------------------------
        $display("[6] error cases: corrupted CRC, stuff error, no response (RX_TMO), no handshake");
        fill_random(5);
        xact_in(7'd8, 4'd0, 4, 1, 0, 3, 0);                     // CRC corrupted
        fill_random(8);
        xact_in(7'd8, 4'd0, 3, 1, 100, 3, 0);                   // CRC corrupted, fast device
        fill_const(8, 8'hFF);
        xact_in(7'd8, 4'd0, 4, 2, 0, 3, 0);                     // stuff error (7 ones)
        fill_random(4);
        xact_in(7'd8, 4'd0, 4, 3, 0, 3, 0);                     // no response
        fill_const(2, 8'h5A);
        xact_out(PID_OUT, 7'd2, 4'd2, PID_DATA0, 0, 0, 3);      // no handshake -> timeout
        // after all the errors the chip still works: one good transaction
        fill_random(6);
        xact_in(7'd8, 4'd0, 3, 0, -50, 3, 1);

        //----------------------------------------------------------------------
        $display("[7] random transactions (seed %0d)", seed);
        n_rand_pk = 0;
        for (t = 0; t < 30; t = t + 1) begin
            typ    = {$random(seed)} % 16;
            len_r  = {$random(seed)} % 9;
            turn_r = 2 + ({$random(seed)} % 6);
            a_r    = $random(seed);
            e_r    = $random(seed);
            case ({$random(seed)} % 5)
                0: ppm_r = -150;
                1: ppm_r = 150;
                2: ppm_r = 0;
                default: ppm_r = ({$random(seed)} % 301) - 150;
            endcase
            if (typ < 7) begin
                // IN, good data, host ACK (random payload, sometimes 0xFF heavy)
                if (({$random(seed)} % 4) == 0) fill_const(len_r, 8'hFF); else fill_random(len_r);
                $display("    #%0d IN  len=%0d ppm=%0d turn=%0d addr=%0d ep=%0d", t, len_r, ppm_r, turn_r, a_r, e_r);
                xact_in(a_r, e_r, (t % 2) ? 4 : 3, 0, ppm_r, turn_r, 1);
                n_rand_pk = n_rand_pk + 3;
            end else if (typ < 10) begin
                // OUT with data, device ACK
                if (({$random(seed)} % 4) == 0) fill_const(len_r, 8'hFF); else fill_random(len_r);
                $display("    #%0d OUT len=%0d turn=%0d ppm=%0d addr=%0d ep=%0d", t, len_r, turn_r, ppm_r, a_r, e_r);
                xact_out((t % 3 == 0) ? PID_SETUP : PID_OUT, a_r, e_r, (t % 2) ? PID_DATA1 : PID_DATA0,
                         1 + (t % 2), ppm_r, turn_r);
                n_rand_pk = n_rand_pk + 3;
            end else if (typ < 12) begin
                fill_random(1 + len_r % 8);
                $display("    #%0d IN  bad CRC len=%0d ppm=%0d", t, plen, ppm_r);
                xact_in(a_r, e_r, 4, 1, ppm_r, turn_r, 0);
                n_rand_pk = n_rand_pk + 2;
            end else if (typ < 14) begin
                fill_random(len_r);
                pay[0] = 8'hFF; if (plen < 2) plen = 2; pay[1] = 8'hFF;
                $display("    #%0d IN  stuff error len=%0d ppm=%0d", t, plen, ppm_r);
                xact_in(a_r, e_r, 3, 2, ppm_r, turn_r, 0);
                n_rand_pk = n_rand_pk + 2;
            end else begin
                fill_random(len_r);
                $display("    #%0d IN  no response", t);
                xact_in(a_r, e_r, 3, 3, 0, turn_r, 0);
                n_rand_pk = n_rand_pk + 1;
            end
        end

        //----------------------------------------------------------------------
        wait_dev_idle;
        pe_wait_cycles(200);
        ctx = "end";
        ck(contention == 0, "bus contention happened during the run");
        ck(u_dev.viol == 0, "BFM protocol violations");
        ck(pad[0] === 1'b1 && pad[1] === 1'b0, "bus is not idle J at the end");
        $display("summary: %0d host packets judged, %0d device packets received by the chip, %0d random packets",
                 st_hpk, st_dpk, n_rand_pk);
        $display("  B1 host bit time min/max = %0.3f / %0.3f ns", st_bit_min, st_bit_max);
        $display("  B7 host EOP SE0 min/max = %0.1f / %0.1f ns, J driven min/max = %0.1f / %0.1f ns",
                 st_se0_min, st_se0_max, st_j_min, st_j_max);
        $display("  B9 RX_TMO=80 ticks: %0d timeouts, arm -> timeout latency min/max = %0d / %0d clk (880 nominal)",
                 tmo_cnt, tmo_lat_min, tmo_lat_max);
        ck(tmo_cnt >= 2, "fewer timeouts than expected");
        ck(st_hpk >= 40, "fewer host packets than expected");
        ck(n_rand_pk >= 20, "fewer than 20 random packets");
        `TB_SUMMARY
        $finish;
    end

endmodule
