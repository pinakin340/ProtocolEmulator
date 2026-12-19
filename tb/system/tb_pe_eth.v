`timescale 1ns/1ps
//==============================================================================
// tb_pe_eth - 10BASE-T (10 Mb/s Manchester) on protocol_emulator_top at 60 MHz
//
// Firmware: firmware/ethernet_10bt.pasm (half duplex: link pulses, transmit, receive).
// DUT pads: pad0 = TD+ (DAT), pad1 = TD- (AUX = ~DAT), pad2 = RD+ (dat_in), pad3 = RD- (aux_in).
// Link partner: tb/models/eth10_bfm.v (edge-timed Manchester receiver + transmitter).
// The test plays the host driver: it builds frames (CRC-32 FCS), Manchester-codes the bytes for the
// TX FIFO, drains the RX FIFO and decodes the half-bit samples.
//
//   E1  link pulses: width 100 ns, spacing 8..24 ms (802.3), firmware value 959 175 clk
//   E2  transmit: 64-byte minimum frame, random lengths, two frames queued back to back
//       (gap >= 9.6 us), one 1518-byte maximum frame; the BFM checks every edge on the 50 ns grid,
//       the pair is differential, preamble / SFD, whole bytes, FCS, TP_IDL 250..400 ns
//   E3  receive: frames from the BFM at 0, +100 and -100 ppm, with 0 / 4 ns edge jitter,
//       TP_IDL 250 / 300 / 350 ns, 64 .. 1518 bytes; host decode must return the exact bytes
//   E4  a link pulse from the partner stores nothing (hunt timeout) and the engine returns to idle
//   E5  half duplex: receive, then transmit at once (the partner defers 9.6 us after our carrier,
//       as 802.3 asks: the firmware does not listen during its own inter-frame gap); no TX_OVERFLOW / RX_OVERRUN anywhere
//
// Seed: default fixed, override with +seed=N.
//==============================================================================
module tb_pe_eth;
    integer errors = 0;
    `include "tb_utils.vh"

    reg clk = 0;
    always #8.333 clk = ~clk;                   // 60 MHz (16.666 ns)
    reg rst_n = 0;

    reg         wb_cyc = 0, wb_stb = 0, wb_we = 0;
    reg  [9:0]  wb_adr = 0;
    reg  [15:0] wb_dat_w = 0;
    wire [15:0] wb_dat_r;
    wire        wb_ack;
    wire        irq;
    reg  [15:0] prog_mem_img [0:127];

    wire [11:0] pad_out, pad_oe;
    wire        rd_p, rd_n;
    wire        td_p = pad_oe[0] ? pad_out[0] : 1'bz;
    wire        td_n = pad_oe[1] ? pad_out[1] : 1'bz;
    wire [11:0] pad_in = {8'h00, rd_n, rd_p, td_n, td_p};

    protocol_emulator_top #(.BUS_W(16), .ADR_W(10), .PM_AW(7), .BUF_AW(4),
                            .N_PADS(12), .N_CS(7)) dut (
        .clk(clk), .rst_n(rst_n),
        .wb_cyc_i(wb_cyc), .wb_stb_i(wb_stb), .wb_we_i(wb_we),
        .wb_adr_i(wb_adr), .wb_dat_i(wb_dat_w), .wb_dat_o(wb_dat_r), .wb_ack_o(wb_ack),
        .irq(irq), .pad_out(pad_out), .pad_oe(pad_oe), .pad_in(pad_in)
    );

    eth10_bfm u_eth (.td_p(td_p), .td_n(td_n), .rd_p(rd_p), .rd_n(rd_n));

    `include "wb_host_bfm.vh"

    integer seed = 32'h0E7E_10B7;
    integer seed0;

    initial begin
        #60000000;                              // 60 ms
        errors = errors + 1;
        $display("watchdog expired");
        `TB_SUMMARY
        $finish;
    end

    //--------------------------------------------------------------------------
    // host driver
    //--------------------------------------------------------------------------
    localparam [15:0] SFD_WORD = 16'hA666;
    reg  [7:0]  exp_b [0:2047];                 // frame bytes after the SFD, FCS included
    integer     exp_len;
    reg         samp [0:65535];                 // received half-bit samples
    integer     ns;
    reg  [7:0]  dec_b [0:2047];
    integer     dec_len;

    // Manchester word of one byte for the TX FIFO (sent LSB first, two half-bits per bit):
    // W[2i] = first half = ~b[i], W[2i+1] = second half = b[i]
    function [15:0] man_word;
        input [7:0] b;
        integer i;
        begin
            man_word = 16'h0000;
            for (i = 0; i < 8; i = i + 1) begin
                man_word[2*i]     = ~b[i];
                man_word[2*i + 1] =  b[i];
            end
        end
    endfunction

    // exp_b <= destination, source, EtherType 0x88B5, random payload, FCS; len includes the FCS
    task build_frame;
        input integer len;
        integer i;
        reg [31:0] c;
        begin
            for (i = 0; i < 6; i = i + 1) exp_b[i] = 8'hFF;
            exp_b[6] = 8'h02; exp_b[7] = 8'h00; exp_b[8] = 8'h00;
            exp_b[9] = 8'h00; exp_b[10] = 8'h00; exp_b[11] = 8'h01;
            exp_b[12] = 8'h88; exp_b[13] = 8'hB5;
            for (i = 14; i < len - 4; i = i + 1) exp_b[i] = $random(seed);
            c = 32'hFFFFFFFF;
            for (i = 0; i < len - 4; i = i + 1) c = u_eth.crc32_byte(c, exp_b[i]);
            c = ~c;
            exp_b[len-4] = c[7:0];  exp_b[len-3] = c[15:8];
            exp_b[len-2] = c[23:16]; exp_b[len-1] = c[31:24];
            exp_len = len;
        end
    endtask

    // push one word, waiting for room in the TX region (8 words)
    task tx_push;
        input [15:0] w;
        reg   [15:0] st;
        integer guard;
        begin
            guard = 0;
            wb_read(PE_BUF_STATUS, st);
            while (st[10] && guard < 1000) begin wb_read(PE_BUF_STATUS, st); guard = guard + 1; end
            `CHECK(!st[10], "TX FIFO never had room")
            wb_write(PE_BUF_TXDATA, w);
        end
    endtask

    // queue the current exp_b frame: length word, SFD word, byte words
    task host_tx_frame;
        integer i;
        begin
            tx_push(exp_len[15:0]);
            tx_push(SFD_WORD);
            for (i = 0; i < exp_len; i = i + 1) tx_push(man_word(exp_b[i]));
        end
    endtask

    task wait_bfm_frames;
        input integer n;
        integer guard;
        begin
            guard = 0;
            while (u_eth.rx_frames < n && guard < 200000) begin @(posedge clk); guard = guard + 1; end
            `CHECK(u_eth.rx_frames >= n, "frame never seen on TD")
        end
    endtask

    task check_tx_bytes;
        input [8*32-1:0] name;
        integer i, bad;
        begin
            bad = 0;
            if (u_eth.rx_len != exp_len) begin
                $display("  %0s: received %0d bytes, sent %0d", name, u_eth.rx_len, exp_len);
                bad = 1;
            end
            for (i = 0; i < exp_len && !bad; i = i + 1)
                if (u_eth.rx_buf[i] !== exp_b[i]) begin
                    $display("  %0s: byte %0d got %02h expected %02h", name, i, u_eth.rx_buf[i], exp_b[i]);
                    bad = 1;
                end
            `CHECK(bad == 0, name)
        end
    endtask

    // drain the RX region until the 0x0000 end marker; samples go to samp[0 .. ns-1]
    task host_rx_drain;
        reg   [15:0] st, w;
        integer k, guard, n;
        reg   fin;
        begin
            ns = 0; fin = 0; guard = 0;
            while (!fin && guard < 400000) begin
                wb_read(PE_BUF_STATUS, st);
                n = st[9:5];
                while (n > 0 && !fin) begin
                    wb_read(PE_BUF_RXDATA, w);
                    if (w == 16'h0000) fin = 1;
                    else for (k = 0; k < 8; k = k + 1) begin samp[ns] = w[k]; ns = ns + 1; end
                    n = n - 1;
                end
                guard = guard + 1;
            end
            `CHECK(fin, "RX end marker never arrived")
        end
    endtask

    // samples -> bytes after the SFD. Bit i is sample 2i; sample 2i-1 must be its complement.
    task host_rx_decode;
        integer i, nbit, sfd, j, k;
        reg [7:0] by;
        begin
            nbit = 0;
            while ((2*nbit < ns) && (nbit == 0 || samp[2*nbit-1] === ~samp[2*nbit])) nbit = nbit + 1;
            sfd = -1;
            for (i = 1; i < nbit && sfd < 0; i = i + 1)
                if (samp[2*i-2] === 1'b1 && samp[2*i] === 1'b1) sfd = i;   // the "11" that ends the SFD
            dec_len = 0;
            if (sfd < 0) begin
                $display("  RX decode: no SFD in %0d bits", nbit);
            end else begin
                dec_len = (nbit - sfd - 1) / 8;
                for (j = 0; j < dec_len; j = j + 1) begin
                    for (k = 0; k < 8; k = k + 1) by[k] = samp[2*(sfd + 1 + 8*j + k)];
                    dec_b[j] = by;
                end
            end
        end
    endtask

    // the partner sends exp_b; the host drains and decodes; bytes must match exactly
    task rx_case;
        input real ppm, jit, tpidl;
        input [8*32-1:0] name;
        integer i, bad;
        reg [31:0] c;
        begin
            for (i = 0; i < exp_len; i = i + 1) u_eth.tx_buf[i] = exp_b[i];
            fork
                u_eth.send_frame(exp_len, ppm, jit, tpidl);
                host_rx_drain;
            join
            host_rx_decode;
            c = 32'hFFFFFFFF;                       // the driver's own FCS check
            for (i = 0; i < dec_len - 4; i = i + 1) c = u_eth.crc32_byte(c, dec_b[i]);
            c = ~c;
            `CHECK(dec_len >= 64 && c == {dec_b[dec_len-1], dec_b[dec_len-2], dec_b[dec_len-3], dec_b[dec_len-4]},
                   "E3/E5 host FCS check of the received frame")
            bad = (dec_len != exp_len);
            if (bad) $display("  %0s: decoded %0d bytes, sent %0d (%0d samples)", name, dec_len, exp_len, ns);
            for (i = 0; i < exp_len && !bad; i = i + 1)
                if (dec_b[i] !== exp_b[i]) begin
                    $display("  %0s: byte %0d got %02h expected %02h", name, i, dec_b[i], exp_b[i]);
                    bad = 1;
                end
            `CHECK(bad == 0, name)
            $display("  %0s: %0d bytes ok (%0d samples, %0.0f ppm, jitter %0.0f ns, TP_IDL %0.0f ns)",
                     name, exp_len, ns, ppm, jit, tpidl);
        end
    endtask

    //--------------------------------------------------------------------------
    // main
    //--------------------------------------------------------------------------
    integer i, f0, len;
    reg [31:0] c;
    reg [15:0] rd;
    real t_e1;

    initial begin
        if ($value$plusargs("seed=%d", seed0)) seed = seed0;
        $display("tb_pe_eth seed = %0d", seed);

        // CRC-32 reference value ("123456789" -> 0xCBF43926)
        c = 32'hFFFFFFFF;
        for (i = 0; i < 9; i = i + 1) c = u_eth.crc32_byte(c, 8'h31 + i);
        `CHECK(~c == 32'hCBF43926, "CRC-32 reference vector")
        `CHECK(man_word(8'h55) == 16'h6666 && man_word(8'hD5) == SFD_WORD, "Manchester words of 0x55 / 0xD5")

        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (5) @(posedge clk);

        $readmemh("ethernet_10bt.hex", prog_mem_img);
        wb_write(PE_BRG_BAUD, 16'h0000);        // R = 1
        wb_write(PE_BRG_CTRL, 16'h0001);
        wb_write(PE_FMT0,  16'h001F);           // 16 bits, LSB first
        wb_write(PE_FMT1,  16'h0C17);           // 8 bits, LSB first, async packet receive
        wb_write(PE_TIM0,  16'h0402);           // CELL 3, samp_t 1
        wb_write(PE_TIM1,  16'h0000);
        wb_write(PE_LINE,  16'h0130);           // diff_en, se0_en, resync_en, idle level 0
        wb_write(PE_ADR,   16'h6666);
        wb_write(PE_RX_TMO, 16'd30);
        wb_write(PE_PAD0 + 0, 16'h0001);        // TD+ = DAT
        wb_write(PE_PAD0 + 1, 16'h0002);        // TD- = AUX
        wb_write(PE_IN_SEL, 16'h0F32);          // dat_in = pad2 (RD+), aux_in = pad3 (RD-)
        pe_load_program(128);
        pe_start(7'd0);

        //---------------------------------------------------------------- E1
        $display("E1 link pulses");
        i = 0;
        while (u_eth.nlp_count < 2 && i < 2000000) begin @(posedge clk); i = i + 1; end
        `CHECK(u_eth.nlp_count >= 2, "E1 two link pulses")
        $display("  pulse width %0.1f .. %0.1f ns, spacing %0.4f ms (firmware: 959175 clk = %0.4f ms)",
                 u_eth.nlp_w_min, u_eth.nlp_w_max, u_eth.nlp_gap_min / 1.0e6, 959175 * 16.666 / 1.0e6);
        `CHECK(u_eth.nlp_w_min > 99.0 && u_eth.nlp_w_max < 101.0, "E1 link pulse width 100 ns")
        `CHECK(u_eth.nlp_gap_min > 8.0e6 && u_eth.nlp_gap_max < 24.0e6, "E1 link pulse spacing 8..24 ms")
        `CHECK(u_eth.nlp_gap_min > 959175*16.666 - 20.0 && u_eth.nlp_gap_max < 959175*16.666 + 20.0,
               "E1 link pulse spacing = firmware count")

        //---------------------------------------------------------------- E2
        $display("E2 transmit");
        f0 = u_eth.rx_frames;
        build_frame(64);
        host_tx_frame;
        wait_bfm_frames(f0 + 1);
        check_tx_bytes("E2 64-byte frame");
        for (i = 0; i < 3; i = i + 1) begin
            len = 64 + ({$random(seed)} % 400);
            f0 = u_eth.rx_frames;
            build_frame(len);
            host_tx_frame;
            wait_bfm_frames(f0 + 1);
            check_tx_bytes("E2 random-length frame");
            $display("  frame of %0d bytes ok", len);
        end
        // two frames queued back to back: the second one waits only for the inter-frame gap
        f0 = u_eth.rx_frames;
        u_eth.ifg_min = 1.0e12;
        build_frame(80);
        host_tx_frame;
        build_frame(72);
        host_tx_frame;                          // pushed while the first frame is on the wire
        wait_bfm_frames(f0 + 2);
        check_tx_bytes("E2 second of two queued frames");
        $display("  queued frames: gap %0.0f ns", u_eth.ifg_min);
        `CHECK(u_eth.ifg_min >= 9600.0 && u_eth.ifg_min < 13000.0, "E2 inter-frame gap 9.6 us")
        f0 = u_eth.rx_frames;
        build_frame(1518);
        host_tx_frame;
        wait_bfm_frames(f0 + 1);
        check_tx_bytes("E2 1518-byte frame");
        $display("  TP_IDL %0.1f .. %0.1f ns, worst edge offset %0.3f ns, BFM errors %0d",
                 u_eth.tpidl_min, u_eth.tpidl_max, u_eth.edge_dev_max, u_eth.rx_errs);

        //---------------------------------------------------------------- E3
        $display("E3 receive");
        build_frame(64);   rx_case(   0.0, 0.0, 300.0, "E3 64 bytes, 0 ppm");
        build_frame(64);   rx_case( 100.0, 4.0, 250.0, "E3 64 bytes, +100 ppm");
        build_frame(64);   rx_case(-100.0, 4.0, 350.0, "E3 64 bytes, -100 ppm");
        for (i = 0; i < 4; i = i + 1) begin
            build_frame(64 + ({$random(seed)} % 300));
            rx_case((i[0] ? 100.0 : -100.0), 4.0, 250.0 + 25.0 * i, "E3 random length");
        end
        build_frame(1518); rx_case( 100.0, 4.0, 250.0, "E3 1518 bytes, +100 ppm");

        //---------------------------------------------------------------- E4
        $display("E4 link pulse from the partner");
        for (i = 0; i < 4; i = i + 1) begin
            u_eth.send_nlp;
            pe_wait_cycles(300);
        end
        wb_check_mask(PE_BUF_STATUS, 16'h2000, 16'h2000, "E4 nothing stored for link pulses");
        wb_check_mask(PE_SUP_STATUS, 16'h0001, 16'h0021, "E4 engine still running, no fault");

        //---------------------------------------------------------------- E5
        $display("E5 half duplex");
        build_frame(100); rx_case(50.0, 4.0, 300.0, "E5 receive");
        f0 = u_eth.rx_frames;
        build_frame(90);
        host_tx_frame;
        wait_bfm_frames(f0 + 1);
        check_tx_bytes("E5 transmit after receive");
        wb_read(PE_IRQ_STATUS, rd);
        `CHECK(rd[15] == 1'b0, "E5 no TX_OVERFLOW")
        `CHECK(rd[7]  == 1'b0, "E5 no RX_OVERRUN")
        `CHECK(rd[14] == 1'b0, "E5 no engine fault")
        `CHECK(u_eth.rx_errs == 0, "BFM receiver checks (edges, TP_IDL, preamble, FCS)")
        $display("  link pulses seen %0d, frames seen on TD %0d, BFM errors %0d, sim time %0.3f ms",
                 u_eth.nlp_count, u_eth.rx_frames, u_eth.rx_errs, $realtime / 1.0e6);

        `TB_SUMMARY
        $finish;
    end
endmodule
