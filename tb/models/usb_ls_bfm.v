`timescale 1ns/1ps
//==============================================================================
// usb_ls_bfm - behavioural low-speed USB (1.5 Mb/s) DEVICE: PHY + packet layer
//
// Purpose
//   Counterpart of a USB host for the protocol emulator testbench (tb_pe_usb).
//   Not synthesizable.  Plain Verilog-2001 (no SystemVerilog constructs).
//
//   RECEIVE (host -> device, decoded on D-/D+):
//     * oversampled (16x nominal bit time) DPLL: every line-state change restarts
//       the phase, a bit is decided 8 oversample periods after the last change
//       (edge-resynchronised sampling); the bit rate of the host is NOT assumed
//     * NRZI decode, destuffing with stuff-error detection (7th consecutive 1) and a
//       check that a trailing 6th one is followed by a stuff bit before EOP
//     * SYNC check (0x80), PID check (PID[7:4] == ~PID[3:0]), CRC5 (tokens, 11 bit
//       payload) and CRC16 (data packets) computed here, independently of the DUT
//       (textbook MSB-first, non-reflected shift register)
//     * EOP = SE0 followed by J; widths are measured with real-time stamps of the line
//       changes, the J width is measured from the host output enables (host_oe)
//     * bit time of the host is measured from the 7 SYNC edges (6 bit times)
//     * every packet is judged and the result is left in the h_* variables; h_cnt
//       increments once the judgement is complete (the testbench polls it)
//   TRANSMIT (device -> host): after a host packet, if rs_kind != 0, the BFM waits
//     rs_turn nominal bit times (counted from the host's SE0 -> J edge) plus a random
//     0..10 ns skew (so that the packet is asynchronous to the DUT clock) and sends
//     SYNC + PID [+ payload + CRC16] with NRZI + stuffing and EOP (SE0 2 bit, J 1 bit),
//     using a bit time that is offset by rs_ppm100 (bit RATE offset in 0.01 %).
//     Options: corrupt the CRC16 (rs_crc_xor), omit one stuff bit (rs_stuff_err),
//     or do not respond (rs_kind = 0).  The configuration is one-shot (rs_oneshot).
//
// Ports
//   dm, dp    D- and D+ (inout nets; the testbench supplies pull-up on D- (device
//             low-speed pull-up) and pull-down on D+ (host)).
//             Line states: J = D- 1 / D+ 0, K = D- 0 / D+ 1, SE0 = 0/0.
//   host_oe   {D+ output enable, D- output enable} of the DUT (used for the bus
//             release / J width checks, the BFM itself only reads dm/dp).
//
// Result variables of the last host packet (valid after h_cnt incremented)
//   h_kind 1 token / 2 data / 3 handshake / 0 other, h_pid, h_pid_byte, h_addr, h_endp,
//   h_len, h_data[], h_crc_rx / h_crc_exp (CRC field as it appears in the bytes),
//   h_sync_ok, h_pid_ok, h_crc_ok, h_len_ok, h_stuff_ok, h_cells_ok, h_time_ok,
//   h_grid_ok, h_sync_line (sampled line symbols of the SYNC, KJKJKJKK = 0x2A), h_eop_ok (SE0 then J, J stable), h_rel_ok (host released the bus),
//   h_bit_ns, h_se0_ns, h_jdrv_ns, h_nbits, h_nline, h_nstuff, viol (protocol anomalies)
//==============================================================================
module usb_ls_bfm #(
    parameter real    BIT_NS = 666.666667,   // nominal low-speed bit time
    parameter integer MAXB   = 1200,         // max logical bits per packet
    parameter integer MAXE   = 4096          // line-change log depth
) (
    inout  wire       dm,
    inout  wire       dp,
    input  wire [1:0] host_oe
);

    localparam [1:0] LS_SE0 = 2'b00, LS_J = 2'b01, LS_K = 2'b10, LS_SE1 = 2'b11;
    localparam integer R_IDLE = 0, R_PKT = 1, R_SE0 = 2, R_JCHK = 3;

    //--------------------------------------------------------------------------
    // line drive
    //--------------------------------------------------------------------------
    reg dm_o = 1'b1, dp_o = 1'b0, drv = 1'b0;
    reg tx_busy = 1'b0;                 // a response is pending or being sent
    assign dm = drv ? dm_o : 1'bz;
    assign dp = drv ? dp_o : 1'bz;

    wire [1:0] ls = {dp, dm};

    //--------------------------------------------------------------------------
    // line change log (zero-width glitches inside one time step are merged)
    //--------------------------------------------------------------------------
    real     chg_t [0:MAXE-1];
    reg [1:0] chg_s [0:MAXE-1];
    integer  nchg = 0;
    real     t_now;
    always @(ls) begin
        t_now = $realtime;
        if (nchg > 0 && chg_t[(nchg-1) % MAXE] == t_now) begin
            chg_s[(nchg-1) % MAXE] = ls;
        end else begin
            chg_t[nchg % MAXE] = t_now;
            chg_s[nchg % MAXE] = ls;
            nchg = nchg + 1;
        end
    end

    function real ct;
        input integer i;
        begin ct = chg_t[i % MAXE]; end
    endfunction

    // host output enables: time of the last release of both lines
    real t_oe_rel = -1.0;
    always @(host_oe) begin
        if (host_oe === 2'b00) t_oe_rel = $realtime;
    end

    //--------------------------------------------------------------------------
    // CRC helpers (textbook MSB-first, non-reflected; independent of the DUT)
    //--------------------------------------------------------------------------
    function [4:0] crc5_field;           // field as it appears in token byte3[7:3]
        input [10:0] d;
        integer i; reg [4:0] c; reg fb;
        begin
            c = 5'h1F;
            for (i = 0; i < 11; i = i + 1) begin
                fb = c[4] ^ d[i];
                c = {c[3:0], 1'b0};
                if (fb) c = c ^ 5'h05;
            end
            c = ~c;                                  // sent MSB first
            crc5_field = {c[0], c[1], c[2], c[3], c[4]};
        end
    endfunction

    function [15:0] crc16_next;
        input [15:0] c;
        input        b;
        reg fb;
        begin
            fb = c[15] ^ b;
            crc16_next = {c[14:0], 1'b0};
            if (fb) crc16_next = crc16_next ^ 16'h8005;
        end
    endfunction

    function [15:0] rev16;
        input [15:0] v;
        integer i;
        begin for (i = 0; i < 16; i = i + 1) rev16[i] = v[15-i]; end
    endfunction

    //--------------------------------------------------------------------------
    // oversampled receiver (host -> device)
    //--------------------------------------------------------------------------
    reg os_clk;
    initial begin
        os_clk = 1'b0;
        #1.7;
        forever #(BIT_NS/32.0) os_clk = ~os_clk;
    end

    integer rx_st = R_IDLE, ph = 0, nb = 0, nline = 0, nrun = 0, nstuff = 0, jt = 0;
    reg [1:0] ps = LS_J, prev_ls = LS_J;
    reg       lb [0:MAXB-1];            // decoded logical bits (destuffed)
    reg       stuff_err_f = 1'b0, eopj_ok = 1'b1, jchk_ok = 1'b1, bit_v;
    reg [7:0] sync_line = 8'h00;        // first 8 sampled line symbols, bit i = 1 for J
    integer   pk_e0 = 0, se0_e = 0;
    real      se0_t0 = 0.0, se0_t1 = 0.0;
    integer   viol = 0;

    // ---- judged result of the last host packet
    integer   h_cnt = 0;
    integer   h_kind = 0, h_len = 0, h_nbits = 0, h_nline = 0, h_nstuff = 0, h_exp_nline = 0;
    reg [3:0] h_pid = 4'h0;
    reg [7:0] h_pid_byte = 8'h00;
    reg [7:0] h_data [0:15];
    reg [7:0] h_byte [0:63];
    reg [6:0] h_addr = 7'd0;
    reg [3:0] h_endp = 4'd0;
    reg [15:0] h_crc_rx = 16'h0, h_crc_exp = 16'h0;
    reg [7:0] h_sync_line = 8'h00;      // KJKJKJKK = 8'h2A (bit i = 1 for J)
    reg       h_sync_ok = 1'b0, h_pid_ok = 1'b0, h_crc_ok = 1'b0, h_len_ok = 1'b0,
              h_stuff_ok = 1'b0, h_cells_ok = 1'b0, h_time_ok = 1'b0, h_grid_ok = 1'b0,
              h_eop_ok = 1'b0, h_rel_ok = 1'b0, h_whole = 1'b0;
    real      h_bit_ns = 0.0, h_se0_ns = 0.0, h_jdrv_ns = 0.0;
    real      h_grid_err_ns = 0.0;

    // device response configuration (set by the testbench, hierarchically)
    integer   rs_kind = 0;                // 0 none, 1 ACK, 2 NAK, 3 DATA0, 4 DATA1, 5 STALL
    integer   rs_len = 0;
    reg [7:0] rs_pay [0:15];
    reg [15:0] rs_crc_xor = 16'h0000;     // XORed into the transmitted CRC16
    reg       rs_stuff_err = 1'b0;        // omit the first stuff bit that is followed by a 1
    integer   rs_ppm100 = 0;              // bit rate offset in 0.01 %: +150 = 1.5 % faster
    integer   rs_turn = 3;                // turnaround in nominal bit times from the host EOP J edge
    integer   rs_seed = 32'h1234567;
    reg       rs_oneshot = 1'b1;
    // device transmit status
    integer   d_cnt = 0, d_nline = 0;
    real      d_bit_ns = 0.0;
    reg       stuff_injected = 1'b0;

    event ev_resp;

    task judge_host_packet;
        integer i, k, nbytes, nl_exp, run;
        reg [7:0] by;
        reg [10:0] a11;
        reg [15:0] c;
        real tm, dt, err, tgrid;
        begin
            // ---------------- bytes
            nbytes = nb / 8;
            h_nbits = nb;
            h_whole = ((nb % 8) == 0) && (nb <= MAXB);
            for (i = 0; i < nbytes && i < 64; i = i + 1) begin
                by = 8'h00;
                for (k = 0; k < 8; k = k + 1) by[k] = lb[8*i + k];
                h_byte[i] = by;
            end
            h_sync_line = sync_line;
            h_sync_ok = (nbytes >= 1) && (h_byte[0] == 8'h80);
            h_pid_byte = (nbytes >= 2) ? h_byte[1] : 8'h00;
            h_pid      = h_pid_byte[3:0];
            h_pid_ok   = (nbytes >= 2) && (h_pid_byte[7:4] == ~h_pid_byte[3:0]);
            h_kind = 0; h_len = 0; h_len_ok = 1'b0; h_crc_ok = 1'b0;
            h_crc_rx = 16'h0; h_crc_exp = 16'h0; h_addr = 7'd0; h_endp = 4'd0;
            if (h_pid_ok) begin
                case (h_pid[1:0])
                2'b01: begin                                     // token
                    h_kind = 1;
                    h_len_ok = (nbytes == 4);
                    if (nbytes >= 4) begin
                        a11 = {h_byte[3][2:0], h_byte[2]};
                        h_addr = a11[6:0]; h_endp = a11[10:7];
                        h_crc_rx  = {11'd0, h_byte[3][7:3]};
                        h_crc_exp = {11'd0, crc5_field(a11)};
                        h_crc_ok  = (h_crc_rx == h_crc_exp);
                    end
                end
                2'b11: begin                                     // data
                    h_kind = 2;
                    h_len = nbytes - 4;
                    h_len_ok = (nbytes >= 4) && (h_len <= 16);
                    if (h_len_ok) begin
                        c = 16'hFFFF;
                        for (i = 0; i < h_len; i = i + 1) begin
                            h_data[i] = h_byte[2 + i];
                            for (k = 0; k < 8; k = k + 1) c = crc16_next(c, h_byte[2 + i][k]);
                        end
                        h_crc_rx  = {h_byte[3 + h_len], h_byte[2 + h_len]};
                        h_crc_exp = rev16(~c);
                        h_crc_ok  = (h_crc_rx == h_crc_exp);
                    end
                end
                2'b10: begin                                     // handshake
                    h_kind = 3;
                    h_len_ok = (nbytes == 2);
                    h_crc_ok = 1'b1;                             // none
                end
                default: begin h_kind = 0; end
                endcase
            end
            // ---------------- line coding: stuff bits
            h_nline = nline; h_nstuff = nstuff;
            run = 0; nl_exp = nb;
            for (i = 0; i < nb && i < MAXB; i = i + 1) begin
                run = lb[i] ? run + 1 : 0;
                if (run == 6) begin nl_exp = nl_exp + 1; run = 0; end
            end
            h_exp_nline = nl_exp;
            h_cells_ok  = (nline == nl_exp);
            h_stuff_ok  = !stuff_err_f && (nrun != 6);
            // ---------------- timing: bit time from the 7 SYNC edges, then grid check
            if (se0_e - pk_e0 >= 7) tm = (ct(pk_e0 + 6) - ct(pk_e0)) / 6.0;
            else                     tm = BIT_NS;
            h_bit_ns = tm;
            h_grid_ok = 1'b1; h_grid_err_ns = 0.0;
            for (i = pk_e0; i < se0_e - 1; i = i + 1) begin
                dt  = ct(i + 1) - ct(i);
                k   = $rtoi(dt / tm + 0.5);
                err = dt - k * tm;
                if (err < 0.0) err = -err;
                if (k < 1 || err > 0.03 * tm) h_grid_ok = 1'b0;
                if (err > h_grid_err_ns) h_grid_err_ns = err;
            end
            // number of cells between the first edge and the SE0 edge (the SE0 starts a
            // few clk after the last cell boundary, hence the rounding)
            tgrid = (se0_t0 - ct(pk_e0)) / tm;
            h_time_ok = ($rtoi(tgrid + 0.5) == nline);
            // ---------------- EOP
            h_se0_ns = se0_t1 - se0_t0;
            h_eop_ok = eopj_ok && jchk_ok;
            if (t_oe_rel > se0_t1) begin
                h_rel_ok   = (host_oe === 2'b00);
                h_jdrv_ns  = t_oe_rel - se0_t1;
            end else begin
                h_rel_ok   = 1'b0;
                h_jdrv_ns  = -1.0;
            end
            $display("BFM @%0t: host pkt #%0d kind=%0d pid=%h len=%0d nbits=%0d cells=%0d stuff=%0d bit=%0.2fns se0=%0.1fns jdrv=%0.1fns crc_ok=%0d",
                     $time, h_cnt + 1, h_kind, h_pid, h_len, nb, nline, nstuff, h_bit_ns, h_se0_ns,
                     h_jdrv_ns, h_crc_ok);
            h_cnt = h_cnt + 1;
            // ---------------- schedule the response
            if (rs_kind != 0) begin
                tx_busy = 1'b1;
                -> ev_resp;
            end
        end
    endtask

    always @(posedge os_clk) begin : dec
        reg [1:0] s;
        s = ls;
        if (tx_busy || drv) begin
            rx_st = R_IDLE; ph = 0;
        end else begin
            case (rx_st)
            R_IDLE: begin
                if (s == LS_K && ps == LS_J) begin
                    rx_st = R_PKT; ph = 0; nb = 0; nline = 0; nrun = 0; nstuff = 0;
                    prev_ls = LS_J; stuff_err_f = 1'b0; pk_e0 = nchg - 1;
                end
            end
            R_PKT: begin
                if (s !== ps) ph = 0;
                else          ph = (ph == 15) ? 0 : ph + 1;
                if (ph == 8) begin
                    if (s == LS_SE0) begin
                        rx_st = R_SE0; se0_e = nchg - 1; se0_t0 = ct(nchg - 1);
                    end else if (s == LS_J || s == LS_K) begin
                        bit_v = (s == prev_ls);
                        prev_ls = s;
                        if (nline < 8) sync_line[nline] = (s == LS_J);
                        nline = nline + 1;
                        if (nrun == 6) begin                      // this cell is a stuff bit
                            if (bit_v) stuff_err_f = 1'b1;
                            nrun = 0; nstuff = nstuff + 1;
                        end else begin
                            nrun = bit_v ? nrun + 1 : 0;
                            if (nb < MAXB) lb[nb] = bit_v;
                            nb = nb + 1;
                        end
                    end else begin
                        viol = viol + 1;
                        rx_st = R_IDLE;
                    end
                end
            end
            R_SE0: begin
                if (s != LS_SE0) begin
                    se0_t1 = ct(nchg - 1);
                    eopj_ok = (s == LS_J);
                    jchk_ok = 1'b1; jt = 0;
                    rx_st = R_JCHK;
                end else if ($realtime - se0_t0 > 8.0 * BIT_NS) begin
                    viol = viol + 1;                              // bus reset, not a packet
                    rx_st = R_IDLE;
                end
            end
            R_JCHK: begin
                jt = jt + 1;
                if (s != LS_J) jchk_ok = 1'b0;
                if (jt >= 28) begin                               // 1.75 bit times of J seen
                    judge_host_packet;
                    rx_st = R_IDLE;
                end
            end
            default: rx_st = R_IDLE;
            endcase
        end
        ps = s;
    end

    //--------------------------------------------------------------------------
    // transmitter (device -> host)
    //--------------------------------------------------------------------------
    reg ob [0:MAXB-1];                   // logical bits to send
    reg lsq [0:2*MAXB-1];                // line symbols after stuffing/NRZI (1 = J, 0 = K)
    integer nob = 0;

    task put_bit;
        input b;
        begin ob[nob] = b; nob = nob + 1; end
    endtask

    task put_byte;
        input [7:0] v;
        integer k;
        begin for (k = 0; k < 8; k = k + 1) put_bit(v[k]); end
    endtask

    task dev_send;
        integer i, k, run, nl;
        reg [3:0]  pid;
        reg [15:0] c;
        reg        lvl, b;
        real       tb;
        begin
            nob = 0;
            put_byte(8'h80);
            case (rs_kind)
                1: pid = 4'h2;       // ACK
                2: pid = 4'hA;       // NAK
                3: pid = 4'h3;       // DATA0
                4: pid = 4'hB;       // DATA1
                default: pid = 4'hE; // STALL
            endcase
            put_byte({~pid, pid});
            if (rs_kind == 3 || rs_kind == 4) begin
                c = 16'hFFFF;
                for (i = 0; i < rs_len; i = i + 1) begin
                    put_byte(rs_pay[i]);
                    for (k = 0; k < 8; k = k + 1) c = crc16_next(c, rs_pay[i][k]);
                end
                c = ~c ^ rs_crc_xor;
                for (k = 15; k >= 0; k = k - 1) put_bit(c[k]);   // MSB first
            end
            // NRZI + bit stuffing
            run = 0; lvl = 1'b1; nl = 0; stuff_injected = 1'b0;
            for (i = 0; i < nob; i = i + 1) begin
                b = ob[i];
                if (!b) lvl = ~lvl;
                lsq[nl] = lvl; nl = nl + 1;
                run = b ? run + 1 : 0;
                if (run == 6) begin
                    if (rs_stuff_err && !stuff_injected && (i + 1 < nob) && ob[i + 1]) begin
                        stuff_injected = 1'b1;                  // omit the stuff bit
                    end else begin
                        lvl = ~lvl; lsq[nl] = lvl; nl = nl + 1; // stuff 0 = transition
                    end
                    run = 0;
                end
            end
            d_nline = nl;
            tb = BIT_NS * 10000.0 / (10000.0 + rs_ppm100);
            d_bit_ns = tb;
            for (i = 0; i < nl; i = i + 1) begin
                dm_o = lsq[i]; dp_o = ~lsq[i];
                if (i == 0) drv = 1'b1;
                #(tb);
            end
            dm_o = 1'b0; dp_o = 1'b0; #(2.0 * tb);               // EOP: SE0 for 2 bit times
            dm_o = 1'b1; dp_o = 1'b0; #(tb);                     // J for 1 bit time
            drv = 1'b0;
            d_cnt = d_cnt + 1;
            if (rs_oneshot) rs_kind = 0;
        end
    endtask

    always @(ev_resp) begin : respond
        real dly, jit;
        dly = rs_turn * BIT_NS - ($realtime - se0_t1);
        if (dly < 0.0) dly = 0.0;
        jit = ({$random(rs_seed)} % 10000) / 1000.0;             // 0 .. 10 ns
        #(dly + jit);
        dev_send;
        tx_busy = 1'b0;
    end

endmodule
