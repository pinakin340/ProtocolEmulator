`timescale 1ns/1ps
// =============================================================================
// eth10_bfm - behavioural 10BASE-T link partner (Manchester, 10 Mb/s), for tb_pe_eth
//
// Receiver (td_p / td_n, the DUT transmit pair). Works on edge times, not on a clock:
//   idle            td_p = td_n = 0
//   link pulse      td_p high with td_n low, from idle; width and spacing are recorded
//   frame           starts with td_n rising (first half of the first preamble 1). Every edge is
//                   classified against the last mid-bit edge: 100 ns later = mid-bit edge, the bit is
//                   the new td_p level; 50 ns later = bit-boundary edge; anything else is an error.
//                   td_n must be ~td_p after every edge (differential). No mid-bit edge 110 ns after
//                   the last one = end of data; then td_p must stay high (TP_IDL) for 250..400 ns,
//                   measured from the end of the last bit, and return to idle.
//   checks          preamble 7 x 0x55 + SFD 0xD5, whole bytes, CRC-32 (FCS) of the frame, gap
//                   between frames >= 9.6 us. The bytes after the SFD (FCS included) are left in
//                   rx_buf[0 .. rx_len-1]; rx_frames counts frames, rx_errs counts failed checks.
// Transmitter (rd_p / rd_n, the DUT receive pair):
//   send_frame(len, ppm, jit_ns, tpidl_ns)  first defers like an 802.3 station: no start earlier
//                   than 9.6 us after the end of the last carrier seen on td (frame + TP_IDL); then
//                   preamble, SFD, tx_buf[0 .. len-1] (FCS included),
//                   half-bit = 50 ns x (1 + ppm 1e-6), each edge moved by a random 0..jit_ns
//                   (not accumulated), then TP_IDL high for tpidl_ns, then idle.
//   send_nlp        one 100 ns link pulse.
// crc32_byte(c, b): IEEE 802.3 CRC-32, reflected (poly 0xEDB88320). Start 0xFFFFFFFF, FCS = ~crc.
// =============================================================================
module eth10_bfm (
    input  wire td_p,
    input  wire td_n,
    output reg  rd_p,
    output reg  rd_n
);
    // ------------------------------------------------------------------ CRC-32
    function [31:0] crc32_byte;
        input [31:0] c;
        input [7:0]  b;
        integer k;
        reg [31:0] r;
        begin
            r = c ^ {24'd0, b};
            for (k = 0; k < 8; k = k + 1)
                r = r[0] ? ((r >> 1) ^ 32'hEDB88320) : (r >> 1);
            crc32_byte = r;
        end
    endfunction

    // ------------------------------------------------------------------ receiver state
    reg  [7:0] rx_buf [0:2047];
    integer    rx_len = 0, rx_frames = 0, rx_errs = 0;
    integer    nlp_count = 0;
    real       nlp_t_last = -1.0, nlp_gap_min = 1.0e12, nlp_gap_max = 0.0;
    real       nlp_w_min = 1.0e12, nlp_w_max = 0.0;
    real       tpidl_min = 1.0e12, tpidl_max = 0.0;
    real       ifg_min = 1.0e12, t_frame_end = -1.0;
    real       t_carrier_end = -1.0e12;    // td back to idle after the last frame's TP_IDL
    real       edge_dev_max = 0.0;          // worst |edge time - nominal| in any frame, ns
    reg        rx_bits [0:16383];
    integer    nb;

    task rx_err;
        input [8*64-1:0] msg;
        begin
            $display("FAIL @%0t: eth10_bfm rx: %0s", $time, msg);
            rx_errs = rx_errs + 1;
        end
    endtask

    // one frame, td_n has just risen at time t0
    task rx_frame;
        input real t0;
        real    t_mid, t, d, t_end, tp;
        reg     got, bad;
        integer i, j, nbytes;
        reg [31:0] crc;
        reg [7:0]  by;
        begin
            if (t_frame_end >= 0.0 && (t0 - t_frame_end) < ifg_min) ifg_min = t0 - t_frame_end;
            t_mid = t0 - 50.0;
            nb  = 0;
            got = 1'b1;
            while (got) begin
                fork : w_edge
                    begin @(td_p or td_n); got = 1'b1; disable w_edge; end
                    begin #(t_mid + 110.0 - $realtime); got = 1'b0; disable w_edge; end
                join
                if (got) begin
                    t = $realtime;
                    #0.1;                                  // both pins settle
                    if (td_n !== ~td_p) rx_err("pair not differential inside a frame");
                    d = t - t_mid;
                    if (d > 95.0 && d < 105.0) begin
                        if (nb < 16384) rx_bits[nb] = td_p;
                        nb = nb + 1;
                        if ((d - 100.0 > edge_dev_max)) edge_dev_max = d - 100.0;
                        if ((100.0 - d > edge_dev_max)) edge_dev_max = 100.0 - d;
                        t_mid = t;
                    end else if (d > 45.0 && d < 55.0) begin
                        if ((d - 50.0 > edge_dev_max)) edge_dev_max = d - 50.0;
                        if ((50.0 - d > edge_dev_max)) edge_dev_max = 50.0 - d;
                    end else begin
                        $display("  eth10_bfm: edge %0.3f ns after the last mid-bit edge", d);
                        rx_err("edge off the 50 ns grid");
                    end
                end
            end
            // TP_IDL
            t_end = t_mid + 50.0;
            if (!(td_p === 1'b1 && td_n === 1'b0)) rx_err("no TP_IDL high after the last bit");
            @(td_p or td_n); #0.1;
            tp = $realtime - 0.1 - t_end;
            t_carrier_end = $realtime - 0.1;
            if (!(td_p === 1'b0 && td_n === 1'b0)) rx_err("line not idle after TP_IDL");
            if (tp < tpidl_min) tpidl_min = tp;
            if (tp > tpidl_max) tpidl_max = tp;
            if (tp < 250.0 || tp > 400.0) begin
                $display("  eth10_bfm: TP_IDL %0.1f ns", tp);
                rx_err("TP_IDL outside 250..400 ns");
            end
            t_frame_end = t_end;
            // preamble + SFD
            bad = 1'b0;
            if (nb < 64 + 64) bad = 1'b1;
            for (i = 0; i < 56 && !bad; i = i + 1) if (rx_bits[i] !== ~i[0]) bad = 1'b1;
            for (i = 56; i < 63 && !bad; i = i + 1) if (rx_bits[i] !== ~i[0]) bad = 1'b1;
            if (!bad && rx_bits[63] !== 1'b1) bad = 1'b1;
            if (bad) rx_err("preamble / SFD wrong or frame too short");
            if ((nb % 8) != 0) begin
                $display("  eth10_bfm: %0d bits", nb);
                rx_err("frame is not a whole number of bytes");
            end
            nbytes = (nb - 64) / 8;
            if (nbytes < 0) nbytes = 0;
            crc = 32'hFFFFFFFF;
            for (j = 0; j < nbytes; j = j + 1) begin
                for (i = 0; i < 8; i = i + 1) by[i] = rx_bits[64 + 8*j + i];
                if (j < 2048) rx_buf[j] = by;
                if (j < nbytes - 4) crc = crc32_byte(crc, by);
            end
            if (nbytes >= 5) begin
                crc = ~crc;
                if ({rx_buf[nbytes-1], rx_buf[nbytes-2], rx_buf[nbytes-3], rx_buf[nbytes-4]} !== crc)
                    rx_err("FCS (CRC-32) wrong");
            end
            rx_len    = nbytes;
            rx_frames = rx_frames + 1;
        end
    endtask

    initial begin : rx_main
        real t0, w;
        wait (td_p === 1'b0 && td_n === 1'b0);           // the DUT drives idle
        forever begin
            @(td_p or td_n);
            t0 = $realtime;
            #0.1;
            if (td_n === 1'b1 && td_p === 1'b0) begin
                rx_frame(t0);
            end else if (td_p === 1'b1 && td_n === 1'b0) begin
                @(td_p or td_n);
                w = $realtime - t0;
                #0.1;
                if (!(td_p === 1'b0 && td_n === 1'b0)) rx_err("link pulse does not return to idle");
                if (w < nlp_w_min) nlp_w_min = w;
                if (w > nlp_w_max) nlp_w_max = w;
                if (nlp_t_last >= 0.0) begin
                    if (t0 - nlp_t_last < nlp_gap_min) nlp_gap_min = t0 - nlp_t_last;
                    if (t0 - nlp_t_last > nlp_gap_max) nlp_gap_max = t0 - nlp_t_last;
                end
                nlp_t_last = t0;
                nlp_count  = nlp_count + 1;
            end else if (!(td_p === 1'b0 && td_n === 1'b0)) begin
                $display("  eth10_bfm: td_p=%b td_n=%b", td_p, td_n);
                rx_err("unexpected line state from idle");
            end
        end
    end

    // ------------------------------------------------------------------ transmitter
    reg  [7:0] tx_buf [0:2047];
    integer    tx_seed = 32'h00E7_4E10;
    real       tx_t;                         // nominal time of the next edge

    initial begin rd_p = 1'b0; rd_n = 1'b0; end

    // drive (p, n) at nominal time tx_t (+ jitter), then advance tx_t by hb
    task tx_half;
        input       p;
        input       n;
        input real  hb;
        input real  jit;
        real        tj;
        begin
            tj = tx_t;
            if (jit > 0.0) tj = tj + jit * (($random(tx_seed) & 16'hFFFF) / 65535.0);
            if (tj > $realtime) #(tj - $realtime);
            rd_p = p; rd_n = n;
            tx_t = tx_t + hb;
        end
    endtask

    task tx_byte;
        input [7:0] b;
        input real  hb;
        input real  jit;
        integer i;
        begin
            for (i = 0; i < 8; i = i + 1) begin
                tx_half(~b[i], b[i], hb, jit);       // first half: complement
                tx_half( b[i], ~b[i], hb, jit);      // second half: the bit
            end
        end
    endtask

    task send_frame;
        input integer len;
        input real    ppm;
        input real    jit;
        input real    tpidl;
        real    hb;
        integer i;
        begin
            hb   = 50.0 * (1.0 + ppm * 1.0e-6);
            if ($realtime < t_carrier_end + 9600.0) #(t_carrier_end + 9600.0 - $realtime);
            tx_t = $realtime + 1.0;
            for (i = 0; i < 7; i = i + 1) tx_byte(8'h55, hb, jit);
            tx_byte(8'hD5, hb, jit);
            for (i = 0; i < len; i = i + 1) tx_byte(tx_buf[i], hb, jit);
            // TP_IDL: high from the end of the last bit (a last 1 is already high)
            tx_half(1'b1, 1'b0, tpidl, 0.0);
            tx_half(1'b0, 1'b0, hb, 0.0);
        end
    endtask

    task send_nlp;
        begin
            rd_p = 1'b1; rd_n = 1'b0;
            #100.0;
            rd_p = 1'b0;
        end
    endtask
endmodule
