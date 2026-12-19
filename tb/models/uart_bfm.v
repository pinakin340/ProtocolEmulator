`timescale 1ns/1ps
//==============================================================================
// uart_bfm : behavioural UART bus-functional model (receiver + transmitter)
//
//  rxd   input   line driven by the DUT (the BFM decodes frames from it)
//  txd   output  line driven by the BFM towards the DUT (idles at 1)
//
// Time base: the BFM works in real time (ns), not in clock cycles. The bit time is
// set with set_bit_ns() (default BIT_NS); TICK_NS is the DUT's smallest time step
// (one BRG tick = R clocks) and is the tolerance of the edge-timing check.
//
// ---------------------------------------------------------------- receiver
// Decodes every frame on rxd. Frame format (set_rx_fmt): data bits 1..16, parity
// 0 none / 1 even / 2 odd, stop bits 1..2, lsb first (1) or msb first (0).
// Per decoded frame i (index rx_n at the time) the arrays hold
//   rq_data[i]   decoded word (right aligned)
//   rq_flags[i]  [0] start bit low at mid-bit      [1] parity ok
//                [2] all stop bits high            [3] timing ok: every line edge of
//                    the frame is on the bit grid (start edge + k * bit) within
//                    +-TICK_NS and no edge falls outside the frame
//                [4] break (data all zero, stop bit low); rq_brk_ns[i] = low time
//   rq_t0[i]     time of the start edge (ns)
//   rq_meas[i]   measured bit time = (last edge - start edge) / (nearest bit count)
//   rq_dev[i]    largest edge deviation from the bit grid (ns)
// rx_n is the number of frames decoded so far (rx_clear resets it).
//
// --------------------------------------------------------------- transmitter
// tx_enqueue(data, perr, bstop, gap_bits) queues one frame (non blocking);
// tx_break(dur_ns, gap_bits) queues a break; tx_glitch(dur_ns, gap_bits) queues a
// low pulse on the idle line. Frames are sent in order by a background process.
//   perr   1 = invert the parity bit
//   bstop  0 none, 1 first stop bit low, 2 last stop bit low, 3 all stop bits low
//   gap_bits idle (high) time after the item, in bit times (0 = back to back)
// Snapshotted into every queue entry when it is queued: tx_scale (bit time factor,
// e.g. 1.02 for +2 %) and tx_gl_ns (width of a glitch that inverts the middle of
// every DATA bit, 0 = none) and tx_gl_off_ns (position of that glitch relative to the
// middle of the bit, ns). Format (set_tx_fmt) and bit time are read when the
// entry is sent, so change them only while the queue is empty (tq_rd == tq_wr).
//
// The BFM never prints the words that the testbench uses as verdict markers; all
// pass/fail decisions are taken by the testbench through `CHECK.
//==============================================================================
module uart_bfm #(
    parameter real BIT_NS  = 480.0,
    parameter real TICK_NS = 30.0,
    parameter      QD      = 8192,      // received-frame records
    parameter      TQD     = 4096       // transmit queue entries
) (
    input  wire rxd,
    output reg  txd
);

    //--------------------------------------------------------------------------
    // configuration
    //--------------------------------------------------------------------------
    real    rx_bit_ns, tx_bit_ns, tick_ns;
    integer rx_nbits, rx_par, rx_nstop, rx_lsb;
    integer tx_nbits, tx_par, tx_nstop, tx_lsb;
    real    tx_scale;
    real    tx_gl_ns;
    real    tx_gl_off_ns;

    initial begin
        rx_bit_ns = BIT_NS; tx_bit_ns = BIT_NS; tick_ns = TICK_NS;
        rx_nbits = 8; rx_par = 0; rx_nstop = 1; rx_lsb = 1;
        tx_nbits = 8; tx_par = 0; tx_nstop = 1; tx_lsb = 1;
        tx_scale = 1.0; tx_gl_ns = 0.0; tx_gl_off_ns = 0.0;
    end

    task set_bit_ns;
        input real ns;
        begin rx_bit_ns = ns; tx_bit_ns = ns; end
    endtask

    task set_tick_ns;
        input real ns;
        begin tick_ns = ns; end
    endtask

    task set_rx_fmt;
        input integer nbits, par, nstop, lsb;
        begin rx_nbits = nbits; rx_par = par; rx_nstop = nstop; rx_lsb = lsb; end
    endtask

    task set_tx_fmt;
        input integer nbits, par, nstop, lsb;
        begin tx_nbits = nbits; tx_par = par; tx_nstop = nstop; tx_lsb = lsb; end
    endtask

    //--------------------------------------------------------------------------
    // receiver
    //--------------------------------------------------------------------------
    reg  [15:0] rq_data  [0:QD-1];
    reg  [7:0]  rq_flags [0:QD-1];
    real        rq_t0    [0:QD-1];
    real        rq_meas  [0:QD-1];
    real        rq_dev   [0:QD-1];
    real        rq_brk_ns[0:QD-1];
    integer     rx_n;
    real        last_break_ns;

    // ring buffer of every line edge (race free against the decoder)
    real        ev_t [0:255];
    integer     ev_n;
    initial ev_n = 0;
    always @(rxd) begin
        ev_t[ev_n % 256] = $realtime;
        ev_n = ev_n + 1;
    end

    task rx_clear;
        begin rx_n = 0; last_break_ns = 0.0; end
    endtask

    initial begin rx_n = 0; last_break_ns = 0.0; end

    real    t0, te, tr, bt, dev, maxdev, lastedge, meas, brkns;
    integer total, k, j, nn, nlast, ones, idx;
    reg [15:0] d;
    reg        sbit, pbit, startok, parok, stopok, timok, brk;

    task decode_frame;
        begin
            t0    = $realtime;
            bt    = rx_bit_ns;
            total = 1 + rx_nbits + ((rx_par != 0) ? 1 : 0) + rx_nstop;
            #(0.5 * bt);
            startok = (rxd === 1'b0);
            d = 16'h0000; ones = 0;
            for (k = 0; k < rx_nbits; k = k + 1) begin
                #(bt);
                sbit = rxd;
                if (rx_lsb != 0) d[k] = sbit; else d[rx_nbits - 1 - k] = sbit;
                if (sbit === 1'b1) ones = ones + 1;
            end
            parok = 1'b1;
            if (rx_par != 0) begin
                #(bt);
                pbit = rxd;
                if (pbit === 1'b1) ones = ones + 1;
                parok = (rx_par == 1) ? ((ones % 2) == 0) : ((ones % 2) == 1);
            end
            stopok = 1'b1;
            for (k = 0; k < rx_nstop; k = k + 1) begin
                #(bt);
                if (rxd !== 1'b1) stopok = 1'b0;
            end
            // finish just before the end of the last stop bit, so that a back-to-back
            // start edge is never missed
            #(0.4 * bt);

            // edge analysis over the recorded edges inside (t0, now]
            maxdev = 0.0; nlast = 0; lastedge = t0; timok = 1'b1;
            j = ev_n - 1;
            while (j >= 0 && j > ev_n - 200 && ev_t[j % 256] > t0 + 0.001) begin
                te = ev_t[j % 256];
                nn = $rtoi((te - t0) / bt + 0.5);
                dev = te - t0 - nn * bt;
                if (dev < 0.0) dev = -dev;
                if (dev > maxdev) maxdev = dev;
                if (nn > nlast) begin nlast = nn; lastedge = te; end
                if (nn < 1 || nn > total) timok = 1'b0;
                j = j - 1;
            end
            if (maxdev > tick_ns + 0.01) timok = 1'b0;
            meas = (nlast > 0) ? ((lastedge - t0) / nlast) : 0.0;

            brk = (d == 16'h0000) && (stopok == 1'b0) && startok;
            brkns = 0.0;
            if (brk) begin
                // break: wait for the line to return high, measure the low time
                if (rxd !== 1'b1) @(posedge rxd);
                tr = $realtime;
                brkns = tr - t0;
                last_break_ns = brkns;
            end

            idx = rx_n;
            if (idx < QD) begin
                rq_data[idx]   = d;
                rq_flags[idx]  = {3'b000, brk, timok, stopok, parok, startok};
                rq_t0[idx]     = t0;
                rq_meas[idx]   = meas;
                rq_dev[idx]    = maxdev;
                rq_brk_ns[idx] = brkns;
            end
            rx_n = rx_n + 1;
        end
    endtask

    initial begin
        wait (rxd === 1'b1);           // wait for the line to settle high first
        forever begin
            @(negedge rxd);
            decode_frame;
        end
    end

    //--------------------------------------------------------------------------
    // transmitter
    //--------------------------------------------------------------------------
    // kind: 0 frame, 1 break, 2 idle glitch
    reg  [15:0] tq_data  [0:TQD-1];
    reg  [1:0]  tq_kind  [0:TQD-1];
    reg         tq_perr  [0:TQD-1];
    integer     tq_bstop [0:TQD-1];
    integer     tq_gap   [0:TQD-1];
    real        tq_dur   [0:TQD-1];
    real        tq_scale [0:TQD-1];
    real        tq_gl    [0:TQD-1];
    real        tq_glo   [0:TQD-1];
    integer     tq_wr, tq_rd;
    integer     tx_frames_sent;

    initial begin
        txd = 1'b1; tq_wr = 0; tq_rd = 0; tx_frames_sent = 0;
    end

    task tx_put;
        input [1:0]   kind;
        input [15:0]  data;
        input         perr;
        input integer bstop;
        input integer gap;
        input real    dur;
        begin
            tq_data [tq_wr % TQD] = data;
            tq_kind [tq_wr % TQD] = kind;
            tq_perr [tq_wr % TQD] = perr;
            tq_bstop[tq_wr % TQD] = bstop;
            tq_gap  [tq_wr % TQD] = gap;
            tq_dur  [tq_wr % TQD] = dur;
            tq_scale[tq_wr % TQD] = tx_scale;
            tq_gl   [tq_wr % TQD] = tx_gl_ns;
            tq_glo  [tq_wr % TQD] = tx_gl_off_ns;
            tq_wr = tq_wr + 1;
        end
    endtask

    task tx_enqueue;
        input [15:0]  data;
        input         perr;
        input integer bstop;
        input integer gap_bits;
        begin tx_put(2'd0, data, perr, bstop, gap_bits, 0.0); end
    endtask

    task tx_break;
        input real    dur_ns;
        input integer gap_bits;
        begin tx_put(2'd1, 16'h0000, 1'b0, 0, gap_bits, dur_ns); end
    endtask

    task tx_glitch;
        input real    dur_ns;
        input integer gap_bits;
        begin tx_put(2'd2, 16'h0000, 1'b0, 0, gap_bits, dur_ns); end
    endtask

    // number of queued items not yet completely sent
    function integer tx_pending;
        input dummy;
        begin tx_pending = tq_wr - tq_rd; end
    endfunction

    // drive one bit; gl > 0: invert the bit for gl ns, centred at the middle of the bit + off
    task drive_bit;
        input       lvl;
        input real  dur;
        input real  gl;
        input real  off;
        begin
            txd = lvl;
            if (gl > 0.0) begin
                #(dur * 0.5 - gl * 0.5 + off);
                txd = ~lvl;
                #(gl);
                txd = lvl;
                #(dur * 0.5 - gl * 0.5 - off);
            end else begin
                #(dur);
            end
        end
    endtask

    integer   sk, sones, sidx;
    reg       sb, sp, slv;
    real      sbt;

    task send_frame;
        input [15:0]  data;
        input         perr;
        input integer bstop;
        input real    bt_in;
        input real    gl;
        input real    glo;
        begin
            sones = 0;
            drive_bit(1'b0, bt_in, 0.0, 0.0);                              // start
            for (sk = 0; sk < tx_nbits; sk = sk + 1) begin
                sb = (tx_lsb != 0) ? data[sk] : data[tx_nbits - 1 - sk];
                if (sb) sones = sones + 1;
                drive_bit(sb, bt_in, gl, glo);
            end
            if (tx_par != 0) begin
                sp = (tx_par == 1) ? ((sones % 2) == 1) : ((sones % 2) == 0);
                if (perr) sp = ~sp;
                drive_bit(sp, bt_in, 0.0, 0.0);
            end
            for (sk = 0; sk < tx_nstop; sk = sk + 1) begin
                slv = 1'b1;
                if (bstop == 3) slv = 1'b0;
                if (bstop == 1 && sk == 0) slv = 1'b0;
                if (bstop == 2 && sk == tx_nstop - 1) slv = 1'b0;
                drive_bit(slv, bt_in, 0.0, 0.0);
            end
            txd = 1'b1;
        end
    endtask

    initial begin
        forever begin
            wait (tq_rd != tq_wr);
            sidx = tq_rd % TQD;
            sbt  = tx_bit_ns * tq_scale[sidx];
            case (tq_kind[sidx])
                2'd0: begin
                    send_frame(tq_data[sidx], tq_perr[sidx], tq_bstop[sidx], sbt, tq_gl[sidx], tq_glo[sidx]);
                    tx_frames_sent = tx_frames_sent + 1;
                end
                2'd1: begin
                    txd = 1'b0; #(tq_dur[sidx]); txd = 1'b1;
                end
                default: begin
                    txd = 1'b0; #(tq_dur[sidx]); txd = 1'b1;
                end
            endcase
            if (tq_gap[sidx] > 0) #(tq_gap[sidx] * sbt);
            tq_rd = tq_rd + 1;
        end
    end

endmodule
