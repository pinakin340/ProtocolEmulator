`timescale 1ns/1ps
//==============================================================================
// spi_slave_bfm : behavioural SPI slave / protocol checker (testbench only)
//
// A real SPI slave seen from the bus: it only reacts while its own chip select is
// active, samples MOSI on its sample edge, shifts MISO on its shift edge and tri-states
// MISO whenever it is not selected, so several instances can share one MISO net.
//
// Mode (all inputs, may change between transfers, never during one)
//   cpol, cpha       standard SPI modes.  leading edge = SCLK leaving the CPOL idle level.
//                    CPHA = 0: sample on the leading edge, shift on the trailing edge, the
//                              first MISO bit is driven as soon as CS is active.
//                    CPHA = 1: shift on the leading edge, sample on the trailing edge.
//                              (until the first leading edge MISO shows the COMPLEMENT of
//                              the first bit, so a master that samples too early fails.)
//   lsb_first        bit order of both directions
//   nbits            word length 1 .. 16
//   cs_active_high   CS polarity
//   chk_en           enables the slave (and every protocol check).  Drop it while the host
//                    re-configures the master (SCLK / CS idle levels may legally move).
//
// Data
//   Response stream: resp_mem[resp_ptr] is shifted out; resp_ptr advances when a word has
//                    been completely sampled (so a word is never consumed by a short or
//                    aborted transfer).  Written through resp_we / resp_waddr / resp_wdata
//                    (rising edge of resp_we).
//   Receive log:     every completed MOSI word is appended to rx_mem (index = rx_cnt % 256),
//                    read back through log_raddr / log_word.
//   clr (rising edge) clears rx_cnt, resp_ptr, sess_cnt, edge counters and the timing stats.
//
// Protocol checks (each one counts in viol_cnt and prints "SPI_BFM[id] VIOLATION ...";
// viol_cnt is never cleared, the text deliberately avoids the word that the msim runner
// treats as a failure, the testbench must CHECK viol_cnt itself)
//   * SCLK toggles while NO slave on the bus is selected     (bus_any_cs = 0; reported only
//                    by the instance with BUS_MON = 1 so the message appears once)
//   * SCLK not at CPOL when CS asserts / when CS deasserts
//   * first SCLK edge less than T_CS_NS after CS asserted, CS deasserted less than T_CS_NS
//     after the last SCLK edge
//   * MOSI changes less than T_SETUP_NS before / T_HOLD_NS after the sample edge
//   * MOSI / SCLK / CS unknown (X or Z) while selected / at a sample edge
//   * CS deasserted in the middle of a word, unequal number of leading and trailing edges,
//     SCLK edge count not a multiple of nbits
//
// Measurements (since clr; ps): per_*  = leading-edge to leading-edge time inside one word,
//   act_*  = time SCLK spends away from its idle level in one bit (leading -> trailing),
//   gap_*  = leading-edge to leading-edge time ACROSS a word boundary inside one CS window
//            (= the SCLK period when frames follow each other without a gap).
//   lead_total / trail_total = number of SCLK edges seen while selected.
//==============================================================================
module spi_slave_bfm #(
    parameter ID         = 0,
    parameter BUS_MON    = 0,     // 1: this instance also reports SCLK activity with no CS active
    parameter T_MISO_NS  = 3,     // clock-to-output delay of MISO (integer ns)
    parameter T_SETUP_NS = 5,     // MOSI setup before the sample edge
    parameter T_HOLD_NS  = 5,     // MOSI hold after the sample edge
    parameter T_CS_NS    = 5      // CS to SCLK set-up / SCLK to CS hold
) (
    input  wire        sclk,
    input  wire        mosi,
    input  wire        cs,
    inout  wire        miso,
    // mode
    input  wire        cpol,
    input  wire        cpha,
    input  wire        lsb_first,
    input  wire        cs_active_high,
    input  wire [4:0]  nbits,
    input  wire        chk_en,
    input  wire        bus_any_cs,      // some slave on the shared bus is selected
    // control / data
    input  wire        clr,
    input  wire        resp_we,
    input  wire [7:0]  resp_waddr,
    input  wire [15:0] resp_wdata,
    input  wire [7:0]  log_raddr,
    output wire [15:0] log_word,
    output wire        miso_oe,
    // results
    output reg  [31:0] rx_cnt,
    output reg  [31:0] sess_cnt,
    output reg  [31:0] viol_cnt,
    output reg  [31:0] lead_total,
    output reg  [31:0] trail_total,
    output reg  [31:0] per_n,
    output reg  [31:0] per_min_ps,
    output reg  [31:0] per_max_ps,
    output reg  [31:0] act_min_ps,
    output reg  [31:0] act_max_ps,
    output reg  [31:0] gap_n,
    output reg  [31:0] gap_min_ps,
    output reg  [31:0] gap_max_ps
);

    reg [15:0] resp_mem [0:255];
    reg [15:0] rx_mem   [0:255];
    assign log_word = rx_mem[log_raddr];

    reg  [7:0]  resp_ptr;
    reg  [15:0] cur_w, rx_w;
    integer     n_sm;                // bits sampled in the current word
    integer     lead_s, trail_s;     // edges in the current session
    reg         miso_r, miso_en;
    reg         in_sess;
    reg         prev_lead_ok, have_lead;
    real        t_cs, t_last_edge, t_mosi_chg, t_samp, t_lead, t_prev_lead;
    integer     i0;

    wire cs_act = chk_en & (cs === cs_active_high);

    wire miso_int = miso_en ? miso_r : 1'bz;
    assign #(T_MISO_NS) miso = miso_int;
    assign miso_oe = miso_en;

    initial begin
        rx_cnt = 0; sess_cnt = 0; viol_cnt = 0; lead_total = 0; trail_total = 0;
        per_n = 0; per_min_ps = 32'hFFFFFFFF; per_max_ps = 0;
        act_min_ps = 32'hFFFFFFFF; act_max_ps = 0;
        gap_n = 0; gap_min_ps = 32'hFFFFFFFF; gap_max_ps = 0; have_lead = 1'b0;
        resp_ptr = 0; cur_w = 0; rx_w = 0; n_sm = 0; lead_s = 0; trail_s = 0;
        miso_r = 1'b1; miso_en = 1'b0; in_sess = 1'b0; prev_lead_ok = 1'b0;
        t_cs = -1000.0; t_last_edge = -1000.0; t_mosi_chg = -1000.0; t_samp = -1000.0;
        t_lead = -1000.0; t_prev_lead = -1000.0;
        for (i0 = 0; i0 < 256; i0 = i0 + 1) begin resp_mem[i0] = 16'h0000; rx_mem[i0] = 16'h0000; end
    end

    task viol;
        input [8*72-1:0] msg;
        begin
            viol_cnt = viol_cnt + 1;
            $display("SPI_BFM[%0d] VIOLATION @%0t: %0s", ID, $time, msg);
        end
    endtask

    // bit `idx` of the word being shifted out, in transmission order
    function bit_of;
        input integer idx;
        begin
            if (lsb_first) bit_of = cur_w[idx];
            else           bit_of = cur_w[nbits - 1 - idx];
        end
    endfunction

    always @(posedge resp_we) resp_mem[resp_waddr] = resp_wdata;

    always @(posedge clr) begin
        rx_cnt = 0; sess_cnt = 0; lead_total = 0; trail_total = 0;
        per_n = 0; per_min_ps = 32'hFFFFFFFF; per_max_ps = 0;
        act_min_ps = 32'hFFFFFFFF; act_max_ps = 0;
        gap_n = 0; gap_min_ps = 32'hFFFFFFFF; gap_max_ps = 0;
        resp_ptr = 0;
    end

    // ------------------------------------------------------------------ chip select
    always @(posedge cs_act) begin
        sess_cnt = sess_cnt + 1;
        in_sess = 1'b1; n_sm = 0; lead_s = 0; trail_s = 0; rx_w = 16'h0000;
        prev_lead_ok = 1'b0; have_lead = 1'b0;
        t_cs = $realtime; t_last_edge = $realtime;
        if (sclk !== cpol) viol("SCLK not at its CPOL idle level when CS asserted");
        cur_w   = resp_mem[resp_ptr];
        miso_en = 1'b1;
        if (!cpha) miso_r = bit_of(0);          // CPHA 0: first bit is there before the first edge
        else       miso_r = ~bit_of(0);         // CPHA 1: not valid before the first leading edge
    end

    always @(negedge cs_act) begin
        if (in_sess) begin
            in_sess = 1'b0;
            miso_en = 1'b0;
            if (sclk !== cpol) viol("SCLK not at its CPOL idle level when CS deasserted");
            if (n_sm != 0) viol("CS deasserted in the middle of a word");
            if (lead_s != trail_s) viol("unequal number of leading and trailing SCLK edges");
            if ((lead_s % nbits) != 0) viol("SCLK pulse count is not a multiple of the word length");
            if ((lead_s != 0) && (($realtime - t_last_edge) < T_CS_NS))
                viol("CS deasserted too soon after the last SCLK edge");
        end
    end

    // ------------------------------------------------------------------ SCLK
    task do_sample;
        reg b;
        begin
            b = mosi;
            if (b !== 1'b0 && b !== 1'b1) viol("MOSI is X/Z at the sample edge");
            if (($realtime - t_mosi_chg) < T_SETUP_NS) viol("MOSI changed too close before the sample edge (setup)");
            t_samp = $realtime;
            if (lsb_first) rx_w[n_sm] = b;
            else           rx_w[nbits - 1 - n_sm] = b;
            n_sm = n_sm + 1;
            if (n_sm == nbits) begin
                rx_mem[rx_cnt[7:0]] = rx_w;
                rx_cnt   = rx_cnt + 1;
                rx_w     = 16'h0000;
                n_sm     = 0;
                resp_ptr = resp_ptr + 1;
            end
        end
    endtask

    task do_shift;
        begin
            if (n_sm == 0) cur_w = resp_mem[resp_ptr];
            miso_r = bit_of(n_sm);
        end
    endtask

    task sclk_edge;
        reg leading, sample_edge;
        real d;
        reg [31:0] ps;
        begin
            leading     = (sclk !== cpol);
            sample_edge = cpha ? ~leading : leading;
            if (lead_s + trail_s == 0 && (($realtime - t_cs) < T_CS_NS))
                viol("first SCLK edge too soon after CS asserted");
            if (leading) begin
                lead_s = lead_s + 1; lead_total = lead_total + 1;
                if (have_lead) begin
                    d  = $realtime - t_prev_lead;
                    ps = $rtoi(d * 1000.0 + 0.5);
                    if (prev_lead_ok) begin
                        per_n = per_n + 1;
                        if (ps < per_min_ps) per_min_ps = ps;
                        if (ps > per_max_ps) per_max_ps = ps;
                    end else begin
                        gap_n = gap_n + 1;
                        if (ps < gap_min_ps) gap_min_ps = ps;
                        if (ps > gap_max_ps) gap_max_ps = ps;
                    end
                end
                have_lead    = 1'b1;
                t_prev_lead  = $realtime;
                t_lead       = $realtime;
                prev_lead_ok = ((lead_s % nbits) != 0);
            end else begin
                trail_s = trail_s + 1; trail_total = trail_total + 1;
                d  = $realtime - t_lead;
                ps = $rtoi(d * 1000.0 + 0.5);
                if (ps < act_min_ps) act_min_ps = ps;
                if (ps > act_max_ps) act_max_ps = ps;
            end
            t_last_edge = $realtime;
            if (sample_edge) do_sample; else do_shift;
        end
    endtask

    always @(sclk) begin
        if (chk_en) begin
            if (sclk === 1'b0 || sclk === 1'b1) begin
                if (cs_act)                      sclk_edge;
                else if (BUS_MON && !bus_any_cs) viol("SCLK toggles while no chip select is active");
            end else if (cs_act) viol("SCLK is X/Z while CS is active");
        end
    end

    // MOSI hold: a change right after a sample edge
    always @(mosi) begin
        t_mosi_chg = $realtime;
        if (chk_en && cs_act && (($realtime - t_samp) < T_HOLD_NS))
            viol("MOSI changed too close after the sample edge (hold)");
    end

    // CS must never be X/Z while the slave is enabled
    always @(cs) begin
        if (chk_en && (cs !== 1'b0) && (cs !== 1'b1)) viol("CS is X/Z");
    end

endmodule
