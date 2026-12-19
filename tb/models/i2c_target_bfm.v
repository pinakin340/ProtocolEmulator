`timescale 1ns/1ps
//==============================================================================
// i2c_target_bfm - behavioural I2C target (EEPROM-like) with protocol checker
//
// Purpose
//   Models a 7-bit-address I2C target with a 256-byte memory and a register pointer,
//   plus a bus monitor that checks the master's waveform.  Intended for
//   system testbenches of an I2C master (tb_pe_i2c) but contains no DUT knowledge.
//
// Bus connection
//   scl, sda are open-drain inouts: the BFM only ever pulls a line low or releases it.
//   The testbench provides the pull-ups (e.g. "pullup (net);").
//
// Target behaviour
//   * START / repeated START / STOP detection (SDA edge while SCL high).
//   * Address byte: ACK if addr[7:1] == dev_addr, else NACK and ignore the rest of the
//     transaction (until the next START / STOP).
//   * Write (R/W = 0): first byte after the address = register pointer, following bytes
//     are stored at mem[ptr], ptr auto-increments (wraps at 256).  Optionally NACK the
//     N-th byte after the address (nack_wr_byte, 1 = pointer byte): that byte is not stored.
//   * Read (R/W = 1): returns mem[ptr], ptr auto-increments; master ACK -> next byte,
//     master NACK -> target releases SDA and ignores the bus until STOP / START.  The
//     pointer persists between transactions (current-address read).
//   * Slave SDA changes happen 1 tick (tick_ns) after the SCL falling edge.
//   * Clock stretching: after the 9th SCL falling edge of every byte the target pulls SCL
//     low for stretch_addr_us (address byte) / stretch_byte_us (other bytes) microseconds.
//     When it stretches a read, the next data bit is presented late (2 ticks before it
//     releases SCL), so a master that ignores the stretch samples stale data.
//   * Rogue master (rogue_en): once per assertion of rogue_en, the BFM pulls SDA low from the
//     SCL falling edge before bit rogue_bit (1 = MSB) of byte rogue_byte (0 = address byte).
//     If the master keeps clocking (it did not lose), SDA is released after the next SCL
//     falling edge.  If SCL stays high for 12 ticks after that bit's rising edge (the master gave
//     up, arbitration lost) the rogue "wins the bus": it pulls SCL low, releases SDA, releases
//     SCL, and the target returns to idle without any protocol check failing.
//
// Protocol checks (counted in viol_count, printed as "I2C-BFM VIOLATION ..."; only while chk_en = 1)
//   * START / STOP only between bytes (SDA must not change while SCL is high otherwise)
//   * SDA data change at least 1 tick after SCL fall (hold) and at least 1 tick before SCL rise (setup)
//   * repeated START setup (SCL rise -> SDA fall), START hold (SDA fall -> SCL fall), STOP setup,
//     bus free time STOP -> START, each at least 1 tick
//   * SCL high time of every data clock >= min_hi_ticks ticks (nominal high time minus one tick: a
//     stretched high phase is counted from the actual SCL release, which costs at most one tick)
//   * timing_mode 0 / 1: the standard / fast mode limits tLOW tHIGH tSU:STA tHD:STA tSU:STO tBUF tSU:DAT
//   * X / Z on the bus
//
// Measurements (read hierarchically by the testbench): counters n_*, hi_min/hi_max (SCL high of
// data clocks), lo_min/lo_max (SCL low of data clocks), per_min/per_max/per_sum/per_n (SCL fall-to-fall
// of data clocks inside a byte), sda_off_min/max (master SDA change after SCL fall), su_min/hd_min.
// stat_clr clears the measurements (not the counters).
//
// Ports
//   dev_addr        7-bit target address (may be changed between transactions)
//   tick_ns         length of one bit-cell tick in ns (R * clk period) for the 1-tick checks
//   timing_mode     0 standard-mode limits, 1 fast-mode limits, 2 only the tick based checks
//   chk_en          1 = violations are counted
//   stretch_*_us    clock stretch after the 9th clock of the address / data bytes
//   nack_wr_byte    0 = never, N = NACK the N-th byte after the address byte of a write
//   rogue_en/byte/bit  see above
//   min_hi_ticks    minimum SCL high time of a data clock in ticks (CELL 16: 7, CELL 8: 3)
//   rd_window       1 = the target's own SDA bits (read data, ACK) are valid only in the middle of the
//                   SCL high phase (from 2 ticks after the SCL rise to 2 ticks before the nominal fall)
//                   and carry the wrong value outside it: proves that the master samples mid-SCL-high.
//                   Only meaningful for CELL >= 16 (sample 4 ticks after the rise).
//==============================================================================
module i2c_target_bfm #(
    parameter VERBOSE = 0
) (
    inout  wire        scl,
    inout  wire        sda,
    input  wire [6:0]  dev_addr,
    input  wire [31:0] tick_ns,
    input  wire [1:0]  timing_mode,
    input  wire        chk_en,
    input  wire [31:0] stretch_addr_us,
    input  wire [31:0] stretch_byte_us,
    input  wire [7:0]  nack_wr_byte,
    input  wire        rogue_en,
    input  wire [7:0]  rogue_byte,
    input  wire [3:0]  rogue_bit,
    input  wire [7:0]  min_hi_ticks,
    input  wire        rd_window
);

    localparam [2:0] S_IDLE = 3'd0, S_ADDR = 3'd1, S_WPTR = 3'd2, S_WDAT = 3'd3,
                     S_RDAT = 3'd4, S_IGN  = 3'd5;

    // ---------------- target state ----------------
    reg [7:0]  mem [0:255];
    reg [7:0]  ptr;
    reg [2:0]  state, next_state;
    reg [7:0]  shreg, rd_byte;
    reg        cur_rw, m_ack;
    integer    bc;            // SCL rising edges seen in the current byte
    integer    byte_idx;      // byte number since START (0 = address byte)
    reg        sda_pull, scl_pull, rogue_sda, rogue_scl;
    // every delayed drive carries the transaction epoch it was scheduled in; START / STOP start a
    // new epoch, so a drive that fires after the transaction it belonged to is ignored
    reg [15:0] gen, sda_ep, scl_ep;
    wire       sda_slv = sda_pull & (sda_ep == gen);
    wire       scl_slv = scl_pull & (scl_ep == gen);
    reg        quiet;         // no checks (after a rogue takeover) until the next START
    reg        start_pend, ack_pend;
    reg        have_stop;
    reg        rogue_used;
    integer    rise_seq;
    event      rogue_arm_ev;

    assign scl = (scl_slv | rogue_scl) ? 1'b0 : 1'bz;
    assign sda = (sda_slv | rogue_sda) ? 1'b0 : 1'bz;

    // ---------------- counters / measurements ----------------
    integer n_start, n_rstart, n_stop, n_addr_ack, n_addr_nack, n_wr_bytes, n_wr_nack,
            n_rd_bytes, n_rd_ack, n_rd_nack, n_stretch, n_rogue, n_rogue_takeover, viol_count;
    integer n_scl_rise;
    real    hi_min, hi_max, lo_min, lo_max, per_min, per_max, per_sum, sda_off_min, sda_off_max,
            su_min, hd_min;
    integer per_n;
    real    last_lo;
    reg [7:0] last_addr_byte;

    // ---------------- timing bookkeeping ----------------
    real t_scl_rise, t_scl_fall, t_sda_chg, t_start, t_stop, t_own_sda, t_mst_sda, pend_off;
    reg  pend_valid;
    reg  p_scl, p_sda, n_scl, n_sda;
    real tk, tLOW, tHIGH, tSUSTA, tHDSTA, tSUSTO, tBUF, tSUDAT;
    integer vd;

    initial begin
        state = S_IDLE; next_state = S_IDLE; ptr = 8'd0; shreg = 8'd0; rd_byte = 8'd0;
        cur_rw = 1'b0; m_ack = 1'b0; bc = 0; byte_idx = 0;
        sda_pull = 1'b0; scl_pull = 1'b0; rogue_sda = 1'b0; rogue_scl = 1'b0;
        gen = 16'd0; sda_ep = 16'd0; scl_ep = 16'd0;
        quiet = 1'b0; start_pend = 1'b0; ack_pend = 1'b0; have_stop = 1'b0; rogue_used = 1'b0; rise_seq = 0;
        n_start = 0; n_rstart = 0; n_stop = 0; n_addr_ack = 0; n_addr_nack = 0; n_wr_bytes = 0;
        n_wr_nack = 0; n_rd_bytes = 0; n_rd_ack = 0; n_rd_nack = 0; n_stretch = 0; n_rogue = 0;
        n_rogue_takeover = 0; viol_count = 0; n_scl_rise = 0;
        t_scl_rise = -1.0e9; t_scl_fall = -1.0e9; t_sda_chg = -1.0e9; t_start = -1.0e9;
        t_stop = -1.0e9; t_own_sda = -1.0e9; t_mst_sda = -1.0e9; pend_off = 0.0; pend_valid = 1'b0;
        p_scl = 1'b1; p_sda = 1'b1; n_scl = 1'b1; n_sda = 1'b1;
        last_addr_byte = 8'd0;
        stat_clr;
    end

    // memory initial content (the testbench may overwrite it)
    integer mi;
    initial for (mi = 0; mi < 256; mi = mi + 1) mem[mi] = 8'h00;

    task stat_clr;
        begin
            hi_min = 1.0e9; hi_max = 0.0; lo_min = 1.0e9; lo_max = 0.0;
            per_min = 1.0e9; per_max = 0.0; per_sum = 0.0; per_n = 0;
            sda_off_min = 1.0e9; sda_off_max = 0.0; su_min = 1.0e9; hd_min = 1.0e9;
        end
    endtask

    task viol;
        input [8*56-1:0] msg;
        begin
            if (chk_en && !quiet) begin
                viol_count = viol_count + 1;
                if (viol_count <= 200)
                    $display("I2C-BFM VIOLATION @%0t: %0s (state %0d, clock %0d, byte %0d)",
                             $time, msg, state, bc, byte_idx);
            end
        end
    endtask

    function active_byte;       // a byte is being exchanged (address / write / read)
        input [2:0] s;
        begin active_byte = (s == S_ADDR) || (s == S_WPTR) || (s == S_WDAT) || (s == S_RDAT); end
    endfunction

    task load_limits;
        begin
            tk = tick_ns;
            vd = tick_ns;
            case (timing_mode)
                2'd0: begin tLOW = 4700.0; tHIGH = 4000.0; tSUSTA = 4700.0; tHDSTA = 4000.0;
                            tSUSTO = 4000.0; tBUF = 4700.0; tSUDAT = 250.0; end
                2'd1: begin tLOW = 1300.0; tHIGH = 600.0;  tSUSTA = 600.0;  tHDSTA = 600.0;
                            tSUSTO = 600.0;  tBUF = 1300.0; tSUDAT = 100.0; end
                default: begin tLOW = 0.0; tHIGH = 0.0; tSUSTA = 0.0; tHDSTA = 0.0;
                               tSUSTO = 0.0; tBUF = 0.0; tSUDAT = 0.0; end
            endcase
        end
    endtask

    always @(negedge rogue_en) rogue_used = 1'b0;

    // record own SDA drive instants (to tell the slave's own SDA edges from the master's)
    always @(sda_slv or rogue_sda) t_own_sda = $realtime;

    //--------------------------------------------------------------------------
    // bus monitor: any edge on scl / sda (after a 1 ns glitch filter)
    //--------------------------------------------------------------------------
    always @(scl or sda) begin : mon
        #1;
        if ((scl === 1'b0 || scl === 1'b1) && (sda === 1'b0 || sda === 1'b1)) begin
            n_scl = scl; n_sda = sda;
            if (n_scl !== p_scl || n_sda !== p_sda) handle_edges;
        end else begin
            load_limits;
            viol("X or Z on the I2C bus");
        end
    end

    task handle_edges;
        real now;
        reg  e_scl, e_sda;
        begin
            load_limits;
            now   = $realtime;
            e_scl = (n_scl !== p_scl);
            e_sda = (n_sda !== p_sda);
            if (e_scl && e_sda && active_byte(state))
                viol("SCL and SDA changed at the same instant");
            if (e_sda) begin
                if (p_scl && n_scl) begin
                    // the target's own SDA edges while SCL is high (rd_window) are not START / STOP
                    if ((now - t_own_sda) >= 3.0) begin
                        if (!n_sda) ev_start(now); else ev_stop(now);
                    end
                end else
                    ev_sda_data(now);
                t_sda_chg = now;
            end
            if (e_scl) begin
                if (n_scl) ev_scl_rise(now); else ev_scl_fall(now);
            end
            p_scl = n_scl; p_sda = n_sda;
        end
    endtask

    // ---------------- START ----------------
    task ev_start;
        input real now;
        real d;
        begin
            // bc == 1 may be the SCL rise that prepares the repeated START, so only >= 2 is a violation
            if (active_byte(state) && bc >= 2) viol("START inside a byte (SDA changed while SCL high)");
            if (state == S_IDLE) begin
                d = now - t_stop;
                if (have_stop && (d < tk - 0.5 || d < tBUF)) viol("bus free time STOP -> START too short");
                n_start = n_start + 1;
            end else begin
                d = now - t_scl_rise;
                if (d < tk - 0.5 || d < tSUSTA) viol("repeated START setup (SCL rise -> SDA fall) too short");
                n_rstart = n_rstart + 1;
            end
            if (d < su_min && state != S_IDLE) su_min = d;
            t_start = now; start_pend = 1'b1;
            state = S_ADDR; bc = 0; byte_idx = 0; shreg = 8'd0; quiet = 1'b0;
            gen = gen + 16'd1; rogue_sda = 1'b0; rogue_scl = 1'b0; ack_pend = 1'b0;
            if (VERBOSE) $display("[i2c %0t] START", $time);
        end
    endtask

    // ---------------- STOP ----------------
    task ev_stop;
        input real now;
        real d;
        begin
            // bc == 1 may be the SCL rise that prepares the STOP, so only >= 2 is a violation
            if (active_byte(state) && bc >= 2) viol("STOP inside a byte (SDA changed while SCL high)");
            if (state == S_IDLE) viol("STOP while the bus is idle");
            d = now - t_scl_rise;
            if (d < tk - 0.5 || d < tSUSTO) viol("STOP setup (SCL rise -> SDA rise) too short");
            t_stop = now; have_stop = 1'b1; n_stop = n_stop + 1;
            state = S_IDLE; bc = 0; gen = gen + 16'd1; ack_pend = 1'b0;
            if (VERBOSE) $display("[i2c %0t] STOP", $time);
        end
    endtask

    // ---------------- SDA change while SCL low ----------------
    task ev_sda_data;
        input real now;
        real d;
        reg  own;
        begin
            own = ((now - t_own_sda) < 3.0);
            if (!own) t_mst_sda = now;
            if (!own && state != S_IDLE) begin
                d = now - t_scl_fall;
                if (d < hd_min) hd_min = d;
                if (d < tk - 0.5) viol("SDA changed less than 1 tick after SCL fall (hold)");
            end
        end
    endtask

    // ---------------- SCL rising edge ----------------
    task ev_scl_rise;
        input real now;
        real d;
        begin
            n_scl_rise = n_scl_rise + 1;
            if (state != S_IDLE && !quiet && state != S_IGN) begin
                d = now - t_scl_fall;
                if (bc >= 0 && state != S_IDLE) begin
                    if (d < lo_min) lo_min = d;
                    if (d > lo_max) lo_max = d;
                    last_lo = d;
                end
                if (d < tLOW) viol("SCL low time below the I2C minimum");
                if (t_sda_chg > t_scl_fall) begin
                    d = now - t_sda_chg;
                    if (d < su_min) su_min = d;
                    if (d < tk - 0.5) viol("SDA changed less than 1 tick before SCL rise (setup)");
                    if (d < tSUDAT) viol("SDA setup time below the I2C minimum");
                end
            end
            // master data change offset after the SCL fall, committed at the following SCL fall
            // (a rise that only prepares a STOP / repeated START is not a data clock)
            pend_valid = (state == S_ADDR || state == S_WPTR || state == S_WDAT) && bc < 8 &&
                         !start_pend && (t_mst_sda > t_scl_fall);
            pend_off   = t_mst_sda - t_scl_fall;
            if (active_byte(state)) begin
                bc = bc + 1;
                case (state)
                    S_ADDR, S_WPTR, S_WDAT: if (bc <= 8) shreg = {shreg[6:0], n_sda};
                    S_RDAT: if (bc == 9) begin
                                m_ack = (n_sda == 1'b0);
                                n_rd_bytes = n_rd_bytes + 1;
                            end
                    default: ;
                endcase
                if (rd_window) begin
                    if (state == S_RDAT && bc >= 1 && bc <= 8) begin
                        drv_sda(2 * vd, ~rd_byte[8 - bc]);                 // true bit mid-window
                        drv_sda((min_hi_ticks - 2) * vd, rd_byte[8 - bc]); // wrong bit before the fall
                    end else if (ack_pend && bc == 9) begin
                        drv_sda(2 * vd, 1'b1);                             // ACK mid-window only
                        drv_sda((min_hi_ticks - 2) * vd, 1'b0);
                        ack_pend = 1'b0;
                    end
                end
                rise_seq = rise_seq + 1;
                if (rogue_sda && byte_idx == rogue_byte && bc == rogue_bit) -> rogue_arm_ev;
            end
            t_scl_rise = now;
        end
    endtask

    // ---------------- SCL falling edge ----------------
    task ev_scl_fall;
        input real now;
        real d, hd;
        integer str_ns, dly;
        begin
            d = now - t_scl_rise;
            if (start_pend) begin
                hd = now - t_start;
                if (hd < tk - 0.5 || hd < tHDSTA) viol("START hold (SDA fall -> SCL fall) too short");
                start_pend = 1'b0;
            end
            if (active_byte(state) && !quiet && bc >= 1) begin
                if (d < hi_min) hi_min = d;
                if (d > hi_max) hi_max = d;
                if (pend_valid) begin
                    if (pend_off < sda_off_min) sda_off_min = pend_off;
                    if (pend_off > sda_off_max) sda_off_max = pend_off;
                end
                if (d < min_hi_ticks * tk - 0.5) viol("SCL high time below the minimum ticks (stretch?)");
                if (d < tHIGH) viol("SCL high time below the I2C minimum");
                if (bc >= 2) begin
                    hd = now - t_scl_fall;
                    if (hd < per_min) per_min = hd;
                    if (hd > per_max) per_max = hd;
                    per_sum = per_sum + hd; per_n = per_n + 1;
                end
            end
            t_scl_fall = now;

            // rogue release (the master kept clocking: no arbitration loss)
            if (rogue_sda && byte_idx == rogue_byte && bc == rogue_bit) rogue_sda <= #(vd) 1'b0;

            // ---- target state machine on the falling edge after clock number bc ----
            str_ns = 0;
            case (state)
                S_ADDR: begin
                    if (bc == 8) begin
                        last_addr_byte = shreg;
                        cur_rw = shreg[0];
                        if (shreg[7:1] == dev_addr) begin
                            n_addr_ack = n_addr_ack + 1;
                            if (rd_window) ack_pend = 1'b1; else drv_sda(vd, 1'b1);
                            next_state = cur_rw ? S_RDAT : S_WPTR;
                        end else begin
                            n_addr_nack = n_addr_nack + 1;
                            next_state = S_IGN;
                        end
                    end else if (bc == 9) begin
                        if (next_state == S_RDAT) rd_byte = mem[ptr];
                        if (next_state != S_IGN) str_ns = stretch_addr_us * 1000;
                        finish_byte(str_ns);
                    end
                end
                S_WPTR, S_WDAT: begin
                    if (bc == 8) begin
                        if (nack_wr_byte != 8'd0 && byte_idx == nack_wr_byte) begin
                            n_wr_nack = n_wr_nack + 1;
                            next_state = S_IGN;
                        end else begin
                            if (state == S_WPTR) ptr = shreg;
                            else begin
                                mem[ptr] = shreg; ptr = ptr + 8'd1; n_wr_bytes = n_wr_bytes + 1;
                            end
                            if (rd_window) ack_pend = 1'b1; else drv_sda(vd, 1'b1);
                            next_state = S_WDAT;
                        end
                    end else if (bc == 9) begin
                        if (next_state != S_IGN) str_ns = stretch_byte_us * 1000;
                        finish_byte(str_ns);
                    end
                end
                S_RDAT: begin
                    if (bc >= 1 && bc <= 7)      drv_sda(vd, rd_window ? rd_byte[7 - bc] : ~rd_byte[7 - bc]);
                    else if (bc == 8)            drv_sda(vd, 1'b0);
                    else if (bc == 9) begin
                        ptr = ptr + 8'd1;
                        if (m_ack) begin
                            n_rd_ack = n_rd_ack + 1;
                            rd_byte = mem[ptr];
                            next_state = S_RDAT;
                            str_ns = stretch_byte_us * 1000;
                        end else begin
                            n_rd_nack = n_rd_nack + 1;
                            next_state = S_IGN;
                        end
                        finish_byte(str_ns);
                    end
                end
                default: ;
            endcase

            // rogue master: start pulling SDA low before the target bit
            if (rogue_en && !rogue_used && active_byte(state) && byte_idx == rogue_byte &&
                bc == rogue_bit - 1) begin
                rogue_used = 1'b1;
                n_rogue = n_rogue + 1;
                rogue_sda <= #(vd) 1'b1;
            end
        end
    endtask

    // delayed slave drive of SDA / SCL (low when v = 1), valid only in the epoch it is scheduled in
    task drv_sda;
        input integer d;
        input v;
        begin
            sda_pull <= #(d) v;
            sda_ep   <= #(d) gen;
        end
    endtask
    task drv_scl;
        input integer d;
        input v;
        begin
            scl_pull <= #(d) v;
            scl_ep   <= #(d) gen;
        end
    endtask

    // end of a byte (after the 9th falling edge): release the ACK, present the first read
    // bit, optionally stretch the clock
    task finish_byte;
        input integer str_ns;
        integer dly;
        reg first_bit;
        begin
            dly = vd;
            if (next_state == S_RDAT) begin
                // first data bit (MSB), late if the clock is stretched
                if (str_ns > 4 * vd) dly = str_ns - 2 * vd;
                drv_sda(dly, rd_window ? rd_byte[7] : ~rd_byte[7]);
            end else
                drv_sda(vd, 1'b0);
            if (str_ns > 0) begin
                n_stretch = n_stretch + 1;
                drv_scl(3, 1'b1);
                drv_scl(3 + str_ns, 1'b0);
            end
            state = next_state;
            bc = 0;
            byte_idx = byte_idx + 1;
        end
    endtask

    // ---------------- rogue master: take over the bus when the master gave up ----------------
    always @(rogue_arm_ev) begin : rogue_timer
        integer seq0;
        seq0 = rise_seq;
        #(12 * tick_ns);
        if (rogue_sda && rise_seq == seq0 && n_scl) begin
            // SCL has been high since the target bit and nobody released it: the master lost
            n_rogue_takeover = n_rogue_takeover + 1;
            quiet = 1'b1; state = S_IGN;
            rogue_scl = 1'b1;                     // winning master takes the clock low ...
            #(2 * tick_ns) rogue_sda = 1'b0;      // ... releases SDA with SCL low ...
            #(2 * tick_ns) rogue_scl = 1'b0;      // ... and releases SCL (bus idle again)
            #(2 * tick_ns) state = S_IDLE;
            bc = 0;
        end
    end

endmodule
