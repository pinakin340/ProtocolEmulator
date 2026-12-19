`timescale 1ns/1ps
//==============================================================================
// tb_pe_i2c - system test of the protocol emulator as an I2C master (checklist I1-I8)
//
// DUT   : protocol_emulator_top, pad0 = SDA (DAT, open-drain), pad1 = SCL (CLK, open-drain),
//         external pull-ups, IN_SEL dat_in = pad0, clk_in = pad1, TIM per spec 5 (CELL 16:
//         dout 4, cka 8, cki 0, samp 12, stretch_en), LINE.arb_en = 1, FMT0 = 8 bit MSB first.
// Peer  : tb/models/i2c_target_bfm.v (EEPROM-like target, protocol checker, rogue master)
// Code  : firmware/i2c_master.pasm/.hex (assembled with peasm.py, loaded over Wishbone)
//
// Tests (every one checks BFM bus events, data, IRQ flags and the protocol checker)
//   I1  pull-ups: idle bus high, DUT never drives a line high (open drain), lines released after
//       every transaction, PAD_IN reads the idle levels
//   I2  START / STOP / repeated START: write, read, write-then-read, event counts in the BFM
//   I3  SDA changes mid SCL-low (offset after SCL fall), setup / hold >= 1 tick, standard / fast
//       mode limits (BFM checker, zero violations required); the master samples mid-SCL-high: with
//       CELL 16 the target presents its read bits / ACK only between 2 ticks after the SCL rise and
//       5 ticks after it (wrong value outside), the master must still read everything correctly
//   I4  ACK/NACK: wrong address and NACKed data byte -> ENG_IRQ0 + STOP, master ACK/NACK on reads
//   I5  address byte from the ADR register (every transaction), random 7-bit address
//   I6  clock stretching after address / data bytes (write, read): SCL high time after the release
//       >= nominal - 1 tick, data intact; negative control with stretch_en = 0 must trip the checker
//   I7  arbitration: rogue master pulls SDA low during a 1 (address byte, data byte) -> ARB_LOST irq,
//       lines released; rogue on a 0 bit -> no loss; recovery transaction
//   I8  "Comm Done" demo to a random address chosen from the seed
//   BFM  self-check: a testbench bit-banger drives a legal write on the bus (0 violations) and then
//       six illegal waveforms that the BFM checker must flag (it is not vacuous)
//   Rates: 3 BRG/CELL settings (R=63/CELL16 ~99 kHz, R=17/CELL16 ~368 kHz, R=33/CELL8 ~379 kHz)
//   Bulk : >= 200 random bytes written and read back through the bus
//
// Seed: default fixed, override with +seed=N (printed at start).
// Plusargs: +seed=N   +sel=M  (debug: bit mask of test groups, default all:
//           1 basic 100k, 2 NACK, 4 400k-ish rates, 8 stretching, 16 arbitration, 32 demo, 64 bulk,
//           128 BFM self-check)    +arb=0  (diagnostic: LINE.arb_en = 0, arbitration group then fails)
//==============================================================================
module tb_pe_i2c;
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

    // testbench bit-banger (BFM self-check only): 1 = pull the line low
    reg bb_sda = 1'b0, bb_scl = 1'b0;
    assign pad[0] = bb_sda ? 1'b0 : 1'bz;
    assign pad[1] = bb_scl ? 1'b0 : 1'bz;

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
    // I2C target BFM (SDA = pad0, SCL = pad1)
    //--------------------------------------------------------------------------
    reg  [6:0]  t_addr      = 7'h50;
    reg  [31:0] t_tick_ns   = 32'd630;
    reg  [1:0]  t_mode      = 2'd0;
    reg         t_chk       = 1'b0;
    reg  [31:0] t_str_a     = 32'd0;
    reg  [31:0] t_str_b     = 32'd0;
    reg  [7:0]  t_nack_wr   = 8'd0;
    reg         t_rogue     = 1'b0;
    reg  [7:0]  t_rogue_byte = 8'd0;
    reg  [3:0]  t_rogue_bit = 4'd1;
    reg  [7:0]  t_min_hi    = 8'd7;
    reg         t_win       = 1'b1;     // target presents SDA bits only mid-SCL-high (CELL 16 only)

    i2c_target_bfm #(.VERBOSE(0)) bfm (
        .scl(pad[1]), .sda(pad[0]),
        .dev_addr(t_addr), .tick_ns(t_tick_ns), .timing_mode(t_mode), .chk_en(t_chk),
        .stretch_addr_us(t_str_a), .stretch_byte_us(t_str_b), .nack_wr_byte(t_nack_wr),
        .rogue_en(t_rogue), .rogue_byte(t_rogue_byte), .rogue_bit(t_rogue_bit),
        .min_hi_ticks(t_min_hi), .rd_window(t_win)
    );

    //--------------------------------------------------------------------------
    // seed, watchdog
    //--------------------------------------------------------------------------
    integer seed = 32'h12C0FFEE;
    initial begin
        #400000000;                         // 400 ms of simulated time
        errors = errors + 1;
        $display("FAIL: watchdog expired");
        `TB_SUMMARY
        $finish;
    end

    //--------------------------------------------------------------------------
    // continuous monitors
    //--------------------------------------------------------------------------
    reg mon_en = 1'b0;
    // I1: open drain only: the DUT never drives SDA / SCL high
    always @(pad_oe or pad_out) begin
        if (mon_en) begin
            `CHECK(!(|(pad_oe[1:0] & pad_out[1:0])), "I1: DUT drives SDA/SCL high (not open drain)")
        end
    end
    // evidence probe: every arbitration-loss pulse of the tx framer with the engine / line context
    always @(posedge clk) begin
        if (dut.tx_arb_lost)
            $display("  PROBE @%0t ARB_LOST pulse: engine pc=%0d  DAT drive lvl=%b oe=%b  dat_in=%b  rogue_sda=%b  bfm sda_pull=%b  pad[1:0]=%b",
                     $time, dut.eng_pc, dut.line_lvl[0], dut.line_oe[0], dut.dat_in, bfm.rogue_sda, bfm.sda_pull, pad[1:0]);
    end
    // I7: after an arbitration loss the DUT must not drive the bus until the host starts again
    reg arb_watch = 1'b0;
    always @(posedge clk) begin
        if (dut.tx_arb_lost) arb_watch <= 1'b1;
        if (arb_watch) begin
            `CHECK(pad_oe[1:0] === 2'b00, "I7: DUT drives SDA/SCL after arbitration loss")
        end
    end

    //--------------------------------------------------------------------------
    // random helper
    //--------------------------------------------------------------------------
    function integer rnd;
        input integer n;
        begin rnd = {$random(seed)} % n; end
    endfunction

    //--------------------------------------------------------------------------
    // scoreboard state
    //--------------------------------------------------------------------------
    localparam [6:0] PC_WR = 7'd0, PC_RD = 7'd1, PC_WRRD = 7'd2;

    reg [7:0] txb  [0:255];     // payload to write
    reg [7:0] rxb  [0:255];     // bytes popped from the RX FIFO
    reg [7:0] gold [0:255];     // golden image of the target memory
    integer   gptr;             // golden current-address pointer
    integer   cur_R = 63, cur_CELL = 16;
    integer   arb_cfg = 1;       // +arb=0 (diagnostic only): LINE.arb_en = 0
    integer   eng_cycles;
    reg [15:0] irq_st, sup_st;
    integer   viol_base = 0;
    integer   sn0, sn1, sn2, sn3, sn4, sn5, sn6, sn7, sn8, sn9;
    integer   total_bytes_w = 0, total_bytes_r = 0;

    //--------------------------------------------------------------------------
    // basic helpers
    //--------------------------------------------------------------------------
    task push_tx;
        input [7:0] b;
        begin wb_write(PE_BUF_TXDATA, {8'h00, b}); end
    endtask

    // flush both FIFOs (re-applies BUF_SPLIT), engine must be halted
    task prep;
        begin
            wb_write(PE_SUP_CTRL, 16'h0019);      // GEN | FLUSH_TX | FLUSH_RX
            arb_watch = 1'b0;
        end
    endtask

    // cycles budget for a transaction of nb bytes on the wire (generous)
    function integer budget;
        input integer nb;
        begin
            budget = (nb + 3) * 10 * cur_CELL * cur_R + 60 * cur_CELL * cur_R
                     + (nb + 1) * t_str_b * 100 + t_str_a * 100 + 20000;
            budget = budget * 2;
        end
    endfunction

    // start the engine at pc, wait for HALT through the irq pin, read IRQ_STATUS / SUP_STATUS
    task run_eng;
        input [6:0]  pc;
        input integer bud;
        integer n;
        begin
            wb_write(PE_IRQ_STATUS, 16'hFFFF);
            wb_write(PE_IRQ_ENABLE, 16'h0001);
            pe_start(pc);
            n = 0;
            while (!irq && n < bud) begin @(posedge clk); n = n + 1; end
            if (!irq) begin
                $display("  engine did not halt within %0d cycles (pc %0d)", bud, pc);
                `CHECK(1'b0, "engine halts within the cycle budget")
                wb_write(PE_SUP_CTRL, 16'h0001);       // halt it
                pe_wait_cycles(10);
            end
            eng_cycles = n;
            pe_wait_cycles(2);
            wb_read(PE_IRQ_STATUS, irq_st);
            wb_read(PE_SUP_STATUS, sup_st);
            `CHECK(sup_st[1] === 1'b1, "engine halted after the program")
            `CHECK(sup_st[5] === 1'b0, "no engine fault")
            wb_write(PE_IRQ_ENABLE, 16'h0000);
        end
    endtask

    // IRQ_STATUS expectations after a transaction
    task chk_irq;
        input exp_done;
        input exp_nack;
        input exp_lost;
        reg [15:0] bad;
        begin
            if (irq_st[0] !== 1'b1 || irq_st[1] !== exp_nack || irq_st[2] !== exp_done ||
                irq_st[3] !== exp_lost || irq_st[12] !== exp_lost)
                $display("  IRQ_STATUS = 0x%04h (expected halt=1 nack=%b done=%b lost=%b)",
                         irq_st, exp_nack, exp_done, exp_lost);
            `CHECK(irq_st[0] === 1'b1, "ENG_HALT set")
            `CHECK(irq_st[1] === exp_nack, "ENG_IRQ0 (NACK) flag")
            `CHECK(irq_st[2] === exp_done, "ENG_IRQ1 (done) flag")
            `CHECK(irq_st[3] === exp_lost, "ENG_IRQ2 (arbitration lost handled) flag")
            `CHECK(irq_st[12] === exp_lost, "ARB_LOST interrupt flag")
            // nothing else may be pending: RX_OVERRUN 7, PARITY 8, FRAME 9, STUFF 10, CRC 11,
            // TIMEOUT 13, FAULT 14, TX_OVERFLOW 15, ENG_IRQ3 4
            bad = irq_st & 16'hEF90;
            if (bad != 16'h0000) $display("  unexpected IRQ_STATUS bits 0x%04h", bad);
            `CHECK(bad == 16'h0000, "no unexpected interrupt sources")
        end
    endtask

    // snapshot / compare of the BFM event counters
    task snap;
        begin
            sn0 = bfm.n_start;   sn1 = bfm.n_rstart;     sn2 = bfm.n_stop;
            sn3 = bfm.n_addr_ack; sn4 = bfm.n_addr_nack; sn5 = bfm.n_wr_bytes;
            sn6 = bfm.n_rd_bytes; sn7 = bfm.n_rd_ack;    sn8 = bfm.n_rd_nack;
            sn9 = bfm.n_wr_nack;
        end
    endtask

    // es START, er repeated START, ep STOP, eak addr ACK, enk addr NACK, ew written bytes,
    // ewn NACKed written bytes, erd bytes read, erak master ACKs, ernk master NACKs
    task chk_cnt;
        input integer es, er, ep, eak, enk, ew, ewn, erd, erak, ernk;
        input [8*24-1:0] lbl;
        reg ok;
        begin
            ok = ((bfm.n_start - sn0) == es) && ((bfm.n_rstart - sn1) == er) &&
                 ((bfm.n_stop - sn2) == ep) && ((bfm.n_addr_ack - sn3) == eak) &&
                 ((bfm.n_addr_nack - sn4) == enk) && ((bfm.n_wr_bytes - sn5) == ew) &&
                 ((bfm.n_wr_nack - sn9) == ewn) && ((bfm.n_rd_bytes - sn6) == erd) &&
                 ((bfm.n_rd_ack - sn7) == erak) && ((bfm.n_rd_nack - sn8) == ernk);
            if (!ok) begin
                $display("  [%0s] BFM events  got: start %0d rstart %0d stop %0d aack %0d anack %0d wr %0d wrnack %0d rd %0d rdack %0d rdnack %0d",
                         lbl, bfm.n_start - sn0, bfm.n_rstart - sn1, bfm.n_stop - sn2,
                         bfm.n_addr_ack - sn3, bfm.n_addr_nack - sn4, bfm.n_wr_bytes - sn5,
                         bfm.n_wr_nack - sn9, bfm.n_rd_bytes - sn6, bfm.n_rd_ack - sn7,
                         bfm.n_rd_nack - sn8);
                $display("  [%0s] BFM events  exp: start %0d rstart %0d stop %0d aack %0d anack %0d wr %0d wrnack %0d rd %0d rdack %0d rdnack %0d",
                         lbl, es, er, ep, eak, enk, ew, ewn, erd, erak, ernk);
            end
            `CHECK(ok, "BFM bus event counts")
        end
    endtask

    // protocol checker verdict (violations since viol_base)
    task chk_viol;
        input [8*32-1:0] lbl;
        begin
            if (bfm.viol_count != viol_base)
                $display("  [%0s] BFM protocol checker: %0d violation(s)", lbl, bfm.viol_count - viol_base);
            `CHECK(bfm.viol_count == viol_base, "I2C protocol checker: no violations")
        end
    endtask

    // lines released and idle high after the program
    task chk_bus_idle;
        input [8*32-1:0] lbl;
        begin
            if (pad_oe[1:0] !== 2'b00 || pad[1:0] !== 2'b11)
                $display("  [%0s] bus: oe=%b pad=%b", lbl, pad_oe[1:0], pad[1:0]);
            `CHECK(pad_oe[1:0] === 2'b00, "I1: SDA/SCL released after the transaction")
            `CHECK(pad[1:0] === 2'b11, "I1: SDA/SCL high (pulled up) after the transaction")
        end
    endtask

    // pop n bytes from the RX FIFO into rxb[]
    task pop_rx;
        input integer n;
        integer i;
        reg [15:0] st, v;
        begin
            wb_read(PE_BUF_STATUS, st);
            if (st[9:5] != n) $display("  RX FIFO count %0d, expected %0d", st[9:5], n);
            `CHECK(st[9:5] == n, "RX FIFO holds exactly the bytes read")
            for (i = 0; i < n; i = i + 1) begin
                wb_read(PE_BUF_RXDATA, v);
                rxb[i] = v[7:0];
                `CHECK(v[15:8] == 8'h00, "RX word upper byte zero")
            end
        end
    endtask

    //--------------------------------------------------------------------------
    // chip configuration
    //--------------------------------------------------------------------------
    task cfg_chip;
        begin
            wb_write(PE_FMT0, 16'h0007);            // 8 bits, MSB first, no start/parity/stop, sync
            wb_write(PE_FMT1, 16'h0007);
            wb_write(PE_LINE, arb_cfg ? 16'h0040 : 16'h0000);   // arb_en (spec I2C setting) unless +arb=0
            wb_write(PE_PAD0 + 0, 16'h0011);        // pad0: DAT, open drain
            wb_write(PE_PAD0 + 1, 16'h0013);        // pad1: CLK, open drain
            wb_write(PE_IN_SEL, 16'h01F0);          // dat_in = pad0, aux_in none, clk_in = pad1
            $readmemh("i2c_master.hex", prog_mem_img);
            pe_load_program(128);
        end
    endtask

    // BRG R (odd) and cell length; I2C positions scale with CELL (CELL 16: 4 / 8 / 12)
    task cfg_rate;
        input integer R;
        input integer CELL;
        input         stretch_en;
        input [1:0]   mode;
        reg [4:0] f_cell_m1, f_dout, f_samp, f_cka;
        reg [15:0] tim0, tim1;
        reg [14:0] brgr;
        begin
            cur_R = R; cur_CELL = CELL;
            f_cell_m1 = CELL - 1; f_dout = CELL / 4; f_samp = (CELL * 3) / 4; f_cka = CELL / 2;
            tim0 = {1'b0, f_samp, f_dout, f_cell_m1};
            tim1 = {3'b000, stretch_en, 1'b1, 1'b0, 5'd0, f_cka};
            brgr = (R - 1) / 2;
            wb_write(PE_BRG_CTRL, 16'h0000);        // EN = 0: BRGr changes take effect on enable
            wb_write(PE_BRG_BAUD, {1'b0, brgr});
            wb_write(PE_TIM0, tim0);
            wb_write(PE_TIM1, tim1);
            wb_write(PE_BRG_CTRL, 16'h0001);        // EN
            wb_check(PE_TIM0, tim0, "TIM0 read-back");
            wb_check(PE_TIM1, tim1, "TIM1 read-back");
            t_tick_ns = R * 10;
            t_mode    = mode;
            t_min_hi  = (CELL - f_cka) - 1;
            t_win     = (CELL == 16);
            pe_wait_cycles(10);
            $display("I2C: BRG R=%0d CELL=%0d -> bit rate %0d Hz (tick %0d ns, SCL low %0d, high %0d ticks)",
                     R, CELL, 100000000 / (R * CELL), R * 10, f_cka, CELL - f_cka);
        end
    endtask

    //--------------------------------------------------------------------------
    // transactions
    //--------------------------------------------------------------------------
    // write n data bytes txb[0..n-1] at register pointer 'ptr' of the target a7
    // (exp_ack = the target is expected to answer; the golden image is updated then)
    task t_write;
        input [6:0] a7;
        input [7:0] ptr;
        input integer n;
        input exp_ack;
        integer i;
        begin
            prep;
            wb_write(PE_ADR, {8'h00, a7, 1'b0});
            push_tx(ptr);
            for (i = 0; i < n; i = i + 1) push_tx(txb[i]);
            wb_write(PE_SUP_Y, n);                 // ptr + n data bytes -> Y = bytes - 1 = n
            snap;
            run_eng(PC_WR, budget(n + 2));
            total_bytes_w = total_bytes_w + n;
            if (exp_ack) begin
                chk_irq(1'b1, 1'b0, 1'b0);
                chk_cnt(1, 0, 1, 1, 0, n, 0, 0, 0, 0, "write");
                for (i = 0; i < n; i = i + 1) gold[(ptr + i) & 255] = txb[i];
                gptr = (ptr + n) & 255;
                for (i = 0; i < n; i = i + 1)
                    `CHECK(bfm.mem[(ptr + i) & 255] === txb[i], "target memory holds the written byte")
                `CHECK(bfm.ptr === gptr[7:0], "target register pointer after the write")
            end
            chk_bus_idle("write");
        end
    endtask

    // write the register pointer, repeated START, read n bytes; compare against the golden image
    task t_wrrd;
        input [6:0] a7;
        input [7:0] ptr;
        input integer n;
        integer i;
        begin
            prep;
            wb_write(PE_ADR, {8'h00, a7, 1'b0});
            push_tx(ptr);
            push_tx({a7, 1'b1});                   // read address byte for the repeated START
            wb_write(PE_SUP_Y, n - 1);
            snap;
            run_eng(PC_WRRD, budget(n + 3));
            total_bytes_r = total_bytes_r + n;
            chk_irq(1'b1, 1'b0, 1'b0);
            chk_cnt(1, 1, 1, 2, 0, 0, 0, n, n - 1, 1, "write+read");
            pop_rx(n);
            for (i = 0; i < n; i = i + 1) begin
                if (rxb[i] !== gold[(ptr + i) & 255])
                    $display("  read[%0d] = 0x%02h expected 0x%02h", i, rxb[i], gold[(ptr + i) & 255]);
                `CHECK(rxb[i] === gold[(ptr + i) & 255], "byte read back equals the golden image")
            end
            gptr = (ptr + n) & 255;
            `CHECK(bfm.ptr === gptr[7:0], "target register pointer after the read")
            chk_bus_idle("write+read");
        end
    endtask

    // plain read of n bytes from the current pointer
    task t_read;
        input [6:0] a7;
        input integer n;
        integer i, p0;
        begin
            prep;
            wb_write(PE_ADR, {8'h00, a7, 1'b1});
            wb_write(PE_SUP_Y, n - 1);
            p0 = gptr;
            snap;
            run_eng(PC_RD, budget(n + 2));
            total_bytes_r = total_bytes_r + n;
            chk_irq(1'b1, 1'b0, 1'b0);
            chk_cnt(1, 0, 1, 1, 0, 0, 0, n, n - 1, 1, "read");
            pop_rx(n);
            for (i = 0; i < n; i = i + 1) begin
                if (rxb[i] !== gold[(p0 + i) & 255])
                    $display("  read[%0d] = 0x%02h expected 0x%02h", i, rxb[i], gold[(p0 + i) & 255]);
                `CHECK(rxb[i] === gold[(p0 + i) & 255], "current-address read equals the golden image")
            end
            gptr = (p0 + n) & 255;
            chk_bus_idle("read");
        end
    endtask

    task fill_payload;
        input integer n;
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) txb[i] = rnd(256);
        end
    endtask

    //--------------------------------------------------------------------------
    // BFM self-check: bit-banged master, legal and illegal waveforms (tick = 500 ns)
    //--------------------------------------------------------------------------
    localparam integer BB_TK = 500;
    task bb_start;            // idle on entry, SCL low on exit
        begin
            #(3 * BB_TK); bb_sda = 1'b1;            // START
            #(3 * BB_TK); bb_scl = 1'b1;
        end
    endtask
    task bb_bit;              // SCL low on entry and exit; data change 3 ticks after the fall
        input b;
        begin
            #(3 * BB_TK); bb_sda = ~b;
            #(3 * BB_TK); bb_scl = 1'b0;            // rise
            #(8 * BB_TK); bb_scl = 1'b1;            // fall after 8 ticks high
        end
    endtask
    task bb_byte;
        input [7:0] v;
        integer k;
        begin
            for (k = 7; k >= 0; k = k - 1) bb_bit(v[k]);
        end
    endtask
    task bb_ackbit;           // release SDA, one clock, returns the level seen mid-high
        output lvl;
        begin
            #(3 * BB_TK); bb_sda = 1'b0;
            #(3 * BB_TK); bb_scl = 1'b0;
            #(4 * BB_TK); lvl = pad[0];
            #(4 * BB_TK); bb_scl = 1'b1;
        end
    endtask
    task bb_stop;             // SCL low on entry, bus idle on exit
        begin
            #(3 * BB_TK); bb_sda = 1'b1;
            #(3 * BB_TK); bb_scl = 1'b0;
            #(3 * BB_TK); bb_sda = 1'b0;
            #(3 * BB_TK);
        end
    endtask
    task bb_idle;             // force the bus idle with a STOP, whatever happened before (may add violations)
        begin
            #(2 * BB_TK); bb_sda = 1'b1;            // SDA low (SCL still low)
            #(3 * BB_TK); bb_scl = 1'b0;            // SCL high
            #(3 * BB_TK); bb_sda = 1'b0;            // SDA released: STOP
            #(10 * BB_TK);
        end
    endtask

    task test_bfm_selfcheck;
        reg ack;
        integer v0, nv;
        reg [7:0] wv;
        begin
            $display("---- BFM self-check: bit-banged legal write, then illegal waveforms ----");
            t_tick_ns = BB_TK; t_mode = 2'd2; t_min_hi = 8'd7; t_win = 1'b0;
            wv = rnd(256);
            // legal: START, address (W), ACK, pointer, ACK, data, ACK, STOP
            v0 = bfm.viol_count;
            snap;
            bb_start; bb_byte({t_addr, 1'b0}); bb_ackbit(ack);
            `CHECK(ack === 1'b0, "self-check: BFM ACKs its address")
            bb_byte(8'h5C); bb_ackbit(ack);
            `CHECK(ack === 1'b0, "self-check: BFM ACKs the pointer")
            bb_byte(wv); bb_ackbit(ack);
            `CHECK(ack === 1'b0, "self-check: BFM ACKs the data byte")
            bb_stop;
            `CHECK(bfm.mem[8'h5C] === wv, "self-check: byte stored by the BFM")
            gold[8'h5C] = wv; gptr = 8'h5D;
            `CHECK(bfm.viol_count == v0, "self-check: a legal waveform raises no violation")
            // illegal 1: SDA changes while SCL is high in the middle of a byte
            v0 = bfm.viol_count;
            bb_start; bb_bit(1'b1); bb_bit(1'b0); bb_bit(1'b1);
            #(3 * BB_TK); bb_sda = 1'b1; #(3 * BB_TK); bb_scl = 1'b0;      // 4th bit: SDA low, SCL rises
            #(2 * BB_TK); bb_sda = 1'b0; #(2 * BB_TK); bb_sda = 1'b1;      // SDA up then down again while SCL high
            #(2 * BB_TK); bb_scl = 1'b1; #(2 * BB_TK);
            `CHECK(bfm.viol_count > v0, "self-check: SDA change while SCL high mid-byte is flagged")
            bb_idle;
            // illegal 2: SDA hold < 1 tick after the SCL fall
            v0 = bfm.viol_count;
            bb_start; #(3 * BB_TK); bb_sda = 1'b0; #(3 * BB_TK); bb_scl = 1'b0; #(8 * BB_TK); bb_scl = 1'b1;
            #(BB_TK / 5); bb_sda = 1'b1;
            #(3 * BB_TK); bb_scl = 1'b0; #(8 * BB_TK); bb_scl = 1'b1; #(2 * BB_TK);
            `CHECK(bfm.viol_count > v0, "self-check: SDA hold < 1 tick after SCL fall is flagged")
            bb_idle;
            // illegal 3: SDA setup < 1 tick before the SCL rise
            v0 = bfm.viol_count;
            bb_start; #(6 * BB_TK - BB_TK / 5); bb_sda = 1'b0; #(BB_TK / 5); bb_scl = 1'b0;
            #(8 * BB_TK); bb_scl = 1'b1; #(2 * BB_TK);
            `CHECK(bfm.viol_count > v0, "self-check: SDA setup < 1 tick before SCL rise is flagged")
            bb_idle;
            // illegal 4: SCL high time of 2 ticks
            v0 = bfm.viol_count;
            bb_start; #(3 * BB_TK); bb_sda = 1'b0; #(3 * BB_TK); bb_scl = 1'b0;
            #(2 * BB_TK); bb_scl = 1'b1; #(2 * BB_TK);
            `CHECK(bfm.viol_count > v0, "self-check: SCL high time below the minimum is flagged")
            bb_idle;
            // illegal 5: STOP in the middle of a byte
            v0 = bfm.viol_count;
            bb_start; bb_bit(1'b1); bb_bit(1'b1); bb_bit(1'b0); bb_bit(1'b1);
            bb_stop;
            `CHECK(bfm.viol_count > v0, "self-check: STOP in the middle of a byte is flagged")
            // illegal 6: START less than 1 tick after a STOP
            v0 = bfm.viol_count;
            bb_start; bb_byte(8'hFE); bb_ackbit(ack);
            #(3 * BB_TK); bb_sda = 1'b1; #(3 * BB_TK); bb_scl = 1'b0;
            #(3 * BB_TK); bb_sda = 1'b0;            // STOP
            #(BB_TK / 5); bb_sda = 1'b1;            // START 0.2 tick later
            #(2 * BB_TK);
            `CHECK(bfm.viol_count > v0, "self-check: START less than 1 tick after a STOP is flagged")
            bb_idle;
            nv = bfm.viol_count;
            viol_base = bfm.viol_count;             // the injected violations are expected
            bb_idle;
            $display("I2C: BFM self-check done, total violations now %0d (all injected)", bfm.viol_count);
        end
    endtask

    // SCL rate measured by the BFM against R * CELL
    task chk_rate;
        input integer lo_khz;
        input integer hi_khz;
        real nominal, fk;
        begin
            nominal = cur_R * cur_CELL * 10.0;
            fk = 1.0e6 / bfm.per_min;
            $display("I2C: measured SCL period %0.1f ns (nominal %0.1f ns) = %0.1f kHz, high %0.1f..%0.1f ns, low %0.1f..%0.1f ns",
                     bfm.per_min, nominal, fk, bfm.hi_min, bfm.hi_max, bfm.lo_min, bfm.lo_max);
            `CHECK(bfm.per_n > 20, "rate: enough SCL periods measured")
            `CHECK(bfm.per_min > nominal - 2.0 && bfm.per_min < nominal + 2.0, "rate: SCL period = R*CELL clocks")
            `CHECK(fk > lo_khz && fk < hi_khz, "rate: SCL frequency in the expected range")
            // I3: master SDA changes a quarter cell after the SCL fall (dout_t), before the SCL rise
            `CHECK(bfm.sda_off_min >= 3.0 * cur_R * 10.0 * cur_CELL / 16.0 - 1.0, "I3: SDA changes mid SCL low (not too early)")
            `CHECK(bfm.sda_off_max <= 6.0 * cur_R * 10.0 * cur_CELL / 16.0 + 1.0, "I3: SDA changes mid SCL low (not too late)")
            `CHECK(bfm.su_min >= cur_R * 10.0 - 0.5, "I3: SDA setup before SCL rise >= 1 tick")
            `CHECK(bfm.hd_min >= cur_R * 10.0 - 0.5, "I3: SDA hold after SCL fall >= 1 tick")
        end
    endtask

    //--------------------------------------------------------------------------
    // test groups
    //--------------------------------------------------------------------------
    // basic write / write+read / read at the current rate setting
    task test_basic;
        input [8*24-1:0] lbl;
        input integer lo_khz;
        input integer hi_khz;
        reg [7:0] ptr;
        begin
            $display("---- %0s: basic write / write+read / read, address 0x%02h ----", lbl, t_addr);
            bfm.stat_clr;
            ptr = rnd(256);
            fill_payload(5);
            t_write(t_addr, ptr, 5, 1'b1);
            chk_rate(lo_khz, hi_khz);
            t_wrrd(t_addr, ptr, 5);
            t_read(t_addr, 3);
            chk_viol(lbl);
        end
    endtask

    // I4: NACK on a wrong address (write and read), NACK of a data byte
    task test_nack;
        reg [6:0] wrong;
        reg [7:0] ptr;
        reg [15:0] st;
        integer i;
        begin
            $display("---- NACK handling ----");
            wrong = t_addr ^ (7'h01 << rnd(7));          // differs in exactly one bit
            ptr = rnd(256);
            fill_payload(3);
            // wrong address, write
            t_write(wrong, ptr, 3, 1'b0);
            chk_irq(1'b0, 1'b1, 1'b0);
            chk_cnt(1, 0, 1, 0, 1, 0, 0, 0, 0, 0, "wrong addr write");
            wb_read(PE_BUF_STATUS, st);
            `CHECK(st[4:0] == 4, "TX FIFO untouched after the address NACK (ptr + 3 bytes)")
            // wrong address, read
            prep;
            wb_write(PE_ADR, {8'h00, wrong, 1'b1});
            wb_write(PE_SUP_Y, 2);
            snap;
            run_eng(PC_RD, budget(4));
            chk_irq(1'b0, 1'b1, 1'b0);
            chk_cnt(1, 0, 1, 0, 1, 0, 0, 0, 0, 0, "wrong addr read");
            wb_read(PE_BUF_STATUS, st);
            `CHECK(st[9:5] == 0, "no byte in the RX FIFO after the address NACK")
            chk_bus_idle("wrong addr");
            // wrong address in a write+read (NACK at the first address)
            prep;
            wb_write(PE_ADR, {8'h00, wrong, 1'b0});
            push_tx(ptr); push_tx({wrong, 1'b1});
            wb_write(PE_SUP_Y, 1);
            snap;
            run_eng(PC_WRRD, budget(4));
            chk_irq(1'b0, 1'b1, 1'b0);
            chk_cnt(1, 0, 1, 0, 1, 0, 0, 0, 0, 0, "wrong addr wrrd");
            // the target NACKs the 3rd byte after the address (ptr, d0 ok, d1 NACK)
            t_nack_wr = 8'd3;
            prep;
            wb_write(PE_ADR, {8'h00, t_addr, 1'b0});
            push_tx(ptr);
            for (i = 0; i < 4; i = i + 1) push_tx(txb[i % 3]);
            wb_write(PE_SUP_Y, 4);
            snap;
            run_eng(PC_WR, budget(6));
            t_nack_wr = 8'd0;
            chk_irq(1'b0, 1'b1, 1'b0);
            chk_cnt(1, 0, 1, 1, 0, 1, 1, 0, 0, 0, "data NACK");
            gold[ptr] = txb[0];
            gptr = (ptr + 1) & 255;
            `CHECK(bfm.mem[ptr] === txb[0], "byte before the NACK was stored")
            `CHECK(bfm.mem[(ptr + 1) & 255] === gold[(ptr + 1) & 255], "NACKed byte not stored")
            wb_read(PE_BUF_STATUS, st);
            `CHECK(st[4:0] == 2, "engine stopped pulling TX FIFO bytes after the NACK")
            chk_bus_idle("data nack");
            // the engine recovers: the next normal transaction works and the flags are clear
            t_write(t_addr, ptr, 3, 1'b1);
            chk_viol("nack");
        end
    endtask

    // I6: clock stretching
    task test_stretch;
        input integer us_a;
        input integer us_b;
        reg [7:0] ptr;
        integer nstr0;
        real hi_nom;
        begin
            $display("---- clock stretching: %0d us after address, %0d us after data bytes (R=%0d CELL=%0d) ----",
                     us_a, us_b, cur_R, cur_CELL);
            ptr = rnd(256);
            fill_payload(4);
            t_str_a = us_a; t_str_b = us_b;
            bfm.stat_clr;
            nstr0 = bfm.n_stretch;
            t_write(t_addr, ptr, 4, 1'b1);
            `CHECK(bfm.n_stretch - nstr0 == 6, "target stretched after addr, ptr and 4 data bytes")
            t_wrrd(t_addr, ptr, 4);
            t_read(t_addr, 2);
            $display("I2C: stretched run: SCL low max %0.0f ns (stretch %0d us), SCL high min %0.1f ns (nominal %0d ticks = %0d ns, floor %0d ticks)",
                     bfm.lo_max, us_b, bfm.hi_min, cur_CELL / 2, cur_CELL / 2 * cur_R * 10, t_min_hi);
            `CHECK(bfm.lo_max >= us_b * 1000.0, "SCL held low for at least the stretch time")
            `CHECK(bfm.hi_min >= t_min_hi * cur_R * 10.0, "I6: SCL high time after the release >= nominal - 1 tick")
            chk_viol("stretch");
            t_str_a = 0; t_str_b = 0;
        end
    endtask

    // I3 negative control: a master that samples outside the middle of SCL high must not see the ACK
    task test_window_negative;
        reg [7:0] ptr;
        begin
            $display("---- negative control: master samples late (samp_t = 14), target presents ACK mid-window only ----");
            wb_write(PE_TIM0, {1'b0, 5'd14, 5'd4, 5'd15});
            fill_payload(1);
            ptr = rnd(256);
            prep;
            wb_write(PE_ADR, {8'h00, t_addr, 1'b0});
            push_tx(ptr); push_tx(txb[0]);
            wb_write(PE_SUP_Y, 1);
            run_eng(PC_WR, budget(4));
            $display("I2C: late-sampling master saw IRQ_STATUS 0x%04h (expected NACK flag, no done flag)", irq_st);
            `CHECK(irq_st[1] === 1'b1 && irq_st[2] === 1'b0, "negative control: late sampling misses the mid-window ACK")
            chk_bus_idle("window negative");
            // restore the sample point
            wb_write(PE_TIM0, {1'b0, 5'd12, 5'd4, 5'd15});
            gptr = bfm.ptr;
        end
    endtask

    // I6 negative control: stretch_en = 0 with a stretching target must trip the BFM checker
    task test_stretch_negative;
        reg [7:0] ptr;
        integer v0, i;
        reg [15:0] st;
        begin
            $display("---- negative control: stretch_en = 0 while the target stretches ----");
            cfg_rate(cur_R, cur_CELL, 1'b0, t_mode);
            // 8 us: the target releases SCL while a stretch-blind master is in its high phase
            t_str_a = 8; t_str_b = 8;
            v0 = bfm.viol_count;
            ptr = rnd(256);
            fill_payload(2);
            prep;
            wb_write(PE_ADR, {8'h00, t_addr, 1'b0});
            push_tx(ptr); push_tx(txb[0]); push_tx(txb[1]);
            wb_write(PE_SUP_Y, 2);
            run_eng(PC_WR, budget(5));
            $display("I2C: negative control produced %0d checker violation(s) (expected > 0)", bfm.viol_count - v0);
            `CHECK(bfm.viol_count > v0, "negative control: master without stretch_en is caught by the checker")
            viol_base = bfm.viol_count;           // expected violations are not errors
            t_str_a = 0; t_str_b = 0;
            // let the bus settle, resync the golden image with the (possibly corrupted) target
            pe_wait_cycles(5000);
            for (i = 0; i < 256; i = i + 1) gold[i] = bfm.mem[i];
            gptr = bfm.ptr;
            cfg_rate(cur_R, cur_CELL, 1'b1, t_mode);
        end
    endtask

    // I7: rogue master. rb = byte index (0 address, 1 pointer, >= 2 data), kb = bit (1 = MSB)
    task t_arb;
        input integer rb;
        input integer kb;
        input [6:0]  a7;
        input [7:0]  ptr;
        input integer n;
        reg [7:0] bv;
        reg       exp_lost;
        integer   i, nd, to0;
        reg [7:0] p_before;
        begin
            case (rb)
                0:       bv = {a7, 1'b0};
                1:       bv = ptr;
                default: bv = txb[rb - 2];
            endcase
            exp_lost = bv[8 - kb];
            $display("---- arbitration: rogue on byte %0d (0x%02h) bit %0d (value %0b) -> %0s ----",
                     rb, bv, kb, exp_lost, exp_lost ? "master must lose" : "no loss expected");
            t_rogue_byte = rb; t_rogue_bit = kb; t_rogue = 1'b1;
            p_before = bfm.ptr;
            to0 = bfm.n_rogue_takeover;
            prep;
            wb_write(PE_ADR, {8'h00, a7, 1'b0});
            push_tx(ptr);
            for (i = 0; i < n; i = i + 1) push_tx(txb[i]);
            wb_write(PE_SUP_Y, n);
            snap;
            run_eng(PC_WR, budget(n + 2));
            `CHECK(bfm.n_rogue > 0, "rogue master acted")
            if (exp_lost) begin
                chk_irq(1'b0, 1'b0, 1'b1);
                `CHECK(pad_oe[1:0] === 2'b00, "I7: DUT released SDA and SCL after the loss")
                // completed data bytes before the lost byte
                nd = (rb >= 2) ? rb - 2 : 0;
                `CHECK(bfm.n_wr_bytes - sn5 == nd, "only the bytes before the lost one were stored")
                for (i = 0; i < nd; i = i + 1) begin
                    gold[(ptr + i) & 255] = txb[i];
                    `CHECK(bfm.mem[(ptr + i) & 255] === txb[i], "completed byte before the loss stored")
                end
                if (rb >= 2) gptr = (ptr + nd) & 255;
                // let the rogue finish, bus must end up idle-high and stay released
                pe_wait_cycles(40 * cur_R);
                `CHECK(bfm.n_rogue_takeover - to0 == 1, "master gave up the clock after the loss (rogue took the bus)")
                `CHECK(arb_watch === 1'b1, "ARB_LOST pulse seen at the tx framer")
                chk_bus_idle("arb lost");
                `CHECK(bfm.n_stop - sn2 == 0, "no STOP generated by the master that lost")
            end else begin
                chk_irq(1'b1, 1'b0, 1'b0);
                `CHECK(bfm.n_rogue_takeover == to0, "no takeover without a loss")
                chk_cnt(1, 0, 1, 1, 0, n, 0, 0, 0, 0, "rogue on 0");
                for (i = 0; i < n; i = i + 1) gold[(ptr + i) & 255] = txb[i];
                gptr = (ptr + n) & 255;
                for (i = 0; i < n; i = i + 1)
                    `CHECK(bfm.mem[(ptr + i) & 255] === txb[i], "data intact when the rogue pulls a 0 bit")
                chk_bus_idle("rogue on 0");
            end
            t_rogue = 1'b0;
            pe_wait_cycles(10);
        end
    endtask

    task test_arb;
        reg [7:0] ptr;
        integer k, kz, j;
        reg [7:0] v;
        begin
            ptr = rnd(256);
            // data byte (index 3) with at least one 1 and one 0 bit
            fill_payload(4);
            txb[1] = 8'h00; while (txb[1] == 8'h00 || txb[1] == 8'hFF) txb[1] = rnd(256);
            v = txb[1];
            k  = 1 + rnd(8); while (v[8 - k]  != 1'b1) k  = 1 + rnd(8);   // a random 1 bit
            kz = 1 + rnd(8); while (v[8 - kz] != 1'b0) kz = 1 + rnd(8);   // a random 0 bit
            // rogue on a 1 of a data byte: loss
            t_arb(3, k, t_addr, ptr, 4);
            // recovery: normal transaction right after, flags cleared at run_start
            t_write(t_addr, ptr, 4, 1'b1);
            chk_irq(1'b1, 1'b0, 1'b0);
            // rogue on a 0 of the same byte: no loss
            fill_payload(4); txb[1] = v;
            t_arb(3, kz, t_addr, ptr, 4);
            // rogue on the first data byte, bit 1 .. 8 sweep: lowest-index 1 bit of random data
            fill_payload(4);
            txb[0] = 8'h80 | rnd(128);
            t_arb(2, 1, t_addr, ptr, 4);                      // MSB = 1: loss on the very first bit
            t_write(t_addr, ptr, 4, 1'b1);
            // rogue on the address byte: random address with a 1 somewhere
            j = 1 + rnd(7); while (t_addr[7 - j] != 1'b1) j = 1 + rnd(7);   // a random 1 bit of the address
            fill_payload(4);
            t_arb(0, j, t_addr, ptr, 4);
            // bus works again afterwards
            t_write(t_addr, ptr, 4, 1'b1);
            // rogue on the last bit (8) of a data byte with value 1
            fill_payload(4);
            txb[2] = 8'h01 | rnd(256);
            t_arb(4, 8, t_addr, ptr, 4);
            t_write(t_addr, ptr, 4, 1'b1);
            chk_viol("arbitration");
        end
    endtask

    // I8: "Comm Done" to a random target address, TX FIFO enlarged to 12 words (ptr + 9 characters)
    task test_demo;
        reg [71:0] msg;
        reg [7:0]  ptr;
        reg [6:0]  a7;
        integer    i;
        reg [15:0] st;
        begin
            msg = "Comm Done";
            a7  = 7'h08 + rnd(7'h70);                  // 0x08 .. 0x77 (not a reserved address)
            t_addr = a7;
            ptr = rnd(256 - 9);
            $display("---- I8: 'Comm Done' demo to random target address 0x%02h (pointer 0x%02h) ----", a7, ptr);
            wb_write(PE_BUF_SPLIT, 16'd12);            // TX region 12 words, RX region 4
            for (i = 0; i < 9; i = i + 1) txb[i] = msg[(8 - i) * 8 +: 8];
            t_write(a7, ptr, 9, 1'b1);
            // the host-visible result: the target memory holds the string
            for (i = 0; i < 9; i = i + 1)
                `CHECK(bfm.mem[ptr + i] === msg[(8 - i) * 8 +: 8], "target memory holds the ASCII string 'Comm Done'")
            $display("I2C: target 0x%02h memory[0x%02h..] = \"%0s%0s%0s%0s%0s%0s%0s%0s%0s\"", a7, ptr,
                     bfm.mem[ptr], bfm.mem[ptr+1], bfm.mem[ptr+2], bfm.mem[ptr+3], bfm.mem[ptr+4],
                     bfm.mem[ptr+5], bfm.mem[ptr+6], bfm.mem[ptr+7], bfm.mem[ptr+8]);
            // read it back
            t_wrrd(a7, ptr, 4);                        // RX region is 4 words
            t_wrrd(a7, ptr + 4, 4);
            t_wrrd(a7, ptr + 8, 1);
            wb_write(PE_BUF_SPLIT, 16'd8);             // back to the default split
            prep;
            wb_read(PE_BUF_STATUS, st);
            `CHECK(st[4:0] == 0 && st[9:5] == 0, "FIFOs empty after the demo")
            chk_viol("demo");
        end
    endtask

    // >= 200 random bytes written (chunks of 7 = ptr + 7 fit the 8-word TX region) and read back
    // (chunks of 8 = RX region)
    task test_bulk;
        input integer nbytes;
        integer base, off, chunk, i, nw, nr;
        reg [7:0] ptr;
        begin
            base = rnd(256);
            $display("---- bulk: %0d random bytes at 0x%02h.. (wrapping) written in chunks of 7, read in chunks of 8 ----",
                     nbytes, base);
            bfm.stat_clr;
            off = 0; nw = 0;
            while (off < nbytes) begin
                chunk = (nbytes - off > 7) ? 7 : (nbytes - off);
                fill_payload(chunk);
                ptr = base + off;
                t_write(t_addr, ptr, chunk, 1'b1);
                off = off + chunk; nw = nw + chunk;
            end
            off = 0; nr = 0;
            while (off < nbytes) begin
                chunk = (nbytes - off > 8) ? 8 : (nbytes - off);
                ptr = base + off;
                t_wrrd(t_addr, ptr, chunk);
                off = off + chunk; nr = nr + chunk;
            end
            $display("I2C: bulk done: %0d bytes written, %0d bytes read back", nw, nr);
            `CHECK(nw >= 200 && nr >= 200, "at least 200 bytes written and read back")
            chk_viol("bulk");
        end
    endtask

    //--------------------------------------------------------------------------
    // main
    //--------------------------------------------------------------------------
    integer i, sel;
    reg [15:0] rd;
    initial begin : main
        if (!$value$plusargs("sel=%d", sel)) sel = -1;
        if (!$value$plusargs("arb=%d", arb_cfg)) arb_cfg = 1;
        if (!arb_cfg) $display("tb_pe_i2c: NOTE +arb=0 diagnostic run, LINE.arb_en = 0 (not the spec I2C setting)");
        if (!$value$plusargs("seed=%d", seed)) seed = 32'h12C0FFEE;
        $display("tb_pe_i2c: seed = %0d", seed);
        for (i = 0; i < 256; i = i + 1) begin
            gold[i] = ((i * 7 + 3) ^ 8'hA5) & 8'hFF;
        end
        #20;
        for (i = 0; i < 256; i = i + 1) bfm.mem[i] = gold[i];
        gptr = 0;
        t_addr = 7'h08 + rnd(7'h70);
        $display("tb_pe_i2c: target address 0x%02h", t_addr);

        // ---- reset ----
        repeat (5) @(posedge clk);
        #1 rst_n = 1;
        repeat (5) @(posedge clk);
        wb_check(PE_SUP_ID, 16'h5045, "SUP_ID");
        wb_write(PE_SUP_CTRL, 16'h0001);            // GEN = 1: release the soft reset
        cfg_chip;
        cfg_rate(63, 16, 1'b1, 2'd0);               // ~99 kHz, standard-mode limits
        mon_en = 1'b1;
        t_chk  = 1'b1;
        viol_base = 0;

        // ---- I1: idle bus with pull-ups ----
        $display("---- I1: idle bus / pull-ups ----");
        pe_wait_cycles(20);
        `CHECK(pad[1:0] === 2'b11, "I1: SDA and SCL idle high through the pull-ups")
        `CHECK(pad_oe[1:0] === 2'b00, "I1: DUT does not drive SDA/SCL while idle")
        wb_check_mask(PE_PAD_IN, 16'h0003, 16'h0003, "I1: PAD_IN reads SDA/SCL high");

        // ---- the checker itself ----
        if (sel & 128) test_bfm_selfcheck;
        cfg_rate(63, 16, 1'b1, 2'd0);

        // ---- basic at 100 kHz-ish ----
        if (sel & 1) test_basic("100kHz R63 C16", 95, 105);

        // ---- NACK handling ----
        if (sel & 2) test_nack;

        // ---- 400 kHz-ish settings ----
        if (sel & 4) begin
            cfg_rate(17, 16, 1'b1, 2'd1);               // 367 kHz, fast-mode limits
            test_basic("367kHz R17 C16", 350, 400);
            cfg_rate(33, 8, 1'b1, 2'd1);                // 379 kHz with a different CELL
            test_basic("379kHz R33 C8", 350, 400);
            cfg_rate(17, 16, 1'b1, 2'd1);
            test_window_negative;
            chk_viol("window negative");
        end

        // ---- clock stretching ----
        if (sel & 8) begin
            cfg_rate(63, 16, 1'b1, 2'd0);
            test_stretch(25, 12);
            test_stretch_negative;
            cfg_rate(17, 16, 1'b1, 2'd1);
            test_stretch(15, 6);
            cfg_rate(33, 8, 1'b1, 2'd1);
            test_stretch(10, 5);
        end

        // ---- arbitration ----
        if (sel & 16) begin
            cfg_rate(17, 16, 1'b1, 2'd1);
            test_arb;
        end

        // ---- Comm Done demo at ~100 kHz ----
        if (sel & 32) begin
            cfg_rate(63, 16, 1'b1, 2'd0);
            test_demo;
        end

        // ---- bulk at ~367 kHz ----
        if (sel & 64) begin
            cfg_rate(17, 16, 1'b1, 2'd1);
            test_bulk(224);
        end

        // ---- final ----
        chk_viol("final");
        $display("I2C: BFM totals: %0d START, %0d repeated START, %0d STOP, %0d address ACK, %0d NACK, %0d bytes written, %0d bytes read, %0d stretches, %0d rogue",
                 bfm.n_start, bfm.n_rstart, bfm.n_stop, bfm.n_addr_ack, bfm.n_addr_nack,
                 bfm.n_wr_bytes, bfm.n_rd_bytes, bfm.n_stretch, bfm.n_rogue);
        $display("I2C: host-side payload bytes %0d written / %0d read, BFM violations %0d (baseline %0d)",
                 total_bytes_w, total_bytes_r, bfm.viol_count, viol_base);
        `TB_SUMMARY
        $finish;
    end
endmodule
