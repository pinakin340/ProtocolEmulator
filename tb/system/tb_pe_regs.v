`timescale 1ns/1ps
//==============================================================================
// tb_pe_regs - system level register / engine smoke test of protocol_emulator_top
//
// Covers (spec checklist X1, X2, X3):
//   * reset values of every register (supervisor, irq, brg, cfg, pin, buffer)
//   * read/write of every writable register, read-only registers ignore writes
//   * 128-word program memory write / read-back, out-of-range and unmapped reads
//   * message buffer host push/pop, flush, split re-application, TX overflow irq
//   * IRQ status W1C, enable, irq pin, IRQ_ID / IRQ_PEND
//   * hand-encoded engine programs: LD/MOV/JMP (X--, Y--, X==Y, X!=Y)/CALL/RET,
//     HALT irq, SET of DAT/AUX/CLK/CS lines onto pads (push-pull, open-drain,
//     invert, drive 0/1, CS target / X-selected / active-high), CLK_SRC mux,
//     WAIT CYCLES / WAIT TICKS timing with the BRG, IRQ n,w with host clear,
//     WAIT PIN on an externally driven pad, JMP DAT_IN, TX FIFO -> RX FIFO moves
//   * illegal opcode -> fault + FAULT irq, halt policy (HALT_MASK), RUN=0 halt,
//     single step, soft reset (GEN=0) clearing X/Y
//
// Pads: pad[i] = pad_oe ? pad_out : Z with a pull-up on every pad. pad[10] has an
// extra external driver (ext_en / ext_val) used for WAIT PIN.
// Seed: default fixed, override with +seed=N (printed at start).
//==============================================================================
module tb_pe_regs;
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
    reg         ext_en  = 1'b0;
    reg         ext_val = 1'b1;

    genvar gi;
    generate
        for (gi = 0; gi < 12; gi = gi + 1) begin : g_pad
            assign pad[gi] = pad_oe[gi] ? pad_out[gi] : 1'bz;
            pullup (pad[gi]);
        end
    endgenerate
    assign pad[10] = ext_en ? ext_val : 1'bz;

    protocol_emulator_top #(.BUS_W(16), .ADR_W(10), .PM_AW(7), .BUF_AW(4),
                            .N_PADS(12), .N_CS(7)) dut (
        .clk(clk), .rst_n(rst_n),
        .wb_cyc_i(wb_cyc), .wb_stb_i(wb_stb), .wb_we_i(wb_we),
        .wb_adr_i(wb_adr), .wb_dat_i(wb_dat_w), .wb_dat_o(wb_dat_r), .wb_ack_o(wb_ack),
        .irq(irq), .pad_out(pad_out), .pad_oe(pad_oe), .pad_in(pad)
    );

    `include "wb_host_bfm.vh"

    //--------------------------------------------------------------------------
    // seed, cycle counter, watchdog
    //--------------------------------------------------------------------------
    integer seed = 32'h0BADF00D;
    integer cyc_cnt = 0;
    always @(posedge clk) cyc_cnt <= cyc_cnt + 1;

    initial begin
        #60000000;
        errors = errors + 1;
        $display("watchdog expired");
        `TB_SUMMARY
        $finish;
    end

    //--------------------------------------------------------------------------
    // helpers
    //--------------------------------------------------------------------------
    task pm_put;
        input [6:0]  a;
        input [15:0] w;
        begin wb_write(PE_PM + a, w); end
    endtask

    // poll IRQ_STATUS until all bits of mask are set (max maxn polls)
    task wait_status;
        input [15:0] mask;
        input integer maxn;
        reg   [15:0] st;
        integer      n;
        begin
            n = 0; st = 16'h0000;
            while (((st & mask) != mask) && n < maxn) begin
                wb_read(PE_IRQ_STATUS, st);
                n = n + 1;
            end
            `CHECK((st & mask) == mask, "timeout waiting for IRQ_STATUS bits")
        end
    endtask

    task run_wait;               // start at pc and wait for the engine to halt
        input [6:0]  pc;
        input integer tmo;
        begin
            pe_start(pc);
            pe_wait_halt(tmo);
            `CHECK(!pe_timed_out, "engine did not halt in time")
        end
    endtask

    task pad_is;
        input integer idx;
        input         exp;
        input [8*40-1:0] msg;
        begin
            if (pad[idx] !== exp) $display("  pad[%0d] = %b expected %b", idx, pad[idx], exp);
            `CHECK(pad[idx] === exp, msg)
        end
    endtask

    // read/write test for a register (mask = writable bits), restores reset value
    task rw_reg;
        input [9:0]  addr;
        input [15:0] mask;
        input [15:0] rstval;
        input [8*64-1:0] name;
        reg   [15:0] p1;
        begin
            p1 = $random(seed);
            wb_write(addr, p1);
            wb_check_mask(addr, p1, mask, name);
            wb_write(addr, ~p1);
            wb_check_mask(addr, ~p1, mask, name);
            wb_write(addr, 16'hFFFF);
            wb_check_mask(addr, 16'hFFFF, mask, name);
            wb_write(addr, rstval);
            wb_check_mask(addr, rstval, mask, name);
        end
    endtask

    integer i, k, c0, el_c1, el_c2, el_t1, el_t2, tr;
    reg [15:0] rd, rd2;
    reg        pad2_prev;

    // measure cycles from the IRQ0 host clear to the rising edge of pad[0]
    task run_timing;
        input  [15:0] waitword;
        output integer el;
        begin
            wb_write(PE_PM + 82, waitword);
            wb_write(PE_IRQ_STATUS, 16'hFFFF);
            pe_start(80);
            wait_status(16'h0002, 200);
            pad_is(0, 1'b0, "timing prog: DAT low before release");
            wb_write(PE_IRQ_STATUS, 16'h0002);
            c0 = cyc_cnt;
            while (pad[0] !== 1'b1 && (cyc_cnt - c0) < 3000) @(posedge clk);
            el = cyc_cnt - c0;
            pe_wait_halt(300);
            `CHECK(!pe_timed_out, "timing prog did not halt")
        end
    endtask

    //--------------------------------------------------------------------------
    // main
    //--------------------------------------------------------------------------
    initial begin
        if ($value$plusargs("seed=%d", seed)) ;
        $display("tb_pe_regs: random seed = %0d", seed);
        for (i = 0; i < 128; i = i + 1) prog_mem_img[i] = 16'h0000;

        rst_n = 0;
        repeat (6) @(posedge clk);
        #1 rst_n = 1;
        repeat (6) @(posedge clk);

        //======================================================================
        $display("[1] reset values");
        //======================================================================
        wb_check(PE_SUP_ID,      16'h5045, "SUP_ID");
        wb_check(PE_SUP_CTRL,    16'h0000, "SUP_CTRL reset (GEN=0, not running)");
        wb_check(PE_SUP_STATUS,  16'h0002, "SUP_STATUS reset (halted, pc 0)");
        wb_check(PE_SUP_START_PC,16'h0000, "SUP_START_PC reset");
        wb_check(PE_SUP_HMASK,   16'h0000, "SUP_HALT_MASK reset");
        wb_check(PE_SUP_X,       16'h0000, "SUP_X reset");
        wb_check(PE_SUP_Y,       16'h0000, "SUP_Y reset");

        wb_check(PE_IRQ_STATUS,  16'h0000, "IRQ_STATUS reset");
        wb_check(PE_IRQ_ENABLE,  16'h0000, "IRQ_ENABLE reset");
        wb_check(PE_IRQ_ID,      16'h0000, "IRQ_ID reset (nothing pending)");
        wb_check(PE_IRQ_PEND,    16'h0000, "IRQ_PEND reset");
        `CHECK(irq === 1'b0, "irq pin low after reset")

        wb_check(PE_BRG_BAUD,    16'h0000, "BRG baud reset");
        wb_check(PE_BRG_CTRL,    16'h0000, "BRG ctrl reset");

        wb_check(PE_CFG + 16'h00, 16'h0017, "FMT0 reset");
        wb_check(PE_CFG + 16'h01, 16'h0017, "FMT1 reset");
        wb_check(PE_CFG + 16'h02, 16'h200F, "TIM0 reset");
        wb_check(PE_CFG + 16'h03, 16'h0008, "TIM1 reset");
        wb_check(PE_CFG + 16'h04, 16'h0200, "LINE reset");
        wb_check(PE_CFG + 16'h05, 16'h001F, "CRC0_CFG reset");
        wb_check(PE_CFG + 16'h06, 16'h8005, "CRC0_POLY reset");
        wb_check(PE_CFG + 16'h07, 16'hFFFF, "CRC0_INIT reset");
        wb_check(PE_CFG + 16'h08, 16'hFFFF, "CRC0_XOR reset");
        wb_check(PE_CFG + 16'h09, 16'hB001, "CRC0_RES reset");
        wb_check(PE_CFG + 16'h0A, 16'h0000, "ADR reset");
        wb_check(PE_CFG + 16'h0B, 16'h0000, "RX_TMO reset");
        wb_check(PE_CFG + 16'h0C, 16'h0014, "CRC1_CFG reset");
        wb_check(PE_CFG + 16'h0D, 16'h0005, "CRC1_POLY reset");
        wb_check(PE_CFG + 16'h0E, 16'h001F, "CRC1_INIT reset");
        wb_check(PE_CFG + 16'h0F, 16'h001F, "CRC1_XOR reset");
        wb_check(PE_CFG + 16'h10, 16'h0006, "CRC1_RES reset");
        wb_check(PE_CRC_VAL,     16'h0000, "CRC_VAL reset");

        for (i = 0; i < 12; i = i + 1) wb_check(PE_PAD0 + i, 16'h0000, "PADn reset (Hi-Z)");
        wb_check(PE_IN_SEL,  16'h0FFF, "IN_SEL reset");
        wb_check(PE_CLK_SRC, 16'h0000, "CLK_SRC reset");
        wb_check(PE_CS_CFG,  16'h0000, "CS_CFG reset");
        wb_check(PE_PAD_IN,  16'h0FFF, "PAD_IN reset (pulled up)");
        for (i = 0; i < 12; i = i + 1) `CHECK(pad_oe[i] === 1'b0, "all pads Hi-Z after reset")

        wb_check(PE_BUF_SPLIT,  16'h0008, "BUF_SPLIT reset = DEPTH/2");
        wb_check(PE_BUF_STATUS, 16'h2800, "BUF_STATUS reset (both empty)");
        wb_check(PE_BUF_RXDATA, 16'h0000, "BUF_RXDATA empty reads 0");

        //======================================================================
        $display("[2] register read/write");
        //======================================================================
        wb_write(PE_SUP_CTRL, 16'h0001);                       // GEN = 1, engine halted
        wb_check(PE_SUP_CTRL, 16'h0001, "SUP_CTRL GEN set");
        rw_reg(PE_SUP_START_PC, 16'h007F, 16'h0000, "SUP_START_PC rw");
        rw_reg(PE_SUP_HMASK,    16'hFFFF, 16'h0000, "SUP_HALT_MASK rw");
        rw_reg(PE_SUP_X,        16'hFFFF, 16'h0000, "SUP_X rw (halted)");
        rw_reg(PE_SUP_Y,        16'hFFFF, 16'h0000, "SUP_Y rw (halted)");
        wb_write(PE_SUP_ID, 16'h1234);
        wb_check(PE_SUP_ID, 16'h5045, "SUP_ID read-only");
        wb_write(PE_SUP_STATUS, 16'hFFFF);
        wb_check(PE_SUP_STATUS, 16'h0002, "SUP_STATUS read-only");

        rw_reg(PE_IRQ_ENABLE, 16'hFFFF, 16'h0000, "IRQ_ENABLE rw");
        wb_write(PE_IRQ_ID, 16'hFFFF);  wb_write(PE_IRQ_PEND, 16'hFFFF);
        wb_check(PE_IRQ_ID,   16'h0000, "IRQ_ID read-only");
        wb_check(PE_IRQ_PEND, 16'h0000, "IRQ_PEND read-only");

        // BRG registers (baud register LSB is hard-wired, 15 bit user value)
        rw_reg(PE_BRG_BAUD, 16'h7FFF, 16'h0000, "BRG baud rw");
        wb_write(PE_BRG_BAUD, 16'hFFFF);
        wb_check(PE_BRG_BAUD, 16'h7FFF, "BRG baud 15 bit");
        wb_write(PE_BRG_BAUD, 16'h0000);
        rw_reg(PE_BRG_CTRL, 16'h007F, 16'h0000, "BRG ctrl rw");

        // config regs
        rw_reg(PE_CFG + 16'h00, 16'hFFFF, 16'h0017, "FMT0 rw");
        rw_reg(PE_CFG + 16'h01, 16'hFFFF, 16'h0017, "FMT1 rw");
        rw_reg(PE_CFG + 16'h02, 16'hFFFF, 16'h200F, "TIM0 rw");
        rw_reg(PE_CFG + 16'h03, 16'hFFFF, 16'h0008, "TIM1 rw");
        rw_reg(PE_CFG + 16'h04, 16'hFFFF, 16'h0200, "LINE rw");
        // GEN=1 and a clean framer state (the auto_rx clear -> cancel behaviour is checked in section [11])
        wb_write(PE_SUP_CTRL, 16'h0021);
        rw_reg(PE_CFG + 16'h05, 16'hFFFF, 16'h001F, "CRC0_CFG rw");
        rw_reg(PE_CFG + 16'h06, 16'hFFFF, 16'h8005, "CRC0_POLY rw");
        rw_reg(PE_CFG + 16'h07, 16'hFFFF, 16'hFFFF, "CRC0_INIT rw");
        rw_reg(PE_CFG + 16'h08, 16'hFFFF, 16'hFFFF, "CRC0_XOR rw");
        rw_reg(PE_CFG + 16'h09, 16'hFFFF, 16'hB001, "CRC0_RES rw");
        rw_reg(PE_CFG + 16'h0A, 16'hFFFF, 16'h0000, "ADR rw");
        rw_reg(PE_CFG + 16'h0B, 16'hFFFF, 16'h0000, "RX_TMO rw");
        rw_reg(PE_CFG + 16'h0C, 16'hFFFF, 16'h0014, "CRC1_CFG rw");
        rw_reg(PE_CFG + 16'h0D, 16'hFFFF, 16'h0005, "CRC1_POLY rw");
        rw_reg(PE_CFG + 16'h0E, 16'hFFFF, 16'h001F, "CRC1_INIT rw");
        rw_reg(PE_CFG + 16'h0F, 16'hFFFF, 16'h001F, "CRC1_XOR rw");
        rw_reg(PE_CFG + 16'h10, 16'hFFFF, 16'h0006, "CRC1_RES rw");
        wb_write(PE_CRC_VAL, 16'hFFFF);
        wb_check(PE_CRC_VAL, 16'h0000, "CRC_VAL read-only");

        // pin layer
        for (i = 0; i < 12; i = i + 1) rw_reg(PE_PAD0 + i, 16'h003F, 16'h0000, "PADn rw");
        rw_reg(PE_IN_SEL,  16'h0FFF, 16'h0FFF, "IN_SEL rw");
        rw_reg(PE_CLK_SRC, 16'h0007, 16'h0000, "CLK_SRC rw");
        rw_reg(PE_CS_CFG,  16'h001F, 16'h0000, "CS_CFG rw");
        wb_write(PE_PAD_IN, 16'h0000);
        wb_check(PE_PAD_IN, 16'h0FFF, "PAD_IN read-only");

        // buffer split register (clamped 1..DEPTH-1)
        wb_write(PE_BUF_SPLIT, 16'd5);   wb_check(PE_BUF_SPLIT, 16'd5,  "BUF_SPLIT write 5");
        wb_write(PE_BUF_SPLIT, 16'd0);   wb_check(PE_BUF_SPLIT, 16'd1,  "BUF_SPLIT clamp low");
        wb_write(PE_BUF_SPLIT, 16'd99);  wb_check(PE_BUF_SPLIT, 16'd15, "BUF_SPLIT clamp high");
        wb_write(PE_BUF_SPLIT, 16'd8);   wb_check(PE_BUF_SPLIT, 16'd8,  "BUF_SPLIT restore");
        wb_check(PE_BUF_STATUS, 16'h2800, "BUF_STATUS unchanged by split writes");
        wb_write(PE_BUF_STATUS, 16'hFFFF);
        wb_check(PE_BUF_STATUS, 16'h2800, "BUF_STATUS read-only");

        //======================================================================
        $display("[3] program memory and unmapped addresses");
        //======================================================================
        for (i = 0; i < 128; i = i + 1) prog_mem_img[i] = $random(seed);
        pe_load_program(128);
        k = 0;
        for (i = 0; i < 128; i = i + 1) begin
            wb_read(PE_PM + i, rd);
            if (rd !== prog_mem_img[i]) k = k + 1;
        end
        `CHECK(k == 0, "PM read-back of 128 words")
        wb_write(10'h180, 16'hBEEF);  wb_write(10'h1FF, 16'hBEEF);
        wb_check(10'h180, 16'h0000, "PM out-of-range read 0 (0x180)");
        wb_check(10'h1FF, 16'h0000, "PM out-of-range read 0 (0x1FF)");
        wb_check(PE_PM + 0,   prog_mem_img[0],   "PM word 0 not aliased");
        wb_check(PE_PM + 127, prog_mem_img[127], "PM word 127 not aliased");
        wb_check(PE_PM + 127, prog_mem_img[127], "PM word 127 not aliased (2)");
        // whole unmapped PM tail 0x180-0x1FF (>= 0x100 + 2**PM_AW): write ignored, read 0, no alias
        for (i = 128; i < 256; i = i + 1) wb_write(10'h100 + i, 16'hA500 + i);
        k = 0;
        for (i = 128; i < 256; i = i + 1) begin
            wb_read(10'h100 + i, rd);
            if (rd !== 16'h0000) k = k + 1;
        end
        `CHECK(k == 0, "PM tail 0x180-0x1FF reads 0")
        k = 0;
        for (i = 0; i < 128; i = i + 1) begin
            wb_read(PE_PM + i, rd);
            if (rd !== prog_mem_img[i]) k = k + 1;
        end
        `CHECK(k == 0, "PM words intact after writes to 0x180-0x1FF (no alias)")

        wb_write(10'h070, 16'hFFFF);  wb_check(10'h070, 16'h0000, "unmapped 0x070");
        wb_write(10'h07F, 16'hFFFF);  wb_check(10'h07F, 16'h0000, "unmapped 0x07F");
        wb_write(10'h0FF, 16'hFFFF);  wb_check(10'h0FF, 16'h0000, "unmapped 0x0FF");
        wb_write(10'h200, 16'hFFFF);  wb_check(10'h200, 16'h0000, "unmapped 0x200");
        wb_write(10'h3FF, 16'hFFFF);  wb_check(10'h3FF, 16'h0000, "unmapped 0x3FF");
        wb_check(10'h007, 16'h0000, "SUP unused offset 7");
        wb_check(10'h00F, 16'h0000, "SUP unused offset F");
        wb_check(10'h014, 16'h0000, "IRQ unused offset 4");
        wb_check(10'h022, 16'h0000, "BRG unused offset 2");
        wb_check(10'h02F, 16'h0000, "BRG unused offset F");
        wb_check(10'h042, 16'h0000, "CFG unused 0x12");
        wb_check(10'h04F, 16'h0000, "CFG unused 0x1F");
        wb_check(10'h064, 16'h0000, "BUF unused offset 4");
        wb_check(PE_SUP_ID, 16'h5045, "SUP_ID intact after unmapped writes");

        //======================================================================
        $display("[4] program A: LD / MOV / JMP / CALL / RET / HALT irq");
        //======================================================================
        wb_write(PE_CFG + 16'h0A, 16'h1234);                   // ADR
        for (i = 0; i < 128; i = i + 1) prog_mem_img[i] = 16'hF000;   // HALT filler
        prog_mem_img[0]  = pe_i_ld(0, 8'd4);       // X = 4
        prog_mem_img[1]  = pe_i_call(8'd12);       // loop, returns to 2
        prog_mem_img[2]  = pe_i_mov(4'd3);         // Y <- X (FFFF)
        prog_mem_img[3]  = pe_i_jmp(4'd5, 8'd5);   // X == Y -> 5
        prog_mem_img[4]  = pe_i_halt(0);           // must be skipped
        prog_mem_img[5]  = pe_i_mov(4'd4);         // X <- ADR
        prog_mem_img[6]  = pe_i_jmp(4'd6, 8'd8);   // X != Y -> 8
        prog_mem_img[7]  = pe_i_halt(0);           // must be skipped
        prog_mem_img[8]  = pe_i_ld(1, 8'd6);       // Y = 6
        prog_mem_img[9]  = pe_i_jmp(4'd4, 8'd9);   // Y-- != 0 -> 9
        prog_mem_img[10] = pe_i_halt(0);           // final halt, pc -> 11
        prog_mem_img[11] = pe_i_nop(0);
        prog_mem_img[12] = pe_i_jmp(4'd3, 8'd12);  // X-- != 0 -> 12
        prog_mem_img[13] = pe_i_ret(0);
        pe_load_program(14);
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        run_wait(7'd0, 400);
        wb_check(PE_SUP_STATUS, 16'h0B02, "A: halted, pc = 11");
        wb_check(PE_SUP_X, 16'h1234, "A: X = ADR");
        wb_check(PE_SUP_Y, 16'hFFFF, "A: Y after Y-- loop");
        wb_check_mask(PE_IRQ_STATUS, 16'h0001, 16'hFFFF, "A: only ENG_HALT pending");
        `CHECK(irq === 1'b0, "irq low while disabled")
        wb_write(PE_IRQ_ENABLE, 16'h0002);                     // unrelated source enabled
        `CHECK(irq === 1'b0, "irq low for a masked source")
        wb_write(PE_IRQ_ENABLE, 16'h0001);
        `CHECK(irq === 1'b1, "irq high: ENG_HALT enabled and pending")
        wb_check(PE_IRQ_ID,   16'h8000, "IRQ_ID = valid, source 0");
        wb_check(PE_IRQ_PEND, 16'h0001, "IRQ_PEND");
        wb_write(PE_IRQ_STATUS, 16'h0001);                     // W1C
        `CHECK(irq === 1'b0, "irq cleared by W1C")
        wb_check(PE_IRQ_STATUS, 16'h0000, "IRQ_STATUS cleared");
        wb_check(PE_IRQ_ID, 16'h0000, "IRQ_ID empty again");
        wb_write(PE_IRQ_STATUS, 16'hFFFF);                     // W1C of clear bits: no effect
        wb_check(PE_IRQ_STATUS, 16'h0000, "IRQ_STATUS stays clear");

        // host X/Y write while halted
        wb_write(PE_SUP_X, 16'hBEEF);  wb_write(PE_SUP_Y, 16'hCAFE);
        wb_check(PE_SUP_X, 16'hBEEF, "SUP_X write while halted");
        wb_check(PE_SUP_Y, 16'hCAFE, "SUP_Y write while halted");

        //======================================================================
        $display("[5] single step");
        //======================================================================
        pm_put(16, pe_i_ld(0, 8'd5));
        pm_put(17, pe_i_ld(1, 8'd7));
        pm_put(18, pe_i_halt(0));
        pm_put(19, pe_i_ld(0, 8'd9));
        pm_put(20, pe_i_ld(1, 8'd1));
        pm_put(21, pe_i_halt(0));
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        run_wait(7'd16, 200);
        wb_check(PE_SUP_X, 16'd5, "step: X after run");
        wb_check(PE_SUP_Y, 16'd7, "step: Y after run");
        wb_check(PE_SUP_STATUS, 16'h1302, "step: halted at pc 19");
        wb_write(PE_SUP_CTRL, 16'h0005);                       // GEN | STEP
        pe_wait_cycles(8);
        wb_check(PE_SUP_X, 16'd9, "step 1: X = 9");
        wb_check(PE_SUP_Y, 16'd7, "step 1: Y unchanged");
        wb_check(PE_SUP_STATUS, 16'h1402, "step 1: halted at pc 20");
        wb_write(PE_SUP_CTRL, 16'h0005);
        pe_wait_cycles(8);
        wb_check(PE_SUP_Y, 16'd1, "step 2: Y = 1");
        wb_check(PE_SUP_STATUS, 16'h1502, "step 2: halted at pc 21");
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        wb_write(PE_SUP_CTRL, 16'h0005);                       // steps HALT
        pe_wait_cycles(8);
        wb_check(PE_SUP_STATUS, 16'h1602, "step 3: halted at pc 22");
        wb_check_mask(PE_IRQ_STATUS, 16'h0001, 16'h0001, "step 3: HALT raised ENG_HALT");

        //======================================================================
        $display("[6] RUN=0 halt, halt policy, fault");
        //======================================================================
        pm_put(40, pe_i_irq(2'd2, 1'b0));          // engine IRQ2 -> status bit 3
        pm_put(41, pe_i_jmp(4'd0, 8'd40));
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        wb_write(PE_SUP_START_PC, 16'd40);
        wb_write(PE_SUP_CTRL, 16'h0003);                       // run
        pe_wait_cycles(20);
        wb_check_mask(PE_SUP_STATUS, 16'h0001, 16'h0003, "loop: running");
        wb_check_mask(PE_IRQ_STATUS, 16'h0008, 16'h0008, "loop: ENG_IRQ2 raised");
        wb_write(PE_SUP_CTRL, 16'h0001);                       // RUN = 0 -> halt
        pe_wait_cycles(6);
        wb_check_mask(PE_SUP_STATUS, 16'h0002, 16'h0003, "loop: halted by RUN=0");
        // halt policy
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        wb_write(PE_SUP_HMASK, 16'h0008);
        run_wait(7'd40, 200);
        wb_check_mask(PE_SUP_STATUS, 16'h0002, 16'h0003, "policy: engine halted itself");
        wb_check_mask(PE_IRQ_STATUS, 16'h0008, 16'h0008, "policy: IRQ2 pending");
        wb_write(PE_SUP_HMASK, 16'h0000);
        wb_write(PE_IRQ_STATUS, 16'hFFFF);

        // fault
        pm_put(48, pe_i_nop(0));
        pm_put(49, 16'hB000);                                  // illegal opcode
        pm_put(50, pe_i_halt(0));
        run_wait(7'd48, 200);
        wb_check(PE_SUP_STATUS, 16'h3122, "fault: halted with fault flag at pc 49");
        wb_check_mask(PE_IRQ_STATUS, 16'h4000, 16'h4000, "fault: ENG_FAULT pending");
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        run_wait(7'd16, 200);                                  // good program clears fault
        wb_check_mask(PE_SUP_STATUS, 16'h0000, 16'h0020, "fault flag cleared by new run");
        wb_write(PE_IRQ_STATUS, 16'hFFFF);

        //======================================================================
        $display("[7] message buffer: host push, engine move TX -> RX, host pop");
        //======================================================================
        pm_put(96, pe_i_mov(4'd0));                // PULL X (TX FIFO)
        pm_put(97, pe_i_mov(4'd1));                // PUSH X (RX FIFO)
        pm_put(98, pe_i_jmp(4'd10, 8'd96));        // TX not empty -> again
        pm_put(99, pe_i_halt(0));
        for (i = 0; i < 8; i = i + 1) wb_write(PE_BUF_TXDATA, 16'h1000 + i);
        wb_check(PE_BUF_STATUS, 16'h2408, "buf: tx full, 8 words");
        wb_check_mask(PE_IRQ_STATUS, 16'h0000, 16'h8000, "buf: no overflow yet");
        wb_write(PE_BUF_TXDATA, 16'hDEAD);                     // overflow
        wb_check_mask(PE_IRQ_STATUS, 16'h8000, 16'h8000, "buf: TX_OVERFLOW pending");
        wb_check(PE_BUF_STATUS, 16'h2408, "buf: overflow word dropped");
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        run_wait(7'd96, 600);
        wb_check(PE_BUF_STATUS, 16'h1900, "buf: tx empty, rx full (8)");
        wb_check_mask(PE_IRQ_STATUS, 16'h0061, 16'h0061, "buf: halt + tx_empty + rx_avail irq");
        for (i = 0; i < 8; i = i + 1) wb_check(PE_BUF_RXDATA, 16'h1000 + i, "buf: RX pop order");
        wb_check(PE_BUF_RXDATA, 16'h0000, "buf: pop empty reads 0");
        wb_check(PE_BUF_STATUS, 16'h2800, "buf: empty again");
        wb_write(PE_IRQ_STATUS, 16'hFFFF);

        // flush TX / RX through SUP_CTRL
        for (i = 0; i < 3; i = i + 1) wb_write(PE_BUF_TXDATA, 16'h2000 + i);
        wb_check(PE_BUF_STATUS, 16'h2003, "buf: 3 words queued");
        wb_write(PE_SUP_CTRL, 16'h0009);                       // GEN | FLUSH_TX
        wb_check(PE_BUF_STATUS, 16'h2800, "buf: FLUSH_TX empties TX");
        for (i = 0; i < 2; i = i + 1) wb_write(PE_BUF_TXDATA, 16'h3000 + i);
        run_wait(7'd96, 400);
        wb_check(PE_BUF_STATUS, 16'h0840, "buf: 2 words moved to RX");
        wb_write(PE_SUP_CTRL, 16'h0011);                       // GEN | FLUSH_RX
        wb_check(PE_BUF_STATUS, 16'h2800, "buf: FLUSH_RX empties RX");
        // split re-applied by flushing both together
        wb_write(PE_BUF_SPLIT, 16'd4);
        wb_check(PE_BUF_SPLIT, 16'd4, "buf: split programmed");
        for (i = 0; i < 8; i = i + 1) wb_write(PE_BUF_TXDATA, 16'h4000 + i);
        wb_check(PE_BUF_STATUS, 16'h2408, "buf: split not yet applied (tx holds 8)");
        wb_write(PE_SUP_CTRL, 16'h0019);                       // GEN | FLUSH_TX | FLUSH_RX
        wb_check(PE_BUF_STATUS, 16'h2800, "buf: double flush empties both");
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        for (i = 0; i < 5; i = i + 1) wb_write(PE_BUF_TXDATA, 16'h5000 + i);
        wb_check(PE_BUF_STATUS, 16'h2404, "buf: tx region now 4 words, full");
        wb_check_mask(PE_IRQ_STATUS, 16'h8000, 16'h8000, "buf: overflow with new split");
        wb_write(PE_BUF_SPLIT, 16'd8);
        wb_write(PE_SUP_CTRL, 16'h0019);
        wb_check(PE_BUF_STATUS, 16'h2800, "buf: split 8 restored");
        wb_write(PE_IRQ_STATUS, 16'hFFFF);

        //======================================================================
        $display("[8] BRG + WAIT CYCLES / WAIT TICKS timing");
        //======================================================================
        wb_write(PE_PAD0, 16'h0001);                           // pad0 = DAT
        wb_write(PE_BRG_BAUD, 16'd2);                          // R = 2*2+1 = 5
        wb_write(PE_BRG_CTRL, 16'h0001);                       // EN
        wb_check(PE_BRG_BAUD, 16'd2, "BRG baud read-back");
        wb_check(PE_BRG_CTRL, 16'h0001, "BRG ctrl read-back");
        pm_put(80, pe_i_set(4'h1, 4'h0, 4'h1));    // DAT = 0 driven
        pm_put(81, pe_i_irq(2'd0, 1'b1));          // sync point (host clears)
        pm_put(82, pe_i_wait(3'd6, 1'b0, 8'd10));  // patched by run_timing
        pm_put(83, pe_i_set(4'h1, 4'h1, 4'h1));    // DAT = 1
        pm_put(84, pe_i_halt(0));
        run_timing(pe_i_wait(3'd6, 1'b0, 8'd10), el_c1);
        run_timing(pe_i_wait(3'd6, 1'b0, 8'd30), el_c2);
        $display("  WAIT CYCLES: n=10 -> %0d cycles, n=30 -> %0d cycles", el_c1, el_c2);
        `CHECK(el_c2 - el_c1 == 20, "WAIT CYCLES: 20 extra cycles take exactly 20 cycles")
        `CHECK(el_c1 >= 10 && el_c1 <= 16, "WAIT CYCLES 10 absolute duration")
        run_timing(pe_i_wait(3'd0, 1'b0, 8'd20), el_t1);
        run_timing(pe_i_wait(3'd0, 1'b0, 8'd40), el_t2);
        $display("  WAIT TICKS (R=5): n=20 -> %0d cycles, n=40 -> %0d cycles", el_t1, el_t2);
        `CHECK(el_t1 >= 93 && el_t1 <= 108, "WAIT TICKS 20 ~ 20 x R cycles")
        `CHECK((el_t2 - el_t1) >= 96 && (el_t2 - el_t1) <= 104, "WAIT TICKS: 20 extra ticks = 100 +-4 cycles")
        // WAIT CELLS 2 with CELL=16: 32 ticks = 160 cycles
        pm_put(82, pe_i_wait(3'd1, 1'b0, 8'd2));
        run_timing(pe_i_wait(3'd1, 1'b0, 8'd2), el_t1);
        $display("  WAIT CELLS 2 (CELL=16, R=5): %0d cycles", el_t1);
        `CHECK(el_t1 >= 155 && el_t1 <= 172, "WAIT CELLS 2 ~ 32 ticks")
        wb_write(PE_PAD0, 16'h0000);

        //======================================================================
        $display("[9] SET lines onto pads, CS arbiter, CLK_SRC, WAIT PIN, JMP DAT_IN");
        //======================================================================
        wb_write(PE_PAD0 + 0,  16'h0001);   // DAT
        wb_write(PE_PAD0 + 1,  16'h0002);   // AUX
        wb_write(PE_PAD0 + 2,  16'h0003);   // CLK
        wb_write(PE_PAD0 + 3,  16'h0004);   // CS0
        wb_write(PE_PAD0 + 4,  16'h0005);   // CS1
        wb_write(PE_PAD0 + 5,  16'h000B);   // drive 0
        wb_write(PE_PAD0 + 6,  16'h000C);   // drive 1
        wb_write(PE_PAD0 + 7,  16'h0011);   // DAT open drain
        wb_write(PE_PAD0 + 8,  16'h0021);   // DAT inverted
        wb_write(PE_PAD0 + 9,  16'h002C);   // drive 1 inverted -> 0
        wb_write(PE_IN_SEL,    16'h0FF0);   // dat_in from pad0, aux/clk const 1
        wb_write(PE_SUP_X, 16'h0000);       // CS target from X[2:0] = 0
        ext_en = 1'b1; ext_val = 1'b1;      // external driver holds pad10 high
        pe_wait_cycles(4);
        wb_check(PE_PAD_IN, {4'h0, pad}, "PAD_IN follows the pads before the program");
        pad_is(5, 1'b0, "drive-0 pad");
        pad_is(6, 1'b1, "drive-1 pad");
        pad_is(9, 1'b0, "inverted drive-1 pad");

        pm_put(104, pe_i_set(4'hF, 4'h1, 4'hF));   // DAT=1 AUX=0 CLK=0 CS=0, all driven
        pm_put(105, pe_i_irq(2'd0, 1'b1));
        pm_put(106, pe_i_set(4'h9, 4'h8, 4'h9));   // DAT=0, CS asserted
        pm_put(107, pe_i_irq(2'd1, 1'b1));
        pm_put(108, pe_i_ld(0, 8'd1));             // X = 1
        pm_put(109, pe_i_irq(2'd2, 1'b1));
        pm_put(110, pe_i_set(4'h4, 4'h4, 4'h4));   // CLK = 1
        pm_put(111, pe_i_irq(2'd3, 1'b1));
        pm_put(112, pe_i_set(4'h1, 4'h1, 4'h1));   // DAT = 1
        pm_put(113, pe_i_wait(3'd2, 1'b1, 8'd0));  // WAIT PIN pad0 == 1
        pm_put(114, pe_i_set(4'h1, 4'h0, 4'h1));   // DAT = 0
        pm_put(115, pe_i_wait(3'd2, 1'b0, 8'd10)); // WAIT PIN pad10 == 0 (external)
        pm_put(116, pe_i_set(4'h1, 4'h1, 4'h1));   // DAT = 1
        pm_put(117, pe_i_wait(3'd6, 1'b0, 8'd6));
        pm_put(118, pe_i_jmp(4'd7, 8'd120));       // DAT_IN == 1 -> 120
        pm_put(119, pe_i_halt(0));                 // wrong path
        pm_put(120, pe_i_set(4'h1, 4'h0, 4'h1));   // DAT = 0
        pm_put(121, pe_i_wait(3'd6, 1'b0, 8'd6));
        pm_put(122, pe_i_jmp(4'd8, 8'd124));       // DAT_IN == 0 -> 124
        pm_put(123, pe_i_halt(0));                 // wrong path
        pm_put(124, pe_i_halt(0));                 // final, pc -> 125

        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        pe_start(7'd104);
        wait_status(16'h0002, 200);                // sync 1
        wb_check_mask(PE_SUP_STATUS, 16'h0005, 16'h0005, "sync1: engine stalled in IRQ wait");
        pad_is(0, 1'b1, "s1: DAT = 1");
        pad_is(1, 1'b0, "s1: AUX = 0");
        pad_is(2, 1'b0, "s1: CLK = 0 (framer)");
        pad_is(3, 1'b1, "s1: CS0 inactive (active-low)");
        pad_is(4, 1'b1, "s1: CS1 inactive");
        pad_is(7, 1'b1, "s1: open-drain DAT released");
        pad_is(8, 1'b0, "s1: inverted DAT");
        wb_check(PE_PAD_IN, {4'h0, pad}, "s1: PAD_IN follows the pads");
        wb_write(PE_IRQ_STATUS, 16'h0002);

        wait_status(16'h0004, 200);                // sync 2
        pad_is(0, 1'b0, "s2: DAT = 0");
        pad_is(3, 1'b0, "s2: CS0 asserted (target 0, active low)");
        pad_is(4, 1'b1, "s2: CS1 inactive");
        pad_is(7, 1'b0, "s2: open-drain DAT pulled low");
        pad_is(8, 1'b1, "s2: inverted DAT high");
        wb_write(PE_CS_CFG, 16'h0010);             // target from X (X = 0 now)
        pe_wait_cycles(3);
        pad_is(3, 1'b0, "s2: use_x with X=0 selects CS0");
        wb_write(PE_IRQ_STATUS, 16'h0004);

        wait_status(16'h0008, 200);                // sync 3 (X = 1)
        pad_is(3, 1'b1, "s3: CS0 inactive with X=1");
        pad_is(4, 1'b0, "s3: CS1 asserted from X");
        wb_write(PE_CS_CFG, 16'h0018);             // use_x, active high
        pe_wait_cycles(3);
        pad_is(3, 1'b0, "s3: active-high, CS0 inactive = 0");
        pad_is(4, 1'b1, "s3: active-high, CS1 asserted = 1");
        wb_write(PE_CS_CFG, 16'h0000);
        wb_write(PE_IRQ_STATUS, 16'h0008);

        wait_status(16'h0010, 200);                // sync 4: CLK = 1
        pad_is(2, 1'b1, "s4: CLK pad = 1 via framer line");
        wb_write(PE_CLK_SRC, 16'd6);  pe_wait_cycles(3);
        pad_is(2, 1'b0, "s4: CLK_SRC const 0");
        wb_write(PE_CLK_SRC, 16'd7);  pe_wait_cycles(3);
        pad_is(2, 1'b1, "s4: CLK_SRC const 1");
        wb_write(PE_CLK_SRC, 16'd1);                           // baud_clk
        wb_write(PE_BRG_CTRL, 16'h0011);                       // EN | baud out enable
        tr = 0; pad2_prev = pad[2];
        for (i = 0; i < 400; i = i + 1) begin
            @(posedge clk);
            if (pad[2] !== pad2_prev) tr = tr + 1;
            pad2_prev = pad[2];
        end
        $display("  CLK_SRC=baud_clk: %0d transitions in 400 cycles", tr);
        `CHECK(tr >= 9 && tr <= 11, "CLK_SRC baud_clk toggles at 1/(16*R) rate")
        wb_write(PE_BRG_CTRL, 16'h0001);
        wb_write(PE_CLK_SRC, 16'd0);
        pe_wait_cycles(3);
        pad_is(2, 1'b1, "s4: framer CLK again");
        wb_write(PE_IRQ_STATUS, 16'h0010);

        pe_wait_cycles(40);                        // engine runs to WAIT PIN pad10
        pad_is(0, 1'b0, "waitpin: DAT = 0 before the external release");
        wb_check_mask(PE_SUP_STATUS, 16'h0005, 16'h0005, "waitpin: engine stalled on WAIT PIN");
        ext_val = 1'b0;                            // external device pulls pad10 low
        pe_wait_halt(300);
        `CHECK(!pe_timed_out, "waitpin: engine halted after pad10 low")
        wb_check(PE_SUP_STATUS, 16'h7D02, "waitpin/dat_in: halted at pc 125 (both JMP DAT_IN taken)");
        pad_is(0, 1'b0, "end: DAT = 0");
        ext_en = 1'b0;

        // IRQ n (no wait) sets the engine source, W1C clears it
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        pm_put(0, pe_i_irq(2'd3, 1'b0));
        pm_put(1, pe_i_irq(2'd0, 1'b0));
        pm_put(2, pe_i_halt(0));
        run_wait(7'd0, 100);
        wb_check(PE_IRQ_STATUS, 16'h0013, "IRQ 3, IRQ 0 and HALT pending");
        wb_write(PE_IRQ_ENABLE, 16'h0010);
        wb_check(PE_IRQ_ID, 16'h8004, "IRQ_ID lowest enabled pending = source 4");
        wb_write(PE_IRQ_ENABLE, 16'h0013);
        wb_check(PE_IRQ_ID, 16'h8000, "IRQ_ID lowest = source 0");
        wb_write(PE_IRQ_STATUS, 16'h0001);
        wb_check(PE_IRQ_ID, 16'h8001, "IRQ_ID after clearing source 0");
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        wb_write(PE_IRQ_ENABLE, 16'h0000);

        //======================================================================
        $display("[10] soft reset (GEN = 0) clears the engine and buffer");
        //======================================================================
        wb_write(PE_SUP_X, 16'h00AA);  wb_write(PE_SUP_Y, 16'h0055);
        wb_check(PE_SUP_X, 16'h00AA, "X set before soft reset");
        wb_write(PE_BUF_TXDATA, 16'h7777);
        wb_check(PE_BUF_STATUS, 16'h2001, "tx word queued before soft reset");
        wb_write(PE_SUP_CTRL, 16'h0000);                       // GEN = 0
        pe_wait_cycles(3);
        wb_check(PE_SUP_X, 16'h0000, "soft reset clears X");
        wb_check(PE_SUP_Y, 16'h0000, "soft reset clears Y");
        wb_check(PE_SUP_STATUS, 16'h0002, "soft reset: halted, pc 0");
        wb_check(PE_BUF_STATUS, 16'h2800, "soft reset empties the buffer");
        wb_check(PE_CFG + 16'h0A, 16'h1234, "soft reset keeps configuration registers");
        for (i = 0; i < 12; i = i + 1)
            `CHECK(pad_oe[i] === 1'b0 || i >= 5, "framer-driven pads released during soft reset")
        // spec-01: X / Y preloaded while GEN = 0 (reads as halted) are kept and survive GEN = 1
        wb_check_mask(PE_SUP_STATUS, 16'h0002, 16'h0002, "GEN=0: SUP_STATUS reads halted");
        wb_write(PE_SUP_X, 16'h1357);  wb_write(PE_SUP_Y, 16'h2468);
        wb_check(PE_SUP_X, 16'h1357, "SUP_X write while GEN=0 is kept");
        wb_check(PE_SUP_Y, 16'h2468, "SUP_Y write while GEN=0 is kept");
        wb_write(PE_SUP_CTRL, 16'h0001);                       // GEN back
        wb_check(PE_SUP_CTRL, 16'h0001, "GEN restored");
        pe_wait_cycles(3);
        wb_check(PE_SUP_X, 16'h1357, "X preloaded under GEN=0 survives GEN=1");
        wb_check(PE_SUP_Y, 16'h2468, "Y preloaded under GEN=0 survives GEN=1");

        //======================================================================
        $display("[11] clearing LINE.auto_rx: cancel a hunting auto-arm, finish a frame in progress");
        //======================================================================
        // dat_in from pad10 (driven by the testbench, idle high), FMT1 = 8 bits LSB first
        // no parity / stop, TIM0 reset (CELL 16, sample 8), BRG running with R = 5
        wb_write(PE_SUP_CTRL, 16'h0001);
        wb_write(PE_IN_SEL,   16'h0FFA);
        wb_write(PE_PAD0 + 10, 16'h0000);
        ext_en = 1'b1; ext_val = 1'b1;
        wb_write(PE_CFG + 16'h04, 16'h0200);
        pe_wait_cycles(10);
        wb_check_mask(PE_SUP_STATUS, 16'h0000, 16'h0010, "[11] rx idle before auto_rx");
        // (a) host write clears auto_rx while hunting
        wb_write(PE_CFG + 16'h04, 16'h0600);
        pe_wait_cycles(10);
        wb_check_mask(PE_SUP_STATUS, 16'h0010, 16'h0010, "[11a] auto_rx set: rx_busy (auto-armed)");
        wb_write(PE_CFG + 16'h04, 16'h0200);
        pe_wait_cycles(10);
        wb_check_mask(PE_SUP_STATUS, 16'h0000, 16'h0010, "[11a] host clears auto_rx while hunting: rx_busy drops");
        wb_check_mask(PE_BUF_STATUS, 16'h2000, 16'h2000, "[11a] no word pushed by the cancelled arm");
        // (b) engine CTL AUTORX_OFF (ir[5]) while hunting
        pm_put(0, pe_i_ctl(8'h10));                 // AUTORX_ON
        pm_put(1, pe_i_wait(3'd6, 1'b0, 8'd40));    // let the framer arm
        pm_put(2, pe_i_ctl(8'h20));                 // AUTORX_OFF
        pm_put(3, pe_i_halt(0));
        wb_write(PE_IRQ_STATUS, 16'hFFFF);
        run_wait(7'd0, 400);
        pe_wait_cycles(10);
        wb_check(PE_CFG + 16'h04, 16'h0200, "[11b] LINE.auto_rx cleared by CTL AUTORX_OFF");
        wb_check_mask(PE_SUP_STATUS, 16'h0000, 16'h0010, "[11b] CTL AUTORX_OFF while hunting: rx_busy drops");
        // (c) frame in progress completes and is pushed, then no re-arm
        wb_write(PE_CFG + 16'h04, 16'h0600);
        pe_wait_cycles(10);
        for (i = 0; i < 9; i = i + 1) begin         // start + 8 data bits of 0xA5, LSB first
            ext_val = (i == 0) ? 1'b0 : (16'h00A5 >> (i - 1)) & 1'b1;
            if (i == 3) begin
                wb_write(PE_CFG + 16'h04, 16'h0200);   // clear auto_rx in the middle of the frame
                wb_check_mask(PE_SUP_STATUS, 16'h0010, 16'h0010, "[11c] frame in progress keeps rx_busy");
            end
            repeat (80) @(posedge clk);
        end
        ext_val = 1'b1;
        pe_wait_cycles(30);
        wb_check_mask(PE_SUP_STATUS, 16'h0000, 16'h0010, "[11c] frame done, no re-arm: rx_busy low");
        wb_check_mask(PE_BUF_STATUS, 16'h0020, 16'h03E0, "[11c] exactly one word pushed (rx_count = 1)");
        wb_check(PE_BUF_RXDATA, 16'h00A5, "[11c] frame received after auto_rx cleared is pushed");
        // a second frame must be ignored (no re-arm)
        ext_val = 1'b0; repeat (80) @(posedge clk);
        ext_val = 1'b1; repeat (200) @(posedge clk);
        wb_check_mask(PE_SUP_STATUS, 16'h0000, 16'h0010, "[11c] no re-arm after the frame (busy stays low)");
        wb_check_mask(PE_BUF_STATUS, 16'h2000, 16'h2000, "[11c] second frame not received (rx empty)");
        ext_en = 1'b0;

        repeat (10) @(posedge clk);
        `TB_SUMMARY
        $finish;
    end
endmodule
