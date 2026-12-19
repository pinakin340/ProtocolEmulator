// =============================================================================
// wb_host_bfm.vh - Wishbone host bus-functional model + protocol-engine helpers
//
// Include INSIDE a testbench module (after `include "tb_utils.vh"). No include
// guard on purpose: the file declares module-level variables and tasks, so it
// is included once per testbench module.
//
// The testbench module MUST declare, before the `include:
//
//   integer errors = 0;                      // used by `CHECK from tb_utils.vh
//   `include "tb_utils.vh"
//   reg         clk;                         // free-running system clock
//   reg         wb_cyc = 0, wb_stb = 0, wb_we = 0;
//   reg  [9:0]  wb_adr   = 0;                // ADR_W = 10
//   reg  [15:0] wb_dat_w = 0;                // BUS_W = 16
//   wire [15:0] wb_dat_r;                    // DUT wb_dat_o
//   wire        wb_ack;                      // DUT wb_ack_o
//   reg  [15:0] prog_mem_img [0:127];        // only for pe_load_program
//
// Wishbone timing used (protocol_emulator_top, one wait state): the master
// asserts cyc/stb after a rising clk edge (+1 ns), the slave acks one edge
// later, read data is valid with ack. The tasks return 1 ns after the edge on
// which ack was seen high, i.e. with the bus idle again before the next access.
//
// Declared by this file (do not redeclare): pe_timed_out, pe_rd (last read
// value), pe_cycles (cycles consumed by the last pe_wait_halt), pe_i_* encoders.
//
// Address map constants (word addresses)
//   SUP 0x000  IRQ 0x010  BRG 0x020  CFG 0x030  PIN 0x050  BUF 0x060  PM 0x100
// =============================================================================

// ---- address constants -----------------------------------------------------
localparam [9:0] PE_SUP      = 10'h000, PE_IRQ = 10'h010, PE_BRG = 10'h020,
                 PE_CFG      = 10'h030, PE_PIN = 10'h050, PE_BUF = 10'h060,
                 PE_PM       = 10'h100;
localparam [9:0] PE_SUP_CTRL = 10'h000, PE_SUP_STATUS = 10'h001, PE_SUP_START_PC = 10'h002,
                 PE_SUP_HMASK= 10'h003, PE_SUP_ID = 10'h004, PE_SUP_X = 10'h005, PE_SUP_Y = 10'h006;
localparam [9:0] PE_IRQ_STATUS = 10'h010, PE_IRQ_ENABLE = 10'h011, PE_IRQ_ID = 10'h012,
                 PE_IRQ_PEND = 10'h013;
localparam [9:0] PE_BRG_BAUD = 10'h020, PE_BRG_CTRL = 10'h021;
localparam [9:0] PE_FMT0 = 10'h030, PE_FMT1 = 10'h031, PE_TIM0 = 10'h032, PE_TIM1 = 10'h033,
                 PE_LINE = 10'h034, PE_ADR  = 10'h03A, PE_RX_TMO = 10'h03B, PE_CRC_VAL = 10'h041;
localparam [9:0] PE_PAD0 = 10'h050, PE_IN_SEL = 10'h05C, PE_CLK_SRC = 10'h05D,
                 PE_CS_CFG = 10'h05E, PE_PAD_IN = 10'h05F;
localparam [9:0] PE_BUF_TXDATA = 10'h060, PE_BUF_RXDATA = 10'h061, PE_BUF_STATUS = 10'h062,
                 PE_BUF_SPLIT = 10'h063;

// ---- state ---------------------------------------------------------------
reg         pe_timed_out;
reg  [15:0] pe_rd;
integer     pe_cycles;

// ---- raw bus tasks -----------------------------------------------------------
// wb_write: one Wishbone write, waits for ack (max 16 cycles, else CHECK fails).
task wb_write;
    input [9:0]  addr;
    input [15:0] data;
    integer n;
    begin
        @(posedge clk); #1;
        wb_cyc = 1; wb_stb = 1; wb_we = 1; wb_adr = addr; wb_dat_w = data;
        @(posedge clk); #1;
        n = 0;
        while (!wb_ack && n < 16) begin @(posedge clk); #1; n = n + 1; end
        `CHECK(wb_ack === 1'b1, "wb_write: no ack")
        wb_cyc = 0; wb_stb = 0; wb_we = 0; wb_adr = 0; wb_dat_w = 0;
    end
endtask

// wb_read: one Wishbone read, data returned in 'data' (and pe_rd).
task wb_read;
    input  [9:0]  addr;
    output [15:0] data;
    integer n;
    begin
        @(posedge clk); #1;
        wb_cyc = 1; wb_stb = 1; wb_we = 0; wb_adr = addr; wb_dat_w = 0;
        @(posedge clk); #1;
        n = 0;
        while (!wb_ack && n < 16) begin @(posedge clk); #1; n = n + 1; end
        `CHECK(wb_ack === 1'b1, "wb_read: no ack")
        data = wb_dat_r;
        pe_rd = wb_dat_r;
        wb_cyc = 0; wb_stb = 0; wb_adr = 0;
    end
endtask

// wb_check: read addr and CHECK it equals expected (exact, X-aware compare).
task wb_check;
    input [9:0]         addr;
    input [15:0]        expected;
    input [8*64-1:0]    msg;
    reg   [15:0]        rd;
    begin
        wb_read(addr, rd);
        if (rd !== expected)
            $display("  mismatch at addr 0x%03h: got 0x%04h expected 0x%04h", addr, rd, expected);
        `CHECK(rd === expected, msg)
    end
endtask

// wb_check_mask: compare only the bits set in mask.
task wb_check_mask;
    input [9:0]         addr;
    input [15:0]        expected;
    input [15:0]        mask;
    input [8*64-1:0]    msg;
    reg   [15:0]        rd;
    begin
        wb_read(addr, rd);
        if ((rd & mask) !== (expected & mask))
            $display("  mismatch at addr 0x%03h: got 0x%04h expected 0x%04h (mask 0x%04h)",
                     addr, rd, expected, mask);
        `CHECK((rd & mask) === (expected & mask), msg)
    end
endtask

// pe_wait_cycles: idle for n clock cycles.
task pe_wait_cycles;
    input integer n;
    integer i;
    begin
        for (i = 0; i < n; i = i + 1) @(posedge clk);
        #1;
    end
endtask

// ---- instruction encoders (spec 7) --------------------------------------------
function [15:0] pe_i_nop;  input dummy; begin pe_i_nop = 16'h0000; end endfunction
function [15:0] pe_i_set;  input [3:0] mask, lvl, oe;
    begin pe_i_set = {4'h1, mask, lvl, oe}; end endfunction
// src: 0 TICKS 1 CELLS 2 PIN 3 TXNE 4 TXIDLE 5 IRQCLR 6 CYCLES 7 RXIDLE
function [15:0] pe_i_wait; input [2:0] src; input pol; input [7:0] arg;
    begin pe_i_wait = {4'h2, src, pol, arg}; end endfunction
// XF: t tx_en, r rx_en, ss tx source, dd rx dest, p profile, c crc_en, n bit count
function [15:0] pe_i_xf;   input t, r; input [1:0] ss, dd; input p, c; input [3:0] n;
    begin pe_i_xf = {4'h3, t, r, ss, dd, p, c, n}; end endfunction
function [15:0] pe_i_jmp;  input [3:0] cond; input [7:0] addr;
    begin pe_i_jmp = {4'h4, cond, addr}; end endfunction
function [15:0] pe_i_ld;   input reg_y; input [7:0] imm;     // reg_y: 0 X, 1 Y
    begin pe_i_ld = {4'h5, 3'b000, reg_y, imm}; end endfunction
// MOV fn: 0 PULL X, 1 PUSH X, 2 X<-Y, 3 Y<-X, 4 X<-ADR
function [15:0] pe_i_mov;  input [3:0] fn;
    begin pe_i_mov = {4'h6, fn, 8'h00}; end endfunction
function [15:0] pe_i_irq;  input [1:0] n; input w;
    begin pe_i_irq = {4'h7, 3'b000, w, 6'b000000, n}; end endfunction
// CTL bits: [0] crc_init [1] crc_sel [2] coding_reset [3] clr_err [4] auto_rx_on
//           [5] auto_rx_off [6] rx_flush [7] abort
function [15:0] pe_i_ctl;  input [7:0] bits;
    begin pe_i_ctl = {4'h8, 4'h0, bits}; end endfunction
function [15:0] pe_i_call; input [7:0] addr; begin pe_i_call = {4'h9, 4'h0, addr}; end endfunction
function [15:0] pe_i_ret;  input dummy; begin pe_i_ret = 16'hA000; end endfunction
function [15:0] pe_i_halt; input dummy; begin pe_i_halt = 16'hF000; end endfunction

// ---- engine helpers ----------------------------------------------------------------
// pe_load_program: write prog_mem_img[0 .. nwords-1] to program memory (0x100+n).
// Fill the array first, e.g. with $readmemh("prog.hex", prog_mem_img) or assignments.
task pe_load_program;
    input integer nwords;
    integer i;
    begin
        for (i = 0; i < nwords; i = i + 1) wb_write(PE_PM + i, prog_mem_img[i]);
    end
endtask

// pe_start: write START_PC and set GEN=1, RUN=1 (loads pc <- start_pc and runs).
task pe_start;
    input [6:0] pc;
    begin
        wb_write(PE_SUP_START_PC, {9'd0, pc});
        wb_write(PE_SUP_CTRL, 16'h0003);
    end
endtask

// pe_wait_halt: poll SUP_STATUS until running = 0 or timeout_cycles clock cycles
// have elapsed. Sets pe_timed_out (1 on timeout) and pe_cycles (cycles waited).
// A timeout is not a CHECK failure by itself; test the flag.
task pe_wait_halt;
    input integer timeout_cycles;
    reg   [15:0] st;
    begin
        pe_timed_out = 1'b0;
        pe_cycles    = 0;
        st = 16'h0001;
        while (st[0] && !pe_timed_out) begin
            wb_read(PE_SUP_STATUS, st);
            pe_cycles = pe_cycles + 3;          // one read = about 3 clock cycles
            if (st[0] && pe_cycles >= timeout_cycles) pe_timed_out = 1'b1;
        end
    end
endtask
