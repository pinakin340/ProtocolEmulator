`timescale 1ns/1ps
//==============================================================================
// wb_bus_decoder - Wishbone B4 classic slave to internal register bus (spec 4)
//
// Purpose : decodes the host word address into one of seven block selects and
//           drives the common register bus. One wait state per access.
//
// Ports   : clk, rst_n                 single clock, async active-low reset
//           wb_cyc_i, wb_stb_i, wb_we_i, wb_adr_i, wb_dat_i   Wishbone master side
//           wb_dat_o, wb_ack_o         registered read data / acknowledge
//           reg_we, reg_addr[7:0], reg_wdata   register bus (to every slave)
//                                      reg_we = wb_we_i, reg_wdata = wb_dat_i,
//                                      reg_addr = wb_adr_i - block base (PM: adr[7:0])
//           sel_*                      1-cycle strobe for the addressed block
//           rdata_*                    combinational read data returned by the slaves
//
// Address map (word addresses):
//   0x000-0x00F sup | 0x010-0x01F irq | 0x020-0x02F brg | 0x030-0x04F cfg
//   0x050-0x05F pin | 0x060-0x06F buf | 0x100-(0x100+2**PM_AW-1) pm | other: unmapped
//   The PM window is only as large as the program memory (PM_AW, default 8 = full
//   256-word window): addresses >= 0x100 + 2**PM_AW are unmapped (read 0, write
//   ignored, acked, no sel_pm) - no aliasing onto lower program-memory words.
//
// Timing  : access = cyc & stb & ~ack. In that cycle exactly one sel_* is high
//           (none if unmapped) and the slave's rdata is visible; at the clock edge
//           wb_dat_o <= selected rdata (0 if unmapped) and wb_ack_o <= 1. In the
//           next cycle ack = 1 (one cycle) and no sel is generated. Unmapped
//           addresses: acked, data 0, no sel. Throughput: one access per 2 cycles.
//==============================================================================
module wb_bus_decoder #(
    parameter BUS_W = 16,
    parameter ADR_W = 10,
    parameter PM_AW = 8          // program memory address width (window = 2**PM_AW words, max 8)
) (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 wb_cyc_i,
    input  wire                 wb_stb_i,
    input  wire                 wb_we_i,
    input  wire [ADR_W-1:0]     wb_adr_i,
    input  wire [BUS_W-1:0]     wb_dat_i,
    output reg  [BUS_W-1:0]     wb_dat_o,
    output reg                  wb_ack_o,
    // register bus
    output wire                 reg_we,
    output wire [7:0]           reg_addr,
    output wire [BUS_W-1:0]     reg_wdata,
    output wire                 sel_sup,
    output wire                 sel_irq,
    output wire                 sel_brg,
    output wire                 sel_cfg,
    output wire                 sel_pin,
    output wire                 sel_buf,
    output wire                 sel_pm,
    input  wire [BUS_W-1:0]     rdata_sup,
    input  wire [BUS_W-1:0]     rdata_irq,
    input  wire [BUS_W-1:0]     rdata_brg,
    input  wire [BUS_W-1:0]     rdata_cfg,
    input  wire [BUS_W-1:0]     rdata_pin,
    input  wire [BUS_W-1:0]     rdata_buf,
    input  wire [BUS_W-1:0]     rdata_pm
);

    wire [31:0] a      = wb_adr_i;            // zero-extended
    wire        access = wb_cyc_i & wb_stb_i & ~wb_ack_o;

    wire hit_sup = (a >= 32'h000) && (a <= 32'h00F);
    wire hit_irq = (a >= 32'h010) && (a <= 32'h01F);
    wire hit_brg = (a >= 32'h020) && (a <= 32'h02F);
    wire hit_cfg = (a >= 32'h030) && (a <= 32'h04F);
    wire hit_pin = (a >= 32'h050) && (a <= 32'h05F);
    wire hit_buf = (a >= 32'h060) && (a <= 32'h06F);
    localparam [31:0] PM_DEPTH = 32'd1 << ((PM_AW > 8) ? 8 : PM_AW);
    wire hit_pm  = (a >= 32'h100) && (a < (32'h100 + PM_DEPTH));

    assign sel_sup = access & hit_sup;
    assign sel_irq = access & hit_irq;
    assign sel_brg = access & hit_brg;
    assign sel_cfg = access & hit_cfg;
    assign sel_pin = access & hit_pin;
    assign sel_buf = access & hit_buf;
    assign sel_pm  = access & hit_pm;

    reg [7:0] off;
    always @* begin
        off = 8'h00;
        if      (hit_sup) off = a[7:0];
        else if (hit_irq) off = a[7:0] - 8'h10;
        else if (hit_brg) off = a[7:0] - 8'h20;
        else if (hit_cfg) off = a[7:0] - 8'h30;
        else if (hit_pin) off = a[7:0] - 8'h50;
        else if (hit_buf) off = a[7:0] - 8'h60;
        else if (hit_pm)  off = a[7:0];
    end

    assign reg_we    = wb_we_i;
    assign reg_addr  = off;
    assign reg_wdata = wb_dat_i;

    reg [BUS_W-1:0] rsel;
    always @* begin
        rsel = {BUS_W{1'b0}};
        if      (hit_sup) rsel = rdata_sup;
        else if (hit_irq) rsel = rdata_irq;
        else if (hit_brg) rsel = rdata_brg;
        else if (hit_cfg) rsel = rdata_cfg;
        else if (hit_pin) rsel = rdata_pin;
        else if (hit_buf) rsel = rdata_buf;
        else if (hit_pm)  rsel = rdata_pm;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wb_ack_o <= 1'b0;
            wb_dat_o <= {BUS_W{1'b0}};
        end else begin
            wb_ack_o <= access;
            if (access) wb_dat_o <= rsel;
        end
    end

endmodule
