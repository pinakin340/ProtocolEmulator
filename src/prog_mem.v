`timescale 1ns/1ps
//==============================================================================
// prog_mem : Protocol Program Memory (block 4)
//
// Purpose
//   Flop-based instruction store: 2**PM_AW words of 16 bits. One synchronous
//   write port (host, through the register bus) and two combinational read
//   ports: port A for host read-back, port B for the protocol engine
//   (step_decoder fetches the instruction at its PC in the same cycle).
//
// Parameters
//   BUS_W     host data bus width (>= 16). Only the low 16 bits are stored.
//   PM_AW     address bits, depth = 2**PM_AW (default 128 words).
//   INIT_FILE optional $readmemh file (simulation / FPGA). "" = no init.
//
// Ports
//   clk                 system clock, rising edge
//   we, waddr, wdata    write port; word is written at the rising edge when we=1
//   raddr_a, rdata_a    host read port (combinational), zero-extended to BUS_W
//   raddr_b, rdata_b    engine read port (combinational), 16 bits
//
// Timing conventions
//   Writes take effect at the clock edge, a read of the same address in the
//   same cycle returns the OLD value (no write-through). Contents are not
//   reset (a flop array without reset is cheaper). Read data is X for
//   words that have never been written unless INIT_FILE is given.
//==============================================================================
module prog_mem #(
    parameter BUS_W     = 16,
    parameter PM_AW     = 7,
    parameter INIT_FILE = ""
) (
    input  wire                clk,
    input  wire                we,
    input  wire [PM_AW-1:0]    waddr,
    input  wire [BUS_W-1:0]    wdata,
    input  wire [PM_AW-1:0]    raddr_a,
    output wire [BUS_W-1:0]    rdata_a,
    input  wire [PM_AW-1:0]    raddr_b,
    output wire [15:0]         rdata_b
);

    reg [15:0] mem [0:(1<<PM_AW)-1];

    always @(posedge clk) begin
        if (we) mem[waddr] <= wdata[15:0];
    end

    assign rdata_a = mem[raddr_a];   // zero-extended to BUS_W
    assign rdata_b = mem[raddr_b];

    // Simulation / FPGA preload only (not synthesised for the ASIC).
`ifndef SYNTHESIS
    initial begin
        if (INIT_FILE != "") $readmemh(INIT_FILE, mem);
    end
`endif

endmodule
