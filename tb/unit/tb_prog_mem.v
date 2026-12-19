`timescale 1ns/1ps
//==============================================================================
// tb_prog_mem : INIT_FILE / $readmemh behaviour of prog_mem
//
// Needs the vector file tb/unit/pm_init.hex in the simulation directory
// (scripts/msim.sh copies .hex arguments there):
//   bash scripts/msim.sh <run> tb_prog_mem rtl/prog_mem.v tb/unit/tb_prog_mem.v tb/unit/pm_init.hex
// The array / port / write behaviour of prog_mem is covered in tb_step_decoder.
//==============================================================================
module tb_prog_mem;
    parameter PM_AW = 7;
    integer errors = 0;
    `include "tb_utils.vh"

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg                 we = 1'b0;
    reg  [PM_AW-1:0]    wa = 0, ra = 0, rb = 0;
    reg  [31:0]         wd = 0;
    wire [15:0]         da16, db16;
    wire [31:0]         da32;
    wire [15:0]         db32, dax;
    wire [15:0]         dbn;

    // preloaded, BUS_W = 16
    prog_mem #(.BUS_W(16), .PM_AW(PM_AW), .INIT_FILE("pm_init.hex")) u_a (
        .clk(clk), .we(we), .waddr(wa), .wdata(wd[15:0]), .raddr_a(ra), .rdata_a(da16),
        .raddr_b(rb), .rdata_b(db16));
    // preloaded, BUS_W = 32 (host read zero-extended)
    prog_mem #(.BUS_W(32), .PM_AW(PM_AW), .INIT_FILE("pm_init.hex")) u_b (
        .clk(clk), .we(we), .waddr(wa), .wdata(wd), .raddr_a(ra), .rdata_a(da32),
        .raddr_b(rb), .rdata_b(db32));
    // not preloaded
    prog_mem #(.BUS_W(16), .PM_AW(PM_AW), .INIT_FILE("")) u_n (
        .clk(clk), .we(1'b0), .waddr({PM_AW{1'b0}}), .wdata(16'd0), .raddr_a(ra), .rdata_a(dax),
        .raddr_b(rb), .rdata_b(dbn));

    task rd(input [PM_AW-1:0] a, input [PM_AW-1:0] b);
        begin ra = a; rb = b; #1; end
    endtask

    initial begin
        #1;
        $display("tb_prog_mem: INIT_FILE test");
        rd(0, 126);
        `CHECK(da16 === 16'hF000, "preload word 0 on port A")
        `CHECK(db16 === 16'hBEEF, "preload word 126 on port B")
        rd(1, 127);
        `CHECK(da16 === 16'h1234, "preload word 1 on port A")
        `CHECK(db16 === 16'hCAFE, "preload word 127 on port B")
        `CHECK(da32 === 32'h00001234, "BUS_W=32 port A zero-extends the preloaded word")
        rd(2, 125);
        `CHECK(da16 === 16'hxxxx, "word 2 not in the file stays X")
        `CHECK(db16 === 16'hxxxx, "word 125 not in the file stays X")
        // no INIT_FILE: nothing preloaded
        rd(0, 127);
        `CHECK(dax === 16'hxxxx, "INIT_FILE empty: word 0 not preloaded")
        `CHECK(dbn === 16'hxxxx, "INIT_FILE empty: word 127 not preloaded")
        // a write after the preload replaces the word, neighbours untouched
        @(negedge clk); we = 1'b1; wa = 0; wd = 32'hFFFF0BAD;
        @(negedge clk); we = 1'b0;
        rd(0, 1);
        `CHECK(da16 === 16'h0BAD, "write after preload replaces word 0")
        `CHECK(db16 === 16'h1234, "neighbour word 1 untouched")
        `CHECK(da32 === 32'h00000BAD, "BUS_W=32: upper write bits ignored, read zero-extended")
        `TB_SUMMARY
        $finish;
    end

    initial begin
        #10000;
        `CHECK(1'b0, "watchdog timeout")
        `TB_SUMMARY
        $finish;
    end
endmodule
