`timescale 1ns/1ps
// Unit testbench for proto_cfg_regs: reset values, RW/RO, unused offsets,
// engine auto_rx pulses vs host write, async reset.
module tb_proto_cfg_regs;
    parameter BUS_W = 16;
    integer errors = 0;
    `include "tb_utils.vh"

    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    reg                 reg_sel = 0, reg_we = 0;
    reg  [7:0]          reg_addr = 0;
    reg  [BUS_W-1:0]    reg_wdata = 0;
    wire [BUS_W-1:0]    reg_rdata;
    reg                 auto_rx_on = 0, auto_rx_off = 0;
    reg  [15:0]         crc_val = 16'h0000;
    wire [15:0] fmt0, fmt1, tim0, tim1, line, crc0_cfg, crc0_poly, crc0_init, crc0_xor,
                crc0_res, adr, rx_tmo, crc1_cfg, crc1_poly, crc1_init, crc1_xor, crc1_res;

    proto_cfg_regs #(.BUS_W(BUS_W)) dut (
        .clk(clk), .rst_n(rst_n), .reg_sel(reg_sel), .reg_we(reg_we), .reg_addr(reg_addr),
        .reg_wdata(reg_wdata), .reg_rdata(reg_rdata), .auto_rx_on(auto_rx_on),
        .auto_rx_off(auto_rx_off), .crc_val(crc_val),
        .fmt0(fmt0), .fmt1(fmt1), .tim0(tim0), .tim1(tim1), .line(line),
        .crc0_cfg(crc0_cfg), .crc0_poly(crc0_poly), .crc0_init(crc0_init),
        .crc0_xor(crc0_xor), .crc0_res(crc0_res), .adr(adr), .rx_tmo(rx_tmo),
        .crc1_cfg(crc1_cfg), .crc1_poly(crc1_poly), .crc1_init(crc1_init),
        .crc1_xor(crc1_xor), .crc1_res(crc1_res));

    integer seed = 32'h1234;
    integer i, j;
    reg [BUS_W-1:0] rd;
    reg [15:0] exp_rst [0:16];
    reg [15:0] model [0:16];
    reg [15:0] val;

    task wr;
        input [7:0] a; input [15:0] d;
        begin
            @(negedge clk);
            reg_sel = 1; reg_we = 1; reg_addr = a; reg_wdata = d;
            @(negedge clk);
            reg_sel = 0; reg_we = 0;
        end
    endtask

    task rdreg;
        input [7:0] a;
        begin
            @(negedge clk);
            reg_sel = 1; reg_we = 0; reg_addr = a;
            #1 rd = reg_rdata;
            @(negedge clk);
            reg_sel = 0;
        end
    endtask

    function [15:0] outv;
        input integer k;
        begin
            case (k)
                0: outv = fmt0;  1: outv = fmt1;  2: outv = tim0;  3: outv = tim1;
                4: outv = line;  5: outv = crc0_cfg; 6: outv = crc0_poly; 7: outv = crc0_init;
                8: outv = crc0_xor; 9: outv = crc0_res; 10: outv = adr; 11: outv = rx_tmo;
                12: outv = crc1_cfg; 13: outv = crc1_poly; 14: outv = crc1_init;
                15: outv = crc1_xor; default: outv = crc1_res;
            endcase
        end
    endfunction

    task check_outputs_vs_model;
        input [255:0] tag;
        integer k;
        begin
            for (k = 0; k < 17; k = k + 1)
                `CHECK(outv(k) == model[k], "register output matches model")
        end
    endtask

    initial begin
        if (!$value$plusargs("seed=%d", seed)) seed = 32'h1234;
        $display("tb_proto_cfg_regs seed=%0d", seed);

        exp_rst[0] = 16'h0017; exp_rst[1] = 16'h0017; exp_rst[2] = 16'h200F;
        exp_rst[3] = 16'h0008; exp_rst[4] = 16'h0200; exp_rst[5] = 16'h001F;
        exp_rst[6] = 16'h8005; exp_rst[7] = 16'hFFFF; exp_rst[8] = 16'hFFFF;
        exp_rst[9] = 16'hB001; exp_rst[10] = 16'h0000; exp_rst[11] = 16'h0000;
        exp_rst[12] = 16'h0014; exp_rst[13] = 16'h0005; exp_rst[14] = 16'h001F;
        exp_rst[15] = 16'h001F; exp_rst[16] = 16'h0006;

        // ---- reset values (held in reset, then released)
        #22;
        for (i = 0; i < 17; i = i + 1) begin
            `CHECK(outv(i) == exp_rst[i], "reset-held output value")
            model[i] = exp_rst[i];
        end
        rst_n = 1;
        repeat (2) @(negedge clk);
        for (i = 0; i < 17; i = i + 1) begin
            rdreg(i[7:0]);
            `CHECK(rd == exp_rst[i], "reset value read via bus")
        end

        // ---- unused offsets read 0 and ignore writes
        for (i = 18; i < 256; i = i + 1) begin
            rdreg(i[7:0]);
            `CHECK(rd == 0, "unused offset reads 0")
        end
        wr(8'h12, 16'hFFFF); wr(8'h80, 16'hFFFF); wr(8'hFF, 16'hFFFF);
        check_outputs_vs_model("unused write");

        // ---- CRC_VAL read-only, follows crc_val
        crc_val = 16'hBEEF;
        rdreg(8'h11);
        `CHECK(rd == 16'hBEEF, "CRC_VAL reads crc_val")
        wr(8'h11, 16'h1234);
        rdreg(8'h11);
        `CHECK(rd == 16'hBEEF, "CRC_VAL not writable")
        crc_val = 16'h0042;
        rdreg(8'h11);
        `CHECK(rd == 16'h0042, "CRC_VAL tracks crc_val")
        check_outputs_vs_model("crc_val write");

        // ---- RW of every register with random data, others untouched
        for (i = 0; i < 17; i = i + 1) begin
            val = $random(seed);
            wr(i[7:0], val);
            model[i] = val;
            check_outputs_vs_model("rw");
            rdreg(i[7:0]);
            `CHECK(rd == val, "read-back of written value")
        end
        // random write/read mix
        for (j = 0; j < 200; j = j + 1) begin
            i = {$random(seed)} % 17;
            val = $random(seed);
            wr(i[7:0], val);
            model[i] = val;
            i = {$random(seed)} % 17;
            rdreg(i[7:0]);
            `CHECK(rd == model[i], "random read-back")
        end
        check_outputs_vs_model("random");

        // ---- no write without reg_sel or with reg_we=0
        @(negedge clk); reg_sel = 0; reg_we = 1; reg_addr = 8'h0A; reg_wdata = 16'hDEAD;
        @(negedge clk); reg_we = 0;
        `CHECK(adr == model[10], "write without reg_sel ignored")
        @(negedge clk); reg_sel = 1; reg_we = 0; reg_addr = 8'h0A; reg_wdata = 16'hDEAD;
        @(negedge clk); reg_sel = 0;
        `CHECK(adr == model[10], "read strobe does not write")
        // a read does not disturb other regs: reg_rdata is combinational
        reg_addr = 8'h0B; #1;
        `CHECK(reg_rdata == model[11], "combinational read without reg_sel")

        // ---- LINE.auto_rx engine pulses
        wr(8'h04, 16'h0000); model[4] = 16'h0000;
        @(negedge clk); auto_rx_on = 1;
        @(negedge clk); auto_rx_on = 0;
        `CHECK(line == 16'h0400, "auto_rx_on sets LINE[10] only")
        @(negedge clk); auto_rx_off = 1;
        @(negedge clk); auto_rx_off = 0;
        `CHECK(line == 16'h0000, "auto_rx_off clears LINE[10]")
        // host write of 1 while engine clears in same cycle: engine wins
        @(negedge clk);
        reg_sel = 1; reg_we = 1; reg_addr = 8'h04; reg_wdata = 16'h07FF; auto_rx_off = 1;
        @(negedge clk);
        reg_sel = 0; reg_we = 0; auto_rx_off = 0;
        `CHECK(line == 16'h03FF, "auto_rx_off beats host write of 1")
        // host write of 0 while engine sets: engine wins
        @(negedge clk);
        reg_sel = 1; reg_we = 1; reg_addr = 8'h04; reg_wdata = 16'h0000; auto_rx_on = 1;
        @(negedge clk);
        reg_sel = 0; reg_we = 0; auto_rx_on = 0;
        `CHECK(line == 16'h0400, "auto_rx_on beats host write of 0")
        // both pulses at once: off wins (documented)
        @(negedge clk); auto_rx_on = 1; auto_rx_off = 1;
        @(negedge clk); auto_rx_on = 0; auto_rx_off = 0;
        `CHECK(line[10] == 1'b0, "simultaneous on/off: off wins")
        // host can set/clear bit 10 normally
        wr(8'h04, 16'h0400); model[4] = 16'h0400;
        `CHECK(line == 16'h0400, "host write of LINE bit 10")
        // other registers untouched by pulses
        check_outputs_vs_model("pulses");

        // ---- async reset restores defaults mid-cycle
        #2 rst_n = 0;
        #1;
        for (i = 0; i < 17; i = i + 1)
            `CHECK(outv(i) == exp_rst[i], "async reset restores default")
        #20 rst_n = 1;
        @(negedge clk);

        `TB_SUMMARY
        $finish;
    end

    initial begin
        #2000000;
        `CHECK(1'b0, "testbench timeout") `TB_SUMMARY
        $finish;
    end
endmodule
