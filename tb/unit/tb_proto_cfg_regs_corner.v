`timescale 1ns/1ps
// Adversarial corner-case testbench for proto_cfg_regs.
// Address aliasing, wide-bus upper bits, auto_rx pulses at reset/release and
// during writes to other registers, held pulses, single-bit isolation,
// reset priority over writes, X checks.
module tb_proto_cfg_regs_corner;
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

    wire [271:0] allregs = {fmt0, fmt1, tim0, tim1, line, crc0_cfg, crc0_poly, crc0_init,
                            crc0_xor, crc0_res, adr, rx_tmo, crc1_cfg, crc1_poly, crc1_init,
                            crc1_xor, crc1_res};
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

    reg [15:0] rst_v [0:16];
    reg [271:0] snap;
    reg [BUS_W-1:0] rd;
    integer i, j, k, seed;

    task wr;
        input [7:0] a; input [BUS_W-1:0] d;
        begin
            @(negedge clk);
            reg_sel = 1; reg_we = 1; reg_addr = a; reg_wdata = d;
            @(negedge clk);
            reg_sel = 0; reg_we = 0; reg_wdata = {BUS_W{1'b1}};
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

    initial begin
        if (!$value$plusargs("seed=%d", seed)) seed = 32'hFACE;
        $display("tb_proto_cfg_regs_corner seed=%0d BUS_W=%0d", seed, BUS_W);
        rst_v[0] = 16'h0017; rst_v[1] = 16'h0017; rst_v[2] = 16'h200F; rst_v[3] = 16'h0008;
        rst_v[4] = 16'h0200; rst_v[5] = 16'h001F; rst_v[6] = 16'h8005; rst_v[7] = 16'hFFFF;
        rst_v[8] = 16'hFFFF; rst_v[9] = 16'hB001; rst_v[10] = 16'h0000; rst_v[11] = 16'h0000;
        rst_v[12] = 16'h0014; rst_v[13] = 16'h0005; rst_v[14] = 16'h001F; rst_v[15] = 16'h001F;
        rst_v[16] = 16'h0006;

        //---------- auto_rx pulses while in reset: reset wins
        rst_n = 1; #1 rst_n = 0;       // a real falling edge: a level at time 0 is not an edge in every simulator
        #1 auto_rx_on = 1; #3;
        `CHECK(line === 16'h0200, "auto_rx_on during reset: reset value stays (bit10 = 0 reset wins)")
        auto_rx_on = 0;
        #10 @(posedge clk); #1 rst_n = 1;
        // pulse in the very first cycle after release
        @(negedge clk); auto_rx_on = 1; @(negedge clk); auto_rx_on = 0;
        `CHECK(line === 16'h0600, "auto_rx_on right after reset release sets bit 10 (reset value 0x0200 | 0x0400)")
        // every other register untouched
        for (i = 0; i < 17; i = i + 1) if (i != 4) `CHECK(outv(i) === rst_v[i], "other registers untouched by auto_rx pulse")

        //---------- address aliasing: no register responds at offset | 0x20/0x40/0x80 etc.
        for (i = 0; i < 17; i = i + 1) begin
            for (j = 0; j < 8; j = j + 1) begin
                k = (i | (1 << 5) * (j & 1) | (1 << 6) * ((j >> 1) & 1) | (1 << 7) * ((j >> 2) & 1));
                if (j != 0) begin
                    snap = allregs;
                    wr(k[7:0], 16'hFFFF);
                    `CHECK(allregs === snap, "write to aliased offset changes nothing")
                    rdreg(k[7:0]);
                    `CHECK(rd === 0, "aliased offset reads 0")
                end
            end
        end
        // bit-8..: offsets 0x12..0x1F individually
        for (i = 18; i < 32; i = i + 1) begin
            snap = allregs; wr(i[7:0], 16'hFFFF);
            `CHECK(allregs === snap, "write to unused offset changes nothing")
            rdreg(i[7:0]); `CHECK(rd === 0, "unused offset reads 0")
        end

        //---------- single-register isolation with walking ones / zeros
        for (i = 0; i < 17; i = i + 1) begin
            for (j = 0; j < 16; j = j + 1) begin
                snap = allregs;
                wr(i[7:0], 16'h0001 << j);
                rdreg(i[7:0]);
                `CHECK(rd === (16'h0001 << j), "walking-one readback")
                // only register i changed
                for (k = 0; k < 17; k = k + 1)
                    if (k != i) `CHECK(outv(k) === snap[(16-k)*16 +: 16], "other register unchanged")
            end
            wr(i[7:0], 16'hFFFF);
            `CHECK(outv(i) === 16'hFFFF, "all-ones write stored")
            wr(i[7:0], 16'h0000);
            `CHECK(outv(i) === 16'h0000, "all-zero write stored")
        end

        //---------- wide bus: upper write bits ignored, read zero-extended
        if (BUS_W > 16) begin
            wr(8'h0A, {BUS_W{1'b1}});
            `CHECK(adr === 16'hFFFF, "upper write bits dropped")
            rdreg(8'h0A);
            `CHECK(rd === 16'hFFFF, "read zero-extended (upper bits 0)")
            wr(8'h0A, {{(BUS_W-16){1'b1}}, 16'h0000});
            `CHECK(adr === 16'h0000, "only upper bits written: register unchanged-zero")
        end

        //---------- auto_rx pulse concurrent with write to a different register
        wr(8'h04, 16'h0000);
        @(negedge clk);
        reg_sel = 1; reg_we = 1; reg_addr = 8'h00; reg_wdata = 16'h1234; auto_rx_on = 1;
        @(negedge clk); reg_sel = 0; reg_we = 0; auto_rx_on = 0;
        `CHECK(fmt0 === 16'h1234 && line === 16'h0400, "write to FMT0 + auto_rx_on in same cycle both take effect")
        // held pulse for several cycles stays set / clear
        @(negedge clk); auto_rx_off = 1; repeat (4) @(negedge clk); auto_rx_off = 0;
        `CHECK(line[10] === 1'b0, "multi-cycle auto_rx_off")
        // host write while auto_rx_on is held for several cycles: bit stays set, other bits follow
        @(negedge clk); auto_rx_on = 1;
        wr(8'h04, 16'h00AA);
        `CHECK(line === 16'h04AA, "host write under held auto_rx_on: bit10 forced, others written")
        auto_rx_on = 0;
        // after pulses end, host can clear bit 10 again
        wr(8'h04, 16'h0000);
        `CHECK(line === 16'h0000, "host clear after pulses ends")
        // pulses must not disturb a host write to the other bits of LINE issued in the same cycle
        @(negedge clk); reg_sel = 1; reg_we = 1; reg_addr = 8'h04; reg_wdata = 16'hFBFF; auto_rx_on = 1;
        @(negedge clk); reg_sel = 0; reg_we = 0; auto_rx_on = 0;
        `CHECK(line === 16'hFFFF, "LINE write 0xFBFF + auto_rx_on gives 0xFFFF")

        //---------- reset priority over a write in the same cycle (async reset while write strobe high)
        @(negedge clk); reg_sel = 1; reg_we = 1; reg_addr = 8'h06; reg_wdata = 16'h1111;
        #2 rst_n = 0; #1;
        `CHECK(crc0_poly === 16'h8005, "reset overrides concurrent write")
        @(negedge clk); reg_sel = 0; reg_we = 0;
        @(posedge clk); #1 rst_n = 1;
        @(negedge clk);
        for (i = 0; i < 17; i = i + 1) `CHECK(outv(i) === rst_v[i], "all registers at reset value after reset")

        //---------- crc_val: combinational through, never X on idle bus
        crc_val = 16'hA5A5; reg_addr = 8'h11; #1;
        `CHECK(reg_rdata === 16'hA5A5 || reg_rdata[15:0] === 16'hA5A5, "CRC_VAL combinational")
        crc_val = 16'h0000; reg_addr = 8'h12; #1;
        `CHECK(reg_rdata === {BUS_W{1'b0}}, "offset 0x12 reads 0 with crc_val changing")
        `CHECK((^allregs) !== 1'bx, "no X on outputs")

        //---------- randomized model check with pulses and aliased garbage writes
        begin : rnd
            reg [15:0] mdl [0:16];
            reg [7:0] a; reg [15:0] d; reg we_c, on_c, off_c;
            for (i = 0; i < 17; i = i + 1) mdl[i] = rst_v[i];
            for (j = 0; j < 3000; j = j + 1) begin
                @(negedge clk);
                a = $random(seed); d = $random(seed);
                if ({$random(seed)} % 2) a = {$random(seed)} % 20;
                we_c = $random(seed); on_c = ({$random(seed)} % 4 == 0); off_c = ({$random(seed)} % 4 == 0);
                reg_sel = ({$random(seed)} % 4 != 0); reg_we = we_c; reg_addr = a; reg_wdata = d;
                auto_rx_on = on_c; auto_rx_off = off_c;
                // model
                if (reg_sel && we_c && a <= 8'h10) mdl[a] = d;
                if (off_c) mdl[4][10] = 1'b0; else if (on_c) mdl[4][10] = 1'b1;
                @(posedge clk); #1;
                for (k = 0; k < 17; k = k + 1)
                    `CHECK(outv(k) === mdl[k], "random model compare")
            end
            reg_sel = 0; reg_we = 0; auto_rx_on = 0; auto_rx_off = 0;
        end

        `TB_SUMMARY
        $finish;
    end
    initial begin
        #20000000;
        `CHECK(1'b0, "testbench timeout") `TB_SUMMARY
        $finish;
    end
endmodule
