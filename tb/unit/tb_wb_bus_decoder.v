`timescale 1ns/1ps
// Unit testbench for wb_bus_decoder: address map (every base/limit and a full
// address sweep), one-wait-state protocol, single sel per access, read data
// timing, unmapped accesses, back-to-back and random traffic.
module tb_wb_bus_decoder;
    parameter BUS_W = 16;
    parameter ADR_W = 10;
    integer errors = 0;
    `include "tb_utils.vh"

    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    reg                 wb_cyc_i = 0, wb_stb_i = 0, wb_we_i = 0;
    reg  [ADR_W-1:0]    wb_adr_i = 0;
    reg  [BUS_W-1:0]    wb_dat_i = 0;
    wire [BUS_W-1:0]    wb_dat_o;
    wire                wb_ack_o;
    wire                reg_we;
    wire [7:0]          reg_addr;
    wire [BUS_W-1:0]    reg_wdata;
    wire sel_sup, sel_irq, sel_brg, sel_cfg, sel_pin, sel_buf, sel_pm;

    // slave read data: block tag + offset, so block and offset are both visible
    wire [BUS_W-1:0] rdata_sup = {8'hA1, reg_addr};
    wire [BUS_W-1:0] rdata_irq = {8'hA2, reg_addr};
    wire [BUS_W-1:0] rdata_brg = {8'hA3, reg_addr};
    wire [BUS_W-1:0] rdata_cfg = {8'hA4, reg_addr};
    wire [BUS_W-1:0] rdata_pin = {8'hA5, reg_addr};
    wire [BUS_W-1:0] rdata_buf = {8'hA6, reg_addr};
    wire [BUS_W-1:0] rdata_pm  = {8'hA7, reg_addr};

    wb_bus_decoder #(.BUS_W(BUS_W), .ADR_W(ADR_W)) dut (
        .clk(clk), .rst_n(rst_n), .wb_cyc_i(wb_cyc_i), .wb_stb_i(wb_stb_i), .wb_we_i(wb_we_i),
        .wb_adr_i(wb_adr_i), .wb_dat_i(wb_dat_i), .wb_dat_o(wb_dat_o), .wb_ack_o(wb_ack_o),
        .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata),
        .sel_sup(sel_sup), .sel_irq(sel_irq), .sel_brg(sel_brg), .sel_cfg(sel_cfg),
        .sel_pin(sel_pin), .sel_buf(sel_buf), .sel_pm(sel_pm),
        .rdata_sup(rdata_sup), .rdata_irq(rdata_irq), .rdata_brg(rdata_brg),
        .rdata_cfg(rdata_cfg), .rdata_pin(rdata_pin), .rdata_buf(rdata_buf), .rdata_pm(rdata_pm));

    //---------------- address map model: returns tag 1..7 (sup..pm) or 0
    function [3:0] blk;
        input [31:0] a;
        begin
            if      (a <= 32'h00F) blk = 1;
            else if (a <= 32'h01F) blk = 2;
            else if (a <= 32'h02F) blk = 3;
            else if (a >= 32'h030 && a <= 32'h04F) blk = 4;
            else if (a >= 32'h050 && a <= 32'h05F) blk = 5;
            else if (a >= 32'h060 && a <= 32'h06F) blk = 6;
            else if (a >= 32'h100 && a <= 32'h1FF) blk = 7;
            else blk = 0;
        end
    endfunction
    function [7:0] boff;
        input [31:0] a;
        begin
            case (blk(a))
                1: boff = a[7:0];
                2: boff = a[7:0] - 8'h10;
                3: boff = a[7:0] - 8'h20;
                4: boff = a[7:0] - 8'h30;
                5: boff = a[7:0] - 8'h50;
                6: boff = a[7:0] - 8'h60;
                7: boff = a[7:0];
                default: boff = 8'h00;
            endcase
        end
    endfunction

    //---------------- cycle monitor
    wire [6:0] sels = {sel_pm, sel_buf, sel_pin, sel_cfg, sel_brg, sel_irq, sel_sup};
    integer sel_total = 0;
    integer bad_multi = 0, bad_sel_in_ack = 0, bad_ack_wide = 0, bad_ack_noreq = 0, bad_sel_noreq = 0;
    reg                 prev_ack = 0;
    reg [3:0]           cap_blk;
    reg [7:0]           cap_off;
    reg                 cap_we;
    reg [BUS_W-1:0]     cap_wd;
    reg [3:0]           cur_blk;
    integer             nsel;
    always @(posedge clk) begin
        nsel = sels[0] + sels[1] + sels[2] + sels[3] + sels[4] + sels[5] + sels[6];
        if (nsel > 1) bad_multi = bad_multi + 1;
        if (nsel > 0 && wb_ack_o) bad_sel_in_ack = bad_sel_in_ack + 1;
        if (nsel > 0 && !(wb_cyc_i && wb_stb_i)) bad_sel_noreq = bad_sel_noreq + 1;
        if (wb_ack_o && prev_ack) bad_ack_wide = bad_ack_wide + 1;
        if (nsel > 0) begin
            sel_total = sel_total + 1;
            cap_blk = sels[0] ? 1 : sels[1] ? 2 : sels[2] ? 3 : sels[3] ? 4 :
                      sels[4] ? 5 : sels[5] ? 6 : 7;
            cap_off = reg_addr; cap_we = reg_we; cap_wd = reg_wdata;
        end
        prev_ack = wb_ack_o;
    end

    //---------------- master BFM (drive 1 ns after a clock edge)
    reg [BUS_W-1:0] rd;
    integer ack_lat;
    integer seed = 32'hC0FFEE;

    task xfer;
        input [ADR_W-1:0] a; input we; input [BUS_W-1:0] d;
        integer sel0;
        integer seen;
        begin
            sel0 = sel_total;
            wb_cyc_i = 1; wb_stb_i = 1; wb_we_i = we; wb_adr_i = a; wb_dat_i = d;
            ack_lat = 0; seen = 0;
            while (!seen) begin
                @(posedge clk);
                ack_lat = ack_lat + 1;
                if (wb_ack_o) begin seen = 1; rd = wb_dat_o; end
                if (ack_lat > 10) seen = 1;
            end
            #1;
            wb_cyc_i = 0; wb_stb_i = 0; wb_we_i = 0;
            `CHECK(ack_lat == 2, "ack arrives exactly one wait state after request")
            // expected sel/data
            if (blk(a) == 0) begin
                `CHECK(sel_total == sel0, "unmapped: no sel")
                `CHECK(rd == 0, "unmapped: read data 0")
            end else begin
                `CHECK(sel_total == sel0 + 1, "mapped: exactly one sel")
                `CHECK(cap_blk == blk(a), "sel targets the right block")
                `CHECK(cap_off == boff(a), "register offset")
                `CHECK(cap_we == we, "reg_we follows wb_we_i")
                `CHECK(cap_wd == d, "reg_wdata follows wb_dat_i")
                `CHECK(rd == {8'hA0 + {4'h0, blk(a)}, boff(a)}, "read data = block rdata at offset")
            end
        end
    endtask

    // back-to-back variant: leave cyc/stb asserted (next call drives immediately)
    task xfer_hold;
        input [ADR_W-1:0] a; input we; input [BUS_W-1:0] d;
        integer sel0, seen;
        begin
            sel0 = sel_total;
            wb_cyc_i = 1; wb_stb_i = 1; wb_we_i = we; wb_adr_i = a; wb_dat_i = d;
            ack_lat = 0; seen = 0;
            while (!seen) begin
                @(posedge clk);
                ack_lat = ack_lat + 1;
                if (wb_ack_o) begin seen = 1; rd = wb_dat_o; end
                if (ack_lat > 10) seen = 1;
            end
            #1;
            `CHECK(ack_lat == 2, "back-to-back: ack latency 2 cycles")
            if (blk(a) == 0) begin
                `CHECK(sel_total == sel0, "back-to-back unmapped: no sel")
                `CHECK(rd == 0, "back-to-back unmapped: data 0")
            end else begin
                `CHECK(sel_total == sel0 + 1, "back-to-back: exactly one sel")
                `CHECK(cap_blk == blk(a), "back-to-back: right block")
                `CHECK(cap_off == boff(a), "back-to-back: offset")
                `CHECK(rd == {8'hA0 + {4'h0, blk(a)}, boff(a)}, "back-to-back: read data")
            end
        end
    endtask

    task idle;
        input integer n;
        begin
            wb_cyc_i = 0; wb_stb_i = 0;
            repeat (n) @(posedge clk);
            #1;
        end
    endtask

    integer i, k, sel_before, ack_cnt;
    reg [ADR_W-1:0] ra;
    reg rw;

    initial begin
        if (!$value$plusargs("seed=%d", seed)) seed = 32'hC0FFEE;
        $display("tb_wb_bus_decoder seed=%0d", seed);

        // reset behaviour
        #12;
        `CHECK(wb_ack_o == 0 && wb_dat_o == 0, "outputs 0 in reset")
        `CHECK(sels == 0, "no sel in reset/idle")
        @(posedge clk); #1 rst_n = 1;

        //---------- idle / partial requests: no sel, no ack
        wb_adr_i = 10'h000; wb_stb_i = 1; wb_cyc_i = 0;    // stb without cyc
        repeat (4) @(posedge clk);
        `CHECK(sels == 0 && wb_ack_o == 0, "stb without cyc ignored")
        wb_stb_i = 0; wb_cyc_i = 1;                         // cyc without stb
        repeat (4) @(posedge clk);
        `CHECK(sels == 0 && wb_ack_o == 0, "cyc without stb ignored")
        idle(2);

        //---------- every block base and limit (read and write)
        for (k = 0; k < 2; k = k + 1) begin
            xfer(10'h000, k[0], 16'h1111);  xfer(10'h00F, k[0], 16'h2222);
            xfer(10'h010, k[0], 16'h3333);  xfer(10'h01F, k[0], 16'h4444);
            xfer(10'h020, k[0], 16'h5555);  xfer(10'h02F, k[0], 16'h6666);
            xfer(10'h030, k[0], 16'h7777);  xfer(10'h04F, k[0], 16'h8888);
            xfer(10'h050, k[0], 16'h9999);  xfer(10'h05F, k[0], 16'hAAAA);
            xfer(10'h060, k[0], 16'hBBBB);  xfer(10'h06F, k[0], 16'hCCCC);
            xfer(10'h100, k[0], 16'hDDDD);  xfer(10'h1FF, k[0], 16'hEEEE);
            // just outside each block
            xfer(10'h070, k[0], 16'h0F0F);  xfer(10'h0FF, k[0], 16'hF0F0);
            xfer(10'h200, k[0], 16'h1234);  xfer(10'h3FF, k[0], 16'h4321);
            xfer(10'h0FE, k[0], 16'h5A5A);  xfer(10'h07F, k[0], 16'hA5A5);
        end

        //---------- full address sweep (reads and writes)
        for (i = 0; i < (1 << ADR_W); i = i + 1) begin
            xfer(i[ADR_W-1:0], 1'b0, 16'h0000);
        end
        for (i = 0; i < (1 << ADR_W); i = i + 1) begin
            v_write(i[ADR_W-1:0]);
        end

        //---------- back-to-back with cyc/stb held between accesses
        @(negedge clk);
        xfer_hold(10'h000, 1'b0, 16'h0);
        xfer_hold(10'h011, 1'b0, 16'h0);
        xfer_hold(10'h021, 1'b1, 16'hBEEF);
        xfer_hold(10'h031, 1'b0, 16'h0);
        xfer_hold(10'h3AA, 1'b0, 16'h0);
        xfer_hold(10'h051, 1'b1, 16'h0001);
        xfer_hold(10'h061, 1'b0, 16'h0);
        xfer_hold(10'h1A5, 1'b1, 16'h7E57);
        xfer_hold(10'h1A5, 1'b0, 16'h0);
        xfer_hold(10'h000, 1'b0, 16'h0);
        wb_cyc_i = 0; wb_stb_i = 0;
        idle(3);

        //---------- ack during hold: while stb stays high after ack, no extra sel
        // (request for a still-held address after ack gets a fresh access: ack cycle blocks it)
        sel_before = sel_total; ack_cnt = 0;
        wb_cyc_i = 1; wb_stb_i = 1; wb_we_i = 0; wb_adr_i = 10'h022;
        for (i = 0; i < 12; i = i + 1) begin
            @(posedge clk);
            if (wb_ack_o) ack_cnt = ack_cnt + 1;
        end
        #1 wb_cyc_i = 0; wb_stb_i = 0;
        idle(3);
        // 12 cycles of held request: one access per 2 cycles -> 6 sels, 6 acks
        `CHECK(sel_total - sel_before == 6, "held request: one sel per two cycles")
        `CHECK(ack_cnt == 6, "held request: one ack per access")

        //---------- random traffic with random gaps, scoreboard in xfer
        for (i = 0; i < 1500; i = i + 1) begin
            ra = {$random(seed)} % (1 << ADR_W);
            if ({$random(seed)} % 3 == 0) ra = 10'h100 + ({$random(seed)} % 256);
            if ({$random(seed)} % 3 == 0) ra = {$random(seed)} % 128;
            rw = $random(seed);
            if ({$random(seed)} % 4 == 0) idle({$random(seed)} % 4);
            xfer(ra, rw, $random(seed));
        end
        idle(3);

        //---------- data timing: dat_o changes only on the access edge
        wb_adr_i = 10'h031; wb_we_i = 0; wb_cyc_i = 1; wb_stb_i = 1;
        @(posedge clk); #1;     // access edge passed: ack=1, dat_o valid
        `CHECK(wb_ack_o == 1, "ack in the cycle after sel")
        `CHECK(wb_dat_o == 16'hA401, "data valid together with ack")
        `CHECK(sels == 0, "no sel during ack cycle")
        wb_adr_i = 10'h052;     // address changes during ack cycle: data must hold
        #2;
        `CHECK(wb_dat_o == 16'hA401, "dat_o stable through the ack cycle")
        @(posedge clk); #1;
        `CHECK(wb_ack_o == 0, "ack drops after one cycle")
        wb_cyc_i = 0; wb_stb_i = 0;
        idle(2);

        //---------- reset in the middle of an access
        wb_adr_i = 10'h031; wb_cyc_i = 1; wb_stb_i = 1;
        @(posedge clk); #1;
        `CHECK(wb_ack_o == 1, "ack before mid-access reset")
        #1 rst_n = 0; #1;
        `CHECK(wb_ack_o == 0 && wb_dat_o == 0, "async reset clears ack and data")
        wb_cyc_i = 0; wb_stb_i = 0;
        @(posedge clk); #1 rst_n = 1;
        idle(2);
        xfer(10'h041, 1'b0, 16'h0);

        `CHECK(bad_multi == 0, "never more than one sel")
        `CHECK(bad_sel_in_ack == 0, "never sel during ack")
        `CHECK(bad_sel_noreq == 0, "never sel without cyc&stb")
        `CHECK(bad_ack_wide == 0, "ack never two cycles in a row")
        `TB_SUMMARY
        $finish;
    end

    task v_write;
        input [ADR_W-1:0] a;
        begin
            xfer(a, 1'b1, {6'h0, a});
        end
    endtask

    initial begin
        #20000000;
        `CHECK(1'b0, "testbench timeout") `TB_SUMMARY
        $finish;
    end
endmodule
