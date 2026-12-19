`timescale 1ns/1ps
// Adversarial corner-case testbench for wb_bus_decoder.
// ADR_W/BUS_W parameter sweep (address-map aliasing above ADR_W=10), X-leak from
// non-selected slaves, single-cycle (non-held) requests, address/we changes while
// the ack is pending, ack never without a request, reset during an access.
module tb_wb_bus_decoder_corner;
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

    // slaves: the addressed block returns {tag, offset}; every OTHER slave returns X.
    wire [BUS_W-1:0] rdata_sup = sel_sup ? {8'hA1, reg_addr} : {BUS_W{1'bx}};
    wire [BUS_W-1:0] rdata_irq = sel_irq ? {8'hA2, reg_addr} : {BUS_W{1'bx}};
    wire [BUS_W-1:0] rdata_brg = sel_brg ? {8'hA3, reg_addr} : {BUS_W{1'bx}};
    wire [BUS_W-1:0] rdata_cfg = sel_cfg ? {8'hA4, reg_addr} : {BUS_W{1'bx}};
    wire [BUS_W-1:0] rdata_pin = sel_pin ? {8'hA5, reg_addr} : {BUS_W{1'bx}};
    wire [BUS_W-1:0] rdata_buf = sel_buf ? {8'hA6, reg_addr} : {BUS_W{1'bx}};
    wire [BUS_W-1:0] rdata_pm  = sel_pm  ? {8'hA7, reg_addr} : {BUS_W{1'bx}};

    wb_bus_decoder #(.BUS_W(BUS_W), .ADR_W(ADR_W)) dut (
        .clk(clk), .rst_n(rst_n), .wb_cyc_i(wb_cyc_i), .wb_stb_i(wb_stb_i), .wb_we_i(wb_we_i),
        .wb_adr_i(wb_adr_i), .wb_dat_i(wb_dat_i), .wb_dat_o(wb_dat_o), .wb_ack_o(wb_ack_o),
        .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata),
        .sel_sup(sel_sup), .sel_irq(sel_irq), .sel_brg(sel_brg), .sel_cfg(sel_cfg),
        .sel_pin(sel_pin), .sel_buf(sel_buf), .sel_pm(sel_pm),
        .rdata_sup(rdata_sup), .rdata_irq(rdata_irq), .rdata_brg(rdata_brg),
        .rdata_cfg(rdata_cfg), .rdata_pin(rdata_pin), .rdata_buf(rdata_buf), .rdata_pm(rdata_pm));

    // expected tag (1..7) for an address, 0 if unmapped
    function [3:0] blk;
        input [31:0] a;
        begin
            if      (a <= 32'h00F) blk = 1;
            else if (a >= 32'h010 && a <= 32'h01F) blk = 2;
            else if (a >= 32'h020 && a <= 32'h02F) blk = 3;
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

    //---------------- global monitors
    wire [6:0] sels = {sel_pm, sel_buf, sel_pin, sel_cfg, sel_brg, sel_irq, sel_sup};
    integer n_sel_tot = 0, n_ack_tot = 0;
    integer bad_ack_norq = 0, bad_multi = 0, bad_ack_wide = 0, bad_x = 0, bad_sel_ack = 0;
    reg prev_access = 0, prev_ack = 0;
    integer ns;
    always @(posedge clk) if (rst_n) begin
        ns = sels[0] + sels[1] + sels[2] + sels[3] + sels[4] + sels[5] + sels[6];
        if (ns > 1) bad_multi = bad_multi + 1;
        if (ns > 0 && wb_ack_o) bad_sel_ack = bad_sel_ack + 1;
        n_sel_tot = n_sel_tot + ns;
        if (wb_ack_o) n_ack_tot = n_ack_tot + 1;
        // an ack must always be preceded one cycle earlier by cyc&stb with no ack
        if (wb_ack_o && !prev_access) bad_ack_norq = bad_ack_norq + 1;
        if (wb_ack_o && prev_ack) bad_ack_wide = bad_ack_wide + 1;
        if ((^wb_dat_o) === 1'bx || (^wb_ack_o) === 1'bx) bad_x = bad_x + 1;
        prev_access = wb_cyc_i & wb_stb_i & ~wb_ack_o;
        prev_ack = wb_ack_o;
    end

    integer seed;
    reg [BUS_W-1:0] rd;
    integer i, nsel0, nack0, lat, k;
    reg [31:0] a32;
    reg [ADR_W-1:0] ra;
    reg rw;

    // full-handshake access; drives 1 ns after the edge, releases after ack
    task xfer;
        input [ADR_W-1:0] a; input we; input [BUS_W-1:0] d;
        reg [31:0] aa;
        begin
            aa = a;
            nsel0 = n_sel_tot;
            wb_cyc_i = 1; wb_stb_i = 1; wb_we_i = we; wb_adr_i = a; wb_dat_i = d;
            lat = 0;
            @(posedge clk); lat = lat + 1;
            while (!wb_ack_o && lat < 8) begin @(posedge clk); lat = lat + 1; end
            rd = wb_dat_o;
            #1 wb_cyc_i = 0; wb_stb_i = 0; wb_we_i = 0;
            `CHECK(lat == 2, "ack exactly 2 cycles after request")
            if (blk(aa) == 0) begin
                `CHECK(n_sel_tot == nsel0, "unmapped: no sel")
                `CHECK(rd === {BUS_W{1'b0}}, "unmapped: read data exactly 0 (no X leak)")
            end else begin
                `CHECK(n_sel_tot == nsel0 + 1, "mapped: one sel")
                `CHECK(rd === {{(BUS_W-16){1'b0}}, 8'hA0 + {4'h0, blk(aa)}, boff(aa)},
                       "read data = addressed slave only")
            end
        end
    endtask

    initial begin
        if (!$value$plusargs("seed=%d", seed)) seed = 32'hBADF00D;
        $display("tb_wb_bus_decoder_corner seed=%0d ADR_W=%0d BUS_W=%0d", seed, ADR_W, BUS_W);
        #12; @(posedge clk); #1 rst_n = 1; repeat (2) @(posedge clk); #1;

        //---------- address sweep (all addresses up to 4096, random above), X on unselected slaves
        if (ADR_W <= 12) begin
            for (i = 0; i < (1 << ADR_W); i = i + 1) begin
                xfer(i[ADR_W-1:0], i[3], {BUS_W{1'b1}});
            end
        end else begin
            for (i = 0; i < 4096; i = i + 1) xfer(i[ADR_W-1:0], 1'b0, 0);
            for (i = 0; i < 3000; i = i + 1) begin
                ra = {$random(seed)};
                xfer(ra, 1'b0, 0);
            end
            // aliases of mapped blocks in high address bits must be unmapped
            for (k = 12; k < ADR_W && k < 31; k = k + 1) begin
                ra = 0; ra[k] = 1'b1;
                xfer(ra, 1'b0, 0);
                ra = 10'h035; ra[k] = 1'b1;
                xfer(ra, 1'b1, 16'hFFFF);
                ra = 10'h1FF; ra[k] = 1'b1;
                xfer(ra, 1'b0, 0);
            end
        end
        if (ADR_W >= 11) begin
            // explicit alias checks (bit 10 and above set on top of mapped addresses)
            ra = 0; ra[10] = 1'b1; xfer(ra, 1'b0, 0);
            ra = 10'h030; ra[10] = 1'b1; xfer(ra, 1'b1, 16'h1234);
            ra = 10'h100; ra[10] = 1'b1; xfer(ra, 1'b0, 0);
        end

        //---------- write data and we pass through for the whole width
        xfer(10'h031, 1'b1, {BUS_W{1'b1}});
        #1 `CHECK(reg_we === 1'b0 && reg_wdata === {BUS_W{1'b1}}, "write data/we follow wb inputs (we=0 after xfer release, data held)")

        //---------- single-cycle (non-held) request: sel once, ack once, correct data
        nsel0 = n_sel_tot; nack0 = n_ack_tot;
        @(negedge clk); wb_cyc_i = 1; wb_stb_i = 1; wb_adr_i = 10'h042; wb_we_i = 0;
        @(negedge clk); wb_cyc_i = 0; wb_stb_i = 0;          // dropped after exactly 1 cycle
        @(negedge clk);
        `CHECK(n_sel_tot == nsel0 + 1, "1-cycle request: exactly one sel")
        `CHECK(n_ack_tot == nack0 + 1, "1-cycle request: exactly one ack")
        `CHECK(wb_dat_o === {{(BUS_W-16){1'b0}}, 16'hA412}, "1-cycle request: data captured")
        repeat (3) @(negedge clk);
        `CHECK(n_ack_tot == nack0 + 1, "no stray ack afterwards")

        //---------- request aborted (cyc dropped) during the ack cycle, new request next cycle
        nsel0 = n_sel_tot;
        @(negedge clk); wb_cyc_i = 1; wb_stb_i = 1; wb_adr_i = 10'h013; wb_we_i = 0;
        @(negedge clk); wb_cyc_i = 0; wb_stb_i = 0;          // ack cycle, master already dropped
        @(negedge clk); wb_cyc_i = 1; wb_stb_i = 1; wb_adr_i = 10'h064;
        @(negedge clk); wb_cyc_i = 0; wb_stb_i = 0;
        repeat (2) @(negedge clk);
        `CHECK(n_sel_tot == nsel0 + 2, "two 1-cycle requests 2 cycles apart: 2 sels")
        `CHECK(wb_dat_o === {{(BUS_W-16){1'b0}}, 16'hA604}, "second request data")

        //---------- request starting in the very cycle after ack (earliest legal back-to-back)
        nsel0 = n_sel_tot;
        @(negedge clk); wb_cyc_i = 1; wb_stb_i = 1; wb_adr_i = 10'h001; wb_we_i = 0;
        @(negedge clk);                                       // ack cycle: still held
        wb_adr_i = 10'h002;                                   // master changes to the next request
        @(negedge clk);                                       // next cycle: ack low, new access
        `CHECK(wb_ack_o === 1'b0, "ack low in the cycle after ack")
        `CHECK(sel_sup === 1'b1 && reg_addr === 8'h02, "next request accepted in the cycle after ack")
        @(posedge clk); #1 wb_cyc_i = 0; wb_stb_i = 0;
        repeat (3) @(negedge clk);
        `CHECK(wb_dat_o === {{(BUS_W-16){1'b0}}, 16'hA102}, "data of back-to-back second request")

        //---------- address and we changing while waiting for ack must not affect captured data
        @(negedge clk); wb_cyc_i = 1; wb_stb_i = 1; wb_adr_i = 10'h0F0; wb_we_i = 0;   // unmapped
        @(negedge clk); wb_adr_i = 10'h031; wb_we_i = 1;
        #1;
        `CHECK(wb_ack_o === 1'b1 && wb_dat_o === 0, "unmapped data stays 0 while address changes in ack cycle")
        `CHECK(sels === 7'b0, "no sel in ack cycle after address change")
        @(negedge clk); wb_cyc_i = 0; wb_stb_i = 0; wb_we_i = 0;
        repeat (2) @(negedge clk);

        //---------- reset in the access cycle: ack and data cleared, no ack after release
        @(negedge clk); wb_cyc_i = 1; wb_stb_i = 1; wb_adr_i = 10'h031; wb_we_i = 0;
        #2 rst_n = 0; #1;
        @(posedge clk); #1;
        `CHECK(wb_ack_o === 1'b0 && wb_dat_o === 0, "reset during access cycle: no ack, data 0")
        wb_cyc_i = 0; wb_stb_i = 0;
        @(posedge clk); #1 rst_n = 1;
        repeat (3) @(posedge clk); #1;
        `CHECK(wb_ack_o === 1'b0, "no ack after reset release without a request")

        //---------- random mix of gaps / held / single-cycle requests, X-clean, no stray acks
        for (i = 0; i < 1000; i = i + 1) begin
            ra = {$random(seed)};
            case ({$random(seed)} % 4)
                0: ra = 10'h100 + ({$random(seed)} % 256);
                1: ra = {$random(seed)} % 128;
                default: ;
            endcase
            rw = $random(seed);
            if ({$random(seed)} % 3 == 0) begin wb_cyc_i = 0; wb_stb_i = 0; repeat ({$random(seed)} % 4) @(posedge clk); #1; end
            xfer(ra, rw, $random(seed));
        end

        repeat (3) @(posedge clk); #1;
        `CHECK(bad_ack_norq == 0, "ack only ever follows a request")
        `CHECK(bad_multi == 0, "never more than one sel")
        `CHECK(bad_sel_ack == 0, "no sel during ack")
        `CHECK(bad_ack_wide == 0, "ack 1 cycle wide")
        `CHECK(bad_x == 0, "wb_dat_o/ack never X after reset")
        `TB_SUMMARY
        $finish;
    end
    initial begin
        #50000000;
        `CHECK(1'b0, "testbench timeout") `TB_SUMMARY
        $finish;
    end
endmodule
