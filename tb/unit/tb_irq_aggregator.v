`timescale 1ns/1ps
// Unit test for irq_aggregator: sticky set, W1C, enable, IRQ_ID priority, IRQ_PEND, irq level,
// set-vs-clear race (set wins), levels held on src_set, reset values, random vs. model.
module tb_irq_aggregator;
  integer errors = 0;
  integer seed = 32'h1A9F0007;
  `include "tb_utils.vh"

  reg         clk = 0, rst_n = 0;
  reg         reg_sel = 0, reg_we = 0;
  reg  [7:0]  reg_addr = 0;
  reg  [15:0] reg_wdata = 0;
  wire [15:0] reg_rdata;
  reg  [15:0] src_set = 0;
  wire        irq;
  wire [15:0] status;

  irq_aggregator #(.BUS_W(16), .N_SRC(16)) dut (
    .clk(clk), .rst_n(rst_n), .reg_sel(reg_sel), .reg_we(reg_we), .reg_addr(reg_addr),
    .reg_wdata(reg_wdata), .reg_rdata(reg_rdata), .src_set(src_set), .irq(irq), .status(status));

  // second instance with narrower N_SRC / wider bus
  reg  [7:0]  src_set8 = 0;
  wire        irq8;
  wire [7:0]  status8;
  wire [31:0] rdata8;
  reg  [31:0] wdata8 = 0;
  irq_aggregator #(.BUS_W(32), .N_SRC(8)) dut8 (
    .clk(clk), .rst_n(rst_n), .reg_sel(reg_sel), .reg_we(reg_we), .reg_addr(reg_addr),
    .reg_wdata(wdata8), .reg_rdata(rdata8), .src_set(src_set8), .irq(irq8), .status(status8));

  always #5 clk = ~clk;

  // ---- bus tasks: drive 1 ns after the edge, sample combinational read data before the next edge
  task wr(input [7:0] a, input [15:0] d);
    begin
      @(posedge clk); #1; reg_sel = 1; reg_we = 1; reg_addr = a; reg_wdata = d; wdata8 = d;
      @(posedge clk); #1; reg_sel = 0; reg_we = 0;
    end
  endtask
  task rd(input [7:0] a, output [15:0] d);
    begin
      @(posedge clk); #1; reg_sel = 1; reg_we = 0; reg_addr = a;
      #2; d = reg_rdata;
      @(posedge clk); #1; reg_sel = 0;
    end
  endtask

  // ---- reference model (updated at the posedge from the stable inputs)
  reg [15:0] m_st = 0, m_en = 0;
  wire       m_wrst = reg_sel & reg_we & (reg_addr == 0);
  wire       m_wren = reg_sel & reg_we & (reg_addr == 1);
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin m_st = 0; m_en = 0; end
    else begin
      m_st = (m_st & ~(m_wrst ? reg_wdata : 16'h0)) | src_set;
      if (m_wren) m_en = reg_wdata;
    end
  end
  reg [3:0] m_id; reg m_v; integer j;
  always @* begin
    m_id = 0; m_v = 0;
    for (j = 15; j >= 0; j = j - 1) if (m_st[j] & m_en[j]) begin m_id = j; m_v = 1; end
  end

  reg checking = 0;
  always @(negedge clk) if (checking) begin
    `CHECK(status === m_st, "status matches model")
    `CHECK(irq === (|(m_st & m_en)), "irq == |(status&enable)")
  end

  reg [15:0] v;
  integer i, k, r;
  reg [15:0] w;
  initial begin
    if ($value$plusargs("seed=%d", seed)) ;
    $display("tb_irq_aggregator seed=%0d", seed);
    #12 rst_n = 1;
    @(posedge clk); #1;
    // ---- reset values
    `CHECK(status === 16'h0 && irq === 1'b0, "reset: status 0, irq 0")
    rd(8'h0, v); `CHECK(v === 16'h0000, "reset IRQ_STATUS = 0")
    rd(8'h1, v); `CHECK(v === 16'h0000, "reset IRQ_ENABLE = 0")
    rd(8'h2, v); `CHECK(v === 16'h0000, "reset IRQ_ID = 0 (not valid)")
    rd(8'h3, v); `CHECK(v === 16'h0000, "reset IRQ_PEND = 0")
    checking = 1;

    // ---- single-cycle pulse on every source sets exactly that sticky bit, no irq (disabled)
    for (i = 0; i < 16; i = i + 1) begin
      @(posedge clk); #1; src_set = 16'h1 << i;
      @(posedge clk); #1; src_set = 0;
      #1;
      `CHECK(status === (16'h1 << i), "pulse sets its sticky bit")
      `CHECK(irq === 1'b0, "no irq while disabled")
      rd(8'h0, v); `CHECK(v === (16'h1 << i), "IRQ_STATUS reads sticky bit")
      rd(8'h3, v); `CHECK(v === 16'h0, "IRQ_PEND 0 while disabled")
      rd(8'h2, v); `CHECK(v === 16'h0, "IRQ_ID invalid while disabled")
      // sticky: stays after pulse gone
      repeat (3) @(posedge clk); #1;
      `CHECK(status === (16'h1 << i), "bit is sticky")
      // clear with W1C of OTHER bits keeps it
      wr(8'h0, ~(16'h1 << i));
      `CHECK(status === (16'h1 << i), "W1C of other bits keeps it")
      // write-0 does nothing; write-1 clears
      wr(8'h0, 16'h0);
      `CHECK(status === (16'h1 << i), "W1C with zeros keeps it")
      wr(8'h0, 16'h1 << i);
      `CHECK(status === 16'h0, "W1C clears it")
    end

    // ---- enable + irq + ID + PEND for every single source
    wr(8'h1, 16'hFFFF);
    rd(8'h1, v); `CHECK(v === 16'hFFFF, "IRQ_ENABLE readback")
    for (i = 0; i < 16; i = i + 1) begin
      @(posedge clk); #1; src_set = 16'h1 << i;
      @(posedge clk); #1; src_set = 0; #1;
      `CHECK(irq === 1'b1, "irq asserted when pending & enabled")
      rd(8'h2, v); `CHECK(v === (16'h8000 | i), "IRQ_ID = source index, valid")
      rd(8'h3, v); `CHECK(v === (16'h1 << i), "IRQ_PEND = status & enable")
      wr(8'h0, 16'hFFFF);
      `CHECK(irq === 1'b0 && status === 0, "irq drops after W1C")
    end

    // ---- priority: lowest pending&enabled wins, masks respected
    @(posedge clk); #1; src_set = 16'b1010_0100_1000_0000; // bits 7, 10, 13, 15
    @(posedge clk); #1; src_set = 0;
    rd(8'h2, v); `CHECK(v === (16'h8000 | 7), "priority: lowest of {7,10,13,15} is 7")
    wr(8'h1, 16'b1010_0100_0000_0000);  // enable 10,13,15 only
    rd(8'h2, v); `CHECK(v === (16'h8000 | 10), "priority ignores disabled bit 7")
    rd(8'h3, v); `CHECK(v === 16'b1010_0100_0000_0000, "PEND masks disabled")
    rd(8'h0, v); `CHECK(v === 16'b1010_0100_1000_0000, "STATUS shows disabled pending")
    wr(8'h0, 16'h0400); // clear 10
    rd(8'h2, v); `CHECK(v === (16'h8000 | 13), "after clearing 10 -> 13")
    wr(8'h1, 16'b0010_0000_0000_0000);
    wr(8'h0, 16'h2000);
    rd(8'h2, v); `CHECK(v === 16'h0000, "nothing pending&enabled -> invalid, id 0")
    `CHECK(irq === 1'b0, "irq low: remaining pending bits disabled")
    wr(8'h1, 16'hFFFF);
    `CHECK(irq === 1'b1, "enabling pending bits raises irq")
    wr(8'h1, 16'h0000);
    `CHECK(irq === 1'b0, "disabling drops irq")
    wr(8'h0, 16'hFFFF);

    // ---- race: set and W1C of the same bit in the same cycle -> set wins
    wr(8'h1, 16'hFFFF);
    @(posedge clk); #1; src_set = 16'h0010;
    @(posedge clk); #1; src_set = 0;
    `CHECK(status === 16'h0010, "bit 4 pending")
    @(posedge clk); #1;
    reg_sel = 1; reg_we = 1; reg_addr = 0; reg_wdata = 16'h0030; wdata8 = 16'h0030; src_set = 16'h0010;  // clear 4,5 while setting 4
    @(posedge clk); #1; reg_sel = 0; reg_we = 0; src_set = 0;
    `CHECK(status === 16'h0010, "set wins over W1C (bit 4 stays, bit 5 clear)")
    // level held high across a W1C: stays set
    @(posedge clk); #1; src_set = 16'h0100;
    wr(8'h0, 16'h0100);
    `CHECK(status[8] === 1'b1, "level source re-sets after W1C every cycle")
    @(posedge clk); #1; src_set = 0;
    wr(8'h0, 16'hFFFF);
    `CHECK(status === 16'h0, "cleared once source released")

    // ---- writes to read-only / unmapped offsets are ignored, reads return 0
    wr(8'h1, 16'h00F0);
    wr(8'h2, 16'hFFFF);
    wr(8'h3, 16'hFFFF);
    wr(8'h4, 16'hFFFF);
    rd(8'h1, v); `CHECK(v === 16'h00F0, "RO writes ignored, enable intact")
    rd(8'h4, v); `CHECK(v === 16'h0, "unmapped offset reads 0")
    rd(8'hFF, v); `CHECK(v === 16'h0, "unmapped offset 0xFF reads 0")
    // reg_rdata gated by reg_sel
    @(posedge clk); #1; reg_sel = 0; reg_addr = 1; #1;
    `CHECK(reg_rdata === 16'h0, "reg_rdata is 0 without reg_sel")
    // read has no side effect
    @(posedge clk); #1; src_set = 16'h0020; @(posedge clk); #1; src_set = 0;
    rd(8'h0, v); rd(8'h0, v); `CHECK(v === 16'h0020, "reads do not clear")
    wr(8'h0, 16'hFFFF); wr(8'h1, 16'h0);

    // ---- random: compare status/irq each cycle (model) and reads
    for (r = 0; r < 6000; r = r + 1) begin
      @(posedge clk); #1;
      // sparse random sources, sometimes held
      src_set = (($random(seed) & 7) == 0) ? ($random(seed) & $random(seed) & $random(seed)) : 16'h0;
      k = $random(seed) & 7;
      reg_sel = 0; reg_we = 0;
      if (k < 3) begin
        reg_sel = 1; reg_we = (k != 2); reg_addr = (k == 2) ? ($random(seed) & 3) : ($random(seed) & 1);
        w = $random(seed); reg_wdata = w; wdata8 = w;
        if (k == 0) begin reg_addr = 0; end
        if (k == 1) begin reg_addr = 1; end
      end
      #2;
      if (reg_sel && !reg_we) begin
        case (reg_addr)
          0: `CHECK(reg_rdata === m_st, "rand rd STATUS")
          1: `CHECK(reg_rdata === m_en, "rand rd ENABLE")
          2: `CHECK(reg_rdata === {m_v, 11'b0, m_id}, "rand rd ID")
          3: `CHECK(reg_rdata === (m_st & m_en), "rand rd PEND")
        endcase
      end
    end
    @(posedge clk); #1; reg_sel = 0; src_set = 0;
    repeat (3) @(posedge clk);
    checking = 0;

    // ---- narrow instance sanity (N_SRC=8, BUS_W=32): shares the bus
    wr(8'h1, 16'h00FF);
    @(posedge clk); #1; src_set8 = 8'h40; src_set = 16'h0040; @(posedge clk); #1; src_set8 = 0; src_set = 0; #1;
    `CHECK(status8 === 8'h40 && irq8 === 1'b1, "N_SRC=8 instance sets/irqs")
    @(posedge clk); #1; reg_sel = 1; reg_we = 0; reg_addr = 2; #2;
    `CHECK(rdata8 === 32'h0000_8006, "N_SRC=8 IRQ_ID")
    @(posedge clk); #1; reg_sel = 0;

    // ---- async reset mid-run clears everything
    #2 rst_n = 0; #1;
    `CHECK(status === 16'h0 && irq === 1'b0, "async reset clears status")
    #5 rst_n = 1;
    @(posedge clk); #1;
    rd(8'h1, v); `CHECK(v === 16'h0, "enable cleared by reset")

    `TB_SUMMARY
    $finish;
  end
endmodule
