// -----------------------------------------------------------------------------
// Baud Rate Generator  (V4)
//
//   Fbaud   = Fclk / (16 * (2*BRGr + 1))      BRGr = 15-bit user value
//   Fx16    = Fclk / (2*BRGr + 1)             oversample rate (16x baud)
//
// Baud register : BUS_W bits = {BRGr[BUS_W-2:0], 1'b1}  (16 / 15 by default). The LSB is hard-wired to 1 and
//                 not writable, so the reference R = 2*BRGr + 1 is always odd.
// Counter       : BUS_W-bit, counts 0 .. R-1 and is compared against the reference.
//                 Terminal count 'tc' marks one x16 period; everything below
//                 is derived from it in the clk domain.
// x16_tick      : 1-clk strobe, once per x16 period (registered tc).  This is
//                 the functional oversample rate, e.g. for RX start-bit
//                 detection and mid-bit sampling.
// /16 or /4     : counts x16 periods.  BRGH=0: baud_clk = div_cnt[3] -> 8 high /
//                 8 low x16 periods (/16).  BRGH=1: baud_clk = div_cnt[1] -> 2
//                 high / 2 low (/4).  Both are an exact 50% duty and change only
//                 on clk posedges.  BRGH is latched while EN = 0.
// baud_tick     : 1-clk strobe, once per baud period, high in the first clk
//                 cycle of baud_clk's high phase.  It replaces a baud_clk
//                 posedge: consumers stay on clk and use it as an enable,
//                     always @(posedge clk) if (baud_tick) shreg <= ...;
//                 Every baud_tick coincides with an x16_tick.
// CPOL/CPHA     : sclk = baud_clk ^ CPOL; sample_en/shift_en strobes aligned to
//                 the sclk edges: CPHA=0 sample_en on the leading edge (first sclk edge leaving the
//                 CPOL idle level = baud_clk rising) and shift_en on the trailing edge; CPHA=1 the
//                 reverse.  CPOL and CPHA are latched while EN = 0.
// Differential  : baud_clk/baud_clk_n (and clk_x16/clk_x16_n when X16_PIN = 1).
//
// X16_PIN       : 0 (default) - no clk_x16 waveform is built; clk_x16 and
//                 clk_x16_n are tied low and the block is pure posedge logic.
//                 1 - debug build: a 50% duty clk_x16 is generated for pin-out /
//                 scope only.  R is odd, so a posedge flop 'a' is high for
//                 (R+1)/2 cycles; 'b' is 'a' re-sampled on the falling edge and
//                 clk_x16 = a & b is high for exactly R/2 cycles.  This adds two
//                 negedge flops and, for R = 1, gates clk directly.  Its rising
//                 edges lag baud_clk edges by 1/2 clk.
//
// Control register (bus_in[6:0]):
//   [0] EN   [1] CPOL   [2] CPHA   [3] x16 out en   [4] baud out en   [5] sclk out en
//   [6] BRGH (0: baud = x16/16, 1: baud = x16/4)
//   EN and the out enables act immediately; CPOL, CPHA and BRGH on the next
//   enable.
// Single clock domain: every flop in this block and in its consumers runs on
// clk.  clk_x16, baud_clk and sclk are placeholder outputs only (pin-out /
// observation, e.g. sclk to an SPI slave) and must NOT clock any logic;
// internal timing uses the x16_tick / baud_tick / sample_en / shift_en
// strobes.  The out enables gate only those placeholder outputs, never the
// strobes.  ctrl[3] has no effect when X16_PIN = 0.
// BRGr register: written from bus_in[BUS_W-2:0], read on bus_out[BUS_W-2:0].
//
// The new BRGr, CPOL, CPHA and BRGH are latched while EN = 0, so changes take
// effect on the next enable and can never disturb a running clock or a frame
// in progress.  The control register reads back the value as written, which
// may differ from the active CPOL/CPHA/BRGH until the next enable.
// Split data bus (V4): bus_in carries write data, bus_out read data. bus_oe = 1 while a read
// is served; bus_out is 0 otherwise. Write has priority over read. There is no tri-state in
// this block; a system with a shared bus adds  assign bus = bus_oe ? bus_out : {BUS_W{1'bz}};
// wr_baud and wr_ctrl in the same cycle is a mis-operation: both writes are
// ignored and both registers keep their old values.
// -----------------------------------------------------------------------------
module baud_rate_gen #(
    parameter BUS_W   = 16,         // data bus width, >= 7 (control reg is 7 bits)
    parameter X16_PIN = 0           // 1: build the debug clk_x16 waveform
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire [BUS_W-1:0] bus_in,   // write data
    output wire [BUS_W-1:0] bus_out,  // read data, 0 when bus_oe = 0
    output wire        bus_oe,       // a register read is being served
    input  wire        wr_baud,
    input  wire        rd_baud,
    input  wire        wr_ctrl,
    input  wire        rd_ctrl,

    output wire        clk_x16,      // placeholder only (X16_PIN = 1), else 0
    output wire        clk_x16_n,
    output reg         x16_tick,     // 1-clk strobe per x16 period
    output wire        baud_clk,     // placeholder only, do not clock logic
    output wire        baud_clk_n,
    output reg         baud_tick,    // 1-clk strobe per baud period (baud_clk posedge substitute)
    output wire        sclk,         // baud_clk with CPOL, idles at CPOL
                                     // Sample and shift flags associated with CPHA for SPI related stuff
    output reg         sample_en,    // 1-clk strobes aligned to sclk edges
    output reg         shift_en
);
    // BRGr is one bit narrower than the bus; the baud register is
    // {BRGr, 1'b1}, i.e. BUS_W bits wide, and the counter matches that width.
    localparam BRG_W = BUS_W - 1;

    // simulation-only parameter check (not synthesised)
`ifndef SYNTHESIS
    initial if (BUS_W < 7) begin
        $display("baud_rate_gen: BUS_W must be >= 7");
        $finish;
    end
`endif

    // ---------------- control register ----------------
    // A write with both wr_baud and wr_ctrl high is ambiguous: neither
    // register knows the word was meant for it, so both writes are dropped.
    wire wr_baud_ok = wr_baud & ~wr_ctrl;
    wire wr_ctrl_ok = wr_ctrl & ~wr_baud;

    reg [6:0] ctrl_reg;
    wire       en     = ctrl_reg[0];
    wire [2:0] out_en = ctrl_reg[5:3];

    always @(posedge clk or negedge rst_n)
        if (!rst_n)          ctrl_reg <= 7'd0;
        else if (wr_ctrl_ok) ctrl_reg <= bus_in[6:0];

    // CPOL, CPHA and BRGH, latched while EN = 0 (takes the value being
    // written, so they may be written in the same access that sets EN).
    // Changing them while running would swap the sample/shift strobes or the
    // divide ratio mid-frame.
    reg cpol, cpha, brgh;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            cpol <= 1'b0;
            cpha <= 1'b0;
            brgh <= 1'b0;
        end else if (!en) begin
            cpol <= wr_ctrl_ok ? bus_in[1] : ctrl_reg[1];
            cpha <= wr_ctrl_ok ? bus_in[2] : ctrl_reg[2];
            brgh <= wr_ctrl_ok ? bus_in[6] : ctrl_reg[6];
        end

    // ---------------- baud register ----------------
    reg [BRG_W-1:0] brgr_user;       // BRGr as written
    reg [BRG_W-1:0] brgr_active;     // copy in use while EN = 1

    always @(posedge clk or negedge rst_n)
        if (!rst_n)          brgr_user <= {BRG_W{1'b0}};
        else if (wr_baud_ok) brgr_user <= bus_in[BRG_W-1:0];

    always @(posedge clk or negedge rst_n)
        if (!rst_n)   brgr_active <= {BRG_W{1'b0}};
        else if (!en) brgr_active <= brgr_user;

    // ---------------- register read ----------------
    wire any_wr  = wr_baud | wr_ctrl;
    wire oe_baud = rd_baud & ~any_wr;
    wire oe_ctrl = rd_ctrl & ~any_wr & ~rd_baud;     // baud wins if both read

    wire [BUS_W-1:0] baud_rd = {1'b0, brgr_user};
    wire [BUS_W-1:0] ctrl_rd = {{(BUS_W-7){1'b0}}, ctrl_reg};

    assign bus_oe  = oe_baud | oe_ctrl;
    assign bus_out = oe_baud ? baud_rd :
                     oe_ctrl ? ctrl_rd : {BUS_W{1'b0}};

    // ---------------- counter + comparator ----------------
    // terminal count : cnt == R-1 == {BRGr,0}
    reg  [BUS_W-1:0] cnt;
    wire        tc       = (cnt == {brgr_active, 1'b0});

    always @(posedge clk or negedge rst_n)
        if (!rst_n)          cnt <= {BUS_W{1'b0}};
        else if (!en || tc)  cnt <= {BUS_W{1'b0}};
        else                 cnt <= cnt + 1'b1;

    // ---------------- x16 tick ----------------
    // Registered like baud_tick, so the two strobes stay cycle-aligned.
    always @(posedge clk or negedge rst_n)
        if (!rst_n) x16_tick <= 1'b0;
        else        x16_tick <= en & tc;

    // ---------------- optional 50% duty x16 pin (debug) ----------------
    generate if (X16_PIN) begin : g_x16_pin
        // high-phase end : cnt == (R-1)/2 == BRGr   (a is high for BRGr+1 cycles)
        wire hi_end = (cnt == {1'b0, brgr_active});
        wire bypass = (brgr_active == {BRG_W{1'b0}});   // R = 1 -> divide by 1

        reg a;                                  // posedge phase
        always @(posedge clk or negedge rst_n)
            if (!rst_n)      a <= 1'b0;
            else if (!en)    a <= 1'b0;
            else if (tc)     a <= 1'b1;
            else if (hi_end) a <= 1'b0;

        reg b;                                  // same signal, half a clock later
        always @(negedge clk or negedge rst_n)
            if (!rst_n) b <= 1'b0;
            else        b <= a;

        reg en_n;                               // EN re-timed to the falling edge
        always @(negedge clk or negedge rst_n)  // (clean gating of clk in bypass)
            if (!rst_n) en_n <= 1'b0;
            else        en_n <= en;

        wire q = bypass ? (clk & en_n) : (a & b);

        wire x16_on = out_en[0] & en;
        assign clk_x16   = x16_on ? q  : 1'b0;
        assign clk_x16_n = x16_on ? ~q : 1'b0;
        
    end else begin : g_no_x16_pin
        assign clk_x16   = 1'b0;
        assign clk_x16_n = 1'b0;
    end endgenerate

    // ---------------- /16 divider ----------------
    // One count per x16 period, on the tc edge.
    reg [3:0] div_cnt;
    always @(posedge clk or negedge rst_n)
        if (!rst_n)      div_cnt <= 4'd0;
        else if (!en)    div_cnt <= 4'd0;
        else if (tc)     div_cnt <= div_cnt + 4'd1;

    wire baud_raw = brgh ? div_cnt[1] : div_cnt[3];
    wire baud_on  = out_en[1] & en;
    assign baud_clk   = baud_on ? baud_raw  : 1'b0;
    assign baud_clk_n = baud_on ? ~baud_raw : 1'b0;

    // ---------------- CPOL / CPHA routing ----------------
    wire rise     = en & tc & (brgh ? (div_cnt[1:0] == 2'd1) : (div_cnt == 4'd7));   // baud 0 -> 1
    wire fall     = en & tc & (brgh ? (div_cnt[1:0] == 2'd3) : (div_cnt == 4'd15));  // baud 1 -> 0
    // sclk = baud_raw ^ CPOL idles at CPOL, so its first edge after idle (the LEADING edge)
    // always coincides with baud_raw rising and the TRAILING edge (back to idle) with
    // baud_raw falling, for both CPOL values.
    wire leading  = rise;
    wire trailing = fall;

    // ---------------- baud tick ----------------
    // 'rise' is true on the clk edge where baud_clk goes 0 -> 1; registering it
    // gives a glitch-free 1-clk strobe coincident with baud_clk's first high
    // cycle.  Independent of out_en[1] so it runs even with baud_clk off-pin.
    always @(posedge clk or negedge rst_n)
        if (!rst_n) baud_tick <= 1'b0;
        else        baud_tick <= rise;

    assign sclk = (en & out_en[2]) ? (baud_raw ^ cpol) : cpol;

    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            sample_en <= 1'b0;
            shift_en  <= 1'b0;
        end else begin
            sample_en <= cpha ? trailing : leading;
            shift_en  <= cpha ? leading  : trailing;
        end
endmodule
