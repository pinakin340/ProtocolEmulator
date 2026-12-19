`timescale 1ns/1ps
//==============================================================================
// protocol_emulator_top - Protocol Emulator ASIC top level (spec PE-ARCH-001 s.3, s.11)
//
// Purpose : integrates the Wishbone host decoder, supervisor, IRQ aggregator, baud
//           rate generator, config regs, program memory, step decoder (engine),
//           Tx/Rx framers, CRC unit, message buffer, Clk_out / CS arbiters and the
//           pin mux into one programmable protocol engine.
//
// Parameters (spec 3.1) : BUS_W, ADR_W, PM_AW, BUF_AW, N_PADS, N_CS, PM_INIT, X16_PIN
//
// Ports   : clk                        system clock (single clock domain)
//           rst_n                      async active-low reset (synchronised in the supervisor)
//           wb_cyc_i/wb_stb_i/wb_we_i/wb_adr_i/wb_dat_i   Wishbone B4 classic slave
//           wb_dat_o/wb_ack_o          read data / ack (one wait state per access)
//           irq                        level interrupt = |(IRQ_STATUS & IRQ_ENABLE)
//           pad_out/pad_oe/pad_in      pad drive value / output enable / asynchronous input
//           rst_n_sync_o               synchronised reset, for logic around this block (bridge)
//           eng_running_o, eng_fault_o engine state, for status pins
//
// Timing / integration notes
//   * rst_n -> system_supervisor -> rst_n_sync feeds every other block. soft_rst
//     (= ~SUP_CTRL.GEN) feeds engine, framers, CRC unit and message buffer.
//   * Register bus: every slave sees reg_sel (1-cycle strobe), reg_we, reg_addr,
//     reg_wdata and returns reg_rdata combinationally; wb_bus_decoder muxes them.
//   * BRG V4 has split read / write data ports, so the design has no internal tri-state net.
//   * Program memory host window: word n at 0x100+n. Only PM_DEPTH = 2**PM_AW words
//     exist: host accesses above PM_DEPTH-1 read 0 and writes are ignored (no alias).
//   * The pin mux output L2 replaces the framer CLK line after the Clk_out arbiter.
//     CS line L3 of the framer feeds the CS arbiter only (pin_mux L3 input is not used
//     by any pad function, it is passed through for completeness).
//   * auto-RX (LINE[10]): rx_framer is armed by itself (auto_en) with the FMT1 profile,
//     async mode, crc_en = 0. Received words are pushed into the RX buffer directly.
//     Else the engine's rx_* fields are used and auto_en = 0.
//     Clearing LINE.auto_rx (host write or CTL AUTORX_OFF): rx_framer cancels an auto-arm
//     that is still hunting (busy drops, no done); a frame in progress completes, is
//     pushed (rx_framer word_auto) and is not re-armed.
//   * IRQ source order (spec 8.3): 0 halt, 1-4 engine IRQ0-3, 5 tx_became_empty,
//     6 rx_became_nonempty, 7 rx_overrun, 8 parity, 9 frame, 10 stuff, 11 crc_err,
//     12 arb_lost, 13 timeout, 14 fault, 15 tx_overflow.
//   * auto-RX / engine collisions: one RX push per cycle. If the engine pushes in the cycle an
//     auto-armed frame completes, the auto word is dropped and RX_OVERRUN is raised.
//     FMT1 stop_bits = 3 (reserved) is clamped to 2 on the auto-RX path, as for XF frames.
//   * The CRC result handed to the Tx framer (crc_word) is registered once (timing).
//   * Requirement: BUS_W >= 16.
//==============================================================================
module protocol_emulator_top #(
    parameter BUS_W   = 16,
    parameter ADR_W   = 10,
    parameter PM_AW   = 7,
    parameter BUF_AW  = 4,
    parameter N_PADS  = 12,
    parameter N_CS    = 7,
    parameter PM_INIT = "",
    parameter X16_PIN = 0
) (
    input  wire                 clk,
    input  wire                 rst_n,
    // Wishbone B4 classic slave
    input  wire                 wb_cyc_i,
    input  wire                 wb_stb_i,
    input  wire                 wb_we_i,
    input  wire [ADR_W-1:0]     wb_adr_i,
    input  wire [BUS_W-1:0]     wb_dat_i,
    output wire [BUS_W-1:0]     wb_dat_o,
    output wire                 wb_ack_o,
    output wire                 irq,
    // pads
    output wire [N_PADS-1:0]    pad_out,
    output wire [N_PADS-1:0]    pad_oe,
    input  wire [N_PADS-1:0]    pad_in,
    // status
    output wire                 rst_n_sync_o,
    output wire                 eng_running_o,
    output wire                 eng_fault_o
);

    localparam N_SRC = 16;

    //--------------------------------------------------------------------------
    // register bus
    //--------------------------------------------------------------------------
    wire                 reg_we;
    wire [7:0]           reg_addr;
    wire [BUS_W-1:0]     reg_wdata;
    wire sel_sup, sel_irq, sel_brg, sel_cfg, sel_pin, sel_buf, sel_pm;
    wire [BUS_W-1:0] rdata_sup, rdata_irq, rdata_brg, rdata_cfg, rdata_pin, rdata_buf, rdata_pm;

    wire rst_n_sync;

    wb_bus_decoder #(.BUS_W(BUS_W), .ADR_W(ADR_W), .PM_AW(PM_AW)) u_wb (
        .clk(clk), .rst_n(rst_n_sync),
        .wb_cyc_i(wb_cyc_i), .wb_stb_i(wb_stb_i), .wb_we_i(wb_we_i),
        .wb_adr_i(wb_adr_i), .wb_dat_i(wb_dat_i),
        .wb_dat_o(wb_dat_o), .wb_ack_o(wb_ack_o),
        .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata),
        .sel_sup(sel_sup), .sel_irq(sel_irq), .sel_brg(sel_brg), .sel_cfg(sel_cfg),
        .sel_pin(sel_pin), .sel_buf(sel_buf), .sel_pm(sel_pm),
        .rdata_sup(rdata_sup), .rdata_irq(rdata_irq), .rdata_brg(rdata_brg),
        .rdata_cfg(rdata_cfg), .rdata_pin(rdata_pin), .rdata_buf(rdata_buf),
        .rdata_pm(rdata_pm)
    );

    //--------------------------------------------------------------------------
    // supervisor
    //--------------------------------------------------------------------------
    wire soft_rst, run_start, halt_req, step;
    wire [PM_AW-1:0] start_pc;
    wire x_we, y_we;
    wire [BUS_W-1:0] xy_wdata;
    wire eng_running, eng_stalled, eng_fault;
    wire [PM_AW-1:0] eng_pc;
    wire [BUS_W-1:0] eng_x, eng_y;
    wire tx_idle, rx_busy;
    wire sup_flush_tx, sup_flush_rx, sup_abort;
    wire [N_SRC-1:0] irq_status;

    assign rst_n_sync_o  = rst_n_sync;
    assign eng_running_o = eng_running;
    assign eng_fault_o   = eng_fault;

    system_supervisor #(.BUS_W(BUS_W), .PM_AW(PM_AW), .N_SRC(N_SRC)) u_sup (
        .clk(clk), .rst_n(rst_n), .rst_n_sync(rst_n_sync),
        .reg_sel(sel_sup), .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata),
        .reg_rdata(rdata_sup),
        .soft_rst(soft_rst), .run_start(run_start), .halt_req(halt_req), .step(step),
        .start_pc(start_pc), .x_we(x_we), .y_we(y_we), .xy_wdata(xy_wdata),
        .eng_running(eng_running), .eng_stalled(eng_stalled), .eng_fault(eng_fault),
        .eng_pc(eng_pc), .eng_x(eng_x), .eng_y(eng_y),
        .tx_busy(~tx_idle), .rx_busy(rx_busy),
        .flush_tx(sup_flush_tx), .flush_rx(sup_flush_rx), .abort(sup_abort),
        .irq_status(irq_status)
    );

    //--------------------------------------------------------------------------
    // baud rate generator
    //--------------------------------------------------------------------------
    wire wr_baud = sel_brg &  reg_we & (reg_addr == 8'h00);
    wire wr_ctrl = sel_brg &  reg_we & (reg_addr == 8'h01);
    wire rd_baud = sel_brg & ~reg_we & (reg_addr == 8'h00);
    wire rd_ctrl = sel_brg & ~reg_we & (reg_addr == 8'h01);
    wire brg_oe_unused;

    wire x16_tick, baud_tick_unused, sample_en_unused, shift_en_unused;
    wire baud_clk, baud_clk_n, sclk, clk_x16, clk_x16_n;

    baud_rate_gen #(.BUS_W(BUS_W), .X16_PIN(X16_PIN)) u_brg (
        .clk(clk), .rst_n(rst_n_sync),
        .bus_in(reg_wdata), .bus_out(rdata_brg), .bus_oe(brg_oe_unused),
        .wr_baud(wr_baud), .rd_baud(rd_baud), .wr_ctrl(wr_ctrl), .rd_ctrl(rd_ctrl),
        .clk_x16(clk_x16), .clk_x16_n(clk_x16_n), .x16_tick(x16_tick),
        .baud_clk(baud_clk), .baud_clk_n(baud_clk_n), .baud_tick(baud_tick_unused),
        .sclk(sclk), .sample_en(sample_en_unused), .shift_en(shift_en_unused)
    );
    wire tick = x16_tick;

    //--------------------------------------------------------------------------
    // config registers
    //--------------------------------------------------------------------------
    wire eng_auto_rx_on, eng_auto_rx_off;
    wire [15:0] crc_val;
    wire [15:0] fmt0, fmt1, tim0, tim1, line, crc0_cfg, crc0_poly, crc0_init, crc0_xor, crc0_res,
                adr_r, rx_tmo, crc1_cfg, crc1_poly, crc1_init, crc1_xor, crc1_res;

    proto_cfg_regs #(.BUS_W(BUS_W)) u_cfg (
        .clk(clk), .rst_n(rst_n_sync),
        .reg_sel(sel_cfg), .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata),
        .reg_rdata(rdata_cfg),
        .auto_rx_on(eng_auto_rx_on), .auto_rx_off(eng_auto_rx_off), .crc_val(crc_val),
        .fmt0(fmt0), .fmt1(fmt1), .tim0(tim0), .tim1(tim1), .line(line),
        .crc0_cfg(crc0_cfg), .crc0_poly(crc0_poly), .crc0_init(crc0_init),
        .crc0_xor(crc0_xor), .crc0_res(crc0_res), .adr(adr_r), .rx_tmo(rx_tmo),
        .crc1_cfg(crc1_cfg), .crc1_poly(crc1_poly), .crc1_init(crc1_init),
        .crc1_xor(crc1_xor), .crc1_res(crc1_res)
    );

    // field extraction
    wire [4:0] cell_len_m1 = tim0[4:0];
    wire [4:0] dout_t      = tim0[9:5];
    wire [4:0] samp_t      = tim0[14:10];
    wire [4:0] cka_t       = tim1[4:0];
    wire [4:0] cki_t       = tim1[9:5];
    wire       ck_base     = tim1[10];
    wire       ck_en       = tim1[11];
    wire       stretch_en  = tim1[12];
    wire       nrzi_en     = line[0];
    wire [2:0] stuff_n     = line[3:1];
    wire       diff_en     = line[4];
    wire       se0_en      = line[5];
    wire       arb_en      = line[6];
    wire       maj_en      = line[7];
    wire       resync_en   = line[8];
    wire       rx_idle_lvl = line[9];
    wire       auto_rx     = line[10];

    //--------------------------------------------------------------------------
    // program memory (host port on sel_pm)
    //--------------------------------------------------------------------------
    wire [PM_AW-1:0]  pm_addr;
    wire [BUS_W-1:0]  pm_rdata_a;
    wire [15:0]       pm_rdata_b;
    // wb_bus_decoder only asserts sel_pm inside the 2**PM_AW-word window (no aliasing)
    wire pm_we      = sel_pm & reg_we;

    prog_mem #(.BUS_W(BUS_W), .PM_AW(PM_AW), .INIT_FILE(PM_INIT)) u_pm (
        .clk(clk), .we(pm_we), .waddr(reg_addr[PM_AW-1:0]), .wdata(reg_wdata),
        .raddr_a(pm_addr), .rdata_a(pm_rdata_a),
        .raddr_b(reg_addr[PM_AW-1:0]), .rdata_b(pm_rdata_b)
    );
    assign rdata_pm = (sel_pm & ~reg_we) ? {{(BUS_W-16){1'b0}}, pm_rdata_b}
                                         : {BUS_W{1'b0}};

    //--------------------------------------------------------------------------
    // CRC profile mux + unit
    //--------------------------------------------------------------------------
    wire crc_sel, crc_init, crc_ok;
    wire [15:0] crc_out;
    wire [15:0] crc_cfg_s   = crc_sel ? crc1_cfg  : crc0_cfg;
    wire [15:0] crc_poly_s  = crc_sel ? crc1_poly : crc0_poly;
    wire [15:0] crc_initv_s = crc_sel ? crc1_init : crc0_init;
    wire [15:0] crc_xor_s   = crc_sel ? crc1_xor  : crc0_xor;
    wire [15:0] crc_res_s   = crc_sel ? crc1_res  : crc0_res;
    wire [3:0]  crc_width_m1 = crc_cfg_s[3:0];
    wire        crc_reflect  = crc_cfg_s[4];

    wire tx_crc_valid, tx_crc_bit, rx_crc_valid, rx_crc_bit;
    wire crc_bit_valid = tx_crc_valid | rx_crc_valid;
    wire crc_bit_in    = tx_crc_valid ? tx_crc_bit : rx_crc_bit;

    // Timing: the CRC result is registered once before it reaches the Tx framer's crc_word input,
    // which cuts the path program memory -> crc profile select -> CRC width/mask -> frame load.
    // crc_word therefore follows the CRC register by 2 clk cycles (see tx_framer use_crc rule).
    reg [15:0] crc_word_q;
    always @(posedge clk or negedge rst_n_sync) begin
        if (!rst_n_sync) crc_word_q <= 16'h0000;
        else             crc_word_q <= crc_out;
    end

    crc_unit #(.BUS_W(BUS_W)) u_crc (
        .clk(clk), .rst_n(rst_n_sync), .soft_rst(soft_rst), .init(crc_init),
        .width_m1(crc_width_m1), .reflect(crc_reflect),
        .poly(crc_poly_s), .init_val(crc_initv_s), .xorout(crc_xor_s), .residue(crc_res_s),
        .bit_valid(crc_bit_valid), .bit_in(crc_bit_in),
        .crc(crc_val), .crc_out(crc_out), .crc_ok(crc_ok)
    );

    //--------------------------------------------------------------------------
    // engine
    //--------------------------------------------------------------------------
    wire eng_halt_pulse, eng_fault_pulse, eng_crc_err_pulse;
    wire [3:0] eng_irq_set;
    wire [3:0] irq_pending = irq_status[4:1];
    wire [15:0] pm_data = pm_rdata_a[15:0];
    wire [BUS_W-1:0] adr_x = adr_r;

    // tx framer command
    wire              e_tx_start;
    wire [BUS_W-1:0]  e_tx_data;
    wire [3:0]        e_tx_nbits_m1;
    wire              e_tx_lsb_first, e_tx_start_bit_en;
    wire [1:0]        e_tx_parity, e_tx_stop_bits;
    wire              e_tx_crc_en, e_tx_use_crc, e_tx_no_arb;
    wire              tx_ready, tx_arb_lost;
    wire              e_set_we, e_coding_reset;
    wire [3:0]        e_set_mask, e_set_lvl, e_set_oe;
    // rx command
    wire              e_rx_arm, e_rx_async, e_rx_pkt;
    wire [3:0]        e_rx_nbits_m1;
    wire              e_rx_lsb_first, e_rx_start_bit_en;
    wire [1:0]        e_rx_parity, e_rx_stop_bits;
    wire              e_rx_crc_en;
    wire              rx_done, rx_word_valid, rx_word_auto;
    wire [BUS_W-1:0]  rx_word;
    wire              rx_parity_err, rx_frame_err, rx_stuff_err, rx_timeout_err, rx_eop;
    // fifos
    wire              txf_empty, txf_pop, rxf_full, e_rxf_push;
    wire [BUS_W-1:0]  txf_data, e_rxf_data;
    wire              e_rx_flush, e_framer_abort;
    wire              rx_overrun_all;
    wire              buf_rx_overrun, buf_tx_became_empty, buf_rx_became_nonempty, buf_tx_overflow;
    // pins
    wire dat_in, aux_in, clk_in;
    wire [N_PADS-1:0] pad_in_sync;

    step_decoder #(.BUS_W(BUS_W), .PM_AW(PM_AW), .N_PADS(N_PADS)) u_eng (
        .clk(clk), .rst_n(rst_n_sync), .soft_rst(soft_rst), .tick(tick),
        .run_start(run_start), .halt_req(halt_req), .step(step), .start_pc(start_pc),
        .x_we(x_we), .y_we(y_we), .xy_wdata(xy_wdata),
        .running(eng_running), .stalled(eng_stalled), .fault(eng_fault), .pc(eng_pc),
        .x(eng_x), .y(eng_y),
        .halt_pulse(eng_halt_pulse), .fault_pulse(eng_fault_pulse),
        .crc_err_pulse(eng_crc_err_pulse), .irq_set(eng_irq_set),
        .irq_pending(irq_pending),
        .pm_addr(pm_addr), .pm_data(pm_data),
        .fmt0(fmt0), .fmt1(fmt1), .cell_len_m1(cell_len_m1), .adr(adr_x),
        .crc_width_m1(crc_width_m1), .crc_reflect(crc_reflect), .crc_ok(crc_ok),
        .tx_start(e_tx_start), .tx_data(e_tx_data), .tx_nbits_m1(e_tx_nbits_m1),
        .tx_lsb_first(e_tx_lsb_first), .tx_start_bit_en(e_tx_start_bit_en),
        .tx_parity(e_tx_parity), .tx_stop_bits(e_tx_stop_bits),
        .tx_crc_en(e_tx_crc_en), .tx_use_crc(e_tx_use_crc), .tx_no_arb(e_tx_no_arb),
        .tx_ready(tx_ready), .tx_idle(tx_idle), .tx_arb_lost(tx_arb_lost),
        .set_we(e_set_we), .set_mask(e_set_mask), .set_lvl(e_set_lvl), .set_oe(e_set_oe),
        .coding_reset(e_coding_reset),
        .rx_arm(e_rx_arm), .rx_async(e_rx_async), .rx_pkt(e_rx_pkt),
        .rx_nbits_m1(e_rx_nbits_m1), .rx_lsb_first(e_rx_lsb_first),
        .rx_start_bit_en(e_rx_start_bit_en), .rx_parity(e_rx_parity),
        .rx_stop_bits(e_rx_stop_bits), .rx_crc_en(e_rx_crc_en),
        .rx_busy(rx_busy), .rx_done(rx_done), .rx_word_valid(rx_word_valid), .rx_word(rx_word),
        .rx_parity_err(rx_parity_err), .rx_frame_err(rx_frame_err),
        .rx_stuff_err(rx_stuff_err), .rx_timeout_err(rx_timeout_err), .rx_eop(rx_eop),
        .rx_overrun(rx_overrun_all),
        .txf_empty(txf_empty), .txf_data(txf_data), .txf_pop(txf_pop),
        .rxf_full(rxf_full), .rxf_push(e_rxf_push), .rxf_data(e_rxf_data),
        .crc_init(crc_init), .crc_sel(crc_sel),
        .auto_rx_on(eng_auto_rx_on), .auto_rx_off(eng_auto_rx_off),
        .rx_flush(e_rx_flush), .framer_abort(e_framer_abort),
        .dat_in(dat_in), .pad_in(pad_in_sync)
    );

    wire framer_abort_all = e_framer_abort | sup_abort;

    //--------------------------------------------------------------------------
    // Tx framer
    //--------------------------------------------------------------------------
    wire [3:0] line_lvl, line_oe;
    wire tx_done_unused, tx_ready_unused_idle, samp_strobe;

    tx_framer #(.BUS_W(BUS_W)) u_txf (
        .clk(clk), .rst_n(rst_n_sync), .soft_rst(soft_rst), .tick(tick),
        .abort(framer_abort_all),
        .cell_len_m1(cell_len_m1), .dout_t(dout_t), .samp_t(samp_t),
        .cka_t(cka_t), .cki_t(cki_t),
        .ck_base(ck_base), .ck_en(ck_en), .stretch_en(stretch_en), .diff_en(diff_en),
        .nrzi_en(nrzi_en), .arb_en(arb_en), .no_arb(e_tx_no_arb), .stuff_n(stuff_n),
        .coding_reset(e_coding_reset),
        .start(e_tx_start), .data(e_tx_data), .nbits_m1(e_tx_nbits_m1),
        .lsb_first(e_tx_lsb_first), .start_bit_en(e_tx_start_bit_en),
        .parity(e_tx_parity), .stop_bits(e_tx_stop_bits),
        .crc_en(e_tx_crc_en), .use_crc(e_tx_use_crc), .crc_word(crc_word_q),
        .ready(tx_ready), .idle(tx_idle),
        .done(tx_done_unused), .samp_strobe(samp_strobe), .arb_lost(tx_arb_lost),
        .crc_valid(tx_crc_valid), .crc_bit(tx_crc_bit),
        .set_we(e_set_we), .set_mask(e_set_mask), .set_lvl(e_set_lvl), .set_oe(e_set_oe),
        .dat_in(dat_in), .clk_in(clk_in),
        .line_lvl(line_lvl), .line_oe(line_oe)
    );

    //--------------------------------------------------------------------------
    // Rx framer (auto-RX switches the per-frame profile to FMT1 / async)
    //--------------------------------------------------------------------------
    wire              r_async     = auto_rx ? 1'b1        : e_rx_async;
    wire              r_pkt       = auto_rx ? fmt1[11]    : e_rx_pkt;
    wire [3:0]        r_nbits_m1  = auto_rx ? fmt1[3:0]   : e_rx_nbits_m1;
    wire              r_lsb_first = auto_rx ? fmt1[4]     : e_rx_lsb_first;
    wire              r_start_en  = auto_rx ? fmt1[9]     : e_rx_start_bit_en;
    wire [1:0]        r_parity    = auto_rx ? fmt1[6:5]   : e_rx_parity;
    // stop_bits 3 is reserved: clamped to 2 exactly like the engine's XF profile path (step_decoder pf_stop)
    wire [1:0]        r_stop      = auto_rx ? ((fmt1[8:7] == 2'd3) ? 2'd2 : fmt1[8:7]) : e_rx_stop_bits;
    wire              r_crc_en    = auto_rx ? 1'b0        : e_rx_crc_en;

    rx_framer #(.BUS_W(BUS_W)) u_rxf (
        .clk(clk), .rst_n(rst_n_sync), .soft_rst(soft_rst), .tick(tick),
        .abort(framer_abort_all),
        .dat_in(dat_in), .aux_in(aux_in),
        .cell_len_m1(cell_len_m1), .samp_t(samp_t),
        .idle_lvl(rx_idle_lvl), .maj_en(maj_en), .resync_en(resync_en),
        .nrzi_en(nrzi_en), .se0_en(se0_en), .stuff_n(stuff_n), .timeout(rx_tmo),
        .coding_reset(e_coding_reset),
        .async_mode(r_async), .pkt_mode(r_pkt), .nbits_m1(r_nbits_m1),
        .lsb_first(r_lsb_first), .start_bit_en(r_start_en), .parity(r_parity),
        .stop_bits(r_stop), .crc_en(r_crc_en),
        .arm(e_rx_arm), .auto_en(auto_rx), .samp_strobe(samp_strobe),
        .busy(rx_busy), .done(rx_done), .word_valid(rx_word_valid), .word_auto(rx_word_auto),
        .word(rx_word),
        .parity_err(rx_parity_err), .frame_err(rx_frame_err), .stuff_err(rx_stuff_err),
        .timeout_err(rx_timeout_err), .eop(rx_eop),
        .crc_valid(rx_crc_valid), .crc_bit(rx_crc_bit)
    );

    //--------------------------------------------------------------------------
    // message buffer
    //--------------------------------------------------------------------------
    wire              buf_rx_push = e_rxf_push | rx_word_auto;   // word of an auto-armed frame (completes even after auto_rx cleared)
    wire [BUS_W-1:0]  buf_rx_data = e_rxf_push ? e_rxf_data : rx_word;
    // The RX region accepts one word per cycle. If the engine pushes (MOV PUSH / XF dd=0) in the
    // very cycle an auto-armed frame completes, the engine word wins and the auto word is lost;
    // that loss is reported like any other RX loss: RX_OVERRUN is pulsed (registered, the same
    // timing as the buffer's own rx_overrun pulse). Firmware should not push while auto_rx is on.
    wire              auto_collide = e_rxf_push & rx_word_auto;
    reg               auto_collide_q;
    always @(posedge clk or negedge rst_n_sync) begin
        if (!rst_n_sync)    auto_collide_q <= 1'b0;
        else if (soft_rst)  auto_collide_q <= 1'b0;
        else                auto_collide_q <= auto_collide;
    end
    assign            rx_overrun_all = buf_rx_overrun | auto_collide_q;
    wire              buf_tx_full_unused, buf_rx_empty_unused;
    wire [BUF_AW:0]   tx_count_unused, rx_count_unused;

    msg_buffer #(.BUS_W(BUS_W), .BUF_AW(BUF_AW)) u_buf (
        .clk(clk), .rst_n(rst_n_sync), .soft_rst(soft_rst),
        .reg_sel(sel_buf), .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata),
        .reg_rdata(rdata_buf),
        .flush_tx(sup_flush_tx), .flush_rx(sup_flush_rx | e_rx_flush),
        .eng_tx_pop(txf_pop), .eng_tx_data(txf_data), .tx_empty(txf_empty),
        .tx_full(buf_tx_full_unused),
        .eng_rx_push(buf_rx_push), .eng_rx_data(buf_rx_data), .rx_full(rxf_full),
        .rx_empty(buf_rx_empty_unused),
        .tx_count(tx_count_unused), .rx_count(rx_count_unused),
        .tx_became_empty(buf_tx_became_empty), .rx_became_nonempty(buf_rx_became_nonempty),
        .rx_overrun(buf_rx_overrun), .tx_overflow(buf_tx_overflow)
    );

    //--------------------------------------------------------------------------
    // IRQ aggregator
    //--------------------------------------------------------------------------
    wire [N_SRC-1:0] irq_src = {
        buf_tx_overflow,        // 15
        eng_fault_pulse,        // 14
        rx_timeout_err,         // 13
        tx_arb_lost,            // 12
        eng_crc_err_pulse,      // 11
        rx_stuff_err,           // 10
        rx_frame_err,           // 9
        rx_parity_err,          // 8
        rx_overrun_all,         // 7
        buf_rx_became_nonempty, // 6
        buf_tx_became_empty,    // 5
        eng_irq_set,            // 4:1
        eng_halt_pulse          // 0
    };

    irq_aggregator #(.BUS_W(BUS_W), .N_SRC(N_SRC)) u_irq (
        .clk(clk), .rst_n(rst_n_sync),
        .reg_sel(sel_irq), .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata),
        .reg_rdata(rdata_irq),
        .src_set(irq_src), .irq(irq), .status(irq_status)
    );

    //--------------------------------------------------------------------------
    // pin layer: clk_out / cs arbiters + pin mux
    //--------------------------------------------------------------------------
    wire [2:0] clk_src;
    wire [4:0] cs_cfg;
    wire       clk_lvl, clk_oe;
    wire [N_CS-1:0] cs_lvl, cs_oe;

    clk_out_arbiter #(.BUS_W(BUS_W)) u_cka (
        .clk_src(clk_src), .framer_clk_lvl(line_lvl[2]), .framer_clk_oe(line_oe[2]),
        .baud_clk(baud_clk), .baud_clk_n(baud_clk_n), .sclk(sclk),
        .clk_x16(clk_x16), .clk_x16_n(clk_x16_n),
        .clk_lvl(clk_lvl), .clk_oe(clk_oe)
    );

    cs_arbiter #(.BUS_W(BUS_W), .N_CS(N_CS)) u_csa (
        .cs_cfg(cs_cfg), .x_sel(eng_x[2:0]),
        .cs_assert(line_lvl[3]), .cs_drive(line_oe[3]),
        .cs_lvl(cs_lvl), .cs_oe(cs_oe)
    );

    pin_mux #(.BUS_W(BUS_W), .N_PADS(N_PADS), .N_CS(N_CS)) u_pin (
        .clk(clk), .rst_n(rst_n_sync),
        .reg_sel(sel_pin), .reg_we(reg_we), .reg_addr(reg_addr), .reg_wdata(reg_wdata),
        .reg_rdata(rdata_pin),
        .line_lvl({line_lvl[3], clk_lvl, line_lvl[1:0]}),
        .line_oe({line_oe[3], clk_oe, line_oe[1:0]}),
        .cs_lvl(cs_lvl), .cs_oe(cs_oe),
        .pad_out(pad_out), .pad_oe(pad_oe), .pad_in(pad_in),
        .dat_in(dat_in), .aux_in(aux_in), .clk_in(clk_in),
        .pad_in_sync(pad_in_sync), .clk_src(clk_src), .cs_cfg(cs_cfg)
    );

endmodule
