`timescale 1ns/1ps
//==============================================================================
// tb_step_decoder : directed + random unit test of step_decoder (and prog_mem)
//
// The engine runs against behavioural stubs written in this file:
//   * prog_mem (the real RTL) holds the program, written through its write port
//   * tick generator (period / enable controllable)
//   * tx framer stub : one-deep slot, frame takes tx_delay cycles, arb-lost injection
//   * rx framer stub : per-arm result queue (word / eop / timeout / error modes)
//   * TX / RX FIFO models, IRQ status register model (W1C by the "host")
//
// Convention: stimulus is applied at negedge clk (blocking), stubs update at
// posedge clk (non-blocking), the monitor samples at posedge clk. After
// start_prog/start_step the testbench sits in the middle of execution cycle 1;
// wait_cycles(k) moves to the middle of cycle 1+k; anything driven there is seen
// by the engine in that cycle.
//   * test_corner / test_xmem / test_prog_mem_full: cases added by the adversarial review
//     (rx fields of a sync XF with CRC source and held between arms, WAIT CELLS latch,
//     X program memory, pc wrap, junk instruction fields, gating by run_start / soft_rst,
//     late IRQ status, whole-array prog_mem test with a 32-bit host bus).
// prog_mem INIT_FILE is tested separately in tb_prog_mem.
// Random seed: fixed default, override with +seed=N. Printed at start.
//==============================================================================
module tb_step_decoder;

    parameter BUS_W  = 16;
    parameter PM_AW  = 7;
    parameter N_PADS = 12;
    parameter RXQ_D  = 4;
    localparam [BUS_W-1:0] ALL1 = {BUS_W{1'b1}};
    localparam [PM_AW-1:0] XE_PC = 5;

    integer errors = 0;
    `include "tb_utils.vh"

    //--------------------------------------------------------------------------
    // clock / reset
    //--------------------------------------------------------------------------
    reg clk = 1'b0;
    always #5 clk = ~clk;
    reg rst_n = 1'b0;

    //--------------------------------------------------------------------------
    // DUT stimulus
    //--------------------------------------------------------------------------
    reg                 soft_rst = 1'b0, run_start = 1'b0, halt_req = 1'b0, step = 1'b0;
    reg  [PM_AW-1:0]    start_pc = 0;
    reg                 x_we = 1'b0, y_we = 1'b0;
    reg  [BUS_W-1:0]    xy_wdata = 0;
    reg  [15:0]         fmt0 = 16'h0337, fmt1 = 16'h01CB;
    reg  [4:0]          cell_len_m1 = 5'd15;
    reg  [BUS_W-1:0]    adr = 0;
    reg  [3:0]          crc_width_m1 = 4'd15;
    reg                 crc_reflect = 1'b0, crc_ok = 1'b1;
    reg                 dat_in = 1'b0;
    reg  [N_PADS-1:0]   pad_in = 0;
    reg                 hold_ready_low = 1'b0, rx_busy_force = 1'b0, rxf_full_force = 1'b0;
    reg  [7:0]          inj_vec = 8'd0;     // 0 parity 1 frame 2 stuff 3 timeout 4 eop 5 overrun 6 arb
    reg  [3:0]          host_clr = 4'd0;

    // DUT outputs
    wire                running, stalled, fault;
    wire [PM_AW-1:0]    pc;
    wire [BUS_W-1:0]    x, y;
    wire                halt_pulse, fault_pulse, crc_err_pulse;
    wire [3:0]          irq_set;
    wire [3:0]          irq_pending;
    wire [PM_AW-1:0]    pm_addr;
    wire [15:0]         pm_data;
    wire                tx_start;
    wire [BUS_W-1:0]    tx_data;
    wire [3:0]          tx_nbits_m1;
    wire                tx_lsb_first, tx_start_bit_en;
    wire [1:0]          tx_parity, tx_stop_bits;
    wire                tx_crc_en, tx_use_crc, tx_no_arb;
    wire                tx_ready, tx_idle, tx_arb_lost;
    wire                set_we;
    wire [3:0]          set_mask, set_lvl, set_oe;
    wire                coding_reset;
    wire                rx_arm, rx_async, rx_pkt;
    wire [3:0]          rx_nbits_m1;
    wire                rx_lsb_first, rx_start_bit_en;
    wire [1:0]          rx_parity, rx_stop_bits;
    wire                rx_crc_en;
    wire                rx_busy, rx_done, rx_word_valid;
    wire [BUS_W-1:0]    rx_word;
    wire                rx_parity_err, rx_frame_err, rx_stuff_err, rx_timeout_err, rx_eop, rx_overrun;
    wire                txf_empty;
    wire [BUS_W-1:0]    txf_data;
    wire                txf_pop;
    wire                rxf_full;
    wire                rxf_push;
    wire [BUS_W-1:0]    rxf_data;
    wire                crc_init, crc_sel;
    wire                auto_rx_on, auto_rx_off, rx_flush, framer_abort;
    reg                 tick = 1'b0;

    // program memory write side
    reg                 pm_we = 1'b0;
    reg  [PM_AW-1:0]    pm_waddr = 0;
    reg  [15:0]         pm_wdata = 0;
    reg  [PM_AW-1:0]    pm_raddr_a = 0;
    wire [BUS_W-1:0]    pm_rdata_a;

    //--------------------------------------------------------------------------
    // DUTs
    //--------------------------------------------------------------------------
    prog_mem #(.BUS_W(BUS_W), .PM_AW(PM_AW), .INIT_FILE("")) u_pm (
        .clk(clk), .we(pm_we), .waddr(pm_waddr), .wdata({{(BUS_W-16){1'b0}}, pm_wdata}),
        .raddr_a(pm_raddr_a), .rdata_a(pm_rdata_a),
        .raddr_b(pm_addr), .rdata_b(pm_data));

    step_decoder #(.BUS_W(BUS_W), .PM_AW(PM_AW), .N_PADS(N_PADS)) dut (
        .clk(clk), .rst_n(rst_n), .soft_rst(soft_rst), .tick(tick),
        .run_start(run_start), .halt_req(halt_req), .step(step), .start_pc(start_pc),
        .x_we(x_we), .y_we(y_we), .xy_wdata(xy_wdata),
        .running(running), .stalled(stalled), .fault(fault), .pc(pc), .x(x), .y(y),
        .halt_pulse(halt_pulse), .fault_pulse(fault_pulse), .crc_err_pulse(crc_err_pulse),
        .irq_set(irq_set), .irq_pending(irq_pending),
        .pm_addr(pm_addr), .pm_data(pm_data),
        .fmt0(fmt0), .fmt1(fmt1), .cell_len_m1(cell_len_m1), .adr(adr),
        .crc_width_m1(crc_width_m1), .crc_reflect(crc_reflect), .crc_ok(crc_ok),
        .tx_start(tx_start), .tx_data(tx_data), .tx_nbits_m1(tx_nbits_m1),
        .tx_lsb_first(tx_lsb_first), .tx_start_bit_en(tx_start_bit_en),
        .tx_parity(tx_parity), .tx_stop_bits(tx_stop_bits),
        .tx_crc_en(tx_crc_en), .tx_use_crc(tx_use_crc), .tx_no_arb(tx_no_arb),
        .tx_ready(tx_ready), .tx_idle(tx_idle), .tx_arb_lost(tx_arb_lost),
        .set_we(set_we), .set_mask(set_mask), .set_lvl(set_lvl), .set_oe(set_oe),
        .coding_reset(coding_reset),
        .rx_arm(rx_arm), .rx_async(rx_async), .rx_pkt(rx_pkt), .rx_nbits_m1(rx_nbits_m1),
        .rx_lsb_first(rx_lsb_first), .rx_start_bit_en(rx_start_bit_en),
        .rx_parity(rx_parity), .rx_stop_bits(rx_stop_bits), .rx_crc_en(rx_crc_en),
        .rx_busy(rx_busy), .rx_done(rx_done), .rx_word_valid(rx_word_valid), .rx_word(rx_word),
        .rx_parity_err(rx_parity_err), .rx_frame_err(rx_frame_err), .rx_stuff_err(rx_stuff_err),
        .rx_timeout_err(rx_timeout_err), .rx_eop(rx_eop), .rx_overrun(rx_overrun),
        .txf_empty(txf_empty), .txf_data(txf_data), .txf_pop(txf_pop),
        .rxf_full(rxf_full), .rxf_push(rxf_push), .rxf_data(rxf_data),
        .crc_init(crc_init), .crc_sel(crc_sel),
        .auto_rx_on(auto_rx_on), .auto_rx_off(auto_rx_off), .rx_flush(rx_flush),
        .framer_abort(framer_abort),
        .dat_in(dat_in), .pad_in(pad_in));

    //--------------------------------------------------------------------------
    // second prog_mem (32-bit host bus) for isolated memory tests
    //--------------------------------------------------------------------------
    reg                 p2_we = 1'b0;
    reg  [PM_AW-1:0]    p2_wa = 0, p2_ra = 0, p2_rb = 0;
    reg  [31:0]         p2_wd = 0;
    wire [31:0]         p2_da;
    wire [15:0]         p2_db;
    prog_mem #(.BUS_W(32), .PM_AW(PM_AW), .INIT_FILE("")) u_pm2 (
        .clk(clk), .we(p2_we), .waddr(p2_wa), .wdata(p2_wd),
        .raddr_a(p2_ra), .rdata_a(p2_da), .raddr_b(p2_rb), .rdata_b(p2_db));

    //--------------------------------------------------------------------------
    // second engine on a never-written program memory (contents X): checks that
    // uninitialised memory cannot leak X into the control outputs while halted
    // and that fetching X ends in a fault rather than a hang or X state.
    //--------------------------------------------------------------------------
    reg                 xe_start = 1'b0;
    wire                xe_running, xe_stalled, xe_fault, xe_hp, xe_fp, xe_cp;
    wire [PM_AW-1:0]    xe_pc, xe_pma;
    wire [BUS_W-1:0]    xe_x, xe_y;
    wire [3:0]          xe_irq;
    wire [15:0]         xe_pmd;
    wire                xe_txs, xe_rxa, xe_setwe, xe_crst, xe_txfpop, xe_rxfpush, xe_cinit, xe_csel;
    wire                xe_aon, xe_aoff, xe_flush, xe_abort;
    prog_mem #(.BUS_W(BUS_W), .PM_AW(PM_AW), .INIT_FILE("")) u_pmx (
        .clk(clk), .we(1'b0), .waddr({PM_AW{1'b0}}), .wdata({BUS_W{1'b0}}),
        .raddr_a({PM_AW{1'b0}}), .rdata_a(), .raddr_b(xe_pma), .rdata_b(xe_pmd));
    step_decoder #(.BUS_W(BUS_W), .PM_AW(PM_AW), .N_PADS(N_PADS)) dut_x (
        .clk(clk), .rst_n(rst_n), .soft_rst(1'b0), .tick(1'b1),
        .run_start(xe_start), .halt_req(1'b0), .step(1'b0), .start_pc(XE_PC),
        .x_we(1'b0), .y_we(1'b0), .xy_wdata({BUS_W{1'b0}}),
        .running(xe_running), .stalled(xe_stalled), .fault(xe_fault), .pc(xe_pc),
        .x(xe_x), .y(xe_y), .halt_pulse(xe_hp), .fault_pulse(xe_fp), .crc_err_pulse(xe_cp),
        .irq_set(xe_irq), .irq_pending(4'd0),
        .pm_addr(xe_pma), .pm_data(xe_pmd),
        .fmt0(16'h0017), .fmt1(16'h0017), .cell_len_m1(5'd15), .adr({BUS_W{1'b0}}),
        .crc_width_m1(4'd15), .crc_reflect(1'b0), .crc_ok(1'b1),
        .tx_start(xe_txs), .tx_data(), .tx_nbits_m1(), .tx_lsb_first(), .tx_start_bit_en(),
        .tx_parity(), .tx_stop_bits(), .tx_crc_en(), .tx_use_crc(), .tx_no_arb(),
        .tx_ready(1'b1), .tx_idle(1'b1), .tx_arb_lost(1'b0),
        .set_we(xe_setwe), .set_mask(), .set_lvl(), .set_oe(), .coding_reset(xe_crst),
        .rx_arm(xe_rxa), .rx_async(), .rx_pkt(), .rx_nbits_m1(), .rx_lsb_first(),
        .rx_start_bit_en(), .rx_parity(), .rx_stop_bits(), .rx_crc_en(),
        .rx_busy(1'b0), .rx_done(1'b0), .rx_word_valid(1'b0), .rx_word({BUS_W{1'b0}}),
        .rx_parity_err(1'b0), .rx_frame_err(1'b0), .rx_stuff_err(1'b0),
        .rx_timeout_err(1'b0), .rx_eop(1'b0), .rx_overrun(1'b0),
        .txf_empty(1'b1), .txf_data({BUS_W{1'b0}}), .txf_pop(xe_txfpop),
        .rxf_full(1'b0), .rxf_push(xe_rxfpush), .rxf_data(),
        .crc_init(xe_cinit), .crc_sel(xe_csel),
        .auto_rx_on(xe_aon), .auto_rx_off(xe_aoff), .rx_flush(xe_flush), .framer_abort(xe_abort),
        .dat_in(1'b0), .pad_in({N_PADS{1'b0}}));
    wire [21:0] xe_ctl = {xe_running, xe_stalled, xe_fault, xe_hp, xe_fp, xe_cp, xe_irq, xe_txs,
                          xe_rxa, xe_setwe, xe_crst, xe_txfpop, xe_rxfpush, xe_cinit, xe_csel,
                          xe_aon, xe_aoff, xe_flush, xe_abort};

    //--------------------------------------------------------------------------
    // tick generator
    //--------------------------------------------------------------------------
    integer tick_period = 1;
    integer tick_ctr    = 0;
    reg     tick_on     = 1'b1;
    always @(posedge clk) begin
        if (tick_ctr >= tick_period - 1) begin
            tick <= tick_on;
            tick_ctr <= 0;
        end else begin
            tick <= 1'b0;
            tick_ctr <= tick_ctr + 1;
        end
    end

    //--------------------------------------------------------------------------
    // tx framer stub: one-deep slot
    //--------------------------------------------------------------------------
    integer tx_delay = 6;
    reg     tx_busy_s = 1'b0, tx_slot_s = 1'b0;
    integer tx_cnt_s = 0;
    reg     nb, ns;
    integer nc;
    assign tx_ready = ~tx_slot_s & ~hold_ready_low;
    assign tx_idle  = ~tx_busy_s & ~tx_slot_s;
    wire   tx_acc   = tx_start & tx_ready;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_busy_s <= 1'b0; tx_slot_s <= 1'b0; tx_cnt_s <= 0;
        end else begin
            nb = tx_busy_s; ns = tx_slot_s; nc = tx_cnt_s;
            if (tx_busy_s) begin
                if (tx_cnt_s <= 1) begin
                    if (ns) begin nb = 1'b1; nc = tx_delay; ns = 1'b0; end
                    else nb = 1'b0;
                end else nc = nc - 1;
            end
            if (tx_acc) begin
                if (!nb) begin nb = 1'b1; nc = tx_delay; end
                else ns = 1'b1;
            end
            tx_busy_s <= nb; tx_slot_s <= ns; tx_cnt_s <= nc;
        end
    end
    assign tx_arb_lost = inj_vec[6];

    //--------------------------------------------------------------------------
    // rx framer stub: per-arm result queue
    //   mode 0 word | 1 eop only | 2 timeout | 3 word+parity err | 4 word+frame err
    //        5 word+stuff err | 6 word+overrun | 7 word+eop
    //--------------------------------------------------------------------------
    integer rx_delay = 3;
    integer rxm_list [0:15];
    reg [BUS_W-1:0] rxw_list [0:15];
    integer rx_arm_n = 0;
    reg     rx_busy_s = 1'b0;
    integer rx_cnt_s = 0;
    integer cur_mode = 0;
    reg [BUS_W-1:0] cur_word = 0;
    reg     st_done = 1'b0, st_wv = 1'b0, st_par = 1'b0, st_frm = 1'b0, st_stf = 1'b0;
    reg     st_tmo = 1'b0, st_eop = 1'b0, st_ovr = 1'b0;
    reg [BUS_W-1:0] st_word = 0;
    assign rx_busy        = rx_busy_s | rx_busy_force;
    assign rx_done        = st_done;
    assign rx_word_valid  = st_wv;
    assign rx_word        = st_word;
    assign rx_parity_err  = st_par | inj_vec[0];
    assign rx_frame_err   = st_frm | inj_vec[1];
    assign rx_stuff_err   = st_stf | inj_vec[2];
    assign rx_timeout_err = st_tmo | inj_vec[3];
    assign rx_eop         = st_eop | inj_vec[4];
    assign rx_overrun     = st_ovr | inj_vec[5];
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_busy_s <= 1'b0; rx_cnt_s <= 0; rx_arm_n <= 0;
            st_done <= 1'b0; st_wv <= 1'b0; st_par <= 1'b0; st_frm <= 1'b0; st_stf <= 1'b0;
            st_tmo <= 1'b0; st_eop <= 1'b0; st_ovr <= 1'b0; st_word <= 0;
        end else begin
            st_done <= 1'b0; st_wv <= 1'b0; st_par <= 1'b0; st_frm <= 1'b0; st_stf <= 1'b0;
            st_tmo <= 1'b0; st_eop <= 1'b0; st_ovr <= 1'b0;
            if (rx_arm && !rx_busy_s) begin
                rx_busy_s <= 1'b1; rx_cnt_s <= rx_delay;
                cur_mode <= rxm_list[rx_arm_n % 16];
                cur_word <= rxw_list[rx_arm_n % 16];
                rx_arm_n <= rx_arm_n + 1;
            end else if (rx_busy_s) begin
                if (rx_cnt_s <= 1) begin
                    rx_busy_s <= 1'b0; st_done <= 1'b1;
                    case (cur_mode)
                    0: begin st_wv <= 1'b1; st_word <= cur_word; end
                    1: begin st_eop <= 1'b1; end
                    2: begin st_tmo <= 1'b1; end
                    3: begin st_wv <= 1'b1; st_word <= cur_word; st_par <= 1'b1; end
                    4: begin st_wv <= 1'b1; st_word <= cur_word; st_frm <= 1'b1; end
                    5: begin st_wv <= 1'b1; st_word <= cur_word; st_stf <= 1'b1; end
                    6: begin st_wv <= 1'b1; st_word <= cur_word; st_ovr <= 1'b1; end
                    default: begin st_wv <= 1'b1; st_word <= cur_word; st_eop <= 1'b1; end
                    endcase
                end else rx_cnt_s <= rx_cnt_s - 1;
            end
        end
    end

    //--------------------------------------------------------------------------
    // FIFO models
    //--------------------------------------------------------------------------
    reg [BUS_W-1:0] txq [0:15];
    integer txq_rd = 0, txq_wr = 0, txq_cnt = 0;
    assign txf_empty = (txq_cnt == 0);
    assign txf_data  = txq[txq_rd];
    always @(posedge clk) begin
        if (txf_pop) begin
            txq_rd  <= (txq_rd + 1) % 16;
            txq_cnt <= txq_cnt - 1;
        end
    end

    reg [BUS_W-1:0] rxq [0:15];
    integer rxq_rd = 0, rxq_wr = 0, rxq_cnt = 0, rx_dropped = 0;
    assign rxf_full = (rxq_cnt >= RXQ_D) | rxf_full_force;
    always @(posedge clk) begin
        if (rxf_push) begin
            if (rxq_cnt < RXQ_D) begin
                rxq[rxq_wr] <= rxf_data;
                rxq_wr  <= (rxq_wr + 1) % 16;
                rxq_cnt <= rxq_cnt + 1;
            end else rx_dropped <= rx_dropped + 1;
        end
    end

    //--------------------------------------------------------------------------
    // IRQ status model (aggregator): set by pulses, host clears with host_clr
    //--------------------------------------------------------------------------
    reg [3:0] irq_st = 4'd0;
    assign irq_pending = irq_st;
    reg       irq_lat = 1'b0;        // 1: status visible one cycle later than the pulse (extra latency)
    reg [3:0] irq_set_d = 4'd0;
    always @(posedge clk) begin
        irq_set_d <= irq_set;
        irq_st <= (irq_st & ~host_clr) | (irq_lat ? irq_set_d : irq_set);
    end

    //--------------------------------------------------------------------------
    // monitor: counters and logs (one block, so cycle numbers are consistent)
    //--------------------------------------------------------------------------
    integer mon_cyc = 0;
    integer n_halt = 0, n_fault = 0, n_crcerr = 0, n_setwe = 0, n_txstart = 0, n_rxarm = 0;
    integer n_crcinit = 0, n_crst = 0, n_arxon = 0, n_arxoff = 0, n_rxflush = 0, n_fabort = 0;
    integer n_txpop = 0, n_rxpush = 0;
    integer n_irq0 = 0, n_irq1 = 0, n_irq2 = 0, n_irq3 = 0;
    reg     cinit_sel = 1'b0;
    reg [3:0] set_last_mask = 0, set_last_lvl = 0, set_last_oe = 0;
    integer mon_tk = 0, mon_last_tick = 0, mon_watch_pc = 0;
    reg     prev_run = 1'b0, prev_stall = 1'b0, mon_first = 1'b0;

    // tx frame log
    integer tl_n = 0;
    reg [BUS_W-1:0] tl_data [0:31];
    reg [3:0] tl_nbits [0:31];
    reg tl_lsb [0:31], tl_sb [0:31], tl_crcen [0:31], tl_usecrc [0:31], tl_noarb [0:31];
    reg [1:0] tl_par [0:31], tl_stop [0:31];
    integer tl_cyc [0:31];
    // rx arm log
    integer rl_n = 0;
    reg rl_async [0:31], rl_pkt [0:31], rl_lsb [0:31], rl_sb [0:31], rl_crcen [0:31];
    reg [3:0] rl_nbits [0:31];
    reg [1:0] rl_par [0:31], rl_stop [0:31];
    integer rl_cyc [0:31];
    // rx fifo push log
    reg [BUS_W-1:0] pl_data [0:31];
    // SET log
    reg [3:0] sl_mask [0:15], sl_lvl [0:15], sl_oe [0:15];

    always @(posedge clk) begin
        mon_first = running & ~(prev_run & prev_stall);
        if (running && pc == mon_watch_pc) begin
            if (!mon_first && tick) mon_tk = mon_tk + 1;
            mon_last_tick = tick;
        end
        prev_run = running; prev_stall = stalled;

        if (halt_pulse)    n_halt    = n_halt + 1;
        if (fault_pulse)   n_fault   = n_fault + 1;
        if (crc_err_pulse) n_crcerr  = n_crcerr + 1;
        if (irq_set[0]) n_irq0 = n_irq0 + 1;
        if (irq_set[1]) n_irq1 = n_irq1 + 1;
        if (irq_set[2]) n_irq2 = n_irq2 + 1;
        if (irq_set[3]) n_irq3 = n_irq3 + 1;
        if (set_we) begin
            if (n_setwe < 16) begin sl_mask[n_setwe] = set_mask; sl_lvl[n_setwe] = set_lvl; sl_oe[n_setwe] = set_oe; end
            n_setwe = n_setwe + 1;
            set_last_mask = set_mask; set_last_lvl = set_lvl; set_last_oe = set_oe;
        end
        if (crc_init)     begin n_crcinit = n_crcinit + 1; cinit_sel = crc_sel; end
        if (coding_reset) n_crst    = n_crst + 1;
        if (auto_rx_on)   n_arxon   = n_arxon + 1;
        if (auto_rx_off)  n_arxoff  = n_arxoff + 1;
        if (rx_flush)     n_rxflush = n_rxflush + 1;
        if (framer_abort) n_fabort  = n_fabort + 1;
        if (txf_pop) begin
            `CHECK(!txf_empty, "txf_pop with empty TX FIFO")
            n_txpop = n_txpop + 1;
        end
        if (rxf_push) begin
            if (n_rxpush < 32) pl_data[n_rxpush] = rxf_data;
            n_rxpush = n_rxpush + 1;
        end
        if (tx_start) begin
            `CHECK(tx_ready, "tx_start asserted while tx_ready low")
            if (tl_n < 32) begin
                tl_data[tl_n] = tx_data; tl_nbits[tl_n] = tx_nbits_m1; tl_lsb[tl_n] = tx_lsb_first;
                tl_sb[tl_n] = tx_start_bit_en; tl_par[tl_n] = tx_parity; tl_stop[tl_n] = tx_stop_bits;
                tl_crcen[tl_n] = tx_crc_en; tl_usecrc[tl_n] = tx_use_crc; tl_noarb[tl_n] = tx_no_arb; tl_cyc[tl_n] = mon_cyc + 1;
            end
            tl_n = tl_n + 1;
            n_txstart = n_txstart + 1;
        end
        if (rx_arm) begin
            `CHECK(!rx_busy, "rx_arm asserted while rx_busy")
            if (rl_n < 32) begin
                rl_async[rl_n] = rx_async; rl_pkt[rl_n] = rx_pkt; rl_nbits[rl_n] = rx_nbits_m1;
                rl_lsb[rl_n] = rx_lsb_first; rl_sb[rl_n] = rx_start_bit_en; rl_par[rl_n] = rx_parity;
                rl_stop[rl_n] = rx_stop_bits; rl_crcen[rl_n] = rx_crc_en; rl_cyc[rl_n] = mon_cyc + 1;
            end
            rl_n = rl_n + 1;
            n_rxarm = n_rxarm + 1;
        end
        if (!running) begin
            `CHECK(!(tx_start | rx_arm | set_we | crc_init | txf_pop | rxf_push | halt_pulse |
                     fault_pulse | crc_err_pulse | (|irq_set) | coding_reset | auto_rx_on |
                     auto_rx_off | rx_flush | framer_abort | stalled),
                   "no strobes / stalled while halted")
        end
        if (running) mon_cyc = mon_cyc + 1;
        // control outputs and state must never be X once reset is released
        if (rst_n === 1'b1) begin
            `CHECK((^{running, stalled, fault, tx_start, rx_arm, set_we, crc_init, txf_pop, rxf_push,
                      halt_pulse, fault_pulse, crc_err_pulse, irq_set, coding_reset, auto_rx_on,
                      auto_rx_off, rx_flush, framer_abort, crc_sel, pc, x, y}) !== 1'bx,
                   "X/Z on engine control outputs or state")
        end
    end

    task mon_clear;
        begin
            mon_cyc = 0; n_halt = 0; n_fault = 0; n_crcerr = 0; n_setwe = 0; n_txstart = 0; n_rxarm = 0;
            n_crcinit = 0; n_crst = 0; n_arxon = 0; n_arxoff = 0; n_rxflush = 0; n_fabort = 0;
            n_txpop = 0; n_rxpush = 0; n_irq0 = 0; n_irq1 = 0; n_irq2 = 0; n_irq3 = 0;
            tl_n = 0; rl_n = 0; mon_tk = 0; mon_last_tick = 0; cinit_sel = 1'b0;
        end
    endtask

    //--------------------------------------------------------------------------
    // instruction encoders
    //--------------------------------------------------------------------------
    localparam [15:0] I_NOP = 16'h0000, I_RET = 16'hA000, I_HALT = 16'hF000;
    function [15:0] f_set(input [3:0] m, input [3:0] l, input [3:0] o);
        f_set = {4'h1, m, l, o};
    endfunction
    function [15:0] f_wait(input [2:0] s, input p, input [7:0] a);
        f_wait = {4'h2, s, p, a};
    endfunction
    function [15:0] f_xf(input t, input r, input [1:0] ss, input [1:0] dd, input p, input c, input [3:0] n);
        f_xf = {4'h3, t, r, ss, dd, p, c, n};
    endfunction
    function [15:0] f_jmp(input [3:0] c, input [7:0] a);
        f_jmp = {4'h4, c, a};
    endfunction
    function [15:0] f_ld(input r, input [7:0] i);
        f_ld = {4'h5, 3'b000, r, i};
    endfunction
    function [15:0] f_mov(input [3:0] fn);
        f_mov = {4'h6, fn, 8'h00};
    endfunction
    function [15:0] f_irq(input [1:0] n, input w);
        f_irq = {4'h7, 3'b000, w, 6'b000000, n};
    endfunction
    function [15:0] f_ctl(input [7:0] b);
        f_ctl = {4'h8, 4'h0, b};
    endfunction
    function [15:0] f_call(input [7:0] a);
        f_call = {4'h9, 4'h0, a};
    endfunction

    //--------------------------------------------------------------------------
    // random helper
    //--------------------------------------------------------------------------
    integer seed;
    function integer rnd(input integer range);
        begin
            rnd = {$random(seed)} % range;
        end
    endfunction

    //--------------------------------------------------------------------------
    // helper tasks
    //--------------------------------------------------------------------------
    integer ap = 0;
    integer nchk = 0;

    task wait_cycles(input integer n);
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) @(negedge clk);
        end
    endtask

    task pm_write(input [PM_AW-1:0] a, input [15:0] d);
        begin
            @(negedge clk);
            pm_we = 1'b1; pm_waddr = a; pm_wdata = d;
            @(negedge clk);
            pm_we = 1'b0;
        end
    endtask

    task asm(input [15:0] w);
        begin
            pm_write(ap[PM_AW-1:0], w);
            ap = ap + 1;
        end
    endtask

    task chk_eq(input [31:0] got, input [31:0] exp, input [8*64-1:0] msg);
        begin
            nchk = nchk + 1;
            if (got !== exp) $display("  detail: %0s : got %h expected %h", msg, got, exp);
            `CHECK(got === exp, msg)
        end
    endtask

    task chk_true(input c, input [8*64-1:0] msg);
        begin
            nchk = nchk + 1;
            `CHECK(c === 1'b1, msg)
        end
    endtask

    // start execution; returns in the middle of execution cycle 1
    task start_prog(input [PM_AW-1:0] spc);
        begin
            @(negedge clk);
            mon_cyc = 0; mon_tk = 0; mon_last_tick = 0;
            start_pc = spc; run_start = 1'b1;
            @(negedge clk);
            run_start = 1'b0;
        end
    endtask

    task start_step;
        begin
            @(negedge clk);
            mon_cyc = 0; mon_tk = 0; mon_last_tick = 0;
            step = 1'b1;
            @(negedge clk);
            step = 1'b0;
        end
    endtask

    // wait until the engine halts (returns at a negedge with running = 0)
    task finish_prog(input integer maxc);
        integer wc;
        begin
            wc = 0;
            while (running !== 1'b0 && wc < maxc) begin
                @(negedge clk);
                wc = wc + 1;
            end
            chk_true(running === 1'b0, "engine halted within cycle limit");
        end
    endtask

    task run_prog(input [PM_AW-1:0] spc, input integer maxc);
        begin
            start_prog(spc);
            finish_prog(maxc);
        end
    endtask

    task do_step(input integer maxc);
        begin
            start_step;
            finish_prog(maxc);
        end
    endtask

    task soft_reset;
        begin
            @(negedge clk); soft_rst = 1'b1;
            @(negedge clk); soft_rst = 1'b0;
        end
    endtask

    task halt_pulse_req;     // one-cycle halt request, effective in the current cycle
        begin
            halt_req = 1'b1;
            @(negedge clk);
            halt_req = 1'b0;
        end
    endtask

    task inj(input integer k);       // one-cycle event injection into the engine inputs
        begin
            inj_vec[k] = 1'b1;
            @(negedge clk);
            inj_vec[k] = 1'b0;
        end
    endtask

    task irq_host_clear(input [3:0] m);
        begin
            host_clr = m;
            @(negedge clk);
            host_clr = 4'd0;
        end
    endtask

    task txf_put(input [BUS_W-1:0] v);
        begin
            txq[txq_wr] = v;
            txq_wr  = (txq_wr + 1) % 16;
            txq_cnt = txq_cnt + 1;
        end
    endtask

    task rxf_get(output [BUS_W-1:0] v);
        begin
            v = rxq[rxq_rd];
            rxq_rd  = (rxq_rd + 1) % 16;
            rxq_cnt = rxq_cnt - 1;
        end
    endtask

    task host_xy(input [BUS_W-1:0] xv, input [BUS_W-1:0] yv);
        begin
            @(negedge clk);
            xy_wdata = xv; x_we = 1'b1;
            @(negedge clk);
            x_we = 1'b0;
            xy_wdata = yv; y_we = 1'b1;
            @(negedge clk);
            y_we = 1'b0;
        end
    endtask

    task wait_stubs_idle;
        integer wc;
        begin
            wc = 0;
            while ((tx_idle !== 1'b1 || rx_busy_s !== 1'b0 || st_done !== 1'b0) && wc < 300) begin
                @(negedge clk);
                wc = wc + 1;
            end
            chk_true(wc < 300, "stubs went idle");
            @(negedge clk);
        end
    endtask

    integer ii;
    task t_init;
        begin
            halt_req = 1'b0; step = 1'b0; run_start = 1'b0; x_we = 1'b0; y_we = 1'b0;
            hold_ready_low = 1'b0; rx_busy_force = 1'b0; rxf_full_force = 1'b0;
            tick_on = 1'b1; tick_period = 1; inj_vec = 8'd0; host_clr = 4'd0; irq_lat = 1'b0;
            dat_in = 1'b0; pad_in = 0; crc_ok = 1'b1; crc_reflect = 1'b0; crc_width_m1 = 4'd15;
            adr = 0; cell_len_m1 = 5'd15; fmt0 = 16'h0337; fmt1 = 16'h01CB;
            tx_delay = 6; rx_delay = 3;
            soft_reset;
            wait_stubs_idle;
            host_clr = 4'hF;
            @(negedge clk);
            host_clr = 4'd0;
            txq_rd = 0; txq_wr = 0; txq_cnt = 0;
            rxq_rd = 0; rxq_wr = 0; rxq_cnt = 0; rx_dropped = 0;
            rx_arm_n = 0;
            for (ii = 0; ii < 16; ii = ii + 1) begin
                rxm_list[ii] = 0;
                rxw_list[ii] = 16'h5A5A + ii;
            end
            mon_clear;
            mon_watch_pc = 0;
            ap = 0;
            @(negedge clk);
        end
    endtask

    // tx log checker
    task chk_tx(input integer i, input [BUS_W-1:0] d, input [3:0] nb_, input lsb, input sb,
                input [1:0] par, input [1:0] stop, input crcen, input usecrc);
        begin
            chk_eq(tl_data[i],   d,      "tx frame data");
            chk_eq(tl_nbits[i],  nb_,    "tx frame nbits_m1");
            chk_eq(tl_lsb[i],    lsb,    "tx frame lsb_first");
            chk_eq(tl_sb[i],     sb,     "tx frame start_bit_en");
            chk_eq(tl_par[i],    par,    "tx frame parity");
            chk_eq(tl_stop[i],   stop,   "tx frame stop_bits");
            chk_eq(tl_crcen[i],  crcen,  "tx frame crc_en");
            chk_eq(tl_usecrc[i], usecrc, "tx frame use_crc");
        end
    endtask

    task chk_rx(input integer i, input asy, input pk, input [3:0] nb_, input lsb, input sb,
                input [1:0] par, input [1:0] stop, input crcen);
        begin
            chk_eq(rl_async[i], asy,   "rx arm async");
            chk_eq(rl_pkt[i],   pk,    "rx arm pkt");
            chk_eq(rl_nbits[i], nb_,   "rx arm nbits_m1");
            chk_eq(rl_lsb[i],   lsb,   "rx arm lsb_first");
            chk_eq(rl_sb[i],    sb,    "rx arm start_bit_en");
            chk_eq(rl_par[i],   par,   "rx arm parity");
            chk_eq(rl_stop[i],  stop,  "rx arm stop_bits");
            chk_eq(rl_crcen[i], crcen, "rx arm crc_en");
        end
    endtask

    //==========================================================================
    // TESTS
    //==========================================================================
    reg [BUS_W-1:0] tmpv;
    integer k, n, m1, per, expc, it, sumcyc, wv;
    reg [BUS_W-1:0] mx, my;

    // ---- reset values ------------------------------------------------------
    task test_reset;
        begin
            $display("--- test_reset");
            chk_eq(running, 0, "reset: running");
            chk_eq(stalled, 0, "reset: stalled");
            chk_eq(fault,   0, "reset: fault");
            chk_eq(pc,      0, "reset: pc");
            chk_eq(x,       0, "reset: x");
            chk_eq(y,       0, "reset: y");
            chk_eq(crc_sel, 0, "reset: crc_sel");
            chk_eq(pm_addr, pc, "pm_addr == pc");
            chk_eq({tx_start, rx_arm, set_we, crc_init, txf_pop, rxf_push, halt_pulse, fault_pulse}, 0,
                   "reset: strobes low");
        end
    endtask

    // ---- prog_mem ----------------------------------------------------------
    task test_prog_mem;
        begin
            $display("--- test_prog_mem");
            pm_write(7'h05, 16'hCAFE);
            pm_write(7'h06, 16'h1234);
            pm_raddr_a = 7'h05; #1;
            chk_eq(pm_rdata_a, 16'hCAFE, "prog_mem read port A");
            pm_raddr_a = 7'h06; #1;
            chk_eq(pm_rdata_a, 16'h1234, "prog_mem read port A (2)");
            pm_raddr_a = 7'h05;
            // overwrite
            pm_write(7'h05, 16'hBEEF);
            #1;
            chk_eq(pm_rdata_a, 16'hBEEF, "prog_mem overwrite");
            // port B is the engine: executes what we wrote
            pm_write(7'h05, 16'hF000);
            test_prog_mem_full;
        end
    endtask

    // ---- prog_mem: whole array, both ports, no-write-through, we gating, BUS_W=32 -------
    integer pa;
    task test_prog_mem_full;
        reg [15:0] exp_a, exp_b;
        begin
            $display("--- test_prog_mem_full");
            // unique pattern in every word (including the last address)
            for (pa = 0; pa < (1 << PM_AW); pa = pa + 1) begin
                @(negedge clk);
                p2_we = 1'b1; p2_wa = pa; p2_wd = {16'hFFFF, (pa[15:0] * 16'h0101) ^ 16'hA5C3};   // upper bits must be ignored
            end
            @(negedge clk); p2_we = 1'b0;
            for (pa = 0; pa < (1 << PM_AW); pa = pa + 1) begin
                p2_ra = pa; p2_rb = (1 << PM_AW) - 1 - pa; #1;
                exp_a = (pa[15:0] * 16'h0101) ^ 16'hA5C3;
                exp_b = (((1 << PM_AW) - 1 - pa) * 16'h0101) ^ 16'hA5C3;
                chk_eq(p2_da, {16'h0000, exp_a}, "prog_mem port A readback, zero-extended to 32 bit");
                chk_eq(p2_db, exp_b, "prog_mem port B readback (independent address)");
            end
            // we = 0 never writes
            @(negedge clk); p2_wa = 7'h11; p2_wd = 32'h0000DEAD; p2_we = 1'b0;
            @(negedge clk);
            p2_ra = 7'h11; #1;
            chk_eq(p2_da, {16'h0000, (16'h0011 * 16'h0101) ^ 16'hA5C3}, "prog_mem we=0 keeps content");
            // no write-through: a same-cycle read of the written address returns the old word
            @(negedge clk);
            p2_wa = 7'h22; p2_ra = 7'h22; p2_rb = 7'h22; p2_wd = 32'h00001234; p2_we = 1'b1; #1;
            chk_eq(p2_da, {16'h0000, (16'h0022 * 16'h0101) ^ 16'hA5C3}, "prog_mem port A: old value in the write cycle");
            chk_eq(p2_db, (16'h0022 * 16'h0101) ^ 16'hA5C3, "prog_mem port B: old value in the write cycle");
            @(negedge clk); p2_we = 1'b0; #1;
            chk_eq(p2_da, 32'h00001234, "prog_mem port A: new value next cycle");
            chk_eq(p2_db, 16'h1234, "prog_mem port B: new value next cycle");
        end
    endtask

    // ---- uninitialised (X) program memory must not leak X while halted; fetch -> fault ----
    task test_xmem;
        begin
            $display("--- test_xmem");
            // reset has been released for a while: control outputs defined, engine quiet
            chk_true((^xe_ctl) !== 1'bx, "unwritten prog_mem: control outputs are not X while halted");
            chk_eq(xe_ctl, 0, "unwritten prog_mem: everything quiet while halted");
            chk_eq(xe_pc, 0, "unwritten prog_mem: pc 0");
            @(negedge clk); xe_start = 1'b1;
            @(negedge clk); xe_start = 1'b0; #1;           // middle of the first execution cycle
            chk_eq(xe_pc, 5, "X engine: start_pc loaded");
            chk_eq(xe_fp, 1, "X opcode is treated as illegal (fault_pulse)");
            chk_eq({xe_txs, xe_rxa, xe_setwe, xe_crst, xe_txfpop, xe_rxfpush, xe_cinit, xe_aon, xe_aoff, xe_flush, xe_abort, xe_hp}, 0,
                   "X opcode: no command strobe asserted");
            @(negedge clk);
            chk_eq(xe_fault, 1, "X opcode: fault set");
            chk_eq(xe_running, 0, "X opcode: engine halted");
            chk_eq(xe_pc, 5, "X opcode: pc stays on the faulting word");
            chk_true((^xe_ctl) !== 1'bx, "X opcode: outputs defined after the fault");
        end
    endtask

    // ---- NOP / HALT / start_pc ----------------------------------------------
    task test_nop_halt;
        begin
            $display("--- test_nop_halt");
            t_init;
            asm(I_NOP); asm(I_NOP); asm(I_NOP); asm(I_HALT);
            run_prog(0, 50);
            chk_eq(mon_cyc, 4, "NOP x3 + HALT = 4 cycles");
            chk_eq(n_halt, 1, "halt_pulse once");
            chk_eq(pc, 4, "pc after HALT");
            chk_eq(running, 0, "halted");
            chk_eq(fault, 0, "no fault");
            chk_eq(stalled, 0, "not stalled");
            // start_pc
            ap = 10; asm(I_NOP); asm(I_HALT);
            mon_clear;
            run_prog(10, 50);
            chk_eq(pc, 12, "start_pc honoured, pc after HALT");
            chk_eq(mon_cyc, 2, "2 cycles from start_pc");
            chk_eq(n_halt, 1, "halt_pulse (2)");
            // pc visible while running: program NOP, WAIT CYCLES 6
            ap = 0; asm(I_NOP); asm(f_wait(6,0,6)); asm(I_HALT);
            start_prog(0);
            wait_cycles(2);
            chk_eq(pc, 1, "pc output while running (stalled in WAIT)");
            chk_eq(pm_addr, 1, "pm_addr follows pc");
            chk_eq(stalled, 1, "stalled while waiting");
            chk_eq(running, 1, "running while waiting");
            finish_prog(50);
            chk_eq(mon_cyc, 1 + 7 + 1, "NOP + WAIT CYCLES 6 + HALT");
        end
    endtask

    // ---- LD / MOV, single stepped ------------------------------------------
    task test_ld_mov;
        begin
            $display("--- test_ld_mov");
            t_init;
            adr = 16'h1234;
            asm(f_ld(0, 8'hAB));    // 0 X=AB
            asm(f_ld(1, 8'hCD));    // 1 Y=CD
            asm(f_mov(2));          // 2 X<=Y
            asm(f_ld(1, 8'h11));    // 3 Y=11
            asm(f_mov(3));          // 4 Y<=X
            asm(f_mov(4));          // 5 X<=ADR
            asm(f_ld(0, 8'hFF));    // 6 X=00FF (zero extended)
            asm(f_mov(5));          // 7 reserved fn: NOP
            asm(f_mov(15));         // 8 reserved fn: NOP
            host_xy(16'hFFFF, 16'hFFFF);
            do_step(10); chk_eq(x, 16'h00AB, "LD X imm zero-extended"); chk_eq(y, 16'hFFFF, "Y untouched by LD X");
            chk_eq(mon_cyc, 1, "LD 1 cycle"); chk_eq(pc, 1, "pc 1");
            do_step(10); chk_eq(y, 16'h00CD, "LD Y imm"); chk_eq(x, 16'h00AB, "X untouched by LD Y");
            do_step(10); chk_eq(x, 16'h00CD, "MOV X<=Y"); chk_eq(mon_cyc, 1, "MOV 1 cycle");
            do_step(10); chk_eq(y, 16'h0011, "LD Y 11");
            do_step(10); chk_eq(y, 16'h00CD, "MOV Y<=X"); chk_eq(x, 16'h00CD, "X unchanged by MOV Y<=X");
            do_step(10); chk_eq(x, 16'h1234, "MOV X<=ADR");
            do_step(10); chk_eq(x, 16'h00FF, "LD X FF zero extended");
            do_step(10); chk_eq(x, 16'h00FF, "MOV 5 is NOP"); chk_eq(y, 16'h00CD, "MOV 5 keeps Y");
            do_step(10); chk_eq(x, 16'h00FF, "MOV 15 is NOP"); chk_eq(pc, 9, "pc 9 after 9 steps");
            chk_eq(mon_cyc, 1, "MOV reserved: 1 cycle");
            chk_eq(n_halt, 0, "no halt pulse from single steps");
        end
    endtask

    // ---- host X/Y writes ------------------------------------------------------
    task test_host_xy;
        begin
            $display("--- test_host_xy");
            t_init;
            host_xy(16'hBEEF, 16'h1357);
            chk_eq(x, 16'hBEEF, "host write X while halted");
            chk_eq(y, 16'h1357, "host write Y while halted");
            // both at once
            @(negedge clk); xy_wdata = 16'h2222; x_we = 1'b1; y_we = 1'b1;
            @(negedge clk); x_we = 1'b0; y_we = 1'b0;
            chk_eq(x, 16'h2222, "simultaneous X write"); chk_eq(y, 16'h2222, "simultaneous Y write");
            // ignored while running
            host_xy(16'h0001, 16'h0002);
            ap = 0; asm(f_wait(6,0,20)); asm(I_HALT);
            start_prog(0);
            wait_cycles(3);
            xy_wdata = 16'h7777; x_we = 1'b1; y_we = 1'b1;
            @(negedge clk);
            x_we = 1'b0; y_we = 1'b0;
            chk_eq(x, 16'h0001, "host X write ignored while running");
            chk_eq(y, 16'h0002, "host Y write ignored while running");
            finish_prog(100);
            chk_eq(x, 16'h0001, "X unchanged after run"); chk_eq(y, 16'h0002, "Y unchanged after run");
            host_xy(16'h4444, 16'h5555);
            chk_eq(x, 16'h4444, "host X write after halt"); chk_eq(y, 16'h5555, "host Y write after halt");
        end
    endtask

    // ---- JMP: one stepped case -------------------------------------------------
    task jmp_case(input [3:0] c, input taken, input [BUS_W-1:0] ex_x, input [BUS_W-1:0] ex_y);
        begin
            ap = 0; asm(f_jmp(c, 8'h40));
            do_step(10);
            chk_eq(mon_cyc, 1, "JMP is 1 cycle");
            if (taken) chk_eq(pc, 7'h40, "JMP taken -> target");
            else       chk_eq(pc, 7'h01, "JMP not taken -> pc+1");
            chk_eq(x, ex_x, "JMP x after");
            chk_eq(y, ex_y, "JMP y after");
        end
    endtask

    task jp_setup(input [BUS_W-1:0] xv, input [BUS_W-1:0] yv);
        begin
            t_init;
            host_xy(xv, yv);
        end
    endtask

    task test_jmp;
        integer q;
        begin
            $display("--- test_jmp");
            // 0 always
            jp_setup(16'h0003, 16'h0004); jmp_case(0, 1, 16'h0003, 16'h0004);
            // 1 X==0
            jp_setup(0, 9);  jmp_case(1, 1, 0, 9);
            jp_setup(1, 9);  jmp_case(1, 0, 1, 9);
            jp_setup(16'h8000, 9); jmp_case(1, 0, 16'h8000, 9);
            // 2 X!=0
            jp_setup(1, 9);  jmp_case(2, 1, 1, 9);
            jp_setup(16'h8000, 9); jmp_case(2, 1, 16'h8000, 9);
            jp_setup(0, 9);  jmp_case(2, 0, 0, 9);
            // 3 X-- != 0 (test then decrement)
            jp_setup(2, 7);  jmp_case(3, 1, 1, 7);
            jp_setup(1, 7);  jmp_case(3, 1, 0, 7);
            jp_setup(0, 7);  jmp_case(3, 0, ALL1, 7);
            // 4 Y-- != 0
            jp_setup(7, 2);  jmp_case(4, 1, 7, 1);
            jp_setup(7, 1);  jmp_case(4, 1, 7, 0);
            jp_setup(7, 0);  jmp_case(4, 0, 7, ALL1);
            // 5 X==Y / 6 X!=Y
            jp_setup(5, 5);  jmp_case(5, 1, 5, 5);
            jp_setup(5, 6);  jmp_case(5, 0, 5, 6);
            jp_setup(5, 6);  jmp_case(6, 1, 5, 6);
            jp_setup(5, 5);  jmp_case(6, 0, 5, 5);
            // 7 / 8 DAT_IN
            jp_setup(0, 0);  dat_in = 1'b1; jmp_case(7, 1, 0, 0);
            jp_setup(0, 0);  dat_in = 1'b0; jmp_case(7, 0, 0, 0);
            jp_setup(0, 0);  dat_in = 1'b0; jmp_case(8, 1, 0, 0);
            jp_setup(0, 0);  dat_in = 1'b1; jmp_case(8, 0, 0, 0);
            // 9 / 10 TX FIFO empty / not empty
            jp_setup(0, 0);  jmp_case(9, 1, 0, 0);
            jp_setup(0, 0);  txf_put(16'h1); jmp_case(9, 0, 0, 0);
            jp_setup(0, 0);  jmp_case(10, 0, 0, 0);
            jp_setup(0, 0);  txf_put(16'h1); jmp_case(10, 1, 0, 0);
            chk_eq(n_txpop, 0, "JMP on FIFO does not pop");
            // 11 RXERR: parity, frame, stuff, overrun set it; timeout / eop / arb do not
            for (q = 0; q < 7; q = q + 1) begin
                jp_setup(0, 0); inj(q);
                jmp_case(11, (q == 0 || q == 1 || q == 2 || q == 5), 0, 0);
            end
            jp_setup(0, 0); jmp_case(11, 0, 0, 0);
            // 12 CRC bad
            jp_setup(0, 0); crc_ok = 1'b0; jmp_case(12, 1, 0, 0);
            jp_setup(0, 0); crc_ok = 1'b1; jmp_case(12, 0, 0, 0);
            // 13 ARB, 14 TMO, 15 EOP : only their own source sets them
            for (q = 0; q < 7; q = q + 1) begin
                jp_setup(0, 0); inj(q); jmp_case(13, (q == 6), 0, 0);
                jp_setup(0, 0); inj(q); jmp_case(14, (q == 3), 0, 0);
                jp_setup(0, 0); inj(q); jmp_case(15, (q == 4), 0, 0);
            end
            jp_setup(0, 0); jmp_case(13, 0, 0, 0);
            jp_setup(0, 0); jmp_case(14, 0, 0, 0);
            jp_setup(0, 0); jmp_case(15, 0, 0, 0);
        end
    endtask

    // ---- sticky flag clearing ---------------------------------------------------
    task test_flags;
        begin
            $display("--- test_flags");
            // CTL clr_err clears all four flags (including EOP)
            t_init;
            inj(0); inj(6); inj(3); inj(4);
            ap = 0; asm(f_ctl(8'h08)); asm(f_jmp(11, 8'h40)); asm(f_jmp(13, 8'h40));
            asm(f_jmp(14, 8'h40)); asm(f_jmp(15, 8'h40)); asm(I_HALT);
            do_step(10); chk_eq(pc, 1, "CTL clr_err retired");
            do_step(10); chk_eq(pc, 2, "RXERR cleared by CTL");
            do_step(10); chk_eq(pc, 3, "ARB cleared by CTL");
            do_step(10); chk_eq(pc, 4, "TMO cleared by CTL");
            do_step(10); chk_eq(pc, 5, "EOP cleared by CTL");
            // run_start clears the flags
            t_init;
            inj(0); inj(6); inj(3); inj(4);
            ap = 0; asm(f_jmp(11, 8'h40)); asm(f_jmp(13, 8'h40)); asm(f_jmp(14, 8'h40));
            asm(f_jmp(15, 8'h40)); asm(I_HALT);
            run_prog(0, 50);
            chk_eq(pc, 5, "flags cleared by run_start (no jump taken)");
            chk_eq(mon_cyc, 5, "4 JMP + HALT");
            // flags captured while running (mid-run injection) and stay until cleared
            t_init;
            ap = 0; asm(f_wait(6,0,6)); asm(f_jmp(11, 8'h40)); asm(I_HALT);
            start_prog(0); wait_cycles(2); inj(5);
            finish_prog(50);
            chk_eq(pc, 7'h41, "overrun injected mid-run -> RXERR taken");
            // flag set during a run survives until run_start/clear: run again flags cleared
            run_prog(0, 50);
            chk_eq(pc, 3, "second run: flag cleared by run_start");
            // soft_rst clears flags
            t_init;
            inj(0); inj(6); inj(3); inj(4);
            soft_reset;
            ap = 0; asm(f_jmp(11, 8'h40)); asm(f_jmp(13, 8'h40)); asm(f_jmp(14, 8'h40)); asm(f_jmp(15, 8'h40));
            do_step(5); do_step(5); do_step(5); do_step(5);
            chk_eq(pc, 4, "soft_rst clears flags");
        end
    endtask

    // ---- SET -------------------------------------------------------------------
    task test_set;
        begin
            $display("--- test_set");
            t_init;
            asm(f_set(4'b1010, 4'b0110, 4'b1100));
            asm(f_set(4'b1111, 4'b0000, 4'b0101));
            asm(I_HALT);
            run_prog(0, 20);
            chk_eq(n_setwe, 2, "two set_we pulses");
            chk_eq(sl_mask[0], 4'b1010, "SET0 mask"); chk_eq(sl_lvl[0], 4'b0110, "SET0 lvl"); chk_eq(sl_oe[0], 4'b1100, "SET0 oe");
            chk_eq(sl_mask[1], 4'b1111, "SET1 mask"); chk_eq(sl_lvl[1], 4'b0000, "SET1 lvl"); chk_eq(sl_oe[1], 4'b0101, "SET1 oe");
            chk_eq(mon_cyc, 3, "SET is 1 cycle");
        end
    endtask

    // ---- WAIT TICKS / CELLS / CYCLES ----------------------------------------------
    task ticks_case(input integer nn, input integer pp);
        begin
            t_init;
            tick_period = pp;
            ap = 0; asm(f_wait(0, 0, nn)); asm(I_HALT);
            run_prog(0, 5000);
            chk_eq(mon_tk, nn, "WAIT TICKS: ticks counted after issue");
            if (nn > 0) chk_eq(mon_last_tick, 1, "WAIT TICKS retires on a tick");
            if (pp == 1) chk_eq(mon_cyc, nn + 2, "WAIT TICKS cycles (tick every cycle)");
            chk_eq(pc, 2, "after WAIT TICKS + HALT");
        end
    endtask

    task cells_case(input integer nn, input integer m1_, input integer pp);
        begin
            t_init;
            tick_period = pp; cell_len_m1 = m1_;
            ap = 0; asm(f_wait(1, 0, nn)); asm(I_HALT);
            run_prog(0, 20000);
            chk_eq(mon_tk, nn * (m1_ + 1), "WAIT CELLS: ticks counted");
            if (nn > 0) chk_eq(mon_last_tick, 1, "WAIT CELLS retires on a tick");
            if (pp == 1) chk_eq(mon_cyc, nn * (m1_ + 1) + 2, "WAIT CELLS cycles");
        end
    endtask

    task cycles_case(input integer nn);
        begin
            t_init;
            ap = 0; asm(f_wait(6, 0, nn)); asm(I_HALT);
            run_prog(0, 1000);
            chk_eq(mon_cyc, nn + 2, "WAIT CYCLES n takes n+1 cycles (+HALT)");
        end
    endtask

    task test_wait_time;
        begin
            $display("--- test_wait_time");
            ticks_case(0, 1); ticks_case(1, 1); ticks_case(2, 1); ticks_case(5, 1); ticks_case(255, 1);
            ticks_case(1, 3); ticks_case(4, 3); ticks_case(7, 2); ticks_case(3, 5); ticks_case(0, 4);
            cells_case(0, 3, 1); cells_case(1, 3, 1); cells_case(3, 3, 1); cells_case(2, 0, 1);
            cells_case(3, 1, 2); cells_case(2, 31, 1); cells_case(1, 0, 1); cells_case(4, 2, 3);
            cells_case(255, 31, 1);
            cycles_case(0); cycles_case(1); cycles_case(2); cycles_case(7); cycles_case(255);
            // no ticks: engine must wait, then complete when they resume
            t_init;
            ap = 0; asm(f_wait(0, 0, 3)); asm(I_HALT);
            tick_on = 1'b0;
            start_prog(0);
            wait_cycles(12);
            chk_eq(stalled, 1, "WAIT TICKS stalls without ticks"); chk_eq(pc, 0, "pc held"); chk_eq(running, 1, "still running");
            tick_on = 1'b1;
            finish_prog(50);
            chk_eq(mon_tk, 3, "ticks after resume");
            // WAIT CELLS must use the current cell length at issue
            t_init;
            cell_len_m1 = 5'd1; tick_period = 1;
            ap = 0; asm(f_wait(1, 0, 3)); asm(I_HALT);
            run_prog(0, 100);
            chk_eq(mon_cyc, 3 * 2 + 2, "CELLS 3 x 2 ticks");
        end
    endtask

    // ---- WAIT PIN / TXNE / TXIDLE / IRQCLR / RXIDLE ------------------------------
    task test_wait_cond;
        begin
            $display("--- test_wait_cond");
            // PIN pol=1, pad 3
            t_init;
            ap = 0; asm(f_wait(2, 1, 8'd3)); asm(I_HALT);
            pad_in = 12'hFF7;               // pad 3 low, others high
            start_prog(0); wait_cycles(5);
            chk_eq(stalled, 1, "PIN pol=1 stalls while pad low");
            pad_in = 12'hFFF;
            finish_prog(20);
            chk_eq(mon_cyc, 7, "PIN released at cycle 6, HALT cycle 7");
            // already true: 1 cycle
            pad_in = 12'h008; run_prog(0, 20);
            chk_eq(mon_cyc, 2, "PIN already true -> 1 cycle + HALT");
            // PIN pol=0
            t_init;
            ap = 0; asm(f_wait(2, 0, 8'd3)); asm(I_HALT);
            pad_in = 12'h008;
            start_prog(0); wait_cycles(5);
            chk_eq(stalled, 1, "PIN pol=0 stalls while pad high");
            pad_in = 12'h000;
            finish_prog(20);
            chk_eq(mon_cyc, 7, "PIN pol=0 released");
            pad_in = 12'h000; run_prog(0, 20);
            chk_eq(mon_cyc, 2, "PIN pol=0 already true");
            // pad index >= N_PADS reads 1
            t_init;
            ap = 0; asm(f_wait(2, 1, 8'd14)); asm(I_HALT);
            pad_in = 0; run_prog(0, 20);
            chk_eq(mon_cyc, 2, "PIN idx>=N_PADS reads 1 (pol 1 passes)");
            t_init;
            ap = 0; asm(f_wait(2, 0, 8'd12)); asm(I_HALT);
            pad_in = 0; start_prog(0); wait_cycles(8);
            chk_eq(stalled, 1, "PIN idx>=N_PADS pol 0 never true");
            halt_pulse_req;
            chk_eq(running, 0, "halt_req releases a stuck PIN wait");
            // TXNE
            t_init;
            ap = 0; asm(f_wait(3, 0, 0)); asm(I_HALT);
            start_prog(0); wait_cycles(5);
            chk_eq(stalled, 1, "TXNE stalls while TX FIFO empty");
            txf_put(16'h00AA);
            finish_prog(20);
            chk_eq(mon_cyc, 7, "TXNE released at cycle 6");
            chk_eq(n_txpop, 0, "TXNE does not pop");
            run_prog(0, 20);
            chk_eq(mon_cyc, 2, "TXNE already true");
            // TXIDLE
            t_init;
            ap = 0; asm(f_xf(1,0,1,0,0,0,0)); asm(f_wait(4, 0, 0)); asm(I_HALT);
            host_xy(16'h00F0, 0);
            run_prog(0, 50);
            chk_eq(mon_cyc, 9, "XF + WAIT TXIDLE (frame 6 cycles) + HALT");
            ap = 0; asm(f_wait(4, 0, 0)); asm(I_HALT);
            run_prog(0, 50);
            chk_eq(mon_cyc, 2, "TXIDLE already idle");
            // IRQCLR
            t_init;
            ap = 0; asm(f_irq(2, 0)); asm(f_wait(5, 0, 2)); asm(I_HALT);
            start_prog(0); wait_cycles(6);
            chk_eq(stalled, 1, "IRQCLR stalls while IRQ pending");
            chk_eq(irq_pending, 4'b0100, "engine IRQ2 pending");
            chk_eq(n_irq2, 1, "irq_set[2] pulsed once");
            irq_host_clear(4'b0100);
            finish_prog(20);
            chk_eq(mon_cyc, 9, "IRQCLR released one cycle after the clear");
            chk_eq(n_irq0 + n_irq1 + n_irq3, 0, "other IRQ pulses not set");
            // IRQCLR on an IRQ that is not pending passes
            t_init;
            ap = 0; asm(f_irq(2, 0)); asm(f_wait(5, 0, 1)); asm(I_HALT);
            run_prog(0, 20);
            chk_eq(mon_cyc, 3, "IRQCLR other index passes at once");
            // RXIDLE
            t_init;
            ap = 0; asm(f_wait(7, 0, 0)); asm(I_HALT);
            rx_busy_force = 1'b1;
            start_prog(0); wait_cycles(4);
            chk_eq(stalled, 1, "RXIDLE stalls while rx busy");
            rx_busy_force = 1'b0;
            finish_prog(20);
            chk_eq(mon_cyc, 6, "RXIDLE released at cycle 5, HALT cycle 6");
            run_prog(0, 20);
            chk_eq(mon_cyc, 2, "RXIDLE already idle");
        end
    endtask

    // ---- XF: transmit only -------------------------------------------------------
    task test_xf_tx;
        begin
            $display("--- test_xf_tx");
            // fmt0 = 0x0337: nbits_m1=7 lsb=1 parity=1 stop=2 sb=1
            // fmt1 = 0x01CB: nbits_m1=11 lsb=0 parity=2 stop=3(->2) sb=0
            t_init;
            asm(f_xf(1,0,1,0,0,0,0)); asm(I_HALT);
            host_xy(16'h00A5, 0);
            run_prog(0, 20);
            chk_eq(n_txstart, 1, "XF T=1 X: one tx_start");
            chk_tx(0, 16'h00A5, 7, 1, 1, 1, 2, 0, 0);
            chk_eq(mon_cyc, 2, "XF accepted in 1 cycle");
            chk_eq(n_rxarm, 0, "tx only: no rx_arm");
            // profile 1, crc_en
            t_init;
            asm(f_xf(1,0,1,0,1,1,0)); asm(I_HALT);
            host_xy(16'h0F0F, 0);
            run_prog(0, 20);
            chk_tx(0, 16'h0F0F, 11, 0, 0, 2, 2, 1, 0);
            // nbits override: n=5 -> nbits_m1=4 ; n=15 -> 14 ; n=1 -> 0
            t_init;
            asm(f_xf(1,0,1,0,0,0,5)); asm(f_xf(1,0,1,0,1,0,15)); asm(f_xf(1,0,1,0,0,0,1)); asm(I_HALT);
            host_xy(16'h0012, 0);
            run_prog(0, 50);
            chk_eq(n_txstart, 3, "three frames queued");
            chk_eq(tl_nbits[0], 4, "n=5 -> nbits_m1=4");
            chk_eq(tl_nbits[1], 14, "n=15 -> nbits_m1=14 (profile 1)");
            chk_eq(tl_nbits[2], 0, "n=1 -> nbits_m1=0");
            chk_eq(tl_lsb[1], 0, "profile 1 lsb");
            // ADR source
            t_init;
            adr = 16'hC3C3;
            asm(f_xf(1,0,2,0,0,0,0)); asm(I_HALT);
            run_prog(0, 20);
            chk_tx(0, 16'hC3C3, 7, 1, 1, 1, 2, 0, 0);
            chk_eq(tl_noarb[0], 0, "T=1 (ADR source): tx_no_arb low, frame still arbitrates");
            // T=0, R=0, C=1: clock-only frame, all ones; C=1 still feeds those ones to the CRC unit
            // (spec 7: "C=1: each data bit of this frame feeds the CRC unit")
            t_init;
            asm(f_xf(0,0,1,0,0,1,0)); asm(I_HALT);
            host_xy(16'h1234, 0);
            run_prog(0, 20);
            chk_tx(0, ALL1, 7, 1, 1, 1, 2, 1, 0);
            chk_eq(tl_noarb[0], 1, "T=0 R=0: tx_no_arb (listen-only frame)");
            // CRC source: fields from crc config, no start/parity/stop, crc_en 0 even with C=1
            t_init;
            crc_width_m1 = 4'd9; crc_reflect = 1'b1;
            asm(f_xf(1,0,3,0,0,1,0)); asm(I_HALT);
            run_prog(0, 20);
            chk_tx(0, 16'h0000, 9, 1, 0, 0, 0, 0, 1);
            t_init;
            crc_width_m1 = 4'd4; crc_reflect = 1'b0;
            asm(f_xf(1,0,3,0,1,0,3)); asm(I_HALT);          // n=3 must be ignored for CRC source
            run_prog(0, 20);
            chk_tx(0, 16'h0000, 4, 0, 0, 0, 0, 0, 1);
            // TX FIFO source: pops on accept, order preserved, stalls when empty
            t_init;
            txf_put(16'h0101); txf_put(16'h0202);
            asm(f_xf(1,0,0,0,0,0,0)); asm(f_xf(1,0,0,0,0,0,0)); asm(f_xf(1,0,0,0,0,0,0)); asm(I_HALT);
            start_prog(0);
            wait_cycles(5);
            chk_eq(stalled, 1, "XF FIFO source stalls when FIFO empty");
            chk_eq(pc, 2, "third XF waiting");
            chk_eq(n_txstart, 2, "two frames accepted so far");
            chk_eq(n_txpop, 2, "two pops");
            txf_put(16'h0303);
            finish_prog(30);
            chk_eq(n_txpop, 3, "three pops");
            chk_eq(tl_data[0], 16'h0101, "FIFO frame 0"); chk_eq(tl_data[1], 16'h0202, "FIFO frame 1");
            chk_eq(tl_data[2], 16'h0303, "FIFO frame 2");
            // queued back-to-back: accept at 1, 2 (slot) and when the slot frees
            t_init;
            txf_put(16'h0A0A); txf_put(16'h0B0B); txf_put(16'h0C0C);
            asm(f_xf(1,0,0,0,0,0,0)); asm(f_xf(1,0,0,0,0,0,0)); asm(f_xf(1,0,0,0,0,0,0)); asm(I_HALT);
            run_prog(0, 50);
            chk_eq(tl_cyc[0], 1, "frame0 accepted in cycle 1");
            chk_eq(tl_cyc[1], 2, "frame1 queued in cycle 2 (one-deep slot)");
            chk_eq(tl_cyc[2], 8, "frame2 waits for slot");
            chk_eq(mon_cyc, 9, "3 queued frames + HALT");
            chk_eq(tl_data[2], 16'h0C0C, "queued frame 2 data");
            // tx not ready: stall
            t_init;
            hold_ready_low = 1'b1;
            asm(f_xf(1,0,1,0,0,0,0)); asm(I_HALT);
            host_xy(16'h0042, 0);
            start_prog(0); wait_cycles(6);
            chk_eq(stalled, 1, "XF stalls while tx_ready low"); chk_eq(n_txstart, 0, "no start while not ready");
            hold_ready_low = 1'b0;
            finish_prog(20);
            chk_eq(n_txstart, 1, "started once ready"); chk_eq(mon_cyc, 8, "XF accepted at cycle 7 + HALT");
        end
    endtask

    // ---- XF: synchronous full duplex -------------------------------------------------
    task test_xf_sync;
        begin
            $display("--- test_xf_sync");
            // word to X (dd=1)
            t_init;
            rxw_list[0] = 16'h5A5A;
            asm(f_xf(1,1,1,1,0,0,0)); asm(I_HALT);
            host_xy(16'h00F0, 0);
            run_prog(0, 50);
            chk_eq(n_txstart, 1, "sync XF: tx_start"); chk_eq(n_rxarm, 1, "sync XF: rx_arm");
            chk_eq(tl_cyc[0], rl_cyc[0], "tx_start and rx_arm in the same cycle");
            chk_tx(0, 16'h00F0, 7, 1, 1, 1, 2, 0, 0);
            chk_rx(0, 0, 0, 7, 1, 0, 0, 0, 0);
            chk_eq(x, 16'h5A5A, "rx word routed to X");
            chk_eq(n_rxpush, 0, "dd=1 does not push");
            chk_eq(mon_cyc, 6, "sync XF = 2 + rx_delay cycles, + HALT");
            // word to RX FIFO (dd=0), profile 1, nbits override
            t_init;
            rxw_list[0] = 16'h1234;
            asm(f_xf(1,1,2,0,1,0,6)); asm(I_HALT);
            adr = 16'h0077;
            host_xy(16'h0099, 0);
            run_prog(0, 50);
            chk_eq(n_rxpush, 1, "dd=0 pushes"); chk_eq(pl_data[0], 16'h1234, "pushed word");
            chk_eq(x, 16'h0099, "X unchanged for dd=0");
            chk_tx(0, 16'h0077, 5, 0, 0, 2, 2, 0, 0);
            chk_rx(0, 0, 0, 5, 0, 0, 0, 0, 0);
            // discard (dd=2, dd=3)
            t_init;
            tx_delay = 1;
            asm(f_xf(1,1,1,2,0,0,0)); asm(f_xf(1,1,1,3,0,0,0)); asm(I_HALT);
            host_xy(16'h0033, 0);
            run_prog(0, 80);
            chk_eq(n_rxpush, 0, "dd=2/3: no push"); chk_eq(x, 16'h0033, "dd=2/3: X unchanged");
            chk_eq(n_rxarm, 2, "two arms"); chk_eq(mon_cyc, 2 * 5 + 1, "two sync XF + HALT");
            // T=0: all ones, still arms
            t_init;
            asm(f_xf(0,1,1,1,0,1,0)); asm(I_HALT);
            run_prog(0, 50);
            chk_tx(0, ALL1, 7, 1, 1, 1, 2, 0, 0);
            chk_rx(0, 0, 0, 7, 1, 0, 0, 0, 1);     // T=0, C=1: rx bits feed the CRC
            chk_eq(tl_noarb[0], 1, "T=0 R=1: tx_no_arb");
            chk_eq(x, 16'h5A5A, "T=0 R=1: word received");
            // T=1,R=1,C=1: tx feeds crc, rx does not
            t_init;
            asm(f_xf(1,1,1,2,0,1,0)); asm(I_HALT);
            run_prog(0, 50);
            chk_eq(tl_noarb[0], 0, "T=1 R=1: tx_no_arb low");
            chk_eq(tl_crcen[0], 1, "T=1 R=1 C=1: tx_crc_en"); chk_eq(rl_crcen[0], 0, "T=1 R=1 C=1: rx_crc_en off");
            // CRC source with rx
            t_init;
            crc_width_m1 = 4'd7; crc_reflect = 1'b1;
            asm(f_xf(1,1,3,2,0,0,0)); asm(I_HALT);
            run_prog(0, 50);
            chk_tx(0, 16'h0000, 7, 1, 0, 0, 0, 0, 1);
            // waits for tx_idle: previous frame busy for 6 cycles
            t_init;
            rxw_list[0] = 16'h1234;
            asm(f_xf(1,0,1,0,0,0,0)); asm(f_xf(1,1,2,0,0,0,0)); asm(I_HALT);
            adr = 16'h0055;
            host_xy(16'h00E1, 0);
            run_prog(0, 80);
            chk_eq(tl_cyc[1], 8, "sync XF waits for tx_idle"); chk_eq(rl_cyc[0], 8, "rx armed with it");
            chk_eq(mon_cyc, 13, "wait for idle + 5 + HALT");
            chk_eq(pl_data[0], 16'h1234, "rx word pushed");
            // waits for rx idle
            t_init;
            rx_busy_force = 1'b1;
            asm(f_xf(1,1,1,1,0,0,0)); asm(I_HALT);
            start_prog(0); wait_cycles(5);
            chk_eq(stalled, 1, "sync XF stalls while rx busy"); chk_eq(n_txstart, 0, "no tx start while rx busy");
            rx_busy_force = 1'b0;
            finish_prog(50);
            chk_eq(n_txstart, 1, "tx started after rx idle");
            // FIFO source empty: waits
            t_init;
            asm(f_xf(1,1,0,1,0,0,0)); asm(I_HALT);
            start_prog(0); wait_cycles(5);
            chk_eq(stalled, 1, "sync XF with empty FIFO stalls"); chk_eq(n_rxarm, 0, "no rx arm yet");
            txf_put(16'h0BAD);
            finish_prog(50);
            chk_eq(tl_data[0], 16'h0BAD, "FIFO data used"); chk_eq(n_txpop, 1, "one pop");
            // arbitration lost during the rx wait
            t_init;
            rx_delay = 20;
            asm(f_xf(1,1,1,1,0,0,0)); asm(f_jmp(13, 8'h40)); asm(I_HALT);
            host_xy(16'h00C4, 0);
            start_prog(0); wait_cycles(5);
            chk_eq(stalled, 1, "waiting for rx_done");
            inj(6);
            finish_prog(50);
            chk_eq(pc, 7'h41, "arb lost sets ARB flag (JMP 13 taken)");
            chk_eq(n_fabort, 1, "framer_abort pulsed on arb lost");
            chk_eq(mon_cyc, 8, "XF retires at the arb-lost cycle");
            wait_stubs_idle;
            chk_eq(x, 16'h00C4, "no word routed after arb lost"); chk_eq(n_rxpush, 0, "no push after arb lost");
        end
    endtask

    // ---- XF: asynchronous receive --------------------------------------------------------
    task test_xf_async;
        begin
            $display("--- test_xf_async");
            // fmt1 = UART-like async: async, sb, stop=1, par=1, lsb, nbits_m1=7
            // fmt0 = async packet: pkt, async, nbits_m1 = 15
            // word -> X
            t_init;
            fmt1 = 16'h06B7; fmt0 = 16'h0C0F;
            rxw_list[0] = 16'h00C3;
            asm(f_xf(1,1,1,1,1,0,0)); asm(I_HALT);
            host_xy(16'h0001, 0);
            run_prog(0, 50);
            chk_eq(n_txstart, 0, "async rx: no tx_start (T ignored)");
            chk_eq(n_rxarm, 1, "async rx: one arm");
            chk_rx(0, 1, 0, 7, 1, 1, 1, 1, 0);
            chk_eq(x, 16'h00C3, "async word to X");
            chk_eq(mon_cyc, 6, "async XF = 2 + rx_delay, + HALT");
            // word -> FIFO, discard
            t_init;
            fmt1 = 16'h06B7; fmt0 = 16'h0C0F;
            asm(f_xf(0,1,0,0,1,0,0)); asm(f_xf(0,1,0,2,1,0,0)); asm(f_xf(0,1,0,3,1,0,0)); asm(I_HALT);
            rxw_list[0] = 16'h0011; rxw_list[1] = 16'h0022; rxw_list[2] = 16'h0033;
            host_xy(16'h0077, 0);
            run_prog(0, 80);
            chk_eq(n_rxpush, 1, "only dd=0 pushes"); chk_eq(pl_data[0], 16'h0011, "FIFO word");
            chk_eq(x, 16'h0077, "X untouched"); chk_eq(n_rxarm, 3, "three arms");
            // packet profile, crc_en, nbits override
            t_init;
            fmt1 = 16'h06B7; fmt0 = 16'h0C0F;
            asm(f_xf(1,1,2,1,0,1,0)); asm(f_xf(1,1,2,1,0,0,9)); asm(I_HALT);
            run_prog(0, 80);
            chk_rx(0, 1, 1, 15, 0, 0, 0, 0, 1);
            chk_rx(1, 1, 1, 8, 0, 0, 0, 0, 0);
            chk_eq(n_txstart, 0, "packet rx: no tx");
            // waits for rx idle
            t_init;
            fmt1 = 16'h06B7;
            rx_busy_force = 1'b1;
            asm(f_xf(0,1,0,2,1,0,0)); asm(I_HALT);
            start_prog(0); wait_cycles(5);
            chk_eq(stalled, 1, "async XF stalls while rx busy"); chk_eq(n_rxarm, 0, "no arm while busy");
            rx_busy_force = 1'b0;
            finish_prog(50);
            chk_eq(n_rxarm, 1, "armed once idle");
            // EOP: eop+done without word; EOP flag set; no routing
            t_init;
            fmt0 = 16'h0C0F;
            rxm_list[0] = 1;
            asm(f_xf(0,1,0,0,0,0,0)); asm(f_jmp(15, 8'h40)); asm(I_HALT);
            run_prog(0, 50);
            chk_eq(pc, 7'h41, "EOP flag set after async arm ended by EOP");
            chk_eq(n_rxpush, 0, "no word on EOP");
            // EOP cleared at next arm
            t_init;
            fmt0 = 16'h0C0F;
            rxm_list[0] = 1; rxm_list[1] = 0;
            asm(f_xf(0,1,0,2,0,0,0)); asm(f_xf(0,1,0,2,0,0,0)); asm(f_jmp(15, 8'h40)); asm(I_HALT);
            run_prog(0, 80);
            chk_eq(pc, 4, "EOP flag cleared at the next async arm");
            t_init;
            fmt0 = 16'h0C0F;
            rxm_list[0] = 0; rxm_list[1] = 1;
            asm(f_xf(0,1,0,2,0,0,0)); asm(f_xf(0,1,0,2,0,0,0)); asm(f_jmp(15, 8'h40)); asm(I_HALT);
            run_prog(0, 80);
            chk_eq(pc, 7'h41, "EOP flag from second arm");
            // timeout
            t_init;
            fmt1 = 16'h06B7;
            rxm_list[0] = 2;
            asm(f_xf(0,1,0,1,1,0,0)); asm(f_jmp(14, 8'h40)); asm(I_HALT);
            host_xy(16'h0066, 0);
            run_prog(0, 50);
            chk_eq(pc, 7'h41, "TMO flag set on timeout"); chk_eq(x, 16'h0066, "no word on timeout");
            // error modes: parity / frame / stuff / overrun set RXERR but the word is delivered
            for (k = 3; k <= 6; k = k + 1) begin
                t_init;
                fmt1 = 16'h06B7;
                rxm_list[0] = k; rxw_list[0] = 16'h0040 + k;
                asm(f_xf(0,1,0,1,1,0,0)); asm(f_jmp(11, 8'h40)); asm(I_HALT);
                run_prog(0, 50);
                chk_eq(pc, 7'h41, "error mode sets RXERR");
                chk_eq(x, 16'h0040 + k, "word delivered with error");
            end
            // crc_err_pulse
            t_init;                                   // C=1, EOP, crc bad -> pulse
            fmt0 = 16'h0C0F; crc_ok = 1'b0; rxm_list[0] = 1;
            asm(f_xf(0,1,0,2,0,1,0)); asm(I_HALT);
            run_prog(0, 50);
            chk_eq(n_crcerr, 1, "crc_err_pulse on EOP with bad CRC");
            t_init;                                   // crc good -> none
            fmt0 = 16'h0C0F; crc_ok = 1'b1; rxm_list[0] = 1;
            asm(f_xf(0,1,0,2,0,1,0)); asm(I_HALT);
            run_prog(0, 50);
            chk_eq(n_crcerr, 0, "no crc_err_pulse when CRC ok");
            t_init;                                   // C=0 -> none
            fmt0 = 16'h0C0F; crc_ok = 1'b0; rxm_list[0] = 1;
            asm(f_xf(0,1,0,2,0,0,0)); asm(I_HALT);
            run_prog(0, 50);
            chk_eq(n_crcerr, 0, "no crc_err_pulse when crc_en=0");
            t_init;                                   // plain word (no EOP) -> none
            fmt0 = 16'h0C0F; crc_ok = 1'b0; rxm_list[0] = 0;
            asm(f_xf(0,1,0,2,0,1,0)); asm(I_HALT);
            run_prog(0, 50);
            chk_eq(n_crcerr, 0, "no crc_err_pulse without EOP");
            t_init;                                   // word + EOP in the same cycle
            fmt0 = 16'h0C0F; crc_ok = 1'b0; rxm_list[0] = 7;
            asm(f_xf(0,1,0,1,0,1,0)); asm(I_HALT);
            run_prog(0, 50);
            chk_eq(n_crcerr, 1, "crc_err_pulse with word+EOP");
            chk_eq(x, 16'h5A5A, "word delivered with EOP");
            // EOP seen earlier in the arm than done
            t_init;
            fmt0 = 16'h0C0F; crc_ok = 1'b0; rxm_list[0] = 0; rx_delay = 8;
            asm(f_xf(0,1,0,2,0,1,0)); asm(I_HALT);
            start_prog(0); wait_cycles(4);
            inj(4);
            finish_prog(50);
            chk_eq(n_crcerr, 1, "crc_err_pulse when EOP precedes done");
            // rx FIFO full: engine still pushes, buffer drops (rx_dropped counted by FIFO model)
            t_init;
            fmt1 = 16'h06B7;
            asm(f_xf(0,1,0,0,1,0,0)); asm(f_xf(0,1,0,0,1,0,0)); asm(f_xf(0,1,0,0,1,0,0));
            asm(f_xf(0,1,0,0,1,0,0)); asm(f_xf(0,1,0,0,1,0,0)); asm(I_HALT);
            run_prog(0, 120);
            chk_eq(n_rxpush, 5, "5 pushes attempted"); chk_eq(rx_dropped, 1, "fifth word dropped by the buffer");
        end
    endtask

    // ---- MOV PULL / PUSH ---------------------------------------------------------------------
    task test_mov_fifo;
        reg [BUS_W-1:0] v;
        begin
            $display("--- test_mov_fifo");
            t_init;
            asm(f_mov(0)); asm(f_mov(0)); asm(I_HALT);
            txf_put(16'h1111);
            start_prog(0); wait_cycles(3);
            chk_eq(stalled, 1, "PULL stalls when FIFO empty"); chk_eq(x, 16'h1111, "first PULL took data");
            chk_eq(n_txpop, 1, "one pop so far");
            txf_put(16'h2222);
            finish_prog(20);
            chk_eq(x, 16'h2222, "second PULL data"); chk_eq(n_txpop, 2, "two pops");
            // PULL with data present: 1 cycle
            t_init;
            asm(f_mov(0)); asm(I_HALT);
            txf_put(16'h3333);
            run_prog(0, 10);
            chk_eq(mon_cyc, 2, "PULL = 1 cycle"); chk_eq(x, 16'h3333, "PULL data");
            // PUSH: fill the 4-deep FIFO model then a 5th stalls
            t_init;
            asm(f_mov(1)); asm(f_mov(1)); asm(f_mov(1)); asm(f_mov(1)); asm(f_mov(1)); asm(I_HALT);
            host_xy(16'h0ABC, 0);
            start_prog(0); wait_cycles(7);
            chk_eq(stalled, 1, "PUSH stalls when RX FIFO full"); chk_eq(n_rxpush, 4, "four pushes done");
            rxf_get(v);
            chk_eq(v, 16'h0ABC, "pushed data = X");
            finish_prog(20);
            chk_eq(n_rxpush, 5, "fifth push after pop");
            // PUSH with forced full
            t_init;
            asm(f_mov(1)); asm(I_HALT);
            rxf_full_force = 1'b1;
            start_prog(0); wait_cycles(4);
            chk_eq(stalled, 1, "PUSH stalls while rxf_full"); chk_eq(n_rxpush, 0, "no push while full");
            rxf_full_force = 1'b0;
            finish_prog(10);
            chk_eq(n_rxpush, 1, "push when space"); chk_eq(mon_cyc, 6, "PUSH released at cycle 5, HALT 6");
        end
    endtask

    // ---- IRQ ----------------------------------------------------------------------------------
    task test_irq;
        begin
            $display("--- test_irq");
            t_init;
            asm(f_irq(0,0)); asm(f_irq(1,0)); asm(f_irq(2,0)); asm(f_irq(3,0)); asm(I_HALT);
            run_prog(0, 20);
            chk_eq(n_irq0, 1, "IRQ0 once"); chk_eq(n_irq1, 1, "IRQ1 once");
            chk_eq(n_irq2, 1, "IRQ2 once"); chk_eq(n_irq3, 1, "IRQ3 once");
            chk_eq(mon_cyc, 5, "IRQ no-wait = 1 cycle");
            chk_eq(irq_pending, 4'hF, "status holds the four events");
            // IRQ with wait: stalls until host clears
            t_init;
            asm(f_irq(1,1)); asm(I_HALT);
            start_prog(0); wait_cycles(5);
            chk_eq(stalled, 1, "IRQ w stalls"); chk_eq(n_irq1, 1, "single pulse while stalled");
            irq_host_clear(4'b0010);
            finish_prog(20);
            chk_eq(mon_cyc, 8, "IRQ w retires the cycle after the clear is seen; + HALT");
            chk_eq(n_irq1, 1, "still a single pulse");
            // immediate clear
            t_init;
            asm(f_irq(3,1)); asm(I_HALT);
            start_prog(0); wait_cycles(1);
            irq_host_clear(4'b1000);
            finish_prog(20);
            chk_eq(mon_cyc, 4, "IRQ w with fast host clear");
            // other IRQ pending does not release the wait
            t_init;
            asm(f_irq(2,1)); asm(I_HALT);
            start_prog(0); wait_cycles(3);
            irq_host_clear(4'b0001);
            wait_cycles(3);
            chk_eq(stalled, 1, "clearing another IRQ does not release");
            irq_host_clear(4'b0100);
            finish_prog(20);
            chk_eq(running, 0, "released after right clear");
        end
    endtask

    // ---- CTL -----------------------------------------------------------------------------------
    task ctl_run(input [7:0] bits);
        begin
            ap = 0; asm(f_ctl(bits)); asm(I_HALT);
            mon_clear;
            run_prog(0, 20);
            chk_eq(mon_cyc, 2, "CTL = 1 cycle");
        end
    endtask

    task test_ctl;
        begin
            $display("--- test_ctl");
            t_init;
            chk_eq(crc_sel, 0, "crc_sel reset 0");
            ctl_run(8'h03);
            chk_eq(n_crcinit, 1, "crc_init pulse"); chk_eq(cinit_sel, 1, "crc_sel already new in the (registered) init cycle");
            chk_eq(crc_sel, 1, "crc_sel latched after");
            chk_eq(n_crst + n_arxon + n_arxoff + n_rxflush + n_fabort, 0, "only crc_init");
            ctl_run(8'h02);
            chk_eq(n_crcinit, 0, "no init"); chk_eq(crc_sel, 1, "bit1 without bit0 keeps crc_sel");
            ctl_run(8'h01);
            chk_eq(n_crcinit, 1, "init"); chk_eq(cinit_sel, 0, "init with sel=0"); chk_eq(crc_sel, 0, "crc_sel back to 0");
            ctl_run(8'h04);
            chk_eq(n_crst, 1, "coding_reset"); chk_eq(n_crcinit + n_arxon + n_arxoff + n_rxflush + n_fabort, 0, "only coding_reset");
            ctl_run(8'h10);
            chk_eq(n_arxon, 1, "auto_rx_on"); chk_eq(n_crcinit + n_crst + n_arxoff + n_rxflush + n_fabort, 0, "only auto_rx_on");
            ctl_run(8'h20);
            chk_eq(n_arxoff, 1, "auto_rx_off"); chk_eq(n_crcinit + n_crst + n_arxon + n_rxflush + n_fabort, 0, "only auto_rx_off");
            ctl_run(8'h40);
            chk_eq(n_rxflush, 1, "rx_flush"); chk_eq(n_crcinit + n_crst + n_arxon + n_arxoff + n_fabort, 0, "only rx_flush");
            ctl_run(8'h80);
            chk_eq(n_fabort, 1, "framer_abort"); chk_eq(n_crcinit + n_crst + n_arxon + n_arxoff + n_rxflush, 0, "only framer_abort");
            ctl_run(8'h08);
            chk_eq(n_crcinit + n_crst + n_arxon + n_arxoff + n_rxflush + n_fabort, 0, "clr_err has no external strobe");
            ctl_run(8'hFF);
            chk_eq(n_crcinit, 1, "all: init"); chk_eq(n_crst, 1, "all: crst"); chk_eq(n_arxon, 1, "all: arx on");
            chk_eq(n_arxoff, 1, "all: arx off"); chk_eq(n_rxflush, 1, "all: flush"); chk_eq(n_fabort, 1, "all: abort");
            chk_eq(crc_sel, 1, "all: crc_sel=1");
            ctl_run(8'h00);
            chk_eq(crc_sel, 1, "CTL 0 leaves crc_sel");
        end
    endtask

    // ---- CALL / RET / loops ------------------------------------------------------------------------
    task test_call_ret;
        begin
            $display("--- test_call_ret");
            t_init;
            asm(f_call(4));             // 0
            asm(f_ld(1, 8'd7));         // 1
            asm(I_HALT);                // 2
            asm(I_NOP);                 // 3
            asm(f_ld(0, 8'd9));         // 4
            asm(I_RET);                 // 5
            run_prog(0, 30);
            chk_eq(x, 9, "subroutine ran"); chk_eq(y, 7, "returned to pc+1");
            chk_eq(mon_cyc, 5, "CALL LD RET LD HALT = 5 cycles");
            chk_eq(pc, 3, "final pc");
            // CALL twice from different places, one LR
            t_init;
            asm(f_call(6)); asm(f_call(6)); asm(I_HALT); asm(I_NOP); asm(I_NOP); asm(I_NOP);
            asm(I_NOP); asm(I_RET);
            run_prog(0, 30);
            chk_eq(mon_cyc, 7, "two calls: CALL NOP RET CALL NOP RET HALT");
            chk_eq(pc, 3, "second return");
            // LR value: RET from step with LR set by a CALL at 3
            t_init;
            ap = 3; asm(f_call(20));
            ap = 20; asm(I_RET);
            ap = 4; asm(I_HALT);
            run_prog(3, 20);
            chk_eq(pc, 5, "RET returned to 4 (HALT), pc 5 after HALT");
            // JMP X-- loop: X=3 -> body runs 4 times
            t_init;
            asm(f_ld(0, 8'd3)); asm(I_NOP); asm(f_jmp(3, 8'd1)); asm(I_HALT);
            run_prog(0, 50);
            chk_eq(mon_cyc, 1 + 4 * 2 + 1, "X-- loop cycles");
            chk_eq(x, ALL1, "X wrapped after loop");
            // Y-- loop
            t_init;
            asm(f_ld(1, 8'd5)); asm(f_set(1, 1, 1)); asm(f_jmp(4, 8'd1)); asm(I_HALT);
            run_prog(0, 80);
            chk_eq(n_setwe, 6, "Y-- loop body count"); chk_eq(y, ALL1, "Y wrapped");
        end
    endtask

    // ---- halt_req --------------------------------------------------------------------------------
    task test_halt_req;
        begin
            $display("--- test_halt_req");
            // during WAIT TXNE stall
            t_init;
            asm(f_wait(3,0,0)); asm(I_HALT);
            start_prog(0); wait_cycles(5);
            chk_eq(stalled, 1, "stalled before halt_req");
            halt_pulse_req;
            chk_eq(running, 0, "halt_req stops engine"); chk_eq(stalled, 0, "not stalled after halt");
            chk_eq(pc, 0, "pc held at halted instruction"); chk_eq(n_halt, 0, "halt_req gives no halt_pulse");
            // restart works and completes
            txf_put(16'h0001);
            run_prog(0, 20);
            chk_eq(pc, 2, "restart after halt_req completes");
            // during sync XF wait for rx
            t_init;
            rx_delay = 30;
            asm(f_xf(1,1,1,1,0,0,0)); asm(I_HALT);
            host_xy(16'h00CC, 0);
            start_prog(0); wait_cycles(8);
            halt_pulse_req;
            chk_eq(running, 0, "halted during rx wait"); chk_eq(n_txstart, 1, "tx had started"); chk_eq(n_rxarm, 1, "rx armed");
            wait_stubs_idle;
            chk_eq(x, 16'h00CC, "word arriving while halted is not routed"); chk_eq(n_rxpush, 0, "no push");
            // restart the same XF afterwards (rx idle again)
            run_prog(0, 80);
            chk_eq(x, 16'h5A5A + 1, "XF completes after restart (second arm word)");
            // halt_req in the cycle the XF would be accepted: no side effects
            t_init;
            hold_ready_low = 1'b1;
            asm(f_xf(1,0,1,0,0,0,0)); asm(I_HALT);
            start_prog(0); wait_cycles(4);
            chk_eq(stalled, 1, "XF stalled (not ready)");
            hold_ready_low = 1'b0; halt_req = 1'b1;
            @(negedge clk);
            halt_req = 1'b0;
            chk_eq(running, 0, "halted"); chk_eq(n_txstart, 0, "no tx_start in the halt cycle");
            // level halt_req blocks run_start
            t_init;
            asm(I_NOP); asm(I_HALT);
            halt_req = 1'b1;
            start_prog(0);
            wait_cycles(3);
            chk_eq(running, 0, "run_start ignored while halt_req held");
            halt_req = 1'b0;
            run_prog(0, 10);
            chk_eq(pc, 2, "runs after halt_req released");
            // halt during PULL stall: no pop
            t_init;
            asm(f_mov(0)); asm(I_HALT);
            start_prog(0); wait_cycles(3);
            halt_pulse_req;
            txf_put(16'h0DAD);
            wait_cycles(3);
            chk_eq(running, 0, "halted during PULL"); chk_eq(n_txpop, 0, "no pop while halted"); chk_eq(x, 0, "X not loaded");
            run_prog(0, 10);
            chk_eq(x, 16'h0DAD, "PULL completes after restart"); chk_eq(n_txpop, 1, "one pop");
            // halt_req held (level) while running stops immediately
            t_init;
            asm(f_wait(6,0,50)); asm(I_HALT);
            start_prog(0); wait_cycles(2);
            halt_req = 1'b1;
            wait_cycles(2);
            chk_eq(running, 0, "level halt_req halts");
            halt_req = 1'b0;
            // IRQ w stall aborted
            t_init;
            asm(f_irq(0,1)); asm(I_HALT);
            start_prog(0); wait_cycles(4);
            halt_pulse_req;
            chk_eq(running, 0, "halt aborts IRQ wait");
        end
    endtask

    // ---- single step ----------------------------------------------------------------------------------
    task test_step;
        begin
            $display("--- test_step");
            t_init;
            asm(I_NOP); asm(f_ld(0, 8'd5)); asm(f_wait(6,0,3)); asm(f_xf(1,0,2,0,0,0,0)); asm(I_HALT); asm(f_ld(1, 8'd1));
            adr = 16'h0066;
            do_step(10); chk_eq(pc, 1, "step NOP"); chk_eq(mon_cyc, 1, "NOP step 1 cycle"); chk_eq(running, 0, "halted after step");
            do_step(10); chk_eq(pc, 2, "step LD"); chk_eq(x, 5, "LD executed");
            do_step(10); chk_eq(pc, 3, "step WAIT CYCLES 3"); chk_eq(mon_cyc, 4, "WAIT CYCLES 3 = 4 cycles in a step");
            do_step(10); chk_eq(pc, 4, "step XF"); chk_eq(n_txstart, 1, "XF executed once in step"); chk_eq(mon_cyc, 1, "XF 1 cycle");
            chk_eq(n_halt, 0, "no halt pulse yet");
            do_step(10); chk_eq(pc, 5, "step HALT"); chk_eq(n_halt, 1, "HALT in step raises halt_pulse");
            do_step(10); chk_eq(pc, 6, "step after HALT executes next instruction"); chk_eq(y, 1, "LD Y");
            // step while stalled: runs until the instruction retires
            t_init;
            asm(f_wait(3,0,0)); asm(I_HALT);
            start_step;
            wait_cycles(5);
            chk_eq(running, 1, "step in progress while stalled"); chk_eq(stalled, 1, "stalled in step");
            txf_put(16'h0001);
            finish_prog(10);
            chk_eq(pc, 1, "step completed after release"); chk_eq(running, 0, "halted after the step");
            // step ignored while running
            t_init;
            asm(f_wait(6,0,10)); asm(I_HALT);
            start_prog(0); wait_cycles(2);
            step = 1'b1; @(negedge clk); step = 1'b0;
            finish_prog(50);
            chk_eq(mon_cyc, 12, "step while running does not alter execution");
            chk_eq(pc, 2, "ends normally");
            // step aborted by halt_req
            t_init;
            asm(f_wait(3,0,0)); asm(I_HALT);
            start_step; wait_cycles(3);
            halt_pulse_req;
            chk_eq(running, 0, "halt_req aborts a step"); chk_eq(pc, 0, "pc unchanged");
            // step + run_start
            t_init;
            asm(f_wait(6,0,3)); asm(I_HALT);
            start_step;
            wait_cycles(1);
            finish_prog(20);
            chk_eq(pc, 1, "step of CYCLES wait");
        end
    endtask

    // ---- illegal opcodes ---------------------------------------------------------------------------------
    task test_illegal;
        integer op_;
        begin
            $display("--- test_illegal");
            for (op_ = 11; op_ <= 14; op_ = op_ + 1) begin
                t_init;
                asm({op_[3:0], 12'h123});
                run_prog(0, 10);
                chk_eq(fault, 1, "illegal opcode sets fault");
                chk_eq(running, 0, "illegal opcode halts");
                chk_eq(pc, 0, "pc stays on the illegal word");
                chk_eq(n_fault, 1, "fault_pulse once");
                chk_eq(n_halt, 0, "no halt_pulse for fault");
                chk_eq(mon_cyc, 1, "fault in 1 cycle");
                wait_cycles(3);
                chk_eq(fault, 1, "fault stays set while halted");
            end
            // fault cleared by next run_start
            ap = 0; asm(I_NOP); asm(I_HALT);
            run_prog(0, 10);
            chk_eq(fault, 0, "run_start clears fault");
            chk_eq(pc, 2, "valid program runs");
            // illegal in single step
            t_init;
            asm(16'hC000);
            do_step(10);
            chk_eq(fault, 1, "step of illegal faults"); chk_eq(n_fault, 1, "fault_pulse in step");
            // soft_rst clears fault
            soft_reset;
            chk_eq(fault, 0, "soft_rst clears fault");
            // illegal word after valid instructions
            t_init;
            asm(f_ld(0, 8'd3)); asm(16'hE000); asm(f_ld(0, 8'd4)); asm(I_HALT);
            run_prog(0, 10);
            chk_eq(x, 3, "executed up to the illegal word"); chk_eq(pc, 1, "stopped at illegal word");
        end
    endtask

    // ---- soft_rst / run_start details ----------------------------------------------------------------------
    task test_reset_run;
        begin
            $display("--- test_reset_run");
            // soft_rst clears X, Y, LR, pc, crc_sel
            t_init;
            asm(f_call(4)); asm(I_HALT); asm(I_NOP); asm(I_NOP); asm(f_ctl(8'h03)); asm(I_RET);
            host_xy(16'h1111, 16'h2222);
            run_prog(0, 30);
            chk_eq(crc_sel, 1, "crc_sel set"); chk_eq(pc, 2, "ended");
            soft_reset;
            chk_eq(x, 0, "soft_rst clears X"); chk_eq(y, 0, "soft_rst clears Y"); chk_eq(pc, 0, "soft_rst clears pc");
            chk_eq(crc_sel, 0, "soft_rst clears crc_sel");
            ap = 0; asm(I_RET);
            do_step(5);
            chk_eq(pc, 0, "soft_rst cleared LR (RET goes to 0)");
            // spec-01: host X / Y writes while soft_rst is held (GEN = 0, engine reads as halted) win
            // over the soft-reset clear and survive the release of soft_rst
            t_init;
            @(negedge clk); soft_rst = 1'b1;
            @(negedge clk);
            host_xy(16'h4321, 16'h8765);
            chk_eq(x, 16'h4321, "X write while soft_rst held"); chk_eq(y, 16'h8765, "Y write while soft_rst held");
            @(negedge clk); @(negedge clk);
            chk_eq(x, 16'h4321, "X kept while soft_rst stays high"); chk_eq(y, 16'h8765, "Y kept while soft_rst stays high");
            soft_rst = 1'b0;
            @(negedge clk); @(negedge clk);
            chk_eq(x, 16'h4321, "X survives the release of soft_rst"); chk_eq(y, 16'h8765, "Y survives the release of soft_rst");
            ap = 0; asm(I_NOP); asm(I_HALT);
            run_prog(0, 10);
            chk_eq(x, 16'h4321, "preloaded X visible to the program"); chk_eq(y, 16'h8765, "preloaded Y kept");
            soft_reset;
            chk_eq(x, 0, "a later soft reset still clears X"); chk_eq(y, 0, "a later soft reset still clears Y");
            // run_start keeps X and Y
            t_init;
            asm(I_NOP); asm(I_HALT);
            host_xy(16'h1357, 16'h2468);
            run_prog(0, 10);
            chk_eq(x, 16'h1357, "run_start keeps X"); chk_eq(y, 16'h2468, "run_start keeps Y");
            // soft_rst mid-run
            t_init;
            asm(f_wait(6,0,100)); asm(I_HALT);
            host_xy(16'h0009, 0);
            start_prog(0); wait_cycles(4);
            soft_reset;
            chk_eq(running, 0, "soft_rst stops engine"); chk_eq(pc, 0, "soft_rst pc"); chk_eq(x, 0, "soft_rst x");
            // run_start while running restarts at start_pc
            t_init;
            asm(f_wait(6,0,100)); asm(I_HALT);
            ap = 8; asm(I_NOP); asm(I_HALT);
            start_prog(0); wait_cycles(4);
            start_pc = 8; run_start = 1'b1;
            @(negedge clk); run_start = 1'b0;
            finish_prog(20);
            chk_eq(pc, 10, "run_start while running restarts at start_pc");
            // stub interplay: IRQ wait state cleared by restart
            t_init;
            asm(f_irq(0,1)); asm(I_HALT);
            ap = 8; asm(I_NOP); asm(I_HALT);
            start_prog(0); wait_cycles(4);
            start_pc = 8; run_start = 1'b1;
            @(negedge clk); run_start = 1'b0;
            finish_prog(20);
            chk_eq(pc, 10, "restart out of an IRQ wait");
            // start_pc nonzero then a second run from 0 does not inherit wait state
            t_init;
            asm(f_wait(6,0,5)); asm(I_HALT);
            start_prog(0); wait_cycles(3);
            halt_pulse_req;
            run_prog(0, 30);
            chk_eq(mon_cyc, 7, "WAIT restarted from scratch after halt (n+1 + HALT)");
        end
    endtask

    // ---- instruction timing: 1 cycle per non-stalling instruction ------------------------------------------
    task test_timing;
        begin
            $display("--- test_timing");
            t_init;
            adr = 16'h0001;
            asm(I_NOP); asm(f_set(1,1,1)); asm(f_wait(6,0,0)); asm(f_wait(0,0,0)); asm(f_wait(1,0,0));
            asm(f_wait(2,1,0)); asm(f_wait(4,0,0)); asm(f_wait(7,0,0));
            asm(f_xf(0,0,0,0,0,0,0)); asm(f_jmp(0, 8'd10)); asm(f_ld(0, 8'd1)); asm(f_ld(1, 8'd2));
            asm(f_mov(2)); asm(f_mov(3)); asm(f_mov(4)); asm(f_irq(0,0)); asm(f_ctl(8'h08)); asm(f_call(18));
            asm(I_HALT);
            // layout: 0 NOP 1 SET 2 WAIT CYC 3 WAIT TICKS 4 WAIT CELLS 5 WAIT PIN 6 WAIT TXIDLE 7 WAIT RXIDLE
            //         8 XF 9 JMP->10 10 LD 11 LD 12 MOV 13 MOV 14 MOV 15 IRQ 16 CTL 17 CALL->18 18 HALT
            pad_in = 12'h001;
            run_prog(0, 100);
            chk_eq(mon_cyc, 19, "19 single-cycle instructions incl. HALT");
        end
    endtask

    // ---- random --------------------------------------------------------------------------------------------
    task test_random;
        integer r, nins, sel, wn, cyc_exp, ii2;
        reg [BUS_W-1:0] ex, ey;
        reg [7:0] im;
        begin
            $display("--- test_random (seed %0d)", seed);
            for (it = 0; it < 30; it = it + 1) begin
                t_init;
                ex = 0; ey = 0;
                adr = rnd(65536);
                nins = 6 + rnd(10);
                cyc_exp = 0;
                ap = 0;
                for (ii2 = 0; ii2 < nins; ii2 = ii2 + 1) begin
                    sel = rnd(7);
                    im  = rnd(256);
                    case (sel)
                    0: begin asm(f_ld(0, im)); ex = im; cyc_exp = cyc_exp + 1; end
                    1: begin asm(f_ld(1, im)); ey = im; cyc_exp = cyc_exp + 1; end
                    2: begin asm(f_mov(2)); ex = ey; cyc_exp = cyc_exp + 1; end
                    3: begin asm(f_mov(3)); ey = ex; cyc_exp = cyc_exp + 1; end
                    4: begin asm(f_mov(4)); ex = adr; cyc_exp = cyc_exp + 1; end
                    5: begin wn = rnd(6); asm(f_wait(6, 0, wn)); cyc_exp = cyc_exp + 1 + wn; end
                    default: begin asm(I_NOP); cyc_exp = cyc_exp + 1; end
                    endcase
                end
                asm(I_HALT); cyc_exp = cyc_exp + 1;
                run_prog(0, 500);
                chk_eq(x, ex, "random: X");
                chk_eq(y, ey, "random: Y");
                chk_eq(mon_cyc, cyc_exp, "random: cycle count");
                chk_eq(pc, nins + 1, "random: final pc");
            end
            // random tick waits
            for (it = 0; it < 25; it = it + 1) begin
                n   = rnd(12);
                per = 1 + rnd(5);
                if (it % 2) ticks_case(n, per);
                else cells_case(n % 5, rnd(4), per);
            end
        end
    endtask

    // ---- corner cases from the adversarial review ------------------------------------------------------
    localparam [31:0] PM_MASK = (32'd1 << PM_AW) - 1;
    task test_corner;
        integer f;
        reg [31:0] ex_pc;
        begin
            $display("--- test_corner");

            // (1) sync XF with CRC source: the rx side must follow the CRC frame (width / order),
            //     otherwise the rx framer waits for samples the tx framer never produces
            t_init;
            crc_width_m1 = 4'd3; crc_reflect = 1'b0;          // fmt0 alone would say 8 bits, LSB first
            asm(f_xf(1,1,3,2,0,0,0)); asm(I_HALT);
            run_prog(0, 50);
            chk_tx(0, 16'h0000, 3, 0, 0, 0, 0, 0, 1);
            chk_rx(0, 0, 0, 3, 0, 0, 0, 0, 0);
            t_init;
            crc_width_m1 = 4'd12; crc_reflect = 1'b1;         // fmt1 alone: 12 bits, MSB first
            asm(f_xf(1,1,3,2,1,0,5)); asm(I_HALT);            // n = 5 is ignored for a CRC source
            run_prog(0, 50);
            chk_tx(0, 16'h0000, 12, 1, 0, 0, 0, 0, 1);
            chk_rx(0, 0, 0, 12, 1, 0, 0, 0, 0);

            // (2) WAIT CELLS uses the cell length latched at issue, also when it changes mid-wait
            t_init;
            cell_len_m1 = 5'd1; tick_period = 1;
            asm(f_wait(1,0,4)); asm(I_HALT);
            start_prog(0); wait_cycles(3); cell_len_m1 = 5'd7;
            finish_prog(300);
            chk_eq(mon_tk, 8, "WAIT CELLS: cell length latched at issue (up)");
            t_init;
            cell_len_m1 = 5'd3; tick_period = 1;
            asm(f_wait(1,0,3)); asm(I_HALT);
            start_prog(0); wait_cycles(3); cell_len_m1 = 5'd0;
            finish_prog(300);
            chk_eq(mon_tk, 12, "WAIT CELLS: cell length latched at issue (down)");

            // (3) rx frame fields stay at the last arm's values between arms (the rx framer uses the live
            //     nbits / lsb inputs for a packet word that is being assembled while not armed)
            t_init;
            fmt0 = 16'h0C1F;                                  // async packet, nbits_m1 = 15, LSB first
            asm(I_NOP); asm(f_xf(0,1,0,2,0,0,0)); asm(I_NOP); asm(I_HALT);
            chk_eq(rx_nbits_m1, 0, "rx_nbits_m1 is 0 before any rx arm");
            do_step(10);
            do_step(30);
            chk_eq(n_rxarm, 1, "packet arm issued");
            chk_eq(rx_nbits_m1, 15, "rx_nbits_m1 held after the arm");
            chk_eq(rx_lsb_first, 1, "rx_lsb_first held after the arm");
            do_step(10);
            chk_eq(rx_nbits_m1, 15, "rx_nbits_m1 held across other instructions");
            soft_reset;
            chk_eq(rx_nbits_m1, 0, "soft_rst clears the held rx_nbits_m1");
            chk_eq(rx_lsb_first, 0, "soft_rst clears the held rx_lsb_first");

            // (4) T=0 never waits for / pops the TX FIFO; async rx ignores the tx source
            t_init;
            fmt1 = 16'h06B7;
            asm(f_xf(0,0,0,0,0,0,0)); asm(f_xf(0,1,0,2,0,0,0)); asm(f_xf(1,1,0,2,1,0,0)); asm(I_HALT);
            run_prog(0, 100);
            chk_eq(pc, 4, "T=0 / async XF with empty TX FIFO did not stall");
            chk_eq(n_txpop, 0, "no TX FIFO pop for T=0 or async rx");
            chk_eq(n_txstart, 2, "tx frames: T=0 clock-only and T=0 sync"); chk_eq(n_rxarm, 2, "rx arms: sync and async");

            // (5) pc wraps at the end of program memory; JMP/CALL target truncated to PM_AW bits
            t_init;
            ap = 0; asm(I_HALT);
            ap = PM_MASK - 1; asm(I_NOP); asm(I_NOP);
            run_prog(PM_MASK - 1, 30);
            chk_eq(pc, 1, "pc wraps from the last word to word 0"); chk_eq(mon_cyc, 3, "NOP NOP HALT across the wrap");
            t_init;
            ap = 0; asm(I_HALT); ap = 5; asm(I_RET); ap = PM_MASK; asm(f_call(8'd5));
            run_prog(PM_MASK, 30);
            chk_eq(pc, 1, "CALL at the last word returns to word 0"); chk_eq(mon_cyc, 3, "CALL RET HALT");
            t_init;
            ap = 0; asm(f_jmp(0, 8'hC5));
            do_step(10);
            ex_pc = 32'hC5 & PM_MASK;
            chk_eq(pc, ex_pc, "JMP address is truncated to PM_AW bits");

            // (6) host X write in the same cycle as run_start / step is seen by the first instruction
            t_init;
            asm(f_mov(3)); asm(I_HALT);
            @(negedge clk);
            xy_wdata = 16'h4321; x_we = 1'b1; start_pc = 0; run_start = 1'b1;
            @(negedge clk); x_we = 1'b0; run_start = 1'b0;
            finish_prog(20);
            chk_eq(y, 16'h4321, "X written in the run_start cycle is used (MOV Y<=X)");
            t_init;
            asm(f_mov(3)); asm(I_HALT);
            @(negedge clk);
            xy_wdata = 16'h1357; x_we = 1'b1; step = 1'b1;
            @(negedge clk); x_we = 1'b0; step = 1'b0;
            finish_prog(20);
            chk_eq(y, 16'h1357, "X written in the step cycle is used (MOV Y<=X)"); chk_eq(pc, 1, "one step");

            // (7) halt_req (level) together with step: nothing runs
            t_init;
            asm(I_NOP); asm(I_HALT);
            @(negedge clk); halt_req = 1'b1; step = 1'b1;
            @(negedge clk); step = 1'b0;
            wait_cycles(2);
            halt_req = 1'b0;
            chk_eq(running, 0, "halt_req beats step"); chk_eq(pc, 0, "step suppressed by halt_req");

            // (8) IRQ n,w when the IRQ is already pending: second pulse, waits for a clear
            t_init;
            asm(f_irq(1,0)); asm(f_irq(1,1)); asm(I_HALT);
            start_prog(0); wait_cycles(5);
            chk_eq(stalled, 1, "IRQ w stalls with IRQ already pending");
            chk_eq(n_irq1, 2, "second IRQ pulse issued while already pending");
            irq_host_clear(4'b0010);
            finish_prog(20);
            chk_eq(pc, 3, "IRQ w released by the host clear");
            // host clear in the issue cycle of IRQ w loses against the new pulse: still waiting
            t_init;
            asm(f_irq(2,0)); asm(f_irq(2,1)); asm(I_HALT);
            start_prog(0); wait_cycles(1);
            irq_host_clear(4'b0100);                           // same cycle as the issue of IRQ 2,w
            wait_cycles(4);
            chk_eq(stalled, 1, "clear in the issue cycle: new pulse wins, engine waits");
            irq_host_clear(4'b0100);
            finish_prog(20);
            chk_eq(pc, 3, "released by the second clear");

            // (9) unused instruction fields are really don't-care
            t_init;
            asm(16'h0FFF);                  // 0 NOP, junk low bits
            asm(16'h5EAB);                  // 1 LD X, 0xAB (junk [11:9])
            asm(16'h5FCD);                  // 2 LD Y, 0xCD (junk [11:9])
            asm(16'h62FF);                  // 3 MOV X<=Y (junk low byte)
            asm(16'h7EFD);                  // 4 IRQ 1 no wait (junk [11:9],[7:2])
            asm(16'h8F04);                  // 5 CTL coding_reset only (junk [11:8])
            asm(16'h9F08);                  // 6 CALL 8 (junk [11:8]); LR = 7
            asm(16'hFABC);                  // 7 HALT (junk)
            asm(16'hAFFF);                  // 8 RET (junk) -> 7
            run_prog(0, 40);
            chk_eq(mon_cyc, 9, "9 instructions with junk fields, 1 cycle each");
            chk_eq(x, 16'h00CD, "junk LD/MOV fields ignored"); chk_eq(y, 16'h00CD, "junk LD Y");
            chk_eq(n_irq0 + 2 * n_irq1 + 4 * n_irq2 + 8 * n_irq3, 2, "IRQ junk fields ignored (only IRQ1)");
            chk_eq(n_crst, 1, "CTL junk: coding_reset once"); chk_eq(n_crcinit + n_arxon + n_arxoff + n_rxflush + n_fabort, 0, "CTL junk bits ignored");
            chk_eq(n_halt, 1, "HALT with junk fields"); chk_eq(pc, 8, "RET returned to the HALT");

            // (10) every reserved MOV function is a pure NOP (no FIFO side effect)
            for (f = 5; f < 16; f = f + 1) begin
                t_init;
                host_xy(16'h0A0A, 16'h0B0B); txf_put(16'h0001);
                ap = 0; asm(f_mov(f));
                do_step(10);
                chk_eq(x, 16'h0A0A, "reserved MOV: X unchanged"); chk_eq(y, 16'h0B0B, "reserved MOV: Y unchanged");
                chk_eq(n_txpop + n_rxpush, 0, "reserved MOV: no FIFO access");
                chk_eq(mon_cyc, 1, "reserved MOV: 1 cycle");
            end

            // (11) halt_req in the cycle a CTL would act: no strobe, no crc_sel change
            t_init;
            asm(f_ctl(8'hFF)); asm(I_HALT);
            start_prog(0);
            halt_req = 1'b1; @(negedge clk); halt_req = 1'b0;
            chk_eq(n_crcinit + n_crst + n_arxon + n_arxoff + n_rxflush + n_fabort, 0, "halt_req gates CTL strobes");
            chk_eq(crc_sel, 0, "halt_req gates the crc_sel update"); chk_eq(running, 0, "halted"); chk_eq(pc, 0, "pc held");

            // (12) soft_rst in the middle of a sync XF leaves no stale phase behind
            t_init;
            rx_delay = 30;
            asm(f_xf(1,1,1,1,0,0,0)); asm(I_HALT);
            host_xy(16'h00AA, 0);
            start_prog(0); wait_cycles(6);
            soft_reset;
            wait_stubs_idle;
            rx_delay = 3; mon_clear;
            host_xy(16'h00AB, 0);
            run_prog(0, 80);
            chk_eq(n_txstart, 1, "XF after soft_rst issues its own tx_start");
            chk_eq(n_rxarm, 1, "XF after soft_rst issues its own rx_arm");
            chk_eq(pc, 2, "program completes after soft_rst");

            // (14) run_start / soft_rst gate the instruction that would execute in that very cycle
            t_init;
            asm(f_set(4'hF, 4'h0, 4'hF)); asm(f_jmp(0, 8'd0)); ap = 10; asm(I_HALT);
            start_prog(0);                                     // mid cycle 1: SET at pc 0
            start_pc = 10; run_start = 1'b1; @(negedge clk); run_start = 1'b0;
            finish_prog(20);
            chk_eq(n_setwe, 0, "run_start cycle: the instruction at pc is not executed");
            chk_eq(pc, 11, "restart from start_pc after the gated cycle");
            t_init;
            asm(f_set(4'hF, 4'h0, 4'hF)); asm(f_jmp(0, 8'd0));
            start_prog(0);
            soft_rst = 1'b1; @(negedge clk); soft_rst = 1'b0;
            chk_eq(n_setwe, 0, "soft_rst cycle: the instruction at pc is not executed");
            chk_eq(running, 0, "soft_rst stops the engine");

            // (15) IRQ n,w with a status register that shows the event one cycle late: the engine must
            //      still wait for the event to appear and then for the host clear
            t_init;
            irq_lat = 1'b1;
            asm(f_irq(1,1)); asm(I_HALT);
            start_prog(0); wait_cycles(6);
            chk_eq(stalled, 1, "IRQ w waits although the status bit is not yet visible");
            chk_eq(irq_pending, 4'b0010, "status bit set after the extra latency");
            irq_host_clear(4'b0010);
            finish_prog(20);
            chk_eq(pc, 2, "IRQ w completes after the clear (late status)");
            irq_lat = 1'b0;

            // (13) full-range counters with a slow tick
            ticks_case(255, 2); ticks_case(255, 3); cells_case(255, 31, 2);
        end
    endtask

    //==========================================================================
    // main
    //==========================================================================
    initial begin
        seed = 32'h1A2B3C4D;
        if ($value$plusargs("seed=%d", seed)) ;
        $display("tb_step_decoder: random seed = %0d", seed);
        repeat (3) @(negedge clk);
        rst_n = 1'b1;
        @(negedge clk);
        // fill program memory with HALT so stray fetches are defined
        for (ii = 0; ii < 128; ii = ii + 1) pm_write(ii[PM_AW-1:0], I_HALT);
        test_reset;
        test_prog_mem;
        test_xmem;
        test_nop_halt;
        test_ld_mov;
        test_host_xy;
        test_jmp;
        test_flags;
        test_set;
        test_wait_time;
        test_wait_cond;
        test_xf_tx;
        test_xf_sync;
        test_xf_async;
        test_mov_fifo;
        test_irq;
        test_ctl;
        test_call_ret;
        test_halt_req;
        test_step;
        test_illegal;
        test_reset_run;
        test_timing;
        test_corner;
        test_random;
        $display("tb_step_decoder: %0d value checks executed", nchk);
        `TB_SUMMARY
        $finish;
    end

    // watchdog
    initial begin
        #200000000;
        `CHECK(1'b0, "watchdog timeout")
        `TB_SUMMARY
        $finish;
    end

endmodule
