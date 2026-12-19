`timescale 1ns/1ps
//==============================================================================
// step_decoder : Protocol Step Decoder / engine (block 5), spec PE-ARCH-001 s.7
//
// Purpose
//   Executes the 16-bit protocol program: PC, X, Y, LR registers, sticky flags,
//   and the command strobes towards the Tx/Rx framers, CRC unit, FIFOs, IRQ
//   aggregator and pin-layer SET lines. One instruction per clk unless it
//   stalls. The instruction at pc is fetched combinationally (pm_addr = pc) and
//   executes in that same cycle: command strobes are combinational outputs
//   that are high in the cycle in which the instruction retires / acts, and the
//   state (pc, X, Y ...) changes at the clock edge that ends that cycle.
//
// Parameters  BUS_W (>=16) data width, PM_AW program address bits, N_PADS pads
//
// Ports (grouped)
//   clk, rst_n (async, active low), soft_rst (sync, active high), tick (BRG strobe)
//   Supervisor : run_start (pulse; pc<=start_pc and run), halt_req (pulse or
//                level; stops at once), step (pulse, honoured only while
//                halted), x_we/y_we/xy_wdata (host write of X / Y, honoured
//                only while halted)
//   Status     : running, stalled (waiting inside an instruction), fault, pc, x, y
//   Events     : halt_pulse (HALT executed), fault_pulse (illegal opcode),
//                crc_err_pulse (async packet with crc_en ended at EOP, crc bad),
//                irq_set[3:0] (IRQ n instruction), all 1-cycle pulses.
//   irq_pending: IRQ_STATUS bits 1..4 (engine IRQ0..3), used by IRQ w / WAIT IRQCLR
//   Program    : pm_addr (= pc), pm_data (combinational read)
//   Config     : fmt0/fmt1, cell_len_m1, adr, crc_width_m1, crc_reflect, crc_ok
//   Tx framer  : tx_start (+ frame fields), tx_ready/tx_idle/tx_arb_lost
//   Lines      : set_we, set_mask, set_lvl, set_oe, coding_reset
//   Rx framer  : rx_arm (+ frame fields), rx_busy/rx_done/rx_word_valid/rx_word/
//                error pulses/rx_eop/rx_overrun
//   FIFOs      : txf_empty/txf_data/txf_pop, rxf_full/rxf_push/rxf_data
//   CRC / misc : crc_init, crc_sel, auto_rx_on/off, rx_flush, framer_abort
//   Pins       : dat_in (synchronised), pad_in (synchronised pads, WAIT PIN)
//
// Timing conventions and design decisions (the normative refinements)
//  * go = running & ~halt_req & ~soft_rst & ~run_start. All strobes and state
//    changes are gated with go, so a halt_req (level or pulse) stops the engine
//    in the cycle it is seen with no partial side effect. Priority:
//    soft_rst > halt_req > run_start > step.
//  * Cycle counts: a non-stalling instruction takes 1 cycle (retires in its
//    first cycle). WAIT TICKS n: the issue cycle is cycle 1, ticks are counted
//    from the next cycle on (a tick in the issue cycle is NOT counted); the
//    instruction retires in the cycle in which the n-th tick is seen. n=0 ->
//    1 cycle. WAIT CELLS n: n*(cell_len_m1+1) ticks counted the same way.
//    The cell length of WAIT CELLS is latched at issue (cl_q), later changes of
//    cell_len_m1 do not affect a wait in progress.
//    WAIT CYCLES n: retires in cycle n+1 (n cycles after the issue cycle).
//    Level waits (PIN, TXNE, TXIDLE, IRQCLR, RXIDLE) retire in the first cycle
//    in which the condition is true (the issue cycle included).
//    PIN with index >= N_PADS reads as 1.
//  * HALT retires normally (pc advances to the next word) and then halts.
//    An illegal opcode (B..E) leaves pc on the offending word, sets fault
//    (until next run_start / reset) and halts. Single-step that finishes does
//    not raise halt_pulse (only the HALT instruction does).
//  * Sticky flags RXERR/ARB/TMO/EOP are captured at all times (also while
//    halted); cleared by reset, soft_rst, run_start and CTL clr_err. EOP is also
//    cleared at each async rx arm. X/Y/LR/crc_sel survive run_start (so the
//    host can pre-load X/Y while halted); they are cleared by reset/soft_rst.
//  * XF fields: profile p = P ? fmt1 : fmt0 ([3:0] nbits_m1, [4] lsb, [6:5]
//    parity, [8:7] stop (3 -> 2), [9] start_bit_en, [10] rx_async, [11] rx_pkt).
//    n != 0 overrides nbits_m1 = n-1.
//     - T=1: source FIFO head (popped on accept, stall while empty), X, ADR or CRC
//       (tx_use_crc=1, nbits_m1=crc_width_m1, lsb=crc_reflect, no start/parity/stop,
//       tx_crc_en=0). T=0: data all ones, tx_no_arb=1 (listen-only frame: the ones only
//       release DAT, so the Tx framer does not raise ARB_LOST when the target pulls DAT low,
//       e.g. I2C ACK bit / read data; T=1 frames still arbitrate when LINE.arb_en=1).
//     - R=0: wait tx_ready then tx_start and retire. C=1 feeds the transmitted bits to the
//       CRC unit (also for T=0: the all-ones clock-only frame is CRC'd as ones).
//     - R=1 sync profile: wait tx_idle & tx_ready & !rx_busy (& FIFO data), then
//       tx_start and rx_arm in the same cycle, then wait rx_done. The word is
//       routed when rx_word_valid is seen. If tx_arb_lost is seen while waiting,
//       framer_abort is pulsed and the instruction retires. rx_crc_en = C & ~T
//       for sync (when T=1 the tx bits already feed the CRC unit); rx start/
//       parity/stop fields are driven 0 for sync, rx_pkt is 0. With a CRC source
//       (ss=3) the rx nbits / lsb follow the tx CRC frame (crc_width_m1 / crc_reflect).
//       rx_nbits_m1 / rx_lsb_first keep the last arm's values outside an rx XF
//       (the rx framer uses the live values for a packet word in progress).
//     - R=1 async profile: T ignored, no tx_start. Wait !rx_busy, pulse rx_arm
//       (rx_async=1, rx_pkt/start/parity/stop per profile, rx_crc_en=C), clear
//       sticky EOP, wait rx_done, route the word as above.
//     - crc_err_pulse: on rx_done of an async arm with C=1, when rx_eop was seen
//       during the arm (same cycle as rx_done or earlier) and crc_ok=0.
//  * IRQ n,w : irq_set[n] pulses in the issue cycle; with w=1 the instruction
//    stalls until irq_pending[n] was seen 1 and, in a later cycle, 0 again.
//  * CTL: bit0 crc_init (and only then crc_sel <= bit1; CTL without bit0 never
//    changes crc_sel). crc_sel is the plain register output. The crc_init strobe is
//    delayed by ONE clk (registered) relative to the CTL cycle, so in the cycle in
//    which crc_init is high crc_sel already holds the new profile (this replaces a
//    combinational bypass from the instruction word into the CRC profile mux, which
//    was the longest path of the design). The CRC register therefore holds the new
//    initial value from the 2nd cycle after the CTL: a JMP CRCBAD in the cycle right
//    after the CTL still sees the old result. A halt_req / soft_rst in the CTL cycle
//    suppresses the whole CTL as before; crc_unit gives soft_rst priority over init.
//  * JMP X--/Y--: test the old value, always decrement (wraps).
//  * Host X/Y writes are ignored while running. They are honoured while halted AND while
//    soft_rst (GEN = 0) holds the engine in reset (the host presets X/Y before setting GEN);
//    in that case X/Y are cleared only in the first soft_rst cycle and a host write always wins.
//==============================================================================
module step_decoder #(
    parameter BUS_W  = 16,
    parameter PM_AW  = 7,
    parameter N_PADS = 12
) (
    input  wire                 clk, rst_n, soft_rst, tick,
    // supervisor
    input  wire                 run_start, halt_req, step,
    input  wire [PM_AW-1:0]     start_pc,
    input  wire                 x_we, y_we,
    input  wire [BUS_W-1:0]     xy_wdata,
    output wire                 running,
    output reg                  stalled,
    output wire                 fault,
    output wire [PM_AW-1:0]     pc,
    output wire [BUS_W-1:0]     x, y,
    output reg                  halt_pulse, fault_pulse, crc_err_pulse,
    output reg  [3:0]           irq_set,
    input  wire [3:0]           irq_pending,
    // program memory
    output wire [PM_AW-1:0]     pm_addr,
    input  wire [15:0]          pm_data,
    // config
    input  wire [15:0]          fmt0, fmt1,
    input  wire [4:0]           cell_len_m1,
    input  wire [BUS_W-1:0]     adr,
    input  wire [3:0]           crc_width_m1,
    input  wire                 crc_reflect,
    input  wire                 crc_ok,
    // tx framer
    output reg                  tx_start,
    output wire [BUS_W-1:0]     tx_data,
    output wire [3:0]           tx_nbits_m1,
    output wire                 tx_lsb_first, tx_start_bit_en,
    output wire [1:0]           tx_parity, tx_stop_bits,
    output wire                 tx_crc_en, tx_use_crc,
    output wire                 tx_no_arb,
    input  wire                 tx_ready, tx_idle, tx_arb_lost,
    // line SET
    output reg                  set_we,
    output wire [3:0]           set_mask, set_lvl, set_oe,
    output reg                  coding_reset,
    // rx framer
    output reg                  rx_arm,
    output wire                 rx_async, rx_pkt,
    output wire [3:0]           rx_nbits_m1,
    output wire                 rx_lsb_first, rx_start_bit_en,
    output wire [1:0]           rx_parity, rx_stop_bits,
    output wire                 rx_crc_en,
    input  wire                 rx_busy, rx_done, rx_word_valid,
    input  wire [BUS_W-1:0]     rx_word,
    input  wire                 rx_parity_err, rx_frame_err, rx_stuff_err,
    input  wire                 rx_timeout_err, rx_eop, rx_overrun,
    // fifos
    input  wire                 txf_empty,
    input  wire [BUS_W-1:0]     txf_data,
    output reg                  txf_pop,
    input  wire                 rxf_full,
    output reg                  rxf_push,
    output wire [BUS_W-1:0]     rxf_data,
    // crc / misc strobes
    output wire                 crc_init,
    output wire                 crc_sel,
    output reg                  auto_rx_on, auto_rx_off, rx_flush, framer_abort,
    // pins
    input  wire                 dat_in,
    input  wire [N_PADS-1:0]    pad_in
);

    //--------------------------------------------------------------------------
    // State
    //--------------------------------------------------------------------------
    reg                 running_q, fault_q, step_q;
    reg [PM_AW-1:0]     pc_q, lr_q;
    reg [BUS_W-1:0]     x_q, y_q;
    reg                 ph_q;          // multi-cycle instruction: issue phase done
    reg                 seen_q;        // IRQ wait: pending observed 1
    reg                 eoparm_q;      // async XF: rx_eop seen during this arm
    reg [7:0]           cnt_q;         // WAIT counter
    reg [4:0]           sub_q;         // WAIT CELLS: ticks left in current cell
    reg [4:0]           cl_q;          // WAIT CELLS: cell_len_m1 latched at issue
    reg [3:0]           rxh_nb_q;      // rx_nbits_m1 of the last rx arm (held between arms)
    reg                 rxh_lsb_q;     // rx_lsb_first of the last rx arm (held between arms)
    reg                 crc_sel_q;
    reg                 crc_init_c, crc_init_q;   // combinational CTL bit 0 / its registered strobe
    reg                 srst_q;        // soft_rst was already high in the previous cycle
    reg                 f_rxerr, f_arb, f_tmo, f_eop;   // sticky flags

    assign running = running_q;
    assign fault   = fault_q;
    assign pc      = pc_q;
    assign x       = x_q;
    assign y       = y_q;
    assign pm_addr = pc_q;

    //--------------------------------------------------------------------------
    // Instruction decode
    //--------------------------------------------------------------------------
    wire [15:0] ir = pm_data;
    wire [3:0]  op = ir[15:12];
    wire        go = running_q & ~halt_req & ~soft_rst & ~run_start;

    wire [PM_AW+7:0] ir_a_ext = {{PM_AW{1'b0}}, ir[7:0]};
    wire [PM_AW-1:0] jaddr    = ir_a_ext[PM_AW-1:0];

    // SET fields
    assign set_mask = ir[11:8];
    assign set_lvl  = ir[7:4];
    assign set_oe   = ir[3:0];

    // XF fields
    wire        is_xf   = (op == 4'h3);
    wire        xf_t    = ir[11];
    wire        xf_r    = ir[10];
    wire [1:0]  xf_ss   = ir[9:8];
    wire [1:0]  xf_dd   = ir[7:6];
    wire        xf_p    = ir[5];
    wire        xf_c    = ir[4];
    wire [3:0]  xf_n    = ir[3:0];
    wire [15:0] prof    = xf_p ? fmt1 : fmt0;
    wire [3:0]  pf_nbits_m1  = (xf_n != 4'd0) ? (xf_n - 4'd1) : prof[3:0];
    wire        pf_lsb       = prof[4];
    wire [1:0]  pf_par       = prof[6:5];
    wire [1:0]  pf_stop      = (prof[8:7] == 2'd3) ? 2'd2 : prof[8:7];
    wire        pf_sb        = prof[9];
    wire        pf_async     = prof[10];
    wire        pf_pkt       = prof[11];

    wire        use_crc  = xf_t & (xf_ss == 2'd3);
    wire        xf_fifo  = xf_t & (xf_ss == 2'd0);     // tx data comes from the TX FIFO
    wire        tx_src_ok = ~xf_fifo | ~txf_empty;      // FIFO data available if needed

    wire [BUS_W-1:0] src_data = (xf_ss == 2'd0) ? txf_data :
                                (xf_ss == 2'd1) ? x_q      :
                                (xf_ss == 2'd2) ? adr      : {BUS_W{1'b0}};

    assign tx_data         = !is_xf ? {BUS_W{1'b0}} :
                             !xf_t  ? {BUS_W{1'b1}} :
                             use_crc ? {BUS_W{1'b0}} : src_data;
    assign tx_nbits_m1     = !is_xf ? 4'd0 : use_crc ? crc_width_m1 : pf_nbits_m1;
    assign tx_lsb_first    = is_xf & (use_crc ? crc_reflect : pf_lsb);
    assign tx_start_bit_en = is_xf & ~use_crc & pf_sb;
    assign tx_parity       = (is_xf & ~use_crc) ? pf_par  : 2'd0;
    assign tx_stop_bits    = (is_xf & ~use_crc) ? pf_stop : 2'd0;
    assign tx_crc_en       = is_xf & xf_c & ~use_crc & (xf_t | ~xf_r);   // T=0,R=0: the clock-only all-ones frame feeds the CRC too
    assign tx_use_crc      = is_xf & use_crc;
    assign tx_no_arb       = is_xf & ~xf_t;     // T=0: the engine only listens (DAT released), never arbitrates

    wire rx_sel   = is_xf & xf_r;
    wire rx_sync  = rx_sel & ~pf_async;
    wire rx_asyn  = rx_sel & pf_async;
    assign rx_async        = rx_asyn;
    assign rx_pkt          = rx_asyn & pf_pkt;
    // Sync rx with a CRC source: the rx side follows the tx (CRC) frame (width / order), so
    // the rx framer expects exactly the samples the tx framer produces.
    wire        rx_follow_tx = rx_sync & use_crc;
    // Outside an rx XF the last arm's nbits / lsb are held: the rx framer assembles a packet word
    // from the LIVE nbits / lsb inputs while it is not armed (open packet between two arms).
    assign rx_nbits_m1     = !rx_sel ? rxh_nb_q  : rx_follow_tx ? crc_width_m1 : pf_nbits_m1;
    assign rx_lsb_first    = !rx_sel ? rxh_lsb_q : rx_follow_tx ? crc_reflect  : pf_lsb;
    assign rx_start_bit_en = rx_asyn & pf_sb;
    assign rx_parity       = rx_asyn ? pf_par  : 2'd0;
    assign rx_stop_bits    = rx_asyn ? pf_stop : 2'd0;
    assign rx_crc_en       = rx_asyn ? xf_c : (rx_sync & xf_c & ~xf_t);

    assign rxf_data = (op == 4'h6) ? x_q : rx_word;     // MOV PUSH sends X, XF routes rx_word

    // WAIT PIN: pads >= N_PADS read as 1
    wire [15:0] pad_ext = (({16{1'b1}} << N_PADS) | pad_in);
    wire        pin_val = pad_ext[ir[3:0]];

    //--------------------------------------------------------------------------
    // Combinational execution
    //--------------------------------------------------------------------------
    reg                 retire, illegal, halt_op, take;
    reg                 clr_err_op, clr_eop_arm, crc_sel_upd;
    reg [PM_AW-1:0]     n_pc, n_lr;
    reg [BUS_W-1:0]     n_x, n_y;
    reg                 n_ph, n_seen, n_eoparm;
    reg [7:0]           n_cnt;
    reg [4:0]           n_sub, n_cl;

    assign crc_sel  = crc_sel_q;
    assign crc_init = crc_init_q;

    always @* begin
        // defaults: hold everything, no strobes
        retire = 1'b0; illegal = 1'b0; halt_op = 1'b0; take = 1'b0;
        clr_err_op = 1'b0; clr_eop_arm = 1'b0; crc_sel_upd = 1'b0;
        n_pc = pc_q + 1'b1; n_lr = lr_q; n_x = x_q; n_y = y_q;
        n_ph = ph_q; n_seen = seen_q; n_eoparm = eoparm_q; n_cnt = cnt_q; n_sub = sub_q; n_cl = cl_q;
        stalled = 1'b0; halt_pulse = 1'b0; fault_pulse = 1'b0; crc_err_pulse = 1'b0;
        irq_set = 4'd0; tx_start = 1'b0; set_we = 1'b0; coding_reset = 1'b0;
        rx_arm = 1'b0; txf_pop = 1'b0; rxf_push = 1'b0; crc_init_c = 1'b0;
        auto_rx_on = 1'b0; auto_rx_off = 1'b0; rx_flush = 1'b0; framer_abort = 1'b0;

        if (go) begin
            case (op)
            //------------------------------------------------------------ NOP
            4'h0: retire = 1'b1;
            //------------------------------------------------------------ SET
            4'h1: begin set_we = 1'b1; retire = 1'b1; end
            //----------------------------------------------------------- WAIT
            4'h2: begin
                case (ir[11:9])
                3'd0: begin                                  // TICKS
                    if (!ph_q) begin
                        if (ir[7:0] == 8'd0) retire = 1'b1;
                        else begin stalled = 1'b1; n_ph = 1'b1; n_cnt = ir[7:0]; end
                    end else if (tick) begin
                        if (cnt_q <= 8'd1) retire = 1'b1;
                        else begin stalled = 1'b1; n_cnt = cnt_q - 8'd1; end
                    end else stalled = 1'b1;
                end
                3'd1: begin                                  // CELLS
                    if (!ph_q) begin
                        if (ir[7:0] == 8'd0) retire = 1'b1;
                        else begin stalled = 1'b1; n_ph = 1'b1; n_cnt = ir[7:0]; n_sub = cell_len_m1; n_cl = cell_len_m1; end
                    end else if (tick) begin
                        if (sub_q == 5'd0) begin
                            if (cnt_q <= 8'd1) retire = 1'b1;
                            else begin stalled = 1'b1; n_cnt = cnt_q - 8'd1; n_sub = cl_q; end
                        end else begin stalled = 1'b1; n_sub = sub_q - 5'd1; end
                    end else stalled = 1'b1;
                end
                3'd2: begin if (pin_val == ir[8]) retire = 1'b1; else stalled = 1'b1; end   // PIN
                3'd3: begin if (!txf_empty)       retire = 1'b1; else stalled = 1'b1; end   // TXNE
                3'd4: begin if (tx_idle)          retire = 1'b1; else stalled = 1'b1; end   // TXIDLE
                3'd5: begin if (!irq_pending[ir[1:0]]) retire = 1'b1; else stalled = 1'b1; end // IRQCLR
                3'd6: begin                                  // CYCLES
                    if (!ph_q) begin
                        if (ir[7:0] == 8'd0) retire = 1'b1;
                        else begin stalled = 1'b1; n_ph = 1'b1; n_cnt = ir[7:0]; end
                    end else begin
                        if (cnt_q <= 8'd1) retire = 1'b1;
                        else begin stalled = 1'b1; n_cnt = cnt_q - 8'd1; end
                    end
                end
                default: begin if (!rx_busy) retire = 1'b1; else stalled = 1'b1; end        // RXIDLE
                endcase
            end
            //------------------------------------------------------------- XF
            4'h3: begin
                if (!xf_r) begin
                    // tx only (or clock-only frame with T=0)
                    if (tx_ready && tx_src_ok) begin
                        tx_start = 1'b1; txf_pop = xf_fifo; retire = 1'b1;
                    end else stalled = 1'b1;
                end else if (!pf_async) begin
                    // synchronous full duplex: tx + rx in lockstep
                    if (!ph_q) begin
                        stalled = 1'b1;
                        if (tx_idle && tx_ready && !rx_busy && tx_src_ok) begin
                            tx_start = 1'b1; rx_arm = 1'b1; txf_pop = xf_fifo; n_ph = 1'b1;
                        end
                    end else begin
                        if (rx_word_valid) begin
                            if (xf_dd == 2'd0)      rxf_push = 1'b1;
                            else if (xf_dd == 2'd1) n_x = rx_word;
                        end
                        if (tx_arb_lost) begin framer_abort = 1'b1; retire = 1'b1; end
                        else if (rx_done) retire = 1'b1;
                        else stalled = 1'b1;
                    end
                end else begin
                    // asynchronous receive (UART / packet)
                    if (!ph_q) begin
                        stalled = 1'b1;
                        if (!rx_busy) begin rx_arm = 1'b1; clr_eop_arm = 1'b1; n_ph = 1'b1; n_eoparm = 1'b0; end
                    end else begin
                        if (rx_eop) n_eoparm = 1'b1;
                        if (rx_word_valid) begin
                            if (xf_dd == 2'd0)      rxf_push = 1'b1;
                            else if (xf_dd == 2'd1) n_x = rx_word;
                        end
                        if (rx_done) begin
                            retire = 1'b1;
                            if (xf_c && (rx_eop || eoparm_q) && !crc_ok) crc_err_pulse = 1'b1;
                        end else stalled = 1'b1;
                    end
                end
            end
            //------------------------------------------------------------ JMP
            4'h4: begin
                retire = 1'b1;
                case (ir[11:8])
                4'd0:  take = 1'b1;
                4'd1:  take = (x_q == {BUS_W{1'b0}});
                4'd2:  take = (x_q != {BUS_W{1'b0}});
                4'd3:  begin take = (x_q != {BUS_W{1'b0}}); n_x = x_q - 1'b1; end
                4'd4:  begin take = (y_q != {BUS_W{1'b0}}); n_y = y_q - 1'b1; end
                4'd5:  take = (x_q == y_q);
                4'd6:  take = (x_q != y_q);
                4'd7:  take = dat_in;
                4'd8:  take = ~dat_in;
                4'd9:  take = txf_empty;
                4'd10: take = ~txf_empty;
                4'd11: take = f_rxerr;
                4'd12: take = ~crc_ok;
                4'd13: take = f_arb;
                4'd14: take = f_tmo;
                default: take = f_eop;
                endcase
                if (take) n_pc = jaddr;
            end
            //------------------------------------------------------------- LD
            4'h5: begin
                retire = 1'b1;
                if (ir[8]) n_y = {{(BUS_W-8){1'b0}}, ir[7:0]};
                else       n_x = {{(BUS_W-8){1'b0}}, ir[7:0]};
            end
            //------------------------------------------------------------ MOV
            4'h6: begin
                case (ir[11:8])
                4'd0: begin                                  // PULL
                    if (!txf_empty) begin n_x = txf_data; txf_pop = 1'b1; retire = 1'b1; end
                    else stalled = 1'b1;
                end
                4'd1: begin                                  // PUSH
                    if (!rxf_full) begin rxf_push = 1'b1; retire = 1'b1; end
                    else stalled = 1'b1;
                end
                4'd2: begin n_x = y_q; retire = 1'b1; end
                4'd3: begin n_y = x_q; retire = 1'b1; end
                4'd4: begin n_x = adr; retire = 1'b1; end
                default: retire = 1'b1;                      // reserved fn = NOP
                endcase
            end
            //------------------------------------------------------------ IRQ
            4'h7: begin
                if (!ph_q) begin
                    irq_set[ir[1:0]] = 1'b1;
                    if (ir[8]) begin stalled = 1'b1; n_ph = 1'b1; n_seen = 1'b0; end
                    else retire = 1'b1;
                end else begin
                    if (irq_pending[ir[1:0]]) begin n_seen = 1'b1; stalled = 1'b1; end
                    else if (seen_q) retire = 1'b1;
                    else stalled = 1'b1;
                end
            end
            //------------------------------------------------------------ CTL
            4'h8: begin
                retire       = 1'b1;
                crc_init_c   = ir[0];
                crc_sel_upd  = ir[0];
                coding_reset = ir[2];
                clr_err_op   = ir[3];
                auto_rx_on   = ir[4];
                auto_rx_off  = ir[5];
                rx_flush     = ir[6];
                framer_abort = ir[7];
            end
            //----------------------------------------------------- CALL / RET
            4'h9: begin retire = 1'b1; n_lr = pc_q + 1'b1; n_pc = jaddr; end
            4'hA: begin retire = 1'b1; n_pc = lr_q; end
            //----------------------------------------------------------- HALT
            4'hF: begin retire = 1'b1; halt_op = 1'b1; halt_pulse = 1'b1; end
            //------------------------------------------------- illegal (B..E)
            default: begin illegal = 1'b1; fault_pulse = 1'b1; end
            endcase

            if (retire) begin n_ph = 1'b0; n_seen = 1'b0; n_eoparm = 1'b0; end
        end
    end

    //--------------------------------------------------------------------------
    // Sequential state
    //--------------------------------------------------------------------------
    wire do_start = run_start & ~halt_req;
    wire clr_fl   = do_start | clr_err_op;
    wire set_rxerr = rx_parity_err | rx_frame_err | rx_stuff_err | rx_overrun;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            running_q <= 1'b0; fault_q <= 1'b0; step_q <= 1'b0;
            pc_q <= {PM_AW{1'b0}}; lr_q <= {PM_AW{1'b0}};
            x_q <= {BUS_W{1'b0}}; y_q <= {BUS_W{1'b0}};
            ph_q <= 1'b0; seen_q <= 1'b0; eoparm_q <= 1'b0; cnt_q <= 8'd0; sub_q <= 5'd0;
            cl_q <= 5'd0; rxh_nb_q <= 4'd0; rxh_lsb_q <= 1'b0;
            crc_sel_q <= 1'b0; srst_q <= 1'b0; crc_init_q <= 1'b0;
            f_rxerr <= 1'b0; f_arb <= 1'b0; f_tmo <= 1'b0; f_eop <= 1'b0;
        end else if (soft_rst) begin
            running_q <= 1'b0; fault_q <= 1'b0; step_q <= 1'b0;
            pc_q <= {PM_AW{1'b0}}; lr_q <= {PM_AW{1'b0}};
            // soft reset clears X / Y once, in its first cycle. GEN = 0 holds the engine in soft
            // reset while SUP_STATUS.halted reads 1, so X / Y must stay presettable by the host
            // while soft_rst is held: a host write always wins and is kept until soft_rst is released.
            srst_q <= 1'b1;
            x_q <= x_we ? xy_wdata : (srst_q ? x_q : {BUS_W{1'b0}});
            y_q <= y_we ? xy_wdata : (srst_q ? y_q : {BUS_W{1'b0}});
            ph_q <= 1'b0; seen_q <= 1'b0; eoparm_q <= 1'b0; cnt_q <= 8'd0; sub_q <= 5'd0;
            cl_q <= 5'd0; rxh_nb_q <= 4'd0; rxh_lsb_q <= 1'b0;
            crc_sel_q <= 1'b0; crc_init_q <= 1'b0;
            f_rxerr <= 1'b0; f_arb <= 1'b0; f_tmo <= 1'b0; f_eop <= 1'b0;
        end else begin
            srst_q <= 1'b0;
            crc_init_q <= crc_init_c;
            // sticky flags (events win over clears)
            f_rxerr <= (f_rxerr & ~clr_fl) | set_rxerr;
            f_arb   <= (f_arb   & ~clr_fl) | tx_arb_lost;
            f_tmo   <= (f_tmo   & ~clr_fl) | rx_timeout_err;
            f_eop   <= (f_eop   & ~clr_fl & ~clr_eop_arm) | rx_eop;

            // host writes to X / Y only while halted
            if (!running_q) begin
                if (x_we) x_q <= xy_wdata;
                if (y_we) y_q <= xy_wdata;
            end

            if (halt_req) begin
                running_q <= 1'b0; step_q <= 1'b0;
                ph_q <= 1'b0; seen_q <= 1'b0; eoparm_q <= 1'b0;
            end else if (run_start) begin
                pc_q <= start_pc; running_q <= 1'b1; step_q <= 1'b0; fault_q <= 1'b0;
                ph_q <= 1'b0; seen_q <= 1'b0; eoparm_q <= 1'b0;
            end else if (!running_q) begin
                if (step) begin
                    running_q <= 1'b1; step_q <= 1'b1;
                    ph_q <= 1'b0; seen_q <= 1'b0; eoparm_q <= 1'b0;
                end
            end else begin
                x_q <= n_x; y_q <= n_y; lr_q <= n_lr;
                ph_q <= n_ph; seen_q <= n_seen; eoparm_q <= n_eoparm;
                cnt_q <= n_cnt; sub_q <= n_sub; cl_q <= n_cl;
                if (rx_arm) begin rxh_nb_q <= rx_nbits_m1; rxh_lsb_q <= rx_lsb_first; end
                if (crc_sel_upd) crc_sel_q <= ir[1];
                if (retire) pc_q <= n_pc;
                if (illegal) begin
                    running_q <= 1'b0; step_q <= 1'b0; fault_q <= 1'b1;
                end else if (halt_op) begin
                    running_q <= 1'b0; step_q <= 1'b0;
                end else if (retire && step_q) begin
                    running_q <= 1'b0; step_q <= 1'b0;
                end
            end
        end
    end

endmodule
