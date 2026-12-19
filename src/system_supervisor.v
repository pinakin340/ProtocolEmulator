`timescale 1ns/1ps
//==============================================================================
// system_supervisor - System Supervisor (spec 8.2, base 0x000)
//
// Purpose : reset synchronizer, run/halt/step control of the protocol engine,
//           soft reset (GEN), flush/abort pulses, halt policy on IRQ status,
//           engine X/Y debug access.
//
// Ports   : clk, rst_n        clock / raw asynchronous active-low reset pin
//           rst_n_sync        2-flop synchronized reset: asserts asynchronously,
//                             de-asserts 2 clk edges after rst_n rises. All
//                             flops of this module use rst_n_sync.
//           reg_sel/we/addr/wdata/rdata   register bus (rdata combinational)
//           soft_rst          level, = ~GEN (1 holds engine/framers/CRC/buffer)
//           run_start, halt_req, step     1-cycle pulses to the engine
//           start_pc          engine start address (SUP_START_PC)
//           x_we, y_we, xy_wdata          1-cycle pulses + data to write engine X/Y
//           eng_*, tx_busy, rx_busy       status inputs from engine / framers
//           flush_tx, flush_rx, abort     1-cycle pulses
//           irq_status        IRQ aggregator status (halt policy)
//
// Registers (offset): 0 SUP_CTRL, 1 SUP_STATUS, 2 SUP_START_PC, 3 SUP_HALT_MASK,
//           4 SUP_ID (0x5045), 5 SUP_X, 6 SUP_Y. Unused offsets read 0.
//
// Timing conventions / interpretation:
//   * All pulses are REGISTERED: they appear in the cycle after the reg_sel&reg_we
//     cycle (or after the halt-policy condition becomes true), and last 1 cycle.
//   * A SUP_CTRL write stores GEN <= wdata[0] on every write (so software must keep
//     bit 0 set when writing RUN/STEP/FLUSH/ABORT). RUN=1 while the engine is not
//     running -> run_start; RUN=0 while running -> halt_req. STEP/FLUSH_TX/
//     FLUSH_RX/ABORT are W1 pulses.
//   * SUP_CTRL read: [0]=GEN, [1]=eng_running.
//   * SUP_STATUS: [0]running [1]halted(=~running) [2]stalled [3]tx_busy [4]rx_busy
//     [5]fault [15:8]=eng_pc (zero-extended/truncated to 8 bits).
//   * Halt policy: when (eng_running && |(irq_status & halt_mask)) rises, halt_req
//     and abort pulse once (edge detected). The condition re-arms only after it
//     has been false for at least one cycle (e.g. engine halted).
//   * SUP_START_PC keeps PM_AW bits, SUP_HALT_MASK keeps N_SRC bits (reads zero-
//     extended). SUP_X/SUP_Y write: x_we/y_we pulse with xy_wdata (the engine
//     honours it only while halted); read returns eng_x / eng_y.
//==============================================================================
module system_supervisor #(
    parameter BUS_W = 16,
    parameter PM_AW = 7,
    parameter N_SRC = 16
) (
    input  wire                 clk,
    input  wire                 rst_n,
    output wire                 rst_n_sync,
    // register bus
    input  wire                 reg_sel,
    input  wire                 reg_we,
    input  wire [7:0]           reg_addr,
    input  wire [BUS_W-1:0]     reg_wdata,
    output reg  [BUS_W-1:0]     reg_rdata,
    // engine control
    output wire                 soft_rst,
    output wire                 run_start,
    output wire                 halt_req,
    output wire                 step,
    output wire [PM_AW-1:0]     start_pc,
    output wire                 x_we,
    output wire                 y_we,
    output wire [BUS_W-1:0]     xy_wdata,
    // engine / framer status
    input  wire                 eng_running,
    input  wire                 eng_stalled,
    input  wire                 eng_fault,
    input  wire [PM_AW-1:0]     eng_pc,
    input  wire [BUS_W-1:0]     eng_x,
    input  wire [BUS_W-1:0]     eng_y,
    input  wire                 tx_busy,
    input  wire                 rx_busy,
    // flush / abort pulses
    output wire                 flush_tx,
    output wire                 flush_rx,
    output wire                 abort,
    // halt policy
    input  wire [N_SRC-1:0]     irq_status
);

    //--------------------------------------------------------------------------
    // reset synchronizer: async assert, sync de-assert
    //--------------------------------------------------------------------------
    reg rs1, rs2;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rs1 <= 1'b0;
            rs2 <= 1'b0;
        end else begin
            rs1 <= 1'b1;
            rs2 <= rs1;
        end
    end
    assign rst_n_sync = rs2;

    //--------------------------------------------------------------------------
    // registers
    //--------------------------------------------------------------------------
    localparam A_CTRL = 8'h0, A_STATUS = 8'h1, A_SPC = 8'h2, A_HMASK = 8'h3,
               A_ID = 8'h4, A_X = 8'h5, A_Y = 8'h6;

    wire wr = reg_sel & reg_we;

    reg                 gen_q;
    reg [PM_AW-1:0]     spc_q;
    reg [N_SRC-1:0]     hmask_q;
    reg                 run_start_q, halt_host_q, step_q;
    reg                 flush_tx_q, flush_rx_q, abort_host_q;
    reg                 x_we_q, y_we_q;
    reg [BUS_W-1:0]     xy_wdata_q;
    reg                 pol_halt_q;      // halt-policy pulse (halt_req + abort)
    reg                 cond_q;

    wire wr_ctrl = wr & (reg_addr == A_CTRL);
    wire cond    = eng_running & (|(irq_status & hmask_q));
    wire pol_hit = cond & ~cond_q;

    always @(posedge clk or negedge rst_n_sync) begin
        if (!rst_n_sync) begin
            gen_q        <= 1'b0;
            spc_q        <= {PM_AW{1'b0}};
            hmask_q      <= {N_SRC{1'b0}};
            run_start_q  <= 1'b0;
            halt_host_q  <= 1'b0;
            step_q       <= 1'b0;
            flush_tx_q   <= 1'b0;
            flush_rx_q   <= 1'b0;
            abort_host_q <= 1'b0;
            x_we_q       <= 1'b0;
            y_we_q       <= 1'b0;
            xy_wdata_q   <= {BUS_W{1'b0}};
            pol_halt_q   <= 1'b0;
            cond_q       <= 1'b0;
        end else begin
            // default: pulses low
            run_start_q  <= 1'b0;
            halt_host_q  <= 1'b0;
            step_q       <= 1'b0;
            flush_tx_q   <= 1'b0;
            flush_rx_q   <= 1'b0;
            abort_host_q <= 1'b0;
            x_we_q       <= 1'b0;
            y_we_q       <= 1'b0;
            cond_q       <= cond;
            pol_halt_q   <= pol_hit;

            if (wr_ctrl) begin
                gen_q        <= reg_wdata[0];
                run_start_q  <= reg_wdata[1] & ~eng_running;
                halt_host_q  <= ~reg_wdata[1] & eng_running;
                step_q       <= reg_wdata[2];
                flush_tx_q   <= reg_wdata[3];
                flush_rx_q   <= reg_wdata[4];
                abort_host_q <= reg_wdata[5];
            end
            if (wr && reg_addr == A_SPC)   spc_q   <= reg_wdata[PM_AW-1:0];
            if (wr && reg_addr == A_HMASK) hmask_q <= reg_wdata[N_SRC-1:0];
            if (wr && reg_addr == A_X) begin
                x_we_q     <= 1'b1;
                xy_wdata_q <= reg_wdata;
            end
            if (wr && reg_addr == A_Y) begin
                y_we_q     <= 1'b1;
                xy_wdata_q <= reg_wdata;
            end
        end
    end

    assign soft_rst  = ~gen_q;
    assign run_start = run_start_q;
    assign halt_req  = halt_host_q | pol_halt_q;
    assign step      = step_q;
    assign start_pc  = spc_q;
    assign x_we      = x_we_q;
    assign y_we      = y_we_q;
    assign xy_wdata  = xy_wdata_q;
    assign flush_tx  = flush_tx_q;
    assign flush_rx  = flush_rx_q;
    assign abort     = abort_host_q | pol_halt_q;

    //--------------------------------------------------------------------------
    // read mux (combinational); width conversions by assignment (zero-extend)
    //--------------------------------------------------------------------------
    wire [7:0]       pc8       = eng_pc;
    wire [15:0]      status16  = {pc8, 2'b00, eng_fault, rx_busy, tx_busy,
                                  eng_stalled, ~eng_running, eng_running};
    wire [BUS_W-1:0] status_x  = status16;
    wire [BUS_W-1:0] ctrl_x    = {eng_running, gen_q};
    wire [BUS_W-1:0] spc_x     = spc_q;
    wire [BUS_W-1:0] hmask_x   = hmask_q;
    wire [BUS_W-1:0] id_x      = 16'h5045;

    always @* begin
        reg_rdata = {BUS_W{1'b0}};
        case (reg_addr)
            A_CTRL:   reg_rdata = ctrl_x;
            A_STATUS: reg_rdata = status_x;
            A_SPC:    reg_rdata = spc_x;
            A_HMASK:  reg_rdata = hmask_x;
            A_ID:     reg_rdata = id_x;
            A_X:      reg_rdata = eng_x;
            A_Y:      reg_rdata = eng_y;
            default:  reg_rdata = {BUS_W{1'b0}};
        endcase
    end

endmodule
