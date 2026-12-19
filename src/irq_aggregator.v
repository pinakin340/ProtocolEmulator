`timescale 1ns/1ps
//==============================================================================
// irq_aggregator : sticky, write-1-to-clear interrupt status   (spec s8.3, s12.5)
//
// Registers (reg_addr offsets)
//   0x0 IRQ_STATUS  RW  sticky; set by src_set, cleared by writing 1 (W1C)
//   0x1 IRQ_ENABLE  RW  mask (reset 0)
//   0x2 IRQ_ID      RO  [3:0] lowest-numbered source that is pending AND enabled,
//                       [15] valid (0 when nothing pending&enabled, then [3:0] = 0)
//   0x3 IRQ_PEND    RO  status & enable
//
// Ports
//   clk, rst_n    : clock, async active-low reset (status = 0, enable = 0)
//   reg_sel       : 1-cycle strobe; reg_we, reg_addr[7:0], reg_wdata: register bus
//   reg_rdata     : COMBINATIONAL read data (state before the access; 0 if !reg_sel)
//   src_set       : event inputs.  A 1 sets the sticky bit at the clock edge, every
//                   cycle it is high (pulses or levels).  If a W1C of the same bit
//                   happens in the same cycle, SET WINS.
//   irq           : combinational OR of (status & enable) from the registered status
//                   (so it follows a status/enable register change one cycle after the edge)
//   status        : the registered sticky status register (input to the supervisor halt policy)
//
// Timing: event at src_set in cycle n -> status bit visible after edge n -> irq in cycle n+1.
// N_SRC must be <= 16 (IRQ_ID is a 4-bit index) and <= BUS_W.
//==============================================================================
module irq_aggregator #(
  parameter BUS_W = 16,
  parameter N_SRC = 16
) (
  input  wire              clk,
  input  wire              rst_n,
  input  wire              reg_sel,
  input  wire              reg_we,
  input  wire [7:0]        reg_addr,
  input  wire [BUS_W-1:0]  reg_wdata,
  output reg  [BUS_W-1:0]  reg_rdata,
  input  wire [N_SRC-1:0]  src_set,
  output wire              irq,
  output wire [N_SRC-1:0]  status
);

  reg [N_SRC-1:0] st;
  reg [N_SRC-1:0] en;

  wire wr_status = reg_sel & reg_we & (reg_addr == 8'h00);
  wire wr_enable = reg_sel & reg_we & (reg_addr == 8'h01);

  wire [N_SRC-1:0] clr_mask = wr_status ? reg_wdata[N_SRC-1:0] : {N_SRC{1'b0}};

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      st <= {N_SRC{1'b0}};
      en <= {N_SRC{1'b0}};
    end else begin
      st <= (st & ~clr_mask) | src_set;     // set wins over W1C
      if (wr_enable) en <= reg_wdata[N_SRC-1:0];
    end
  end

  wire [N_SRC-1:0] pend = st & en;
  assign status = st;
  assign irq    = |pend;

  reg [3:0] id;
  reg       id_valid;
  integer   i;
  always @* begin
    id       = 4'd0;
    id_valid = 1'b0;
    for (i = N_SRC-1; i >= 0; i = i - 1)
      if (pend[i]) begin
        id       = i[3:0];
        id_valid = 1'b1;
      end
  end

  always @* begin
    reg_rdata = {BUS_W{1'b0}};
    if (reg_sel) begin
      case (reg_addr)
        8'h00:   reg_rdata[N_SRC-1:0] = st;
        8'h01:   reg_rdata[N_SRC-1:0] = en;
        8'h02:   begin reg_rdata[3:0] = id; reg_rdata[15] = id_valid; end
        8'h03:   reg_rdata[N_SRC-1:0] = pend;
        default: reg_rdata = {BUS_W{1'b0}};
      endcase
    end
  end

endmodule
