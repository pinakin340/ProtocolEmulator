`timescale 1ns/1ps
//==============================================================================
// proto_cfg_regs - Protocol Configuration Register File (spec 6, base 0x030)
//
// Purpose : holds the protocol description (FMT/TIM/LINE/CRC/ADR/RX_TMO) that the
//           framers, CRC unit and step decoder consume. All registers are stored
//           as raw 16-bit values and presented unmodified on the outputs.
//
// Ports   : clk, rst_n         single clock (rising edge), async active-low reset
//           reg_sel            1-cycle strobe: this block is accessed
//           reg_we             1 = write, 0 = read (valid with reg_sel)
//           reg_addr[7:0]      register offset inside the block (0x00..0x11)
//           reg_wdata          write data (low 16 bits used)
//           reg_rdata          read data, COMBINATIONAL from reg_addr (zero-extended);
//                              unused offsets read 0
//           auto_rx_on/off     engine pulses setting / clearing LINE[10] (auto_rx);
//                              they win over a host write of LINE in the same cycle.
//                              If both pulse in the same cycle, auto_rx_off wins.
//           crc_val[15:0]      current CRC register (read-only CRC_VAL, offset 0x11)
//           fmt0..crc1_res     raw register outputs
//
// Timing  : writes take effect at the clock edge ending the reg_sel&reg_we cycle.
//           Reads have no side effects. BUS_W must be >= 16 (only [15:0] stored).
//==============================================================================
module proto_cfg_regs #(
    parameter BUS_W = 16
) (
    input  wire                 clk,
    input  wire                 rst_n,
    // register bus
    input  wire                 reg_sel,
    input  wire                 reg_we,
    input  wire [7:0]           reg_addr,
    input  wire [BUS_W-1:0]     reg_wdata,
    output reg  [BUS_W-1:0]     reg_rdata,
    // engine / CRC interface
    input  wire                 auto_rx_on,
    input  wire                 auto_rx_off,
    input  wire [15:0]          crc_val,
    // raw register outputs
    output reg  [15:0]          fmt0,
    output reg  [15:0]          fmt1,
    output reg  [15:0]          tim0,
    output reg  [15:0]          tim1,
    output reg  [15:0]          line,
    output reg  [15:0]          crc0_cfg,
    output reg  [15:0]          crc0_poly,
    output reg  [15:0]          crc0_init,
    output reg  [15:0]          crc0_xor,
    output reg  [15:0]          crc0_res,
    output reg  [15:0]          adr,
    output reg  [15:0]          rx_tmo,
    output reg  [15:0]          crc1_cfg,
    output reg  [15:0]          crc1_poly,
    output reg  [15:0]          crc1_init,
    output reg  [15:0]          crc1_xor,
    output reg  [15:0]          crc1_res
);

    wire        wr = reg_sel & reg_we;
    wire [15:0] wd = reg_wdata[15:0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fmt0      <= 16'h0017;
            fmt1      <= 16'h0017;
            tim0      <= 16'h200F;
            tim1      <= 16'h0008;
            line      <= 16'h0200;
            crc0_cfg  <= 16'h001F;
            crc0_poly <= 16'h8005;
            crc0_init <= 16'hFFFF;
            crc0_xor  <= 16'hFFFF;
            crc0_res  <= 16'hB001;
            adr       <= 16'h0000;
            rx_tmo    <= 16'h0000;
            crc1_cfg  <= 16'h0014;
            crc1_poly <= 16'h0005;
            crc1_init <= 16'h001F;
            crc1_xor  <= 16'h001F;
            crc1_res  <= 16'h0006;
        end else begin
            if (wr) begin
                case (reg_addr)
                    8'h00: fmt0      <= wd;
                    8'h01: fmt1      <= wd;
                    8'h02: tim0      <= wd;
                    8'h03: tim1      <= wd;
                    8'h04: line      <= wd;
                    8'h05: crc0_cfg  <= wd;
                    8'h06: crc0_poly <= wd;
                    8'h07: crc0_init <= wd;
                    8'h08: crc0_xor  <= wd;
                    8'h09: crc0_res  <= wd;
                    8'h0A: adr       <= wd;
                    8'h0B: rx_tmo    <= wd;
                    8'h0C: crc1_cfg  <= wd;
                    8'h0D: crc1_poly <= wd;
                    8'h0E: crc1_init <= wd;
                    8'h0F: crc1_xor  <= wd;
                    8'h10: crc1_res  <= wd;
                    default: ;   // 0x11 CRC_VAL is read-only; others unused
                endcase
            end
            // engine pulses on LINE.auto_rx (bit 10) override the host write
            if (auto_rx_off)     line[10] <= 1'b0;
            else if (auto_rx_on) line[10] <= 1'b1;
        end
    end

    // combinational read mux
    always @* begin
        reg_rdata = {BUS_W{1'b0}};
        case (reg_addr)
            8'h00: reg_rdata = fmt0;
            8'h01: reg_rdata = fmt1;
            8'h02: reg_rdata = tim0;
            8'h03: reg_rdata = tim1;
            8'h04: reg_rdata = line;
            8'h05: reg_rdata = crc0_cfg;
            8'h06: reg_rdata = crc0_poly;
            8'h07: reg_rdata = crc0_init;
            8'h08: reg_rdata = crc0_xor;
            8'h09: reg_rdata = crc0_res;
            8'h0A: reg_rdata = adr;
            8'h0B: reg_rdata = rx_tmo;
            8'h0C: reg_rdata = crc1_cfg;
            8'h0D: reg_rdata = crc1_poly;
            8'h0E: reg_rdata = crc1_init;
            8'h0F: reg_rdata = crc1_xor;
            8'h10: reg_rdata = crc1_res;
            8'h11: reg_rdata = crc_val;
            default: reg_rdata = {BUS_W{1'b0}};
        endcase
    end

endmodule
