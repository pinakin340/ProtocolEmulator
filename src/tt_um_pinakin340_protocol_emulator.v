`default_nettype none
`timescale 1ns/1ps
//==============================================================================
// tt_um_pinakin340_protocol_emulator - Tiny Tapeout chip top (spec PE-ARCH-001 s.17)
//
// One protocol_emulator_top behind an SPI host port, mapped onto the 24 user pins.
//
//   ui[0] host SCK    ui[1] host CS_n   ui[2] host MOSI   ui[3] unused
//   uo[0] host MISO   uo[1] IRQ         uo[2] engine running   uo[3] engine fault
//   uio[7:0]  PAD0-PAD7   bidirectional, push-pull or open drain
//   ui[7:4]   PAD8-PAD11  input half
//   uo[7:4]   PAD8-PAD11  output half: 1 while the pad is released (pad_oe = 0), so an
//                         open-drain line or an idle UART / CS_n reads high
//==============================================================================
module tt_um_pinakin340_protocol_emulator (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
    localparam BUS_W  = 16;
    localparam ADR_W  = 10;
    localparam N_PADS = 12;

    wire              rst_n_sync;
    wire              cyc, stb, we, ack;
    wire [ADR_W-1:0]  adr;
    wire [BUS_W-1:0]  wdata, rdata;
    wire              miso, irq, running, fault;
    wire [N_PADS-1:0] pad_out, pad_oe;

    spi_wb_bridge #(.BUS_W(BUS_W), .ADR_W(ADR_W)) u_bridge (
        .clk(clk), .rst_n(rst_n_sync),
        .spi_sck(ui_in[0]), .spi_cs_n(ui_in[1]), .spi_mosi(ui_in[2]), .spi_miso(miso),
        .wb_cyc_o(cyc), .wb_stb_o(stb), .wb_we_o(we), .wb_adr_o(adr),
        .wb_dat_o(wdata), .wb_dat_i(rdata), .wb_ack_i(ack)
    );

    protocol_emulator_top #(.BUS_W(BUS_W), .ADR_W(ADR_W), .N_PADS(N_PADS)) u_pe (
        .clk(clk), .rst_n(rst_n),
        .wb_cyc_i(cyc), .wb_stb_i(stb), .wb_we_i(we), .wb_adr_i(adr),
        .wb_dat_i(wdata), .wb_dat_o(rdata), .wb_ack_o(ack),
        .irq(irq),
        .pad_out(pad_out), .pad_oe(pad_oe), .pad_in({ui_in[7:4], uio_in}),
        .rst_n_sync_o(rst_n_sync), .eng_running_o(running), .eng_fault_o(fault)
    );

    assign uio_out = pad_out[7:0];
    assign uio_oe  = pad_oe[7:0];
    assign uo_out  = {pad_out[11:8] | ~pad_oe[11:8], fault, running, irq, miso};

    wire _unused = &{ena, ui_in[3], 1'b0};
endmodule
`default_nettype wire
