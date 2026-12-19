`default_nettype none
`timescale 1ns / 1ps

// cocotb testbench wrapper. PAD0-7 are real tri-state nets with weak pulls (up by default): the chip and the
// test drive the same wire, so an open-drain bus behaves like one and a drive conflict shows as X.
module tb ();
  initial begin
`ifdef DUMP
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
`endif
    #1;
  end

  reg clk, rst_n, ena;
  reg spi_sck, spi_cs_n, spi_mosi;    // host SPI
  reg  [7:0] ext_oe, ext_val;         // test side of PAD0-7
  reg  [7:0] pull;                    // board resistor of PAD0-7: 1 up, 0 down
  reg  [3:0] ext_in;                  // PAD8-11 input pins

  wire [7:0] uo_out, uio_out, uio_oe;
  wire [7:0] ui_in = {ext_in, 1'b0, spi_mosi, spi_cs_n, spi_sck};
  wire [7:0] pad;

  genvar i;
  generate for (i = 0; i < 8; i = i + 1) begin : g_pad
    assign pad[i] = uio_oe[i] ? uio_out[i] : 1'bz;
    assign (weak0, weak1) pad[i] = pull[i];
    assign pad[i] = ext_oe[i] ? ext_val[i] : 1'bz;
  end endgenerate

  wire spi_miso   = uo_out[0];
  wire irq        = uo_out[1];
  wire running    = uo_out[2];
  wire fault      = uo_out[3];
  wire [3:0] pad_hi_out = uo_out[7:4];   // PAD8-11 output pins

  // one scalar per pad so that a test can wait on the edge of a single wire
  wire p0 = pad[0], p1 = pad[1], p2 = pad[2], p3 = pad[3];
  wire p4 = pad[4], p5 = pad[5], p6 = pad[6], p7 = pad[7];
  wire p8 = uo_out[4], p9 = uo_out[5], p10 = uo_out[6], p11 = uo_out[7];

  tt_um_pinakin340_protocol_emulator user_project (
      .ui_in(ui_in), .uo_out(uo_out),
      .uio_in(pad), .uio_out(uio_out), .uio_oe(uio_oe),
      .ena(ena), .clk(clk), .rst_n(rst_n)
  );
endmodule
