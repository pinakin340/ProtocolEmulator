`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// crc_unit : generic serial CRC engine (width 1..16, normal or reflected form)
//
// Purpose
//   Bit-serial CRC accumulator shared by the Tx and Rx framers (spec 12.3).
//   One bit is absorbed per clk cycle in which bit_valid = 1.
//   W = width_m1 + 1 (1..16), mask = (1<<W)-1.
//
//   reflect = 1 :  fb = crc[0]   ^ bit_in ;  crc = (crc >> 1) ^ (fb ? reflect_W(poly) : 0)
//                  reflect_W(poly) = bit reverse of poly[W-1:0]
//   reflect = 0 :  fb = crc[W-1] ^ bit_in ;  crc = ((crc << 1) ^ (fb ? poly : 0)) & mask
//
//   Bits must be fed in transmission order (reflected CRCs: bytes LSB first,
//   non-reflected: MSB first).
//
// Ports
//   clk, rst_n           : clock (rising edge), async active-low reset (crc = 0)
//   soft_rst             : synchronous clear, crc <= 0 (highest priority)
//   init                 : synchronous load crc <= init_val & mask (beats bit_valid)
//   width_m1             : W-1
//   reflect              : 1 = reflected (LSB-first) algorithm
//   poly                 : polynomial, normal form, without the x^W term
//   init_val             : initial register value (masked to W bits on load)
//   xorout               : XOR applied to the output
//   residue              : expected register value after data + transmitted CRC
//   bit_valid, bit_in    : one data bit absorbed at the clock edge when bit_valid=1
//   crc                  : the CRC register (always within the W-bit mask)
//   crc_out              : (crc ^ xorout) & mask   (the value to transmit)
//   crc_ok               : (crc & mask) == (residue & mask)
//
// Timing
//   crc updates on the clk edge that samples bit_valid=1; outputs are
//   combinational from the register, so they are valid in the following cycle.
// Parameter BUS_W is carried for project uniformity and is not used internally.
// -----------------------------------------------------------------------------
module crc_unit #(parameter BUS_W = 16) (
  input  wire        clk,
  input  wire        rst_n,
  input  wire        soft_rst,
  input  wire        init,
  input  wire [3:0]  width_m1,
  input  wire        reflect,
  input  wire [15:0] poly,
  input  wire [15:0] init_val,
  input  wire [15:0] xorout,
  input  wire [15:0] residue,
  input  wire        bit_valid,
  input  wire        bit_in,
  output wire [15:0] crc,
  output wire [15:0] crc_out,
  output wire        crc_ok
);

  reg  [15:0] crc_r;

  // W-bit mask without an adder: 15 - width_m1 == ~width_m1 (4 bit)
  wire [15:0] mask   = 16'hFFFF >> (~width_m1);

  // bit-reverse of poly[W-1:0] within W bits = reverse16(poly) >> (16 - W)
  function [15:0] rev16;
    input [15:0] p;
    integer i;
    begin
      for (i = 0; i < 16; i = i + 1) rev16[i] = p[15 - i];
    end
  endfunction

  wire [15:0] rpoly = rev16(poly) >> (~width_m1);
  wire [15:0] npoly = poly & mask;

  wire        fb_r  = crc_r[0] ^ bit_in;
  wire        fb_n  = crc_r[width_m1] ^ bit_in;
  wire [15:0] nxt_r = ((crc_r >> 1) ^ (fb_r ? rpoly : 16'h0000)) & mask;
  wire [15:0] nxt_n = ((crc_r << 1) ^ (fb_n ? npoly : 16'h0000)) & mask;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n)
      crc_r <= 16'h0000;
    else if (soft_rst)
      crc_r <= 16'h0000;
    else if (init)
      crc_r <= init_val & mask;
    else if (bit_valid)
      crc_r <= reflect ? nxt_r : nxt_n;
  end

  assign crc     = crc_r & mask;
  assign crc_out = (crc_r ^ xorout) & mask;
  assign crc_ok  = ((crc_r & mask) == (residue & mask));

endmodule
