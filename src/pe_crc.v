/*
 * Copyright (c) 2026 Krishang Talsania
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Combinational CRC update: up to 8 bits through a serial LFSR (unrolled).
// bits[0] is fed first. Only the first n bits (n = 1..8) are used; the
// output is only meaningful for n >= 1.
//
// Reference (docs/isa.md section 9), per bit b, width w, m = 2^w - 1:
//   fb = crc[w-1] ^ b; crc = (crc << 1) & m; if (fb) crc ^= poly & m;
//
// Implementation: the CRC is left-aligned in a 40-bit register Z (top bit at
// Z[39]) so the feedback tap is fixed and masking is implicit. To avoid an
// enable mux per stage, the n active stages are the last n of 8; the first
// 8-n stages have their feedback forced to 0 and only shift, so Z starts
// pre-shifted right by 8-n. Bits of crc_in above w-1 end up above Z[39] and
// are dropped, which is the masking of the first reference step.
module pe_crc (
    input  wire [31:0] crc_in,
    input  wire [31:0] poly,
    input  wire [4:0]  wm1,     // width - 1
    input  wire [7:0]  bits,
    input  wire [3:0]  n,
    output wire [31:0] crc_out
);

  wire [4:0]  s    = ~wm1;                       // 31 - wm1 = 32 - w
  wire [5:0]  zsh  = {1'b0, s} + {2'b00, n};     // s + n (0..39)
  wire [39:0] z0   = {8'd0, crc_in} << zsh;
  wire [31:0] pal  = poly << s;                  // (poly & m) left-aligned
  wire [3:0]  nn   = 4'd8 - n;
  wire [7:0]  bsh  = bits << nn;                 // bit j used by stage 8-n+j
  wire [7:0]  en   = 8'hFF << nn;                // stage k active when k >= 8-n

  reg [39:0] z;
  reg        fb;
  integer    k;

  always @(*) begin
    z  = z0;
    fb = 1'b0;
    for (k = 0; k < 8; k = k + 1) begin
      fb = en[k] & (z[39] ^ bsh[k]);
      z  = {z[38:0], 1'b0} ^ ({pal, 8'd0} & {40{fb}});
    end
  end

  assign crc_out = z[39:8] >> s;

endmodule
