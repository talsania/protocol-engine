/*
 * Copyright (c) 2026 Krishang Talsania
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none
`timescale 1ns / 1ps

/* Self-check testbench for test/pe_tb_lib.py.

   Same port names as test/tb.v, but the "DUT" is a small stand-in written here,
   so the library can be tested before (and independently of) the real RTL.

   Stand-in behaviour (a subset of docs/isa.md section 3, host SPI mode 0, with
   2-flop synchronisers like the real design):
     0x00+a  2 in   write mem[a]           0x20+a  2 out  read mem[a]
     0x40+r  4 in   r = 0: PINS register (see below), r = 1: SCRATCH
     0x80+e  4 in   store word, set "rx not empty" (loopback FIFO, depth 1)
     0xC0+e  4 out  return stored word (0 if none), clear "rx not empty"
     0xE0    4 out  STATUS = {4'h0, 4'h0, flags, 8'h00, 3'b0, rx_has, enable}
     0xE1    2 out  synchronised GPIO inputs {4'h0, ui_in[7:4], uio_in[7:0]}
     0xF0    1 in   enable <= [3:0]; [4] restart clears rx_has
     0xF1    1 in   flags <= [7:0]
   PINS register: [7:0] uio_out, [15:8] uio_oe, [19:16] uo_out[7:4] value,
     [20] uo_out[7:4] = synchronised ui_in[7:4] (loopback GPIO 8..11 in -> out).
   uo_out[0] = MISO, uo_out[1] = IRQ (rx_has | |flags[7:4]), uo_out[3:2] = 0.
*/
module tb ();

  initial begin
    $dumpfile("tb_selfcheck.fst");
    $dumpvars(0, tb);
    #1;
  end

  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  reg [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  standin user_project (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

endmodule

module standin (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
  // synchronisers: [0],[1] = 2-flop sync, [2] = previous for edge detect
  reg [2:0] sck_s, cs_s, mosi_s;
  reg [7:0] uio_s0, uio_s1;
  reg [3:0] uih_s0, uih_s1;
  always @(posedge clk) begin
    sck_s  <= {sck_s[1:0], ui_in[0]};
    cs_s   <= {cs_s[1:0], ui_in[1]};
    mosi_s <= {mosi_s[1:0], ui_in[2]};
    uio_s0 <= uio_in;
    uio_s1 <= uio_s0;
    uih_s0 <= ui_in[7:4];
    uih_s1 <= uih_s0;
  end
  wire sck_rise = sck_s[1] & ~sck_s[2];
  wire sck_fall = ~sck_s[1] & sck_s[2];
  wire cs_n = cs_s[1];
  wire mosi = mosi_s[1];

  reg [15:0] mem[0:31];
  reg [31:0] pins, scratch, fifo_word;
  reg rx_has;
  reg [3:0] enable;
  reg [7:0] flags;

  reg [2:0] bitcnt;
  reg [2:0] bytecnt;
  reg [6:0] sh;
  reg [7:0] cmd;
  reg [31:0] in_data;
  reg [31:0] out_sh;
  reg miso;

  wire [7:0] byte_now = {sh, mosi};
  wire [31:0] status = {8'h00, flags, 8'h00, 3'b000, rx_has, enable};
  wire [15:0] gpio_in = {4'h0, uih_s1, uio_s1};

  // number of in bytes each command takes
  function [2:0] nin(input [7:0] c);
    casez (c)
      8'b000?????: nin = 3'd2;
      8'b01??????: nin = 3'd4;
      8'b10??????: nin = 3'd4;
      8'b1111000?: nin = 3'd1;
      default:     nin = 3'd0;
    endcase
  endfunction

  integer i;
  always @(posedge clk) begin
    if (!rst_n) begin
      for (i = 0; i < 32; i = i + 1) mem[i] <= 16'h0;
      pins <= 0; scratch <= 0; fifo_word <= 0; rx_has <= 0; enable <= 0; flags <= 0;
      bitcnt <= 0; bytecnt <= 0; sh <= 0; cmd <= 0; in_data <= 0; out_sh <= 0; miso <= 0;
    end else if (cs_n) begin
      bitcnt <= 0; bytecnt <= 0; out_sh <= 0; miso <= 0;
    end else begin
      if (sck_rise) begin
        sh <= byte_now[6:0];
        bitcnt <= bitcnt + 3'd1;
        if (bitcnt == 3'd7) begin
          if (bytecnt != 3'd7) bytecnt <= bytecnt + 3'd1;
          if (bytecnt == 3'd0) begin
            cmd <= byte_now;
            in_data <= 0;
            casez (byte_now)
              8'b001?????: out_sh <= {mem[byte_now[4:0]], 16'h0};
              8'b11????00, 8'b11????01, 8'b11????10, 8'b11????11:
                if (byte_now == 8'hE0) out_sh <= status;
                else if (byte_now == 8'hE1) out_sh <= {gpio_in, 16'h0};
                else if (byte_now[7:6] == 2'b11 && byte_now[5:2] == 4'b0000) begin
                  out_sh <= rx_has ? fifo_word : 32'h0;
                  rx_has <= 1'b0;
                end
              default: out_sh <= 0;
            endcase
          end else begin
            in_data <= {in_data[23:0], byte_now};
            if (bytecnt == nin(cmd)) begin
              casez (cmd)
                8'b000?????: mem[cmd[4:0]] <= {in_data[7:0], byte_now};
                8'b0100_0000: pins <= {in_data[23:0], byte_now};
                8'b0100_0001: scratch <= {in_data[23:0], byte_now};
                8'b10????00, 8'b10????01, 8'b10????10, 8'b10????11:
                  if (cmd[5:2] == 4'b0000) begin
                    fifo_word <= {in_data[23:0], byte_now};
                    rx_has <= 1'b1;
                  end
                8'hF0: begin
                  enable <= byte_now[3:0];
                  if (byte_now[4]) rx_has <= 1'b0;
                end
                8'hF1: flags <= byte_now;
                default: ;
              endcase
            end
          end
        end
      end
      if (sck_fall) begin
        miso <= out_sh[31];
        out_sh <= {out_sh[30:0], 1'b0};
      end
    end
  end

  wire [3:0] hi = pins[20] ? uih_s1 : pins[19:16];
  assign uo_out = {hi, 2'b00, rx_has | (|flags[7:4]), miso};
  assign uio_out = pins[7:0];
  assign uio_oe = pins[15:8];

  wire _unused = &{ena, ui_in[3], 1'b0};
endmodule
