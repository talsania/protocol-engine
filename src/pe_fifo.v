/*
 * Copyright (c) 2026 Krishang Talsania
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// 4 x 32-bit FIFO. Push when full and pop when empty are ignored.
// clr empties the FIFO (takes priority over push/pop).
module pe_fifo (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clr,
    input  wire        push,
    input  wire [31:0] wdata,
    input  wire        pop,
    output wire [31:0] rdata,
    output wire [2:0]  level,
    output wire        empty,
    output wire        full
);

  reg [31:0] mem0, mem1, mem2, mem3;
  reg [1:0]  rptr;
  reg [1:0]  wptr;
  reg [2:0]  cnt;

  assign level = cnt;
  assign empty = (cnt == 3'd0);
  assign full  = cnt[2];

  assign rdata = (rptr == 2'd0) ? mem0 :
                 (rptr == 2'd1) ? mem1 :
                 (rptr == 2'd2) ? mem2 : mem3;

  wire do_push = push & ~full;
  wire do_pop  = pop & ~empty;

  always @(posedge clk) begin
    if (!rst_n) begin
      mem0 <= 32'd0;
      mem1 <= 32'd0;
      mem2 <= 32'd0;
      mem3 <= 32'd0;
      rptr <= 2'd0;
      wptr <= 2'd0;
      cnt  <= 3'd0;
    end else if (clr) begin
      rptr <= 2'd0;
      wptr <= 2'd0;
      cnt  <= 3'd0;
    end else begin
      if (do_push) begin
        case (wptr)
          2'd0: mem0 <= wdata;
          2'd1: mem1 <= wdata;
          2'd2: mem2 <= wdata;
          default: mem3 <= wdata;
        endcase
        wptr <= wptr + 2'd1;
      end
      if (do_pop) rptr <= rptr + 2'd1;
      if (do_push & ~do_pop) cnt <= cnt + 3'd1;
      else if (do_pop & ~do_push) cnt <= cnt - 3'd1;
    end
  end

endmodule
