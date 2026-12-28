/*
 * Copyright (c) 2026 Krishang Talsania
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// 2- or 4-word x 32-bit FIFO. Push when full and pop when empty are ignored.
// clr empties the FIFO (takes priority over push/pop).
module pe_fifo #(
    parameter DEPTH = 4   // 2 or 4
) (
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

  localparam AW = (DEPTH > 2) ? 2 : 1;
  localparam [2:0] DEPTH3 = DEPTH;

  reg [31:0] mem [0:DEPTH-1];
  reg [AW-1:0] rptr;
  reg [AW-1:0] wptr;
  reg [2:0]    cnt;

  assign level = cnt;
  assign empty = (cnt == 3'd0);
  assign full  = (cnt == DEPTH3);
  assign rdata = mem[rptr];

  wire do_push = push & ~full;
  wire do_pop  = pop & ~empty;

  integer i;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (i = 0; i < DEPTH; i = i + 1) mem[i] <= 32'd0;
      rptr <= {AW{1'b0}};
      wptr <= {AW{1'b0}};
      cnt  <= 3'd0;
    end else if (clr) begin
      rptr <= {AW{1'b0}};
      wptr <= {AW{1'b0}};
      cnt  <= 3'd0;
    end else begin
      if (do_push) begin
        mem[wptr] <= wdata;
        wptr <= wptr + 1'b1;
      end
      if (do_pop)  rptr <= rptr + 1'b1;
      if (do_push & ~do_pop) cnt <= cnt + 3'd1;
      else if (do_pop & ~do_push) cnt <= cnt - 3'd1;
    end
  end

endmodule
