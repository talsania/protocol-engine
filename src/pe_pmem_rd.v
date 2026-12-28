/*
 * Copyright (c) 2026 Krishang Talsania
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Combinational 32 x 16 read port as a binary mux tree.
// mem[16*a +: 16] is word a.
module pe_pmem_rd (
    input  wire [511:0] mem,
    input  wire [4:0]   addr,
    output wire [15:0]  data
);

  wire [255:0] l4 = addr[4] ? mem[511:256] : mem[255:0];
  wire [127:0] l3 = addr[3] ? l4[255:128]  : l4[127:0];
  wire [63:0]  l2 = addr[2] ? l3[127:64]   : l3[63:0];
  wire [31:0]  l1 = addr[1] ? l2[63:32]    : l2[31:0];
  assign data     = addr[0] ? l1[31:16]    : l1[15:0];

endmodule
