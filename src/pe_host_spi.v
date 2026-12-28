/*
 * Copyright (c) 2026 Krishang Talsania
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Host SPI target, mode 0, MSB first. All inputs are already synchronised to clk.
// SCK edges are detected in the clk domain (SCK is not used as a clock).
//
// Outputs are single-clock strobes:
//   cmd_stb  : command byte just completed (cmd_now valid). The out value on
//              rd_value is captured in the same clock.
//   *_we     : a write command completed with all its data bytes.
module pe_host_spi (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        sck,
    input  wire        cs_n,
    input  wire        mosi,
    output wire        miso,

    output wire        cmd_stb,
    output wire [7:0]  cmd_now,
    input  wire [31:0] rd_value,    // left-aligned out data (MSB first)

    output wire        prog_we,     // write program word
    output wire [4:0]  prog_addr,
    output wire        cfg_we,      // write engine config register
    output wire [1:0]  cfg_eng,
    output wire [3:0]  cfg_reg,
    output wire        tx_we,       // push into TX FIFO
    output wire [1:0]  tx_eng,
    output wire        ctrl_we,     // CONTROL
    output wire        flag_we,     // host flag write
    output wire [31:0] wdata        // data of the completed write (right-aligned)
);

  reg        sck_d;
  reg [5:0]  bitcnt;   // rising edges seen in this frame (saturates at 63)
  reg [7:0]  cmd;
  reg [30:0] sh_in;
  reg [31:0] sh_out;

  wire rise = sck & ~sck_d;
  wire fall = ~sck & sck_d;
  wire act  = ~cs_n & rise;

  wire [31:0] sh_next = {sh_in, mosi};

  assign miso    = sh_out[31];
  assign cmd_now = sh_next[7:0];
  assign cmd_stb = act & (bitcnt == 6'd7);
  assign wdata   = sh_next;

  // Command decode on the stored command byte
  wire is_prog_w = (cmd[7:5] == 3'b000);
  wire is_cfg_w  = (cmd[7:6] == 2'b01);
  wire is_tx_w   = (cmd[7:2] == 6'b100000);
  wire is_ctrl   = (cmd == 8'hF0);
  wire is_flag   = (cmd == 8'hF1);

  assign prog_we   = act & is_prog_w & (bitcnt == 6'd23);
  assign prog_addr = cmd[4:0];
  assign cfg_we    = act & is_cfg_w & (bitcnt == 6'd39);
  assign cfg_eng   = cmd[5:4];
  assign cfg_reg   = cmd[3:0];
  assign tx_we     = act & is_tx_w & (bitcnt == 6'd39);
  assign tx_eng    = cmd[1:0];
  assign ctrl_we   = act & is_ctrl & (bitcnt == 6'd15);
  assign flag_we   = act & is_flag & (bitcnt == 6'd15);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sck_d  <= 1'b0;
      bitcnt <= 6'd0;
      cmd    <= 8'd0;
      sh_in  <= 31'd0;
      sh_out <= 32'd0;
    end else begin
      sck_d <= sck;
      if (cs_n) begin
        bitcnt <= 6'd0;
        sh_out <= 32'd0;
      end else if (rise) begin
        sh_in <= sh_next[30:0];
        if (bitcnt != 6'd63) bitcnt <= bitcnt + 6'd1;
        if (bitcnt == 6'd7) begin
          cmd    <= sh_next[7:0];
          sh_out <= rd_value;
        end
      end else if (fall) begin
        // First out bit (MSB) is presented right after the command byte;
        // shift after each following falling edge.
        if (bitcnt >= 6'd9) sh_out <= {sh_out[30:0], 1'b0};
      end
    end
  end

endmodule
