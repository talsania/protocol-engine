/*
 * Copyright (c) 2026 Krishang Talsania
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Protocol engine: four programmable pin engines with a shared program memory,
// controlled by a host over SPI. See docs/isa.md.
module tt_um_talsania_protocol_engine (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  // ---------------------------------------------------------------------------
  // Reset: asserted at once, released two clocks after rst_n goes high
  // ---------------------------------------------------------------------------
  // rst_sync[1] drives the engines' asynchronous resets and rst_sync[0] feeds
  // rst_sync[1]: the usual two-flop reset synchroniser, so this lint is expected.
  /* verilator lint_off SYNCASYNCNET */
  reg [1:0] rst_sync;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) rst_sync <= 2'b00;
    else        rst_sync <= {rst_sync[0], 1'b1};
  end
  wire rst_ni = rst_sync[1];
  /* verilator lint_on SYNCASYNCNET */

  // ---------------------------------------------------------------------------
  // Input synchronisers
  // ---------------------------------------------------------------------------
  wire [2:0] host_s;   // {MOSI, CS_N, SCK}
  pe_sync #(.W(3), .RST_VAL(3'b010)) u_sync_host (
      .clk(clk), .rst_n(rst_ni), .d(ui_in[2:0]), .q(host_s)
  );

  wire [11:0] gpio_s;
  pe_sync #(.W(12), .RST_VAL(12'd0)) u_sync_gpio (
      .clk(clk), .rst_n(rst_ni), .d({ui_in[7:4], uio_in}), .q(gpio_s)
  );

  wire [15:0] gpio_in = {4'd0, gpio_s};

  // ---------------------------------------------------------------------------
  // Host SPI target
  // ---------------------------------------------------------------------------
  wire        cmd_stb;
  wire [7:0]  cmd_now;
  reg  [31:0] rd_value;
  wire        prog_we, cfg_we, tx_we, ctrl_we, flag_we;
  wire [4:0]  prog_addr;
  wire [1:0]  cfg_eng, tx_eng;
  wire [3:0]  cfg_reg;
  wire [31:0] wdata;
  wire        miso;

  pe_host_spi u_spi (
      .clk(clk), .rst_n(rst_ni),
      .sck(host_s[0]), .cs_n(host_s[1]), .mosi(host_s[2]), .miso(miso),
      .cmd_stb(cmd_stb), .cmd_now(cmd_now), .rd_value(rd_value),
      .prog_we(prog_we), .prog_addr(prog_addr),
      .cfg_we(cfg_we), .cfg_eng(cfg_eng), .cfg_reg(cfg_reg),
      .tx_we(tx_we), .tx_eng(tx_eng),
      .ctrl_we(ctrl_we), .flag_we(flag_we),
      .wdata(wdata)
  );

  // ---------------------------------------------------------------------------
  // CONTROL and flags
  // ---------------------------------------------------------------------------
  reg  [3:0] enable;
  reg  [3:0] restart;
  reg  [7:0] flags;

  wire [7:0] fset0, fset1, fset2, fset3;
  wire [7:0] fclr0, fclr1, fclr2, fclr3;
  wire [7:0] host_fset = flag_we ? wdata[7:0] : 8'd0;
  wire [7:0] host_fclr = flag_we ? ~wdata[7:0] : 8'd0;
  wire [7:0] fset = fset0 | fset1 | fset2 | fset3 | host_fset;
  wire [7:0] fclr = fclr0 | fclr1 | fclr2 | fclr3 | host_fclr;

  always @(posedge clk or negedge rst_ni) begin
    if (!rst_ni) begin
      enable  <= 4'd0;
      restart <= 4'd0;
      flags   <= 8'd0;
    end else begin
      restart <= ctrl_we ? wdata[7:4] : 4'd0;
      if (ctrl_we) enable <= wdata[3:0];
      flags <= fset | (flags & ~fclr);   // set wins
    end
  end

  // ---------------------------------------------------------------------------
  // Program memory: 32 x 16 flops, host write only
  // ---------------------------------------------------------------------------
  wire [511:0] pmem;

  genvar gi;
  generate
    for (gi = 0; gi < 32; gi = gi + 1) begin : g_pmem
      reg [15:0] word;
      always @(posedge clk or negedge rst_ni) begin
        if (!rst_ni) word <= 16'd0;
        else if (prog_we && prog_addr == gi) word <= wdata[15:0];
      end
      assign pmem[gi*16 +: 16] = word;
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // Engines
  // ---------------------------------------------------------------------------
  wire [4:0]  pc0, pc1, pc2, pc3;
  wire [15:0] po0, po1, po2, po3;
  wire [15:0] pd0, pd1, pd2, pd3;
  wire        od0, od1, od2, od3;
  wire [31:0] rxd0, rxd1, rxd2, rxd3;
  wire [3:0]  rx_empty, tx_full, stalled, timeout;

  wire [3:0] cfg_sel = cfg_we ? (4'b0001 << cfg_eng) : 4'd0;
  wire [3:0] tx_sel  = tx_we  ? (4'b0001 << tx_eng)  : 4'd0;
  wire       is_pop  = cmd_stb & (cmd_now[7:2] == 6'b110000);
  wire [3:0] rx_sel  = is_pop ? (4'b0001 << cmd_now[1:0]) : 4'd0;

  wire [15:0] ins0, ins1, ins2, ins3, prog_rd;
  pe_pmem_rd u_rd0 (.mem(pmem), .addr(pc0), .data(ins0));
  pe_pmem_rd u_rd1 (.mem(pmem), .addr(pc1), .data(ins1));
  pe_pmem_rd u_rd2 (.mem(pmem), .addr(pc2), .data(ins2));
  pe_pmem_rd u_rd3 (.mem(pmem), .addr(pc3), .data(ins3));
  pe_pmem_rd u_rdh (.mem(pmem), .addr(cmd_now[4:0]), .data(prog_rd));

  pe_engine #(.HAS_CRC(1), .FIFO_DEPTH(2)) u_e0 (
      .clk(clk), .rst_n(rst_ni), .enable(enable[0]), .restart(restart[0]),
      .pc_o(pc0), .instr(ins0),
      .gpio(gpio_in), .flags(flags), .flag_set(fset0), .flag_clr(fclr0),
      .cfg_we(cfg_sel[0]), .cfg_addr(cfg_reg), .cfg_wdata(wdata),
      .tx_push(tx_sel[0]), .tx_wdata(wdata), .rx_pop(rx_sel[0]), .rx_rdata(rxd0),
      .rx_empty_o(rx_empty[0]), .tx_full_o(tx_full[0]),
      .pin_out_o(po0), .pin_dir_o(pd0), .open_drain_o(od0),
      .stalled_o(stalled[0]), .timeout_o(timeout[0])
  );

  pe_engine #(.HAS_CRC(0), .FIFO_DEPTH(2)) u_e1 (
      .clk(clk), .rst_n(rst_ni), .enable(enable[1]), .restart(restart[1]),
      .pc_o(pc1), .instr(ins1),
      .gpio(gpio_in), .flags(flags), .flag_set(fset1), .flag_clr(fclr1),
      .cfg_we(cfg_sel[1]), .cfg_addr(cfg_reg), .cfg_wdata(wdata),
      .tx_push(tx_sel[1]), .tx_wdata(wdata), .rx_pop(rx_sel[1]), .rx_rdata(rxd1),
      .rx_empty_o(rx_empty[1]), .tx_full_o(tx_full[1]),
      .pin_out_o(po1), .pin_dir_o(pd1), .open_drain_o(od1),
      .stalled_o(stalled[1]), .timeout_o(timeout[1])
  );

  pe_engine #(.HAS_CRC(0), .FIFO_DEPTH(2)) u_e2 (
      .clk(clk), .rst_n(rst_ni), .enable(enable[2]), .restart(restart[2]),
      .pc_o(pc2), .instr(ins2),
      .gpio(gpio_in), .flags(flags), .flag_set(fset2), .flag_clr(fclr2),
      .cfg_we(cfg_sel[2]), .cfg_addr(cfg_reg), .cfg_wdata(wdata),
      .tx_push(tx_sel[2]), .tx_wdata(wdata), .rx_pop(rx_sel[2]), .rx_rdata(rxd2),
      .rx_empty_o(rx_empty[2]), .tx_full_o(tx_full[2]),
      .pin_out_o(po2), .pin_dir_o(pd2), .open_drain_o(od2),
      .stalled_o(stalled[2]), .timeout_o(timeout[2])
  );

  pe_engine #(.HAS_CRC(0), .FIFO_DEPTH(2)) u_e3 (
      .clk(clk), .rst_n(rst_ni), .enable(enable[3]), .restart(restart[3]),
      .pc_o(pc3), .instr(ins3),
      .gpio(gpio_in), .flags(flags), .flag_set(fset3), .flag_clr(fclr3),
      .cfg_we(cfg_sel[3]), .cfg_addr(cfg_reg), .cfg_wdata(wdata),
      .tx_push(tx_sel[3]), .tx_wdata(wdata), .rx_pop(rx_sel[3]), .rx_rdata(rxd3),
      .rx_empty_o(rx_empty[3]), .tx_full_o(tx_full[3]),
      .pin_out_o(po3), .pin_dir_o(pd3), .open_drain_o(od3),
      .stalled_o(stalled[3]), .timeout_o(timeout[3])
  );

  // ---------------------------------------------------------------------------
  // Host read data (captured when the command byte completes)
  // ---------------------------------------------------------------------------
  wire [31:0] status = {4'd0, timeout, flags, stalled, tx_full, ~rx_empty, enable};

  reg [31:0] rx_head;
  always @(*) begin
    case (cmd_now[1:0])
      2'd0: rx_head = rxd0;
      2'd1: rx_head = rxd1;
      2'd2: rx_head = rxd2;
      default: rx_head = rxd3;
    endcase
  end

  always @(*) begin
    if (cmd_now[7:5] == 3'b001)
      rd_value = {prog_rd, 16'd0};
    else if (cmd_now[7:2] == 6'b110000)
      rd_value = rx_empty[cmd_now[1:0]] ? 32'd0 : rx_head;
    else if (cmd_now == 8'hE0)
      rd_value = status;
    else if (cmd_now == 8'hE1)
      rd_value = {gpio_in, 16'd0};
    else
      rd_value = 32'd0;
  end

  // ---------------------------------------------------------------------------
  // Pin fabric: highest-numbered engine with pin_dir = 1 drives the pin
  // ---------------------------------------------------------------------------
  reg [11:0] g_oe, g_out;
  integer p;
  always @(*) begin
    for (p = 0; p < 12; p = p + 1) begin
      if (pd3[p]) begin
        g_oe[p]  = od3 ? ~po3[p] : 1'b1;
        g_out[p] = od3 ? 1'b0 : po3[p];
      end else if (pd2[p]) begin
        g_oe[p]  = od2 ? ~po2[p] : 1'b1;
        g_out[p] = od2 ? 1'b0 : po2[p];
      end else if (pd1[p]) begin
        g_oe[p]  = od1 ? ~po1[p] : 1'b1;
        g_out[p] = od1 ? 1'b0 : po1[p];
      end else if (pd0[p]) begin
        g_oe[p]  = od0 ? ~po0[p] : 1'b1;
        g_out[p] = od0 ? 1'b0 : po0[p];
      end else begin
        g_oe[p]  = 1'b0;
        g_out[p] = 1'b0;
      end
    end
  end

  wire host_irq = (|(~rx_empty)) | (|flags[7:4]);

  assign uio_out = g_out[7:0];
  assign uio_oe  = g_oe[7:0];
  assign uo_out  = {g_out[11:8] & g_oe[11:8],
                    |(stalled & enable),
                    enable[0] & ~stalled[0],
                    host_irq,
                    miso};

  // List all unused inputs to prevent warnings
  wire _unused = &{ena, ui_in[3], pd0[15:12], pd1[15:12], pd2[15:12], pd3[15:12],
                   po0[15:12], po1[15:12], po2[15:12], po3[15:12], 1'b0};

endmodule
