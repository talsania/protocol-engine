/*
 * Copyright (c) 2026 Krishang Talsania
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// One protocol engine: config registers, fractional clock divider, sequencer,
// ISR/OSR, X/Y, CRC, line coder, pin registers and its TX/RX FIFOs.
// See docs/isa.md.
module pe_engine #(
    parameter HAS_CRC    = 1,   // 0: no CRC unit; CRC reads 0 and the CRC_OK condition is false
    parameter FIFO_DEPTH = 4    // TX / RX FIFO depth in words (2 or 4)
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        enable,
    input  wire        restart,     // one-shot

    // program memory read port
    output wire [4:0]  pc_o,
    input  wire [15:0] instr,

    // synchronised GPIO inputs and shared flags
    input  wire [15:0] gpio,
    input  wire [7:0]  flags,
    output reg  [7:0]  flag_set,
    output reg  [7:0]  flag_clr,

    // host config write
    input  wire        cfg_we,
    input  wire [3:0]  cfg_addr,
    input  wire [31:0] cfg_wdata,

    // host FIFO access
    input  wire        tx_push,
    input  wire [31:0] tx_wdata,
    input  wire        rx_pop,
    output wire [31:0] rx_rdata,
    output wire        rx_empty_o,
    output wire        tx_full_o,

    // pins
    output wire [15:0] pin_out_o,
    output wire [15:0] pin_dir_o,
    output wire        open_drain_o,

    output wire        stalled_o,
    output wire        timeout_o
);

  // ---------------------------------------------------------------------------
  // Configuration registers
  // ---------------------------------------------------------------------------
  reg [23:0] clkdiv;
  reg [3:0]  out_base, set_base, side_base, in_base, jmp_pin;
  reg [2:0]  set_count;
  reg [1:0]  side_count;
  reg [4:0]  wrap_bottom, wrap_top, start_addr;
  reg        open_drain;
  reg [2:0]  cond_sel_rst;
  reg        in_right, out_right, autopush, autopull;
  reg [4:0]  push_thresh, pull_thresh;
  reg        nrzi_en, stuff_en;
  reg [2:0]  stuff_len;
  reg [31:0] crc_poly, crc_init, crc_check;
  reg [4:0]  crc_wm1;
  reg        crc_src, crc_en;
  reg [15:0] timer_cfg;

  // ---------------------------------------------------------------------------
  // Engine state
  // ---------------------------------------------------------------------------
  reg [4:0]  pc;
  reg [4:0]  delay_cnt;
  reg [31:0] x, y, isr, osr, crc;
  reg [5:0]  isr_cnt, osr_cnt;
  reg [15:0] pin_out, pin_dir;
  reg [23:0] acc;
  reg [2:0]  run;
  reg        nrzi_last;
  reg        timeout;
  reg [15:0] timer;
  reg        timer_act;
  reg [2:0]  cond_sel;
  reg        stalled;

  assign pc_o         = pc;
  assign pin_out_o    = pin_out;
  assign pin_dir_o    = pin_dir;
  assign open_drain_o = open_drain;
  assign stalled_o    = stalled;
  assign timeout_o    = timeout;

  // ---------------------------------------------------------------------------
  // FIFOs
  // ---------------------------------------------------------------------------
  reg         tx_pop;
  reg         rx_push;
  reg  [31:0] rx_push_data;
  wire [31:0] tx_head;
  wire [2:0]  tx_level, rx_level;
  wire        tx_empty, tx_full, rx_empty, rx_full;

  pe_fifo #(.DEPTH(FIFO_DEPTH)) u_tx (
      .clk(clk), .rst_n(rst_n), .clr(restart),
      .push(tx_push), .wdata(tx_wdata),
      .pop(tx_pop), .rdata(tx_head),
      .level(tx_level), .empty(tx_empty), .full(tx_full)
  );

  pe_fifo #(.DEPTH(FIFO_DEPTH)) u_rx (
      .clk(clk), .rst_n(rst_n), .clr(restart),
      .push(rx_push), .wdata(rx_push_data),
      .pop(rx_pop), .rdata(rx_rdata),
      .level(rx_level), .empty(rx_empty), .full(rx_full)
  );

  assign rx_empty_o = rx_empty;
  assign tx_full_o  = tx_full;

  // ---------------------------------------------------------------------------
  // Helpers
  // ---------------------------------------------------------------------------
  /* verilator lint_off UNUSEDSIGNAL */  // half of each rotate temporary is unused by design
  function [15:0] rotl16;
    input [15:0] v;
    input [3:0]  s;
    reg   [31:0] t;
    begin
      t      = {v, v} << s;
      rotl16 = t[31:16];
    end
  endfunction

  function [15:0] rotr16;
    input [15:0] v;
    input [3:0]  s;
    reg   [31:0] t;
    begin
      t      = {v, v} >> s;
      rotr16 = t[15:0];
    end
  endfunction
  /* verilator lint_on UNUSEDSIGNAL */

  function [31:0] rev32;
    input [31:0] v;
    integer i;
    begin
      for (i = 0; i < 32; i = i + 1) rev32[i] = v[31-i];
    end
  endfunction

  // ---------------------------------------------------------------------------
  // Clock divider
  // ---------------------------------------------------------------------------
  // tick when acc + 256 >= DIV, i.e. acc >= DIV - 256 (= dm, DIV at least 256)
  wire [15:0] div_int  = clkdiv[23:8];
  wire [23:0] dm       = (div_int == 16'd0) ? 24'd0 : {div_int - 16'd1, clkdiv[7:0]};
  wire [24:0] acc_wrap = {1'b0, acc} - {1'b0, dm};       // acc + 256 - DIV
  wire        tick     = enable & ~acc_wrap[24];
  wire [23:0] acc_inc  = {acc[23:8] + 16'd1, acc[7:0]};   // acc + 256

  // ---------------------------------------------------------------------------
  // Instruction decode
  // ---------------------------------------------------------------------------
  wire [2:0] op  = instr[15:13];
  wire [4:0] ds  = instr[12:8];
  wire [7:0] opd = instr[7:0];

  reg [2:0] sidev;
  reg [4:0] dly;
  reg [2:0] side_m;
  always @(*) begin
    case (side_count)
      2'd0: begin sidev = 3'd0;              dly = ds;              side_m = 3'b000; end
      2'd1: begin sidev = {2'b00, ds[4]};    dly = {1'b0, ds[3:0]}; side_m = 3'b001; end
      2'd2: begin sidev = {1'b0, ds[4:3]};   dly = {2'b00, ds[2:0]}; side_m = 3'b011; end
      default: begin sidev = ds[4:2];        dly = {3'b000, ds[1:0]}; side_m = 3'b111; end
    endcase
  end

  wire [5:0] push_th = (push_thresh == 5'd0) ? 6'd32 : {1'b0, push_thresh};
  wire [5:0] pull_th = (pull_thresh == 5'd0) ? 6'd32 : {1'b0, pull_thresh};

  wire [15:0] gin_rot = rotr16(gpio, in_base);

  // CRC mask and compare
  wire [31:0] crc_mask = ~(32'hFFFFFFFE << crc_wm1);
  wire crc_eq = (HAS_CRC != 0) & ((((crc ^ crc_check) & crc_mask) == 32'd0));

  wire stuff_pending = stuff_en & (run == stuff_len);

  reg cond_val;
  always @(*) begin
    case (cond_sel)
      3'd0: cond_val = gpio[jmp_pin];
      3'd1: cond_val = stuff_pending;
      3'd2: cond_val = crc_eq;
      3'd3: cond_val = timeout;
      3'd4: cond_val = ~tx_empty;
      3'd5: cond_val = ~rx_full;
      3'd6: cond_val = out_right ? osr[0] : osr[31];
      default: cond_val = x[0];
    endcase
  end

  wire [31:0] status_eng = {10'd0, 2'b00, run, timeout, flags, rx_level, tx_level, rx_full, tx_empty};

  // Bit count for IN / OUT (count 0 means 32; DEC / ENC use 1)
  wire       is_in   = (op == 3'd2);
  wire       one_bit = (is_in & (opd[7:5] == 3'd4)) | ((op == 3'd3) & (opd[7:5] == 3'd7));
  wire [5:0] nbits   = one_bit ? 6'd1 : ((opd[4:0] == 5'd0) ? 6'd32 : {1'b0, opd[4:0]});

  wire [31:0] nmask = nbits[5] ? 32'hFFFFFFFF : ~(32'hFFFFFFFF << nbits[4:0]);

  // ---------------------------------------------------------------------------
  // Decode
  // ---------------------------------------------------------------------------
  wire op_jmp  = (op == 3'd0);
  wire op_wait = (op == 3'd1);
  wire op_out  = (op == 3'd3);
  wire op_pp   = (op == 3'd4);
  wire op_mov  = (op == 3'd5);
  wire op_flag = (op == 3'd6);
  wire op_set  = (op == 3'd7);
  wire [2:0] fa = opd[7:5];        // JMP cond / IN src / OUT, MOV, SET dst
  wire       is_dec = is_in & (fa == 3'd4);
  wire       is_enc = op_out & (fa == 3'd7);
  wire       is_sync = op_flag & opd[7];

  // DEC sample
  wire dec_g = gin_rot[0];
  wire dec_v = nrzi_en ? (dec_g == nrzi_last) : dec_g;

  // Shared IN / MOV source mux (MOV source numbering; IN src mapped onto it)
  //   0 PINS, 1 X, 2 Y, 3 zero, 4 ISR, 5 OSR, 6 CRC, 7 STATUS
  wire [2:0] ssel = op_mov ? opd[2:0] :
                    (fa[2] ? ((fa == 3'd4) ? 3'd3 : (fa - 3'd1)) : fa);
  wire [31:0] pins32 = {(op_mov ? 16'd0 : gin_rot), gin_rot};
  wire [31:0] sm_a = ssel[0] ? x   : pins32;
  wire [31:0] sm_b = ssel[0] ? 32'd0 : y;
  wire [31:0] sm_c = ssel[0] ? osr : isr;
  wire [31:0] sm_d = ssel[0] ? status_eng : crc;
  wire [31:0] sm_ab = ssel[1] ? sm_b : sm_a;
  wire [31:0] sm_cd = ssel[1] ? sm_d : sm_c;
  wire [31:0] src_v = ssel[2] ? sm_cd : sm_ab;
  wire [31:0] in_data = {src_v[31:1], src_v[0] | (is_dec & dec_v)};
  wire [31:0] mov_v = (opd[4:3] == 2'd1) ? ~src_v :
                      (opd[4:3] == 2'd2) ? rev32(src_v) : src_v;

  // OUT autopull
  wire        need_pull = autopull & (osr_cnt >= pull_th);
  wire [31:0] osr_src   = need_pull ? tx_head : osr;
  wire [5:0]  osr_scnt  = need_pull ? 6'd0 : osr_cnt;

  // Shared 64-bit funnel shifter (an instruction is either IN or OUT):
  //   F = {A, B} << n, Fh = F[63:32], Fl = F[31:0]
  //   IN  right: A = rev(ISR), B = rev(data) -> ISR' = rev(Fh)
  //   IN  left : A = 0,        B = ISR       -> ISR' = Fl | data[n-1:0]
  //   OUT left : A = 0,        B = OSR       -> data = Fh, OSR' = Fl
  //   OUT right: A = 0,        B = rev(OSR)  -> OSR' = rev(Fl), data = OSR[n-1:0]
  wire [31:0] in_datam = in_data & nmask;
  wire [31:0] fs_a = (is_in & in_right) ? rev32(isr) : 32'd0;
  wire [31:0] fs_b = is_in ? (in_right ? rev32(in_data) : isr) :
                     (out_right ? rev32(osr_src) : osr_src);
  wire [63:0] fs   = {fs_a, fs_b} << nbits;
  wire [31:0] fs_h = fs[63:32];
  wire [31:0] fs_l = fs[31:0];

  wire [31:0] isr_shifted = in_right ? rev32(fs_h) : (fs_l | in_datam);
  wire [6:0]  isr_sum     = {1'b0, isr_cnt} + {1'b0, nbits};
  wire [5:0]  isr_newcnt  = isr_sum[6:5] != 2'b00 ? 6'd32 : isr_sum[5:0];

  wire [31:0] out_data    = out_right ? (osr_src & nmask) : fs_h;
  wire [31:0] osr_shifted = out_right ? rev32(fs_l) : fs_l;
  wire [6:0]  osr_sum     = {1'b0, osr_scnt} + {1'b0, nbits};
  wire [5:0]  osr_newcnt  = osr_sum[6:5] != 2'b00 ? 6'd32 : osr_sum[5:0];

  // OUT PINS / PINDIRS data folded to 16 bits (later bits win when n > 16)
  wire [15:0] out_data16 = (out_data[31:16] & nmask[31:16]) | (out_data[15:0] & ~nmask[31:16]);

  // CRC feed bits: IN in arrival order (data bit 0 first), OUT in the order
  // the bits leave the OSR.
  reg  [7:0] out_crc_bits;
  integer ci;
  always @(*) begin
    for (ci = 0; ci < 8; ci = ci + 1)
      out_crc_bits[ci] = out_right ? osr_src[ci] : osr_src[31-ci];
  end

  // WAIT value
  wire wv_a = opd[5] ? gin_rot[opd[3:0]] : gpio[opd[3:0]];
  wire wv_b = opd[5] ? cond_val : flags[opd[2:0]];
  wire wait_val = opd[6] ? wv_b : wv_a;

  wire       cur_out_pin = pin_out[out_base];
  wire [2:0] run_inc     = (run == 3'd7) ? 3'd7 : run + 3'd1;

  // ---------------------------------------------------------------------------
  // Stall / execute
  // ---------------------------------------------------------------------------
  wire attempt = tick & (delay_cnt == 5'd0) & ~restart;

  // JMP condition
  wire x_zero = (x == 32'd0);
  wire y_zero = (y == 32'd0);
  reg  jcond;
  always @(*) begin
    case (fa)
      3'd0: jcond = 1'b1;
      3'd1: jcond = x_zero;
      3'd2: jcond = ~x_zero;
      3'd3: jcond = y_zero;
      3'd4: jcond = ~y_zero;
      3'd5: jcond = (x != y);
      3'd6: jcond = cond_val;
      default: jcond = (osr_cnt < pull_th);
    endcase
  end

  // WAIT
  wire wait_ok = (wait_val == opd[7]);
  wire wait_to = ~wait_ok & (timer_cfg != 16'd0) & timer_act & (timer == 16'd1);
  // IN
  wire dec_stuff = is_dec & stuff_pending;
  wire in_push   = autopush & (isr_newcnt >= push_th);
  // OUT
  wire enc_stuff = is_enc & stuff_pending;
  // PUSH / PULL
  wire pp_pull  = opd[7];
  wire push_nop = opd[6] & (isr_cnt < push_th);
  wire pull_nop = opd[6] & (osr_cnt < pull_th);
  wire pp_nop   = pp_pull ? pull_nop : push_nop;
  wire pp_bad   = pp_pull ? tx_empty : rx_full;
  // FLAG
  wire [2:0] fidx = opd[2:0];
  wire flag_cur   = flags[fidx];

  wire stall_c = (op_wait & ~wait_ok & ~wait_to) |
                 (is_in & ~dec_stuff & in_push & rx_full) |
                 (op_out & ~enc_stuff & need_pull & tx_empty) |
                 (op_pp & ~pp_nop & pp_bad & opd[5]) |
                 (op_flag & ~opd[7] & (opd[6:5] == 2'd2) & ~flag_cur);
  wire stall = attempt & stall_c;
  wire exec  = attempt & ~stall_c;

  wire e_in   = exec & is_in & ~dec_stuff;    // IN that shifts
  wire e_out  = exec & op_out & ~enc_stuff;   // OUT that consumes OSR bits
  wire e_mov  = exec & op_mov;
  wire e_set  = exec & op_set;
  wire e_pp   = exec & op_pp & ~pp_nop;       // PUSH / PULL that acts
  wire e_sync = exec & is_sync;
  wire e_flag = exec & op_flag & ~opd[7];

  // X / Y
  wire x_dec = exec & op_jmp & (fa == 3'd2);
  wire y_dec = exec & op_jmp & (fa == 3'd4);
  wire x_out = e_out & (fa == 3'd1);
  wire y_out = e_out & (fa == 3'd2);
  wire x_mov = e_mov & (fa == 3'd1);
  wire y_mov = e_mov & (fa == 3'd2);
  wire x_set = e_set & (fa == 3'd1);
  wire y_set = e_set & (fa == 3'd2);
  wire [31:0] imm = {27'd0, opd[4:0]};
  wire [31:0] xy_v = op_set ? imm : op_mov ? mov_v : out_data;
  wire [31:0] n_x = (x_out | x_mov | x_set) ? xy_v : x_dec ? x - 32'd1 : x;
  wire [31:0] n_y = (y_out | y_mov | y_set) ? xy_v : y_dec ? y - 32'd1 : y;

  // ISR
  wire do_push  = (e_in & in_push) | (e_pp & ~pp_pull & ~rx_full);
  wire isr_zero = (e_in & in_push) | (e_pp & ~pp_pull);
  wire isr_sh   = e_in & ~in_push;
  wire isr_ld   = (e_out & (fa == 3'd6)) | (e_mov & (fa == 3'd3));
  wire [31:0] n_isr = isr_zero ? 32'd0 : isr_sh ? isr_shifted :
                      isr_ld ? (op_mov ? mov_v : out_data) : isr;
  wire [5:0]  n_isr_cnt = (isr_zero | (e_mov & (fa == 3'd3))) ? 6'd0 :
                          isr_sh ? isr_newcnt : isr_ld ? nbits : isr_cnt;

  // OSR
  wire osr_pull = e_pp & pp_pull;
  wire osr_mov  = e_mov & (fa == 3'd4);
  wire [31:0] n_osr = e_out ? osr_shifted :
                      osr_pull ? (tx_empty ? x : tx_head) :
                      osr_mov ? mov_v : osr;
  wire [5:0]  n_osr_cnt = e_out ? osr_newcnt : (osr_pull | osr_mov) ? 6'd0 : osr_cnt;

  // FIFOs
  always @(*) begin
    tx_pop       = (e_out & need_pull) | (osr_pull & ~tx_empty);
    rx_push      = do_push;
    rx_push_data = op_pp ? isr : isr_shifted;
  end

  // CRC
  wire crc_feed = crc_en & (nbits <= 6'd8) & ((e_in & ~crc_src) | (e_out & crc_src));
  wire crc_ini  = (exec & op_pp & opd[4]) | (e_sync & opd[3]);
  wire crc_mov  = e_mov & (fa == 3'd6);
  wire [7:0]  crc_bits = is_in ? in_data[7:0] : out_crc_bits;
  wire [3:0]  crc_n    = nbits[3:0];
  wire [31:0] crc_upd;

  pe_crc u_crc (
      .crc_in(crc), .poly(crc_poly), .wm1(crc_wm1),
      .bits(crc_bits), .n(crc_n), .crc_out(crc_upd)
  );

  wire [31:0] n_crc = crc_feed ? crc_upd : crc_ini ? crc_init : crc_mov ? mov_v : crc;

  // PC / delay
  wire jump = exec & ((op_jmp & jcond) | (op_out & (fa == 3'd5)) | (op_mov & (fa == 3'd5)));
  wire [4:0] jtarget = op_jmp ? opd[4:0] : op_out ? out_data[4:0] : mov_v[4:0];
  wire [4:0] n_pc = jump ? jtarget :
                    exec ? ((pc == wrap_top) ? wrap_bottom : pc + 5'd1) : pc;
  wire [4:0] n_delay = (tick & (delay_cnt != 5'd0)) ? delay_cnt - 5'd1 :
                       exec ? dly : delay_cnt;

  // Line state
  wire enc_v   = ~enc_stuff & out_data[0];
  wire enc_bit = nrzi_en ? (enc_v ? cur_out_pin : ~cur_out_pin) : enc_v;
  wire run_clr = exec & (enc_stuff | dec_stuff | (is_sync & opd[1]));
  wire run_upd = stuff_en & ((e_out & is_enc) | (e_in & is_dec));
  wire run_bit = is_enc ? out_data[0] : dec_v;
  wire [2:0] n_run = run_clr ? 3'd0 : run_upd ? (run_bit ? run_inc : 3'd0) : run;
  wire last_ld = exec & ((is_dec & nrzi_en) | (is_sync & opd[1]));
  wire n_last  = last_ld ? dec_g : nrzi_last;

  // Timeout / timer
  wire wait_stall = stall & op_wait;
  wire n_timeout = (exec & op_wait & wait_to) ? 1'b1 :
                   (e_sync & opd[2]) ? 1'b0 : timeout;
  wire [15:0] n_timer = wait_stall ? (timer_act ? timer - 16'd1 : timer_cfg) : timer;
  wire n_timer_act = wait_stall ? 1'b1 : exec ? 1'b0 : timer_act;

  wire [2:0] n_cond_sel = (e_set & (fa == 3'd5)) ? opd[2:0] : cond_sel;
  wire n_stalled = attempt ? stall_c : stalled;
  wire acc_zero = e_sync & opd[0];

  // Flags
  always @(*) begin
    flag_set = 8'd0;
    flag_clr = 8'd0;
    if (e_flag) begin
      if (opd[6:5] == 2'd0) flag_set[fidx] = 1'b1;
      if (opd[6:5] == 2'd1 || opd[6:5] == 2'd2) flag_clr[fidx] = 1'b1;
    end
  end

  // Pin write port
  // SET PINS / PINDIRS: pins SET_BASE + i for i < SET_COUNT, data[i] = 0 for i >= 5

  wire pw_out = (e_out & (fa == 3'd0)) | (exec & is_enc) |
                (e_mov & (fa == 3'd0)) | (e_set & (fa == 3'd0));
  wire pw_dir = (e_out & (fa == 3'd4)) | (e_mov & (fa == 3'd7)) | (e_set & (fa == 3'd4));
  wire [3:0]  pw_base = op_set ? set_base : out_base;
  wire [15:0] pw_data = is_enc ? {15'd0, enc_bit} : op_out ? out_data16 :
                        op_mov ? mov_v[15:0] : {11'd0, opd[4:0]};
  wire [15:0] pw_mask = is_enc ? 16'h0001 : op_out ? nmask[15:0] :
                        op_mov ? 16'hFFFF : ~(16'hFFFF << set_count);

  // Pin register update: instruction write, then side-set (side-set wins)
  wire [15:0] pw_rd = rotl16(pw_data, pw_base);
  wire [15:0] pw_rm = rotl16(pw_mask, pw_base);
  wire [15:0] po1 = pw_out ? ((pin_out & ~pw_rm) | (pw_rd & pw_rm)) : pin_out;
  wire [15:0] pd1 = pw_dir ? ((pin_dir & ~pw_rm) | (pw_rd & pw_rm)) : pin_dir;
  wire [15:0] sd_rd = rotl16({13'd0, sidev}, side_base);
  wire [15:0] sd_rm = rotl16({13'd0, side_m}, side_base);
  wire [15:0] po2 = attempt ? ((po1 & ~sd_rm) | (sd_rd & sd_rm)) : po1;

  // ---------------------------------------------------------------------------
  // Registers
  // ---------------------------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      clkdiv       <= 24'h000100;
      out_base     <= 4'd0;
      set_base     <= 4'd0;
      set_count    <= 3'd0;
      side_base    <= 4'd0;
      side_count   <= 2'd0;
      in_base      <= 4'd0;
      jmp_pin      <= 4'd0;
      wrap_bottom  <= 5'd0;
      wrap_top     <= 5'd31;
      start_addr   <= 5'd0;
      open_drain   <= 1'b0;
      cond_sel_rst <= 3'd0;
      in_right     <= 1'b0;
      out_right    <= 1'b0;
      autopush     <= 1'b0;
      autopull     <= 1'b0;
      push_thresh  <= 5'd0;
      pull_thresh  <= 5'd0;
      nrzi_en      <= 1'b0;
      stuff_en     <= 1'b0;
      stuff_len    <= 3'd0;
      crc_poly     <= 32'd0;
      crc_init     <= 32'd0;
      crc_check    <= 32'd0;
      crc_wm1      <= 5'd0;
      crc_src      <= 1'b0;
      crc_en       <= 1'b0;
      timer_cfg    <= 16'd0;

      pc        <= 5'd0;
      delay_cnt <= 5'd0;
      x         <= 32'd0;
      y         <= 32'd0;
      isr       <= 32'd0;
      osr       <= 32'd0;
      crc       <= 32'd0;
      isr_cnt   <= 6'd0;
      osr_cnt   <= 6'd0;
      pin_out   <= 16'd0;
      pin_dir   <= 16'd0;
      acc       <= 24'd0;
      run       <= 3'd0;
      nrzi_last <= 1'b0;
      timeout   <= 1'b0;
      timer     <= 16'd0;
      timer_act <= 1'b0;
      cond_sel  <= 3'd0;
      stalled   <= 1'b0;
    end else begin
      // -------- config writes
      if (cfg_we) begin
        case (cfg_addr)
          4'd0: clkdiv <= cfg_wdata[23:0];
          4'd1: begin
            out_base   <= cfg_wdata[3:0];
            set_base   <= cfg_wdata[7:4];
            set_count  <= cfg_wdata[10:8];
            side_base  <= cfg_wdata[15:12];
            side_count <= cfg_wdata[17:16];
            in_base    <= cfg_wdata[23:20];
            jmp_pin    <= cfg_wdata[27:24];
          end
          4'd2: begin
            wrap_bottom  <= cfg_wdata[4:0];
            wrap_top     <= cfg_wdata[12:8];
            start_addr   <= cfg_wdata[20:16];
            open_drain   <= cfg_wdata[24];
            cond_sel_rst <= cfg_wdata[27:25];
          end
          4'd3: begin
            in_right    <= cfg_wdata[0];
            out_right   <= cfg_wdata[1];
            autopush    <= cfg_wdata[2];
            autopull    <= cfg_wdata[3];
            push_thresh <= cfg_wdata[12:8];
            pull_thresh <= cfg_wdata[20:16];
          end
          4'd4: begin
            nrzi_en   <= cfg_wdata[0];
            stuff_en  <= cfg_wdata[1];
            stuff_len <= cfg_wdata[6:4];
          end
          4'd5: if (HAS_CRC != 0) crc_poly  <= cfg_wdata;
          4'd6: if (HAS_CRC != 0) crc_init  <= cfg_wdata;
          4'd7: if (HAS_CRC != 0) crc_check <= cfg_wdata;
          4'd8: begin
            if (HAS_CRC != 0) begin
              crc_wm1 <= cfg_wdata[4:0];
              crc_src <= cfg_wdata[8];
              crc_en  <= cfg_wdata[9];
            end
          end
          4'd9: timer_cfg <= cfg_wdata[15:0];
          default: ;
        endcase
      end

      // -------- engine state
      if (restart) begin
        pc        <= start_addr;
        delay_cnt <= 5'd0;
        isr       <= 32'd0;
        osr       <= 32'd0;
        isr_cnt   <= 6'd0;
        osr_cnt   <= 6'd32;
        acc       <= 24'd0;
        run       <= 3'd0;
        timeout   <= 1'b0;
        timer     <= 16'd0;
        timer_act <= 1'b0;
        crc       <= (HAS_CRC != 0) ? crc_init : 32'd0;
        pin_out   <= 16'd0;
        pin_dir   <= 16'd0;
        cond_sel  <= cond_sel_rst;
        stalled   <= 1'b0;
      end else begin
        pc        <= n_pc;
        delay_cnt <= n_delay;
        x         <= n_x;
        y         <= n_y;
        isr       <= n_isr;
        osr       <= n_osr;
        isr_cnt   <= n_isr_cnt;
        osr_cnt   <= n_osr_cnt;
        crc       <= (HAS_CRC != 0) ? n_crc : 32'd0;
        run       <= n_run;
        nrzi_last <= n_last;
        timeout   <= n_timeout;
        timer     <= n_timer;
        timer_act <= n_timer_act;
        cond_sel  <= n_cond_sel;
        stalled   <= n_stalled;
        pin_out   <= po2;
        pin_dir   <= pd1;
        if (acc_zero) acc <= 24'd0;
        else if (enable) acc <= tick ? acc_wrap[23:0] : acc_inc;
      end

      // host writes to X / Y win over the engine
      if (cfg_we && cfg_addr == 4'd10) x <= cfg_wdata;
      if (cfg_we && cfg_addr == 4'd11) y <= cfg_wdata;
    end
  end

endmodule
