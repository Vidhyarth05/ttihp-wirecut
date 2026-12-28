/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// WireCut v1.0 Base Protocol Engine Core (`pe_core`)
//
// 2-stage Fetch/Execute pipeline over a 1-cycle synchronous 256x16 IMEM:
//   - `imem_addr_o` is driven directly from registered `pc_q` (zero combo path
//     from `imem_rdata_i` back into `imem_addr_o`).
//   - 2-entry skid queue preserves arriving SRAM words cleanly across any stall
//     (DELAY, WAIT_EV, blocking TX/RX, BARRIER) without PC rollback.
//   - 0-cycle HW loop wrap when lcnt_q > 0 && pc_q == lend_q (handles len5=0).
//   - 1-cycle flush on taken branches (JMP, DISPATCH, CALL, RET).
//   - 4-entry HW call stack (SP strictly in 0..4).
//   - 16-bit countdown TIMER.
//   - Base CSRs 0x00..0x08 + external CSR / XFER / CRC / TRACE ports.

module pe_core #(
    parameter [15:0] LANE_ID = 16'd0,
    parameter        HAS_CRC = 1'b0
) (
    input  wire        clk,
    input  wire        rst_n,

    // Synchronous 256x16 IMEM interface (read-only from core)
    output wire [7:0]  imem_addr_o,
    output wire        imem_wen_o,
    input  wire [15:0] imem_rdata_i,

    // PHY / GPIO interface (connects to lean_phy or heavy_phy)
    output wire [15:0] clk_div_o,
    output wire [15:0] phy_cfg_o,
    input  wire [7:0]  pin_in_i,
    output wire [7:0]  pin_out_o,
    output wire [7:0]  pin_oe_o,
    input  wire [7:0]  ext_ev_i,
    input  wire        tx_rdy_i,
    input  wire        tx_busy_i,
    input  wire [3:0]  tx_cnt_i,
    input  wire        rx_rdy_i,
    input  wire        rx_busy_i,
    input  wire [3:0]  rx_cnt_i,
    input  wire [15:0] rx_head_i,

    output wire        tx_push_o,
    output wire [15:0] tx_data_o,
    output wire [3:0]  tx_nbits_o,
    output wire [3:0]  tx_flg_o,
    output wire [1:0]  tx_mode_o,

    output wire        rx_pop_o,
    output wire        rx_ctrl_o,
    output wire [3:0]  rx_nbits_o,
    output wire [3:0]  rx_flg_o,

    // External CSR bus (for Heavy PHY 0x40..0x4B & Global 0x80..0x85)
    output wire        ext_csr_req_o,
    output wire        ext_csr_wr_o,
    output wire [7:0]  ext_csr_addr_o,
    output wire [15:0] ext_csr_wdata_o,
    input  wire [15:0] ext_csr_rdata_i,

    // Inter-lane XFER / barrier / timestamp interface
    output wire        xfer_req_o,
    output wire [1:0]  xfer_op_o,
    output wire [1:0]  xfer_peer_o,
    output wire [15:0] xfer_wdata_o,
    output wire [3:0]  xfer_imm_o,
    input  wire        xfer_rdy_i,
    input  wire [15:0] xfer_rdata_i,
    input  wire [15:0] ts_val_i,
    input  wire        barrier_release_i,

    // Heavy PHY CRC coprocessor hook
    output wire        crc_req_o,
    output wire [3:0]  crc_fn_o,
    output wire [3:0]  crc_nbits_o,
    output wire [15:0] crc_wdata_o,
    input  wire [15:0] crc_rdata_i,
    input  wire        crc_err_i,

    // Heavy PHY TX OOB / CTRL strobes
    output wire        tx_oob_o,
    output wire        tx_ctrl_o,

    // Trace hook
    output wire        trace_valid_o,
    output wire [3:0]  trace_fn_o,
    output wire [1:0]  trace_tag_o,
    output wire [15:0] trace_data_o,

    // Inline glitch trigger outputs (OP_PIN GLITCH_ARM / GLITCH_FIRE)
    output wire        glitch_fire_o,
    output wire [1:0]  glitch_mode_o,

    // Status / debug observation ports
    output wire [7:0]  dbg_pc_o,
    output wire [15:0] dbg_r0_o,
    output wire [15:0] dbg_r1_o,
    output wire [15:0] dbg_r2_o,
    output wire [15:0] dbg_r3_o,
    output wire [3:0]  dbg_flags_o,
    output wire [2:0]  dbg_sp_o,
    output wire        dbg_halted_o
);

  // Opcodes [15:12]
  localparam [3:0] OP_LDI      = 4'h0;
  localparam [3:0] OP_ALU      = 4'h1;
  localparam [3:0] OP_CSR      = 4'h2;
  localparam [3:0] OP_PIN      = 4'h3;
  localparam [3:0] OP_TX       = 4'h4;
  localparam [3:0] OP_RX       = 4'h5;
  localparam [3:0] OP_WAIT_EV  = 4'h6;
  localparam [3:0] OP_DISPATCH = 4'h7;
  localparam [3:0] OP_XFER     = 4'h8;
  localparam [3:0] OP_JMP      = 4'h9;
  localparam [3:0] OP_LOOP     = 4'hA;
  localparam [3:0] OP_DELAY    = 4'hB;
  localparam [3:0] OP_CRC      = 4'hC;
  localparam [3:0] OP_TRACE    = 4'hD;
  localparam [3:0] OP_CALL_RET = 4'hE;
  localparam [3:0] OP_SYS      = 4'hF;

  // Architectural registers
  reg [15:0] r0_q, r1_q, r2_q, r3_q;
  reg        z_q, c_q, err_q, match_q;
  reg [15:0] timer_q;
  reg [7:0]  stack0_q, stack1_q, stack2_q, stack3_q;
  reg [2:0]  sp_q;
  reg [7:0]  lstart_q, lend_q, lcnt_q;
  reg [15:0] delay_cnt_q;
  reg        halted_q;

  // Base CSRs & GPIO registers
  reg [15:0] clk_div_q;
  reg [15:0] phy_cfg_q;
  reg [7:0]  pin_out_q;
  reg [7:0]  pin_oe_q;
  reg [7:0]  ev_stat_q;

  // Pipeline & 2-entry skid queue
  reg [7:0]  pc_q;
  reg        fe_valid_q;
  reg [7:0]  fe_pc_q;

  reg [1:0]  skid_cnt_q;
  reg [15:0] skid_ir0_q, skid_ir1_q;
  reg [7:0]  skid_pc0_q, skid_pc1_q;

  // Registered single-cycle pulse outputs
  reg        tx_push_q;
  reg        tx_oob_q;
  reg        tx_ctrl_q;
  reg [15:0] tx_data_q;
  reg [3:0]  tx_nbits_q;
  reg [3:0]  tx_flg_q;
  reg [1:0]  tx_mode_q;

  reg        rx_ctrl_q;
  reg [3:0]  rx_nbits_q;
  reg [3:0]  rx_flg_q;

  reg        trace_valid_q;
  reg [3:0]  trace_fn_q;
  reg [1:0]  trace_tag_q;
  reg [15:0] trace_data_q;
  reg        glitch_armed_q;
  reg        glitch_fire_q;
  reg [1:0]  glitch_mode_q;

  // Helper: read register by 2-bit index
  function [15:0] get_reg;
    input [1:0]  idx;
    input [15:0] r0, r1, r2, r3;
    begin
      case (idx)
        2'd0: get_reg = r0;
        2'd1: get_reg = r1;
        2'd2: get_reg = r2;
        2'd3: get_reg = r3;
      endcase
    end
  endfunction

  // Helper: bit-reverse low 8 bits
  function [15:0] bitrev8;
    input [7:0] v;
    begin
      bitrev8 = {8'd0, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]};
    end
  endfunction

  // Effective event status vector (live RX_RDY / TX_RDY / TIMER_Z OR latched events)
  wire [7:0] ev_now = ev_stat_q
                    | {1'b0, (timer_q == 16'd0), 4'b0000, tx_rdy_i, rx_rdy_i};

  // Select execute candidate (skid head has priority over arriving SRAM word)
  wire        ex_from_skid = (skid_cnt_q != 2'd0);
  wire        ex_avail     = ex_from_skid ? 1'b1 : fe_valid_q;
  wire [15:0] ex_ir        = ex_from_skid ? skid_ir0_q : imem_rdata_i;
  wire [7:0]  ex_pc        = ex_from_skid ? skid_pc0_q : fe_pc_q;

  wire [3:0]  ex_op    = ex_ir[15:12];
  wire [1:0]  ex_rd    = ex_ir[11:10];
  wire [1:0]  ex_rs    = ex_ir[9:8];
  wire [3:0]  ex_fn4   = ex_ir[7:4];
  wire [3:0]  ex_imm4  = ex_ir[3:0];
  wire [7:0]  ex_imm8  = ex_ir[7:0];
  wire [15:0] ex_rd_v  = get_reg(ex_rd, r0_q, r1_q, r2_q, r3_q);
  wire [15:0] ex_rs_v  = get_reg(ex_rs, r0_q, r1_q, r2_q, r3_q);

  // Stall detection
  wire delay_active = (delay_cnt_q != 16'd0);

  reg ex_self_stall;
  always @(*) begin
    ex_self_stall = 1'b0;
    if (!halted_q && !delay_active && ex_avail) begin
      case (ex_op)
        OP_TX: begin
          if (ex_ir[9:8] == 2'd0) begin
            if (!tx_rdy_i) begin
              ex_self_stall = 1'b1;
            end else if (ex_ir[2] && (tx_busy_i || (tx_cnt_i != 4'd0))) begin
              ex_self_stall = 1'b1;
            end
          end
        end
        OP_RX: begin
          if (ex_ir[9:8] == 2'd0 && !rx_rdy_i) begin
            ex_self_stall = 1'b1;
          end
        end
        OP_WAIT_EV: begin
          if (((ev_now & ex_ir[11:4]) == 8'd0) && !(ex_ir[3] && (timer_q == 16'd0))) begin
            ex_self_stall = 1'b1;
          end
        end
        OP_SYS: begin
          if (ex_ir[11:8] == 4'd2 && !barrier_release_i) begin
            ex_self_stall = 1'b1;
          end
        end
        default: begin
          ex_self_stall = 1'b0;
        end
      endcase
    end
  end

  wire ex_retire = !halted_q && !delay_active && ex_avail && !ex_self_stall;

  // Base CSR read mux
  reg [15:0] csr_rdata;
  always @(*) begin
    case (ex_imm8)
      8'h00:   csr_rdata = {12'd0, match_q, err_q, c_q, z_q};
      8'h01:   csr_rdata = clk_div_q;
      8'h02:   csr_rdata = phy_cfg_q;
      8'h03:   csr_rdata = {8'd0, pin_in_i};
      8'h04:   csr_rdata = {8'd0, pin_out_q};
      8'h05:   csr_rdata = {8'd0, pin_oe_q};
      8'h06:   csr_rdata = {8'd0, ev_now};
      8'h07:   csr_rdata = {tx_busy_i, rx_busy_i, 2'b00, rx_cnt_i, 4'b0000, tx_cnt_i};
      8'h08:   csr_rdata = LANE_ID;
      default: csr_rdata = ext_csr_rdata_i;
    endcase
  end

  // Branch condition evaluation (OP_JMP)
  reg jmp_cond_met;
  always @(*) begin
    case (ex_ir[11:8])
      4'h0:    jmp_cond_met = 1'b1;
      4'h1:    jmp_cond_met = z_q;
      4'h2:    jmp_cond_met = !z_q;
      4'h3:    jmp_cond_met = c_q;
      4'h4:    jmp_cond_met = !c_q;
      4'h5:    jmp_cond_met = err_q;
      4'h6:    jmp_cond_met = !err_q;
      4'h7:    jmp_cond_met = match_q;
      4'h8:    jmp_cond_met = ev_now[0];
      4'h9:    jmp_cond_met = ev_now[1];
      4'hA:    jmp_cond_met = pin_in_i[0];
      4'hB:    jmp_cond_met = !pin_in_i[0];
      4'hC:    jmp_cond_met = ev_now[5];
      4'hD:    jmp_cond_met = xfer_rdy_i;
      4'hE:    jmp_cond_met = (timer_q == 16'd0);
      4'hF:    jmp_cond_met = ev_now[7];
    endcase
  end

  // Priority encoder for OP_DISPATCH
  wire [3:0] disp_ev = ev_now[3:0] & ex_ir[11:8];
  reg        disp_hit;
  reg [1:0]  disp_idx;
  always @(*) begin
    disp_hit = (disp_ev != 4'b0000);
    if (disp_ev[0])      disp_idx = 2'd0;
    else if (disp_ev[1]) disp_idx = 2'd1;
    else if (disp_ev[2]) disp_idx = 2'd2;
    else                 disp_idx = 2'd3;
  end

  // Combinational next-state computation for control signals
  reg        take_branch;
  reg [7:0]  branch_target;
  reg        do_halt;
  reg        do_loop_zero;

  // ALU temporaries
  wire [16:0] alu_add  = {1'b0, ex_rd_v} + {1'b0, ex_rs_v};
  wire [16:0] alu_addi = {1'b0, ex_rd_v} + {13'd0, ex_imm4};
  wire [15:0] alu_sub  = ex_rd_v - ex_rs_v;
  wire [15:0] alu_subi = ex_rd_v - {12'd0, ex_imm4};
  wire [15:0] alu_shl  = ex_rd_v << ex_imm4;
  wire [15:0] alu_shr  = ex_rd_v >> ex_imm4;
  wire [3:0]  shl_cidx = 4'd0 - ex_imm4;  // (16 - imm4) mod 16
  wire [3:0]  shr_cidx = ex_imm4 - 4'd1;

  // Next skid count for fetch_en calculation
  wire skid_pop  = ex_retire && ex_from_skid;
  wire skid_push = fe_valid_q && !(ex_retire && !ex_from_skid);
  wire [1:0] next_skid_cnt = skid_cnt_q + (skid_push ? 2'd1 : 2'd0) - (skid_pop ? 2'd1 : 2'd0);
  wire fetch_en = !halted_q && !delay_active && !ex_self_stall && (next_skid_cnt <= 2'd1);

  // Combinational control decode for branch/halt/loop_zero
  always @(*) begin
    take_branch   = 1'b0;
    branch_target = 8'd0;
    do_halt       = 1'b0;
    do_loop_zero  = 1'b0;

    if (ex_retire) begin
      case (ex_op)
        OP_DISPATCH: begin
          if (disp_hit) begin
            take_branch   = 1'b1;
            branch_target = ex_imm8 + {6'd0, disp_idx};
          end
        end
        OP_JMP: begin
          if (jmp_cond_met) begin
            take_branch   = 1'b1;
            branch_target = ex_imm8;
          end
        end
        OP_LOOP: begin
          if ((ex_ir[4:0] == 5'd0) && ((ex_ir[9] ? ex_rd_v[7:0] : {4'd0, ex_ir[8:5]}) != 8'd0)) begin
            do_loop_zero = 1'b1;
          end
        end
        OP_CALL_RET: begin
          if (ex_ir[11]) begin
            if (sp_q != 3'd0) begin
              take_branch = 1'b1;
              case (sp_q - 3'd1)
                3'd0:    branch_target = stack0_q;
                3'd1:    branch_target = stack1_q;
                3'd2:    branch_target = stack2_q;
                default: branch_target = stack3_q;
              endcase
            end
          end else begin
            take_branch   = 1'b1;
            branch_target = ex_imm8;
          end
        end
        OP_SYS: begin
          if (ex_ir[11:8] == 4'd1) begin
            do_halt = 1'b1;
          end
        end
        default: begin
          take_branch = 1'b0;
        end
      endcase
    end
  end

  // Combinational external CSR / XFER / CRC pulses
  wire ex_is_ext_csr = ex_retire && (ex_op == OP_CSR) && (ex_imm8 > 8'h08);
  assign ext_csr_req_o   = ex_is_ext_csr;
  assign ext_csr_wr_o    = ex_ir[9];
  assign ext_csr_addr_o  = ex_imm8;
  assign ext_csr_wdata_o = ex_rd_v;

  assign xfer_req_o   = ex_retire && (ex_op == OP_XFER);
  assign xfer_op_o    = ex_ir[9:8];
  assign xfer_peer_o  = ex_ir[7:6];
  assign xfer_wdata_o = ex_rd_v;
  assign xfer_imm_o   = ex_imm4;

  assign crc_req_o   = ex_retire && (ex_op == OP_CRC) && HAS_CRC;
  assign crc_fn_o    = ex_ir[9:6];
  assign crc_nbits_o = ex_imm4;
  assign crc_wdata_o = ex_rd_v;

  // Combinational next-state computation (keeps sequential block 100% non-blocking)
  reg        wb_en;
  reg [1:0]  wb_idx;
  reg [15:0] wb_data;
  reg        upd_z, next_z;
  reg        upd_c, next_c;
  reg        upd_err, next_err;
  reg        upd_match, next_match;
  reg [15:0] tmr_next;
  reg [7:0]  ev_next;
  reg [15:0] ldi_val;
  reg [15:0] alu_res;
  reg [7:0]  pin_bit;

  always @(*) begin
    tmr_next = timer_q;
    ev_next  = ev_stat_q | ext_ev_i;
    if (timer_q != 16'd0) begin
      tmr_next = timer_q - 16'd1;
      if (tmr_next == 16'd0) begin
        ev_next = ev_next | 8'h40;
      end
    end

    wb_en      = 1'b0;
    wb_idx     = ex_rd;
    wb_data    = 16'd0;
    upd_z      = 1'b0;
    next_z     = z_q;
    upd_c      = 1'b0;
    next_c     = c_q;
    upd_err    = 1'b0;
    next_err   = err_q;
    upd_match  = 1'b0;
    next_match = match_q;
    ldi_val    = 16'd0;
    alu_res    = 16'd0;
    pin_bit    = 8'h01 << ex_ir[6:4];

    if (ex_retire) begin
      case (ex_op)
        OP_LDI: begin
          case (ex_ir[9:8])
            2'b00: ldi_val = {8'd0, ex_imm8};
            2'b01: ldi_val = {ex_rd_v[15:8], ex_imm8};
            2'b10: ldi_val = {ex_imm8, ex_rd_v[7:0]};
            2'b11: ldi_val = {ex_imm8, 8'd0};
          endcase
          wb_en   = 1'b1;
          wb_idx  = ex_rd;
          wb_data = ldi_val;
          upd_z   = 1'b1;
          next_z  = (ldi_val == 16'd0);
        end

        OP_ALU: begin
          case (ex_fn4)
            4'h0: begin  // MOV
              alu_res = ex_rs_v;
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'h1: begin  // ADD
              alu_res = alu_add[15:0];
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_c   = 1'b1;
              next_c  = alu_add[16];
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'h2: begin  // SUB
              alu_res = alu_sub;
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_c   = 1'b1;
              next_c  = (ex_rd_v < ex_rs_v);
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'h3: begin  // AND
              alu_res = ex_rd_v & ex_rs_v;
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'h4: begin  // OR
              alu_res = ex_rd_v | ex_rs_v;
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'h5: begin  // XOR
              alu_res = ex_rd_v ^ ex_rs_v;
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'h6: begin  // NOT
              alu_res = ~ex_rs_v;
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'h7: begin  // CMP
              upd_c  = 1'b1;
              next_c = (ex_rd_v < ex_rs_v);
              upd_z  = 1'b1;
              next_z = (ex_rd_v == ex_rs_v);
            end
            4'h8: begin  // ADDI
              alu_res = alu_addi[15:0];
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_c   = 1'b1;
              next_c  = alu_addi[16];
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'h9: begin  // SUBI
              alu_res = alu_subi;
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_c   = 1'b1;
              next_c  = (ex_rd_v < {12'd0, ex_imm4});
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'hA: begin  // SHL
              alu_res = alu_shl;
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_c   = 1'b1;
              next_c  = (ex_imm4 != 4'd0) ? ex_rd_v[shl_cidx] : 1'b0;
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'hB: begin  // SHR
              alu_res = alu_shr;
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_c   = 1'b1;
              next_c  = (ex_imm4 != 4'd0) ? ex_rd_v[shr_cidx] : 1'b0;
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'hC: begin  // BITREV8
              alu_res = bitrev8(ex_rs_v[7:0]);
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'hD: begin  // SWAPB
              alu_res = {ex_rs_v[7:0], ex_rs_v[15:8]};
              wb_en   = 1'b1;
              wb_data = alu_res;
              upd_z   = 1'b1;
              next_z  = (alu_res == 16'd0);
            end
            4'hE: begin  // BITTST
              upd_c  = 1'b1;
              next_c = ex_rd_v[ex_imm4];
              upd_z  = 1'b1;
              next_z = ~ex_rd_v[ex_imm4];
            end
            4'hF: begin  // CMPI
              upd_c  = 1'b1;
              next_c = (ex_rd_v < {12'd0, ex_imm4});
              upd_z  = 1'b1;
              next_z = (ex_rd_v == {12'd0, ex_imm4});
            end
          endcase
        end

        OP_CSR: begin
          if (ex_ir[9]) begin
            case (ex_imm8)
              8'h00: begin
                upd_z = 1'b1; next_z = ex_rd_v[0];
                upd_c = 1'b1; next_c = ex_rd_v[1];
                upd_err = 1'b1; next_err = ex_rd_v[2];
                upd_match = 1'b1; next_match = ex_rd_v[3];
              end
              8'h06: ev_next = ev_next & ~ex_rd_v[7:0];
              default: begin end
            endcase
          end else begin
            wb_en   = 1'b1;
            wb_idx  = ex_rd;
            wb_data = csr_rdata;
            upd_z   = 1'b1;
            next_z  = (csr_rdata == 16'd0);
          end
        end

        OP_PIN: begin
          if (ex_ir[9:7] == 3'd0) begin
            wb_en   = 1'b1;
            wb_idx  = ex_rd;
            wb_data = {15'd0, pin_in_i[ex_ir[6:4]]};
            upd_z   = 1'b1;
            next_z  = ~pin_in_i[ex_ir[6:4]];
          end
        end

        OP_TX: begin
          if (ex_ir[9:8] == 2'd1 && !tx_rdy_i) begin
            upd_err  = 1'b1;
            next_err = 1'b1;
          end
        end

        OP_RX: begin
          if (ex_ir[9:8] == 2'd0) begin
            wb_en   = 1'b1;
            wb_idx  = ex_rd;
            wb_data = rx_head_i;
            upd_z   = 1'b1;
            next_z  = (rx_head_i == 16'd0);
          end else if (ex_ir[9:8] == 2'd1 || ex_ir[9:8] == 2'd2) begin
            if (rx_rdy_i) begin
              wb_en   = 1'b1;
              wb_idx  = ex_rd;
              wb_data = rx_head_i;
              upd_z   = 1'b1;
              next_z  = (rx_head_i == 16'd0);
            end else begin
              upd_err  = 1'b1;
              next_err = 1'b1;
            end
          end
        end

        OP_WAIT_EV: begin
          wb_en  = 1'b1;
          wb_idx = ex_ir[1:0];
          if ((ev_now & ex_ir[11:4]) != 8'd0) begin
            wb_data = {8'd0, (ev_now & ex_ir[11:4])};
            upd_z   = 1'b1;
            next_z  = 1'b0;
            if (ex_ir[2]) begin
              ev_next = ev_next & ~(ev_now & ex_ir[11:4]);
            end
          end else begin
            wb_data  = 16'd0;
            upd_z    = 1'b1;
            next_z   = 1'b1;
            upd_err  = 1'b1;
            next_err = 1'b1;
          end
        end

        OP_XFER: begin
          if (ex_ir[9:8] == 2'd1) begin
            if (xfer_rdy_i || !ex_ir[5]) begin
              wb_en   = 1'b1;
              wb_idx  = ex_rd;
              wb_data = xfer_rdata_i;
              upd_z   = 1'b1;
              next_z  = (xfer_rdata_i == 16'd0);
            end else begin
              upd_err  = 1'b1;
              next_err = 1'b1;
            end
          end else if (ex_ir[9:8] == 2'd3) begin
            wb_en   = 1'b1;
            wb_idx  = ex_rd;
            wb_data = ts_val_i;
            upd_z   = 1'b1;
            next_z  = (ts_val_i == 16'd0);
          end
        end

        OP_CRC: begin
          if (HAS_CRC) begin
            wb_en   = 1'b1;
            wb_idx  = ex_rd;
            wb_data = crc_rdata_i;
            if (ex_ir[9:6] == 4'd4) begin
              // CRC CHECK: Z=1, ERR=0 on residue match; Z=0, ERR=1 on mismatch
              upd_z    = 1'b1;
              next_z   = !crc_err_i;
              upd_err  = 1'b1;
              next_err = crc_err_i;
            end else begin
              upd_z  = 1'b1;
              next_z = (crc_rdata_i == 16'd0);
            end
          end else begin
            upd_err  = 1'b1;
            next_err = 1'b1;
          end
        end

        OP_CALL_RET: begin
          if (ex_ir[11] && sp_q == 3'd0) begin
            upd_err  = 1'b1;
            next_err = 1'b1;
          end else if (!ex_ir[11] && sp_q >= 3'd4) begin
            upd_err  = 1'b1;
            next_err = 1'b1;
          end
        end

        OP_SYS: begin
          case (ex_ir[11:8])
            4'd3: tmr_next = get_reg(ex_imm4[1:0], r0_q, r1_q, r2_q, r3_q);
            4'd4: begin
              wb_en   = 1'b1;
              wb_idx  = ex_imm4[1:0];
              wb_data = timer_q;
              upd_z   = 1'b1;
              next_z  = (timer_q == 16'd0);
            end
            4'd5: begin
              upd_z = 1'b1; next_z = 1'b0;
              upd_c = 1'b1; next_c = 1'b0;
              upd_err = 1'b1; next_err = 1'b0;
              upd_match = 1'b1; next_match = 1'b0;
            end
            default: begin end
          endcase
        end

        default: begin end
      endcase
    end
  end

  // Main sequential state update (synchronous active-low reset, 100% non-blocking)
  always @(posedge clk) begin
    if (!rst_n) begin
      r0_q          <= 16'd0;
      r1_q          <= 16'd0;
      r2_q          <= 16'd0;
      r3_q          <= 16'd0;
      z_q           <= 1'b0;
      c_q           <= 1'b0;
      err_q         <= 1'b0;
      match_q       <= 1'b0;
      timer_q       <= 16'd0;
      stack0_q      <= 8'd0;
      stack1_q      <= 8'd0;
      stack2_q      <= 8'd0;
      stack3_q      <= 8'd0;
      sp_q          <= 3'd0;
      lstart_q      <= 8'd0;
      lend_q        <= 8'd0;
      lcnt_q        <= 8'd0;
      delay_cnt_q   <= 16'd0;
      halted_q      <= 1'b0;

      clk_div_q     <= 16'd0;
      phy_cfg_q     <= 16'd0;
      pin_out_q     <= 8'd0;
      pin_oe_q      <= 8'd0;
      ev_stat_q     <= 8'd0;

      pc_q          <= 8'd0;
      fe_valid_q    <= 1'b0;
      fe_pc_q       <= 8'd0;

      skid_cnt_q    <= 2'd0;
      skid_ir0_q    <= 16'd0;
      skid_ir1_q    <= 16'd0;
      skid_pc0_q    <= 8'd0;
      skid_pc1_q    <= 8'd0;

      tx_push_q     <= 1'b0;
      tx_oob_q      <= 1'b0;
      tx_ctrl_q     <= 1'b0;
      tx_data_q     <= 16'd0;
      tx_nbits_q    <= 4'd0;
      tx_flg_q      <= 4'd0;
      tx_mode_q     <= 2'd0;

      rx_ctrl_q     <= 1'b0;
      rx_nbits_q    <= 4'd0;
      rx_flg_q      <= 4'd0;

      trace_valid_q <= 1'b0;
      trace_fn_q    <= 4'd0;
      trace_tag_q   <= 2'd0;
      trace_data_q  <= 16'd0;
      glitch_armed_q <= 1'b0;
      glitch_fire_q  <= 1'b0;
      glitch_mode_q  <= 2'd0;
    end else begin
      // Clear single-cycle pulse outputs
      tx_push_q     <= 1'b0;
      tx_oob_q      <= 1'b0;
      tx_ctrl_q     <= 1'b0;
      rx_ctrl_q     <= 1'b0;
      trace_valid_q <= 1'b0;
      glitch_fire_q <= 1'b0;

      if (!halted_q) begin
        if (delay_active) begin
          delay_cnt_q <= delay_cnt_q - 16'd1;
        end

        if (wb_en) begin
          case (wb_idx)
            2'd0: r0_q <= wb_data;
            2'd1: r1_q <= wb_data;
            2'd2: r2_q <= wb_data;
            2'd3: r3_q <= wb_data;
          endcase
        end

        if (upd_z)     z_q     <= next_z;
        if (upd_c)     c_q     <= next_c;
        if (upd_err)   err_q   <= next_err;
        if (upd_match) match_q <= next_match;

        timer_q   <= tmr_next;
        ev_stat_q <= ev_next;

        if (ex_retire) begin
          case (ex_op)
            OP_CSR: begin
              if (ex_ir[9]) begin
                case (ex_imm8)
                  8'h01: clk_div_q <= ex_rd_v;
                  8'h02: phy_cfg_q <= ex_rd_v;
                  8'h04: pin_out_q <= ex_rd_v[7:0];
                  8'h05: pin_oe_q  <= ex_rd_v[7:0];
                  default: begin end
                endcase
              end
            end

            OP_PIN: begin
              case (ex_ir[9:7])
                3'd1: pin_out_q <= pin_out_q | pin_bit;
                3'd2: pin_out_q <= pin_out_q & ~pin_bit;
                3'd3: pin_out_q <= pin_out_q ^ pin_bit;
                3'd4: pin_oe_q  <= ex_imm4[0] ? (pin_oe_q | pin_bit) : (pin_oe_q & ~pin_bit);
                3'd5: pin_out_q <= ex_imm4[0] ? (pin_out_q | pin_bit) : (pin_out_q & ~pin_bit);
                3'd6: begin
                  glitch_armed_q <= 1'b1;
                  glitch_mode_q  <= ex_imm4[1:0];
                end
                3'd7: begin
                  if (glitch_armed_q || (ex_imm4[1:0] != 2'd0)) begin
                    glitch_fire_q  <= 1'b1;
                    glitch_armed_q <= 1'b0;
                    if (ex_imm4[1:0] != 2'd0) begin
                      glitch_mode_q <= ex_imm4[1:0];
                    end
                  end
                end
                default: begin end
              endcase
            end

            OP_TX: begin
              if (ex_ir[9:8] == 2'd0 || (ex_ir[9:8] == 2'd1 && tx_rdy_i)) begin
                tx_push_q  <= 1'b1;
                tx_data_q  <= ex_rd_v;
                tx_nbits_q <= ex_fn4;
                tx_flg_q   <= ex_imm4;
                tx_mode_q  <= ex_ir[9:8];
              end else if (ex_ir[9:8] == 2'd2) begin
                tx_oob_q   <= 1'b1;
                tx_data_q  <= ex_rd_v;
                tx_nbits_q <= ex_fn4;
                tx_flg_q   <= ex_imm4;
                tx_mode_q  <= 2'd2;
              end else if (ex_ir[9:8] == 2'd3) begin
                tx_ctrl_q  <= 1'b1;
                tx_data_q  <= ex_rd_v;
                tx_nbits_q <= ex_fn4;
                tx_flg_q   <= ex_imm4;
                tx_mode_q  <= 2'd3;
              end
            end

            OP_RX: begin
              if (ex_ir[9:8] == 2'd3) begin
                rx_ctrl_q  <= 1'b1;
                rx_nbits_q <= ex_fn4;
                rx_flg_q   <= ex_imm4;
              end
            end

            OP_LOOP: begin
              lstart_q <= ex_pc + 8'd1;
              lend_q   <= ex_pc + {3'd0, ex_ir[4:0]} + 8'd1;
              lcnt_q   <= ex_ir[9] ? ex_rd_v[7:0] : {4'd0, ex_ir[8:5]};
            end

            OP_DELAY: begin
              if (ex_ir[11]) begin
                delay_cnt_q <= (ex_rs_v != 16'd0) ? (ex_rs_v - 16'd1) : 16'd0;
              end else begin
                delay_cnt_q <= {6'd0, ex_ir[9:0]};
              end
            end

            OP_TRACE: begin
              trace_valid_q <= 1'b1;
              trace_fn_q    <= ex_ir[9:6];
              trace_tag_q   <= ex_ir[5:4];
              trace_data_q  <= ex_rd_v;
            end

            OP_CALL_RET: begin
              if (ex_ir[11]) begin
                if (sp_q != 3'd0) begin
                  sp_q <= sp_q - 3'd1;
                end
              end else begin
                if (sp_q < 3'd4) begin
                  case (sp_q)
                    3'd0:    stack0_q <= ex_pc + 8'd1;
                    3'd1:    stack1_q <= ex_pc + 8'd1;
                    3'd2:    stack2_q <= ex_pc + 8'd1;
                    default: stack3_q <= ex_pc + 8'd1;
                  endcase
                  sp_q <= sp_q + 3'd1;
                end
              end
            end

            default: begin end
          endcase
        end

        // Update pipeline / skid queue / fetch PC
        if (do_halt) begin
          halted_q   <= 1'b1;
          pc_q       <= ex_pc;
          fe_valid_q <= 1'b0;
          skid_cnt_q <= 2'd0;
        end else if (take_branch) begin
          pc_q       <= branch_target;
          fe_valid_q <= 1'b0;
          skid_cnt_q <= 2'd0;
        end else if (do_loop_zero) begin
          pc_q       <= ex_pc + 8'd1;
          fe_valid_q <= 1'b0;
          skid_cnt_q <= 2'd0;
        end else begin
          case ({skid_pop, skid_push})
            2'b10: begin
              skid_ir0_q <= skid_ir1_q;
              skid_pc0_q <= skid_pc1_q;
              skid_cnt_q <= skid_cnt_q - 2'd1;
            end
            2'b01: begin
              if (skid_cnt_q == 2'd0) begin
                skid_ir0_q <= imem_rdata_i;
                skid_pc0_q <= fe_pc_q;
              end else begin
                skid_ir1_q <= imem_rdata_i;
                skid_pc1_q <= fe_pc_q;
              end
              skid_cnt_q <= skid_cnt_q + 2'd1;
            end
            2'b11: begin
              if (skid_cnt_q == 2'd1) begin
                skid_ir0_q <= imem_rdata_i;
                skid_pc0_q <= fe_pc_q;
              end else begin
                skid_ir0_q <= skid_ir1_q;
                skid_pc0_q <= skid_pc1_q;
                skid_ir1_q <= imem_rdata_i;
                skid_pc1_q <= fe_pc_q;
              end
            end
            default: begin end
          endcase

          if (fetch_en) begin
            fe_valid_q <= 1'b1;
            fe_pc_q    <= pc_q;
            if ((lcnt_q != 8'd0) && (pc_q == lend_q)) begin
              pc_q   <= lstart_q;
              lcnt_q <= lcnt_q - 8'd1;
            end else begin
              pc_q <= pc_q + 8'd1;
            end
          end else begin
            fe_valid_q <= 1'b0;
          end
        end
      end
    end
  end

  // Direct outputs (imem_addr_o straight from pc_q; imem_wen_o hard-tied 0)
  assign imem_addr_o = pc_q;
  assign imem_wen_o  = 1'b0;

  assign clk_div_o = clk_div_q;
  assign phy_cfg_o = phy_cfg_q;
  assign pin_out_o = pin_out_q;
  assign pin_oe_o  = pin_oe_q;

  assign tx_push_o  = tx_push_q;
  assign tx_oob_o   = tx_oob_q;
  assign tx_ctrl_o  = tx_ctrl_q;
  assign tx_data_o  = tx_data_q;
  assign tx_nbits_o = tx_nbits_q;
  assign tx_flg_o   = tx_flg_q;
  assign tx_mode_o  = tx_mode_q;

  assign rx_pop_o   = ex_retire && (ex_op == OP_RX) && ((ex_ir[9:8] == 2'd0) || ((ex_ir[9:8] == 2'd1) && rx_rdy_i));
  assign rx_ctrl_o  = rx_ctrl_q;
  assign rx_nbits_o = rx_nbits_q;
  assign rx_flg_o   = rx_flg_q;

  assign trace_valid_o = trace_valid_q;
  assign trace_fn_o    = trace_fn_q;
  assign trace_tag_o   = trace_tag_q;
  assign trace_data_o  = trace_data_q;
  assign glitch_fire_o = glitch_fire_q;
  assign glitch_mode_o = glitch_mode_q;

  assign dbg_pc_o     = pc_q;
  assign dbg_r0_o     = r0_q;
  assign dbg_r1_o     = r1_q;
  assign dbg_r2_o     = r2_q;
  assign dbg_r3_o     = r3_q;
  assign dbg_flags_o  = {match_q, err_q, c_q, z_q};
  assign dbg_sp_o     = sp_q;
  assign dbg_halted_o = halted_q;

endmodule
