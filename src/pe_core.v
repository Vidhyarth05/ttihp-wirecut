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
    parameter [15:0] LANE_ID           = 16'd0,
    parameter        HAS_CRC           = 1'b0,
    parameter        ENABLE_TRACE_DATA = 1'b1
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

  // Pipeline & 1-entry skid register (sufficient: fetch_en stops whenever skid holds a word)
  reg [7:0]  pc_q;
  reg        fe_valid_q;
  reg [7:0]  fe_pc_q;

  reg        skid_valid_q;
  reg [15:0] skid_ir_q;
  reg [7:0]  skid_pc_q;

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

  // Registered Heavy-PHY CRC & external CSR interface (active when HAS_CRC==1).
  // Cuts imem_rdata_i -> heavy_phy combinational paths into crc_raw_lfsr and tx_crc_poison_q.
  reg        ext_wait_q;
  reg        crc_req_q;
  reg [3:0]  crc_fn_q;
  reg        crc_wbit_q;
  reg        ext_csr_req_q;
  reg        ext_csr_wr_q;
  reg [7:0]  ext_csr_addr_q;
  reg [15:0] ext_csr_wdata_q;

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

  // Helper: bit-reverse 16 bits (pure wire permutation, zero logic gates)
  function [15:0] bitrev16;
    input [15:0] v;
    begin
      bitrev16 = {v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7],
                  v[8], v[9], v[10], v[11], v[12], v[13], v[14], v[15]};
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
  wire timer_is_zero = (timer_q == 16'd0);
  wire [7:0] ev_now = ev_stat_q
                    | {1'b0, timer_is_zero, 4'b0000, tx_rdy_i, rx_rdy_i};

  // Select execute candidate (skid register has priority over arriving SRAM word)
  wire        ex_from_skid = skid_valid_q;
  wire        ex_avail     = ex_from_skid ? 1'b1 : fe_valid_q;
  wire [15:0] ex_ir        = ex_from_skid ? skid_ir_q : imem_rdata_i;
  wire [7:0]  ex_pc        = ex_from_skid ? skid_pc_q : fe_pc_q;

  wire [3:0]  ex_op    = ex_ir[15:12];
  wire [1:0]  ex_rd    = ex_ir[11:10];
  wire [1:0]  ex_rs    = ex_ir[9:8];
  wire [3:0]  ex_fn4   = ex_ir[7:4];
  wire [3:0]  ex_imm4  = ex_ir[3:0];
  wire [7:0]  ex_imm8  = ex_ir[7:0];
  // Share ex_rd_v read port with OP_SYS TIMER_LD (which encodes reg in imm4[1:0])
  wire [1:0]  ex_rd_mux_idx = (ex_op == OP_SYS) ? ex_imm4[1:0] : ex_rd;
  wire [15:0] ex_rd_v  = get_reg(ex_rd_mux_idx, r0_q, r1_q, r2_q, r3_q);
  wire [15:0] ex_rs_v  = get_reg(ex_rs, r0_q, r1_q, r2_q, r3_q);

  // Stall detection
  wire delay_active = (delay_cnt_q != 16'd0);

  reg ex_self_stall;
  always @(*) begin
    ex_self_stall = 1'b0;
    if (!halted_q && !delay_active && ex_avail) begin
      case (ex_op)
        OP_CSR: begin
          if (HAS_CRC && !csr_is_base) begin
            if (ex_ir[9]) begin
              if (ext_csr_req_q) begin
                ex_self_stall = 1'b1;
              end
            end else if (!ext_wait_q) begin
              ex_self_stall = 1'b1;
            end
          end
        end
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
          if (((ev_now & ex_ir[11:4]) == 8'd0) && !(ex_ir[3] && timer_is_zero)) begin
            ex_self_stall = 1'b1;
          end
        end
        OP_CRC: begin
          if (HAS_CRC && !ext_wait_q) begin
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

  wire crc_launch        = HAS_CRC && !halted_q && !delay_active && ex_avail
                        && (ex_op == OP_CRC) && !ext_wait_q;
  wire ext_csr_rd_launch = HAS_CRC && !halted_q && !delay_active && ex_avail
                        && (ex_op == OP_CSR) && !csr_is_base && !ex_ir[9] && !ext_wait_q;

  wire ex_retire = !halted_q && !delay_active && ex_avail && !ex_self_stall;

  // Base CSR read mux (compact 4-bit decode when ex_imm8[7:4] == 0)
  wire csr_is_base = (ex_imm8[7:4] == 4'h0) && (ex_imm8[3:0] <= 4'h8);
  reg [15:0] csr_rdata;
  always @(*) begin
    if (csr_is_base) begin
      case (ex_imm8[3:0])
        4'h0:    csr_rdata = {12'd0, match_q, err_q, c_q, z_q};
        4'h1:    csr_rdata = clk_div_q;
        4'h2:    csr_rdata = phy_cfg_q;
        4'h3:    csr_rdata = {8'd0, pin_in_i};
        4'h4:    csr_rdata = {8'd0, pin_out_q};
        4'h5:    csr_rdata = {8'd0, pin_oe_q};
        4'h6:    csr_rdata = {8'd0, ev_now};
        4'h7:    csr_rdata = {tx_busy_i, rx_busy_i, 2'b00, rx_cnt_i, 4'b0000, tx_cnt_i};
        default: csr_rdata = LANE_ID;
      endcase
    end else begin
      csr_rdata = ext_csr_rdata_i;
    end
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
      4'hE:    jmp_cond_met = timer_is_zero;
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

  // Explicit 4x4 Carry-Select Adder + parallel nibble zero-detect
  // (replaces 16-bit ripple-carry + serial wb_data==0 on ADD/SUB/CMP/ADDI/SUBI/CMPI)
  wire        alu_use_imm  = ex_fn4[3];  // 8:ADDI, 9:SUBI, F:CMPI
  wire        alu_is_sub   = (ex_fn4 == 4'h2) || (ex_fn4 == 4'h7) || (ex_fn4 == 4'h9) || (ex_fn4 == 4'hF);
  wire [15:0] alu_op_b     = alu_use_imm ? {12'd0, ex_imm4} : ex_rs_v;
  wire [15:0] alu_op_b_eff = alu_is_sub ? (~alu_op_b) : alu_op_b;

  wire [4:0] csa_n0 = {1'b0, ex_rd_v[3:0]} + {1'b0, alu_op_b_eff[3:0]} + {4'd0, alu_is_sub};
  wire       csa_z0 = (csa_n0[3:0] == 4'd0);

  (* keep = "true" *) wire [4:0] csa_n1_0 = {1'b0, ex_rd_v[7:4]}   + {1'b0, alu_op_b_eff[7:4]};
  (* keep = "true" *) wire [4:0] csa_n1_1 = {1'b0, ex_rd_v[7:4]}   + {1'b0, alu_op_b_eff[7:4]}   + 5'd1;
  wire       csa_z1_0 = (csa_n1_0[3:0] == 4'd0);
  wire       csa_z1_1 = (csa_n1_1[3:0] == 4'd0);

  (* keep = "true" *) wire [4:0] csa_n2_0 = {1'b0, ex_rd_v[11:8]}  + {1'b0, alu_op_b_eff[11:8]};
  (* keep = "true" *) wire [4:0] csa_n2_1 = {1'b0, ex_rd_v[11:8]}  + {1'b0, alu_op_b_eff[11:8]}  + 5'd1;
  wire       csa_z2_0 = (csa_n2_0[3:0] == 4'd0);
  wire       csa_z2_1 = (csa_n2_1[3:0] == 4'd0);

  (* keep = "true" *) wire [4:0] csa_n3_0 = {1'b0, ex_rd_v[15:12]} + {1'b0, alu_op_b_eff[15:12]};
  (* keep = "true" *) wire [4:0] csa_n3_1 = {1'b0, ex_rd_v[15:12]} + {1'b0, alu_op_b_eff[15:12]} + 5'd1;
  wire       csa_z3_0 = (csa_n3_0[3:0] == 4'd0);
  wire       csa_z3_1 = (csa_n3_1[3:0] == 4'd0);

  wire       csa_c1   = csa_n0[4];
  wire       csa_c2   = csa_c1 ? csa_n1_1[4] : csa_n1_0[4];
  wire       csa_c3   = csa_c2 ? csa_n2_1[4] : csa_n2_0[4];
  wire       csa_cout = csa_c3 ? csa_n3_1[4] : csa_n3_0[4];

  wire [15:0] alu_sum_lo = {
    csa_c3 ? csa_n3_1[3:0] : csa_n3_0[3:0],
    csa_c2 ? csa_n2_1[3:0] : csa_n2_0[3:0],
    csa_c1 ? csa_n1_1[3:0] : csa_n1_0[3:0],
    csa_n0[3:0]
  };
  wire       csa_z1     = csa_c1 ? csa_z1_1 : csa_z1_0;
  wire       csa_z2     = csa_c2 ? csa_z2_1 : csa_z2_0;
  wire       csa_z3     = csa_c3 ? csa_z3_1 : csa_z3_0;
  (* keep = "true" *) wire alu_zero = csa_z0 & csa_z1 & csa_z2 & csa_z3;
  wire       alu_borrow = !csa_cout;  // 1 iff ex_rd_v < alu_op_b when subtracting

  // Shared 16-bit right barrel shifter (SHL reuses via pure wire bit-reversal)
  wire        alu_is_shl   = (ex_fn4 == 4'hA);
  wire [15:0] alu_shift_in = alu_is_shl ? bitrev16(ex_rd_v) : ex_rd_v;
  wire [15:0] alu_shift_r  = alu_shift_in >> ex_imm4;
  wire [15:0] alu_shift_o  = alu_is_shl ? bitrev16(alu_shift_r) : alu_shift_r;

  // Shared 16:1 carry / bit-test mux (replaces 3 separate 16:1 bit muxes)
  wire [3:0]  alu_cidx     = alu_is_shl         ? (4'd0 - ex_imm4)
                           : (ex_fn4 == 4'hB)   ? (ex_imm4 - 4'd1)
                           :                      ex_imm4;
  wire        alu_bit_sel  = ex_rd_v[alu_cidx];

  // Shared 8-bit incrementer for ex_pc + 1
  wire [7:0]  ex_pc_p1     = ex_pc + 8'd1;

  // Next skid state for fetch_en calculation
  wire skid_pop  = ex_retire && ex_from_skid;
  wire skid_push = fe_valid_q && !(ex_retire && !ex_from_skid);
  wire next_skid_valid = skid_push || (skid_valid_q && !skid_pop);
  wire fetch_en = !halted_q && !delay_active && !ex_self_stall && !next_skid_valid;
  wire [1:0] sp_m1 = sp_q[1:0] - 2'd1;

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
              case (sp_m1)
                2'd0:    branch_target = stack0_q;
                2'd1:    branch_target = stack1_q;
                2'd2:    branch_target = stack2_q;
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

  // External CSR / XFER / CRC pulses
  // When HAS_CRC==1 (Heavy lanes), ext_csr_* and crc_* are fully registered to break
  // imem_pe0/1/A_DOUT -> heavy_phy combinational paths.
  wire ex_is_ext_csr = ex_retire && (ex_op == OP_CSR) && !csr_is_base;
  assign ext_csr_req_o   = HAS_CRC ? ext_csr_req_q   : ex_is_ext_csr;
  assign ext_csr_wr_o    = HAS_CRC ? ext_csr_wr_q    : ex_ir[9];
  assign ext_csr_addr_o  = HAS_CRC ? ext_csr_addr_q  : ex_imm8;
  assign ext_csr_wdata_o = HAS_CRC ? ext_csr_wdata_q : ex_rd_v;

  assign xfer_req_o   = ex_retire && (ex_op == OP_XFER);
  assign xfer_op_o    = ex_ir[9:8];
  assign xfer_peer_o  = ex_ir[7:6];
  assign xfer_wdata_o = ex_rd_v;
  assign xfer_imm_o   = ex_imm4;

  assign crc_req_o   = HAS_CRC ? crc_req_q           : 1'b0;
  assign crc_fn_o    = HAS_CRC ? crc_fn_q            : ex_ir[9:6];
  assign crc_nbits_o = HAS_CRC ? 4'd0                : ex_imm4;
  assign crc_wdata_o = HAS_CRC ? {15'd0, crc_wbit_q} : ex_rd_v;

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
  reg [7:0]  pin_bit;

  // Single shared 16-bit zero comparator for all writeback / CMP / CMPI Z-flag updates
  wire wb_is_zero = (wb_data == 16'd0);

  always @(*) begin
    tmr_next = timer_q;
    ev_next  = ev_stat_q | ext_ev_i;
    if (!timer_is_zero) begin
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
    pin_bit    = 8'h01 << ex_ir[6:4];

    if (ex_retire) begin
      case (ex_op)
        OP_LDI: begin
          ldi_val = {ex_ir[9] ? ex_imm8 : (ex_ir[8] ? ex_rd_v[15:8] : 8'd0),
                     ex_ir[9] ? (ex_ir[8] ? 8'd0 : ex_rd_v[7:0]) : ex_imm8};
          wb_en   = 1'b1;
          wb_idx  = ex_rd;
          wb_data = ldi_val;
          upd_z   = 1'b1;
          next_z  = wb_is_zero;
        end

        OP_ALU: begin
          case (ex_fn4)
            4'h0: begin  // MOV
              wb_en   = 1'b1;
              wb_data = ex_rs_v;
              upd_z   = 1'b1;
              next_z  = wb_is_zero;
            end
            4'h1, 4'h8: begin  // ADD, ADDI
              wb_en   = 1'b1;
              wb_data = alu_sum_lo;
              upd_c   = 1'b1;
              next_c  = csa_cout;
              upd_z   = 1'b1;
              next_z  = alu_zero;
            end
            4'h2, 4'h9: begin  // SUB, SUBI
              wb_en   = 1'b1;
              wb_data = alu_sum_lo;
              upd_c   = 1'b1;
              next_c  = alu_borrow;
              upd_z   = 1'b1;
              next_z  = alu_zero;
            end
            4'h3: begin  // AND
              wb_en   = 1'b1;
              wb_data = ex_rd_v & ex_rs_v;
              upd_z   = 1'b1;
              next_z  = wb_is_zero;
            end
            4'h4: begin  // OR
              wb_en   = 1'b1;
              wb_data = ex_rd_v | ex_rs_v;
              upd_z   = 1'b1;
              next_z  = wb_is_zero;
            end
            4'h5: begin  // XOR
              wb_en   = 1'b1;
              wb_data = ex_rd_v ^ ex_rs_v;
              upd_z   = 1'b1;
              next_z  = wb_is_zero;
            end
            4'h6: begin  // NOT
              wb_en   = 1'b1;
              wb_data = ~ex_rs_v;
              upd_z   = 1'b1;
              next_z  = wb_is_zero;
            end
            4'h7, 4'hF: begin  // CMP, CMPI (parallel CSA zero flag, no wb_data dependency)
              upd_c   = 1'b1;
              next_c  = alu_borrow;
              upd_z   = 1'b1;
              next_z  = alu_zero;
            end
            4'hA, 4'hB: begin  // SHL, SHR
              wb_en   = 1'b1;
              wb_data = alu_shift_o;
              upd_c   = 1'b1;
              next_c  = (ex_imm4 != 4'd0) ? alu_bit_sel : 1'b0;
              upd_z   = 1'b1;
              next_z  = wb_is_zero;
            end
            4'hC: begin  // BITREV8
              wb_en   = 1'b1;
              wb_data = bitrev8(ex_rs_v[7:0]);
              upd_z   = 1'b1;
              next_z  = wb_is_zero;
            end
            4'hD: begin  // SWAPB
              wb_en   = 1'b1;
              wb_data = {ex_rs_v[7:0], ex_rs_v[15:8]};
              upd_z   = 1'b1;
              next_z  = wb_is_zero;
            end
            4'hE: begin  // BITTST
              upd_c  = 1'b1;
              next_c = alu_bit_sel;
              upd_z  = 1'b1;
              next_z = ~alu_bit_sel;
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
            next_z  = wb_is_zero;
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
            next_z  = wb_is_zero;
          end else if (ex_ir[9:8] == 2'd1 || ex_ir[9:8] == 2'd2) begin
            if (rx_rdy_i) begin
              wb_en   = 1'b1;
              wb_idx  = ex_rd;
              wb_data = rx_head_i;
              upd_z   = 1'b1;
              next_z  = wb_is_zero;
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
              next_z  = wb_is_zero;
            end else begin
              upd_err  = 1'b1;
              next_err = 1'b1;
            end
          end else if (ex_ir[9:8] == 2'd3) begin
            wb_en   = 1'b1;
            wb_idx  = ex_rd;
            wb_data = ts_val_i;
            upd_z   = 1'b1;
            next_z  = wb_is_zero;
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
              next_z = wb_is_zero;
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
            4'd3: tmr_next = ex_rd_v;  // TIMER_LD reuses shared ex_rd_v mux
            4'd4: begin
              wb_en   = 1'b1;
              wb_idx  = ex_imm4[1:0];
              wb_data = timer_q;
              upd_z   = 1'b1;
              next_z  = wb_is_zero;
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

      skid_valid_q  <= 1'b0;
      skid_ir_q     <= 16'd0;
      skid_pc_q     <= 8'd0;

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

      ext_wait_q      <= 1'b0;
      crc_req_q       <= 1'b0;
      crc_fn_q        <= 4'd0;
      crc_wbit_q      <= 1'b0;
      ext_csr_req_q   <= 1'b0;
      ext_csr_wr_q    <= 1'b0;
      ext_csr_addr_q  <= 8'd0;
      ext_csr_wdata_q <= 16'd0;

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
      if (HAS_CRC) begin
        crc_req_q     <= 1'b0;
        ext_csr_req_q <= 1'b0;
        ext_csr_wr_q  <= 1'b0;
      end

      if (!halted_q) begin
        if (HAS_CRC) begin
          if (crc_launch) begin
            crc_req_q  <= 1'b1;
            crc_fn_q   <= ex_ir[9:6];
            crc_wbit_q <= ex_rd_v[0];
            ext_wait_q <= 1'b1;
          end else if (ext_csr_rd_launch) begin
            ext_csr_addr_q <= ex_imm8;
            ext_wait_q     <= 1'b1;
          end else if (ex_retire && ext_wait_q) begin
            ext_wait_q <= 1'b0;
          end
        end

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
                  default: begin
                    if (HAS_CRC && !csr_is_base) begin
                      ext_csr_req_q   <= 1'b1;
                      ext_csr_wr_q    <= 1'b1;
                      ext_csr_addr_q  <= ex_imm8;
                      ext_csr_wdata_q <= ex_rd_v;
                    end
                  end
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
              lstart_q <= ex_pc_p1;
              lend_q   <= ex_pc_p1 + {3'd0, ex_ir[4:0]};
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
              if (ENABLE_TRACE_DATA) begin
                trace_fn_q   <= ex_ir[9:6];
                trace_tag_q  <= ex_ir[5:4];
                trace_data_q <= ex_rd_v;
              end
            end

            OP_CALL_RET: begin
              if (ex_ir[11]) begin
                if (sp_q != 3'd0) begin
                  sp_q <= sp_q - 3'd1;
                end
              end else begin
                if (sp_q < 3'd4) begin
                  case (sp_q)
                    3'd0:    stack0_q <= ex_pc_p1;
                    3'd1:    stack1_q <= ex_pc_p1;
                    3'd2:    stack2_q <= ex_pc_p1;
                    default: stack3_q <= ex_pc_p1;
                  endcase
                  sp_q <= sp_q + 3'd1;
                end
              end
            end

            default: begin end
          endcase
        end

        // Update pipeline / 1-entry skid register / fetch PC
        if (do_halt) begin
          halted_q     <= 1'b1;
          pc_q         <= ex_pc;
          fe_valid_q   <= 1'b0;
          skid_valid_q <= 1'b0;
        end else if (take_branch) begin
          pc_q         <= branch_target;
          fe_valid_q   <= 1'b0;
          skid_valid_q <= 1'b0;
        end else if (do_loop_zero) begin
          pc_q         <= ex_pc_p1;
          fe_valid_q   <= 1'b0;
          skid_valid_q <= 1'b0;
        end else begin
          if (skid_push) begin
            skid_ir_q    <= imem_rdata_i;
            skid_pc_q    <= fe_pc_q;
            skid_valid_q <= 1'b1;
          end else if (skid_pop) begin
            skid_valid_q <= 1'b0;
          end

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
  assign trace_fn_o    = ENABLE_TRACE_DATA ? trace_fn_q   : 4'd0;
  assign trace_tag_o   = ENABLE_TRACE_DATA ? trace_tag_q  : 2'd0;
  assign trace_data_o  = ENABLE_TRACE_DATA ? trace_data_q : 16'd0;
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
