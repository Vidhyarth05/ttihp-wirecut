/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// WireCut v1.0 Lean Protocol Engine Lane (`pe_lean_lane`)
// Cleanly reusable wrapper connecting `pe_core` + `lean_phy` + external 256x16 IMEM.

module pe_lean_lane #(
    parameter [15:0] LANE_ID           = 16'd0,
    parameter        ENABLE_TRACE_DATA = 1'b1
) (
    input  wire        clk,
    input  wire        rst_n,

    // Synchronous 256x16 IMEM port
    output wire [7:0]  imem_addr_o,
    output wire        imem_wen_o,
    input  wire [15:0] imem_rdata_i,

    // External lane I/O pads
    input  wire [7:0]  pin_in_i,
    output wire [7:0]  pin_out_o,
    output wire [7:0]  pin_oe_o,

    // External CSR bus (0x40..0x4B / 0x80..0x85)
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
    input  wire        xtrig_i,

    // Trace hook
    output wire        trace_valid_o,
    output wire [3:0]  trace_fn_o,
    output wire [1:0]  trace_tag_o,
    output wire [15:0] trace_data_o,

    // Inline glitch trigger outputs
    output wire        glitch_fire_o,
    output wire [1:0]  glitch_mode_o,

    // Debug status outputs
    output wire [7:0]  dbg_pc_o,
    output wire [15:0] dbg_r0_o,
    output wire [15:0] dbg_r1_o,
    output wire [15:0] dbg_r2_o,
    output wire [15:0] dbg_r3_o,
    output wire [3:0]  dbg_flags_o,
    output wire [2:0]  dbg_sp_o,
    output wire        dbg_halted_o
);

  wire [15:0] clk_div;
  wire [15:0] phy_cfg;
  wire [7:0]  core_pin_out;
  wire [7:0]  core_pin_oe;
  wire [7:0]  pin_in_sync;
  wire [7:0]  phy_ev_pulse;

  wire        tx_rdy, tx_busy;
  wire [3:0]  tx_cnt;
  wire        tx_push;
  wire [15:0] tx_data;
  wire [3:0]  tx_nbits, tx_flg;
  wire [1:0]  tx_mode;

  wire        rx_rdy, rx_busy;
  wire [3:0]  rx_cnt;
  wire [15:0] rx_head;
  wire        rx_pop, rx_ctrl;
  wire [3:0]  rx_nbits, rx_flg;

  wire        crc_req_unused, tx_oob_unused, tx_ctrl_unused;
  wire [3:0]  crc_fn_unused, crc_nbits_unused;
  wire [15:0] crc_wdata_unused;
  wire        _unused = &{crc_req_unused, tx_oob_unused, tx_ctrl_unused, crc_fn_unused, crc_nbits_unused, crc_wdata_unused, phy_ev_pulse[7], 1'b0};

  pe_core #(
      .LANE_ID          (LANE_ID),
      .HAS_CRC          (1'b0),
      .ENABLE_TRACE_DATA(ENABLE_TRACE_DATA)
  ) u_core (
      .clk              (clk),
      .rst_n            (rst_n),
      .imem_addr_o      (imem_addr_o),
      .imem_wen_o       (imem_wen_o),
      .imem_rdata_i     (imem_rdata_i),
      .clk_div_o        (clk_div),
      .phy_cfg_o        (phy_cfg),
      .pin_in_i         (pin_in_sync),
      .pin_out_o        (core_pin_out),
      .pin_oe_o         (core_pin_oe),
      .ext_ev_i         ({xtrig_i, phy_ev_pulse[6:0]}),
      .tx_rdy_i         (tx_rdy),
      .tx_busy_i        (tx_busy),
      .tx_cnt_i         (tx_cnt),
      .rx_rdy_i         (rx_rdy),
      .rx_busy_i        (rx_busy),
      .rx_cnt_i         (rx_cnt),
      .rx_head_i        (rx_head),
      .tx_push_o        (tx_push),
      .tx_data_o        (tx_data),
      .tx_nbits_o       (tx_nbits),
      .tx_flg_o         (tx_flg),
      .tx_mode_o        (tx_mode),
      .rx_pop_o         (rx_pop),
      .rx_ctrl_o        (rx_ctrl),
      .rx_nbits_o       (rx_nbits),
      .rx_flg_o         (rx_flg),
      .ext_csr_req_o    (ext_csr_req_o),
      .ext_csr_wr_o     (ext_csr_wr_o),
      .ext_csr_addr_o   (ext_csr_addr_o),
      .ext_csr_wdata_o  (ext_csr_wdata_o),
      .ext_csr_rdata_i  (ext_csr_rdata_i),
      .xfer_req_o       (xfer_req_o),
      .xfer_op_o        (xfer_op_o),
      .xfer_peer_o      (xfer_peer_o),
      .xfer_wdata_o     (xfer_wdata_o),
      .xfer_imm_o       (xfer_imm_o),
      .xfer_rdy_i       (xfer_rdy_i),
      .xfer_rdata_i     (xfer_rdata_i),
      .ts_val_i         (ts_val_i),
      .barrier_release_i(barrier_release_i),
      .crc_req_o        (crc_req_unused),
      .crc_fn_o         (crc_fn_unused),
      .crc_nbits_o      (crc_nbits_unused),
      .crc_wdata_o      (crc_wdata_unused),
      .crc_rdata_i      (16'd0),
      .crc_err_i        (1'b0),
      .tx_oob_o         (tx_oob_unused),
      .tx_ctrl_o        (tx_ctrl_unused),
      .trace_valid_o    (trace_valid_o),
      .trace_fn_o       (trace_fn_o),
      .trace_tag_o      (trace_tag_o),
      .trace_data_o     (trace_data_o),
      .glitch_fire_o    (glitch_fire_o),
      .glitch_mode_o    (glitch_mode_o),
      .dbg_pc_o         (dbg_pc_o),
      .dbg_r0_o         (dbg_r0_o),
      .dbg_r1_o         (dbg_r1_o),
      .dbg_r2_o         (dbg_r2_o),
      .dbg_r3_o         (dbg_r3_o),
      .dbg_flags_o      (dbg_flags_o),
      .dbg_sp_o         (dbg_sp_o),
      .dbg_halted_o     (dbg_halted_o)
  );

  lean_phy u_phy (
      .clk           (clk),
      .rst_n         (rst_n),
      .clk_div_i     (clk_div),
      .phy_cfg_i     (phy_cfg),
      .core_pin_out_i(core_pin_out),
      .core_pin_oe_i (core_pin_oe),
      .pin_in_i      (pin_in_i),
      .pin_out_o     (pin_out_o),
      .pin_oe_o      (pin_oe_o),
      .pin_in_sync_o (pin_in_sync),
      .tx_push_i     (tx_push),
      .tx_data_i     (tx_data),
      .tx_nbits_i    (tx_nbits),
      .tx_flg_i      (tx_flg),
      .tx_mode_i     (tx_mode),
      .tx_rdy_o      (tx_rdy),
      .tx_busy_o     (tx_busy),
      .tx_cnt_o      (tx_cnt),
      .rx_pop_i      (rx_pop),
      .rx_ctrl_i     (rx_ctrl),
      .rx_nbits_i    (rx_nbits),
      .rx_flg_i      (rx_flg),
      .rx_rdy_o      (rx_rdy),
      .rx_busy_o     (rx_busy),
      .rx_cnt_o      (rx_cnt),
      .rx_head_o     (rx_head),
      .ev_pulse_o    (phy_ev_pulse)
  );

endmodule
