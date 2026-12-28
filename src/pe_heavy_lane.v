/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// WireCut v1.0 Heavy Protocol Engine Lane (`pe_heavy_lane`)
// Connects `pe_core` (HAS_CRC=1) + `heavy_phy` + external 256x16 IMEM port
// + Phase 3 crossbar speculative cut-through trigger / commit / poison ports.

module pe_heavy_lane #(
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

    // Speculative cut-through crossbar ports
    input  wire        hw_tx_launch_i,
    input  wire        spec_commit_i,
    input  wire        spec_poison_i,
    output wire        field_match_trig_o,
    output wire        spec_commit_o,
    output wire        spec_poison_o,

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

  wire [15:0] clk_div_unused, phy_cfg_unused;
  wire [7:0]  core_pin_out, core_pin_oe, pin_in_sync, phy_ev_pulse;

  wire        tx_rdy, tx_busy;
  wire [3:0]  tx_cnt;
  wire        tx_push, tx_oob, tx_ctrl;
  wire [15:0] tx_data;
  wire [3:0]  tx_nbits, tx_flg;
  wire [1:0]  tx_mode_unused;

  wire        rx_rdy, rx_busy;
  wire [3:0]  rx_cnt;
  wire [15:0] rx_head;
  wire        rx_pop, rx_ctrl;
  wire [3:0]  rx_nbits, rx_flg;

  wire        ext_csr_req, ext_csr_wr;
  wire [7:0]  ext_csr_addr;
  wire [15:0] ext_csr_wdata, ext_csr_rdata;

  wire        crc_req;
  wire [3:0]  crc_fn, crc_nbits;
  wire [15:0] crc_wdata, crc_rdata;
  wire        crc_err;

  wire _unused = &{clk_div_unused, phy_cfg_unused, tx_mode_unused, 1'b0};

  pe_core #(
      .LANE_ID          (LANE_ID),
      .HAS_CRC          (1'b1),
      .ENABLE_TRACE_DATA(ENABLE_TRACE_DATA)
  ) u_core (
      .clk              (clk),
      .rst_n            (rst_n),
      .imem_addr_o      (imem_addr_o),
      .imem_wen_o       (imem_wen_o),
      .imem_rdata_i     (imem_rdata_i),
      .clk_div_o        (clk_div_unused),
      .phy_cfg_o        (phy_cfg_unused),
      .pin_in_i         (pin_in_sync),
      .pin_out_o        (core_pin_out),
      .pin_oe_o         (core_pin_oe),
      .ext_ev_i         ({(xtrig_i | phy_ev_pulse[7]), phy_ev_pulse[6:0]}),
      .tx_rdy_i         (tx_rdy),
      .tx_busy_i        (tx_busy),
      .tx_cnt_i         (tx_cnt),
      .rx_rdy_i         (rx_rdy),
      .rx_busy_i        (rx_busy),
      .rx_cnt_i         (rx_cnt),
      .rx_head_i        (rx_head),
      .tx_push_o        (tx_push),
      .tx_oob_o         (tx_oob),
      .tx_ctrl_o        (tx_ctrl),
      .tx_data_o        (tx_data),
      .tx_nbits_o       (tx_nbits),
      .tx_flg_o         (tx_flg),
      .tx_mode_o        (tx_mode_unused),
      .rx_pop_o         (rx_pop),
      .rx_ctrl_o        (rx_ctrl),
      .rx_nbits_o       (rx_nbits),
      .rx_flg_o         (rx_flg),
      .ext_csr_req_o    (ext_csr_req),
      .ext_csr_wr_o     (ext_csr_wr),
      .ext_csr_addr_o   (ext_csr_addr),
      .ext_csr_wdata_o  (ext_csr_wdata),
      .ext_csr_rdata_i  (ext_csr_rdata),
      .xfer_req_o       (xfer_req_o),
      .xfer_op_o        (xfer_op_o),
      .xfer_peer_o      (xfer_peer_o),
      .xfer_wdata_o     (xfer_wdata_o),
      .xfer_imm_o       (xfer_imm_o),
      .xfer_rdy_i       (xfer_rdy_i),
      .xfer_rdata_i     (xfer_rdata_i),
      .ts_val_i         (ts_val_i),
      .barrier_release_i(barrier_release_i),
      .crc_req_o        (crc_req),
      .crc_fn_o         (crc_fn),
      .crc_nbits_o      (crc_nbits),
      .crc_wdata_o      (crc_wdata),
      .crc_rdata_i      (crc_rdata),
      .crc_err_i        (crc_err),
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

  heavy_phy u_hphy (
      .clk               (clk),
      .rst_n             (rst_n),
      .ext_csr_req_i     (ext_csr_req),
      .ext_csr_wr_i      (ext_csr_wr),
      .ext_csr_addr_i    (ext_csr_addr),
      .ext_csr_wdata_i   (ext_csr_wdata),
      .ext_csr_rdata_o   (ext_csr_rdata),
      .tx_push_i         (tx_push),
      .tx_oob_i          (tx_oob),
      .tx_ctrl_i         (tx_ctrl),
      .tx_data_i         (tx_data),
      .tx_nbits_i        (tx_nbits),
      .tx_flg_i          (tx_flg),
      .tx_rdy_o          (tx_rdy),
      .tx_busy_o         (tx_busy),
      .tx_cnt_o          (tx_cnt),
      .rx_pop_i          (rx_pop),
      .rx_ctrl_i         (rx_ctrl),
      .rx_nbits_i        (rx_nbits),
      .rx_flg_i          (rx_flg),
      .rx_rdy_o          (rx_rdy),
      .rx_busy_o         (rx_busy),
      .rx_cnt_o          (rx_cnt),
      .rx_head_o         (rx_head),
      .crc_req_i         (crc_req),
      .crc_fn_i          (crc_fn),
      .crc_nbits_i       (crc_nbits),
      .crc_wdata_i       (crc_wdata),
      .crc_rdata_o       (crc_rdata),
      .crc_err_o         (crc_err),
      .core_pin_out_i    (core_pin_out),
      .core_pin_oe_i     (core_pin_oe),
      .pin_in_sync_o     (pin_in_sync),
      .ev_pulse_o        (phy_ev_pulse),
      .pin_in_i          (pin_in_i),
      .pin_out_o         (pin_out_o),
      .pin_oe_o          (pin_oe_o),
      .hw_tx_launch_i    (hw_tx_launch_i),
      .spec_commit_i     (spec_commit_i),
      .spec_poison_i     (spec_poison_i),
      .field_match_trig_o(field_match_trig_o),
      .spec_commit_o     (spec_commit_o),
      .spec_poison_o     (spec_poison_o)
  );

endmodule
