/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Full-chip integration for tt_um_vidhyarth05_wirecut (8x4, IHP SG13CMOS5L, 60 MHz).
// Instantiates the 5x RM_IHPSG13_1P_256x16_c2_bm_bist macros DIRECTLY at top level
// with exact instance names matching MACROS and PDN_MACRO_CONNECTIONS in src/config.json:
//   - imem_pe0    (Bank 0) <-> PE0 (pe_heavy_lane)
//   - imem_pe1    (Bank 1) <-> PE1 (pe_heavy_lane)
//   - imem_pe2    (Bank 2) <-> PE2 (pe_lean_lane)
//   - imem_pe3    (Bank 3) <-> PE3 (pe_lean_lane)
//   - trace_sram0 (Bank 4) <-> trace_ctrl (hardware latency telemetry)
//   - Bank 5               <-> Boot-locked global config & tx_guard registers
//
// Pinout when BOOT_MODE (ui_in[7]) == 1:
//   ui_in[0]  : SPI_SCLK (Mode 0, 2-FF synced to clk)
//   ui_in[1]  : SPI_CS_N (active low, 2-FF synced to clk)
//   ui_in[2]  : SPI_MOSI (MSB-first, 2-FF synced to clk)
//   uo_out[0] : SPI_MISO (MSB-first)
//   uo_out[7:1] = 7'h00, uio_out = 8'h00, uio_oe = 8'h00
//
// Pinout when BOOT_MODE (ui_in[7]) == 0 (default static slices):
//   ui_in[6]  : KILL (external TX kill switch when kill_en == 1)
//   ui_in[1:0]: PE0 pin_in[1:0]   |  ui_in[3:2]: PE1 pin_in[1:0]
//   ui_in[5:4]: PE2/PE3 pin_in[1:0]
//   uo_out[3:0]: PE3..PE0 pin_out[0]  |  uo_out[7:4]: PE3..PE0 pin_out[1]
//   uio[1:0]: PE0[3:2], uio[3:2]: PE1[3:2], uio[5:4]: PE2[3:2], uio[7:6]: PE3[3:2]

module tt_um_vidhyarth05_wirecut (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock (60 MHz target)
    input  wire       rst_n     // reset_n - low to reset
);

  // ---- Bootloader & Global Config Bus (Bank 5) ----
  wire        spi_miso;
  wire        boot_mode_sync;
  wire [7:0]  loader_uio_oe_unused;

  wire [4:0]  spi_sram_men;
  wire        spi_sram_wen;
  wire        spi_sram_ren;
  wire [7:0]  spi_sram_addr;
  wire [15:0] spi_sram_din;
  wire [15:0] spi_sram_bm;

  wire        cfg_wr;
  wire [3:0]  cfg_addr;
  wire [15:0] cfg_wdata;
  reg  [15:0] cfg_rdata;

  wire [15:0] sram_dout0, sram_dout1, sram_dout2, sram_dout3, sram_dout4;

  // Local per-bank readback capture registers beside imem_pe0..3 (updated only in boot_mode).
  // Cuts the cross-chip host_spi_loader sram_dout_mux wire capacitance off the live PE fetch path.
  reg [3:0]  spi_cap_en_q;
  reg [15:0] sram_cap0_q, sram_cap1_q, sram_cap2_q, sram_cap3_q;

  always @(posedge clk) begin
    if (!rst_n) begin
      spi_cap_en_q <= 4'b0000;
      sram_cap0_q  <= 16'd0;
      sram_cap1_q  <= 16'd0;
      sram_cap2_q  <= 16'd0;
      sram_cap3_q  <= 16'd0;
    end else if (boot_mode_sync) begin
      spi_cap_en_q <= spi_sram_ren ? spi_sram_men[3:0] : 4'b0000;
      if (spi_cap_en_q[0]) sram_cap0_q <= sram_dout0;
      if (spi_cap_en_q[1]) sram_cap1_q <= sram_dout1;
      if (spi_cap_en_q[2]) sram_cap2_q <= sram_dout2;
      if (spi_cap_en_q[3]) sram_cap3_q <= sram_dout3;
    end else begin
      spi_cap_en_q <= 4'b0000;
    end
  end

  host_spi_loader u_host_spi_loader (
      .clk             (clk),
      .rst_n           (rst_n),
      .boot_mode_i     (ui_in[7]),
      .sclk_i          (ui_in[0]),
      .cs_n_i          (ui_in[1]),
      .mosi_i          (ui_in[2]),
      .miso_o          (spi_miso),
      .boot_mode_sync_o(boot_mode_sync),
      .uio_oe_o        (loader_uio_oe_unused),
      .sram_men_o      (spi_sram_men),
      .sram_wen_o      (spi_sram_wen),
      .sram_ren_o      (spi_sram_ren),
      .sram_addr_o     (spi_sram_addr),
      .sram_din_o      (spi_sram_din),
      .sram_bm_o       (spi_sram_bm),
      .sram_dout0_i    (sram_cap0_q),
      .sram_dout1_i    (sram_cap1_q),
      .sram_dout2_i    (sram_cap2_q),
      .sram_dout3_i    (sram_cap3_q),
      .sram_dout4_i    (sram_dout4),
      .cfg_wr_o        (cfg_wr),
      .cfg_addr_o      (cfg_addr),
      .cfg_wdata_o     (cfg_wdata),
      .cfg_rdata_i     (cfg_rdata)
  );

  // 2-FF synchronizer for external KILL pin (ui_in[6]) for clean 60 MHz STA
  reg kill_s1_q, kill_s2_q;
  always @(posedge clk) begin
    if (!rst_n) begin
      kill_s1_q <= 1'b0;
      kill_s2_q <= 1'b0;
    end else begin
      kill_s1_q <= ui_in[6];
      kill_s2_q <= kill_s1_q;
    end
  end

  // Gate config writes strictly on boot_mode_sync
  wire boot_cfg_wr = boot_mode_sync && cfg_wr;

  // ---- Crossbar, Speculative Path & Inline Glitcher Signals ----
  wire [3:0]  lane_en;
  wire [1:0]  spec_dir;

  wire [7:0]  pe0_pin_in, pe1_pin_in, pe2_pin_in, pe3_pin_in;
  wire [7:0]  pe0_pin_out, pe0_pin_oe;
  wire [7:0]  pe1_pin_out, pe1_pin_oe;
  wire [7:0]  pe2_pin_out, pe2_pin_oe;
  wire [7:0]  pe3_pin_out, pe3_pin_oe;

  wire [7:0]  pe0_imem_addr, pe1_imem_addr, pe2_imem_addr, pe3_imem_addr;
  wire        pe0_imem_wen,  pe1_imem_wen,  pe2_imem_wen,  pe3_imem_wen;

  wire        pe0_xfer_req, pe1_xfer_req, pe2_xfer_req, pe3_xfer_req;
  wire [1:0]  pe0_xfer_op,  pe1_xfer_op,  pe2_xfer_op,  pe3_xfer_op;
  wire [1:0]  pe0_xfer_peer, pe1_xfer_peer, pe2_xfer_peer, pe3_xfer_peer;
  wire [15:0] pe0_xfer_wdata, pe1_xfer_wdata, pe2_xfer_wdata, pe3_xfer_wdata;
  wire [3:0]  pe0_xfer_imm, pe1_xfer_imm, pe2_xfer_imm, pe3_xfer_imm;
  wire [3:0]  xfer_rdy;
  wire [15:0] pe0_xfer_rdata, pe1_xfer_rdata, pe2_xfer_rdata, pe3_xfer_rdata;
  wire [3:0]  xtrig;

  wire        pe0_field_match_trig, pe0_spec_commit_o, pe0_spec_poison_o;
  wire        pe1_field_match_trig, pe1_spec_commit_o, pe1_spec_poison_o;
  wire        pe0_hw_tx_launch, pe0_spec_commit_i, pe0_spec_poison_i;
  wire        pe1_hw_tx_launch, pe1_spec_commit_i, pe1_spec_poison_i;

  wire [3:0]  lane_trace_valid;
  wire [3:0]  lane_glitch_fire;
  wire [1:0]  pe0_glitch_mode, pe1_glitch_mode, pe2_glitch_mode, pe3_glitch_mode;

  wire [7:0]  uo_raw, uio_out_raw, uio_oe_raw;
  wire [15:0] uo_owner, uio_owner;
  wire [3:0]  lane_tx_active;
  wire [3:0]  lane_gated_unused;

  wire [15:0] global_ts;
  wire [7:0]  trace_wr_ptr;
  wire        trace_sram_men, trace_sram_wen;
  wire [7:0]  trace_sram_addr;
  wire [15:0] trace_sram_din;

  wire        kill_en, jabber_en, killed, kill_trip_pulse, jabber_trip_pulse;
  wire [15:0] jabber_limit;
  wire [3:0]  jabber_tripped;

  // All 4 lanes held reset while BOOT_MODE == 1 or disabled; start on exact same clk edge
  wire pe0_rst_n = rst_n && !boot_mode_sync && lane_en[0];
  wire pe1_rst_n = rst_n && !boot_mode_sync && lane_en[1];
  wire pe2_rst_n = rst_n && !boot_mode_sync && lane_en[2];
  wire pe3_rst_n = rst_n && !boot_mode_sync && lane_en[3];

  // Explicit dummy sink wires for unused debug/trace/ext-CSR outputs (keeps Verilator -Wall clean)
  wire [3:0]  pe0_tfn_u, pe1_tfn_u, pe2_tfn_u, pe3_tfn_u;
  wire [1:0]  pe0_ttag_u, pe1_ttag_u, pe2_ttag_u, pe3_ttag_u;
  wire [15:0] pe0_tdat_u, pe1_tdat_u, pe2_tdat_u, pe3_tdat_u;
  wire [7:0]  pe0_dpc_u, pe1_dpc_u, pe2_dpc_u, pe3_dpc_u;
  wire [15:0] pe0_dr0_u, pe0_dr1_u, pe0_dr2_u, pe0_dr3_u;
  wire [15:0] pe1_dr0_u, pe1_dr1_u, pe1_dr2_u, pe1_dr3_u;
  wire [15:0] pe2_dr0_u, pe2_dr1_u, pe2_dr2_u, pe2_dr3_u;
  wire [15:0] pe3_dr0_u, pe3_dr1_u, pe3_dr2_u, pe3_dr3_u;
  wire [3:0]  pe0_dflg_u, pe1_dflg_u, pe2_dflg_u, pe3_dflg_u;
  wire [2:0]  pe0_dsp_u, pe1_dsp_u, pe2_dsp_u, pe3_dsp_u;
  wire        pe0_dhlt_u, pe1_dhlt_u, pe2_dhlt_u, pe3_dhlt_u;
  wire        pe2_ecreq_u, pe2_ecwr_u, pe3_ecreq_u, pe3_ecwr_u;
  wire [7:0]  pe2_ecaddr_u, pe3_ecaddr_u;
  wire [15:0] pe2_ecwdat_u, pe3_ecwdat_u;

  // ---- 4 Protocol Engine Lanes ----
  pe_heavy_lane #(.LANE_ID(16'd0), .ENABLE_TRACE_DATA(1'b0)) u_pe0 (
      .clk               (clk),
      .rst_n             (pe0_rst_n),
      .imem_addr_o       (pe0_imem_addr),
      .imem_wen_o        (pe0_imem_wen),
      .imem_rdata_i      (sram_dout0),
      .pin_in_i          (pe0_pin_in),
      .pin_out_o         (pe0_pin_out),
      .pin_oe_o          (pe0_pin_oe),
      .xfer_req_o        (pe0_xfer_req),
      .xfer_op_o         (pe0_xfer_op),
      .xfer_peer_o       (pe0_xfer_peer),
      .xfer_wdata_o      (pe0_xfer_wdata),
      .xfer_imm_o        (pe0_xfer_imm),
      .xfer_rdy_i        (xfer_rdy[0]),
      .xfer_rdata_i      (pe0_xfer_rdata),
      .ts_val_i          (global_ts),
      .barrier_release_i (1'b1),
      .xtrig_i           (xtrig[0]),
      .hw_tx_launch_i    (pe0_hw_tx_launch),
      .spec_commit_i     (pe0_spec_commit_i),
      .spec_poison_i     (pe0_spec_poison_i),
      .field_match_trig_o(pe0_field_match_trig),
      .spec_commit_o     (pe0_spec_commit_o),
      .spec_poison_o     (pe0_spec_poison_o),
      .trace_valid_o     (lane_trace_valid[0]),
      .trace_fn_o        (pe0_tfn_u),
      .trace_tag_o       (pe0_ttag_u),
      .trace_data_o      (pe0_tdat_u),
      .glitch_fire_o     (lane_glitch_fire[0]),
      .glitch_mode_o     (pe0_glitch_mode),
      .dbg_pc_o          (pe0_dpc_u),
      .dbg_r0_o          (pe0_dr0_u),
      .dbg_r1_o          (pe0_dr1_u),
      .dbg_r2_o          (pe0_dr2_u),
      .dbg_r3_o          (pe0_dr3_u),
      .dbg_flags_o       (pe0_dflg_u),
      .dbg_sp_o          (pe0_dsp_u),
      .dbg_halted_o      (pe0_dhlt_u)
  );

  pe_heavy_lane #(.LANE_ID(16'd1), .ENABLE_TRACE_DATA(1'b0)) u_pe1 (
      .clk               (clk),
      .rst_n             (pe1_rst_n),
      .imem_addr_o       (pe1_imem_addr),
      .imem_wen_o        (pe1_imem_wen),
      .imem_rdata_i      (sram_dout1),
      .pin_in_i          (pe1_pin_in),
      .pin_out_o         (pe1_pin_out),
      .pin_oe_o          (pe1_pin_oe),
      .xfer_req_o        (pe1_xfer_req),
      .xfer_op_o         (pe1_xfer_op),
      .xfer_peer_o       (pe1_xfer_peer),
      .xfer_wdata_o      (pe1_xfer_wdata),
      .xfer_imm_o        (pe1_xfer_imm),
      .xfer_rdy_i        (xfer_rdy[1]),
      .xfer_rdata_i      (pe1_xfer_rdata),
      .ts_val_i          (global_ts),
      .barrier_release_i (1'b1),
      .xtrig_i           (xtrig[1]),
      .hw_tx_launch_i    (pe1_hw_tx_launch),
      .spec_commit_i     (pe1_spec_commit_i),
      .spec_poison_i     (pe1_spec_poison_i),
      .field_match_trig_o(pe1_field_match_trig),
      .spec_commit_o     (pe1_spec_commit_o),
      .spec_poison_o     (pe1_spec_poison_o),
      .trace_valid_o     (lane_trace_valid[1]),
      .trace_fn_o        (pe1_tfn_u),
      .trace_tag_o       (pe1_ttag_u),
      .trace_data_o      (pe1_tdat_u),
      .glitch_fire_o     (lane_glitch_fire[1]),
      .glitch_mode_o     (pe1_glitch_mode),
      .dbg_pc_o          (pe1_dpc_u),
      .dbg_r0_o          (pe1_dr0_u),
      .dbg_r1_o          (pe1_dr1_u),
      .dbg_r2_o          (pe1_dr2_u),
      .dbg_r3_o          (pe1_dr3_u),
      .dbg_flags_o       (pe1_dflg_u),
      .dbg_sp_o          (pe1_dsp_u),
      .dbg_halted_o      (pe1_dhlt_u)
  );

  pe_lean_lane #(.LANE_ID(16'd2), .ENABLE_TRACE_DATA(1'b0)) u_pe2 (
      .clk              (clk),
      .rst_n            (pe2_rst_n),
      .imem_addr_o      (pe2_imem_addr),
      .imem_wen_o       (pe2_imem_wen),
      .imem_rdata_i     (sram_dout2),
      .pin_in_i         (pe2_pin_in),
      .pin_out_o        (pe2_pin_out),
      .pin_oe_o         (pe2_pin_oe),
      .ext_csr_req_o    (pe2_ecreq_u),
      .ext_csr_wr_o     (pe2_ecwr_u),
      .ext_csr_addr_o   (pe2_ecaddr_u),
      .ext_csr_wdata_o  (pe2_ecwdat_u),
      .ext_csr_rdata_i  (16'd0),
      .xfer_req_o       (pe2_xfer_req),
      .xfer_op_o        (pe2_xfer_op),
      .xfer_peer_o      (pe2_xfer_peer),
      .xfer_wdata_o     (pe2_xfer_wdata),
      .xfer_imm_o       (pe2_xfer_imm),
      .xfer_rdy_i       (xfer_rdy[2]),
      .xfer_rdata_i     (pe2_xfer_rdata),
      .ts_val_i         (global_ts),
      .barrier_release_i(1'b1),
      .xtrig_i          (xtrig[2]),
      .trace_valid_o    (lane_trace_valid[2]),
      .trace_fn_o       (pe2_tfn_u),
      .trace_tag_o      (pe2_ttag_u),
      .trace_data_o     (pe2_tdat_u),
      .glitch_fire_o    (lane_glitch_fire[2]),
      .glitch_mode_o    (pe2_glitch_mode),
      .dbg_pc_o         (pe2_dpc_u),
      .dbg_r0_o         (pe2_dr0_u),
      .dbg_r1_o         (pe2_dr1_u),
      .dbg_r2_o         (pe2_dr2_u),
      .dbg_r3_o         (pe2_dr3_u),
      .dbg_flags_o      (pe2_dflg_u),
      .dbg_sp_o         (pe2_dsp_u),
      .dbg_halted_o     (pe2_dhlt_u)
  );

  pe_lean_lane #(.LANE_ID(16'd3), .ENABLE_TRACE_DATA(1'b0)) u_pe3 (
      .clk              (clk),
      .rst_n            (pe3_rst_n),
      .imem_addr_o      (pe3_imem_addr),
      .imem_wen_o       (pe3_imem_wen),
      .imem_rdata_i     (sram_dout3),
      .pin_in_i         (pe3_pin_in),
      .pin_out_o        (pe3_pin_out),
      .pin_oe_o         (pe3_pin_oe),
      .ext_csr_req_o    (pe3_ecreq_u),
      .ext_csr_wr_o     (pe3_ecwr_u),
      .ext_csr_addr_o   (pe3_ecaddr_u),
      .ext_csr_wdata_o  (pe3_ecwdat_u),
      .ext_csr_rdata_i  (16'd0),
      .xfer_req_o       (pe3_xfer_req),
      .xfer_op_o        (pe3_xfer_op),
      .xfer_peer_o      (pe3_xfer_peer),
      .xfer_wdata_o     (pe3_xfer_wdata),
      .xfer_imm_o       (pe3_xfer_imm),
      .xfer_rdy_i       (xfer_rdy[3]),
      .xfer_rdata_i     (pe3_xfer_rdata),
      .ts_val_i         (global_ts),
      .barrier_release_i(1'b1),
      .xtrig_i          (xtrig[3]),
      .trace_valid_o    (lane_trace_valid[3]),
      .trace_fn_o       (pe3_tfn_u),
      .trace_tag_o      (pe3_ttag_u),
      .trace_data_o     (pe3_tdat_u),
      .glitch_fire_o    (lane_glitch_fire[3]),
      .glitch_mode_o    (pe3_glitch_mode),
      .dbg_pc_o         (pe3_dpc_u),
      .dbg_r0_o         (pe3_dr0_u),
      .dbg_r1_o         (pe3_dr1_u),
      .dbg_r2_o         (pe3_dr2_u),
      .dbg_r3_o         (pe3_dr3_u),
      .dbg_flags_o      (pe3_dflg_u),
      .dbg_sp_o         (pe3_dsp_u),
      .dbg_halted_o     (pe3_dhlt_u)
  );

  // ---- 1-Cycle Cut-Through Crossbar & Inline MitM Glitcher ----
  cutthrough_xbar u_xbar (
      .clk                   (clk),
      .rst_n                 (rst_n),
      .boot_mode_i           (boot_mode_sync),
      .cfg_wr_i              (boot_cfg_wr),
      .cfg_addr_i            (cfg_addr),
      .cfg_wdata_i           (cfg_wdata),
      .lane_en_o             (lane_en),
      .spec_dir_o            (spec_dir),
      .ui_in_i               (ui_in),
      .uio_in_i              (uio_in),
      .pe0_pin_in_o          (pe0_pin_in),
      .pe1_pin_in_o          (pe1_pin_in),
      .pe2_pin_in_o          (pe2_pin_in),
      .pe3_pin_in_o          (pe3_pin_in),
      .pe0_pin_out_i         (pe0_pin_out),
      .pe0_pin_oe_i          (pe0_pin_oe),
      .pe1_pin_out_i         (pe1_pin_out),
      .pe1_pin_oe_i          (pe1_pin_oe),
      .pe2_pin_out_i         (pe2_pin_out),
      .pe2_pin_oe_i          (pe2_pin_oe),
      .pe3_pin_out_i         (pe3_pin_out),
      .pe3_pin_oe_i          (pe3_pin_oe),
      .pe0_xfer_req_i        (pe0_xfer_req),
      .pe0_xfer_op_i         (pe0_xfer_op),
      .pe0_xfer_peer_i       (pe0_xfer_peer),
      .pe0_xfer_wdata_i      (pe0_xfer_wdata),
      .pe0_xfer_imm_i        (pe0_xfer_imm),
      .pe1_xfer_req_i        (pe1_xfer_req),
      .pe1_xfer_op_i         (pe1_xfer_op),
      .pe1_xfer_peer_i       (pe1_xfer_peer),
      .pe1_xfer_wdata_i      (pe1_xfer_wdata),
      .pe1_xfer_imm_i        (pe1_xfer_imm),
      .pe2_xfer_req_i        (pe2_xfer_req),
      .pe2_xfer_op_i         (pe2_xfer_op),
      .pe2_xfer_peer_i       (pe2_xfer_peer),
      .pe2_xfer_wdata_i      (pe2_xfer_wdata),
      .pe2_xfer_imm_i        (pe2_xfer_imm),
      .pe3_xfer_req_i        (pe3_xfer_req),
      .pe3_xfer_op_i         (pe3_xfer_op),
      .pe3_xfer_peer_i       (pe3_xfer_peer),
      .pe3_xfer_wdata_i      (pe3_xfer_wdata),
      .pe3_xfer_imm_i        (pe3_xfer_imm),
      .xfer_rdy_o            (xfer_rdy),
      .pe0_xfer_rdata_o      (pe0_xfer_rdata),
      .pe1_xfer_rdata_o      (pe1_xfer_rdata),
      .pe2_xfer_rdata_o      (pe2_xfer_rdata),
      .pe3_xfer_rdata_o      (pe3_xfer_rdata),
      .xtrig_o               (xtrig),
      .pe0_field_match_trig_i(pe0_field_match_trig),
      .pe0_spec_commit_i     (pe0_spec_commit_o),
      .pe0_spec_poison_i     (pe0_spec_poison_o),
      .pe1_field_match_trig_i(pe1_field_match_trig),
      .pe1_spec_commit_i     (pe1_spec_commit_o),
      .pe1_spec_poison_i     (pe1_spec_poison_o),
      .pe0_hw_tx_launch_o    (pe0_hw_tx_launch),
      .pe0_spec_commit_o     (pe0_spec_commit_i),
      .pe0_spec_poison_o     (pe0_spec_poison_i),
      .pe1_hw_tx_launch_o    (pe1_hw_tx_launch),
      .pe1_spec_commit_o     (pe1_spec_commit_i),
      .pe1_spec_poison_o     (pe1_spec_poison_i),
      .lane_glitch_fire_i    (lane_glitch_fire),
      .pe0_glitch_mode_i     (pe0_glitch_mode),
      .pe1_glitch_mode_i     (pe1_glitch_mode),
      .pe2_glitch_mode_i     (pe2_glitch_mode),
      .pe3_glitch_mode_i     (pe3_glitch_mode),
      .uo_raw_o              (uo_raw),
      .uio_out_raw_o         (uio_out_raw),
      .uio_oe_raw_o          (uio_oe_raw),
      .uo_owner_o            (uo_owner),
      .uio_owner_o           (uio_owner),
      .lane_tx_active_o      (lane_tx_active)
  );

  // ---- Hardware Latency Telemetry Logger -> trace_sram0 ----
  trace_ctrl u_trace_ctrl (
      .clk               (clk),
      .rst_n             (rst_n),
      .boot_mode_i       (boot_mode_sync),
      .cfg_wr_i          (boot_cfg_wr),
      .cfg_addr_i        (cfg_addr),
      .cfg_wdata_i       (cfg_wdata),
      .pe0_match_i       (pe0_field_match_trig),
      .pe1_match_i       (pe1_field_match_trig),
      .pe0_commit_i      (pe0_spec_commit_o),
      .pe0_poison_i      (pe0_spec_poison_o),
      .pe1_commit_i      (pe1_spec_commit_o),
      .pe1_poison_i      (pe1_spec_poison_o),
      .hw_launch_i       (pe0_hw_tx_launch | pe1_hw_tx_launch),
      .kill_trip_i       (kill_trip_pulse),
      .jabber_trip_i     (jabber_trip_pulse),
      .lane_trace_valid_i(lane_trace_valid),
      .global_ts_o       (global_ts),
      .trace_wr_ptr_o    (trace_wr_ptr),
      .sram_men_o        (trace_sram_men),
      .sram_wen_o        (trace_sram_wen),
      .sram_addr_o       (trace_sram_addr),
      .sram_din_o        (trace_sram_din)
  );

  // ---- Non-Bypassable TX Kill Switch & Jabber Watchdog ----
  tx_guard u_tx_guard (
      .clk              (clk),
      .rst_n            (rst_n),
      .boot_mode_i      (boot_mode_sync),
      .kill_pin_i       (kill_s2_q),
      .cfg_wr_i         (boot_cfg_wr),
      .cfg_addr_i       (cfg_addr),
      .cfg_wdata_i      (cfg_wdata),
      .spi_miso_i       (spi_miso),
      .lane_tx_active_i (lane_tx_active),
      .lane_gated_o     (lane_gated_unused),
      .uo_raw_i         (uo_raw),
      .uio_out_raw_i    (uio_out_raw),
      .uio_oe_raw_i     (uio_oe_raw),
      .uo_owner_i       (uo_owner),
      .uio_owner_i      (uio_owner),
      .uo_out_o         (uo_out),
      .uio_out_o        (uio_out),
      .uio_oe_o         (uio_oe),
      .kill_en_o        (kill_en),
      .jabber_en_o      (jabber_en),
      .jabber_limit_o   (jabber_limit),
      .killed_o         (killed),
      .jabber_tripped_o (jabber_tripped),
      .kill_trip_pulse_o(kill_trip_pulse),
      .jabber_trip_pulse_o(jabber_trip_pulse)
  );

  // Bank 5 config/status readback mux
  always @(*) begin
    case (cfg_addr)
      4'h0:    cfg_rdata = {10'd0, spec_dir, lane_en};
      4'h4:    cfg_rdata = {14'd0, jabber_en, kill_en};
      4'h5:    cfg_rdata = jabber_limit;
      4'h7:    cfg_rdata = {trace_wr_ptr, 3'd0, jabber_tripped, killed};
      4'h8:    cfg_rdata = global_ts;
      default: cfg_rdata = 16'd0;
    endcase
  end

  // ---- SRAM Macro Input Muxes (SPI exclusive in BOOT_MODE, lanes read-only in run mode) ----
  wire        sram0_men  = boot_mode_sync ? spi_sram_men[0] : lane_en[0];
  wire        sram0_wen  = boot_mode_sync ? spi_sram_wen    : 1'b0;
  wire        sram0_ren  = boot_mode_sync ? spi_sram_ren    : lane_en[0];
  wire [7:0]  sram0_addr = boot_mode_sync ? spi_sram_addr   : pe0_imem_addr;

  wire        sram1_men  = boot_mode_sync ? spi_sram_men[1] : lane_en[1];
  wire        sram1_wen  = boot_mode_sync ? spi_sram_wen    : 1'b0;
  wire        sram1_ren  = boot_mode_sync ? spi_sram_ren    : lane_en[1];
  wire [7:0]  sram1_addr = boot_mode_sync ? spi_sram_addr   : pe1_imem_addr;

  wire        sram2_men  = boot_mode_sync ? spi_sram_men[2] : lane_en[2];
  wire        sram2_wen  = boot_mode_sync ? spi_sram_wen    : 1'b0;
  wire        sram2_ren  = boot_mode_sync ? spi_sram_ren    : lane_en[2];
  wire [7:0]  sram2_addr = boot_mode_sync ? spi_sram_addr   : pe2_imem_addr;

  wire        sram3_men  = boot_mode_sync ? spi_sram_men[3] : lane_en[3];
  wire        sram3_wen  = boot_mode_sync ? spi_sram_wen    : 1'b0;
  wire        sram3_ren  = boot_mode_sync ? spi_sram_ren    : lane_en[3];
  wire [7:0]  sram3_addr = boot_mode_sync ? spi_sram_addr   : pe3_imem_addr;

  wire        sram4_men  = boot_mode_sync ? spi_sram_men[4] : trace_sram_men;
  wire        sram4_wen  = boot_mode_sync ? spi_sram_wen    : trace_sram_wen;
  wire        sram4_ren  = boot_mode_sync ? spi_sram_ren    : 1'b0;
  wire [7:0]  sram4_addr = boot_mode_sync ? spi_sram_addr   : trace_sram_addr;
  wire [15:0] sram4_din  = boot_mode_sync ? spi_sram_din    : trace_sram_din;
  wire [15:0] sram4_bm   = boot_mode_sync ? spi_sram_bm     : 16'hFFFF;

  // Bank 0: imem_pe0 (Column A, x = 408.00, y = 30.24, FS)
  RM_IHPSG13_1P_256x16_c2_bm_bist imem_pe0 (
      .A_CLK      (clk),
      .A_MEN      (sram0_men),
      .A_WEN      (sram0_wen),
      .A_REN      (sram0_ren),
      .A_ADDR     (sram0_addr),
      .A_DIN      (boot_mode_sync ? spi_sram_din : 16'd0),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_dout0),
      .A_BM       (boot_mode_sync ? spi_sram_bm : 16'd0),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // Bank 1: imem_pe1 (Column A, x = 408.00, y = 291.06, FS)
  RM_IHPSG13_1P_256x16_c2_bm_bist imem_pe1 (
      .A_CLK      (clk),
      .A_MEN      (sram1_men),
      .A_WEN      (sram1_wen),
      .A_REN      (sram1_ren),
      .A_ADDR     (sram1_addr),
      .A_DIN      (boot_mode_sync ? spi_sram_din : 16'd0),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_dout1),
      .A_BM       (boot_mode_sync ? spi_sram_bm : 16'd0),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // Bank 2: imem_pe2 (Column B, x = 1352.16, y = 30.24, FS)
  RM_IHPSG13_1P_256x16_c2_bm_bist imem_pe2 (
      .A_CLK      (clk),
      .A_MEN      (sram2_men),
      .A_WEN      (sram2_wen),
      .A_REN      (sram2_ren),
      .A_ADDR     (sram2_addr),
      .A_DIN      (boot_mode_sync ? spi_sram_din : 16'd0),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_dout2),
      .A_BM       (boot_mode_sync ? spi_sram_bm : 16'd0),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // Bank 3: imem_pe3 (Column B, x = 1352.16, y = 551.88, N)
  RM_IHPSG13_1P_256x16_c2_bm_bist imem_pe3 (
      .A_CLK      (clk),
      .A_MEN      (sram3_men),
      .A_WEN      (sram3_wen),
      .A_REN      (sram3_ren),
      .A_ADDR     (sram3_addr),
      .A_DIN      (boot_mode_sync ? spi_sram_din : 16'd0),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_dout3),
      .A_BM       (boot_mode_sync ? spi_sram_bm : 16'd0),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // Bank 4: trace_sram0 (Column A, x = 408.00, y = 551.88, N — X-aligned to imem_pe0/pe1)
  RM_IHPSG13_1P_256x16_c2_bm_bist trace_sram0 (
      .A_CLK      (clk),
      .A_MEN      (sram4_men),
      .A_WEN      (sram4_wen),
      .A_REN      (sram4_ren),
      .A_ADDR     (sram4_addr),
      .A_DIN      (sram4_din),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_dout4),
      .A_BM       (sram4_bm),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // Tie off unused signals cleanly for Verilator -Wall (no PINCONNECTEMPTY)
  wire _unused = &{ena, loader_uio_oe_unused, lane_gated_unused,
                   pe0_imem_wen, pe1_imem_wen, pe2_imem_wen, pe3_imem_wen,
                   pe0_tfn_u, pe1_tfn_u, pe2_tfn_u, pe3_tfn_u,
                   pe0_ttag_u, pe1_ttag_u, pe2_ttag_u, pe3_ttag_u,
                   pe0_tdat_u, pe1_tdat_u, pe2_tdat_u, pe3_tdat_u,
                   pe0_dpc_u, pe1_dpc_u, pe2_dpc_u, pe3_dpc_u,
                   pe0_dr0_u, pe0_dr1_u, pe0_dr2_u, pe0_dr3_u,
                   pe1_dr0_u, pe1_dr1_u, pe1_dr2_u, pe1_dr3_u,
                   pe2_dr0_u, pe2_dr1_u, pe2_dr2_u, pe2_dr3_u,
                   pe3_dr0_u, pe3_dr1_u, pe3_dr2_u, pe3_dr3_u,
                   pe0_dflg_u, pe1_dflg_u, pe2_dflg_u, pe3_dflg_u,
                   pe0_dsp_u, pe1_dsp_u, pe2_dsp_u, pe3_dsp_u,
                   pe0_dhlt_u, pe1_dhlt_u, pe2_dhlt_u, pe3_dhlt_u,
                   pe2_ecreq_u, pe2_ecwr_u, pe3_ecreq_u, pe3_ecwr_u,
                   pe2_ecaddr_u, pe3_ecaddr_u, pe2_ecwdat_u, pe3_ecwdat_u, 1'b0};

`ifdef FORMAL
  reg f_top_past = 1'b0;
  always @(posedge clk) begin
    f_top_past <= 1'b1;
  end

  always @(*) begin
    if (!f_top_past) begin
      assume (!rst_n);
    end
  end

  always @(posedge clk) begin
    // (a) & (b): BOOT_MODE (synchronized) == 1 forces safe pins and holds all 4 PEs reset
    if (boot_mode_sync) begin
      assert (uio_oe == 8'h00);
      assert (uio_out == 8'h00);
      assert (uo_out[7:1] == 7'h00);
      assert (pe0_rst_n == 1'b0);
      assert (pe1_rst_n == 1'b0);
      assert (pe2_rst_n == 1'b0);
      assert (pe3_rst_n == 1'b0);
    end else begin
      // (c) While running, IMEM banks 0..3 are strictly read-only
      assert (sram0_wen == 1'b0);
      assert (sram1_wen == 1'b0);
      assert (sram2_wen == 1'b0);
      assert (sram3_wen == 1'b0);
      // (d) No Bank-5 config write while running
      assert (boot_cfg_wr == 1'b0);
    end

    // (e) No lane can ever assert imem_wen_o
    assert (pe0_imem_wen == 1'b0);
    assert (pe1_imem_wen == 1'b0);
    assert (pe2_imem_wen == 1'b0);
    assert (pe3_imem_wen == 1'b0);
  end
`endif

endmodule
