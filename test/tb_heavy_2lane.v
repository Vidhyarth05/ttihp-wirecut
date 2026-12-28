`default_nettype none
`timescale 1ns / 1ps

// 2-lane Heavy testbench:
//   - Used standalone (pe0) for USB LS, 10BASE-T Ethernet, and CAN 2.0A tests
//   - Used dual-lane (pe0 ingress -> pe1 egress) for speculative cut-through benchmark

module tb_heavy_2lane ();
  reg clk;
  reg rst_n;

  // Lane 0 (pe0) IMEM & I/O
  reg  [15:0] imem0 [0:255];
  reg  [15:0] imem0_rdata;
  wire [7:0]  imem0_addr;
  wire        imem0_wen;
  always @(posedge clk) imem0_rdata <= imem0[imem0_addr];

  reg  [7:0]  pin0_in;
  wire [7:0]  pin0_out, pin0_oe;
  wire        pe0_field_match_trig, pe0_spec_commit, pe0_spec_poison;
  wire [7:0]  pe0_pc;
  wire [15:0] pe0_r0, pe0_r1, pe0_r2, pe0_r3;
  wire [3:0]  pe0_flags;
  wire        pe0_halted;

  // Lane 1 (pe1) IMEM & I/O
  reg  [15:0] imem1 [0:255];
  reg  [15:0] imem1_rdata;
  wire [7:0]  imem1_addr;
  wire        imem1_wen;
  always @(posedge clk) imem1_rdata <= imem1[imem1_addr];

  reg  [7:0]  pin1_in;
  wire [7:0]  pin1_out, pin1_oe;
  wire        pe1_field_match_trig, pe1_spec_commit, pe1_spec_poison;
  wire [7:0]  pe1_pc;
  wire [15:0] pe1_r0, pe1_r1, pe1_r2, pe1_r3;
  wire [3:0]  pe1_flags;
  wire        pe1_halted;

  pe_heavy_lane #(.LANE_ID(16'd0)) pe0 (
      .clk               (clk),
      .rst_n             (rst_n),
      .imem_addr_o       (imem0_addr),
      .imem_wen_o        (imem0_wen),
      .imem_rdata_i      (imem0_rdata),
      .pin_in_i          (pin0_in),
      .pin_out_o         (pin0_out),
      .pin_oe_o          (pin0_oe),
      .xfer_req_o        (),
      .xfer_op_o         (),
      .xfer_peer_o       (),
      .xfer_wdata_o      (),
      .xfer_imm_o        (),
      .xfer_rdy_i        (1'b0),
      .xfer_rdata_i      (16'd0),
      .ts_val_i          (16'd0),
      .barrier_release_i (1'b1),
      .xtrig_i           (1'b0),
      .hw_tx_launch_i    (1'b0),
      .spec_commit_i     (1'b0),
      .spec_poison_i     (1'b0),
      .field_match_trig_o(pe0_field_match_trig),
      .spec_commit_o     (pe0_spec_commit),
      .spec_poison_o     (pe0_spec_poison),
      .trace_valid_o     (),
      .trace_fn_o        (),
      .trace_tag_o       (),
      .trace_data_o      (),
      .glitch_fire_o     (),
      .glitch_mode_o     (),
      .dbg_pc_o          (pe0_pc),
      .dbg_r0_o          (pe0_r0),
      .dbg_r1_o          (pe0_r1),
      .dbg_r2_o          (pe0_r2),
      .dbg_r3_o          (pe0_r3),
      .dbg_flags_o       (pe0_flags),
      .dbg_sp_o          (),
      .dbg_halted_o      (pe0_halted)
  );

  pe_heavy_lane #(.LANE_ID(16'd1)) pe1 (
      .clk               (clk),
      .rst_n             (rst_n),
      .imem_addr_o       (imem1_addr),
      .imem_wen_o        (imem1_wen),
      .imem_rdata_i      (imem1_rdata),
      .pin_in_i          (pin1_in),
      .pin_out_o         (pin1_out),
      .pin_oe_o          (pin1_oe),
      .xfer_req_o        (),
      .xfer_op_o         (),
      .xfer_peer_o       (),
      .xfer_wdata_o      (),
      .xfer_imm_o        (),
      .xfer_rdy_i        (1'b0),
      .xfer_rdata_i      (16'd0),
      .ts_val_i          (16'd0),
      .barrier_release_i (1'b1),
      .xtrig_i           (1'b0),
      // Hardware speculative cut-through wiring: PE0 -> PE1
      .hw_tx_launch_i    (pe0_field_match_trig),
      .spec_commit_i     (pe0_spec_commit),
      .spec_poison_i     (pe0_spec_poison),
      .field_match_trig_o(pe1_field_match_trig),
      .spec_commit_o     (pe1_spec_commit),
      .spec_poison_o     (pe1_spec_poison),
      .trace_valid_o     (),
      .trace_fn_o        (),
      .trace_tag_o       (),
      .trace_data_o      (),
      .glitch_fire_o     (),
      .glitch_mode_o     (),
      .dbg_pc_o          (pe1_pc),
      .dbg_r0_o          (pe1_r0),
      .dbg_r1_o          (pe1_r1),
      .dbg_r2_o          (pe1_r2),
      .dbg_r3_o          (pe1_r3),
      .dbg_flags_o       (pe1_flags),
      .dbg_sp_o          (),
      .dbg_halted_o      (pe1_halted)
  );
endmodule
