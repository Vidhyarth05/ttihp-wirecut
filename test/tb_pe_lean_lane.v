`default_nettype none
`timescale 1ns / 1ps

module tb_pe_lean_lane ();
  reg clk;
  reg rst_n;

  // Synchronous 256x16 IMEM model
  reg  [15:0] imem [0:255];
  reg  [15:0] imem_rdata;
  wire [7:0]  imem_addr;
  wire        imem_wen;

  always @(posedge clk) begin
    imem_rdata <= imem[imem_addr];
  end

  reg  [7:0]  pin_in;
  wire [7:0]  pin_out;
  wire [7:0]  pin_oe;

  wire [7:0]  dbg_pc;
  wire [15:0] dbg_r0;
  wire [15:0] dbg_r1;
  wire [15:0] dbg_r2;
  wire [15:0] dbg_r3;
  wire [3:0]  dbg_flags;
  wire [2:0]  dbg_sp;
  wire        dbg_halted;

  pe_lean_lane #(
      .LANE_ID(16'd0)
  ) dut (
      .clk              (clk),
      .rst_n            (rst_n),
      .imem_addr_o      (imem_addr),
      .imem_wen_o       (imem_wen),
      .imem_rdata_i     (imem_rdata),
      .pin_in_i         (pin_in),
      .pin_out_o        (pin_out),
      .pin_oe_o         (pin_oe),
      .ext_csr_req_o    (),
      .ext_csr_wr_o     (),
      .ext_csr_addr_o   (),
      .ext_csr_wdata_o  (),
      .ext_csr_rdata_i  (16'd0),
      .xfer_req_o       (),
      .xfer_op_o        (),
      .xfer_peer_o      (),
      .xfer_wdata_o     (),
      .xfer_imm_o       (),
      .xfer_rdy_i       (1'b0),
      .xfer_rdata_i     (16'd0),
      .ts_val_i         (16'd0),
      .barrier_release_i(1'b1),
      .xtrig_i          (1'b0),
      .trace_valid_o    (),
      .trace_fn_o       (),
      .trace_tag_o      (),
      .trace_data_o     (),
      .glitch_fire_o    (),
      .glitch_mode_o    (),
      .dbg_pc_o         (dbg_pc),
      .dbg_r0_o         (dbg_r0),
      .dbg_r1_o         (dbg_r1),
      .dbg_r2_o         (dbg_r2),
      .dbg_r3_o         (dbg_r3),
      .dbg_flags_o      (dbg_flags),
      .dbg_sp_o         (dbg_sp),
      .dbg_halted_o     (dbg_halted)
  );
endmodule
