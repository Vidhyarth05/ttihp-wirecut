`default_nettype none
`timescale 1ns / 1ps

module tb_pe_core ();
  reg clk;
  reg rst_n;

  // Synchronous 256x16 IMEM model (1-cycle read latency, identical to SRAM macro)
  reg  [15:0] imem [0:255];
  reg  [15:0] imem_rdata;
  wire [7:0]  imem_addr;
  wire        imem_wen;

  always @(posedge clk) begin
    imem_rdata <= imem[imem_addr];
  end

  // Stimulus inputs
  reg  [7:0]  pin_in;
  reg  [7:0]  ext_ev;
  reg         tx_rdy;
  reg         tx_busy;
  reg  [3:0]  tx_cnt;
  reg         rx_rdy;
  reg         rx_busy;
  reg  [3:0]  rx_cnt;
  reg  [15:0] rx_head;
  reg         xfer_rdy;
  reg  [15:0] xfer_rdata;
  reg  [15:0] ts_val;
  reg         barrier_release;
  reg  [15:0] ext_csr_rdata;

  // Outputs
  wire [15:0] clk_div;
  wire [15:0] phy_cfg;
  wire [7:0]  pin_out;
  wire [7:0]  pin_oe;
  wire        tx_push;
  wire [15:0] tx_data;
  wire [3:0]  tx_nbits;
  wire [3:0]  tx_flg;
  wire [1:0]  tx_mode;
  wire        rx_pop;
  wire        rx_ctrl;
  wire [3:0]  rx_nbits;
  wire [3:0]  rx_flg;
  wire        ext_csr_req;
  wire        ext_csr_wr;
  wire [7:0]  ext_csr_addr;
  wire [15:0] ext_csr_wdata;
  wire        xfer_req;
  wire [1:0]  xfer_op;
  wire [1:0]  xfer_peer;
  wire [15:0] xfer_wdata;
  wire [3:0]  xfer_imm;
  wire        crc_req;
  wire [3:0]  crc_fn;
  wire [3:0]  crc_nbits;
  wire [15:0] crc_wdata;
  wire        trace_valid;
  wire [3:0]  trace_fn;
  wire [1:0]  trace_tag;
  wire [15:0] trace_data;

  wire [7:0]  dbg_pc;
  wire [15:0] dbg_r0;
  wire [15:0] dbg_r1;
  wire [15:0] dbg_r2;
  wire [15:0] dbg_r3;
  wire [3:0]  dbg_flags;
  wire [2:0]  dbg_sp;
  wire        dbg_halted;

  pe_core #(
      .LANE_ID(16'd0),
      .HAS_CRC(1'b0)
  ) dut (
      .clk              (clk),
      .rst_n            (rst_n),
      .imem_addr_o      (imem_addr),
      .imem_wen_o       (imem_wen),
      .imem_rdata_i     (imem_rdata),
      .clk_div_o        (clk_div),
      .phy_cfg_o        (phy_cfg),
      .pin_in_i         (pin_in),
      .pin_out_o        (pin_out),
      .pin_oe_o         (pin_oe),
      .ext_ev_i         (ext_ev),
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
      .ext_csr_req_o    (ext_csr_req),
      .ext_csr_wr_o     (ext_csr_wr),
      .ext_csr_addr_o   (ext_csr_addr),
      .ext_csr_wdata_o  (ext_csr_wdata),
      .ext_csr_rdata_i  (ext_csr_rdata),
      .xfer_req_o       (xfer_req),
      .xfer_op_o        (xfer_op),
      .xfer_peer_o      (xfer_peer),
      .xfer_wdata_o     (xfer_wdata),
      .xfer_imm_o       (xfer_imm),
      .xfer_rdy_i       (xfer_rdy),
      .xfer_rdata_i     (xfer_rdata),
      .ts_val_i         (ts_val),
      .barrier_release_i(barrier_release),
      .crc_req_o        (crc_req),
      .crc_fn_o         (crc_fn),
      .crc_nbits_o      (crc_nbits),
      .crc_wdata_o      (crc_wdata),
      .crc_rdata_i      (16'd0),
      .crc_err_i        (1'b0),
      .tx_oob_o         (),
      .tx_ctrl_o        (),
      .trace_valid_o    (trace_valid),
      .trace_fn_o       (trace_fn),
      .trace_tag_o      (trace_tag),
      .trace_data_o     (trace_data),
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
