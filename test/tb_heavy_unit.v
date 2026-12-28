`default_nettype none
`timescale 1ns / 1ps

module tb_heavy_unit ();
  reg clk;
  reg rst_n;

  reg         ext_csr_req;
  reg         ext_csr_wr;
  reg  [7:0]  ext_csr_addr;
  reg  [15:0] ext_csr_wdata;
  wire [15:0] ext_csr_rdata;

  reg         tx_push, tx_oob, tx_ctrl;
  reg  [15:0] tx_data;
  reg  [3:0]  tx_nbits, tx_flg;
  wire        tx_rdy, tx_busy;
  wire [3:0]  tx_cnt;

  reg         rx_pop, rx_ctrl;
  reg  [3:0]  rx_nbits, rx_flg;
  wire        rx_rdy, rx_busy;
  wire [3:0]  rx_cnt;
  wire [15:0] rx_head;

  reg         crc_req;
  reg  [3:0]  crc_fn, crc_nbits;
  reg  [15:0] crc_wdata;
  wire [15:0] crc_rdata;
  wire        crc_err;

  reg  [7:0]  core_pin_out, core_pin_oe, pin_in;
  wire [7:0]  pin_in_sync, ev_pulse, pin_out, pin_oe;

  reg         hw_tx_launch, spec_commit, spec_poison;
  wire        field_match_trig, spec_commit_o, spec_poison_o;

  heavy_phy dut (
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
      .ev_pulse_o        (ev_pulse),
      .pin_in_i          (pin_in),
      .pin_out_o         (pin_out),
      .pin_oe_o          (pin_oe),
      .hw_tx_launch_i    (hw_tx_launch),
      .spec_commit_i     (spec_commit),
      .spec_poison_i     (spec_poison),
      .field_match_trig_o(field_match_trig),
      .spec_commit_o     (spec_commit_o),
      .spec_poison_o     (spec_poison_o)
  );
endmodule
