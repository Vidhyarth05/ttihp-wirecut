`default_nettype none

// Formal verification harness for WireCut v1.0 `pe_core`
// Proves (unbounded via yosys -> AIGER -> yosys-abc pdr):
//   (a) reset forces pc_q == 0, halted == 0, oe_o == 0, sp == 0
//   (b) call stack sp stays strictly within [0..4] under arbitrary CALL/RET
//   (c) HALT freezes PC and blocks pin_out / pin_oe / tx_push updates
//   (d) imem_wen_o is always 0

module pe_core_formal (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [15:0] imem_rdata_i,
    input  wire [7:0]  pin_in_i,
    input  wire [7:0]  ext_ev_i,
    input  wire        tx_rdy_i,
    input  wire        tx_busy_i,
    input  wire [3:0]  tx_cnt_i,
    input  wire        rx_rdy_i,
    input  wire        rx_busy_i,
    input  wire [3:0]  rx_cnt_i,
    input  wire [15:0] rx_head_i,
    input  wire [15:0] ext_csr_rdata_i,
    input  wire        xfer_rdy_i,
    input  wire [15:0] xfer_rdata_i,
    input  wire [15:0] ts_val_i,
    input  wire        barrier_release_i
);

  wire [7:0]  imem_addr;
  wire        imem_wen;
  wire [7:0]  pin_out;
  wire [7:0]  pin_oe;
  wire        tx_push;
  wire [7:0]  dbg_pc;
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
      .imem_rdata_i     (imem_rdata_i),
      .clk_div_o        (),
      .phy_cfg_o        (),
      .pin_in_i         (pin_in_i),
      .pin_out_o        (pin_out),
      .pin_oe_o         (pin_oe),
      .ext_ev_i         (ext_ev_i),
      .tx_rdy_i         (tx_rdy_i),
      .tx_busy_i        (tx_busy_i),
      .tx_cnt_i         (tx_cnt_i),
      .rx_rdy_i         (rx_rdy_i),
      .rx_busy_i        (rx_busy_i),
      .rx_cnt_i         (rx_cnt_i),
      .rx_head_i        (rx_head_i),
      .tx_push_o        (tx_push),
      .tx_data_o        (),
      .tx_nbits_o       (),
      .tx_flg_o         (),
      .tx_mode_o        (),
      .rx_pop_o         (),
      .rx_ctrl_o        (),
      .rx_nbits_o       (),
      .rx_flg_o         (),
      .ext_csr_req_o    (),
      .ext_csr_wr_o     (),
      .ext_csr_addr_o   (),
      .ext_csr_wdata_o  (),
      .ext_csr_rdata_i  (ext_csr_rdata_i),
      .xfer_req_o       (),
      .xfer_op_o        (),
      .xfer_peer_o      (),
      .xfer_wdata_o     (),
      .xfer_imm_o       (),
      .xfer_rdy_i       (xfer_rdy_i),
      .xfer_rdata_i     (xfer_rdata_i),
      .ts_val_i         (ts_val_i),
      .barrier_release_i(barrier_release_i),
      .crc_req_o        (),
      .crc_fn_o         (),
      .crc_nbits_o      (),
      .crc_wdata_o      (),
      .crc_rdata_i      (16'd0),
      .crc_err_i        (1'b0),
      .tx_oob_o         (),
      .tx_ctrl_o        (),
      .trace_valid_o    (),
      .trace_fn_o       (),
      .trace_tag_o      (),
      .trace_data_o     (),
      .glitch_fire_o    (),
      .glitch_mode_o    (),
      .dbg_pc_o         (dbg_pc),
      .dbg_r0_o         (),
      .dbg_r1_o         (),
      .dbg_r2_o         (),
      .dbg_r3_o         (),
      .dbg_flags_o      (),
      .dbg_sp_o         (dbg_sp),
      .dbg_halted_o     (dbg_halted)
  );

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) begin
    f_past_valid <= 1'b1;
  end

  // Power-on reset at cycle 0
  always @(*) begin
    if (!f_past_valid) begin
      assume (!rst_n);
    end
  end

  always @(posedge clk) begin
    // (d) Core NEVER writes to instruction SRAM
    assert (imem_wen == 1'b0);

    // imem_addr_o always driven straight from registered pc_q
    assert (imem_addr == dbg_pc);

    if (f_past_valid) begin
      // (a) Synchronous reset forces pc_q=0, halted=0, oe_o=0, sp=0
      if (!$past(rst_n)) begin
        assert (dbg_pc == 8'd0);
        assert (dbg_halted == 1'b0);
        assert (pin_oe == 8'd0);
        assert (pin_out == 8'd0);
        assert (dbg_sp == 3'd0);
        assert (tx_push == 1'b0);
      end

      // (b) Call stack SP strictly within [0..4] under arbitrary CALL/RET
      assert (dbg_sp <= 3'd4);

      // (c) HALT freezes PC and blocks pin_out / pin_oe / tx_push updates
      if ($past(rst_n) && $past(dbg_halted)) begin
        assert (dbg_halted == 1'b1);
        assert (dbg_pc == $past(dbg_pc));
        assert (pin_out == $past(pin_out));
        assert (pin_oe == $past(pin_oe));
        assert (tx_push == 1'b0);
      end
    end
  end
`endif

endmodule
