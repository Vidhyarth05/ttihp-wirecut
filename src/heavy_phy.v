/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// WireCut v1.0 Speed-First Heavy PHY (`heavy_phy`)
//
// Generic, CSR-parameterized physical layer primitives (ZERO hardcoded protocol IP):
//   - Fractional 16-bit NCO DPLL (dpll_gain 0/1/2) + fast integer Manchester mode
//   - Programmable symbol codec (NRZ, NRZI, IEEE 802.3 Manchester, Diff-Man, USB J/K/SE0)
//   - Programmable bit-stuffer / unstuffer (USB ones-run & CAN identical-run)
//   - Universal 32-bit bit-serial CRC engine (widths 5, 8, 15, 16, 32)
//   - Dual-stage matcher: Stage A sync pattern + Stage B zero-CPU offset field trigger
//   - Speculative TX with zero-CPU hw_tx_launch_i and atomic fail-closed tail-poison
//   - 8x8-bit TX FIFO (pre-stage outbound headers) + 4x8-bit RX FIFO
//
// CSR window: 0x40..0x4F (handled via pe_core ext_csr_* bus).

module heavy_phy (
    input  wire        clk,
    input  wire        rst_n,

    // External CSR bus (0x40..0x4F)
    input  wire        ext_csr_req_i,
    input  wire        ext_csr_wr_i,
    input  wire [7:0]  ext_csr_addr_i,
    input  wire [15:0] ext_csr_wdata_i,
    output reg  [15:0] ext_csr_rdata_o,

    // Core TX interface
    input  wire        tx_push_i,
    input  wire        tx_oob_i,
    input  wire        tx_ctrl_i,
    input  wire [15:0] tx_data_i,
    input  wire [3:0]  tx_nbits_i,
    input  wire [3:0]  tx_flg_i,
    output wire        tx_rdy_o,
    output wire        tx_busy_o,
    output wire [3:0]  tx_cnt_o,

    // Core RX interface
    input  wire        rx_pop_i,
    input  wire        rx_ctrl_i,
    input  wire [3:0]  rx_nbits_i,
    input  wire [3:0]  rx_flg_i,
    output wire        rx_rdy_o,
    output wire        rx_busy_o,
    output wire [3:0]  rx_cnt_o,
    output wire [15:0] rx_head_o,

    // Core CRC coprocessor interface
    input  wire        crc_req_i,
    input  wire [3:0]  crc_fn_i,
    input  wire [3:0]  crc_nbits_i,
    input  wire [15:0] crc_wdata_i,
    output reg  [15:0] crc_rdata_o,
    output wire        crc_err_o,

    // Core pin / event interface
    input  wire [7:0]  core_pin_out_i,
    input  wire [7:0]  core_pin_oe_i,
    output wire [7:0]  pin_in_sync_o,
    output wire [7:0]  ev_pulse_o,

    // Physical pads
    input  wire [7:0]  pin_in_i,
    output reg  [7:0]  pin_out_o,
    output reg  [7:0]  pin_oe_o,

    // Crossbar speculative cut-through trigger & commit/poison ports
    input  wire        hw_tx_launch_i,
    input  wire        spec_commit_i,
    input  wire        spec_poison_i,
    output wire        field_match_trig_o,
    output wire        spec_commit_o,
    output wire        spec_poison_o
);

  // ---- CSR Registers (0x40..0x4F) ----
  reg [15:0] hphy_cfg_q;   // 0x40
  reg [15:0] dpll_step_q;  // 0x41
  reg [7:0]  stuff_cfg_q;  // 0x42
  reg [15:0] pat_val_q;    // 0x43
  reg [15:0] pat_mask_q;   // 0x44
  reg [9:0]  crc_cfg_q;    // 0x45
  reg [31:0] crc_poly_q;   // 0x46..0x47
  reg [31:0] crc_init_q;   // 0x48..0x49
  reg [31:0] crc_res_q;    // 0x4A..0x4B
  reg [12:0] fld_cfg_q;    // 0x4C
  reg [15:0] fld_val_q;    // 0x4D
  reg [15:0] fld_mask_q;   // 0x4E

  // Decoded configuration fields
  wire [2:0] codec_mode   = hphy_cfg_q[2:0];
  wire       fast_div_en  = hphy_cfg_q[3];
  wire [3:0] fast_div     = hphy_cfg_q[7:4];
  wire [1:0] dpll_gain    = hphy_cfg_q[9:8];
  wire       rx_en        = hphy_cfg_q[10];
  wire       loopback     = hphy_cfg_q[11];
  wire       lsb_first    = hphy_cfg_q[12];
  wire       auto_crc_tx  = hphy_cfg_q[13];
  wire       auto_crc_rx  = hphy_cfg_q[14];
  wire       rx_inv       = hphy_cfg_q[15];

  wire [3:0] stuff_n      = stuff_cfg_q[3:0];
  wire       stuff_mode   = stuff_cfg_q[4];
  wire       tx_stuff_en  = stuff_cfg_q[5];
  wire       rx_stuff_en  = stuff_cfg_q[6];

  wire [5:0] crc_width    = crc_cfg_q[5:0];
  wire       crc_ref_in   = crc_cfg_q[6];
  wire       crc_ref_out  = crc_cfg_q[7];
  wire       crc_xor_en   = crc_cfg_q[8];

  wire [7:0] fld_offset   = fld_cfg_q[7:0];
  wire       fld_en       = fld_cfg_q[8];
  wire       spec_tx_en   = fld_cfg_q[9];
  wire       hw_launch_en = fld_cfg_q[10];

  wire is_man_mode = (codec_mode == 3'd2) || (codec_mode == 3'd3);
  wire is_usb_mode = (codec_mode == 3'd4);

  // ---- Input 2-FF Synchronizer ----
  reg [1:0] pin_s1_q, pin_s2_q;
  reg [5:0] pin_hi_s1_q, pin_hi_s2_q;
  reg       hw_launch_prev_q;

  always @(posedge clk) begin
    if (!rst_n) begin
      pin_s1_q         <= 2'b01;  // USB LS idle J: D+=0, D-=1
      pin_s2_q         <= 2'b01;
      pin_hi_s1_q      <= 6'd0;
      pin_hi_s2_q      <= 6'd0;
      hw_launch_prev_q <= 1'b0;
    end else begin
      pin_s1_q         <= pin_in_i[1:0];
      pin_s2_q         <= pin_s1_q;
      pin_hi_s1_q      <= pin_in_i[7:2];
      pin_hi_s2_q      <= pin_hi_s1_q;
      hw_launch_prev_q <= hw_tx_launch_i;
    end
  end

  assign pin_in_sync_o = {pin_hi_s2_q, pin_s2_q};
  wire hw_launch_rise  = hw_tx_launch_i && !hw_launch_prev_q;

  // Logical RX wire symbol & SE0 detection
  reg tx_dp_q, tx_dm_q;
  wire rx_dp = loopback ? tx_dp_q : pin_s2_q[0];
  wire rx_dm = loopback ? tx_dm_q : pin_s2_q[1];
  wire rx_se0_now = is_usb_mode && (!rx_dp) && (!rx_dm);
  wire rx_wire_raw = is_usb_mode ? (rx_dm && !rx_dp) : rx_dp; // LS USB: J=(0,1)=>1, K=(1,0)=>0
  wire rx_wire = rx_inv ? (~rx_wire_raw) : rx_wire_raw;

  reg rx_wire_prev_q;
  wire rx_edge = (rx_wire != rx_wire_prev_q);

  // ---- 8-entry x 8-bit TX FIFO ----
  reg [7:0] tx_fifo_0_q, tx_fifo_1_q, tx_fifo_2_q, tx_fifo_3_q;
  reg [7:0] tx_fifo_4_q, tx_fifo_5_q, tx_fifo_6_q, tx_fifo_7_q;
  reg [2:0] tx_wr_ptr_q, tx_rd_ptr_q;
  reg [3:0] tx_cnt_q;
  reg [3:0] tx_cur_nb_q;  // Optional short-word bit count for last pushed entry

  reg [7:0] tx_head_byte;
  always @(*) begin
    case (tx_rd_ptr_q)
      3'd0: tx_head_byte = tx_fifo_0_q;
      3'd1: tx_head_byte = tx_fifo_1_q;
      3'd2: tx_head_byte = tx_fifo_2_q;
      3'd3: tx_head_byte = tx_fifo_3_q;
      3'd4: tx_head_byte = tx_fifo_4_q;
      3'd5: tx_head_byte = tx_fifo_5_q;
      3'd6: tx_head_byte = tx_fifo_6_q;
      3'd7: tx_head_byte = tx_fifo_7_q;
    endcase
  end

  // ---- 4-entry x 8-bit RX FIFO ----
  reg [7:0] rx_fifo_0_q, rx_fifo_1_q, rx_fifo_2_q, rx_fifo_3_q;
  reg [1:0] rx_wr_ptr_q, rx_rd_ptr_q;
  reg [2:0] rx_cnt_q;

  reg [7:0] rx_head_byte;
  always @(*) begin
    case (rx_rd_ptr_q)
      2'd0: rx_head_byte = rx_fifo_0_q;
      2'd1: rx_head_byte = rx_fifo_1_q;
      2'd2: rx_head_byte = rx_fifo_2_q;
      2'd3: rx_head_byte = rx_fifo_3_q;
    endcase
  end

  assign tx_rdy_o  = (tx_cnt_q < 4'd8);
  assign tx_cnt_o  = tx_cnt_q;
  assign rx_rdy_o  = (rx_cnt_q != 3'd0);
  assign rx_cnt_o  = {1'b0, rx_cnt_q};
  assign rx_head_o = {8'd0, rx_head_byte};

  // ---- TX Engine States ----
  localparam [2:0] TX_IDLE = 3'd0;
  localparam [2:0] TX_DATA = 3'd1;
  localparam [2:0] TX_CRC  = 3'd2;
  localparam [2:0] TX_OOB  = 3'd3;

  reg [2:0]  tx_state_q;
  reg [15:0] tx_phase_q;
  reg [3:0]  tx_fdiv_q;
  reg        tx_half_q;
  reg [7:0]  tx_shift_q;
  reg [3:0]  tx_bits_rem_q;
  reg        tx_lsb_q;
  reg        tx_crc_pend_q;
  reg [5:0]  tx_crc_rem_q;
  reg        tx_crc_poison_q;
  reg [5:0]  tx_oob_cnt_q;
  reg [2:0]  tx_oob_op_q;
  reg        tx_drv_en_q;
  reg        spec_armed_q;
  reg        tx_clear_stf_q;

  // TX bit-rate tick generation
  wire [16:0] tx_phase_sum = {1'b0, tx_phase_q} + {1'b0, dpll_step_q};
  wire        tx_nco_full  = tx_phase_sum[16];
  wire        tx_nco_half  = (tx_phase_q[15] == 1'b0) && (tx_phase_sum[15] == 1'b1);
  wire        tx_fdiv_tick = (tx_fdiv_q == 4'd0);

  wire tx_half_tick = (tx_state_q != TX_IDLE) && (
      fast_div_en ? tx_fdiv_tick : (is_man_mode ? (tx_nco_half || tx_nco_full) : tx_nco_full)
  );
  wire tx_bit_tick = (tx_state_q != TX_IDLE) && (
      is_man_mode ? (tx_half_tick && tx_half_q) : tx_half_tick
  );

  // ---- Submodules ----
  // 1. Universal CRC Engine
  wire        crc_chk_req  = crc_req_i && (crc_fn_i == 4'd4);
  wire        crc_emit_req = crc_req_i && (crc_fn_i == 4'd5);
  wire        sw_crc_rst   = crc_req_i && (crc_fn_i == 4'd0);
  wire        sw_crc_feed  = crc_req_i && (crc_fn_i == 4'd1);

  // Software CRC_FEED takes 1 bit (LSB of crc_wdata_i)
  wire        tx_stf_out;
  wire        tx_stuffed;
  wire        tx_data_bit;
  wire        rx_data_bit;
  wire        rx_data_valid;
  wire        rx_stuff_err;
  wire        rx_pat_lock_hit;

  wire        crc_tx_feed = auto_crc_tx && (tx_state_q == TX_DATA) && tx_bit_tick && !tx_stuffed && (tx_bits_rem_q != 4'd0);
  wire        crc_rx_feed = auto_crc_rx && rx_data_valid && rx_pat_locked_q && !rx_se0_now;
  wire        crc_rx_rst  = auto_crc_rx && rx_pat_lock_hit;

  wire [31:0] crc_raw_lfsr;
  wire [31:0] crc_out_raw;
  wire        crc_check_match;

  // Read-only software CRC mux
  always @(*) begin
    case (crc_fn_i)
      4'd2:    crc_rdata_o = crc_out_raw[15:0];
      4'd3:    crc_rdata_o = crc_out_raw[31:16];
      4'd4:    crc_rdata_o = {15'd0, crc_check_match};
      default: crc_rdata_o = crc_raw_lfsr[15:0];
    endcase
  end
  assign crc_err_o = !crc_check_match;

  crc_engine u_crc (
      .clk          (clk),
      .rst_n        (rst_n),
      .width_i      (crc_width),
      .ref_in_i     (crc_ref_in),
      .ref_out_i    (crc_ref_out),
      .xor_out_en_i (crc_xor_en),
      .poly_i       (crc_poly_q),
      .init_i       (crc_init_q),
      .residue_i    (crc_res_q),
      .rst_seed_i   (sw_crc_rst || crc_rx_rst),
      .feed_en_i    (sw_crc_feed || crc_tx_feed || crc_rx_feed),
      .feed_bit_i   (sw_crc_feed ? crc_wdata_i[0] : (crc_tx_feed ? tx_data_bit : rx_data_bit)),
      .raw_lfsr_o   (crc_raw_lfsr),
      .crc_out_o    (crc_out_raw),
      .check_match_o(crc_check_match)
  );

  // 2. Speculative TX Commit / Fail-Closed Tail-Poison Controller
  wire csr_spec_wr     = ext_csr_req_i && ext_csr_wr_i && (ext_csr_addr_i == 8'h4F);
  wire sw_commit       = (csr_spec_wr && ext_csr_wdata_i[0]) || (spec_tx_en && crc_chk_req && crc_check_match);
  wire sw_poison       = (csr_spec_wr && ext_csr_wdata_i[1]) || (spec_tx_en && crc_chk_req && !crc_check_match);
  wire spec_commit_in  = spec_commit_i || sw_commit;
  wire spec_poison_in  = spec_poison_i || sw_poison;

  // Trigger commit/poison outputs to peer crossbar lanes
  reg spec_commit_q, spec_poison_q;
  assign spec_commit_o = spec_commit_q;
  assign spec_poison_o = spec_poison_q;

  // Frame boundary pulses for spec_tx_ctrl
  wire tx_fifo_launch_now = (tx_state_q == TX_IDLE) && (tx_cnt_q != 4'd0) && !spec_armed_q;
  wire tx_hw_launch_now   = (tx_state_q == TX_IDLE) && (tx_cnt_q != 4'd0) && spec_armed_q && hw_launch_en && hw_launch_rise;
  wire tx_start_frame     = tx_fifo_launch_now || tx_hw_launch_now;
  wire tx_enter_crc       = (tx_state_q == TX_DATA) && tx_bit_tick && !tx_stuffed
                         && (tx_bits_rem_q == 4'd1) && (tx_cnt_q == 4'd0) && tx_crc_pend_q;
  wire tx_end_frame       = ((tx_state_q == TX_DATA) && tx_bit_tick && !tx_stuffed
                         && (tx_bits_rem_q == 4'd0) && (tx_cnt_q == 4'd0) && !tx_crc_pend_q)
                         || ((tx_state_q == TX_CRC) && tx_bit_tick && !tx_stuffed && (tx_crc_rem_q == 6'd0));

  wire spec_committed_w, spec_poisoned_w, spec_poison_crc_w;

  spec_tx_ctrl u_spec (
      .clk          (clk),
      .rst_n        (rst_n),
      .spec_en_i    (spec_tx_en),
      .frame_start_i(tx_start_frame),
      .frame_end_i  (tx_end_frame),
      .commit_i     (spec_commit_in),
      .poison_i     (spec_poison_in),
      .crc_emit_i   (tx_enter_crc),
      .committed_o  (spec_committed_w),
      .poisoned_o   (spec_poisoned_w),
      .poison_crc_o (spec_poison_crc_w)
  );

  // Select current payload / CRC bit for TX
  wire [5:0] crc_bit_idx_ref = crc_width - tx_crc_rem_q;
  wire [5:0] crc_bit_idx_nrm = (tx_crc_rem_q != 6'd0) ? (tx_crc_rem_q - 6'd1) : 6'd0;
  wire [5:0] crc_bit_idx     = crc_ref_out ? crc_bit_idx_ref : crc_bit_idx_nrm;
  wire [31:0] crc_eff        = tx_crc_poison_q ? (~crc_out_raw) : crc_out_raw;
  wire       tx_crc_bit      = crc_eff[crc_bit_idx[4:0]];

  assign tx_data_bit = (tx_state_q == TX_CRC) ? tx_crc_bit
                     : (tx_lsb_q ? tx_shift_q[0] : tx_shift_q[7]);

  // 3. TX Bit-Stuffer & Wire Codec
  wire tx_stf_step = ((tx_state_q == TX_DATA && tx_bits_rem_q != 4'd0) || (tx_state_q == TX_CRC && tx_crc_rem_q != 6'd0)) && tx_bit_tick;
  tx_bit_stuffer u_tx_stuff (
      .clk       (clk),
      .rst_n     (rst_n),
      .clear_i   (tx_start_frame || tx_clear_stf_q),
      .en_i      (tx_stuff_en),
      .mode_i    (stuff_mode),
      .stuff_n_i (stuff_n),
      .step_i    (tx_stf_step),
      .data_bit_i(tx_data_bit),
      .wire_bit_o(tx_stf_out),
      .stuffed_o (tx_stuffed)
  );

  wire tx_codec_sym;
  wire tx_codec_step = (tx_state_q == TX_DATA || tx_state_q == TX_CRC) && (is_man_mode ? tx_half_tick : tx_bit_tick);
  wire tx_codec_half = is_man_mode ? tx_half_q : 1'b0;
  wire_tx_codec u_tx_codec (
      .clk    (clk),
      .rst_n  (rst_n),
      .clear_i(tx_start_frame || (tx_state_q == TX_IDLE)),
      .mode_i (codec_mode),
      .step_i (tx_codec_step),
      .half_i (tx_codec_half),
      .bit_i  (tx_stf_out),
      .sym_o  (tx_codec_sym)
  );

  // ---- RX DPLL / Fast Manchester Recovery ----
  reg [15:0] rx_phase_q;
  reg [3:0]  rx_man_cnt_q;
  reg [3:0]  rx_man_blind_q;
  reg        rx_man_h0_q;
  reg        rx_active_q;
  reg [2:0]  se0_cnt_q;
  reg [4:0]  tpidl_cnt_q;
  reg        oob_se0_q, oob_tpidl_q, oob_stuff_q;

  wire [16:0] rx_phase_sum = {1'b0, rx_phase_q} + {1'b0, dpll_step_q};
  wire        rx_nco_sample = !fast_div_en && (rx_phase_q[15] == 1'b0) && (rx_phase_sum[15] == 1'b1);
  wire        rx_man_sample = fast_div_en && is_man_mode && (rx_man_cnt_q == 4'd1);
  wire        rx_bit_sample = rx_en && (fast_div_en ? (is_man_mode ? rx_man_sample : (rx_man_cnt_q == 4'd0)) : rx_nco_sample);

  wire rx_codec_bit;
  wire rx_arm_cmd = rx_ctrl_i && rx_flg_i[0];
  wire rx_flush   = rx_ctrl_i && rx_nbits_i[0];

  wire_rx_codec u_rx_codec (
      .clk        (clk),
      .rst_n      (rst_n),
      .clear_i    (rx_arm_cmd || !rx_en),
      .mode_i     (codec_mode),
      .step_i     (rx_bit_sample && !rx_se0_now),
      .sym_i      (rx_wire),
      .prev_half_i(rx_man_h0_q),
      .bit_o      (rx_codec_bit)
  );

  rx_bit_unstuffer u_rx_unstuff (
      .clk         (clk),
      .rst_n       (rst_n),
      .clear_i     (rx_arm_cmd || !rx_en || oob_se0_q || oob_tpidl_q),
      .en_i        (rx_stuff_en),
      .mode_i      (stuff_mode),
      .stuff_n_i   (stuff_n),
      .step_i      (rx_bit_sample && !rx_se0_now),
      .wire_bit_i  (rx_codec_bit),
      .data_bit_o  (rx_data_bit),
      .data_valid_o(rx_data_valid),
      .stuff_err_o (rx_stuff_err)
  );

  // ---- Dual-Stage Matcher (Stage A sync + Stage B zero-CPU offset trigger) ----
  reg [15:0] rx_pat_q;
  reg        rx_pat_armed_q;
  reg        rx_pat_locked_q;
  reg [7:0]  rx_byte_shift_q;
  reg [2:0]  rx_bit_cnt_q;
  reg [7:0]  rx_byte_cnt_q;
  reg [7:0]  fld_hi_q;
  reg        fld_seen_hi_q;
  reg        fld_fired_q;
  reg        fld_trig_q;

  reg        ev_match_q, ev_oob_q, ev_xtrig_q, ev_edge_r_q, ev_edge_f_q;
  reg        pin_s2_prev0_q;

  wire [15:0] next_pat = lsb_first ? {rx_data_bit, rx_pat_q[15:1]} : {rx_pat_q[14:0], rx_data_bit};
  assign rx_pat_lock_hit = rx_data_valid && rx_pat_armed_q && !rx_pat_locked_q
                        && (((next_pat ^ pat_val_q) & pat_mask_q) == 16'd0);

  wire [7:0] next_rx_byte = lsb_first ? {rx_data_bit, rx_byte_shift_q[7:1]} : {rx_byte_shift_q[6:0], rx_data_bit};
  wire       rx_byte_done = rx_data_valid && rx_pat_locked_q && !rx_se0_now && (rx_bit_cnt_q == 3'd7);
  wire       rx_do_push   = rx_byte_done && (rx_cnt_q < 3'd4);
  wire       rx_do_pop    = rx_pop_i && (rx_cnt_q != 3'd0) && !rx_flush;

  // Stage B field match hits on exact closing bit of [match_offset, match_offset+1]
  // Uses fld_seen_hi_q (1 FF) instead of an 8-bit fld_offset+1 adder + second comparator
  wire fld_match_hit = rx_byte_done && fld_en && !fld_fired_q && fld_seen_hi_q
                    && ((({fld_hi_q, next_rx_byte} ^ fld_val_q) & fld_mask_q) == 16'd0);

  // TX FIFO push/pop
  wire tx_accept   = tx_push_i && (tx_cnt_q < 4'd8);
  wire tx_pop_data = tx_start_frame || ((tx_state_q == TX_DATA) && tx_bit_tick && !tx_stuffed
                  && (tx_bits_rem_q == 4'd1) && (tx_cnt_q != 4'd0));

  assign tx_busy_o          = (tx_state_q != TX_IDLE);
  assign rx_busy_o          = rx_active_q;
  assign ev_pulse_o         = {ev_xtrig_q, 1'b0, ev_oob_q, ev_match_q, ev_edge_f_q, ev_edge_r_q, 2'b00};
  assign field_match_trig_o = fld_trig_q;

  // ---- CSR Read Mux (0x40..0x4F, compact 4-bit decode) ----
  always @(*) begin
    if (ext_csr_addr_i[7:4] == 4'h4) begin
      case (ext_csr_addr_i[3:0])
        4'h0:    ext_csr_rdata_o = hphy_cfg_q;
        4'h1:    ext_csr_rdata_o = dpll_step_q;
        4'h2:    ext_csr_rdata_o = {8'd0, stuff_cfg_q};
        4'h3:    ext_csr_rdata_o = pat_val_q;
        4'h4:    ext_csr_rdata_o = pat_mask_q;
        4'h5:    ext_csr_rdata_o = {6'd0, crc_cfg_q};
        4'h6:    ext_csr_rdata_o = crc_poly_q[15:0];
        4'h7:    ext_csr_rdata_o = crc_poly_q[31:16];
        4'h8:    ext_csr_rdata_o = crc_init_q[15:0];
        4'h9:    ext_csr_rdata_o = crc_init_q[31:16];
        4'hA:    ext_csr_rdata_o = crc_res_q[15:0];
        4'hB:    ext_csr_rdata_o = crc_res_q[31:16];
        4'hC:    ext_csr_rdata_o = {3'd0, fld_cfg_q};
        4'hD:    ext_csr_rdata_o = fld_val_q;
        4'hE:    ext_csr_rdata_o = fld_mask_q;
        default: ext_csr_rdata_o = {rx_byte_cnt_q, rx_pat_locked_q, oob_stuff_q, oob_tpidl_q,
                                    oob_se0_q, tx_busy_o, spec_armed_q, spec_poisoned_w, spec_committed_w};
      endcase
    end else begin
      ext_csr_rdata_o = 16'd0;
    end
  end

  // Signed arithmetic shift right replaces 16-bit abs_phase negate adder + sign mux
  wire [15:0] pull_half = rx_phase_q - {rx_phase_q[15], rx_phase_q[15:1]};
  wire [15:0] pull_qtr  = rx_phase_q - {{2{rx_phase_q[15]}}, rx_phase_q[15:2]};

  always @(posedge clk) begin
    if (!rst_n) begin
      hphy_cfg_q      <= 16'd0;
      dpll_step_q     <= 16'd1638;  // Default 1.5 Mbps @ 60 MHz
      stuff_cfg_q     <= 8'd0;
      pat_val_q       <= 16'd0;
      pat_mask_q      <= 16'd0;
      crc_cfg_q       <= 10'd0;
      crc_poly_q      <= 32'd0;
      crc_init_q      <= 32'd0;
      crc_res_q       <= 32'd0;
      fld_cfg_q       <= 13'd0;
      fld_val_q       <= 16'd0;
      fld_mask_q      <= 16'd0;

      tx_fifo_0_q     <= 8'd0; tx_fifo_1_q <= 8'd0; tx_fifo_2_q <= 8'd0; tx_fifo_3_q <= 8'd0;
      tx_fifo_4_q     <= 8'd0; tx_fifo_5_q <= 8'd0; tx_fifo_6_q <= 8'd0; tx_fifo_7_q <= 8'd0;
      tx_wr_ptr_q     <= 3'd0;
      tx_rd_ptr_q     <= 3'd0;
      tx_cnt_q        <= 4'd0;
      tx_cur_nb_q     <= 4'd7;

      rx_fifo_0_q     <= 8'd0; rx_fifo_1_q <= 8'd0; rx_fifo_2_q <= 8'd0; rx_fifo_3_q <= 8'd0;
      rx_wr_ptr_q     <= 2'd0;
      rx_rd_ptr_q     <= 2'd0;
      rx_cnt_q        <= 3'd0;

      tx_state_q      <= TX_IDLE;
      tx_phase_q      <= 16'd0;
      tx_fdiv_q       <= 4'd0;
      tx_half_q       <= 1'b0;
      tx_shift_q      <= 8'd0;
      tx_bits_rem_q   <= 4'd0;
      tx_lsb_q        <= 1'b0;
      tx_crc_pend_q   <= 1'b0;
      tx_crc_rem_q    <= 6'd0;
      tx_crc_poison_q <= 1'b0;
      tx_oob_cnt_q    <= 6'd0;
      tx_oob_op_q     <= 3'd0;
      tx_drv_en_q     <= 1'b0;
      tx_dp_q         <= 1'b0;
      tx_dm_q         <= 1'b1;
      spec_armed_q    <= 1'b0;
      tx_clear_stf_q  <= 1'b0;

      rx_wire_prev_q  <= 1'b1;
      rx_phase_q      <= 16'd0;
      rx_man_cnt_q    <= 4'd0;
      rx_man_blind_q  <= 4'd0;
      rx_man_h0_q     <= 1'b1;
      rx_active_q     <= 1'b0;
      se0_cnt_q       <= 3'd0;
      tpidl_cnt_q     <= 5'd0;
      oob_se0_q       <= 1'b0;
      oob_tpidl_q     <= 1'b0;
      oob_stuff_q     <= 1'b0;

      rx_pat_q        <= 16'd0;
      rx_pat_armed_q  <= 1'b0;
      rx_pat_locked_q <= 1'b0;
      rx_byte_shift_q <= 8'd0;
      rx_bit_cnt_q    <= 3'd0;
      rx_byte_cnt_q   <= 8'd0;
      fld_hi_q        <= 8'd0;
      fld_seen_hi_q   <= 1'b0;
      fld_fired_q     <= 1'b0;
      fld_trig_q      <= 1'b0;

      ev_match_q      <= 1'b0;
      ev_oob_q        <= 1'b0;
      ev_xtrig_q      <= 1'b0;
      ev_edge_r_q     <= 1'b0;
      ev_edge_f_q     <= 1'b0;
      pin_s2_prev0_q  <= 1'b1;
      spec_commit_q   <= 1'b0;
      spec_poison_q   <= 1'b0;
    end else begin
      // Single-cycle pulses
      ev_match_q     <= 1'b0;
      ev_oob_q       <= 1'b0;
      ev_xtrig_q     <= 1'b0;
      ev_edge_r_q    <= pin_s2_q[0] && !pin_s2_prev0_q;
      ev_edge_f_q    <= !pin_s2_q[0] && pin_s2_prev0_q;
      pin_s2_prev0_q <= pin_s2_q[0];
      fld_trig_q     <= 1'b0;
      tx_clear_stf_q <= 1'b0;
      spec_commit_q  <= spec_tx_en && crc_chk_req && crc_check_match;
      spec_poison_q  <= spec_tx_en && crc_chk_req && !crc_check_match;
      rx_wire_prev_q <= rx_wire;

      // ---- CSR Writes ----
      if (ext_csr_req_i && ext_csr_wr_i) begin
        case (ext_csr_addr_i)
          8'h40: hphy_cfg_q           <= ext_csr_wdata_i;
          8'h41: dpll_step_q          <= ext_csr_wdata_i;
          8'h42: stuff_cfg_q          <= ext_csr_wdata_i[7:0];
          8'h43: pat_val_q            <= ext_csr_wdata_i;
          8'h44: pat_mask_q           <= ext_csr_wdata_i;
          8'h45: crc_cfg_q            <= ext_csr_wdata_i[9:0];
          8'h46: crc_poly_q[15:0]     <= ext_csr_wdata_i;
          8'h47: crc_poly_q[31:16]    <= ext_csr_wdata_i;
          8'h48: crc_init_q[15:0]     <= ext_csr_wdata_i;
          8'h49: crc_init_q[31:16]    <= ext_csr_wdata_i;
          8'h4A: crc_res_q[15:0]      <= ext_csr_wdata_i;
          8'h4B: crc_res_q[31:16]     <= ext_csr_wdata_i;
          8'h4C: begin
            fld_cfg_q <= ext_csr_wdata_i[12:0];
            if (ext_csr_wdata_i[11]) spec_armed_q <= 1'b1;
          end
          8'h4D: fld_val_q            <= ext_csr_wdata_i;
          8'h4E: fld_mask_q           <= ext_csr_wdata_i;
          8'h4F: begin
            if (ext_csr_wdata_i[2]) spec_armed_q <= 1'b0;
            if (ext_csr_wdata_i[4]) oob_se0_q    <= 1'b0;
            if (ext_csr_wdata_i[5]) oob_tpidl_q  <= 1'b0;
            if (ext_csr_wdata_i[6]) oob_stuff_q  <= 1'b0;
          end
          default: begin end
        endcase
      end

      // TX_CTRL: nbits[0] flush TX FIFO, flg[0] arm spec staging
      if (tx_ctrl_i) begin
        if (tx_nbits_i[0]) begin
          tx_wr_ptr_q   <= 3'd0;
          tx_rd_ptr_q   <= 3'd0;
          tx_cnt_q      <= 4'd0;
          tx_crc_pend_q <= 1'b0;
        end
        if (tx_flg_i[0]) begin
          spec_armed_q <= 1'b1;
        end
      end

      // Queue CRC emission tail
      if (crc_emit_req) begin
        tx_crc_pend_q <= 1'b1;
      end

      // ---- TX FIFO Push / Pop ----
      if (tx_accept) begin
        case (tx_wr_ptr_q)
          3'd0: tx_fifo_0_q <= tx_data_i[7:0];
          3'd1: tx_fifo_1_q <= tx_data_i[7:0];
          3'd2: tx_fifo_2_q <= tx_data_i[7:0];
          3'd3: tx_fifo_3_q <= tx_data_i[7:0];
          3'd4: tx_fifo_4_q <= tx_data_i[7:0];
          3'd5: tx_fifo_5_q <= tx_data_i[7:0];
          3'd6: tx_fifo_6_q <= tx_data_i[7:0];
          3'd7: tx_fifo_7_q <= tx_data_i[7:0];
        endcase
        tx_wr_ptr_q <= tx_wr_ptr_q + 3'd1;
        tx_cur_nb_q <= (tx_nbits_i <= 4'd7) ? tx_nbits_i : 4'd7;
      end

      if (tx_pop_data) begin
        tx_rd_ptr_q <= tx_rd_ptr_q + 3'd1;
      end

      if (!(tx_ctrl_i && tx_nbits_i[0])) begin
        case ({tx_accept, tx_pop_data})
          2'b10: tx_cnt_q <= tx_cnt_q + 4'd1;
          2'b01: tx_cnt_q <= tx_cnt_q - 4'd1;
          default: begin end
        endcase
      end

      // ---- TX State Machine ----
      case (tx_state_q)
        TX_IDLE: begin
          tx_half_q   <= 1'b0;
          tx_phase_q  <= 16'd0;
          tx_fdiv_q   <= fast_div_en ? (fast_div - 4'd1) : 4'd0;
          tx_drv_en_q <= 1'b0;
          tx_dp_q     <= is_usb_mode ? 1'b0 : 1'b0;
          tx_dm_q     <= is_usb_mode ? 1'b1 : 1'b0;

          if (tx_oob_i) begin
            tx_state_q   <= TX_OOB;
            tx_oob_op_q  <= tx_flg_i[2:0];
            tx_drv_en_q  <= 1'b1;
            tx_phase_q   <= 16'd0;
            tx_fdiv_q    <= 4'd0;
            case (tx_flg_i[2:0])
              3'd0: begin tx_dp_q <= 1'b0; tx_dm_q <= 1'b0; tx_oob_cnt_q <= {2'd0, tx_nbits_i} + 6'd1; end // SE0
              3'd1: begin tx_dp_q <= 1'b0; tx_dm_q <= 1'b1; tx_oob_cnt_q <= {2'd0, tx_nbits_i} + 6'd1; end // J
              3'd2: begin tx_dp_q <= 1'b1; tx_dm_q <= 1'b0; tx_oob_cnt_q <= {2'd0, tx_nbits_i} + 6'd1; end // K
              3'd3: begin tx_dp_q <= 1'b0; tx_dm_q <= 1'b0; tx_oob_cnt_q <= 6'd3; end // USB EOP: 2 SE0 + 1 J
              3'd4: begin tx_dp_q <= 1'b1; tx_dm_q <= 1'b0; tx_oob_cnt_q <= 6'd16; end // ETH TP_IDL ~267ns
              3'd5: begin tx_dp_q <= 1'b1; tx_dm_q <= 1'b0; tx_oob_cnt_q <= 6'd6; end  // ETH NLP 100ns
              default: begin tx_oob_cnt_q <= 6'd1; end
            endcase
          end else if (tx_start_frame) begin
            tx_state_q    <= TX_DATA;
            tx_shift_q    <= tx_head_byte;
            tx_bits_rem_q <= (tx_cur_nb_q < 4'd7 && tx_cnt_q == 4'd1) ? (tx_cur_nb_q + 4'd1) : 4'd8;
            tx_lsb_q      <= lsb_first || tx_flg_i[0];
            tx_drv_en_q   <= 1'b1;
            if (tx_hw_launch_now) begin
              spec_armed_q <= 1'b0;
              ev_xtrig_q   <= 1'b1;
            end
          end else if (tx_crc_pend_q && !spec_armed_q) begin
            // Standalone CRC_EMIT (no payload bytes waiting)
            tx_state_q      <= TX_CRC;
            tx_crc_rem_q    <= crc_width;
            tx_crc_poison_q <= spec_tx_en && !spec_committed_w;
            tx_crc_pend_q   <= 1'b0;
            tx_drv_en_q     <= 1'b1;
          end
        end

        TX_DATA: begin
          if (fast_div_en) begin
            if (tx_fdiv_tick) begin
              tx_fdiv_q <= (fast_div != 4'd0) ? (fast_div - 4'd1) : 4'd0;
            end else begin
              tx_fdiv_q <= tx_fdiv_q - 4'd1;
            end
          end else begin
            tx_phase_q <= tx_phase_sum[15:0];
          end

          if (tx_half_tick) begin
            if (is_man_mode) begin
              tx_half_q <= ~tx_half_q;
            end
            if (tx_bits_rem_q != 4'd0) begin
              tx_dp_q <= is_usb_mode ? (~tx_codec_sym) : tx_codec_sym;
              tx_dm_q <= is_usb_mode ? tx_codec_sym : 1'b0;
            end
          end

          if (tx_bit_tick && !tx_stuffed) begin
            if (tx_bits_rem_q == 4'd0) begin
              tx_state_q     <= TX_IDLE;
              tx_drv_en_q    <= 1'b0;
              tx_clear_stf_q <= 1'b1;
            end else if (tx_bits_rem_q == 4'd1) begin
              if (tx_cnt_q != 4'd0) begin
                tx_shift_q    <= tx_head_byte;
                tx_bits_rem_q <= 4'd8;
              end else if (tx_crc_pend_q) begin
                tx_state_q      <= TX_CRC;
                tx_crc_rem_q    <= crc_width;
                tx_crc_poison_q <= spec_poison_crc_w;
                tx_crc_pend_q   <= 1'b0;
              end else begin
                // Hold final bit on wire for its full bit period before going TX_IDLE
                tx_bits_rem_q <= 4'd0;
              end
            end else begin
              tx_bits_rem_q <= tx_bits_rem_q - 4'd1;
              tx_shift_q    <= tx_lsb_q ? {1'b0, tx_shift_q[7:1]} : {tx_shift_q[6:0], 1'b0};
            end
          end
        end

        TX_CRC: begin
          if (fast_div_en) begin
            if (tx_fdiv_tick) begin
              tx_fdiv_q <= (fast_div != 4'd0) ? (fast_div - 4'd1) : 4'd0;
            end else begin
              tx_fdiv_q <= tx_fdiv_q - 4'd1;
            end
          end else begin
            tx_phase_q <= tx_phase_sum[15:0];
          end

          if (tx_half_tick) begin
            if (is_man_mode) begin
              tx_half_q <= ~tx_half_q;
            end
            if (tx_crc_rem_q != 6'd0) begin
              tx_dp_q <= is_usb_mode ? (~tx_codec_sym) : tx_codec_sym;
              tx_dm_q <= is_usb_mode ? tx_codec_sym : 1'b0;
            end
          end

          if (tx_bit_tick && !tx_stuffed) begin
            if (tx_crc_rem_q == 6'd0) begin
              tx_state_q     <= TX_IDLE;
              tx_drv_en_q    <= 1'b0;
              tx_clear_stf_q <= 1'b1;
            end else begin
              tx_crc_rem_q <= tx_crc_rem_q - 6'd1;
            end
          end
        end

        default: begin  // TX_OOB
          if (tx_oob_op_q == 3'd4 || tx_oob_op_q == 3'd5) begin
            // Exact cycle-timed Ethernet TP_IDL (16 cyc) / NLP (6 cyc = 100 ns @ 60 MHz)
            if (tx_oob_cnt_q == 6'd1) begin
              tx_state_q  <= TX_IDLE;
              tx_drv_en_q <= 1'b0;
            end else begin
              tx_oob_cnt_q <= tx_oob_cnt_q - 6'd1;
            end
          end else begin
            // Bit-timed USB SE0 / J / K / EOP
            tx_phase_q <= tx_phase_sum[15:0];
            if (tx_nco_full) begin
              if (tx_oob_cnt_q == 6'd1) begin
                tx_state_q  <= TX_IDLE;
                tx_drv_en_q <= 1'b0;
              end else begin
                tx_oob_cnt_q <= tx_oob_cnt_q - 6'd1;
                if (tx_oob_op_q == 3'd3 && tx_oob_cnt_q == 6'd2) begin
                  // Last bit of USB_EOP: drive J
                  tx_dp_q <= 1'b0;
                  tx_dm_q <= 1'b1;
                end
              end
            end
          end
        end
      endcase

      // ---- RX DPLL / Fast Manchester Clock Recovery + OOB ----
      if (!rx_en) begin
        rx_phase_q      <= 16'd0;
        rx_man_cnt_q    <= 4'd0;
        rx_man_blind_q  <= 4'd0;
        rx_active_q     <= 1'b0;
        se0_cnt_q       <= 3'd0;
        tpidl_cnt_q     <= 5'd0;
        rx_pat_locked_q <= 1'b0;
      end else begin
        if (rx_arm_cmd) begin
          rx_pat_armed_q  <= 1'b1;
          rx_pat_locked_q <= 1'b0;
          rx_pat_q        <= 16'd0;
          rx_bit_cnt_q    <= 3'd0;
          rx_byte_cnt_q   <= 8'd0;
          rx_byte_shift_q <= 8'd0;
          fld_hi_q        <= 8'd0;
          fld_seen_hi_q   <= 1'b0;
          fld_fired_q     <= 1'b0;
          oob_se0_q       <= 1'b0;
          oob_tpidl_q     <= 1'b0;
          oob_stuff_q     <= 1'b0;
          se0_cnt_q       <= 3'd0;
          tpidl_cnt_q     <= 5'd0;
        end

        if (fast_div_en && is_man_mode) begin
          // IEEE 802.3 Manchester edge-tracking recovery (e.g. fast_div=3 -> 6 cyc/bit)
          if (rx_man_blind_q != 4'd0) begin
            rx_man_blind_q <= rx_man_blind_q - 4'd1;
          end
          if (rx_man_cnt_q != 4'd0) begin
            rx_man_cnt_q <= rx_man_cnt_q - 4'd1;
          end
          if (rx_edge && (rx_man_blind_q == 4'd0)) begin
            // Mid-bit transition detected: sample second half shortly after center,
            // then blind out the optional bit-boundary edge.
            rx_man_h0_q    <= ~rx_wire;
            rx_man_cnt_q   <= (fast_div[3:1] != 3'd0) ? {1'b0, fast_div[3:1]} : 4'd1;
            rx_man_blind_q <= fast_div + {3'd0, 1'b1};
            rx_active_q    <= 1'b1;
            tpidl_cnt_q    <= 5'd0;
          end else if (rx_active_q) begin
            // TP_IDL detector: constant line >= ~2.5 bit times (fast_div * 5 via shift+add)
            if ({1'b0, tpidl_cnt_q} >= ({fast_div, 2'b00} + {2'd0, fast_div})) begin
              oob_tpidl_q <= 1'b1;
              ev_oob_q    <= 1'b1;
              rx_active_q <= 1'b0;
              tpidl_cnt_q <= 5'd0;
            end else begin
              tpidl_cnt_q <= tpidl_cnt_q + 5'd1;
            end
          end
        end else if (fast_div_en) begin
          // Fast integer NRZ/NRZI divider (bit period = fast_div cycles)
          if (rx_man_cnt_q == 4'd0) begin
            rx_man_cnt_q <= (fast_div != 4'd0) ? (fast_div - 4'd1) : 4'd0;
          end else begin
            rx_man_cnt_q <= rx_man_cnt_q - 4'd1;
          end
        end else begin
          // Fractional NCO DPLL (USB LS 1.5 Mbps, CAN 1 Mbps, NRZ/NRZI)
          if (rx_edge && !rx_se0_now) begin
            rx_active_q <= 1'b1;
            case (dpll_gain)
              2'd0:    rx_phase_q <= 16'd0;      // Hard snap
              2'd1:    rx_phase_q <= pull_half;  // 1/2 pull
              default: rx_phase_q <= pull_qtr;   // 1/4 pull
            endcase
          end else begin
            rx_phase_q <= rx_phase_sum[15:0];
          end

          // SE0 OOB detector (>= 2 bit ticks = >= 1.5 bit times)
          if (rx_bit_sample) begin
            if (rx_se0_now) begin
              if (se0_cnt_q >= 3'd1) begin
                oob_se0_q   <= 1'b1;
                ev_oob_q    <= 1'b1;
                rx_active_q <= 1'b0;
                se0_cnt_q   <= 3'd0;
              end else begin
                se0_cnt_q <= se0_cnt_q + 3'd1;
              end
            end else begin
              se0_cnt_q <= 3'd0;
            end
          end
        end

        // Bit-stuff error
        if (rx_stuff_err) begin
          oob_stuff_q <= 1'b1;
          ev_oob_q    <= 1'b1;
        end

        // Dual-stage matcher & byte packer
        if (rx_data_valid && !rx_se0_now) begin
          rx_pat_q <= next_pat;
          if (rx_pat_lock_hit) begin
            ev_match_q      <= 1'b1;
            rx_pat_locked_q <= 1'b1;
            rx_bit_cnt_q    <= 3'd0;
            rx_byte_cnt_q   <= 8'd0;
            rx_byte_shift_q <= 8'd0;
            fld_hi_q        <= 8'd0;
            fld_seen_hi_q   <= 1'b0;
            fld_fired_q     <= 1'b0;
          end else if (rx_pat_locked_q) begin
            rx_byte_shift_q <= next_rx_byte;
            if (rx_bit_cnt_q == 3'd7) begin
              rx_bit_cnt_q  <= 3'd0;
              rx_byte_cnt_q <= rx_byte_cnt_q + 8'd1;
              if (rx_byte_cnt_q == fld_offset) begin
                fld_hi_q      <= next_rx_byte;
                fld_seen_hi_q <= 1'b1;
              end else begin
                fld_seen_hi_q <= 1'b0;
              end
              if (fld_match_hit) begin
                fld_trig_q  <= 1'b1;
                fld_fired_q <= 1'b1;
              end
            end else begin
              rx_bit_cnt_q <= rx_bit_cnt_q + 3'd1;
            end
          end
        end
      end

      // ---- RX FIFO Update ----
      if (rx_flush) begin
        rx_wr_ptr_q <= 2'd0;
        rx_rd_ptr_q <= 2'd0;
        rx_cnt_q    <= 3'd0;
      end else begin
        if (rx_do_push) begin
          case (rx_wr_ptr_q)
            2'd0: rx_fifo_0_q <= next_rx_byte;
            2'd1: rx_fifo_1_q <= next_rx_byte;
            2'd2: rx_fifo_2_q <= next_rx_byte;
            2'd3: rx_fifo_3_q <= next_rx_byte;
          endcase
          rx_wr_ptr_q <= rx_wr_ptr_q + 2'd1;
        end
        if (rx_do_pop) begin
          rx_rd_ptr_q <= rx_rd_ptr_q + 2'd1;
        end
        case ({rx_do_push, rx_do_pop})
          2'b10: rx_cnt_q <= rx_cnt_q + 3'd1;
          2'b01: rx_cnt_q <= rx_cnt_q - 3'd1;
          default: begin end
        endcase
      end
    end
  end

  // ---- Pad Output / OE Mux ----
  always @(*) begin
    pin_out_o = core_pin_out_i;
    pin_oe_o  = core_pin_oe_i;

    if (tx_drv_en_q) begin
      pin_out_o[0] = tx_dp_q;
      pin_oe_o[0]  = 1'b1;
      if (is_usb_mode) begin
        pin_out_o[1] = tx_dm_q;
        pin_oe_o[1]  = 1'b1;
      end
    end else if (is_usb_mode) begin
      // Release differential pair when not transmitting
      pin_oe_o[1:0] = 2'b00;
    end
  end

  wire _unused = &{tx_data_i[15:8], crc_nbits_i, crc_wdata_i[15:1],
                   crc_raw_lfsr[31:16], crc_bit_idx[5], rx_phase_sum[16],
                   tx_flg_i[3], rx_flg_i[3:1], rx_nbits_i[3:1], crc_cfg_q[9],
                   fld_cfg_q[12], stuff_cfg_q[7], 1'b0};

endmodule
