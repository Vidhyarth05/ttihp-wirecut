/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// 1-Cycle Cut-Through Crossbar & Inline MitM Glitcher (`cutthrough_xbar`).
//
// Features:
//   - Inter-lane XFER byte mailboxes (1-cycle registered XPUSH / XPOP between any pair 0..3)
//     and 4-bit EV_XTRIG trigger bus (single-lane or broadcast).
//   - Registered Heavy-to-Heavy speculative cut-through path (PE0 <-> PE1):
//     field_match_trig -> hw_tx_launch, spec_commit -> spec_commit, spec_poison -> spec_poison
//     with direction selectable via GLOBAL_CTRL[5:4] (0=off, 1=PE0->PE1, 2=PE1->PE0).
//   - Compact programmable pin fabric with default static slices (pin_remap_en=0) and
//     Bank-5 single-owner pin remapping (pin_remap_en=1), guaranteeing mutual exclusion.
//   - 1-cycle inline MitM glitcher: bypasses a selected input pin straight to a selected
//     output pin (1-cycle latency), applying FORCE_0 / FORCE_1 / XOR_FLIP for exactly
//     1 clock cycle (16.67 ns @ 60 MHz) when the source lane executes GLITCH_FIRE.

module cutthrough_xbar (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        boot_mode_i,

    // Boot-only configuration write interface (Bank 5)
    input  wire        cfg_wr_i,
    input  wire [3:0]  cfg_addr_i,
    input  wire [15:0] cfg_wdata_i,

    // Config readback outputs
    output wire [3:0]  lane_en_o,
    output wire [1:0]  spec_dir_o,

    // Physical chip inputs
    input  wire [7:0]  ui_in_i,
    input  wire [7:0]  uio_in_i,

    // Lane RX / pin inputs
    output wire [7:0]  pe0_pin_in_o,
    output wire [7:0]  pe1_pin_in_o,
    output wire [7:0]  pe2_pin_in_o,
    output wire [7:0]  pe3_pin_in_o,

    // Lane TX / OE outputs
    input  wire [7:0]  pe0_pin_out_i,
    input  wire [7:0]  pe0_pin_oe_i,
    input  wire [7:0]  pe1_pin_out_i,
    input  wire [7:0]  pe1_pin_oe_i,
    input  wire [7:0]  pe2_pin_out_i,
    input  wire [7:0]  pe2_pin_oe_i,
    input  wire [7:0]  pe3_pin_out_i,
    input  wire [7:0]  pe3_pin_oe_i,

    // Inter-lane XFER interfaces
    input  wire        pe0_xfer_req_i,
    input  wire [1:0]  pe0_xfer_op_i,
    input  wire [1:0]  pe0_xfer_peer_i,
    input  wire [15:0] pe0_xfer_wdata_i,
    input  wire [3:0]  pe0_xfer_imm_i,
    input  wire        pe1_xfer_req_i,
    input  wire [1:0]  pe1_xfer_op_i,
    input  wire [1:0]  pe1_xfer_peer_i,
    input  wire [15:0] pe1_xfer_wdata_i,
    input  wire [3:0]  pe1_xfer_imm_i,
    input  wire        pe2_xfer_req_i,
    input  wire [1:0]  pe2_xfer_op_i,
    input  wire [1:0]  pe2_xfer_peer_i,
    input  wire [15:0] pe2_xfer_wdata_i,
    input  wire [3:0]  pe2_xfer_imm_i,
    input  wire        pe3_xfer_req_i,
    input  wire [1:0]  pe3_xfer_op_i,
    input  wire [1:0]  pe3_xfer_peer_i,
    input  wire [15:0] pe3_xfer_wdata_i,
    input  wire [3:0]  pe3_xfer_imm_i,

    output wire [3:0]  xfer_rdy_o,
    output wire [15:0] pe0_xfer_rdata_o,
    output wire [15:0] pe1_xfer_rdata_o,
    output wire [15:0] pe2_xfer_rdata_o,
    output wire [15:0] pe3_xfer_rdata_o,
    output wire [3:0]  xtrig_o,

    // Speculative cut-through signals (PE0 <-> PE1)
    input  wire        pe0_field_match_trig_i,
    input  wire        pe0_spec_commit_i,
    input  wire        pe0_spec_poison_i,
    input  wire        pe1_field_match_trig_i,
    input  wire        pe1_spec_commit_i,
    input  wire        pe1_spec_poison_i,

    output wire        pe0_hw_tx_launch_o,
    output wire        pe0_spec_commit_o,
    output wire        pe0_spec_poison_o,
    output wire        pe1_hw_tx_launch_o,
    output wire        pe1_spec_commit_o,
    output wire        pe1_spec_poison_o,

    // Inline MitM Glitcher triggers from lanes
    input  wire [3:0]  lane_glitch_fire_i,
    input  wire [1:0]  pe0_glitch_mode_i,
    input  wire [1:0]  pe1_glitch_mode_i,
    input  wire [1:0]  pe2_glitch_mode_i,
    input  wire [1:0]  pe3_glitch_mode_i,

    // Single-owner muxed outputs -> tx_guard
    output wire [7:0]  uo_raw_o,
    output wire [7:0]  uio_out_raw_o,
    output wire [7:0]  uio_oe_raw_o,
    output wire [15:0] uo_owner_o,
    output wire [15:0] uio_owner_o,
    output wire [3:0]  lane_tx_active_o
);

  // ---- Boot-Locked Global Fabric Config (Bank 5, addr 0x00..0x03) ----
  reg [15:0] global_ctrl_q;   // 0x00
  reg [5:0]  glitch_cfg_q;    // 0x01: [2:0] out_pin, [5:3] src_lane (0..3, >=4 any)
  reg [15:0] pin_map0_q;      // 0x02: 2b owner per uo_out[0..7]
  reg [15:0] pin_map1_q;      // 0x03: 2b owner per uio[0..7]

  wire [3:0] lane_en           = global_ctrl_q[3:0];
  wire [1:0] spec_dir          = global_ctrl_q[5:4];
  wire       pin_remap_en      = global_ctrl_q[6];
  wire       glitch_en         = global_ctrl_q[7];
  wire [1:0] glitch_mode_def   = global_ctrl_q[9:8];
  wire       glitch_in_ext     = global_ctrl_q[10];
  wire [2:0] glitch_in_pin     = global_ctrl_q[13:11];
  wire       glitch_out_uio    = global_ctrl_q[14];
  wire [2:0] glitch_out_pin    = glitch_cfg_q[2:0];
  wire [2:0] glitch_src_lane   = glitch_cfg_q[5:3];

  assign lane_en_o  = lane_en;
  assign spec_dir_o = spec_dir;

  // ---- Registered Heavy-to-Heavy Speculative Cut-Through Path (0-cycle jitter) ----
  reg pe0_launch_q, pe0_commit_q, pe0_poison_q;
  reg pe1_launch_q, pe1_commit_q, pe1_poison_q;

  assign pe0_hw_tx_launch_o = pe0_launch_q;
  assign pe0_spec_commit_o  = pe0_commit_q;
  assign pe0_spec_poison_o  = pe0_poison_q;
  assign pe1_hw_tx_launch_o = pe1_launch_q;
  assign pe1_spec_commit_o  = pe1_commit_q;
  assign pe1_spec_poison_o  = pe1_poison_q;

  // ---- Inter-Lane XFER Byte Mailboxes (1-cycle registered handoff) ----
  reg [7:0] mbox_data_q [0:3];
  reg [3:0] mbox_valid_q;
  reg [3:0] xtrig_q;

  assign xfer_rdy_o       = mbox_valid_q;
  assign pe0_xfer_rdata_o = {8'd0, mbox_data_q[0]};
  assign pe1_xfer_rdata_o = {8'd0, mbox_data_q[1]};
  assign pe2_xfer_rdata_o = {8'd0, mbox_data_q[2]};
  assign pe3_xfer_rdata_o = {8'd0, mbox_data_q[3]};
  assign xtrig_o          = xtrig_q;

  // ---- Inline 1-Cycle MitM Glitcher ----
  wire glitch_src_bit = glitch_in_ext ? uio_in_i[glitch_in_pin] : ui_in_i[glitch_in_pin];
  reg  glitch_src_d1_q;

  wire glitch_hit_0 = lane_glitch_fire_i[0] && ((glitch_src_lane == 3'd0) || glitch_src_lane[2]);
  wire glitch_hit_1 = lane_glitch_fire_i[1] && ((glitch_src_lane == 3'd1) || glitch_src_lane[2]);
  wire glitch_hit_2 = lane_glitch_fire_i[2] && ((glitch_src_lane == 3'd2) || glitch_src_lane[2]);
  wire glitch_hit_3 = lane_glitch_fire_i[3] && ((glitch_src_lane == 3'd3) || glitch_src_lane[2]);
  wire glitch_fire_any = glitch_en && (glitch_hit_0 || glitch_hit_1 || glitch_hit_2 || glitch_hit_3);

  wire [1:0] glitch_mode_lane = glitch_hit_0 ? pe0_glitch_mode_i
                              : glitch_hit_1 ? pe1_glitch_mode_i
                              : glitch_hit_2 ? pe2_glitch_mode_i
                              : glitch_hit_3 ? pe3_glitch_mode_i
                              : glitch_mode_def;
  wire [1:0] glitch_mode_eff  = (glitch_mode_lane != 2'd0) ? glitch_mode_lane : glitch_mode_def;

  // 1-cycle glitch pulse applied to delayed bypass bit
  reg glitch_out_bit;
  always @(*) begin
    if (glitch_fire_any) begin
      case (glitch_mode_eff)
        2'd1:    glitch_out_bit = 1'b0;              // FORCE_0
        2'd2:    glitch_out_bit = 1'b1;              // FORCE_1
        2'd3:    glitch_out_bit = ~glitch_src_d1_q;  // XOR_FLIP (16.67 ns bit flip!)
        default: glitch_out_bit = glitch_src_d1_q;
      endcase
    end else begin
      glitch_out_bit = glitch_src_d1_q;
    end
  end

  integer k;
  always @(posedge clk) begin
    if (!rst_n) begin
      global_ctrl_q   <= 16'd0;
      glitch_cfg_q    <= 6'd0;
      pin_map0_q      <= 16'd0;
      pin_map1_q      <= 16'd0;
      pe0_launch_q    <= 1'b0;
      pe0_commit_q    <= 1'b0;
      pe0_poison_q    <= 1'b0;
      pe1_launch_q    <= 1'b0;
      pe1_commit_q    <= 1'b0;
      pe1_poison_q    <= 1'b0;
      for (k = 0; k < 4; k = k + 1) begin
        mbox_data_q[k] <= 8'd0;
      end
      mbox_valid_q    <= 4'b0000;
      xtrig_q         <= 4'b0000;
      glitch_src_d1_q <= 1'b0;
    end else begin
      // 1-cycle inline bypass register (always updated cleanly)
      glitch_src_d1_q <= glitch_src_bit;

      // Single-cycle pulse defaults
      pe0_launch_q <= 1'b0;
      pe0_commit_q <= 1'b0;
      pe0_poison_q <= 1'b0;
      pe1_launch_q <= 1'b0;
      pe1_commit_q <= 1'b0;
      pe1_poison_q <= 1'b0;
      xtrig_q      <= 4'b0000;

      if (boot_mode_i) begin
        mbox_valid_q <= 4'b0000;
        if (cfg_wr_i) begin
          case (cfg_addr_i)
            4'h0: global_ctrl_q <= cfg_wdata_i;
            4'h1: glitch_cfg_q  <= cfg_wdata_i[5:0];
            4'h2: pin_map0_q    <= cfg_wdata_i;
            4'h3: pin_map1_q    <= cfg_wdata_i;
            default: begin end
          endcase
        end
      end else begin
        // ---- Heavy-to-Heavy Speculative Cut-Through Routing ----
        if (spec_dir == 2'd1) begin
          pe1_launch_q <= pe0_field_match_trig_i;
          pe1_commit_q <= pe0_spec_commit_i;
          pe1_poison_q <= pe0_spec_poison_i;
        end else if (spec_dir == 2'd2) begin
          pe0_launch_q <= pe1_field_match_trig_i;
          pe0_commit_q <= pe1_spec_commit_i;
          pe0_poison_q <= pe1_spec_poison_i;
        end

        // ---- Inter-Lane XFER Mailbox POP clears (PUSH below overrides same-cycle POP) ----
        if (pe0_xfer_req_i && pe0_xfer_op_i == 2'd1) mbox_valid_q[0] <= 1'b0;
        if (pe1_xfer_req_i && pe1_xfer_op_i == 2'd1) mbox_valid_q[1] <= 1'b0;
        if (pe2_xfer_req_i && pe2_xfer_op_i == 2'd1) mbox_valid_q[2] <= 1'b0;
        if (pe3_xfer_req_i && pe3_xfer_op_i == 2'd1) mbox_valid_q[3] <= 1'b0;

        // ---- Inter-Lane XFER Mailbox PUSH (1-cycle registered byte handoff) ----
        if (pe0_xfer_req_i && pe0_xfer_op_i == 2'd0) begin
          mbox_data_q[pe0_xfer_peer_i]  <= pe0_xfer_wdata_i[7:0];
          mbox_valid_q[pe0_xfer_peer_i] <= 1'b1;
        end
        if (pe1_xfer_req_i && pe1_xfer_op_i == 2'd0) begin
          mbox_data_q[pe1_xfer_peer_i]  <= pe1_xfer_wdata_i[7:0];
          mbox_valid_q[pe1_xfer_peer_i] <= 1'b1;
        end
        if (pe2_xfer_req_i && pe2_xfer_op_i == 2'd0) begin
          mbox_data_q[pe2_xfer_peer_i]  <= pe2_xfer_wdata_i[7:0];
          mbox_valid_q[pe2_xfer_peer_i] <= 1'b1;
        end
        if (pe3_xfer_req_i && pe3_xfer_op_i == 2'd0) begin
          mbox_data_q[pe3_xfer_peer_i]  <= pe3_xfer_wdata_i[7:0];
          mbox_valid_q[pe3_xfer_peer_i] <= 1'b1;
        end

        // ---- Inter-Lane XTRIG pulses (imm[0]=1 broadcasts to all 4 lanes) ----
        if (pe0_xfer_req_i && pe0_xfer_op_i == 2'd2) begin
          if (pe0_xfer_imm_i[0]) xtrig_q <= 4'b1111;
          else xtrig_q[pe0_xfer_peer_i] <= 1'b1;
        end
        if (pe1_xfer_req_i && pe1_xfer_op_i == 2'd2) begin
          if (pe1_xfer_imm_i[0]) xtrig_q <= 4'b1111;
          else xtrig_q[pe1_xfer_peer_i] <= 1'b1;
        end
        if (pe2_xfer_req_i && pe2_xfer_op_i == 2'd2) begin
          if (pe2_xfer_imm_i[0]) xtrig_q <= 4'b1111;
          else xtrig_q[pe2_xfer_peer_i] <= 1'b1;
        end
        if (pe3_xfer_req_i && pe3_xfer_op_i == 2'd2) begin
          if (pe3_xfer_imm_i[0]) xtrig_q <= 4'b1111;
          else xtrig_q[pe3_xfer_peer_i] <= 1'b1;
        end
      end
    end
  end

  // ---- Input Pin Fabric (clean low-area static slices) ----
  assign pe0_pin_in_o = {uio_in_i[5:0], ui_in_i[1:0]};
  assign pe1_pin_in_o = {uio_in_i[5:0], ui_in_i[3:2]};
  assign pe2_pin_in_o = {2'b00, uio_in_i[3:0], ui_in_i[5:4]};
  assign pe3_pin_in_o = {2'b00, uio_in_i[7:4], ui_in_i[5:4]};

  // Per-lane active-TX / OE indicator for jabber watchdog
  assign lane_tx_active_o = {
      (|pe3_pin_oe_i[3:0]),
      (|pe2_pin_oe_i[3:0]),
      (|pe1_pin_oe_i[3:0]),
      (|pe0_pin_oe_i[3:0])
  };

  // ---- Single-Owner Output Pin Fabric (mutual exclusion by construction) ----
  // Default static owner table when pin_remap_en == 0:
  //   uo[0..3] = PE0..PE3 pin[0]   |  uo[4..7] = PE0..PE3 pin[1]
  //   uio[1:0] = PE0 pin[3:2]      |  uio[3:2] = PE1 pin[3:2]
  //   uio[5:4] = PE2 pin[3:2]      |  uio[7:6] = PE3 pin[3:2]
  reg [7:0]  uo_raw;
  reg [7:0]  uio_out_raw;
  reg [7:0]  uio_oe_raw;
  reg [15:0] uo_owner;
  reg [15:0] uio_owner;

  wire [3:0] lane_out0 = {pe3_pin_out_i[0], pe2_pin_out_i[0], pe1_pin_out_i[0], pe0_pin_out_i[0]};
  wire [3:0] lane_out1 = {pe3_pin_out_i[1], pe2_pin_out_i[1], pe1_pin_out_i[1], pe0_pin_out_i[1]};
  wire [3:0] lane_out2 = {pe3_pin_out_i[2], pe2_pin_out_i[2], pe1_pin_out_i[2], pe0_pin_out_i[2]};
  wire [3:0] lane_oe2  = {pe3_pin_oe_i[2],  pe2_pin_oe_i[2],  pe1_pin_oe_i[2],  pe0_pin_oe_i[2]};

  integer p;
  reg [1:0] own;
  always @(*) begin
    own         = 2'd0;
    uo_raw      = 8'd0;
    uio_out_raw = 8'd0;
    uio_oe_raw  = 8'd0;
    if (!pin_remap_en) begin
      uo_raw      = {lane_out1, lane_out0};
      uo_owner    = {2'd3, 2'd2, 2'd1, 2'd0, 2'd3, 2'd2, 2'd1, 2'd0};
      uio_out_raw = {pe3_pin_out_i[3:2], pe2_pin_out_i[3:2], pe1_pin_out_i[3:2], pe0_pin_out_i[3:2]};
      uio_oe_raw  = {pe3_pin_oe_i[3:2],  pe2_pin_oe_i[3:2],  pe1_pin_oe_i[3:2],  pe0_pin_oe_i[3:2]};
      uio_owner   = {2'd3, 2'd3, 2'd2, 2'd2, 2'd1, 2'd1, 2'd0, 2'd0};
    end else begin
      uo_owner  = pin_map0_q;
      uio_owner = pin_map1_q;
      for (p = 0; p < 8; p = p + 1) begin
        own = pin_map0_q[2*p +: 2];
        uo_raw[p] = (p < 4) ? lane_out0[own] : lane_out1[own];
        own = pin_map1_q[2*p +: 2];
        uio_out_raw[p] = lane_out2[own];
        uio_oe_raw[p]  = lane_oe2[own];
      end
    end

    // Apply 1-cycle inline MitM glitcher bypass when enabled
    if (glitch_en) begin
      if (glitch_out_uio) begin
        uio_out_raw[glitch_out_pin] = glitch_out_bit;
        uio_oe_raw[glitch_out_pin]  = 1'b1;
      end else begin
        uo_raw[glitch_out_pin] = glitch_out_bit;
      end
    end
  end

  assign uo_raw_o      = uo_raw;
  assign uio_out_raw_o = uio_out_raw;
  assign uio_oe_raw_o  = uio_oe_raw;
  assign uo_owner_o    = uo_owner;
  assign uio_owner_o   = uio_owner;

  wire _unused = &{ui_in_i[7:6], global_ctrl_q[15],
                   pe0_pin_out_i[7:4], pe0_pin_oe_i[7:4],
                   pe1_pin_out_i[7:4], pe1_pin_oe_i[7:4],
                   pe2_pin_out_i[7:4], pe2_pin_oe_i[7:4],
                   pe3_pin_out_i[7:4], pe3_pin_oe_i[7:4],
                   pe0_xfer_wdata_i[15:8], pe1_xfer_wdata_i[15:8],
                   pe2_xfer_wdata_i[15:8], pe3_xfer_wdata_i[15:8],
                   pe0_xfer_imm_i[3:1], pe1_xfer_imm_i[3:1],
                   pe2_xfer_imm_i[3:1], pe3_xfer_imm_i[3:1], 1'b0};

endmodule
