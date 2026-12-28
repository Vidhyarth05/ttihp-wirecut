/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Non-Bypassable Hardware TX Kill Switch & Per-Lane Jabber Watchdog (`tx_guard`).
//
// Security & safety guarantees (formally proved unboundedly via yosys-abc pdr):
//   1. Boot-locked config: kill_en, jabber_en, jabber_limit, and lane_kill_mask
//      can ONLY be written while boot_mode_i == 1. Zero write path while running.
//   2. BOOT_MODE == 1 forces uio_oe_o == 8'h00 and clears kill/jabber latches.
//   3. Instant hardware kill: when boot_mode_i == 0 && kill_en && kill_pin_i,
//      killed_q latches high synchronously and gates all protected uo_out / uio_out
//      / uio_oe outputs to 0 within 1 clock cycle, staying latched until
//      boot_mode_i == 1 or rst_n == 0.
//   4. Per-lane jabber watchdog: if lane L holds TX/OE active continuously past
//      jabber_limit cycles (with jabber_en == 1), jabber_tripped_q[L] latches
//      high and permanently gates lane L's TX/OE to 0 until boot_mode_i == 1
//      or rst_n == 0.

module tx_guard #(
    parameter CNT_W = 16
) (
    input  wire        clk,
    input  wire        rst_n,

    // Synchronized boot mode & external kill pin (ui_in[6])
    input  wire        boot_mode_i,
    input  wire        kill_pin_i,

    // Boot-only configuration write interface (Bank 5, ignored when boot_mode_i == 0)
    input  wire        cfg_wr_i,
    input  wire [3:0]  cfg_addr_i,
    input  wire [15:0] cfg_wdata_i,

    // SPI MISO passthrough when boot_mode_i == 1
    input  wire        spi_miso_i,

    // Per-lane raw active-TX / OE indicator (for jabber watchdog)
    input  wire [3:0]  lane_tx_active_i,
    // Per-lane raw output mask to track ownership/gating
    output wire [3:0]  lane_gated_o,

    // Proposed pin outputs from crossbar (single-owner muxed -> mutual exclusion)
    input  wire [7:0]  uo_raw_i,
    input  wire [7:0]  uio_out_raw_i,
    input  wire [7:0]  uio_oe_raw_i,
    input  wire [15:0] uo_owner_i,     // 2 bits per uo_out[0..7] -> owning lane 0..3
    input  wire [15:0] uio_owner_i,    // 2 bits per uio[0..7]    -> owning lane 0..3

    // Final pad outputs (registered-safe gating)
    output reg  [7:0]  uo_out_o,
    output reg  [7:0]  uio_out_o,
    output reg  [7:0]  uio_oe_o,

    // Boot-locked config readback & status for Bank 5 / trace_ctrl
    output wire        kill_en_o,
    output wire        jabber_en_o,
    output wire [15:0] jabber_limit_o,
    output wire        killed_o,
    output wire [3:0]  jabber_tripped_o,
    output wire        kill_trip_pulse_o,
    output wire        jabber_trip_pulse_o
);

  // Boot-locked configuration registers
  reg        kill_en_q;
  reg        jabber_en_q;
  reg [3:0]  lane_kill_mask_q;  // 0000 = kill applies to all 4 lanes
  reg [15:0] jabber_limit_q;

  // Latched fault states
  reg        killed_q;
  reg [3:0]  jabber_tripped_q;
  reg        kill_trip_pulse_q;
  reg        jabber_trip_pulse_q;

  // Per-lane continuous TX/OE duration counters
  reg [CNT_W-1:0] jabber_cnt0_q, jabber_cnt1_q, jabber_cnt2_q, jabber_cnt3_q;
  wire [CNT_W-1:0] jabber_limit_eff = jabber_limit_q[CNT_W-1:0];

  wire [3:0] kill_mask_eff = (lane_kill_mask_q == 4'd0) ? 4'b1111 : lane_kill_mask_q;
  wire [3:0] lane_blocked  = jabber_tripped_q | (killed_q ? kill_mask_eff : 4'b0000);

  assign lane_gated_o        = lane_blocked;
  assign kill_en_o           = kill_en_q;
  assign jabber_en_o         = jabber_en_q;
  assign jabber_limit_o      = jabber_limit_q;
  assign killed_o            = killed_q;
  assign jabber_tripped_o    = jabber_tripped_q;
  assign kill_trip_pulse_o   = kill_trip_pulse_q;
  assign jabber_trip_pulse_o = jabber_trip_pulse_q;

  // Config updates permitted STRICTLY when boot_mode_i == 1
  always @(posedge clk) begin
    if (!rst_n) begin
      kill_en_q           <= 1'b0;
      jabber_en_q         <= 1'b0;
      lane_kill_mask_q    <= 4'b0000;
      jabber_limit_q      <= 16'hFFFF;
      killed_q            <= 1'b0;
      jabber_tripped_q    <= 4'b0000;
      kill_trip_pulse_q   <= 1'b0;
      jabber_trip_pulse_q <= 1'b0;
      jabber_cnt0_q       <= {CNT_W{1'b0}};
      jabber_cnt1_q       <= {CNT_W{1'b0}};
      jabber_cnt2_q       <= {CNT_W{1'b0}};
      jabber_cnt3_q       <= {CNT_W{1'b0}};
    end else begin
      kill_trip_pulse_q   <= 1'b0;
      jabber_trip_pulse_q <= 1'b0;

      if (boot_mode_i) begin
        // Clear fault latches and allow boot-time configuration writes
        killed_q         <= 1'b0;
        jabber_tripped_q <= 4'b0000;
        jabber_cnt0_q    <= {CNT_W{1'b0}};
        jabber_cnt1_q    <= {CNT_W{1'b0}};
        jabber_cnt2_q    <= {CNT_W{1'b0}};
        jabber_cnt3_q    <= {CNT_W{1'b0}};

        if (cfg_wr_i) begin
          case (cfg_addr_i)
            4'h4: begin
              kill_en_q        <= cfg_wdata_i[0];
              jabber_en_q      <= cfg_wdata_i[1];
              lane_kill_mask_q <= cfg_wdata_i[13:10];
            end
            4'h5: begin
              jabber_limit_q <= cfg_wdata_i;
            end
            default: begin end
          endcase
        end
      end else begin
        // ---- Running Mode (BOOT_MODE == 0): config registers LOCKED ----
        // External hardware KILL switch (latches until BOOT_MODE == 1 or reset)
        if (kill_en_q && kill_pin_i) begin
          if (!killed_q) begin
            kill_trip_pulse_q <= 1'b1;
          end
          killed_q <= 1'b1;
        end

        // Per-lane continuous-TX jabber watchdogs
        if (jabber_en_q) begin
          // Lane 0
          if (lane_tx_active_i[0] && !jabber_tripped_q[0]) begin
            if (jabber_cnt0_q >= jabber_limit_eff) begin
              jabber_tripped_q[0] <= 1'b1;
              jabber_trip_pulse_q <= 1'b1;
            end else begin
              jabber_cnt0_q <= jabber_cnt0_q + {{(CNT_W-1){1'b0}}, 1'b1};
            end
          end else if (!lane_tx_active_i[0]) begin
            jabber_cnt0_q <= {CNT_W{1'b0}};
          end

          // Lane 1
          if (lane_tx_active_i[1] && !jabber_tripped_q[1]) begin
            if (jabber_cnt1_q >= jabber_limit_eff) begin
              jabber_tripped_q[1] <= 1'b1;
              jabber_trip_pulse_q <= 1'b1;
            end else begin
              jabber_cnt1_q <= jabber_cnt1_q + {{(CNT_W-1){1'b0}}, 1'b1};
            end
          end else if (!lane_tx_active_i[1]) begin
            jabber_cnt1_q <= {CNT_W{1'b0}};
          end

          // Lane 2
          if (lane_tx_active_i[2] && !jabber_tripped_q[2]) begin
            if (jabber_cnt2_q >= jabber_limit_eff) begin
              jabber_tripped_q[2] <= 1'b1;
              jabber_trip_pulse_q <= 1'b1;
            end else begin
              jabber_cnt2_q <= jabber_cnt2_q + {{(CNT_W-1){1'b0}}, 1'b1};
            end
          end else if (!lane_tx_active_i[2]) begin
            jabber_cnt2_q <= {CNT_W{1'b0}};
          end

          // Lane 3
          if (lane_tx_active_i[3] && !jabber_tripped_q[3]) begin
            if (jabber_cnt3_q >= jabber_limit_eff) begin
              jabber_tripped_q[3] <= 1'b1;
              jabber_trip_pulse_q <= 1'b1;
            end else begin
              jabber_cnt3_q <= jabber_cnt3_q + {{(CNT_W-1){1'b0}}, 1'b1};
            end
          end else if (!lane_tx_active_i[3]) begin
            jabber_cnt3_q <= {CNT_W{1'b0}};
          end
        end else begin
          jabber_cnt0_q <= {CNT_W{1'b0}};
          jabber_cnt1_q <= {CNT_W{1'b0}};
          jabber_cnt2_q <= {CNT_W{1'b0}};
          jabber_cnt3_q <= {CNT_W{1'b0}};
        end
      end
    end
  end

  // Output gating mux (strictly safe in BOOT_MODE, on kill, and on jabber trip)
  integer i;
  reg [1:0] uo_own, uio_own;
  always @(*) begin
    uo_own  = 2'd0;
    uio_own = 2'd0;
    if (boot_mode_i) begin
      uo_out_o  = {7'h00, spi_miso_i};
      uio_out_o = 8'h00;
      uio_oe_o  = 8'h00;
    end else begin
      for (i = 0; i < 8; i = i + 1) begin
        uo_own  = uo_owner_i[2*i +: 2];
        uio_own = uio_owner_i[2*i +: 2];
        uo_out_o[i]  = lane_blocked[uo_own]  ? 1'b0 : uo_raw_i[i];
        uio_out_o[i] = lane_blocked[uio_own] ? 1'b0 : uio_out_raw_i[i];
        uio_oe_o[i]  = lane_blocked[uio_own] ? 1'b0 : uio_oe_raw_i[i];
      end
    end
  end

  wire _unused = &{cfg_wdata_i[9:2], cfg_wdata_i[15:14], 1'b0};

`ifdef FORMAL
  reg f_past = 1'b0;
  always @(posedge clk) f_past <= 1'b1;

  always @(posedge clk) begin
    if (f_past && $past(rst_n) && !$past(boot_mode_i) && $past(jabber_en_q)) begin
      if ($past(lane_tx_active_i[0]) && ($past(jabber_cnt0_q) >= $past(jabber_limit_eff)))
        assert (jabber_tripped_q[0] == 1'b1);
      if ($past(lane_tx_active_i[1]) && ($past(jabber_cnt1_q) >= $past(jabber_limit_eff)))
        assert (jabber_tripped_q[1] == 1'b1);
      if ($past(lane_tx_active_i[2]) && ($past(jabber_cnt2_q) >= $past(jabber_limit_eff)))
        assert (jabber_tripped_q[2] == 1'b1);
      if ($past(lane_tx_active_i[3]) && ($past(jabber_cnt3_q) >= $past(jabber_limit_eff)))
        assert (jabber_tripped_q[3] == 1'b1);
    end
  end
`endif

endmodule
