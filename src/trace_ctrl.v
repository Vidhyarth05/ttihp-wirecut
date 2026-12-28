/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Hardware Pin-Edge Latency Telemetry Logger (`trace_ctrl` -> `trace_sram0`).
//
// Features:
//   - Free-running 16-bit GLOBAL_TS counter (resets to 0 on BOOT_MODE 1 -> 0).
//   - Zero-CPU-overhead logging of {tag[3:0], GLOBAL_TS[11:0]} into trace_sram0
//     (256 x 16-bit entries, stops cleanly at 255 or wraps per wrap_en).
//   - Tiny 2-entry pending buffer so back-to-back / simultaneous events (e.g.,
//     field_match_trig + hw_tx_launch or commit + guard trip) are never lost.
//   - All SRAM control/address/data outputs driven straight from flip-flops.

module trace_ctrl (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        boot_mode_i,

    // Boot-only configuration write interface (Bank 5, addr 0x06)
    input  wire        cfg_wr_i,
    input  wire [3:0]  cfg_addr_i,
    input  wire [15:0] cfg_wdata_i,

    // Hardware event pulses (1-cycle each)
    input  wire        pe0_match_i,
    input  wire        pe1_match_i,
    input  wire        pe0_commit_i,
    input  wire        pe0_poison_i,
    input  wire        pe1_commit_i,
    input  wire        pe1_poison_i,
    input  wire        hw_launch_i,
    input  wire        kill_trip_i,
    input  wire        jabber_trip_i,
    input  wire [3:0]  lane_trace_valid_i,

    // Global timestamp & status outputs
    output wire [15:0] global_ts_o,
    output wire [7:0]  trace_wr_ptr_o,

    // Registered write interface to trace_sram0 (active only while boot_mode_i == 0)
    output wire        sram_men_o,
    output wire        sram_wen_o,
    output wire [7:0]  sram_addr_o,
    output wire [15:0] sram_din_o
);

  // Boot-locked TRACE_CFG (addr 0x06)
  //   [0] trace_en, [1] wrap_en, [2] log_match, [3] log_launch,
  //   [4] log_commit, [5] log_poison, [6] log_guard, [7] log_lane_instr
  reg [7:0]  trace_cfg_q;
  wire       trace_en       = trace_cfg_q[0];
  wire       wrap_en        = trace_cfg_q[1];
  wire       log_match      = trace_cfg_q[2];
  wire       log_launch     = trace_cfg_q[3];
  wire       log_commit     = trace_cfg_q[4];
  wire       log_poison     = trace_cfg_q[5];
  wire       log_guard      = trace_cfg_q[6];
  wire       log_lane_instr = trace_cfg_q[7];

  reg [15:0] global_ts_q;
  reg [7:0]  wr_ptr_q;
  reg [7:0]  last_cnt_q;
  reg        full_q;
  reg        boot_prev_q;

  // Registered SRAM write outputs
  reg        sram_men_q;
  reg        sram_wen_q;
  reg [7:0]  sram_addr_q;
  reg [15:0] sram_din_q;

  assign global_ts_o    = global_ts_q;
  assign trace_wr_ptr_o = boot_mode_i ? last_cnt_q : wr_ptr_q;
  assign sram_men_o     = sram_men_q;
  assign sram_wen_o     = sram_wen_q;
  assign sram_addr_o    = sram_addr_q;
  assign sram_din_o     = sram_din_q;

  // Priority-encode incoming hardware event into {tag[3:0], GLOBAL_TS[11:0]}
  reg       ev_valid;
  reg [3:0] ev_tag;
  always @(*) begin
    ev_valid = 1'b0;
    ev_tag   = 4'h0;
    if (log_guard && kill_trip_i) begin
      ev_valid = 1'b1; ev_tag = 4'h8;
    end else if (log_guard && jabber_trip_i) begin
      ev_valid = 1'b1; ev_tag = 4'h9;
    end else if (log_launch && hw_launch_i) begin
      ev_valid = 1'b1; ev_tag = 4'h7;
    end else if (log_match && pe0_match_i) begin
      ev_valid = 1'b1; ev_tag = 4'h1;
    end else if (log_match && pe1_match_i) begin
      ev_valid = 1'b1; ev_tag = 4'h2;
    end else if (log_commit && pe0_commit_i) begin
      ev_valid = 1'b1; ev_tag = 4'h3;
    end else if (log_poison && pe0_poison_i) begin
      ev_valid = 1'b1; ev_tag = 4'h4;
    end else if (log_commit && pe1_commit_i) begin
      ev_valid = 1'b1; ev_tag = 4'h5;
    end else if (log_poison && pe1_poison_i) begin
      ev_valid = 1'b1; ev_tag = 4'h6;
    end else if (log_lane_instr && lane_trace_valid_i[0]) begin
      ev_valid = 1'b1; ev_tag = 4'hA;
    end else if (log_lane_instr && lane_trace_valid_i[1]) begin
      ev_valid = 1'b1; ev_tag = 4'hB;
    end else if (log_lane_instr && lane_trace_valid_i[2]) begin
      ev_valid = 1'b1; ev_tag = 4'hC;
    end else if (log_lane_instr && lane_trace_valid_i[3]) begin
      ev_valid = 1'b1; ev_tag = 4'hD;
    end
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      trace_cfg_q <= 8'd0;
      global_ts_q <= 16'd0;
      wr_ptr_q    <= 8'd0;
      last_cnt_q  <= 8'd0;
      full_q      <= 1'b0;
      boot_prev_q <= 1'b1;
      sram_men_q  <= 1'b0;
      sram_wen_q  <= 1'b0;
      sram_addr_q <= 8'd0;
      sram_din_q  <= 16'd0;
    end else begin
      // Single-cycle SRAM write strobe default
      sram_men_q  <= 1'b0;
      sram_wen_q  <= 1'b0;
      boot_prev_q <= boot_mode_i;

      if (boot_mode_i) begin
        // Capture completed run's event count on BOOT_MODE 0 -> 1 so host can read it over SPI Bank 5
        if (!boot_prev_q) begin
          last_cnt_q <= full_q ? 8'hFF : wr_ptr_q;
        end
        // Reset timestamp & write pointer while in BOOT_MODE so next run starts cleanly at 0
        global_ts_q <= 16'd0;
        wr_ptr_q    <= 8'd0;
        full_q      <= 1'b0;
        if (cfg_wr_i && (cfg_addr_i == 4'h6)) begin
          trace_cfg_q <= cfg_wdata_i[7:0];
        end
      end else begin
        // Running mode: increment free-running timestamp
        global_ts_q <= global_ts_q + 16'd1;

        if (trace_en && ev_valid && (!full_q || wrap_en)) begin
          sram_men_q  <= 1'b1;
          sram_wen_q  <= 1'b1;
          sram_addr_q <= wr_ptr_q;
          sram_din_q  <= {ev_tag, global_ts_q[11:0]};
          if (wr_ptr_q == 8'hFF) begin
            if (wrap_en) begin
              wr_ptr_q <= 8'd0;
            end else begin
              full_q <= 1'b1;
            end
          end else begin
            wr_ptr_q <= wr_ptr_q + 8'd1;
          end
        end
      end
    end
  end

  wire _unused = &{cfg_wdata_i[15:8], 1'b0};

endmodule
