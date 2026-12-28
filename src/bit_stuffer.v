/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Generic programmable bit-stuffer / unstuffer for WireCut v1.0 Heavy PHY.
//   stuff_mode = 0 (USB): after stuff_n consecutive 1s, insert/expect 0.
//   stuff_mode = 1 (CAN): after stuff_n consecutive identical bits, insert/expect ~bit.
//   stuff_n    = 0: bypass.
//
// Zero hardcoded protocol framing — parameterized solely by stuff_n and stuff_mode.

module tx_bit_stuffer (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clear_i,      // Reset run counter (start of frame)
    input  wire       en_i,         // Enable stuffing
    input  wire       mode_i,       // 0=USB (ones only), 1=CAN (identical bits)
    input  wire [3:0] stuff_n_i,    // Run threshold (0=bypass)
    input  wire       step_i,       // Advance 1 wire bit time
    input  wire       data_bit_i,   // Next unstuffed payload bit
    output wire       wire_bit_o,   // Bit to transmit on wire this cycle
    output wire       stuffed_o     // 1 when emitting a stuffed bit (caller holds shifter/CRC!)
);

  reg [3:0] run_cnt_q;
  reg       last_bit_q;

  wire bypass     = (!en_i) || (stuff_n_i == 4'd0);
  wire do_stuff   = (!bypass) && (run_cnt_q == stuff_n_i);
  wire stuff_val  = mode_i ? (~last_bit_q) : 1'b0;

  assign stuffed_o  = do_stuff;
  assign wire_bit_o = do_stuff ? stuff_val : data_bit_i;

  always @(posedge clk) begin
    if (!rst_n || clear_i) begin
      run_cnt_q  <= 4'd0;
      last_bit_q <= 1'b0;
    end else if (step_i) begin
      if (bypass) begin
        run_cnt_q  <= 4'd0;
        last_bit_q <= data_bit_i;
      end else if (do_stuff) begin
        // After emitting stuffed bit:
        //   USB: stuffed bit is 0 -> resets consecutive-ones count to 0.
        //   CAN: stuffed bit is ~last_bit_q -> starts a new run of length 1!
        last_bit_q <= stuff_val;
        run_cnt_q  <= mode_i ? 4'd1 : 4'd0;
      end else begin
        last_bit_q <= data_bit_i;
        if (!mode_i) begin
          // USB: count consecutive 1s
          run_cnt_q <= data_bit_i ? (run_cnt_q + 4'd1) : 4'd0;
        end else begin
          // CAN: count consecutive identical bits
          if (run_cnt_q == 4'd0) begin
            run_cnt_q <= 4'd1;
          end else if (data_bit_i == last_bit_q) begin
            run_cnt_q <= run_cnt_q + 4'd1;
          end else begin
            run_cnt_q <= 4'd1;
          end
        end
      end
    end
  end

endmodule


module rx_bit_unstuffer (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clear_i,      // Reset run counter (start of frame)
    input  wire       en_i,         // Enable unstuffing
    input  wire       mode_i,       // 0=USB (ones only), 1=CAN (identical bits)
    input  wire [3:0] stuff_n_i,    // Run threshold (0=bypass)
    input  wire       step_i,       // Sample 1 wire bit
    input  wire       wire_bit_i,   // Decoded wire bit
    output wire       data_bit_o,   // Output unstuffed bit
    output wire       data_valid_o, // 1 when wire_bit_i is real payload (not stuffed)
    output wire       stuff_err_o   // 1 when expected stuff bit had illegal polarity
);

  reg [3:0] run_cnt_q;
  reg       last_bit_q;

  wire bypass     = (!en_i) || (stuff_n_i == 4'd0);
  wire expect_stf = (!bypass) && (run_cnt_q == stuff_n_i);
  wire exp_val    = mode_i ? (~last_bit_q) : 1'b0;

  assign data_bit_o   = wire_bit_i;
  assign data_valid_o = step_i && (!expect_stf);
  assign stuff_err_o  = step_i && expect_stf && (wire_bit_i != exp_val);

  always @(posedge clk) begin
    if (!rst_n || clear_i) begin
      run_cnt_q  <= 4'd0;
      last_bit_q <= 1'b0;
    end else if (step_i) begin
      if (bypass) begin
        run_cnt_q  <= 4'd0;
        last_bit_q <= wire_bit_i;
      end else if (expect_stf) begin
        last_bit_q <= wire_bit_i;
        run_cnt_q  <= mode_i ? 4'd1 : 4'd0;
      end else begin
        last_bit_q <= wire_bit_i;
        if (!mode_i) begin
          run_cnt_q <= wire_bit_i ? (run_cnt_q + 4'd1) : 4'd0;
        end else begin
          if (run_cnt_q == 4'd0) begin
            run_cnt_q <= 4'd1;
          end else if (wire_bit_i == last_bit_q) begin
            run_cnt_q <= run_cnt_q + 4'd1;
          end else begin
            run_cnt_q <= 4'd1;
          end
        end
      end
    end
  end

endmodule
