/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Generic programmable symbol codec for WireCut v1.0 Heavy PHY.
//   codec_mode:
//     0: NRZ
//     1: NRZI (0 = toggle, 1 = hold — USB convention)
//     2: IEEE 802.3 Manchester (0 = H->L, 1 = L->H; half=0 first half, half=1 second half)
//     3: Differential Manchester (0 = transition at bit start, 1 = no start transition; always mid-bit transition)
//     4: 2-pin Differential NRZI (USB J/K/SE0; encoded identically to NRZI on single logical line)

module wire_tx_codec (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clear_i,     // Load idle state (1'b1 for NRZI/USB J)
    input  wire [2:0] mode_i,
    input  wire       step_i,      // Advance at half-bit boundary (or bit boundary for NRZ/NRZI)
    input  wire       half_i,      // 0 = first half of bit, 1 = second half of bit
    input  wire       bit_i,       // Logical bit to encode
    output wire       sym_o        // Encoded wire symbol (logical J=1, K=0 for diff NRZI)
);

  reg state_q;

  // Next level for NRZI / Diff-Manchester
  wire nrzi_next = bit_i ? state_q : (~state_q);
  wire dman_first = bit_i ? state_q : (~state_q);

  reg sym;
  always @(*) begin
    case (mode_i)
      3'd0:    sym = bit_i;                          // NRZ
      3'd1:    sym = nrzi_next;                      // NRZI (0=toggle, 1=hold)
      3'd2:    sym = half_i ? bit_i : (~bit_i);      // IEEE 802.3 Manchester (0=1->0, 1=0->1)
      3'd3:    sym = half_i ? (~dman_first) : dman_first; // Diff-Manchester
      3'd4:    sym = nrzi_next;                      // 2-pin Diff NRZI (J=1, K=0)
      default: sym = bit_i;
    endcase
  end

  assign sym_o = sym;

  always @(posedge clk) begin
    if (!rst_n || clear_i) begin
      state_q <= 1'b1;  // Idle J / high
    end else if (step_i) begin
      case (mode_i)
        3'd1, 3'd4: begin
          if (!half_i) begin
            state_q <= nrzi_next;
          end
        end
        3'd3: begin
          if (half_i) begin
            state_q <= ~dman_first;
          end
        end
        default: begin
          state_q <= sym;
        end
      endcase
    end
  end

endmodule


module wire_rx_codec (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       clear_i,     // Load idle state (1'b1 for NRZI/USB J)
    input  wire [2:0] mode_i,
    input  wire       step_i,      // Sample strobe (second half for Manchester/Diff-Man)
    input  wire       sym_i,       // Sampled wire symbol (in first half for Man, latched earlier)
    input  wire       prev_half_i, // First-half sample (for Manchester / Diff-Manchester)
    output wire       bit_o        // Decoded logical bit
);

  reg last_sym_q;

  reg decoded;
  always @(*) begin
    case (mode_i)
      3'd0:    decoded = sym_i;                           // NRZ
      3'd1:    decoded = (sym_i == last_sym_q);           // NRZI (same=1, change=0)
      3'd2:    decoded = sym_i;                           // IEEE 802.3 Man: second half IS bit value! (1->0 => 0, 0->1 => 1)
      3'd3:    decoded = (prev_half_i == last_sym_q);     // Diff-Man: no start transition = 1, transition = 0
      3'd4:    decoded = (sym_i == last_sym_q);           // 2-pin Diff NRZI
      default: decoded = sym_i;
    endcase
  end

  assign bit_o = decoded;

  always @(posedge clk) begin
    if (!rst_n || clear_i) begin
      last_sym_q <= 1'b1;  // Idle J / high
    end else if (step_i) begin
      last_sym_q <= sym_i;
    end
  end

endmodule
