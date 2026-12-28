/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Universal Bit-Serial CRC Engine (widths 5, 8, 15, 16, 32).
// Parameterized solely via CSRs: poly, init, residue, width, ref_in, ref_out, xor_out_en.
//
// Area-optimized:
//   - One-hot width decode (5, 8, 15, 16, 32) drives mask/msb/reversal directly.
//   - Single shared 32-bit static-wire reversal mux reused across poly reversal
//     (during reflected feed) and LFSR output/residue reversal.
//   - Masked XOR zero-compare saves 32 AND gates vs dual-masked equality.

module crc_engine (
    input  wire        clk,
    input  wire        rst_n,

    input  wire [5:0]  width_i,      // 5, 8, 15, 16, or 32
    input  wire        ref_in_i,
    input  wire        ref_out_i,
    input  wire        xor_out_en_i,
    input  wire [31:0] poly_i,
    input  wire [31:0] init_i,
    input  wire [31:0] residue_i,

    input  wire        rst_seed_i,   // Load init seed
    input  wire        feed_en_i,    // Feed 1 bit
    input  wire        feed_bit_i,

    output wire [31:0] raw_lfsr_o,
    output wire [31:0] crc_out_o,    // Finalized CRC (ref_out + xor_out applied)
    output wire        check_match_o // 1 when residue matches residue_i
);

  reg [31:0] lfsr_q;

  // Compact one-hot width decode (5=000101, 8=001000, 15=001111, 16=010000, 32=100000)
  wire w_32 = width_i[5];
  wire w_16 = !width_i[5] && width_i[4];
  wire w_15 = !width_i[5] && !width_i[4] && width_i[3] && width_i[2];
  wire w_8  = !width_i[5] && !width_i[4] && width_i[3] && !width_i[2];
  wire w_5  = !width_i[5] && !width_i[4] && !width_i[3];

  wire [31:0] wmask = {
    {16{w_32}},
    (w_16 | w_32),
    {7{!(w_5 | w_8)}},
    {3{!w_5}},
    5'b11111
  };

  wire msb_bit = w_5  ? lfsr_q[4]
               : w_8  ? lfsr_q[7]
               : w_15 ? lfsr_q[14]
               : w_16 ? lfsr_q[15]
               :        lfsr_q[31];

  // Single shared 32-bit static-wire bit reversal mux
  wire        rev_poly_sel = feed_en_i && ref_in_i;
  wire [31:0] rev_in = rev_poly_sel ? poly_i : lfsr_q;
  wire [31:0] rev32  = {
    rev_in[0],  rev_in[1],  rev_in[2],  rev_in[3],
    rev_in[4],  rev_in[5],  rev_in[6],  rev_in[7],
    rev_in[8],  rev_in[9],  rev_in[10], rev_in[11],
    rev_in[12], rev_in[13], rev_in[14], rev_in[15],
    rev_in[16], rev_in[17], rev_in[18], rev_in[19],
    rev_in[20], rev_in[21], rev_in[22], rev_in[23],
    rev_in[24], rev_in[25], rev_in[26], rev_in[27],
    rev_in[28], rev_in[29], rev_in[30], rev_in[31]
  };
  wire [31:0] rev_val = w_5  ? {27'd0, rev32[31:27]}
                      : w_8  ? {24'd0, rev32[31:24]}
                      : w_15 ? {17'd0, rev32[31:17]}
                      : w_16 ? {16'd0, rev32[31:16]}
                      :        rev32;

  // Shared LFSR shift / feedback XOR
  wire        fb        = (ref_in_i ? lfsr_q[0] : msb_bit) ^ feed_bit_i;
  wire [31:0] shift_val = ref_in_i ? {1'b0, lfsr_q[31:1]} : {lfsr_q[30:0], 1'b0};
  wire [31:0] poly_eff  = ref_in_i ? rev_val : poly_i;
  wire [31:0] next_lfsr = (shift_val ^ (fb ? poly_eff : 32'd0)) & wmask;

  always @(posedge clk) begin
    if (!rst_n) begin
      lfsr_q <= 32'd0;
    end else if (rst_seed_i) begin
      lfsr_q <= init_i & wmask;
    end else if (feed_en_i) begin
      lfsr_q <= next_lfsr;
    end
  end

  wire [31:0] oriented_out = (ref_in_i != ref_out_i) ? rev_val : lfsr_q;
  wire [31:0] final_crc    = (oriented_out ^ (xor_out_en_i ? wmask : 32'd0)) & wmask;
  wire [31:0] chk_val      = ref_out_i ? rev_val : lfsr_q;

  assign raw_lfsr_o    = lfsr_q;
  assign crc_out_o     = final_crc;
  assign check_match_o = (((chk_val ^ residue_i) & wmask) == 32'd0);

  wire _unused = &{width_i[1:0], 1'b0};

endmodule
