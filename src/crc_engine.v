/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Universal Bit-Serial CRC Engine (widths 5, 8, 15, 16, 32).
// Parameterized solely via CSRs: poly, init, residue, width, ref_in, ref_out, xor_out_en.
//
// Supports:
//   - USB CRC-5   (width=5,  poly=0x05,       init=0x1F,       ref=1/1, xor=1, residue=0x0C)
//   - USB CRC-16  (width=16, poly=0x8005,     init=0xFFFF,     ref=1/1, xor=1, residue=0x800D)
//   - CAN CRC-15  (width=15, poly=0x4599,     init=0x0000,     ref=0/0, xor=0, residue=0x0000)
//   - ETH CRC-32  (width=32, poly=0x04C11DB7, init=0xFFFFFFFF, ref=1/1, xor=1, residue=0xC704DD7B)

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

  function [31:0] bitrev_w;
    input [31:0] v;
    input [5:0]  w;
    integer i;
    reg [31:0] rev32;
    begin
      for (i = 0; i < 32; i = i + 1) begin
        rev32[i] = v[31 - i];
      end
      case (w)
        6'd5:    bitrev_w = {27'd0, rev32[31:27]};
        6'd8:    bitrev_w = {24'd0, rev32[31:24]};
        6'd15:   bitrev_w = {17'd0, rev32[31:17]};
        6'd16:   bitrev_w = {16'd0, rev32[31:16]};
        default: bitrev_w = rev32;
      endcase
    end
  endfunction

  reg [31:0] wmask;
  always @(*) begin
    case (width_i)
      6'd5:    wmask = 32'h0000_001F;
      6'd8:    wmask = 32'h0000_00FF;
      6'd15:   wmask = 32'h0000_7FFF;
      6'd16:   wmask = 32'h0000_FFFF;
      default: wmask = 32'hFFFF_FFFF;
    endcase
  end

  wire [31:0] rpoly = bitrev_w(poly_i, width_i);
  reg         msb_bit;
  always @(*) begin
    case (width_i)
      6'd5:    msb_bit = lfsr_q[4];
      6'd8:    msb_bit = lfsr_q[7];
      6'd15:   msb_bit = lfsr_q[14];
      6'd16:   msb_bit = lfsr_q[15];
      default: msb_bit = lfsr_q[31];
    endcase
  end

  wire fb_ref = lfsr_q[0] ^ feed_bit_i;
  wire fb_nrm = msb_bit ^ feed_bit_i;

  wire [31:0] next_ref = (lfsr_q >> 1) ^ (fb_ref ? rpoly : 32'd0);
  wire [31:0] next_nrm = ((lfsr_q << 1) ^ (fb_nrm ? poly_i : 32'd0)) & wmask;
  wire [31:0] next_lfsr = ref_in_i ? next_ref : next_nrm;

  always @(posedge clk) begin
    if (!rst_n) begin
      lfsr_q <= 32'd0;
    end else if (rst_seed_i) begin
      lfsr_q <= init_i & wmask;
    end else if (feed_en_i) begin
      lfsr_q <= next_lfsr;
    end
  end

  wire [31:0] oriented_out = (ref_in_i != ref_out_i) ? bitrev_w(lfsr_q, width_i) : lfsr_q;
  wire [31:0] final_crc    = (oriented_out ^ (xor_out_en_i ? wmask : 32'd0)) & wmask;

  // For residue check: compare bit-reversed raw LFSR when ref_out=1 so standard
  // datasheet residues (USB CRC-5: 0x0C, USB CRC-16: 0x800D, ETH CRC-32: 0xC704DD7B)
  // match directly, and raw LFSR when ref_out=0 (CAN CRC-15: 0x0000).
  wire [31:0] chk_val = ref_out_i ? bitrev_w(lfsr_q, width_i) : lfsr_q;

  assign raw_lfsr_o    = lfsr_q;
  assign crc_out_o     = final_crc;
  assign check_match_o = ((chk_val & wmask) == (residue_i & wmask));

endmodule
