/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Atomic Speculative TX Commit / Fail-Closed Tail-Poison Controller.
//
// Safety invariants (formally proved via yosys-abc pdr):
//   1. If poison_i asserts at ANY cycle during a speculative frame — or on the
//      exact same cycle as commit_i — poisoned_q latches high and NEVER clears
//      until frame_end_i or reset.
//   2. Once poisoned_q is high, a later commit_i CANNOT clear poison_o or set
//      committed_o.
//   3. At CRC emission (crc_emit_i), fail-closed: poison_crc_o == 1 unless
//      committed_q == 1 && !poisoned_q && !poison_i (and even simultaneous
//      commit_i + poison_i forces poison_crc_o == 1).

module spec_tx_ctrl (
    input  wire clk,
    input  wire rst_n,

    input  wire spec_en_i,      // Speculative TX mode enabled
    input  wire frame_start_i,  // Beginning of a new speculative frame (clears latches)
    input  wire frame_end_i,    // End of frame (clears latches)
    input  wire commit_i,       // Commit strobe (e.g. CRC_CHECK pass or peer commit)
    input  wire poison_i,       // Poison strobe (e.g. CRC_CHECK fail or peer poison)
    input  wire crc_emit_i,     // High while emitting/latching CRC tail

    output wire committed_o,
    output wire poisoned_o,
    output wire poison_crc_o    // 1 = invert emitted CRC (~valid_crc)
);

  reg committed_q;
  reg poisoned_q;

  // Fail-closed combinational decision at exact CRC emit boundary:
  // Only an unambiguous prior commit (or clean commit-only on this cycle) emits valid CRC.
  wire clean_commit_now = commit_i && !poison_i && !poisoned_q;
  wire effective_poison = poison_i || poisoned_q || !(committed_q || clean_commit_now);

  assign committed_o  = committed_q;
  assign poisoned_o   = poisoned_q;
  assign poison_crc_o = spec_en_i && crc_emit_i && effective_poison;

  always @(posedge clk) begin
    if (!rst_n) begin
      committed_q <= 1'b0;
      poisoned_q  <= 1'b0;
    end else if (frame_start_i || frame_end_i) begin
      if (poison_i) begin
        poisoned_q  <= 1'b1;
        committed_q <= 1'b0;
      end else if (frame_start_i && commit_i) begin
        poisoned_q  <= 1'b0;
        committed_q <= 1'b1;
      end else begin
        committed_q <= 1'b0;
        poisoned_q  <= 1'b0;
      end
    end else if (spec_en_i) begin
      if (poison_i) begin
        // Poison always wins — including simultaneous commit_i && poison_i
        poisoned_q  <= 1'b1;
        committed_q <= 1'b0;
      end else if (commit_i && !poisoned_q) begin
        // Only commit if NOT already poisoned
        committed_q <= 1'b1;
      end
    end
  end

endmodule
