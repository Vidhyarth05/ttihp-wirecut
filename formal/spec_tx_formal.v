`default_nettype none

// Unbounded formal proof harness for `spec_tx_ctrl`.
// Proves via yosys -> AIGER -> yosys-abc pdr:
//   (a) Whenever poison_i asserts during a speculative frame (or simultaneously
//       with commit_i), emitted CRC is ALWAYS poisoned (~valid_crc).
//   (b) Reaching crc_emit_i without an unambiguous commit ALWAYS fails closed
//       to poisoned CRC (never leaks an unvalidated valid CRC).
//   (c) Once poisoned_o == 1, a subsequent commit_i CANNOT clear poisoned_o
//       or assert committed_o before frame_start_i / frame_end_i.

module spec_tx_formal (
    input wire        clk,
    input wire        rst_n,
    input wire        spec_en_i,
    input wire        frame_start_i,
    input wire        frame_end_i,
    input wire        commit_i,
    input wire        poison_i,
    input wire        crc_emit_i,
    input wire [15:0] valid_crc_i
);

  wire committed_o, poisoned_o, poison_crc_o;

  spec_tx_ctrl dut (
      .clk          (clk),
      .rst_n        (rst_n),
      .spec_en_i    (spec_en_i),
      .frame_start_i(frame_start_i),
      .frame_end_i  (frame_end_i),
      .commit_i     (commit_i),
      .poison_i     (poison_i),
      .crc_emit_i   (crc_emit_i),
      .committed_o  (committed_o),
      .poisoned_o   (poisoned_o),
      .poison_crc_o (poison_crc_o)
  );

  wire [15:0] emitted_crc = poison_crc_o ? (~valid_crc_i) : valid_crc_i;

`ifdef FORMAL
  reg f_init = 1'b0;
  always @(*) begin
    if (!f_init) assume (!rst_n);
  end

  always @(posedge clk) begin
    f_init <= 1'b1;

    if (f_init && rst_n) begin
      // Never simultaneously committed and poisoned
      assert (!(committed_o && poisoned_o));

      // (a) Poison (or simultaneous commit+poison) at emit ALWAYS inverts CRC
      if (spec_en_i && crc_emit_i && (poison_i || poisoned_o || (commit_i && poison_i))) begin
        assert (poison_crc_o == 1'b1);
        assert (emitted_crc == ~valid_crc_i);
      end

      // (b) Fail-closed: emit without unambiguous commit ALWAYS poisons CRC
      if (spec_en_i && crc_emit_i && !committed_o && !(commit_i && !poison_i && !poisoned_o)) begin
        assert (poison_crc_o == 1'b1);
        assert (emitted_crc == ~valid_crc_i);
      end

      // (c) Sticky poison: once poisoned, later commit cannot clear poison before frame boundary
      if ($past(rst_n) && $past(spec_en_i) && !$past(frame_start_i) && !$past(frame_end_i)) begin
        if ($past(poisoned_o) || $past(poison_i)) begin
          assert (poisoned_o == 1'b1);
          assert (committed_o == 1'b0);
        end
        if ($past(poison_i && commit_i)) begin
          assert (poisoned_o == 1'b1);
          assert (committed_o == 1'b0);
        end
      end
    end
  end
`endif

endmodule
