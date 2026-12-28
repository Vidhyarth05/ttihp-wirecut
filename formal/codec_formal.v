`default_nettype none

// Unbounded formal proof harness for `wire_tx_codec` and `wire_rx_codec`.
// Proves rx_decode(tx_encode(x)) == x across ALL arbitrary bit sequences for:
//   - NRZI (mode 1)
//   - IEEE 802.3 Manchester (mode 2)
//   - Differential Manchester (mode 3)
//   - 2-pin Differential NRZI / USB (mode 4)

module codec_formal (
    input wire clk,
    input wire rst_n,
    input wire clear_i,
    input wire bit_nrzi,
    input wire bit_man,
    input wire bit_dman,
    input wire bit_usb
);

  // ---- NRZI (mode 1) ----
  wire sym_nrzi, dec_nrzi;
  wire_tx_codec u_tx_nrzi (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .mode_i(3'd1), .step_i(1'b1), .half_i(1'b0),
      .bit_i(bit_nrzi), .sym_o(sym_nrzi)
  );
  wire_rx_codec u_rx_nrzi (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .mode_i(3'd1), .step_i(1'b1),
      .sym_i(sym_nrzi), .prev_half_i(1'b0), .bit_o(dec_nrzi)
  );

  // ---- IEEE 802.3 Manchester (mode 2) ----
  wire sym_man_h0, sym_man_h1, dec_man;
  wire_tx_codec u_tx_man_h0 (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .mode_i(3'd2), .step_i(1'b0), .half_i(1'b0),
      .bit_i(bit_man), .sym_o(sym_man_h0)
  );
  wire_tx_codec u_tx_man_h1 (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .mode_i(3'd2), .step_i(1'b1), .half_i(1'b1),
      .bit_i(bit_man), .sym_o(sym_man_h1)
  );
  wire_rx_codec u_rx_man (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .mode_i(3'd2), .step_i(1'b1),
      .sym_i(sym_man_h1), .prev_half_i(sym_man_h0), .bit_o(dec_man)
  );

  // ---- Differential Manchester (mode 3, half-bit toggled) ----
  reg half_q;
  reg dman_bit_q;
  reg dman_h0_q;
  wire sym_dman, dec_dman;
  wire_tx_codec u_tx_dman (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .mode_i(3'd3), .step_i(1'b1), .half_i(half_q),
      .bit_i(half_q ? dman_bit_q : bit_dman), .sym_o(sym_dman)
  );
  wire_rx_codec u_rx_dman (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .mode_i(3'd3), .step_i(half_q),
      .sym_i(sym_dman), .prev_half_i(dman_h0_q), .bit_o(dec_dman)
  );

  // ---- 2-pin Diff NRZI / USB (mode 4) ----
  wire sym_usb, dec_usb;
  wire_tx_codec u_tx_usb (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .mode_i(3'd4), .step_i(1'b1), .half_i(1'b0),
      .bit_i(bit_usb), .sym_o(sym_usb)
  );
  wire_rx_codec u_rx_usb (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .mode_i(3'd4), .step_i(1'b1),
      .sym_i(sym_usb), .prev_half_i(1'b0), .bit_o(dec_usb)
  );

`ifdef FORMAL
  reg f_init = 1'b0;
  always @(*) begin
    if (!f_init) assume (!rst_n);
  end

  always @(posedge clk) begin
    f_init <= 1'b1;
    if (!rst_n || clear_i) begin
      half_q     <= 1'b0;
      dman_bit_q <= 1'b0;
      dman_h0_q  <= 1'b1;
    end else begin
      half_q <= ~half_q;
      if (!half_q) begin
        dman_bit_q <= bit_dman;
        dman_h0_q  <= sym_dman;
      end else begin
        assert (dec_dman == dman_bit_q);
        // Diff-Manchester MUST always transition at mid-bit
        assert (sym_dman == ~dman_h0_q);
      end

      assert (dec_nrzi == bit_nrzi);
      assert (dec_man == bit_man);
      assert (sym_man_h1 == ~sym_man_h0); // Guaranteed mid-bit transition
      assert (dec_usb == bit_usb);
    end
  end
`endif

endmodule
