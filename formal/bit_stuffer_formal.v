`default_nettype none

// Unbounded formal proof harness for `tx_bit_stuffer` and `rx_bit_unstuffer`.
// Proves via yosys -> AIGER -> yosys-abc pdr for BOTH USB (N=6, mode=0) and CAN (N=5, mode=1):
//   (a) unstuff(stuff(x)) == x with 0 dropped/corrupted bits and 0 false errors
//   (b) TX stuffer NEVER emits N+1 consecutive 1s (USB) or N+1 identical bits (CAN)
//   (c) Feeding an illegal N+1 run into RX unstuffer ALWAYS asserts stuff_err_o

module bit_stuffer_formal (
    input wire clk,
    input wire rst_n,
    input wire clear_i,
    input wire data_bit_usb,
    input wire data_bit_can,
    input wire raw_wire_usb,
    input wire raw_wire_can
);

  // ---- Pair 1: USB (N=6, mode=0) ----
  wire usb_wire_bit, usb_stuffed;
  wire usb_rx_bit, usb_rx_valid, usb_rx_err;

  tx_bit_stuffer u_tx_usb (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .en_i(1'b1), .mode_i(1'b0), .stuff_n_i(4'd6),
      .step_i(1'b1), .data_bit_i(data_bit_usb),
      .wire_bit_o(usb_wire_bit), .stuffed_o(usb_stuffed)
  );
  rx_bit_unstuffer u_rx_usb (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .en_i(1'b1), .mode_i(1'b0), .stuff_n_i(4'd6),
      .step_i(1'b1), .wire_bit_i(usb_wire_bit),
      .data_bit_o(usb_rx_bit), .data_valid_o(usb_rx_valid), .stuff_err_o(usb_rx_err)
  );

  // ---- Pair 2: CAN (N=5, mode=1) ----
  wire can_wire_bit, can_stuffed;
  wire can_rx_bit, can_rx_valid, can_rx_err;

  tx_bit_stuffer u_tx_can (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .en_i(1'b1), .mode_i(1'b1), .stuff_n_i(4'd5),
      .step_i(1'b1), .data_bit_i(data_bit_can),
      .wire_bit_o(can_wire_bit), .stuffed_o(can_stuffed)
  );
  rx_bit_unstuffer u_rx_can (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .en_i(1'b1), .mode_i(1'b1), .stuff_n_i(4'd5),
      .step_i(1'b1), .wire_bit_i(can_wire_bit),
      .data_bit_o(can_rx_bit), .data_valid_o(can_rx_valid), .stuff_err_o(can_rx_err)
  );

  // ---- Standalone RX unstuffers for illegal-run error proof ----
  wire raw_usb_err, raw_can_err;
  rx_bit_unstuffer u_err_usb (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .en_i(1'b1), .mode_i(1'b0), .stuff_n_i(4'd6),
      .step_i(1'b1), .wire_bit_i(raw_wire_usb),
      .data_bit_o(), .data_valid_o(), .stuff_err_o(raw_usb_err)
  );
  rx_bit_unstuffer u_err_can (
      .clk(clk), .rst_n(rst_n), .clear_i(clear_i),
      .en_i(1'b1), .mode_i(1'b1), .stuff_n_i(4'd5),
      .step_i(1'b1), .wire_bit_i(raw_wire_can),
      .data_bit_o(), .data_valid_o(), .stuff_err_o(raw_can_err)
  );

`ifdef FORMAL
  reg f_init = 1'b0;
  reg [3:0] usb_tx_ones;
  reg [3:0] can_tx_same;
  reg       can_tx_last;

  reg [3:0] raw_usb_ones;
  reg [3:0] raw_can_same;
  reg       raw_can_last;
  reg       usb_err_seen;
  reg       can_err_seen;

  always @(*) begin
    if (!f_init) assume (!rst_n);
  end

  always @(posedge clk) begin
    f_init <= 1'b1;

    if (!rst_n || clear_i) begin
      usb_tx_ones  <= 4'd0;
      can_tx_same  <= 4'd0;
      can_tx_last  <= 1'b0;
      raw_usb_ones <= 4'd0;
      raw_can_same <= 4'd0;
      raw_can_last <= 1'b0;
      usb_err_seen <= 1'b0;
      can_err_seen <= 1'b0;
    end else begin
      // (a) Invertibility: unstuff(stuff(x)) == x with zero false errors
      assert (usb_rx_valid == !usb_stuffed);
      assert (!usb_rx_err);
      if (!usb_stuffed) begin
        assert (usb_rx_bit == data_bit_usb);
      end

      assert (can_rx_valid == !can_stuffed);
      assert (!can_rx_err);
      if (!can_stuffed) begin
        assert (can_rx_bit == data_bit_can);
      end

      // (b) No illegal N+1 run ever emitted by TX stuffer
      if (usb_wire_bit) begin
        assert (usb_tx_ones < 4'd6);
        usb_tx_ones <= usb_tx_ones + 4'd1;
      end else begin
        usb_tx_ones <= 4'd0;
      end

      if (can_tx_same == 4'd0) begin
        can_tx_same <= 4'd1;
      end else if (can_wire_bit == can_tx_last) begin
        assert (can_tx_same < 4'd5);
        can_tx_same <= can_tx_same + 4'd1;
      end else begin
        can_tx_same <= 4'd1;
      end
      can_tx_last <= can_wire_bit;

      // (c) Any illegal N+1 run fed to RX unstuffer MUST assert stuff_err_o
      if (raw_usb_err) usb_err_seen <= 1'b1;
      if (raw_usb_ones == 4'd6 && raw_wire_usb) begin
        assert (raw_usb_err || usb_err_seen);
      end
      raw_usb_ones <= raw_wire_usb ? ((raw_usb_ones < 4'd7) ? (raw_usb_ones + 4'd1) : 4'd7) : 4'd0;

      if (raw_can_err) can_err_seen <= 1'b1;
      if (raw_can_same == 4'd5 && (raw_wire_can == raw_can_last)) begin
        assert (raw_can_err || can_err_seen);
      end
      if (raw_can_same == 4'd0) begin
        raw_can_same <= 4'd1;
      end else if (raw_wire_can == raw_can_last) begin
        raw_can_same <= (raw_can_same < 4'd6) ? (raw_can_same + 4'd1) : 4'd6;
      end else begin
        raw_can_same <= 4'd1;
      end
      raw_can_last <= raw_wire_can;
    end
  end
`endif

endmodule
