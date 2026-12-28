`default_nettype none

// Unbounded formal proof harness for `tx_guard` (yosys -> AIGER -> yosys-abc pdr).
// Combined with `ifdef FORMAL jabber-counter assertions in src/tx_guard.v, proves:
//   (a) BOOT_MODE == 1 forces uio_oe == 8'h00 always and resets kill/jabber latches.
//   (b) While BOOT_MODE == 0, kill_en / jabber_en / jabber_limit can NEVER change.
//   (c) When kill_en && kill_pin asserts (with BOOT_MODE == 0), killed_o latches 1
//       within 1 cycle, gates all protected TX outputs & uio_oe to 0, and stays
//       latched until BOOT_MODE == 1 or rst_n == 0.
//   (d) When ANY lane stays active past jabber_limit (with jabber_en == 1),
//       jabber_tripped_o[L] latches 1 and gates all pins owned by lane L to 0
//       until BOOT_MODE == 1 or rst_n == 0.

module tx_guard_formal (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        boot_mode_i,
    input  wire        kill_pin_i,
    input  wire        cfg_wr_i,
    input  wire [3:0]  cfg_addr_i,
    input  wire [15:0] cfg_wdata_i,
    input  wire        spi_miso_i,
    input  wire [3:0]  lane_tx_active_i,
    input  wire [7:0]  uo_raw_i,
    input  wire [7:0]  uio_out_raw_i,
    input  wire [7:0]  uio_oe_raw_i,
    input  wire [15:0] uo_owner_i,
    input  wire [15:0] uio_owner_i
);

  wire [3:0]  lane_gated;
  wire [7:0]  uo_out, uio_out, uio_oe;
  wire        kill_en, jabber_en, killed, kill_trip_pulse, jabber_trip_pulse;
  wire [15:0] jabber_limit;
  wire [3:0]  jabber_tripped;

  tx_guard #(.CNT_W(4)) dut (
      .clk               (clk),
      .rst_n             (rst_n),
      .boot_mode_i       (boot_mode_i),
      .kill_pin_i        (kill_pin_i),
      .cfg_wr_i          (cfg_wr_i),
      .cfg_addr_i        (cfg_addr_i),
      .cfg_wdata_i       (cfg_wdata_i),
      .spi_miso_i        (spi_miso_i),
      .lane_tx_active_i  (lane_tx_active_i),
      .lane_gated_o      (lane_gated),
      .uo_raw_i          (uo_raw_i),
      .uio_out_raw_i     (uio_out_raw_i),
      .uio_oe_raw_i      (uio_oe_raw_i),
      .uo_owner_i        (uo_owner_i),
      .uio_owner_i       (uio_owner_i),
      .uo_out_o          (uo_out),
      .uio_out_o         (uio_out),
      .uio_oe_o          (uio_oe),
      .kill_en_o         (kill_en),
      .jabber_en_o       (jabber_en),
      .jabber_limit_o    (jabber_limit),
      .killed_o          (killed),
      .jabber_tripped_o  (jabber_tripped),
      .kill_trip_pulse_o (kill_trip_pulse),
      .jabber_trip_pulse_o(jabber_trip_pulse)
  );

  reg f_past_valid = 1'b0;
  always @(posedge clk) begin
    f_past_valid <= 1'b1;
  end

  always @(*) begin
    if (!f_past_valid) begin
      assume (!rst_n);
    end
  end

  integer i;
  always @(posedge clk) begin
    // (a) BOOT_MODE == 1 always forces uio_oe == 0, uio_out == 0, uo_out[7:1] == 0
    if (boot_mode_i) begin
      assert (uio_oe == 8'h00);
      assert (uio_out == 8'h00);
      assert (uo_out[7:1] == 7'h00);
    end

    if (f_past_valid) begin
      if (!$past(rst_n)) begin
        assert (killed == 1'b0);
        assert (jabber_tripped == 4'b0000);
        assert (kill_en == 1'b0);
        assert (jabber_en == 1'b0);
      end else if ($past(boot_mode_i)) begin
        // (a) BOOT_MODE == 1 resets kill/jabber latches
        assert (killed == 1'b0);
        assert (jabber_tripped == 4'b0000);
      end else begin
        // (b) Running mode (BOOT_MODE == 0): config registers strictly LOCKED
        assert (kill_en == $past(kill_en));
        assert (jabber_en == $past(jabber_en));
        assert (jabber_limit == $past(jabber_limit));

        // (c) Instant hardware kill latch & persistence until BOOT_MODE == 1 or reset
        if ($past(kill_en) && $past(kill_pin_i)) begin
          assert (killed == 1'b1);
        end
        if ($past(killed)) begin
          assert (killed == 1'b1);
        end

        // (d) Jabber trip persistence until BOOT_MODE == 1 or reset
        assert ((jabber_tripped & $past(jabber_tripped)) == $past(jabber_tripped));
      end
    end

    // Any blocked lane's owned pins are ALWAYS forced to 0
    if (!boot_mode_i) begin
      for (i = 0; i < 8; i = i + 1) begin
        if (lane_gated[uo_owner_i[2*i +: 2]]) begin
          assert (uo_out[i] == 1'b0);
        end
        if (lane_gated[uio_owner_i[2*i +: 2]]) begin
          assert (uio_out[i] == 1'b0);
          assert (uio_oe[i] == 1'b0);
        end
      end
    end
  end

endmodule
