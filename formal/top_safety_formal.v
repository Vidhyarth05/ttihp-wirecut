`default_nettype none

// Top-level safety formal wrapper for `tt_um_vidhyarth05_wirecut`.
// Top-level safety assertions live inside `ifdef FORMAL in src/project.v
// (compatible with yosys 0.33 without hierarchical identifiers).

module top_safety_formal (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] ui_in,
    input  wire [7:0] uio_in
);

  wire [7:0] uo_out, uio_out, uio_oe;

  tt_um_vidhyarth05_wirecut dut (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (1'b1),
      .clk    (clk),
      .rst_n  (rst_n)
  );

endmodule
