/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Phase 0 multi-SRAM flow proof for tt_um_vidhyarth05_wirecut (8x4, IHP SG13CMOS5L).
// Instantiates 5x RM_IHPSG13_1P_256x16_c2_bm_bist directly at the top level so
// instance names match MACROS and PDN_MACRO_CONNECTIONS in src/config.json.
//
// Pinout when BOOT_MODE (ui_in[7]) == 1:
//   ui_in[0]  : SPI_SCLK (Mode 0, 2-FF synced to clk)
//   ui_in[1]  : SPI_CS_N (active low, 2-FF synced to clk)
//   ui_in[2]  : SPI_MOSI (MSB-first, 2-FF synced to clk)
//   uo_out[0] : SPI_MISO (MSB-first)
//   uo_out[7:1] = 7'h00, uio_out = 8'h00, uio_oe = 8'h00

module tt_um_vidhyarth05_wirecut (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock (60 MHz target)
    input  wire       rst_n     // reset_n - low to reset
);

  wire        spi_miso;
  wire        boot_mode_sync;
  wire [7:0]  loader_uio_oe;

  // Registered SRAM signals driven straight from flip-flops in host_spi_loader
  wire [4:0]  sram_men;
  wire        sram_wen;
  wire        sram_ren;
  wire [7:0]  sram_addr;
  wire [15:0] sram_din;
  wire [15:0] sram_bm;

  wire [15:0] sram_dout0;
  wire [15:0] sram_dout1;
  wire [15:0] sram_dout2;
  wire [15:0] sram_dout3;
  wire [15:0] sram_dout4;

  host_spi_loader u_host_spi_loader (
      .clk             (clk),
      .rst_n           (rst_n),
      .boot_mode_i     (ui_in[7]),
      .sclk_i          (ui_in[0]),
      .cs_n_i          (ui_in[1]),
      .mosi_i          (ui_in[2]),
      .miso_o          (spi_miso),
      .boot_mode_sync_o(boot_mode_sync),
      .uio_oe_o        (loader_uio_oe),
      .sram_men_o      (sram_men),
      .sram_wen_o      (sram_wen),
      .sram_ren_o      (sram_ren),
      .sram_addr_o     (sram_addr),
      .sram_din_o      (sram_din),
      .sram_bm_o       (sram_bm),
      .sram_dout0_i    (sram_dout0),
      .sram_dout1_i    (sram_dout1),
      .sram_dout2_i    (sram_dout2),
      .sram_dout3_i    (sram_dout3),
      .sram_dout4_i    (sram_dout4)
  );

  // Bank 0: imem_pe0 (Column A, x = 408.00, y = 30.24, FS)
  RM_IHPSG13_1P_256x16_c2_bm_bist imem_pe0 (
      .A_CLK      (clk),
      .A_MEN      (sram_men[0]),
      .A_WEN      (sram_wen),
      .A_REN      (sram_ren),
      .A_ADDR     (sram_addr),
      .A_DIN      (sram_din),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_dout0),
      .A_BM       (sram_bm),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // Bank 1: imem_pe1 (Column A, x = 408.00, y = 291.06, FS)
  RM_IHPSG13_1P_256x16_c2_bm_bist imem_pe1 (
      .A_CLK      (clk),
      .A_MEN      (sram_men[1]),
      .A_WEN      (sram_wen),
      .A_REN      (sram_ren),
      .A_ADDR     (sram_addr),
      .A_DIN      (sram_din),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_dout1),
      .A_BM       (sram_bm),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // Bank 2: imem_pe2 (Column B, x = 1352.16, y = 30.24, FS)
  RM_IHPSG13_1P_256x16_c2_bm_bist imem_pe2 (
      .A_CLK      (clk),
      .A_MEN      (sram_men[2]),
      .A_WEN      (sram_wen),
      .A_REN      (sram_ren),
      .A_ADDR     (sram_addr),
      .A_DIN      (sram_din),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_dout2),
      .A_BM       (sram_bm),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // Bank 3: imem_pe3 (Column B, x = 1352.16, y = 551.88, N)
  RM_IHPSG13_1P_256x16_c2_bm_bist imem_pe3 (
      .A_CLK      (clk),
      .A_MEN      (sram_men[3]),
      .A_WEN      (sram_wen),
      .A_REN      (sram_ren),
      .A_ADDR     (sram_addr),
      .A_DIN      (sram_din),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_dout3),
      .A_BM       (sram_bm),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // Bank 4: trace_sram0 (Column A, x = 408.00, y = 551.88, N — X-aligned to imem_pe0/pe1)
  RM_IHPSG13_1P_256x16_c2_bm_bist trace_sram0 (
      .A_CLK      (clk),
      .A_MEN      (sram_men[4]),
      .A_WEN      (sram_wen),
      .A_REN      (sram_ren),
      .A_ADDR     (sram_addr),
      .A_DIN      (sram_din),
      .A_DLY      (1'b1),
      .A_DOUT     (sram_dout4),
      .A_BM       (sram_bm),
      .A_BIST_CLK (1'b0),
      .A_BIST_EN  (1'b0),
      .A_BIST_MEN (1'b0),
      .A_BIST_WEN (1'b0),
      .A_BIST_REN (1'b0),
      .A_BIST_ADDR(8'd0),
      .A_BIST_DIN (16'd0),
      .A_BIST_BM  (16'd0)
  );

  // Output mux: while BOOT_MODE == 1, force uio_oe = 0, uio_out = 0, uo_out[7:1] = 0
  assign uo_out  = boot_mode_sync ? {7'h00, spi_miso} : 8'h00;
  assign uio_out = boot_mode_sync ? 8'h00 : 8'h00;
  assign uio_oe  = boot_mode_sync ? 8'h00 : loader_uio_oe;

  // Tie off unused inputs to avoid linter warnings
  wire _unused = &{ena, ui_in[6:3], uio_in, 1'b0};

endmodule
