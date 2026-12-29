/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Phase 0 SPI Mode 0 (CPOL=0, CPHA=0) target bootloader for tt_um_vidhyarth05_wirecut.
//
// Active when ui_in[7] (boot_mode_i) is high after 2-FF synchronization to clk.
// Commands (MSB-first):
//   0x00 WHOAMI     : [0x00][0x57][0x43]
//   0x01 WRITE_SRAM : [0x01][bank 0..4][addr][data_hi][data_lo]
//   0x02 READ_SRAM  : [0x02][bank 0..4][addr][dummy][data_hi][data_lo]
//
// All SRAM macro input control/address/data/mask signals are driven directly
// from flip-flops inside this module.

module host_spi_loader (
    input  wire        clk,
    input  wire        rst_n,

    // Raw external pins (2-FF synchronized internally to clk)
    input  wire        boot_mode_i,
    input  wire        sclk_i,
    input  wire        cs_n_i,
    input  wire        mosi_i,
    output wire        miso_o,

    // Synchronized boot mode indicator & safe uio_oe gating
    output wire        boot_mode_sync_o,
    output wire [7:0]  uio_oe_o,

    // Registered outputs driving ALL 5 SRAM macro input pins directly
    output wire [4:0]  sram_men_o,
    output wire        sram_wen_o,
    output wire        sram_ren_o,
    output wire [7:0]  sram_addr_o,
    output wire [15:0] sram_din_o,
    output wire [15:0] sram_bm_o,

    // SRAM read data buses
    input  wire [15:0] sram_dout0_i,
    input  wire [15:0] sram_dout1_i,
    input  wire [15:0] sram_dout2_i,
    input  wire [15:0] sram_dout3_i,
    input  wire [15:0] sram_dout4_i,

    // Bank 5 boot-locked global config register interface (active only while boot_mode_sync==1)
    output wire        cfg_wr_o,
    output wire [3:0]  cfg_addr_o,
    output wire [15:0] cfg_wdata_o,
    input  wire [15:0] cfg_rdata_i
);

  // Command opcodes
  localparam [7:0] CMD_WHOAMI     = 8'h00;
  localparam [7:0] CMD_WRITE_SRAM = 8'h01;
  localparam [7:0] CMD_READ_SRAM  = 8'h02;

  localparam [15:0] WHOAMI_ID = 16'h5743;  // "WC"

  // FSM states
  localparam [3:0] ST_IDLE     = 4'd0;
  localparam [3:0] ST_WHOAMI   = 4'd1;
  localparam [3:0] ST_WR_BANK  = 4'd2;
  localparam [3:0] ST_WR_ADDR  = 4'd3;
  localparam [3:0] ST_WR_HI    = 4'd4;
  localparam [3:0] ST_WR_LO    = 4'd5;
  localparam [3:0] ST_RD_BANK  = 4'd6;
  localparam [3:0] ST_RD_ADDR  = 4'd7;
  localparam [3:0] ST_RD_DUMMY = 4'd8;
  localparam [3:0] ST_RD_TX    = 4'd9;
  localparam [3:0] ST_DONE     = 4'd10;

  // 2-FF synchronizers + edge history
  reg boot_mode_s1, boot_mode_s2;
  reg sclk_s1, sclk_s2, sclk_prev;
  reg cs_n_s1, cs_n_s2;
  reg mosi_s1, mosi_s2;

  wire boot_mode_sync = boot_mode_s2;
  wire sclk_sync      = sclk_s2;
  wire cs_n_sync      = cs_n_s2;
  wire mosi_sync      = mosi_s2;

  wire sclk_rise = sclk_sync && !sclk_prev;
  wire sclk_fall = !sclk_sync && sclk_prev;

  always @(posedge clk) begin
    if (!rst_n) begin
      boot_mode_s1 <= 1'b0;
      boot_mode_s2 <= 1'b0;
      sclk_s1      <= 1'b0;
      sclk_s2      <= 1'b0;
      sclk_prev    <= 1'b0;
      cs_n_s1      <= 1'b1;
      cs_n_s2      <= 1'b1;
      mosi_s1      <= 1'b0;
      mosi_s2      <= 1'b0;
    end else begin
      boot_mode_s1 <= boot_mode_i;
      boot_mode_s2 <= boot_mode_s1;
      sclk_s1      <= sclk_i;
      sclk_s2      <= sclk_s1;
      sclk_prev    <= sclk_s2;
      cs_n_s1      <= cs_n_i;
      cs_n_s2      <= cs_n_s1;
      mosi_s1      <= mosi_i;
      mosi_s2      <= mosi_s1;
    end
  end

  // SPI & SRAM control registers (all SRAM inputs driven straight from FFs)
  reg [3:0]  state;
  reg [2:0]  bit_cnt;
  reg [6:0]  rx_shift;
  reg [15:0] tx_shift;
  reg        tx_arm;
  reg        miso_q;

  reg [2:0]  bank_q;
  reg        bank_valid_q;
  reg [7:0]  addr_q;
  reg [7:0]  data_hi_q;

  reg [2:0]  rd_pipe;

  reg [4:0]  sram_men_q;
  reg        sram_wen_q;
  reg        sram_ren_q;
  reg [7:0]  sram_addr_q;
  reg [15:0] sram_din_q;
  reg [15:0] sram_bm_q;
  reg        cfg_wr_q;
  reg [3:0]  cfg_addr_q;
  reg [15:0] cfg_wdata_q;

  wire [7:0] rx_byte = {rx_shift, mosi_sync};

  // Selected SRAM / Bank 5 config read data mux
  reg [15:0] sram_dout_mux;
  always @(*) begin
    case (bank_q)
      3'd0:    sram_dout_mux = sram_dout0_i;
      3'd1:    sram_dout_mux = sram_dout1_i;
      3'd2:    sram_dout_mux = sram_dout2_i;
      3'd3:    sram_dout_mux = sram_dout3_i;
      3'd4:    sram_dout_mux = sram_dout4_i;
      3'd5:    sram_dout_mux = cfg_rdata_i;
      default: sram_dout_mux = 16'h0000;
    endcase
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      state        <= ST_IDLE;
      bit_cnt      <= 3'd0;
      rx_shift     <= 7'd0;
      tx_shift     <= 16'd0;
      tx_arm       <= 1'b0;
      miso_q       <= 1'b0;
      bank_q       <= 3'd0;
      bank_valid_q <= 1'b0;
      addr_q       <= 8'd0;
      data_hi_q    <= 8'd0;
      rd_pipe      <= 3'b000;
      sram_men_q   <= 5'b00000;
      sram_wen_q   <= 1'b0;
      sram_ren_q   <= 1'b0;
      sram_addr_q  <= 8'd0;
      sram_din_q   <= 16'd0;
      sram_bm_q    <= 16'd0;
      cfg_wr_q     <= 1'b0;
      cfg_addr_q   <= 4'd0;
      cfg_wdata_q  <= 16'd0;
    end else begin
      // Default: single-cycle SRAM and Bank-5 config write pulses
      sram_men_q <= 5'b00000;
      sram_wen_q <= 1'b0;
      sram_ren_q <= 1'b0;
      cfg_wr_q   <= 1'b0;

      // Read data capture pipeline:
      //   rd_pipe[0]: SRAM samples MEN/REN/ADDR on this edge
      //   rd_pipe[1]: local per-bank capture registers beside imem_pe0..3 sample A_DOUT
      //   rd_pipe[2]: isolated readback register bus is valid -> latch into tx_shift
      rd_pipe <= {rd_pipe[1:0], 1'b0};
      if (rd_pipe[2]) begin
        tx_shift <= bank_valid_q ? sram_dout_mux : 16'h0000;
      end

      if (!boot_mode_sync || cs_n_sync) begin
        // Immediately return to IDLE whenever BOOT_MODE drops or CS_N is high
        state        <= ST_IDLE;
        bit_cnt      <= 3'd0;
        rx_shift     <= 7'd0;
        tx_shift     <= 16'd0;
        tx_arm       <= 1'b0;
        miso_q       <= 1'b0;
        bank_valid_q <= 1'b0;
        rd_pipe      <= 3'b000;
      end else begin
        // SPI Mode 0: sample MOSI on rising edge of SCLK
        if (sclk_rise) begin
          rx_shift <= rx_byte[6:0];
          bit_cnt  <= bit_cnt + 3'd1;

          if (bit_cnt == 3'd7) begin
            case (state)
              ST_IDLE: begin
                case (rx_byte)
                  CMD_WHOAMI: begin
                    tx_shift <= WHOAMI_ID;
                    tx_arm   <= 1'b1;
                    state    <= ST_WHOAMI;
                  end
                  CMD_WRITE_SRAM: begin
                    state <= ST_WR_BANK;
                  end
                  CMD_READ_SRAM: begin
                    state <= ST_RD_BANK;
                  end
                  default: begin
                    state <= ST_DONE;
                  end
                endcase
              end

              ST_WR_BANK: begin
                bank_q       <= rx_byte[2:0];
                bank_valid_q <= (rx_byte <= 8'd5);
                state        <= ST_WR_ADDR;
              end

              ST_WR_ADDR: begin
                addr_q <= rx_byte;
                state  <= ST_WR_HI;
              end

              ST_WR_HI: begin
                data_hi_q <= rx_byte;
                state     <= ST_WR_LO;
              end

              ST_WR_LO: begin
                if (bank_valid_q) begin
                  if (bank_q <= 3'd4) begin
                    sram_men_q  <= (5'b00001 << bank_q);
                    sram_wen_q  <= 1'b1;
                    sram_ren_q  <= 1'b0;
                    sram_addr_q <= addr_q;
                    sram_din_q  <= {data_hi_q, rx_byte};
                    sram_bm_q   <= 16'hFFFF;
                  end else if (bank_q == 3'd5) begin
                    cfg_wr_q    <= 1'b1;
                    cfg_addr_q  <= addr_q[3:0];
                    cfg_wdata_q <= {data_hi_q, rx_byte};
                  end
                end
                state <= ST_DONE;
              end

              ST_RD_BANK: begin
                bank_q       <= rx_byte[2:0];
                bank_valid_q <= (rx_byte <= 8'd5);
                state        <= ST_RD_ADDR;
              end

              ST_RD_ADDR: begin
                addr_q     <= rx_byte;
                cfg_addr_q <= rx_byte[3:0];
                rd_pipe    <= 3'b001;
                if (bank_valid_q && (bank_q <= 3'd4)) begin
                  sram_men_q  <= (5'b00001 << bank_q);
                  sram_wen_q  <= 1'b0;
                  sram_ren_q  <= 1'b1;
                  sram_addr_q <= rx_byte;
                  sram_bm_q   <= 16'h0000;
                end
                state <= ST_RD_DUMMY;
              end

              ST_RD_DUMMY: begin
                tx_arm <= 1'b1;
                state  <= ST_RD_TX;
              end

              default: begin
                // Stay in ST_WHOAMI / ST_RD_TX / ST_DONE until CS_N rises
              end
            endcase
          end
        end

        // SPI Mode 0: launch next MISO bit on falling edge of SCLK
        if (sclk_fall) begin
          if (tx_arm || state == ST_WHOAMI || state == ST_RD_TX) begin
            miso_q   <= tx_shift[15];
            tx_shift <= {tx_shift[14:0], 1'b0};
            tx_arm   <= 1'b0;
          end else begin
            miso_q <= 1'b0;
          end
        end
      end
    end
  end

  assign miso_o           = miso_q;
  assign boot_mode_sync_o = boot_mode_sync;
  // Phase 0: uio is always input-only (forced 0 when boot_mode_sync is high)
  assign uio_oe_o         = boot_mode_sync ? 8'h00 : 8'h00;

  assign sram_men_o  = sram_men_q;
  assign sram_wen_o  = sram_wen_q;
  assign sram_ren_o  = sram_ren_q;
  assign sram_addr_o = sram_addr_q;
  assign sram_din_o  = sram_din_q;
  assign sram_bm_o   = sram_bm_q;
  assign cfg_wr_o    = cfg_wr_q;
  assign cfg_addr_o  = cfg_addr_q;
  assign cfg_wdata_o = cfg_wdata_q;

`ifdef FORMAL
  reg [2:0] f_valid = 3'b000;
  always @(posedge clk) begin
    f_valid <= {f_valid[1:0], 1'b1};
  end

  // Power-on reset at cycle 0; unconstrained thereafter
  always @(*) begin
    if (!f_valid[0]) begin
      assume (!rst_n);
    end
  end

  always @(posedge clk) begin
    // 1. uio_oe must be 0 whenever boot_mode_sync is 1
    if (boot_mode_sync_o) begin
      assert (uio_oe_o == 8'h00);
    end

    // 2. After power-on reset, bank enable is strictly one-hot-or-zero
    if (f_valid[0]) begin
      assert ((sram_men_o & (sram_men_o - 5'd1)) == 5'd0);

      // 3. No SRAM write (or enable) fires after reset low or boot_mode_sync low
      if (!$past(rst_n) || !$past(boot_mode_sync)) begin
        assert (sram_wen_o == 1'b0);
        assert (sram_men_o == 5'b00000);
      end
      if (sram_wen_o || (|sram_men_o)) begin
        assert ($past(rst_n));
        assert ($past(boot_mode_sync));
        assert ($past(!cs_n_sync));
      end

      // Inductive chain proving FSM returns to ST_IDLE within 3 cycles of CS_N rising:
      //   cycle t   : cs_n_i == 1
      //   cycle t+1 : cs_n_s1 == 1
      //   cycle t+2 : cs_n_s2 == 1
      //   cycle t+3 : state == ST_IDLE
      if ($past(cs_n_i)) begin
        assert (cs_n_s1 == 1'b1);
      end
      if ($past(cs_n_s1)) begin
        assert (cs_n_s2 == 1'b1);
      end
      if ($past(cs_n_s2)) begin
        assert (state == ST_IDLE);
      end
    end

    // Direct 2-cycle/3-cycle raw-input checks for BOOT_MODE==0 and CS_N rising
    if (f_valid[2]) begin
      if (!$past(boot_mode_i, 2)) begin
        assert (boot_mode_sync == 1'b0);
      end
      if (!$past(boot_mode_i, 3)) begin
        assert (sram_wen_o == 1'b0);
        assert (sram_men_o == 5'b00000);
      end
      if ($past(cs_n_i, 3)) begin
        assert (state == ST_IDLE);
      end
    end
  end
`endif

endmodule
