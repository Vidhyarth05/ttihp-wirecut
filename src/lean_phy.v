/*
 * Copyright (c) 2026 Vidhyarth05
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// WireCut v1.0 Lean PHY (`lean_phy`)
//
// Features:
//   - 16-bit CLK_DIV bit-tick generator
//   - 4-entry TX & RX micro-FIFOs (16-bit data)
//   - MSB/LSB shift engines (1..16 bits)
//   - Rising/falling edge detectors on 2-FF synchronized pin_in[1:0]
//   - Open-drain OE control for I2C (pin_mode == 2'b11)
//
// PHY_CFG (CSR 0x02):
//   [0]   CPOL       (SPI clock idle polarity)
//   [1]   CPHA       (SPI phase: 0=sample leading, 1=shift leading)
//   [2]   LSB_FIRST  (0=MSB-first default for SPI, 1=LSB-first)
//   [3]   OPEN_DRAIN (1=open-drain pin[1:0] override in Direct mode)
//   [5:4] PIN_MODE   (00=Direct, 01=SPI Master, 10=UART, 11=I2C Open-Drain)
//   [6]   LOOPBACK   (1=internal RX loopback from TX)
//   [7]   RX_EN      (1=enable UART RX start-bit detector)

module lean_phy (
    input  wire        clk,
    input  wire        rst_n,

    input  wire [15:0] clk_div_i,
    input  wire [15:0] phy_cfg_i,

    // Core GPIO / pin commands
    input  wire [7:0]  core_pin_out_i,
    input  wire [7:0]  core_pin_oe_i,

    // Physical pads
    input  wire [7:0]  pin_in_i,
    output reg  [7:0]  pin_out_o,
    output reg  [7:0]  pin_oe_o,
    output wire [7:0]  pin_in_sync_o,

    // TX micro-FIFO interface from pe_core
    input  wire        tx_push_i,
    input  wire [15:0] tx_data_i,
    input  wire [3:0]  tx_nbits_i,
    input  wire [3:0]  tx_flg_i,
    input  wire [1:0]  tx_mode_i,
    output wire        tx_rdy_o,
    output wire        tx_busy_o,
    output wire [3:0]  tx_cnt_o,

    // RX micro-FIFO interface to pe_core
    input  wire        rx_pop_i,
    input  wire        rx_ctrl_i,
    input  wire [3:0]  rx_nbits_i,
    input  wire [3:0]  rx_flg_i,
    output wire        rx_rdy_o,
    output wire        rx_busy_o,
    output wire [3:0]  rx_cnt_o,
    output wire [15:0] rx_head_o,

    // Event pulses to pe_core ([2]EDGE_R, [3]EDGE_F, [5]OOB_ERR)
    output wire [7:0]  ev_pulse_o
);

  wire       cpol       = phy_cfg_i[0];
  wire       cpha       = phy_cfg_i[1];
  wire       lsb_first  = phy_cfg_i[2];
  wire       open_drain = phy_cfg_i[3];
  wire [1:0] pin_mode   = phy_cfg_i[5:4];
  wire       loopback   = phy_cfg_i[6];
  wire       rx_en      = phy_cfg_i[7];

  localparam [1:0] MODE_SPI  = 2'b01;
  localparam [1:0] MODE_UART = 2'b10;
  localparam [1:0] MODE_I2C  = 2'b11;

  // 2-FF input synchronizer + edge detectors
  reg [7:0] pin_s1_q, pin_s2_q;
  reg [1:0] pin_prev_q;

  always @(posedge clk) begin
    if (!rst_n) begin
      pin_s1_q   <= 8'hFF;
      pin_s2_q   <= 8'hFF;
      pin_prev_q <= 2'b11;
    end else begin
      pin_s1_q   <= pin_in_i;
      pin_s2_q   <= pin_s1_q;
      pin_prev_q <= pin_s2_q[1:0];
    end
  end

  assign pin_in_sync_o = pin_s2_q;

  wire edge_r = (pin_s2_q[0] && !pin_prev_q[0]) || (pin_s2_q[1] && !pin_prev_q[1]);
  wire edge_f = (!pin_s2_q[0] && pin_prev_q[0]) || (!pin_s2_q[1] && pin_prev_q[1]);

  // 4-entry TX micro-FIFO
  reg [15:0] tx_fifo_data0_q, tx_fifo_data1_q, tx_fifo_data2_q, tx_fifo_data3_q;
  reg [3:0]  tx_fifo_nb0_q, tx_fifo_nb1_q, tx_fifo_nb2_q, tx_fifo_nb3_q;
  reg        tx_fifo_msb0_q, tx_fifo_msb1_q, tx_fifo_msb2_q, tx_fifo_msb3_q;
  reg [1:0]  tx_wr_ptr_q, tx_rd_ptr_q;
  reg [2:0]  tx_cnt_q;

  // 4-entry RX micro-FIFO
  reg [15:0] rx_fifo_data0_q, rx_fifo_data1_q, rx_fifo_data2_q, rx_fifo_data3_q;
  reg [1:0]  rx_wr_ptr_q, rx_rd_ptr_q;
  reg [2:0]  rx_cnt_q;

  // Head muxes
  reg [15:0] tx_head_data;
  reg [3:0]  tx_head_nb;
  reg        tx_head_msb;
  always @(*) begin
    case (tx_rd_ptr_q)
      2'd0: begin tx_head_data = tx_fifo_data0_q; tx_head_nb = tx_fifo_nb0_q; tx_head_msb = tx_fifo_msb0_q; end
      2'd1: begin tx_head_data = tx_fifo_data1_q; tx_head_nb = tx_fifo_nb1_q; tx_head_msb = tx_fifo_msb1_q; end
      2'd2: begin tx_head_data = tx_fifo_data2_q; tx_head_nb = tx_fifo_nb2_q; tx_head_msb = tx_fifo_msb2_q; end
      2'd3: begin tx_head_data = tx_fifo_data3_q; tx_head_nb = tx_fifo_nb3_q; tx_head_msb = tx_fifo_msb3_q; end
    endcase
  end

  reg [15:0] rx_head_data;
  always @(*) begin
    case (rx_rd_ptr_q)
      2'd0: rx_head_data = rx_fifo_data0_q;
      2'd1: rx_head_data = rx_fifo_data1_q;
      2'd2: rx_head_data = rx_fifo_data2_q;
      2'd3: rx_head_data = rx_fifo_data3_q;
    endcase
  end

  assign tx_rdy_o  = (tx_cnt_q < 3'd4);
  assign tx_cnt_o  = {1'b0, tx_cnt_q};
  assign rx_rdy_o  = (rx_cnt_q != 3'd0);
  assign rx_cnt_o  = {1'b0, rx_cnt_q};
  assign rx_head_o = rx_head_data;

  // TX / SPI shift engine state
  localparam [1:0] TX_IDLE  = 2'd0;
  localparam [1:0] TX_START = 2'd1;
  localparam [1:0] TX_DATA  = 2'd2;
  localparam [1:0] TX_STOP  = 2'd3;

  reg [1:0]  tx_state_q;
  reg [15:0] tx_div_q;
  reg [15:0] tx_shift_q;
  reg [15:0] spi_rx_shift_q;
  reg [4:0]  tx_bits_rem_q;
  reg [3:0]  tx_nb_idx_q;
  reg        tx_msb_q;
  reg        tx_out_q;
  reg        spi_sclk_q;
  reg        spi_half_q;  // 0 = before leading edge, 1 = before trailing edge

  // UART RX shift engine state
  localparam [1:0] URX_IDLE  = 2'd0;
  localparam [1:0] URX_START = 2'd1;
  localparam [1:0] URX_DATA  = 2'd2;
  localparam [1:0] URX_STOP  = 2'd3;

  reg [1:0]  urx_state_q;
  reg [15:0] urx_div_q;
  reg [15:0] urx_shift_q;
  reg [4:0]  urx_bit_idx_q;
  reg [3:0]  urx_nbits_q;
  reg        urx_msb_q;
  reg        uart_rx_prev_q;
  reg        oob_err_q;

  assign tx_busy_o  = (tx_state_q != TX_IDLE);
  assign rx_busy_o  = (urx_state_q != URX_IDLE);
  assign ev_pulse_o = {2'b00, oob_err_q, 1'b0, edge_f, edge_r, 2'b00};

  wire tx_accept   = tx_push_i && (tx_cnt_q < 3'd4);
  wire tx_pop_now  = (tx_state_q == TX_IDLE) && (tx_cnt_q != 3'd0);
  wire rx_flush    = rx_ctrl_i && rx_nbits_i[0];
  wire rx_pop_now  = rx_pop_i && (rx_cnt_q != 3'd0) && !rx_flush;

  wire uart_rx_in  = loopback ? tx_out_q : pin_s2_q[1];
  wire spi_miso_in = loopback ? tx_out_q : pin_s2_q[2];

  // Shared 16-bit right shifter across SPI RX and UART RX (mutually exclusive modes)
  wire        tx_push_msb = (pin_mode == MODE_SPI) ? !lsb_first : tx_flg_i[0];
  wire [15:0] tx_aligned  = tx_head_msb ? (tx_head_data << (4'd15 - tx_head_nb)) : tx_head_data;

  // Combinational RX FIFO push decode (avoids blocking assignments in clocked block)
  wire spi_rx_done = (tx_state_q != TX_IDLE) && (tx_div_q == 16'd0)
                  && (pin_mode == MODE_SPI) && spi_half_q && (tx_bits_rem_q == 5'd1);
  wire urx_done    = (pin_mode == MODE_UART) && rx_en && (urx_state_q == URX_STOP) && (urx_div_q == 16'd0);

  wire [15:0] spi_rx_pre = cpha ? (tx_msb_q ? {spi_rx_shift_q[14:0], spi_miso_in}
                                            : {spi_miso_in, spi_rx_shift_q[15:1]})
                                : spi_rx_shift_q;
  wire [15:0] rx_sh_in   = spi_rx_done ? spi_rx_pre  : urx_shift_q;
  wire [3:0]  rx_sh_nb   = spi_rx_done ? tx_nb_idx_q : urx_nbits_q;
  wire [15:0] rx_sh_out  = rx_sh_in >> (4'd15 - rx_sh_nb);

  wire        rx_push_en  = spi_rx_done || urx_done;
  wire [15:0] rx_push_val = spi_rx_done ? (tx_msb_q  ? spi_rx_pre  : rx_sh_out)
                                        : (urx_msb_q ? urx_shift_q : rx_sh_out);
  wire        rx_do_push  = rx_push_en && (rx_cnt_q < 3'd4);

  always @(posedge clk) begin
    if (!rst_n) begin
      tx_fifo_data0_q <= 16'd0; tx_fifo_data1_q <= 16'd0;
      tx_fifo_data2_q <= 16'd0; tx_fifo_data3_q <= 16'd0;
      tx_fifo_nb0_q   <= 4'd0;  tx_fifo_nb1_q   <= 4'd0;
      tx_fifo_nb2_q   <= 4'd0;  tx_fifo_nb3_q   <= 4'd0;
      tx_fifo_msb0_q  <= 1'b0;  tx_fifo_msb1_q  <= 1'b0;
      tx_fifo_msb2_q  <= 1'b0;  tx_fifo_msb3_q  <= 1'b0;
      tx_wr_ptr_q     <= 2'd0;
      tx_rd_ptr_q     <= 2'd0;
      tx_cnt_q        <= 3'd0;

      rx_fifo_data0_q <= 16'd0; rx_fifo_data1_q <= 16'd0;
      rx_fifo_data2_q <= 16'd0; rx_fifo_data3_q <= 16'd0;
      rx_wr_ptr_q     <= 2'd0;
      rx_rd_ptr_q     <= 2'd0;
      rx_cnt_q        <= 3'd0;

      tx_state_q      <= TX_IDLE;
      tx_div_q        <= 16'd0;
      tx_shift_q      <= 16'd0;
      spi_rx_shift_q  <= 16'd0;
      tx_bits_rem_q   <= 5'd0;
      tx_nb_idx_q     <= 4'd7;
      tx_msb_q        <= 1'b0;
      tx_out_q        <= 1'b1;
      spi_sclk_q      <= 1'b0;
      spi_half_q      <= 1'b0;

      urx_state_q     <= URX_IDLE;
      urx_div_q       <= 16'd0;
      urx_shift_q     <= 16'd0;
      urx_bit_idx_q   <= 5'd0;
      urx_nbits_q     <= 4'd7;
      urx_msb_q       <= 1'b0;
      uart_rx_prev_q  <= 1'b1;
      oob_err_q       <= 1'b0;
    end else begin
      oob_err_q      <= 1'b0;
      uart_rx_prev_q <= uart_rx_in;

      // Capture RX config when RX_CTRL is executed
      if (rx_ctrl_i) begin
        urx_nbits_q <= rx_nbits_i;
        urx_msb_q   <= rx_flg_i[0];
      end

      // TX FIFO push
      if (tx_accept) begin
        case (tx_wr_ptr_q)
          2'd0: begin tx_fifo_data0_q <= tx_data_i; tx_fifo_nb0_q <= tx_nbits_i; tx_fifo_msb0_q <= tx_push_msb; end
          2'd1: begin tx_fifo_data1_q <= tx_data_i; tx_fifo_nb1_q <= tx_nbits_i; tx_fifo_msb1_q <= tx_push_msb; end
          2'd2: begin tx_fifo_data2_q <= tx_data_i; tx_fifo_nb2_q <= tx_nbits_i; tx_fifo_msb2_q <= tx_push_msb; end
          2'd3: begin tx_fifo_data3_q <= tx_data_i; tx_fifo_nb3_q <= tx_nbits_i; tx_fifo_msb3_q <= tx_push_msb; end
        endcase
        tx_wr_ptr_q <= tx_wr_ptr_q + 2'd1;
      end

      if (tx_pop_now) begin
        tx_rd_ptr_q <= tx_rd_ptr_q + 2'd1;
      end

      case ({tx_accept, tx_pop_now})
        2'b10: tx_cnt_q <= tx_cnt_q + 3'd1;
        2'b01: tx_cnt_q <= tx_cnt_q - 3'd1;
        default: begin end
      endcase

      // TX / SPI Engine
      if (tx_state_q == TX_IDLE) begin
        spi_sclk_q <= cpol;
        tx_out_q   <= (pin_mode == MODE_UART) ? 1'b1 : core_pin_out_i[1];
        if (tx_pop_now) begin
          tx_shift_q     <= tx_aligned;
          spi_rx_shift_q <= 16'd0;
          tx_bits_rem_q  <= {1'b0, tx_head_nb} + 5'd1;
          tx_nb_idx_q    <= tx_head_nb;
          tx_msb_q       <= tx_head_msb;
          tx_div_q       <= clk_div_i;
          spi_half_q     <= 1'b0;
          if (pin_mode == MODE_UART) begin
            tx_state_q <= TX_START;
            tx_out_q   <= 1'b0;  // Start bit
          end else if (pin_mode == MODE_SPI) begin
            tx_state_q <= TX_DATA;
            if (!cpha) begin
              tx_out_q <= tx_head_msb ? tx_aligned[15] : tx_aligned[0];
            end
          end else begin
            tx_state_q <= TX_DATA;
            tx_out_q   <= tx_head_msb ? tx_aligned[15] : tx_aligned[0];
          end
        end
      end else if (tx_div_q != 16'd0) begin
        tx_div_q <= tx_div_q - 16'd1;
      end else begin
        tx_div_q <= clk_div_i;

        if (pin_mode == MODE_UART) begin
          case (tx_state_q)
            TX_START: begin
              tx_state_q <= TX_DATA;
              tx_out_q   <= tx_msb_q ? tx_shift_q[15] : tx_shift_q[0];
            end
            TX_DATA: begin
              if (tx_bits_rem_q == 5'd1) begin
                tx_state_q <= TX_STOP;
                tx_out_q   <= 1'b1;  // Stop bit
              end else begin
                tx_bits_rem_q <= tx_bits_rem_q - 5'd1;
                if (tx_msb_q) begin
                  tx_out_q   <= tx_shift_q[14];
                  tx_shift_q <= {tx_shift_q[14:0], 1'b0};
                end else begin
                  tx_out_q   <= tx_shift_q[1];
                  tx_shift_q <= {1'b0, tx_shift_q[15:1]};
                end
              end
            end
            default: begin  // TX_STOP
              tx_state_q <= TX_IDLE;
              tx_out_q   <= 1'b1;
            end
          endcase
        end else if (pin_mode == MODE_SPI) begin
          if (!spi_half_q) begin
            // Leading edge
            spi_sclk_q <= ~cpol;
            spi_half_q <= 1'b1;
            if (!cpha) begin
              spi_rx_shift_q <= tx_msb_q ? {spi_rx_shift_q[14:0], spi_miso_in}
                                         : {spi_miso_in, spi_rx_shift_q[15:1]};
            end else begin
              tx_out_q <= tx_msb_q ? tx_shift_q[15] : tx_shift_q[0];
            end
          end else begin
            // Trailing edge
            spi_sclk_q <= cpol;
            spi_half_q <= 1'b0;
            if (cpha) begin
              spi_rx_shift_q <= tx_msb_q ? {spi_rx_shift_q[14:0], spi_miso_in}
                                         : {spi_miso_in, spi_rx_shift_q[15:1]};
            end
            if (tx_bits_rem_q == 5'd1) begin
              tx_state_q <= TX_IDLE;
            end else begin
              tx_bits_rem_q <= tx_bits_rem_q - 5'd1;
              if (tx_msb_q) begin
                if (!cpha) begin
                  tx_out_q <= tx_shift_q[14];
                end
                tx_shift_q <= {tx_shift_q[14:0], 1'b0};
              end else begin
                if (!cpha) begin
                  tx_out_q <= tx_shift_q[1];
                end
                tx_shift_q <= {1'b0, tx_shift_q[15:1]};
              end
            end
          end
        end else begin
          // Direct mode serial shifter
          if (tx_bits_rem_q == 5'd1) begin
            tx_state_q <= TX_IDLE;
          end else begin
            tx_bits_rem_q <= tx_bits_rem_q - 5'd1;
            if (tx_msb_q) begin
              tx_out_q   <= tx_shift_q[14];
              tx_shift_q <= {tx_shift_q[14:0], 1'b0};
            end else begin
              tx_out_q   <= tx_shift_q[1];
              tx_shift_q <= {1'b0, tx_shift_q[15:1]};
            end
          end
        end
      end

      // UART RX Engine (active when MODE_UART && RX_EN)
      if ((pin_mode == MODE_UART) && rx_en) begin
        case (urx_state_q)
          URX_IDLE: begin
            if (!uart_rx_in && uart_rx_prev_q) begin
              urx_state_q   <= URX_START;
              urx_div_q     <= clk_div_i + {1'b0, clk_div_i[15:1]};
              urx_shift_q   <= 16'd0;
              urx_bit_idx_q <= 5'd0;
            end
          end
          URX_START: begin
            if (urx_div_q != 16'd0) begin
              urx_div_q <= urx_div_q - 16'd1;
            end else begin
              urx_shift_q   <= urx_msb_q ? {15'd0, uart_rx_in} : {uart_rx_in, 15'd0};
              urx_bit_idx_q <= 5'd1;
              urx_div_q     <= clk_div_i;
              urx_state_q   <= (urx_nbits_q == 4'd0) ? URX_STOP : URX_DATA;
            end
          end
          URX_DATA: begin
            if (urx_div_q != 16'd0) begin
              urx_div_q <= urx_div_q - 16'd1;
            end else begin
              urx_div_q   <= clk_div_i;
              urx_shift_q <= urx_msb_q ? {urx_shift_q[14:0], uart_rx_in}
                                       : {uart_rx_in, urx_shift_q[15:1]};
              if (urx_bit_idx_q == {1'b0, urx_nbits_q}) begin
                urx_state_q <= URX_STOP;
              end else begin
                urx_bit_idx_q <= urx_bit_idx_q + 5'd1;
              end
            end
          end
          default: begin  // URX_STOP
            if (urx_div_q != 16'd0) begin
              urx_div_q <= urx_div_q - 16'd1;
            end else begin
              urx_state_q <= URX_IDLE;
              if (!uart_rx_in) begin
                oob_err_q <= 1'b1;  // Framing error
              end
            end
          end
        endcase
      end else begin
        urx_state_q <= URX_IDLE;
      end

      // RX FIFO update (flush / push / pop)
      if (rx_flush) begin
        rx_wr_ptr_q <= 2'd0;
        rx_rd_ptr_q <= 2'd0;
        rx_cnt_q    <= 3'd0;
      end else begin
        if (rx_do_push) begin
          case (rx_wr_ptr_q)
            2'd0: rx_fifo_data0_q <= rx_push_val;
            2'd1: rx_fifo_data1_q <= rx_push_val;
            2'd2: rx_fifo_data2_q <= rx_push_val;
            2'd3: rx_fifo_data3_q <= rx_push_val;
          endcase
          rx_wr_ptr_q <= rx_wr_ptr_q + 2'd1;
        end
        if (rx_pop_now) begin
          rx_rd_ptr_q <= rx_rd_ptr_q + 2'd1;
        end
        case ({rx_do_push, rx_pop_now})
          2'b10: rx_cnt_q <= rx_cnt_q + 3'd1;
          2'b01: rx_cnt_q <= rx_cnt_q - 3'd1;
          default: begin end
        endcase
      end
    end
  end

  // Pin output / OE mux by PHY mode
  always @(*) begin
    pin_out_o = core_pin_out_i;
    pin_oe_o  = core_pin_oe_i;

    case (pin_mode)
      MODE_SPI: begin
        pin_out_o[0] = spi_sclk_q;
        pin_oe_o[0]  = 1'b1;
        pin_out_o[1] = tx_out_q;
        pin_oe_o[1]  = 1'b1;
        pin_out_o[2] = 1'b0;
        pin_oe_o[2]  = 1'b0;  // MISO input
      end
      MODE_UART: begin
        pin_out_o[0] = tx_out_q;
        pin_oe_o[0]  = 1'b1;
        pin_out_o[1] = 1'b0;
        pin_oe_o[1]  = 1'b0;  // RXD input
      end
      MODE_I2C: begin
        // True open-drain: never drive '1'; pull low when core_pin_out==0
        pin_out_o[0] = 1'b0;
        pin_oe_o[0]  = ~core_pin_out_i[0];
        pin_out_o[1] = 1'b0;
        pin_oe_o[1]  = ~core_pin_out_i[1];
      end
      default: begin
        if (open_drain) begin
          pin_out_o[1:0] = 2'b00;
          pin_oe_o[1:0]  = ~core_pin_out_i[1:0];
        end
      end
    endcase
  end

  wire _unused = &{phy_cfg_i[15:8], tx_mode_i, tx_flg_i[3:1], rx_flg_i[3:1], rx_nbits_i[3:1], 1'b0};

endmodule
