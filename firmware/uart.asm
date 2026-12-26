; WireCut v1.0 Phase 1 — UART TX + RX Firmware
; PIN_MODE = 2'b10 (UART), RX_EN = 1 -> PHY_CFG = 0x00A0
; pin[0] = TXD (out), pin[1] = RXD (in)
; Default CLK_DIV = 520 (115,200 baud @ 60 MHz); testbench may patch word[1] for 1 Mbps.

main:
    LDI  R0, 0x08           ; CLK_DIV low byte (520 = 0x0208)
    LDI_HI R0, 0x02         ; CLK_DIV high byte
    CSRW CSR_CLK_DIV, R0

    LDI  R0, 0xA0           ; PHY_CFG: UART mode (10) + RX_EN (1)
    CSRW CSR_PHY_CFG, R0

    LDI  R0, 0x00           ; Flush RX FIFO & configure 8-bit LSB-first RX
    RX_CTRL R0, 8, 0

    ; Transmit 4-byte test frame: 0x57, 0x43, 0xA5, 0x5A (8N1 LSB-first, flg=0)
    LDI  R0, 0x57
    TX_BITS R0, 8, 0
    LDI  R0, 0x43
    TX_BITS R0, 8, 0
    LDI  R0, 0xA5
    TX_BITS R0, 8, 0
    LDI  R0, 0x5A
    TX_BITS R0, 8, 4        ; wait_done=1: wait until TX FIFO drains & shifter idle

    ; Receive 4 bytes into R0..R3 (blocking)
    RX_BITS R0, 8, 0
    RX_BITS R1, 8, 0
    RX_BITS R2, 8, 0
    RX_BITS R3, 8, 0

    HALT
