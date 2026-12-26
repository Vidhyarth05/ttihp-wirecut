; WireCut v1.0 Phase 1 — SPI Controller Firmware (Modes 0, 1, 2, 3)
; PIN_MODE = 2'b01 (SPI Master), MSB-first
; pin[0] = SCLK, pin[1] = MOSI, pin[2] = MISO, pin[3] = CS_N
; word[1] carries PHY_CFG low byte (0x10=Mode0, 0x12=Mode1, 0x11=Mode2, 0x13=Mode3),
; patched by testbench for each mode test.

main:
    LDI  R0, 0x07           ; CLK_DIV = 7 -> half-bit = 8 cycles -> 3.75 MHz @ 60 MHz
    CSRW CSR_CLK_DIV, R0

    LDI  R0, 0x10           ; PHY_CFG: SPI Master (01), CPOL=0, CPHA=0 (patched per mode)
    CSRW CSR_PHY_CFG, R0

    PIN_SET 3               ; CS_N idle high before enabling OE
    PIN_OE  3, 1            ; Drive CS_N
    RX_CTRL R0, 1, 0        ; Flush RX FIFO
    DELAY   4

    PIN_CLR 3               ; Assert CS_N low
    DELAY   4

    ; Full-duplex 4-byte transfer: 0xDE, 0xAD, 0xBE, 0xEF
    LDI  R0, 0xDE
    TX_BITS R0, 8, 5        ; MSB-first (1) + wait_done (4)
    RX_BITS R0, 8, 1

    LDI  R1, 0xAD
    TX_BITS R1, 8, 5
    RX_BITS R1, 8, 1

    LDI  R2, 0xBE
    TX_BITS R2, 8, 5
    RX_BITS R2, 8, 1

    LDI  R3, 0xEF
    TX_BITS R3, 8, 5
    RX_BITS R3, 8, 1

    DELAY   4
    PIN_SET 3               ; Deassert CS_N high
    HALT
