; WireCut v1.0 Phase 3 Demo 2 — PE3 (Lean) Autonomous XFER -> UART TX (1 Mbps)
; Polls PE3 mailbox (JXBOX), pops byte via XPOP, and transmits 8N1 LSB-first
; out on top-level pin uo_out[3] (PE3.pin_out[0]) with zero host intervention.

main:
    ; CLK_DIV = 59 -> 60 cycles/bit = 1 Mbps @ 60 MHz
    LDI     R0, 59
    CSRW    CSR_CLK_DIV, R0

    ; PHY_CFG = 0x0020 (UART mode 2'b10, TX enabled on pin[0] -> uo_out[3])
    LDI     R0, 0x20
    CSRW    CSR_PHY_CFG, R0

wait_mbox:
    JXBOX   got_byte
    JMP     wait_mbox

got_byte:
    XPOP    R0, 2, 0
    TX_BITS R0, 8, 0        ; 8N1 LSB-first out on uo_out[3]
    JMP     wait_mbox
