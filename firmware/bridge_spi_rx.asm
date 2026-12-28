; WireCut v1.0 Phase 3 Demo 2 — PE2 (Lean) Autonomous SPI Mode 0 Slave RX -> XFER
; Receives bytes on top-level pins:
;   pin_in[0] = ui_in[4] (SCLK)
;   pin_in[1] = ui_in[5] (MOSI)
;   pin_in[2] = uio_in[0] (CS_N, active low)
; Polls SCLK edges explicitly (immune to MOSI transitions) and forwards each
; completed byte to PE3 via 1-cycle XPUSH R1, 3, 0.

main:
wait_cs:
    PIN_RD  R2, 2
    JNZ     wait_cs
    LDI     R1, 0

    LOOP    7, 6
wait_sclk_lo:
    PIN_RD  R0, 0
    JNZ     wait_sclk_lo
wait_sclk_hi:
    PIN_RD  R0, 0
    JZ      wait_sclk_hi
    PIN_RD  R3, 1
    SHL     R1, 1
    OR      R1, R3

    XPUSH   R1, 3, 0        ; 1-cycle registered handoff to PE3 mailbox
    JMP     main
