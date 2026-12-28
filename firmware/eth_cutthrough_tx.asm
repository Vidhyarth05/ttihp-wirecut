; WireCut v1.0 Phase 2 — 2-Lane Speculative Cut-Through: PE1 (Egress TX)
; Pre-stages speculative 10BASE-T Manchester response in TX FIFO (SPEC_ARMED).
; On PE0.field_match_trig_o -> PE1.hw_tx_launch_i, PE1 begins transmitting on the
; VERY NEXT clock cycle with 0 CPU instructions and 0-cycle jitter!
; While transmitting, PE0.spec_commit_o / spec_poison_o resolves the CRC-32 tail atomically.

.equ HPHY_CFG    0x40
.equ CRC_CFG     0x45
.equ CRC_POLY_LO 0x46
.equ CRC_POLY_HI 0x47
.equ CRC_INIT_LO 0x48
.equ CRC_INIT_HI 0x49
.equ FLD_CFG     0x4C

main:
    ; CRC-32 (IEEE 802.3)
    LDI    R0, 0xE0
    LDI_HI R0, 0x01
    CSRW   CRC_CFG, R0
    LDI    R0, 0xB7
    LDI_HI R0, 0x1D
    CSRW   CRC_POLY_LO, R0
    LDI    R0, 0xC1
    LDI_HI R0, 0x04
    CSRW   CRC_POLY_HI, R0
    LDI    R0, 0xFF
    LDI_HI R0, 0xFF
    CSRW   CRC_INIT_LO, R0
    CSRW   CRC_INIT_HI, R0

    ; HPHY_CFG: Manchester (2), fast_div_en=1, fast_div=3, lsb_first=1, auto_crc_tx=1 -> 0x303A
    LDI    R0, 0x3A
    LDI_HI R0, 0x30
    CSRW   HPHY_CFG, R0

tx_arm_loop:
    CRC    R0, 0, 16        ; CRC_RST
    ; FLD_CFG: spec_tx_en (9) | hw_launch_en (10) | spec_arm (11) = 0x0E00
    LDI    R0, 0x00
    LDI_HI R0, 0x0E
    CSRW   FLD_CFG, R0

    ; Pre-stage 8-byte speculative header into TX FIFO (holds until hw_tx_launch_i!)
    LDI    R0, 0xDE
    TX_BITS R0, 8, 1
    LDI    R0, 0xAD
    TX_BITS R0, 8, 1
    LDI    R0, 0xBE
    TX_BITS R0, 8, 1
    LDI    R0, 0xEF
    TX_BITS R0, 8, 1
    LDI    R0, 0x11
    TX_BITS R0, 8, 1
    LDI    R0, 0x22
    TX_BITS R0, 8, 1
    LDI    R0, 0x33
    TX_BITS R0, 8, 1
    LDI    R0, 0x44
    TX_BITS R0, 8, 1

    ; Sleep until hardware launch fires (zero-CPU TX starts on next clk, wakes CPU via EV_XTRIG)
    WAIT_EV R0, EV_XTRIG, 0, 1

    ; Feed remaining 6 payload bytes while streaming so PE0 finishes FCS check before TX_CRC!
    LDI    R0, 0x55
    TX_BITS R0, 8, 1
    LDI    R0, 0x66
    TX_BITS R0, 8, 1
    LDI    R0, 0x77
    TX_BITS R0, 8, 1
    LDI    R0, 0x88
    TX_BITS R0, 8, 1
    LDI    R0, 0x99
    TX_BITS R0, 8, 1
    LDI    R0, 0xAA
    TX_BITS R0, 8, 1
    CRC    R0, 5, 16        ; Queue CRC-32 tail (commit=valid, poison=inverted!)

    ; Wait for speculative TX frame + CRC-32 tail (14B + 4B = 144 bits * 6 cyc = 864 cyc)
    DELAY  920
    JMP    tx_arm_loop
