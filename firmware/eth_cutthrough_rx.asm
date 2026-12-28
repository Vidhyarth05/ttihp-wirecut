; WireCut v1.0 Phase 2 — 2-Lane Speculative Cut-Through: PE0 (Ingress RX)
; 10BASE-T Ethernet (10 Mbps IEEE 802.3 Manchester, fast_div=3)
; Stage A: SFD 0xD5 sync lock
; Stage B: offset 2, 16-bit EtherType == 0x0800 -> zero-CPU field_match_trig_o -> PE1.hw_tx_launch_i
; Tail:    on TP_IDL end-of-frame, CRC CHECK residue 0xC704DD7B drives PE0.spec_commit_o / spec_poison_o -> PE1!

.equ HPHY_CFG    0x40
.equ PAT_VAL     0x43
.equ PAT_MASK    0x44
.equ CRC_CFG     0x45
.equ CRC_POLY_LO 0x46
.equ CRC_POLY_HI 0x47
.equ CRC_INIT_LO 0x48
.equ CRC_INIT_HI 0x49
.equ CRC_RES_LO  0x4A
.equ CRC_RES_HI  0x4B
.equ FLD_CFG     0x4C
.equ FLD_VAL     0x4D
.equ FLD_MASK    0x4E

main:
    ; Sync pattern: SFD 0xD5 in [15:8]
    LDI    R0, 0x00
    LDI_HI R0, 0xD5
    CSRW   PAT_VAL, R0
    LDI_HIZ R0, 0xFF
    CSRW   PAT_MASK, R0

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
    LDI    R0, 0x7B
    LDI_HI R0, 0xDD
    CSRW   CRC_RES_LO, R0
    LDI    R0, 0x04
    LDI_HI R0, 0xC7
    CSRW   CRC_RES_HI, R0

    ; Stage B offset field matcher: offset=2, fld_en=1, spec_tx_en=1 (enables CRC_CHECK->commit/poison pulses)
    ; FLD_CFG = 2 | 0x0100 | 0x0200 = 0x0302
    LDI    R0, 0x02
    LDI_HI R0, 0x03
    CSRW   FLD_CFG, R0
    LDI    R0, 0x00
    LDI_HI R0, 0x08         ; Target EtherType = 0x0800
    CSRW   FLD_VAL, R0
    LDI    R0, 0xFF
    LDI_HI R0, 0xFF
    CSRW   FLD_MASK, R0

    ; HPHY_CFG: Manchester (2), fast_div_en=1, fast_div=3, rx_en=1, lsb_first=1, auto_crc_rx=1 -> 0x543A
    LDI    R0, 0x3A
    LDI_HI R0, 0x54
    CSRW   HPHY_CFG, R0

rx_loop:
    ; Arm Stage A sync matcher + flush RX FIFO
    RX_CTRL R0, 2, 1
    WAIT_EV R0, EV_MATCH, 0, 1
    WAIT_EV R0, EV_OOB_ERR, 0, 1

    ; CRC CHECK atomically emits spec_commit_o (valid FCS) or spec_poison_o (bad FCS)!
    CRC    R0, 4, 16
    JMP    rx_loop
