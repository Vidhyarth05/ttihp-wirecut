; WireCut v1.0 Phase 2 — 10BASE-T Ethernet 10 Mbps Manchester Responder
; Uses fast_div_en=1, fast_div=3 (3 cyc half / 6 cyc full = 10 Mbps @ 60 MHz),
; IEEE 802.3 Manchester (mode=2), Stage A SFD lock (0xD5), hardware CRC-32.
;
; On valid FCS frame: replies with [0xAA][0xBB][0xCC][0xDD] + HW CRC-32
;                     + ETH_TP_IDL + ETH_NLP (100 ns link pulse).
; On bad FCS frame:   suppresses reply and halts with ERR=1.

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

main:
    ; Sync pattern: SFD 0xD5 in [15:8]
    LDI    R0, 0x00
    LDI_HI R0, 0xD5
    CSRW   PAT_VAL, R0
    LDI_HIZ R0, 0xFF
    CSRW   PAT_MASK, R0

    ; CRC-32: width=32, ref_in=1, ref_out=1, xor_out=1 -> 0x01E0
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

    ; HPHY_CFG: mode=2 (Man), fast_div_en=1, fast_div=3, rx_en=1, lsb_first=1, auto_crc_rx=1
    ; = 0x0002 | 0x0008 | 0x0030 | 0x0400 | 0x1000 | 0x4000 = 0x543A
    LDI    R0, 0x3A
    LDI_HI R0, 0x54
    CSRW   HPHY_CFG, R0

    ; Arm SFD sync matcher + flush RX FIFO
    RX_CTRL R0, 2, 1

    ; Wait for SFD lock, then wait for TP_IDL end-of-frame
    WAIT_EV R0, EV_MATCH, 0, 1
    WAIT_EV R0, EV_OOB_ERR, 0, 1

    ; Validate CRC-32 residue (0xC704DD7B)
    CRC    R0, 4, 16
    JERR   bad_fcs

    ; Switch to TX mode (auto_crc_tx=1, auto_crc_rx=0, rx_en=0)
    ; = 0x0002 | 0x0008 | 0x0030 | 0x1000 | 0x2000 = 0x303A
    LDI    R0, 0x3A
    LDI_HI R0, 0x30
    CSRW   HPHY_CFG, R0

    ; Send 4-byte reply payload with auto-CRC-32 tail (no SFD inside CRC)
    CRC    R0, 0, 16        ; CRC_RST
    LDI    R0, 0xAA
    TX_BITS R0, 8, 1
    LDI    R0, 0xBB
    TX_BITS R0, 8, 1
    LDI    R0, 0xCC
    TX_BITS R0, 8, 1
    LDI    R0, 0xDD
    TX_BITS R0, 8, 1
    CRC    R0, 5, 16        ; CRC_EMIT (hardware appends CRC-32)

    ; Wait for TX frame + 32-bit CRC to drain (~64 bits * 6 cyc = 384 cyc)
    DELAY  460
    TX_OOB R0, 1, 4         ; ETH_TP_IDL (~267 ns)
    DELAY  24
    TX_OOB R0, 1, 5         ; ETH_NLP (100 ns = 6 cyc)
    DELAY  16
    HALT

bad_fcs:
    LDI    R0, 0x04
    CSRW   CSR_FLAGS, R0
    HALT
