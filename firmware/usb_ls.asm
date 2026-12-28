; WireCut v1.0 Phase 2 — Low-Speed USB 1.5 Mbps Device Firmware
; Configures generic Heavy PHY primitives for 2-pin diff NRZI (J/K/SE0),
; USB bit-stuffing (N=6, mode=0), SYNC match (0x80), CRC-5, and CRC-16.
;
; Receives transaction:
;   1. OUT token  [SYNC 0x80][PID 0xE1][addr/endp + CRC5][EOP] -> checks PID & CRC-5 (0x0C)
;   2. DATA0 pkt  [SYNC 0x80][PID 0xC3][payload][CRC16][EOP]   -> checks PID & CRC-16 (0x800D)
;   - On valid OUT + DATA0: transmits [SYNC 0x80][ACK 0xD2] + USB_EOP.
;   - On bad PID or CRC:    suppresses ACK and halts with ERR=1.

.equ HPHY_CFG    0x40
.equ DPLL_STEP   0x41
.equ STUFF_CFG   0x42
.equ PAT_VAL     0x43
.equ PAT_MASK    0x44
.equ CRC_CFG     0x45
.equ CRC_POLY_LO 0x46
.equ CRC_INIT_LO 0x48
.equ CRC_RES_LO  0x4A

main:
    ; DPLL_STEP = 1638 -> 60 MHz / 1.5 Mbps = 40.0 cyc/bit
    LDI    R0, 0x66
    LDI_HI R0, 0x06
    CSRW   DPLL_STEP, R0

    ; STUFF_CFG: stuff_n=6, mode=0 (USB), tx_stuff_en=1, rx_stuff_en=1 -> 0x66
    LDI    R0, 0x66
    CSRW   STUFF_CFG, R0

    ; SYNC pattern 0x80 in [15:8] preceded by idle J=1 in [7] (prevents false lock on idle J)
    LDI    R0, 0x80
    LDI_HI R0, 0x80
    CSRW   PAT_VAL, R0
    LDI    R0, 0x80
    LDI_HI R0, 0xFF
    CSRW   PAT_MASK, R0

    ; ---- Stage 1: OUT Token (CRC-5: width=5, poly=0x05, init=0x1F, ref=1/1, xor=1, res=0x0C) ----
    LDI    R0, 0xC5
    LDI_HI R0, 0x01
    CSRW   CRC_CFG, R0
    LDI    R0, 0x05
    CSRW   CRC_POLY_LO, R0
    LDI    R0, 0x1F
    CSRW   CRC_INIT_LO, R0
    LDI    R0, 0x0C
    CSRW   CRC_RES_LO, R0

    ; HPHY_CFG: mode=4 (diff NRZI), dpll_gain=0 (hard snap), rx_en=1, lsb_first=1, auto_crc_rx=1
    LDI    R0, 0x04
    LDI_HI R0, 0x54
    CSRW   HPHY_CFG, R0

    RX_CTRL R0, 2, 1
    WAIT_EV R0, EV_MATCH, 0, 1
    RX_BITS R1, 8, 1        ; OUT PID (expect 0xE1)
    CRC    R0, 0, 5         ; Reset CRC-5 after PID (covers 11-bit addr/endp + 5-bit CRC)
    WAIT_EV R0, EV_OOB_ERR, 0, 1

    LDI    R2, 0xE1
    CMP    R1, R2
    JNZ    bad_pkt
    CRC    R0, 4, 5         ; CRC-5 CHECK (residue 0x0C)
    JERR   bad_pkt

    ; ---- Stage 2: DATA0 Packet (CRC-16: width=16, poly=0x8005, init=0xFFFF, ref=1/1, xor=1, res=0x800D) ----
    LDI    R0, 0xD0
    LDI_HI R0, 0x01
    CSRW   CRC_CFG, R0
    LDI    R0, 0x05
    LDI_HI R0, 0x80
    CSRW   CRC_POLY_LO, R0
    LDI    R0, 0xFF
    LDI_HI R0, 0xFF
    CSRW   CRC_INIT_LO, R0
    LDI    R0, 0x0D
    LDI_HI R0, 0x80
    CSRW   CRC_RES_LO, R0

    RX_CTRL R0, 2, 1
    WAIT_EV R0, EV_MATCH, 0, 1
    RX_BITS R1, 8, 1        ; DATA0 PID (expect 0xC3)
    CRC    R0, 0, 16        ; Reset CRC-16 after PID (covers payload + CRC-16 only)
    WAIT_EV R0, EV_OOB_ERR, 0, 1

    LDI    R2, 0xC3
    CMP    R1, R2
    JNZ    bad_pkt
    CRC    R0, 4, 16        ; CRC-16 CHECK (residue 0x800D)
    JERR   bad_pkt

    ; Valid OUT + DATA0! Switch to TX and send [SYNC 0x80][ACK 0xD2] + USB_EOP
    LDI    R0, 0x04
    LDI_HI R0, 0x10         ; mode=4, lsb_first=1, rx_en=0
    CSRW   HPHY_CFG, R0

    LDI    R0, 0x80
    TX_BITS R0, 8, 1
    LDI    R0, 0xD2
    TX_BITS R0, 8, 1        ; queue ACK directly behind SYNC
    DELAY  760              ; wait for startup J + SYNC + ACK (~720 cyc) to finish cleanly
    TX_OOB R0, 3, 3         ; USB_EOP (2 SE0 + 1 J)
    DELAY  160
    HALT

bad_pkt:
    LDI    R0, 0x04         ; FLAGS.ERR bit
    CSRW   CSR_FLAGS, R0
    HALT
