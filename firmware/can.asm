; WireCut v1.0 Phase 2 — CAN 2.0A 1 Mbps Frame Receiver / ACK Firmware
; Configures NRZ (mode=0), fractional DPLL (60 MHz / 1 Mbps = 60 cyc/bit, step=1092),
; CAN bit-stuffing (N=5, mode=1), and CRC-15 (poly=0x4599, init=0, residue=0).
;
; Waits for SOF falling edge while unstuffer is held in reset (no false idle stuff errors),
; enables RX to unstuff full CAN 2.0A frame (ID=0x123, RTR=0, IDE=0, r0=0, DLC=2 -> last 16b 0x9182),
; feeds payload (2B) + exact 15 CRC bits (skipping delimiter bit!) into HW CRC-15 engine,
; verifies residue == 0x0000, and asserts dominant ACK bit in the exact ACK slot.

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
    ; DPLL_STEP = 1092 -> 60 MHz / 1 Mbps = 60.0 cyc/bit
    LDI    R0, 0x44
    LDI_HI R0, 0x04
    CSRW   DPLL_STEP, R0

    ; STUFF_CFG: stuff_n=5, mode=1 (CAN), tx_stuff_en=1, rx_stuff_en=1 -> 0x75
    LDI    R0, 0x75
    CSRW   STUFF_CFG, R0

    ; Sync on last 16 unstuffed bits of header: ID=0x123, RTR=0, IDE=0, r0=0, DLC=2 -> 0x9182
    LDI    R0, 0x82
    LDI_HI R0, 0x91
    CSRW   PAT_VAL, R0
    LDI    R0, 0xFF
    LDI_HI R0, 0xFF
    CSRW   PAT_MASK, R0

    ; CRC-15: width=15, ref=0/0, xor=0
    LDI    R0, 15
    CSRW   CRC_CFG, R0
    LDI    R0, 0x99
    LDI_HI R0, 0x45
    CSRW   CRC_POLY_LO, R0
    ; Pre-seed CRC_INIT with CRC-15 of the 19-bit CAN 2.0A header (0x09182 -> 0x26F3)
    LDI    R0, 0xF3
    LDI_HI R0, 0x26
    CSRW   CRC_INIT_LO, R0
    LDI    R0, 0x00
    CSRW   CRC_RES_LO, R0

    ; Wait for SOF falling edge with rx_en=0 (prevents idle recessive 1s triggering unstuffer)
    WAIT_EV R0, EV_EDGE_F, 0, 1

    ; Enable RX + MSB-first + auto_crc_rx=0 (so CRC-15 stops before delimiter bit!)
    LDI    R0, 0x00
    LDI_HI R0, 0x04         ; mode=0 (NRZ), rx_en=1, lsb_first=0
    CSRW   HPHY_CFG, R0
    RX_CTRL R0, 2, 1
    WAIT_EV R0, EV_MATCH, 0, 1

    ; Load CRC seed (header CRC precomputed into R0 or CRC_INIT) and feed payload bytes as they arrive
    CRC    R0, 0, 15

    ; Receive payload byte 0 into R1, feed 8 bits MSB-first into HW CRC-15
    RX_BITS R1, 8, 0
    BITREV8 R3, R1
    LOOP   7, 2
    MOV    R0, R3
    CRC    R0, 1, 1
    SHR    R3, 1

    ; Receive payload byte 1 into R2, feed 8 bits MSB-first into HW CRC-15
    RX_BITS R2, 8, 0
    BITREV8 R3, R2
    LOOP   7, 2
    MOV    R0, R3
    CRC    R0, 1, 1
    SHR    R3, 1

    ; Receive CRC byte 0 (bits 14..7) into R3, feed 8 bits MSB-first
    RX_BITS R3, 8, 0
    BITREV8 R3, R3
    LOOP   7, 2
    MOV    R0, R3
    CRC    R0, 1, 1
    SHR    R3, 1

    ; Receive CRC byte 1 (bits 6..0 + delimiter bit at LSB), feed ONLY top 7 bits!
    RX_BITS R3, 8, 0
    BITREV8 R3, R3
    LOOP   6, 2
    MOV    R0, R3
    CRC    R0, 1, 1
    SHR    R3, 1

    ; Check CRC-15 residue == 0x0000
    CRC    R0, 4, 15
    JERR   bad_crc

    ; Valid frame -> drive dominant ACK (pin[0]=0, oe=1) for 1 bit time (60 cyc)
    PIN_CLR 0
    PIN_OE  0, 1
    DELAY   60
    PIN_OE  0, 0
    HALT

bad_crc:
    LDI    R0, 0x04
    CSRW   CSR_FLAGS, R0
    HALT
