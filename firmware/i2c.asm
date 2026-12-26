; WireCut v1.0 Phase 1 — Open-Drain I2C Controller Firmware (100 kHz / 400 kHz)
; PIN_MODE = 2'b11 (true open-drain: writing 1 releases to pull-up, writing 0 pulls low)
; pin[0] = SCL, pin[1] = SDA
;
; Convention:
;   R0 = byte to transmit / half-period delay temp
;   R1 = received byte (on read transaction)
;   R2 = ACK/NACK result (0=ACK, 1=NACK) for each check (packed: bit0=addrW, bit1=data, bit2=addrR)
;   R3 = scratch / bit count / pin read
;
; Testbench patches word[2] (delay_half) for 100 kHz vs 400 kHz, or uses default 400 kHz.
;
; Sequence:
;   1. START -> 0xA0 (addr 0x50 W) -> ACK -> 0xC3 -> ACK -> STOP
;   2. START -> 0xA1 (addr 0x50 R) -> ACK -> read byte into R1 -> NACK -> STOP
;   3. START -> 0xA2 (addr 0x51 W, absent) -> NACK -> STOP  (bit3 of R2)

main:
    LDI  R0, 0x30           ; PHY_CFG: I2C open-drain mode (11)
    CSRW CSR_PHY_CFG, R0

    LDI  R0, 0x03           ; Release SCL and SDA high (idle)
    CSRW CSR_PIN_OUT, R0
    LDI  R2, 0x00           ; Clear ACK/NACK status bits
    DELAY 32

    ; --- Transaction 1: Write 0xC3 to 7-bit address 0x50 ---
    CALL i2c_start
    LDI  R0, 0xA0           ; (0x50 << 1) | 0 (Write)
    CALL i2c_tx_byte
    OR   R2, R3             ; bit0 = addrW ACK/NACK

    LDI  R0, 0xC3           ; Payload byte
    CALL i2c_tx_byte
    SHL  R3, 1
    OR   R2, R3             ; bit1 = data ACK/NACK
    CALL i2c_stop

    ; --- Transaction 2: Read 1 byte from 7-bit address 0x50 ---
    CALL i2c_start
    LDI  R0, 0xA1           ; (0x50 << 1) | 1 (Read)
    CALL i2c_tx_byte
    SHL  R3, 2
    OR   R2, R3             ; bit2 = addrR ACK/NACK

    CALL i2c_rx_byte        ; Result in R1 (sends NACK to end read)
    CALL i2c_stop

    ; --- Transaction 3: Probe absent address 0x51 (expect NACK) ---
    CALL i2c_start
    LDI  R0, 0xA2           ; (0x51 << 1) | 0 (Write)
    CALL i2c_tx_byte
    SHL  R3, 3
    OR   R2, R3             ; bit3 = absent addr NACK (expect 1)
    CALL i2c_stop

    HALT

; ---- Subroutines ----

; Half-period timing delay (400 kHz @ 60 MHz -> ~75 cycles half-period)
; Testbench patches the single DELAY instruction below for 100 kHz (~300 cycles)
i2c_half_delay:
    DELAY 60
    RET

; Release SCL and wait for target clock-stretching release (SCL == 1)
i2c_scl_high:
    PIN_SET 0               ; Release SCL (open-drain high)
    DELAY 6                 ; Let 2-FF sync + bus pull-up settle
scl_poll:
    PIN_RD R3, 0            ; Sample synchronized SCL
    JZ scl_poll             ; Target stretching SCL low? keep waiting!
    RET

i2c_start:
    PIN_SET 1               ; SDA high
    CALL i2c_scl_high       ; SCL high (stretch-safe)
    CALL i2c_half_delay
    PIN_CLR 1               ; SDA low while SCL high = START
    CALL i2c_half_delay
    PIN_CLR 0               ; SCL low
    CALL i2c_half_delay
    RET

i2c_stop:
    PIN_CLR 1               ; SDA low
    CALL i2c_half_delay
    CALL i2c_scl_high       ; SCL high (stretch-safe)
    CALL i2c_half_delay
    PIN_SET 1               ; SDA high while SCL high = STOP
    CALL i2c_half_delay
    RET

; Transmit byte in R0 (MSB-first), return ACK/NACK bit in R3 (0=ACK, 1=NACK)
i2c_tx_byte:
    LOOP 7, 9               ; 8 bits (10 words: BITTST..SHL)
    BITTST R0, 7
    JZ tx_zero
    PIN_SET 1               ; Release SDA = '1'
    JMP tx_clk
tx_zero:
    PIN_CLR 1               ; Pull SDA = '0'
tx_clk:
    CALL i2c_half_delay
    CALL i2c_scl_high       ; Rising SCL (stretch-safe)
    CALL i2c_half_delay
    PIN_CLR 0               ; Falling SCL
    SHL R0, 1               ; Next bit into bit 7

    ; 9th clock: sample ACK/NACK
    PIN_SET 1               ; Release SDA for target ACK
    CALL i2c_half_delay
    CALL i2c_scl_high       ; Rising SCL (stretch-safe)
    CALL i2c_half_delay
    PIN_RD R3, 1            ; Sample SDA: 0=ACK, 1=NACK
    PIN_CLR 0               ; Falling SCL
    CALL i2c_half_delay
    RET

; Receive 1 byte into R1 (MSB-first), send NACK
i2c_rx_byte:
    LDI R1, 0x00
    PIN_SET 1               ; Release SDA for target drive
    LOOP 7, 6               ; 8 bits (7 words: SHL..PIN_CLR)
    SHL R1, 1
    CALL i2c_half_delay
    CALL i2c_scl_high       ; Rising SCL (stretch-safe)
    CALL i2c_half_delay
    PIN_RD R3, 1            ; Sample SDA bit
    OR R1, R3
    PIN_CLR 0               ; Falling SCL

    ; 9th clock: master sends NACK (release SDA high)
    PIN_SET 1
    CALL i2c_half_delay
    CALL i2c_scl_high
    CALL i2c_half_delay
    PIN_CLR 0
    CALL i2c_half_delay
    RET
