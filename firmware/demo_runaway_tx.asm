; WireCut v1.0 Phase 3 Demo 3 / GLS Smoke — Continuous TX Driver on PE2
; Drives uo_out[2] (PE2.pin_out[0]) high and uio_out[4]/uio_oe[4] (PE2.pin[2]) high
; continuously so KILL switch and jabber watchdog cutoffs are observable on top pins.

main:
    PIN_SET 0
    PIN_OE  0, 1
    PIN_SET 2
    PIN_OE  2, 1
hold_loop:
    PIN_SET 0
    PIN_SET 2
    JMP     hold_loop
