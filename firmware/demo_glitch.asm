; WireCut v1.0 Phase 3 Demo 3c — 1-Cycle Inline MitM Glitcher Trigger on PE2
; Waits for rising edge on ui_in[4] (PE2.pin_in[0]), delays briefly into the live
; stream, arms XOR_FLIP (mode 3), and fires GLITCH_FIRE for exactly 1 cycle (16.67 ns).

main:
    WAIT_EV     R0, EV_EDGE_R, 0, 1
    DELAY       12
    GLITCH_ARM  0, 3        ; mode 3 = XOR_FLIP
    GLITCH_FIRE 0, 3        ; single 1-cycle (16.67 ns) inline bit flip!
    HALT
