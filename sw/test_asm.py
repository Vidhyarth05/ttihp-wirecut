import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import wirecut_asm as asm


ROUNDTRIP_LINES = [
    # 0x0 LDI
    "LDI R0, 0x5A",
    "LDI_LO R1, 0x3C",
    "LDI_HI R2, 0xAB",
    "LDI_HIZ R3, 0xF0",
    # 0x1 ALU (all 16 functions)
    "MOV R0, R1",
    "ADD R1, R2",
    "SUB R2, R3",
    "AND R3, R0",
    "OR R0, R2",
    "XOR R1, R3",
    "NOT R2, R0",
    "CMP R3, R1",
    "ADDI R0, 15",
    "SUBI R1, 7",
    "SHL R2, 4",
    "SHR R3, 8",
    "BITREV8 R0, R1",
    "SWAPB R1, R2",
    "BITTST R2, 13",
    "CMPI R3, 9",
    # 0x2 CSR
    "CSRR R0, 0x00",
    "CSRW 0x01, R2",
    "CSRR R3, 0x4B",
    "CSRW 0x85, R1",
    # 0x3 PIN
    "PIN_RD R0, 3",
    "PIN_SET 1",
    "PIN_CLR 2",
    "PIN_TGL 7",
    "PIN_OE 0, 1",
    "PIN_OUT 4, 0",
    "GLITCH_ARM 5, 3",
    "GLITCH_FIRE 6, 9",
    # 0x4 TX
    "TX_BITS R0, 8, 0x1",
    "TX_BITS_NB R1, 16, 0x0",
    "TX_OOB R2, 4, 0x2",
    "TX_CTRL R3, 1, 0x4",
    # 0x5 RX
    "RX_BITS R0, 8, 0x1",
    "RX_BITS_NB R1, 12, 0x0",
    "RX_PEEK R2, 16, 0x0",
    "RX_CTRL R3, 1, 0x1",
    # 0x6 WAIT_EV
    "WAIT_EV R0, 0x41, 1, 1",
    "WAIT_EV R3, 0x08, 0, 0",
    # 0x7 DISPATCH
    "DISPATCH 0xF, 0x20",
    # 0x8 XFER
    "XPUSH R0, 1, 0, 3",
    "XPOP R2, 2, 1, 0",
    "XTRIG R1, 3, 0, 7",
    "XTS R3, 0, 0, 0",
    # 0x9 JMP (all 16 conditions)
    "JMP 0x10",
    "JZ 0x11",
    "JNZ 0x12",
    "JC 0x13",
    "JNC 0x14",
    "JERR 0x15",
    "JNERR 0x16",
    "JMATCH 0x17",
    "JRX 0x18",
    "JTX 0x19",
    "JPHI 0x1A",
    "JPLO 0x1B",
    "JOOB 0x1C",
    "JXBOX 0x1D",
    "JTMZ 0x1E",
    "JXTRG 0x1F",
    # 0xA LOOP
    "LOOP 7, 3",
    "LOOPR R2, 0",
    # 0xB DELAY
    "DELAY 1",
    "DELAY 1024",
    "DELAYR R1",
    # 0xC CRC
    "CRC R0, 5, 16",
    # 0xD TRACE
    "TRACE_LOG R0, 2, 5",
    "TRACE_TRIG R1, 1, 0",
    "TRACE_ARM R2, 0, 3",
    "TRACE_IRQ_SET R3, 3, 1",
    "TRACE_IRQ_CLR R0, 0, 0",
    # 0xE CALL / RET
    "CALL 0x55",
    "RET",
    # 0xF SYS
    "NOP",
    "HALT",
    "BARRIER",
    "TIMER_LD R2",
    "TIMER_RD R3",
    "CLR_FLAGS",
]


def test_roundtrip_all_16_opcodes():
    src = "\n".join(ROUNDTRIP_LINES)
    words, _ = asm.assemble(src)
    assert len(words) == len(ROUNDTRIP_LINES)

    seen_ops = set()
    for line, w in zip(ROUNDTRIP_LINES, words):
        seen_ops.add((w >> 12) & 0xF)
        dis = asm.disassemble(w)
        re_words, _ = asm.assemble(dis)
        assert re_words == [w], f"Round-trip mismatch: {line!r} -> {w:#06x} -> {dis!r} -> {re_words}"

    assert seen_ops == set(range(16)), f"Missing opcodes: {set(range(16)) - seen_ops}"


def test_labels_equ_comments_literals():
    src = """
    .equ VAL_HEX 0x3A
    .equ VAL_BIN 0b00001010
    .equ VAL_DEC 12
    start:
        LDI R0, VAL_HEX    ; load hex
        ADDI R0, VAL_BIN   ; add bin
        ADDI R0, VAL_DEC   ; add dec
        CSRW CSR_CLK_DIV, R0
        WAIT_EV R1, EV_RX_RDY|EV_TIMER, 1, 1
        JMP done
    loop_here:
        NOP
    done:
        HALT
    """
    words, syms = asm.assemble(src)
    assert syms["start"] == 0
    assert syms["loop_here"] == 6
    assert syms["done"] == 7
    assert len(words) == 8
    assert words[0] == asm.enc_ldi(0, 0x3A)
    assert words[1] == asm.enc_alu(0, 0, asm.ALU_OPS["ADDI"], 0x0A)
    assert words[2] == asm.enc_alu(0, 0, asm.ALU_OPS["ADDI"], 12)
    assert words[3] == asm.enc_csr(0, 1, asm.CSR_EQU["CSR_CLK_DIV"])
    assert words[4] == asm.enc_wait_ev(0x41, 1, 1, 1)
    assert words[5] == asm.enc_jmp(0, 7)
    assert words[7] == asm.enc_sys(asm.SYS_OPS["HALT"])


def test_error_on_out_of_range():
    with pytest.raises(asm.AsmError):
        asm.assemble("LDI R0, 256")
    with pytest.raises(asm.AsmError):
        asm.assemble("DELAY 0")
    with pytest.raises(asm.AsmError):
        asm.assemble("DELAY 1025")
    with pytest.raises(asm.AsmError):
        asm.assemble("TX_BITS R0, 17, 0")
