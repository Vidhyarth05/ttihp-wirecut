#!/usr/bin/env python3
"""
Two-pass assembler and disassembler for WireCut v1.0 (16-opcode, 16-bit ISA).

Supports:
  - labels (foo:)
  - .equ NAME VALUE constants
  - ; line comments
  - decimal, hex (0x..), and binary (0b..) literals
  - outputs 16-bit word lists and .hex files ($readmemh compatible)
"""
from __future__ import annotations

import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

# Opcodes [15:12]
OP_LDI      = 0x0
OP_ALU      = 0x1
OP_CSR      = 0x2
OP_PIN      = 0x3
OP_TX       = 0x4
OP_RX       = 0x5
OP_WAIT_EV  = 0x6
OP_DISPATCH = 0x7
OP_XFER     = 0x8
OP_JMP      = 0x9
OP_LOOP     = 0xA
OP_DELAY    = 0xB
OP_CRC      = 0xC
OP_TRACE    = 0xD
OP_CALL_RET = 0xE
OP_SYS      = 0xF

REGS = {"R0": 0, "R1": 1, "R2": 2, "R3": 3}
REG_NAMES = ["R0", "R1", "R2", "R3"]

ALU_OPS = {
    "MOV": 0x0, "ADD": 0x1, "SUB": 0x2, "AND": 0x3,
    "OR":  0x4, "XOR": 0x5, "NOT": 0x6, "CMP": 0x7,
    "ADDI": 0x8, "SUBI": 0x9, "SHL": 0xA, "SHR": 0xB,
    "BITREV8": 0xC, "SWAPB": 0xD, "BITTST": 0xE, "CMPI": 0xF,
}
ALU_NAMES = {v: k for k, v in ALU_OPS.items()}

PIN_OPS = {
    "PIN_RD": 0, "PIN_SET": 1, "PIN_CLR": 2, "PIN_TGL": 3,
    "PIN_OE": 4, "PIN_OUT": 5, "GLITCH_ARM": 6, "GLITCH_FIRE": 7,
}
PIN_NAMES = {v: k for k, v in PIN_OPS.items()}

TX_MODES = {"TX_BITS": 0, "TX_BITS_NB": 1, "TX_OOB": 2, "TX_CTRL": 3}
TX_NAMES = {v: k for k, v in TX_MODES.items()}

RX_MODES = {"RX_BITS": 0, "RX_BITS_NB": 1, "RX_PEEK": 2, "RX_CTRL": 3}
RX_NAMES = {v: k for k, v in RX_MODES.items()}

XFER_OPS = {"XPUSH": 0, "XPOP": 1, "XTRIG": 2, "XTS": 3}
XFER_NAMES = {v: k for k, v in XFER_OPS.items()}

JMP_CONDS = {
    "JMP": 0x0, "JZ": 0x1, "JNZ": 0x2, "JC": 0x3,
    "JNC": 0x4, "JERR": 0x5, "JNERR": 0x6, "JMATCH": 0x7,
    "JRX": 0x8, "JTX": 0x9, "JPHI": 0xA, "JPLO": 0xB,
    "JOOB": 0xC, "JXBOX": 0xD, "JTMZ": 0xE, "JXTRG": 0xF,
}
JMP_NAMES = {v: k for k, v in JMP_CONDS.items()}

TRACE_OPS = {
    "TRACE_LOG": 0, "TRACE_TRIG": 1, "TRACE_ARM": 2,
    "TRACE_IRQ_SET": 3, "TRACE_IRQ_CLR": 4,
}
TRACE_NAMES = {v: k for k, v in TRACE_OPS.items()}

SYS_OPS = {
    "NOP": 0, "HALT": 1, "BARRIER": 2,
    "TIMER_LD": 3, "TIMER_RD": 4, "CLR_FLAGS": 5,
}
SYS_NAMES = {v: k for k, v in SYS_OPS.items()}

# Base CSR names
CSR_EQU = {
    "CSR_FLAGS":     0x00,
    "CSR_CLK_DIV":   0x01,
    "CSR_PHY_CFG":   0x02,
    "CSR_PIN_IN":    0x03,
    "CSR_PIN_OUT":   0x04,
    "CSR_PIN_OE":    0x05,
    "CSR_EV_STAT":   0x06,
    "CSR_FIFO_LVL":  0x07,
    "CSR_LANE_ID":   0x08,
}

# Event bit masks
EV_EQU = {
    "EV_RX_RDY":  0x01,
    "EV_TX_RDY":  0x02,
    "EV_EDGE_R":  0x04,
    "EV_EDGE_F":  0x08,
    "EV_MATCH":   0x10,
    "EV_OOB_ERR": 0x20,
    "EV_TIMER":   0x40,
    "EV_XTRIG":   0x80,
}


class AsmError(ValueError):
    pass


def _parse_int(tok: str, syms: Dict[str, int], lineno: int) -> int:
    s = tok.strip()
    if s.startswith("#"):
        s = s[1:]
    if s in syms:
        return syms[s]
    # Support simple bitwise OR expressions like EV_RX_RDY|EV_TIMER
    if "|" in s:
        val = 0
        for part in s.split("|"):
            val |= _parse_int(part.strip(), syms, lineno)
        return val
    # Support simple + / - offset expressions (e.g. label+1)
    m = re.fullmatch(r"([A-Za-z_][A-Za-z0-9_]*)\s*([+-])\s*(.+)", s)
    if m and m.group(1) in syms:
        base = syms[m.group(1)]
        off = _parse_int(m.group(3), syms, lineno)
        return base + off if m.group(2) == "+" else base - off
    try:
        return int(s, 0)
    except ValueError:
        raise AsmError(f"Line {lineno}: invalid integer or undefined symbol '{tok}'")


def _parse_reg(tok: str, lineno: int) -> int:
    u = tok.strip().upper()
    if u not in REGS:
        raise AsmError(f"Line {lineno}: expected register R0..R3, got '{tok}'")
    return REGS[u]


def _check_range(val: int, lo: int, hi: int, name: str, lineno: int) -> int:
    if not (lo <= val <= hi):
        raise AsmError(f"Line {lineno}: {name}={val} out of range [{lo}..{hi}]")
    return val


def _split_operands(rest: str) -> List[str]:
    if not rest.strip():
        return []
    return [p.strip() for p in rest.split(",")]


# ---- Encoding helpers ----

def enc_ldi(rd: int, imm8: int, hi: int = 0, keep: int = 0) -> int:
    return (OP_LDI << 12) | ((rd & 3) << 10) | ((hi & 1) << 9) | ((keep & 1) << 8) | (imm8 & 0xFF)


def enc_alu(rd: int, rs: int, fn4: int, imm4: int = 0) -> int:
    return (OP_ALU << 12) | ((rd & 3) << 10) | ((rs & 3) << 8) | ((fn4 & 0xF) << 4) | (imm4 & 0xF)


def enc_csr(rd: int, wr: int, addr8: int) -> int:
    return (OP_CSR << 12) | ((rd & 3) << 10) | ((wr & 1) << 9) | (addr8 & 0xFF)


def enc_pin(rd: int, op3: int, sel3: int, imm4: int = 0) -> int:
    return (OP_PIN << 12) | ((rd & 3) << 10) | ((op3 & 7) << 7) | ((sel3 & 7) << 4) | (imm4 & 0xF)


def enc_tx(rs: int, mode2: int, nbits4: int, flg4: int = 0) -> int:
    return (OP_TX << 12) | ((rs & 3) << 10) | ((mode2 & 3) << 8) | ((nbits4 & 0xF) << 4) | (flg4 & 0xF)


def enc_rx(rd: int, mode2: int, nbits4: int, flg4: int = 0) -> int:
    return (OP_RX << 12) | ((rd & 3) << 10) | ((mode2 & 3) << 8) | ((nbits4 & 0xF) << 4) | (flg4 & 0xF)


def enc_wait_ev(ev_mask8: int, tmo: int, clr: int, rd: int) -> int:
    return (OP_WAIT_EV << 12) | ((ev_mask8 & 0xFF) << 4) | ((tmo & 1) << 3) | ((clr & 1) << 2) | (rd & 3)


def enc_dispatch(mask4: int, base8: int) -> int:
    return (OP_DISPATCH << 12) | ((mask4 & 0xF) << 8) | (base8 & 0xFF)


def enc_xfer(rd: int, op2: int, peer2: int, nb: int, imm4: int = 0) -> int:
    return (OP_XFER << 12) | ((rd & 3) << 10) | ((op2 & 3) << 8) | ((peer2 & 3) << 6) | ((nb & 1) << 5) | (imm4 & 0xF)


def enc_jmp(cond4: int, addr8: int) -> int:
    return (OP_JMP << 12) | ((cond4 & 0xF) << 8) | (addr8 & 0xFF)


def enc_loop(rs: int, use_reg: int, cnt4: int, len5: int) -> int:
    return (OP_LOOP << 12) | ((rs & 3) << 10) | ((use_reg & 1) << 9) | ((cnt4 & 0xF) << 5) | (len5 & 0x1F)


def enc_delay_imm(imm10: int) -> int:
    return (OP_DELAY << 12) | (imm10 & 0x3FF)


def enc_delay_reg(rs: int) -> int:
    return (OP_DELAY << 12) | (1 << 11) | ((rs & 3) << 8)


def enc_crc(rd: int, fn4: int, nbits4: int) -> int:
    return (OP_CRC << 12) | ((rd & 3) << 10) | ((fn4 & 0xF) << 6) | (nbits4 & 0xF)


def enc_trace(rs: int, fn4: int, tag2: int, imm4: int) -> int:
    return (OP_TRACE << 12) | ((rs & 3) << 10) | ((fn4 & 0xF) << 6) | ((tag2 & 3) << 4) | (imm4 & 0xF)


def enc_call(addr8: int) -> int:
    return (OP_CALL_RET << 12) | (addr8 & 0xFF)


def enc_ret() -> int:
    return (OP_CALL_RET << 12) | (1 << 11)


def enc_sys(fn4: int, imm4: int = 0) -> int:
    return (OP_SYS << 12) | ((fn4 & 0xF) << 8) | (imm4 & 0xF)


def assemble(source: str, max_words: int = 256) -> Tuple[List[int], Dict[str, int]]:
    """Two-pass assembler. Returns (words, symbols)."""
    syms: Dict[str, int] = {}
    syms.update(CSR_EQU)
    syms.update(EV_EQU)

    instrs: List[Tuple[int, int, str]] = []  # (lineno, pc, text)
    pc = 0

    # Pass 1: collect labels and .equ constants
    for lineno, raw in enumerate(source.splitlines(), 1):
        line = raw.split(";", 1)[0].strip()
        if not line:
            continue

        # Labels (allow multiple or inline "lbl: INSTR")
        while True:
            lm = re.match(r"^([A-Za-z_][A-Za-z0-9_]*)\s*:\s*(.*)$", line)
            if not lm:
                break
            label, line = lm.group(1), lm.group(2).strip()
            if label in syms:
                raise AsmError(f"Line {lineno}: duplicate label/symbol '{label}'")
            syms[label] = pc
            if not line:
                break
        if not line:
            continue

        # .equ NAME VALUE
        em = re.match(r"^\.equ\s+([A-Za-z_][A-Za-z0-9_]*)\s+(.+)$", line, re.I)
        if em:
            name, expr = em.group(1), em.group(2).strip()
            syms[name] = _parse_int(expr, syms, lineno)
            continue

        # .org ADDR
        om = re.match(r"^\.org\s+(.+)$", line, re.I)
        if om:
            target = _parse_int(om.group(1), syms, lineno)
            if target < pc or target >= max_words:
                raise AsmError(f"Line {lineno}: invalid .org {target}")
            while pc < target:
                instrs.append((lineno, pc, "NOP"))
                pc += 1
            continue

        instrs.append((lineno, pc, line))
        pc += 1

    if pc > max_words:
        raise AsmError(f"Program size {pc} exceeds IMEM capacity {max_words} words")

    # Pass 2: encode instructions
    words: List[int] = []
    for lineno, cur_pc, line in instrs:
        parts = line.split(None, 1)
        mn = parts[0].upper()
        ops = _split_operands(parts[1] if len(parts) > 1 else "")

        if mn in ("LDI", "LDI_LO", "LDI_HI", "LDI_HIZ"):
            rd = _parse_reg(ops[0], lineno)
            imm = _check_range(_parse_int(ops[1], syms, lineno), 0, 255, "imm8", lineno)
            if mn == "LDI":
                hi = _parse_int(ops[2], syms, lineno) if len(ops) > 2 else 0
                keep = _parse_int(ops[3], syms, lineno) if len(ops) > 3 else 0
            elif mn == "LDI_LO":
                hi, keep = 0, 1
            elif mn == "LDI_HI":
                hi, keep = 1, 0
            else:
                hi, keep = 1, 1
            words.append(enc_ldi(rd, imm, hi, keep))

        elif mn in ALU_OPS:
            fn4 = ALU_OPS[mn]
            if mn in ("MOV", "ADD", "SUB", "AND", "OR", "XOR", "NOT", "CMP", "BITREV8", "SWAPB"):
                rd = _parse_reg(ops[0], lineno)
                rs = _parse_reg(ops[1], lineno)
                words.append(enc_alu(rd, rs, fn4, 0))
            else:  # ADDI, SUBI, SHL, SHR, BITTST, CMPI
                rd = _parse_reg(ops[0], lineno)
                imm4 = _check_range(_parse_int(ops[1], syms, lineno), 0, 15, "imm4", lineno)
                words.append(enc_alu(rd, 0, fn4, imm4))

        elif mn == "CSRR":
            rd = _parse_reg(ops[0], lineno)
            addr8 = _check_range(_parse_int(ops[1], syms, lineno), 0, 255, "csr addr", lineno)
            words.append(enc_csr(rd, 0, addr8))

        elif mn == "CSRW":
            addr8 = _check_range(_parse_int(ops[0], syms, lineno), 0, 255, "csr addr", lineno)
            rs = _parse_reg(ops[1], lineno)
            words.append(enc_csr(rs, 1, addr8))

        elif mn in PIN_OPS:
            op3 = PIN_OPS[mn]
            if mn == "PIN_RD":
                rd = _parse_reg(ops[0], lineno)
                sel3 = _check_range(_parse_int(ops[1], syms, lineno), 0, 7, "sel3", lineno)
                words.append(enc_pin(rd, op3, sel3, 0))
            elif mn in ("PIN_SET", "PIN_CLR", "PIN_TGL"):
                sel3 = _check_range(_parse_int(ops[0], syms, lineno), 0, 7, "sel3", lineno)
                words.append(enc_pin(0, op3, sel3, 0))
            elif mn in ("PIN_OE", "PIN_OUT"):
                sel3 = _check_range(_parse_int(ops[0], syms, lineno), 0, 7, "sel3", lineno)
                imm4 = _check_range(_parse_int(ops[1], syms, lineno), 0, 15, "imm4", lineno)
                words.append(enc_pin(0, op3, sel3, imm4))
            else:  # GLITCH_ARM, GLITCH_FIRE
                sel3 = _check_range(_parse_int(ops[0], syms, lineno), 0, 7, "sel3", lineno) if ops else 0
                imm4 = _check_range(_parse_int(ops[1], syms, lineno), 0, 15, "imm4", lineno) if len(ops) > 1 else 0
                words.append(enc_pin(0, op3, sel3, imm4))

        elif mn in TX_MODES:
            mode2 = TX_MODES[mn]
            rs = _parse_reg(ops[0], lineno) if ops else 0
            nbits = _check_range(_parse_int(ops[1], syms, lineno), 1, 16, "nbits", lineno) if len(ops) > 1 else 8
            flg4 = _check_range(_parse_int(ops[2], syms, lineno), 0, 15, "flg4", lineno) if len(ops) > 2 else 0
            words.append(enc_tx(rs, mode2, nbits - 1, flg4))

        elif mn in RX_MODES:
            mode2 = RX_MODES[mn]
            rd = _parse_reg(ops[0], lineno) if ops else 0
            nbits = _check_range(_parse_int(ops[1], syms, lineno), 1, 16, "nbits", lineno) if len(ops) > 1 else 8
            flg4 = _check_range(_parse_int(ops[2], syms, lineno), 0, 15, "flg4", lineno) if len(ops) > 2 else 0
            words.append(enc_rx(rd, mode2, nbits - 1, flg4))

        elif mn == "WAIT_EV":
            # WAIT_EV rd, ev_mask8 [, tmo [, clr]]
            rd = _parse_reg(ops[0], lineno)
            ev_mask = _check_range(_parse_int(ops[1], syms, lineno), 0, 255, "ev_mask8", lineno)
            tmo = _check_range(_parse_int(ops[2], syms, lineno), 0, 1, "tmo", lineno) if len(ops) > 2 else 0
            clr = _check_range(_parse_int(ops[3], syms, lineno), 0, 1, "clr", lineno) if len(ops) > 3 else 0
            words.append(enc_wait_ev(ev_mask, tmo, clr, rd))

        elif mn == "DISPATCH":
            mask4 = _check_range(_parse_int(ops[0], syms, lineno), 0, 15, "mask4", lineno)
            base8 = _check_range(_parse_int(ops[1], syms, lineno), 0, 255, "base8", lineno)
            words.append(enc_dispatch(mask4, base8))

        elif mn in XFER_OPS:
            op2 = XFER_OPS[mn]
            rd = _parse_reg(ops[0], lineno)
            peer2 = _check_range(_parse_int(ops[1], syms, lineno), 0, 3, "peer2", lineno) if len(ops) > 1 else 0
            nb = _check_range(_parse_int(ops[2], syms, lineno), 0, 1, "nb", lineno) if len(ops) > 2 else 0
            imm4 = _check_range(_parse_int(ops[3], syms, lineno), 0, 15, "imm4", lineno) if len(ops) > 3 else 0
            words.append(enc_xfer(rd, op2, peer2, nb, imm4))

        elif mn in JMP_CONDS:
            cond4 = JMP_CONDS[mn]
            addr8 = _check_range(_parse_int(ops[0], syms, lineno), 0, 255, "addr8", lineno)
            words.append(enc_jmp(cond4, addr8))

        elif mn == "LOOP":
            # LOOP cnt4, len5   (executes body cnt4+1 times, len5+1 words)
            cnt4 = _check_range(_parse_int(ops[0], syms, lineno), 0, 15, "cnt4", lineno)
            len5 = _check_range(_parse_int(ops[1], syms, lineno), 0, 31, "len5", lineno)
            words.append(enc_loop(0, 0, cnt4, len5))

        elif mn == "LOOPR":
            # LOOPR rs, len5    (executes body R[rs][7:0]+1 times, len5+1 words)
            rs = _parse_reg(ops[0], lineno)
            len5 = _check_range(_parse_int(ops[1], syms, lineno), 0, 31, "len5", lineno)
            words.append(enc_loop(rs, 1, 0, len5))

        elif mn == "DELAY":
            # DELAY cycles (1..1024) -> imm10 = cycles - 1
            cyc = _check_range(_parse_int(ops[0], syms, lineno), 1, 1024, "delay cycles", lineno)
            words.append(enc_delay_imm(cyc - 1))

        elif mn == "DELAYR":
            rs = _parse_reg(ops[0], lineno)
            words.append(enc_delay_reg(rs))

        elif mn == "CRC":
            rd = _parse_reg(ops[0], lineno)
            fn4 = _check_range(_parse_int(ops[1], syms, lineno), 0, 15, "fn4", lineno)
            nbits = _check_range(_parse_int(ops[2], syms, lineno), 1, 16, "nbits", lineno)
            words.append(enc_crc(rd, fn4, nbits - 1))

        elif mn in TRACE_OPS:
            fn4 = TRACE_OPS[mn]
            rs = _parse_reg(ops[0], lineno) if ops else 0
            tag2 = _check_range(_parse_int(ops[1], syms, lineno), 0, 3, "tag2", lineno) if len(ops) > 1 else 0
            imm4 = _check_range(_parse_int(ops[2], syms, lineno), 0, 15, "imm4", lineno) if len(ops) > 2 else 0
            words.append(enc_trace(rs, fn4, tag2, imm4))

        elif mn == "CALL":
            addr8 = _check_range(_parse_int(ops[0], syms, lineno), 0, 255, "addr8", lineno)
            words.append(enc_call(addr8))

        elif mn == "RET":
            words.append(enc_ret())

        elif mn in SYS_OPS:
            fn4 = SYS_OPS[mn]
            if mn in ("TIMER_LD", "TIMER_RD"):
                r = _parse_reg(ops[0], lineno)
                words.append(enc_sys(fn4, r))
            else:
                imm4 = _check_range(_parse_int(ops[0], syms, lineno), 0, 15, "imm4", lineno) if ops else 0
                words.append(enc_sys(fn4, imm4))

        else:
            raise AsmError(f"Line {lineno}: unknown mnemonic '{mn}'")

    return words, syms


def disassemble(word: int) -> str:
    """Disassemble a single 16-bit WireCut v1.0 instruction."""
    w = word & 0xFFFF
    op = (w >> 12) & 0xF

    if op == OP_LDI:
        rd = (w >> 10) & 3
        hi = (w >> 9) & 1
        keep = (w >> 8) & 1
        imm8 = w & 0xFF
        if hi == 0 and keep == 0:
            return f"LDI {REG_NAMES[rd]}, 0x{imm8:02X}"
        if hi == 0 and keep == 1:
            return f"LDI_LO {REG_NAMES[rd]}, 0x{imm8:02X}"
        if hi == 1 and keep == 0:
            return f"LDI_HI {REG_NAMES[rd]}, 0x{imm8:02X}"
        return f"LDI_HIZ {REG_NAMES[rd]}, 0x{imm8:02X}"

    if op == OP_ALU:
        rd = (w >> 10) & 3
        rs = (w >> 8) & 3
        fn4 = (w >> 4) & 0xF
        imm4 = w & 0xF
        mn = ALU_NAMES[fn4]
        if fn4 < 8 or fn4 in (0xC, 0xD):
            return f"{mn} {REG_NAMES[rd]}, {REG_NAMES[rs]}"
        return f"{mn} {REG_NAMES[rd]}, {imm4}"

    if op == OP_CSR:
        rd = (w >> 10) & 3
        wr = (w >> 9) & 1
        addr8 = w & 0xFF
        if wr:
            return f"CSRW 0x{addr8:02X}, {REG_NAMES[rd]}"
        return f"CSRR {REG_NAMES[rd]}, 0x{addr8:02X}"

    if op == OP_PIN:
        rd = (w >> 10) & 3
        op3 = (w >> 7) & 7
        sel3 = (w >> 4) & 7
        imm4 = w & 0xF
        mn = PIN_NAMES[op3]
        if op3 == 0:
            return f"{mn} {REG_NAMES[rd]}, {sel3}"
        if op3 in (1, 2, 3):
            return f"{mn} {sel3}"
        return f"{mn} {sel3}, {imm4}"

    if op == OP_TX:
        rs = (w >> 10) & 3
        mode2 = (w >> 8) & 3
        nbits = ((w >> 4) & 0xF) + 1
        flg4 = w & 0xF
        return f"{TX_NAMES[mode2]} {REG_NAMES[rs]}, {nbits}, 0x{flg4:X}"

    if op == OP_RX:
        rd = (w >> 10) & 3
        mode2 = (w >> 8) & 3
        nbits = ((w >> 4) & 0xF) + 1
        flg4 = w & 0xF
        return f"{RX_NAMES[mode2]} {REG_NAMES[rd]}, {nbits}, 0x{flg4:X}"

    if op == OP_WAIT_EV:
        ev_mask8 = (w >> 4) & 0xFF
        tmo = (w >> 3) & 1
        clr = (w >> 2) & 1
        rd = w & 3
        return f"WAIT_EV {REG_NAMES[rd]}, 0x{ev_mask8:02X}, {tmo}, {clr}"

    if op == OP_DISPATCH:
        mask4 = (w >> 8) & 0xF
        base8 = w & 0xFF
        return f"DISPATCH 0x{mask4:X}, 0x{base8:02X}"

    if op == OP_XFER:
        rd = (w >> 10) & 3
        op2 = (w >> 8) & 3
        peer2 = (w >> 6) & 3
        nb = (w >> 5) & 1
        imm4 = w & 0xF
        return f"{XFER_NAMES[op2]} {REG_NAMES[rd]}, {peer2}, {nb}, {imm4}"

    if op == OP_JMP:
        cond4 = (w >> 8) & 0xF
        addr8 = w & 0xFF
        return f"{JMP_NAMES[cond4]} 0x{addr8:02X}"

    if op == OP_LOOP:
        rs = (w >> 10) & 3
        use_reg = (w >> 9) & 1
        cnt4 = (w >> 5) & 0xF
        len5 = w & 0x1F
        if use_reg:
            return f"LOOPR {REG_NAMES[rs]}, {len5}"
        return f"LOOP {cnt4}, {len5}"

    if op == OP_DELAY:
        use_reg = (w >> 11) & 1
        if use_reg:
            rs = (w >> 8) & 3
            return f"DELAYR {REG_NAMES[rs]}"
        return f"DELAY {(w & 0x3FF) + 1}"

    if op == OP_CRC:
        rd = (w >> 10) & 3
        fn4 = (w >> 6) & 0xF
        nbits = (w & 0xF) + 1
        return f"CRC {REG_NAMES[rd]}, {fn4}, {nbits}"

    if op == OP_TRACE:
        rs = (w >> 10) & 3
        fn4 = (w >> 6) & 0xF
        tag2 = (w >> 4) & 3
        imm4 = w & 0xF
        mn = TRACE_NAMES.get(fn4, f"TRACE_{fn4}")
        return f"{mn} {REG_NAMES[rs]}, {tag2}, {imm4}"

    if op == OP_CALL_RET:
        if (w >> 11) & 1:
            return "RET"
        return f"CALL 0x{w & 0xFF:02X}"

    # OP_SYS
    fn4 = (w >> 8) & 0xF
    imm4 = w & 0xF
    mn = SYS_NAMES.get(fn4, f"SYS_{fn4}")
    if fn4 in (3, 4):
        return f"{mn} {REG_NAMES[imm4 & 3]}"
    if imm4:
        return f"{mn} {imm4}"
    return mn


def write_hex(words: List[int], path: Path, depth: int = 256) -> None:
    padded = list(words) + [0xF000] * max(0, depth - len(words))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(f"{w:04X}" for w in padded[:depth]) + "\n")


def main(argv: List[str]) -> None:
    if len(argv) < 2:
        sys.exit("Usage: wirecut_asm.py <input.asm> [output.hex]")
    src_path = Path(argv[1])
    words, syms = assemble(src_path.read_text())
    if len(argv) >= 3:
        write_hex(words, Path(argv[2]))
        print(f"Assembled {len(words)} words -> {argv[2]}")
    else:
        for i, w in enumerate(words):
            print(f"{i:02X}: {w:04X}  {disassemble(w)}")


if __name__ == "__main__":
    main(sys.argv)
