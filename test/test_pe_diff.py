# SPDX-FileCopyrightText: © 2026 Vidhyarth05
# SPDX-License-Identifier: Apache-2.0
"""
Differential constrained-random fuzzer: pe_core.v (cocotb) vs sw/wirecut_sim.py.

Runs >= 2,000 randomized programs covering:
  - LDI (all 4 modes), ALU (all 16 ops)
  - CSR R/W, PIN ops
  - Conditional/unconditional JMP, DISPATCH
  - Nested CALL/RET (including overflow & underflow edge cases)
  - LOOP (including len5=0 loop-of-1 and back-to-back loops)
  - DELAY / DELAYR (skid buffer stress)
  - TIMER_LD / TIMER_RD, WAIT_EV (with & without timeout), BARRIER
  - TX / RX blocking & non-blocking, TRACE, CRC, HALT

Asserts 0 cycle-by-cycle mismatches on PC, R0..R3, FLAGS, PIN_OUT, PIN_OE, SP, HALTED.
"""

import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

SW_DIR = Path(__file__).resolve().parent.parent / "sw"
sys.path.insert(0, str(SW_DIR))
import wirecut_asm as asm
from wirecut_sim import PeCoreSim

NUM_PROGRAMS = 2048
MAX_CYCLES_PER_PROG = 64


def gen_random_program(rng: random.Random, prog_idx: int):
    """Generate a constrained-random program with high pipeline/stall stress."""
    prog = [0xF000] * 256  # NOP fill
    n_main = rng.randint(12, 26)

    # Put a couple of clean small subroutines around 0x40..0x60
    sub1, sub2 = 0x40, 0x50
    for s_addr in (sub1, sub2):
        slen = rng.randint(1, 3)
        for k in range(slen):
            rd, rs = rng.randrange(4), rng.randrange(4)
            prog[s_addr + k] = asm.enc_alu(rd, rs, rng.randrange(16), rng.randrange(16))
        if s_addr == sub1 and rng.random() < 0.5:
            # Nested call from sub1 -> sub2
            prog[s_addr + slen] = asm.enc_call(sub2)
            prog[s_addr + slen + 1] = asm.enc_ret()
        else:
            prog[s_addr + slen] = asm.enc_ret()

    # Dispatch targets around 0x70..0x73
    disp_base = 0x70
    for k in range(4):
        prog[disp_base + k] = asm.enc_ldi(k, rng.randrange(256))
        prog[disp_base + 4 + k] = asm.enc_jmp(0, min(k + 1, 3) + 0x78)
    for k in range(4):
        prog[0x78 + k] = asm.enc_sys(asm.SYS_OPS["HALT"])

    # Targeted edge-case templates for first 200 programs
    if prog_idx < 50:
        # Loop-of-1 (len5=0) + DELAY + back-to-back loops
        c1 = rng.randint(0, 5)
        c2 = rng.randint(0, 5)
        seq = [
            asm.enc_ldi(0, 0),
            asm.enc_ldi(1, 1),
            asm.enc_loop(0, 0, c1, 0),           # len5=0 loop-of-1!
            asm.enc_alu(0, 1, asm.ALU_OPS["ADD"]),
            asm.enc_loop(0, 0, c2, 1),           # back-to-back loop with DELAY inside!
            asm.enc_alu(0, 0, asm.ALU_OPS["ADDI"], 3),
            asm.enc_delay_imm(rng.randint(0, 3)),
            asm.enc_call(sub1),
            asm.enc_sys(asm.SYS_OPS["HALT"]),
        ]
        for i, w in enumerate(seq):
            prog[i] = w
        return prog

    if 50 <= prog_idx < 100:
        # Deep nested CALL/RET + stack overflow/underflow safety
        seq = [
            asm.enc_call(sub1),
            asm.enc_call(sub2),
            asm.enc_ret(),  # deliberate underflow -> ERR=1
            asm.enc_ldi(2, rng.randrange(256)),
            asm.enc_call(0x60),
            asm.enc_sys(asm.SYS_OPS["HALT"]),
        ]
        for i, w in enumerate(seq):
            prog[i] = w
        # Recursive self-call chain to test SP==4 saturation
        for addr in range(0x60, 0x67):
            prog[addr] = asm.enc_call(addr + 1)
        prog[0x67] = asm.enc_ret()
        return prog

    if 100 <= prog_idx < 150:
        # TIMER + WAIT_EV + DELAYR + skid buffer stress
        seq = [
            asm.enc_ldi(0, rng.randint(1, 8)),
            asm.enc_sys(asm.SYS_OPS["TIMER_LD"], 0),
            asm.enc_wait_ev(0x40 | (1 << rng.randrange(4)), 1, 1, 1),  # wait w/ timeout
            asm.enc_ldi(2, rng.randint(0, 4)),
            asm.enc_delay_reg(2),
            asm.enc_sys(asm.SYS_OPS["TIMER_RD"], 3),
            asm.enc_pin(0, 1, rng.randrange(8)),
            asm.enc_pin(0, 4, rng.randrange(8), 1),
            asm.enc_sys(asm.SYS_OPS["HALT"]),
        ]
        for i, w in enumerate(seq):
            prog[i] = w
        return prog

    # General constrained-random program
    i = 0
    while i < n_main:
        kind = rng.choices(
            ["ldi", "alu", "csr", "pin", "jmp", "loop", "delay", "call", "wait", "disp", "tx", "rx", "sys", "misc"],
            weights=[14, 26, 6, 8, 8, 7, 6, 5, 4, 3, 3, 3, 4, 3],
        )[0]
        if kind == "ldi":
            prog[i] = asm.enc_ldi(rng.randrange(4), rng.randrange(256), rng.randrange(2), rng.randrange(2))
        elif kind == "alu":
            prog[i] = asm.enc_alu(rng.randrange(4), rng.randrange(4), rng.randrange(16), rng.randrange(16))
        elif kind == "csr":
            addr = rng.choice([0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x40])
            prog[i] = asm.enc_csr(rng.randrange(4), rng.randrange(2), addr)
        elif kind == "pin":
            prog[i] = asm.enc_pin(rng.randrange(4), rng.randrange(8), rng.randrange(8), rng.randrange(2))
        elif kind == "jmp":
            tgt = rng.randint(max(0, i - 3), min(n_main, i + 4))
            prog[i] = asm.enc_jmp(rng.randrange(16), tgt)
        elif kind == "loop":
            use_r = rng.randrange(2)
            cnt = rng.randint(0, 4)
            length = rng.randint(0, 3)  # includes len5=0 (loop-of-1)
            prog[i] = asm.enc_loop(rng.randrange(4), use_r, cnt, length)
        elif kind == "delay":
            if rng.random() < 0.7:
                prog[i] = asm.enc_delay_imm(rng.randint(0, 4))
            else:
                # Keep R[rs] small by masking or just picking 0..5 via small LDI earlier
                prog[i] = asm.enc_delay_imm(rng.randint(0, 3))
        elif kind == "call":
            prog[i] = asm.enc_call(rng.choice([sub1, sub2]))
        elif kind == "wait":
            # Use timeout=1 with short timer or mask hitting live bits so it terminates quickly
            prog[i] = asm.enc_wait_ev(rng.choice([0x03, 0x41, 0x42, 0x0F, 0xFF]), 1, rng.randrange(2), rng.randrange(4))
        elif kind == "disp":
            prog[i] = asm.enc_dispatch(rng.randrange(16), disp_base)
        elif kind == "tx":
            prog[i] = asm.enc_tx(rng.randrange(4), rng.choice([0, 1, 2, 3]), rng.randrange(16), rng.randrange(8))
        elif kind == "rx":
            prog[i] = asm.enc_rx(rng.randrange(4), rng.choice([0, 1, 2, 3]), rng.randrange(16), rng.randrange(8))
        elif kind == "sys":
            fn = rng.choice([0, 2, 3, 4, 5])
            prog[i] = asm.enc_sys(fn, rng.randrange(4))
        else:
            prog[i] = rng.choice([
                asm.enc_crc(rng.randrange(4), rng.randrange(4), rng.randrange(16)),
                asm.enc_trace(rng.randrange(4), rng.randrange(5), rng.randrange(4), rng.randrange(16)),
                asm.enc_xfer(rng.randrange(4), rng.randrange(4), rng.randrange(4), rng.randrange(2)),
            ])
        i += 1
    prog[n_main] = asm.enc_sys(asm.SYS_OPS["HALT"])
    return prog


@cocotb.test()
async def test_differential_fuzz_2048(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    rng = random.Random(20261226)
    total_cycles = 0
    mismatches = 0

    for p_idx in range(NUM_PROGRAMS):
        prog = gen_random_program(rng, p_idx)
        sim = PeCoreSim(prog)

        # Load IMEM in RTL
        for addr in range(256):
            dut.imem[addr].value = prog[addr]

        # Initialize stimulus inputs cleanly
        dut.rst_n.value = 0
        dut.pin_in.value = 0
        dut.ext_ev.value = 0
        dut.tx_rdy.value = 1
        dut.tx_busy.value = 0
        dut.tx_cnt.value = 0
        dut.rx_rdy.value = 0
        dut.rx_busy.value = 0
        dut.rx_cnt.value = 0
        dut.rx_head.value = 0
        dut.xfer_rdy.value = 0
        dut.xfer_rdata.value = 0
        dut.ts_val.value = 0
        dut.barrier_release.value = 1
        dut.ext_csr_rdata.value = 0

        await RisingEdge(dut.clk)
        await RisingEdge(dut.clk)
        dut.rst_n.value = 1

        for cyc in range(MAX_CYCLES_PER_PROG):
            # Randomize external inputs identically on BOTH RTL and Python golden model
            pin_in = rng.randrange(256)
            ext_ev = rng.randrange(256) if rng.random() < 0.2 else 0
            tx_rdy = 1 if rng.random() < 0.7 else 0
            tx_busy = rng.randrange(2)
            tx_cnt = rng.randrange(5)
            rx_rdy = 1 if rng.random() < 0.7 else 0
            rx_busy = rng.randrange(2)
            rx_cnt = rng.randrange(5)
            rx_head = rng.randrange(0x10000)
            xfer_rdy = rng.randrange(2)
            xfer_rdata = rng.randrange(0x10000)
            ts_val = rng.randrange(0x10000)
            barrier_rel = 1 if rng.random() < 0.6 else 0
            ext_csr_rd = rng.randrange(0x10000)

            dut.pin_in.value = pin_in
            dut.ext_ev.value = ext_ev
            dut.tx_rdy.value = tx_rdy
            dut.tx_busy.value = tx_busy
            dut.tx_cnt.value = tx_cnt
            dut.rx_rdy.value = rx_rdy
            dut.rx_busy.value = rx_busy
            dut.rx_cnt.value = rx_cnt
            dut.rx_head.value = rx_head
            dut.xfer_rdy.value = xfer_rdy
            dut.xfer_rdata.value = xfer_rdata
            dut.ts_val.value = ts_val
            dut.barrier_release.value = barrier_rel
            dut.ext_csr_rdata.value = ext_csr_rd

            sim.pin_in = pin_in
            sim.ext_ev = ext_ev
            sim.tx_rdy = tx_rdy
            sim.tx_busy = tx_busy
            sim.tx_cnt = tx_cnt
            sim.rx_rdy = rx_rdy
            sim.rx_busy = rx_busy
            sim.rx_cnt = rx_cnt
            sim.rx_head = rx_head
            sim.xfer_rdy = xfer_rdy
            sim.xfer_rdata = xfer_rdata
            sim.ts_val = ts_val
            sim.barrier_release = barrier_rel
            sim.ext_csr_rdata = ext_csr_rd

            await RisingEdge(dut.clk)
            sim.step()
            await Timer(1, unit="ps")

            rtl_pc = dut.dbg_pc.value.to_unsigned()
            rtl_r = (
                dut.dbg_r0.value.to_unsigned(),
                dut.dbg_r1.value.to_unsigned(),
                dut.dbg_r2.value.to_unsigned(),
                dut.dbg_r3.value.to_unsigned(),
            )
            rtl_flags = dut.dbg_flags.value.to_unsigned()
            rtl_pout = dut.pin_out.value.to_unsigned()
            rtl_poe = dut.pin_oe.value.to_unsigned()
            rtl_sp = dut.dbg_sp.value.to_unsigned()
            rtl_halt = int(dut.dbg_halted.value)

            snap = sim.snapshot()
            total_cycles += 1

            if (
                rtl_pc != snap.pc
                or rtl_r != snap.regs
                or rtl_flags != snap.flags
                or rtl_pout != snap.pin_out
                or rtl_poe != snap.pin_oe
                or rtl_sp != snap.sp
                or bool(rtl_halt) != snap.halted
            ):
                mismatches += 1
                assert False, (
                    f"MISMATCH prog={p_idx} cyc={cyc}:\n"
                    f"  RTL: PC={rtl_pc:#04x} R={[hex(x) for x in rtl_r]} FL={rtl_flags:#x} "
                    f"PO={rtl_pout:#04x} OE={rtl_poe:#04x} SP={rtl_sp} H={rtl_halt}\n"
                    f"  SIM: PC={snap.pc:#04x} R={[hex(x) for x in snap.regs]} FL={snap.flags:#x} "
                    f"PO={snap.pin_out:#04x} OE={snap.pin_oe:#04x} SP={snap.sp} H={int(snap.halted)}\n"
                    f"  prog[:16]={[f'{w:04X}' for w in prog[:16]]}"
                )

            if snap.halted:
                break

    dut._log.info(
        f"DIFF FUZZ PASS: programs={NUM_PROGRAMS} total_cycles={total_cycles} mismatches={mismatches}"
    )
    assert mismatches == 0
