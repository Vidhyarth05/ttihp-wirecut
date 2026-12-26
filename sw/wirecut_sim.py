#!/usr/bin/env python3
"""
Cycle-accurate Python golden reference model for WireCut v1.0 `pe_core`.

Matches `src/pe_core.v` posedge-for-posedge:
  - 2-stage Fetch/Execute over 1-cycle synchronous 256x16 IMEM
  - imem_addr driven strictly from registered `pc_q`
  - 2-entry skid queue for stall/flush safety (DELAY, WAIT_EV, TX, RX, BARRIER)
  - 1-cycle branch flush (JMP, DISPATCH, CALL, RET)
  - 0-cycle HW loop wrap (with len5=0 handled cleanly)
  - 4-entry HW call stack (SP in 0..4)
  - 16-bit countdown TIMER
  - Base CSRs 0x00..0x08 + external CSR / XFER / CRC / TRACE hooks
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


def _bitrev8(v: int) -> int:
    b = v & 0xFF
    out = 0
    for i in range(8):
        out = (out << 1) | ((b >> i) & 1)
    return out


@dataclass
class PeSnapshot:
    pc: int
    regs: Tuple[int, int, int, int]
    flags: int          # {match, err, c, z}
    pin_out: int
    pin_oe: int
    halted: bool
    sp: int
    timer: int
    lstart: int
    lend: int
    lcnt: int
    ex_valid: bool
    ex_pc: int
    ex_ir: int


class PeCoreSim:
    """Exact cycle-accurate model of `pe_core.v` (standalone, pluggable PHY callbacks)."""

    def __init__(self, imem: List[int], lane_id: int = 0, has_crc: bool = False):
        self.imem = list(imem) + [0xF000] * max(0, 256 - len(imem))
        self.lane_id = lane_id & 0xFFFF
        self.has_crc = has_crc
        self.reset()

    def reset(self) -> None:
        # Architectural state
        self.r = [0, 0, 0, 0]
        self.z = 0
        self.c = 0
        self.err = 0
        self.match = 0
        self.timer = 0
        self.stack = [0, 0, 0, 0]
        self.sp = 0
        self.lstart = 0
        self.lend = 0
        self.lcnt = 0
        self.delay_cnt = 0
        self.halted = False

        # Base CSRs & pins
        self.clk_div = 0
        self.phy_cfg = 0
        self.pin_out = 0
        self.pin_oe = 0
        self.ev_stat = 0

        # Pipeline state (matches pe_core.v registers)
        self.pc_q = 0
        self.fe_valid_q = 0
        self.fe_pc_q = 0
        self.imem_rdata = 0  # synchronous SRAM output register

        # 2-entry skid queue: list of (ir, pc)
        self.skid: List[Tuple[int, int]] = []

        # External stimulus inputs (updated before step())
        self.pin_in = 0
        self.ext_ev = 0        # rising event pulses from PHY/XTRIG
        self.tx_rdy = 1
        self.tx_busy = 0
        self.tx_cnt = 0
        self.rx_rdy = 0
        self.rx_busy = 0
        self.rx_cnt = 0
        self.rx_head = 0
        self.xfer_rdy = 0
        self.xfer_rdata = 0
        self.barrier_release = 1
        self.ext_csr_rdata = 0
        self.crc_rdata = 0
        self.ts_val = 0

        # Outputs pulsed on last clock edge
        self.tx_push = False
        self.tx_data = 0
        self.tx_nbits = 0
        self.tx_flg = 0
        self.tx_mode = 0
        self.rx_pop = False
        self.rx_ctrl = False
        self.rx_nbits = 0
        self.rx_flg = 0
        self.trace_events: List[Tuple[int, int, int]] = []

    def flags_word(self) -> int:
        return (self.match << 3) | (self.err << 2) | (self.c << 1) | self.z

    def _effective_ev(self) -> int:
        # Live level bits OR'd with latched ev_stat: [0]RX_RDY [1]TX_RDY [6]TIMER
        ev = self.ev_stat
        if self.rx_rdy:
            ev |= 0x01
        if self.tx_rdy:
            ev |= 0x02
        if self.timer == 0:
            ev |= 0x40
        return ev & 0xFF

    def _read_csr(self, addr: int) -> int:
        if addr == 0x00:
            return self.flags_word()
        if addr == 0x01:
            return self.clk_div
        if addr == 0x02:
            return self.phy_cfg
        if addr == 0x03:
            return self.pin_in & 0xFF
        if addr == 0x04:
            return self.pin_out & 0xFF
        if addr == 0x05:
            return self.pin_oe & 0xFF
        if addr == 0x06:
            return self._effective_ev()
        if addr == 0x07:
            return ((self.tx_busy & 1) << 15) | ((self.rx_busy & 1) << 14) | ((self.rx_cnt & 0xF) << 8) | (self.tx_cnt & 0xF)
        if addr == 0x08:
            return self.lane_id
        return self.ext_csr_rdata & 0xFFFF

    def snapshot(self) -> PeSnapshot:
        if len(self.skid) > 0:
            ev, ep, ei = True, self.skid[0][1], self.skid[0][0]
        elif self.fe_valid_q:
            ev, ep, ei = True, self.fe_pc_q, self.imem_rdata
        else:
            ev, ep, ei = False, 0, 0
        return PeSnapshot(
            pc=self.pc_q,
            regs=tuple(self.r),
            flags=self.flags_word(),
            pin_out=self.pin_out,
            pin_oe=self.pin_oe,
            halted=self.halted,
            sp=self.sp,
            timer=self.timer,
            lstart=self.lstart,
            lend=self.lend,
            lcnt=self.lcnt,
            ex_valid=ev and not self.halted and self.delay_cnt == 0,
            ex_pc=ep,
            ex_ir=ei,
        )

    def step(self) -> None:
        """Advance exactly one rising clock edge, matching `pe_core.v`."""
        self.tx_push = False
        self.rx_pop = False
        self.rx_ctrl = False

        # Snapshot pre-edge inputs
        pc_now = self.pc_q
        fe_valid_now = self.fe_valid_q
        fe_pc_now = self.fe_pc_q
        fe_ir_now = self.imem_rdata & 0xFFFF
        skid_now = list(self.skid)
        halted_now = self.halted
        delay_now = self.delay_cnt
        timer_now = self.timer
        ev_now = self._effective_ev()

        # Synchronous SRAM always latches mem[pc_now] on posedge clk
        next_imem_rdata = self.imem[pc_now & 0xFF]

        # Timer countdown (free-running whenever > 0 and not halted)
        next_timer = timer_now
        timer_pulse = 0
        if not halted_now and timer_now > 0:
            next_timer = timer_now - 1
            if next_timer == 0:
                timer_pulse = 0x40

        # Next event status latch (external pulses + timer zero)
        next_ev_stat = (self.ev_stat | (self.ext_ev & 0xFF) | timer_pulse) & 0xFF

        # Determine execute candidate
        if halted_now:
            self.imem_rdata = next_imem_rdata
            return

        if len(skid_now) > 0:
            ex_ir, ex_pc = skid_now[0]
            ex_from_skid = True
            ex_avail = True
        elif fe_valid_now:
            ex_ir, ex_pc = fe_ir_now, fe_pc_now
            ex_from_skid = False
            ex_avail = True
        else:
            ex_ir, ex_pc = 0, 0
            ex_from_skid = False
            ex_avail = False

        # Decode stall condition
        delay_active = delay_now > 0
        ex_self_stall = False
        if not delay_active and ex_avail:
            op = (ex_ir >> 12) & 0xF
            if op == 0x4:  # TX
                mode2 = (ex_ir >> 8) & 3
                wait_done = (ex_ir >> 2) & 1
                if mode2 == 0:
                    if not self.tx_rdy:
                        ex_self_stall = True
                    elif wait_done and (self.tx_busy or self.tx_cnt > 0):
                        ex_self_stall = True
            elif op == 0x5:  # RX
                mode2 = (ex_ir >> 8) & 3
                if mode2 == 0 and not self.rx_rdy:
                    ex_self_stall = True
            elif op == 0x6:  # WAIT_EV
                ev_mask8 = (ex_ir >> 4) & 0xFF
                tmo = (ex_ir >> 3) & 1
                if (ev_now & ev_mask8) == 0 and not (tmo and timer_now == 0):
                    ex_self_stall = True
            elif op == 0xF:  # SYS BARRIER
                fn4 = (ex_ir >> 8) & 0xF
                if fn4 == 2 and not self.barrier_release:
                    ex_self_stall = True

        ex_retire = (not delay_active) and ex_avail and (not ex_self_stall)

        # Default next pipeline control
        take_branch = False
        branch_target = 0
        do_halt = False
        do_loop_zero = False
        new_lstart = self.lstart
        new_lend = self.lend
        new_lcnt = self.lcnt
        next_delay = delay_now - 1 if delay_active else 0

        # Execute retiring instruction
        if ex_retire:
            op = (ex_ir >> 12) & 0xF
            if op == 0x0:  # LDI
                rd = (ex_ir >> 10) & 3
                hi = (ex_ir >> 9) & 1
                keep = (ex_ir >> 8) & 1
                imm8 = ex_ir & 0xFF
                old = self.r[rd]
                if hi == 0 and keep == 0:
                    val = imm8
                elif hi == 0 and keep == 1:
                    val = (old & 0xFF00) | imm8
                elif hi == 1 and keep == 0:
                    val = (imm8 << 8) | (old & 0x00FF)
                else:
                    val = imm8 << 8
                self.r[rd] = val & 0xFFFF
                self.z = 1 if self.r[rd] == 0 else 0

            elif op == 0x1:  # ALU
                rd = (ex_ir >> 10) & 3
                rs = (ex_ir >> 8) & 3
                fn4 = (ex_ir >> 4) & 0xF
                imm4 = ex_ir & 0xF
                a, b = self.r[rd], self.r[rs]
                if fn4 == 0x0:  # MOV
                    res = b
                    self.r[rd] = res
                    self.z = 1 if res == 0 else 0
                elif fn4 == 0x1:  # ADD
                    s = a + b
                    self.r[rd] = s & 0xFFFF
                    self.c = 1 if s > 0xFFFF else 0
                    self.z = 1 if self.r[rd] == 0 else 0
                elif fn4 == 0x2:  # SUB
                    self.r[rd] = (a - b) & 0xFFFF
                    self.c = 1 if a < b else 0
                    self.z = 1 if self.r[rd] == 0 else 0
                elif fn4 == 0x3:  # AND
                    self.r[rd] = a & b
                    self.z = 1 if self.r[rd] == 0 else 0
                elif fn4 == 0x4:  # OR
                    self.r[rd] = a | b
                    self.z = 1 if self.r[rd] == 0 else 0
                elif fn4 == 0x5:  # XOR
                    self.r[rd] = a ^ b
                    self.z = 1 if self.r[rd] == 0 else 0
                elif fn4 == 0x6:  # NOT
                    self.r[rd] = (~b) & 0xFFFF
                    self.z = 1 if self.r[rd] == 0 else 0
                elif fn4 == 0x7:  # CMP
                    self.c = 1 if a < b else 0
                    self.z = 1 if a == b else 0
                elif fn4 == 0x8:  # ADDI
                    s = a + imm4
                    self.r[rd] = s & 0xFFFF
                    self.c = 1 if s > 0xFFFF else 0
                    self.z = 1 if self.r[rd] == 0 else 0
                elif fn4 == 0x9:  # SUBI
                    self.r[rd] = (a - imm4) & 0xFFFF
                    self.c = 1 if a < imm4 else 0
                    self.z = 1 if self.r[rd] == 0 else 0
                elif fn4 == 0xA:  # SHL
                    self.r[rd] = (a << imm4) & 0xFFFF
                    self.c = ((a >> (16 - imm4)) & 1) if imm4 > 0 else 0
                    self.z = 1 if self.r[rd] == 0 else 0
                elif fn4 == 0xB:  # SHR
                    self.r[rd] = (a >> imm4) & 0xFFFF
                    self.c = ((a >> (imm4 - 1)) & 1) if imm4 > 0 else 0
                    self.z = 1 if self.r[rd] == 0 else 0
                elif fn4 == 0xC:  # BITREV8
                    self.r[rd] = _bitrev8(b)
                    self.z = 1 if self.r[rd] == 0 else 0
                elif fn4 == 0xD:  # SWAPB
                    self.r[rd] = ((b & 0xFF) << 8) | ((b >> 8) & 0xFF)
                    self.z = 1 if self.r[rd] == 0 else 0
                elif fn4 == 0xE:  # BITTST
                    bit = (a >> imm4) & 1
                    self.c = bit
                    self.z = 0 if bit else 1
                elif fn4 == 0xF:  # CMPI
                    self.c = 1 if a < imm4 else 0
                    self.z = 1 if a == imm4 else 0

            elif op == 0x2:  # CSR
                rd = (ex_ir >> 10) & 3
                wr = (ex_ir >> 9) & 1
                addr8 = ex_ir & 0xFF
                if wr:
                    wdata = self.r[rd]
                    if addr8 == 0x00:
                        self.z = wdata & 1
                        self.c = (wdata >> 1) & 1
                        self.err = (wdata >> 2) & 1
                        self.match = (wdata >> 3) & 1
                    elif addr8 == 0x01:
                        self.clk_div = wdata
                    elif addr8 == 0x02:
                        self.phy_cfg = wdata
                    elif addr8 == 0x04:
                        self.pin_out = wdata & 0xFF
                    elif addr8 == 0x05:
                        self.pin_oe = wdata & 0xFF
                    elif addr8 == 0x06:
                        next_ev_stat &= ~(wdata & 0xFF)
                else:
                    val = self._read_csr(addr8)
                    self.r[rd] = val & 0xFFFF
                    self.z = 1 if self.r[rd] == 0 else 0

            elif op == 0x3:  # PIN
                rd = (ex_ir >> 10) & 3
                op3 = (ex_ir >> 7) & 7
                sel3 = (ex_ir >> 4) & 7
                imm4 = ex_ir & 0xF
                bit = 1 << sel3
                if op3 == 0:  # RD
                    pv = (self.pin_in >> sel3) & 1
                    self.r[rd] = pv
                    self.z = 0 if pv else 1
                elif op3 == 1:  # SET
                    self.pin_out = (self.pin_out | bit) & 0xFF
                elif op3 == 2:  # CLR
                    self.pin_out = (self.pin_out & ~bit) & 0xFF
                elif op3 == 3:  # TGL
                    self.pin_out = (self.pin_out ^ bit) & 0xFF
                elif op3 == 4:  # OE
                    if imm4 & 1:
                        self.pin_oe = (self.pin_oe | bit) & 0xFF
                    else:
                        self.pin_oe = (self.pin_oe & ~bit) & 0xFF
                elif op3 == 5:  # OUT
                    if imm4 & 1:
                        self.pin_out = (self.pin_out | bit) & 0xFF
                    else:
                        self.pin_out = (self.pin_out & ~bit) & 0xFF
                # 6/7 GLITCH hooks: no-op on lean lane

            elif op == 0x4:  # TX
                rs = (ex_ir >> 10) & 3
                mode2 = (ex_ir >> 8) & 3
                nbits4 = (ex_ir >> 4) & 0xF
                flg4 = ex_ir & 0xF
                if mode2 == 0:
                    self.tx_push = True
                    self.tx_data = self.r[rs]
                    self.tx_nbits = nbits4
                    self.tx_flg = flg4
                    self.tx_mode = mode2
                elif mode2 == 1:
                    if self.tx_rdy:
                        self.tx_push = True
                        self.tx_data = self.r[rs]
                        self.tx_nbits = nbits4
                        self.tx_flg = flg4
                        self.tx_mode = mode2
                    else:
                        self.err = 1
                elif mode2 in (2, 3):
                    self.tx_mode = mode2
                    self.tx_nbits = nbits4
                    self.tx_flg = flg4

            elif op == 0x5:  # RX
                rd = (ex_ir >> 10) & 3
                mode2 = (ex_ir >> 8) & 3
                nbits4 = (ex_ir >> 4) & 0xF
                flg4 = ex_ir & 0xF
                if mode2 == 0:
                    self.rx_pop = True
                    self.r[rd] = self.rx_head & 0xFFFF
                    self.z = 1 if self.r[rd] == 0 else 0
                elif mode2 == 1:
                    if self.rx_rdy:
                        self.rx_pop = True
                        self.r[rd] = self.rx_head & 0xFFFF
                        self.z = 1 if self.r[rd] == 0 else 0
                    else:
                        self.err = 1
                elif mode2 == 2:
                    if self.rx_rdy:
                        self.r[rd] = self.rx_head & 0xFFFF
                        self.z = 1 if self.r[rd] == 0 else 0
                    else:
                        self.err = 1
                elif mode2 == 3:
                    self.rx_ctrl = True
                    self.rx_nbits = nbits4
                    self.rx_flg = flg4

            elif op == 0x6:  # WAIT_EV
                ev_mask8 = (ex_ir >> 4) & 0xFF
                tmo = (ex_ir >> 3) & 1
                clr = (ex_ir >> 2) & 1
                rd = ex_ir & 3
                matched = ev_now & ev_mask8
                if matched != 0:
                    self.r[rd] = matched
                    self.z = 0
                    if clr:
                        next_ev_stat &= ~matched
                else:
                    # Timeout fired (tmo == 1 and timer_now == 0)
                    self.r[rd] = 0
                    self.z = 1
                    self.err = 1

            elif op == 0x7:  # DISPATCH
                mask4 = (ex_ir >> 8) & 0xF
                base8 = ex_ir & 0xFF
                m = ev_now & mask4
                if m:
                    for idx in range(4):
                        if (m >> idx) & 1:
                            take_branch = True
                            branch_target = (base8 + idx) & 0xFF
                            break

            elif op == 0x8:  # XFER
                rd = (ex_ir >> 10) & 3
                op2 = (ex_ir >> 8) & 3
                nb = (ex_ir >> 5) & 1
                if op2 == 1:  # POP
                    if self.xfer_rdy or not nb:
                        self.r[rd] = self.xfer_rdata & 0xFFFF
                        self.z = 1 if self.r[rd] == 0 else 0
                    else:
                        self.err = 1
                elif op2 == 3:  # TS
                    self.r[rd] = self.ts_val & 0xFFFF
                    self.z = 1 if self.r[rd] == 0 else 0

            elif op == 0x9:  # JMP
                cond4 = (ex_ir >> 8) & 0xF
                addr8 = ex_ir & 0xFF
                cond_map = [
                    True,
                    bool(self.z),
                    not bool(self.z),
                    bool(self.c),
                    not bool(self.c),
                    bool(self.err),
                    not bool(self.err),
                    bool(self.match),
                    bool(ev_now & 0x01),
                    bool(ev_now & 0x02),
                    bool(self.pin_in & 1),
                    not bool(self.pin_in & 1),
                    bool(ev_now & 0x20),
                    bool(self.xfer_rdy),
                    timer_now == 0,
                    bool(ev_now & 0x80),
                ]
                if cond_map[cond4]:
                    take_branch = True
                    branch_target = addr8

            elif op == 0xA:  # LOOP
                rs = (ex_ir >> 10) & 3
                use_reg = (ex_ir >> 9) & 1
                cnt4 = (ex_ir >> 5) & 0xF
                len5 = ex_ir & 0x1F
                new_lstart = (ex_pc + 1) & 0xFF
                new_lend = (ex_pc + len5 + 1) & 0xFF
                new_lcnt = (self.r[rs] & 0xFF) if use_reg else cnt4
                if len5 == 0 and new_lcnt > 0:
                    do_loop_zero = True

            elif op == 0xB:  # DELAY
                use_reg = (ex_ir >> 11) & 1
                if use_reg:
                    rs = (ex_ir >> 8) & 3
                    rv = self.r[rs]
                    next_delay = (rv - 1) if rv > 0 else 0
                else:
                    imm10 = ex_ir & 0x3FF
                    next_delay = imm10

            elif op == 0xC:  # CRC
                rd = (ex_ir >> 10) & 3
                if self.has_crc:
                    self.r[rd] = self.crc_rdata & 0xFFFF
                    self.z = 1 if self.r[rd] == 0 else 0
                else:
                    self.err = 1

            elif op == 0xD:  # TRACE
                rs = (ex_ir >> 10) & 3
                fn4 = (ex_ir >> 6) & 0xF
                tag2 = (ex_ir >> 4) & 3
                self.trace_events.append((fn4, tag2, self.r[rs]))

            elif op == 0xE:  # CALL / RET
                is_ret = (ex_ir >> 11) & 1
                addr8 = ex_ir & 0xFF
                if is_ret:
                    if self.sp > 0:
                        self.sp -= 1
                        take_branch = True
                        branch_target = self.stack[self.sp]
                    else:
                        self.err = 1
                else:
                    if self.sp < 4:
                        self.stack[self.sp] = (ex_pc + 1) & 0xFF
                        self.sp += 1
                    else:
                        self.err = 1
                    take_branch = True
                    branch_target = addr8

            elif op == 0xF:  # SYS
                fn4 = (ex_ir >> 8) & 0xF
                imm4 = ex_ir & 0xF
                if fn4 == 1:  # HALT
                    do_halt = True
                elif fn4 == 3:  # TIMER_LD
                    next_timer = self.r[imm4 & 3]
                elif fn4 == 4:  # TIMER_RD
                    self.r[imm4 & 3] = timer_now
                    self.z = 1 if timer_now == 0 else 0
                elif fn4 == 5:  # CLR_FLAGS
                    self.z = 0
                    self.c = 0
                    self.err = 0
                    self.match = 0

        # Capture pre-edge loop regs (matches Verilog NBA semantics in fetch_en)
        lstart_now = self.lstart
        lend_now = self.lend
        lcnt_now = self.lcnt

        # Update architectural control registers
        self.timer = next_timer
        self.ev_stat = next_ev_stat
        self.delay_cnt = next_delay
        self.lstart = new_lstart
        self.lend = new_lend
        self.lcnt = new_lcnt

        # Update pipeline / skid / fetch state (EXACT match to pe_core.v)
        if do_halt:
            self.halted = True
            self.pc_q = ex_pc
            self.fe_valid_q = 0
            self.skid = []
            self.imem_rdata = next_imem_rdata
            return

        if take_branch:
            self.pc_q = branch_target
            self.fe_valid_q = 0
            self.skid = []
            self.imem_rdata = next_imem_rdata
            return

        if do_loop_zero:
            # Flush prefetched pc_q=L+2 and restart cleanly at L+1 with exact lcnt
            self.pc_q = new_lstart
            self.fe_valid_q = 0
            self.skid = []
            self.imem_rdata = next_imem_rdata
            return

        # Normal skid FIFO update: push arriving fe_ir_now if valid, pop head if ex_retire
        new_skid = list(skid_now)
        if ex_retire and ex_from_skid:
            new_skid.pop(0)
        if fe_valid_now:
            if not (ex_retire and not ex_from_skid):
                new_skid.append((fe_ir_now, fe_pc_now))
        self.skid = new_skid

        # Issue next fetch if stall-free and skid queue won't overflow (len <= 1)
        fetch_en = (not delay_active) and (not ex_self_stall) and (len(new_skid) <= 1)
        if fetch_en:
            self.fe_valid_q = 1
            self.fe_pc_q = pc_now
            if lcnt_now > 0 and pc_now == lend_now:
                self.pc_q = lstart_now
                self.lcnt = lcnt_now - 1
            else:
                self.pc_q = (pc_now + 1) & 0xFF
        else:
            self.fe_valid_q = 0

        self.imem_rdata = next_imem_rdata
