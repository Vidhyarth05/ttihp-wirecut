# SPDX-FileCopyrightText: © 2026 Vidhyarth05
# SPDX-License-Identifier: Apache-2.0
"""
Heavy PHY unit verification suite:
  1. Golden CRC vectors: USB CRC-5 (0x0C), USB CRC-16 (0x800D), CAN CRC-15 (0x0000),
     and Ethernet CRC-32 (vs zlib.crc32 + residue 0xC704DD7B).
  2. Dual-stage sync + byte-offset field matcher: exact closing-bit trigger with
     0-cycle jitter across multiple offsets, silent on mask mismatch.
  3. Speculative TX atomic commit / fail-closed tail-poison:
     - valid commit -> valid Ethernet CRC-32 verified by zlib.crc32
     - poison -> inverted CRC rejected by zlib.crc32
     - simultaneous commit + poison -> fail-closed poisoned CRC
     - missing/late commit -> fail-closed poisoned CRC
"""

import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

CLK_NS = 16.666  # 60 MHz


async def init_dut(dut):
    dut.ext_csr_req.value = 0
    dut.ext_csr_wr.value = 0
    dut.ext_csr_addr.value = 0
    dut.ext_csr_wdata.value = 0
    dut.tx_push.value = 0
    dut.tx_oob.value = 0
    dut.tx_ctrl.value = 0
    dut.tx_data.value = 0
    dut.tx_nbits.value = 7
    dut.tx_flg.value = 0
    dut.rx_pop.value = 0
    dut.rx_ctrl.value = 0
    dut.rx_nbits.value = 0
    dut.rx_flg.value = 0
    dut.crc_req.value = 0
    dut.crc_fn.value = 0
    dut.crc_nbits.value = 0
    dut.crc_wdata.value = 0
    dut.core_pin_out.value = 0
    dut.core_pin_oe.value = 0
    dut.pin_in.value = 0x01  # USB idle J
    dut.hw_tx_launch.value = 0
    dut.spec_commit.value = 0
    dut.spec_poison.value = 0
    dut.rst_n.value = 0
    for _ in range(4):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)


async def csr_wr(dut, addr, val):
    dut.ext_csr_req.value = 1
    dut.ext_csr_wr.value = 1
    dut.ext_csr_addr.value = addr
    dut.ext_csr_wdata.value = val & 0xFFFF
    await RisingEdge(dut.clk)
    dut.ext_csr_req.value = 0
    dut.ext_csr_wr.value = 0


async def crc_op(dut, fn, wdata=0):
    dut.crc_req.value = 1
    dut.crc_fn.value = fn
    dut.crc_wdata.value = wdata & 0xFFFF
    await Timer(1, unit="ps")
    rdata = dut.crc_rdata.value.to_unsigned()
    err = int(dut.crc_err.value)
    await RisingEdge(dut.clk)
    dut.crc_req.value = 0
    return rdata, err


def bitrev(v, w):
    r = 0
    for i in range(w):
        r = (r << 1) | ((v >> i) & 1)
    return r


def py_crc(bits, width, poly, init, ref_in, ref_out, xor_out):
    mask = (1 << width) - 1
    lfsr = init & mask
    rp = bitrev(poly, width)
    for b in bits:
        if ref_in:
            fb = (lfsr ^ b) & 1
            lfsr = (lfsr >> 1) ^ (rp if fb else 0)
        else:
            fb = ((lfsr >> (width - 1)) ^ b) & 1
            lfsr = ((lfsr << 1) ^ (poly if fb else 0)) & mask
    out = bitrev(lfsr, width) if (ref_in != ref_out) else lfsr
    if xor_out:
        out ^= mask
    return out


async def feed_crc_bits(dut, bits):
    await crc_op(dut, 0)  # RST
    for b in bits:
        await crc_op(dut, 1, b)  # FEED


@cocotb.test()
async def test_golden_crc_vectors(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    await init_dut(dut)

    # 1. USB CRC-5 (poly=0x05, init=0x1F, ref=1/1, xor=1, residue=0x0C)
    await csr_wr(dut, 0x45, 5 | (1 << 6) | (1 << 7) | (1 << 8))
    await csr_wr(dut, 0x46, 0x05)
    await csr_wr(dut, 0x47, 0)
    await csr_wr(dut, 0x48, 0x1F)
    await csr_wr(dut, 0x49, 0)
    await csr_wr(dut, 0x4A, 0x0C)
    await csr_wr(dut, 0x4B, 0)
    for tok in (0x000, 0x02A, 0x7FF):
        bits = [(tok >> i) & 1 for i in range(11)]
        exp = py_crc(bits, 5, 0x05, 0x1F, True, True, True)
        await feed_crc_bits(dut, bits)
        lo, _ = await crc_op(dut, 2)
        assert lo == exp, f"USB CRC-5 mismatch tok={tok:#x}: got {lo:#x}, exp {exp:#x}"
        # Append CRC bits LSB-first and verify residue == 0x0C
        for i in range(5):
            await crc_op(dut, 1, (exp >> i) & 1)
        _, err = await crc_op(dut, 4)
        assert err == 0, f"USB CRC-5 residue check failed tok={tok:#x}"
        # Corrupt 1 bit -> must fail
        await feed_crc_bits(dut, bits + [((exp >> i) & 1) ^ (i == 0) for i in range(5)])
        _, err = await crc_op(dut, 4)
        assert err == 1, "USB CRC-5 failed to reject corrupted bit"
    dut._log.info("CRC PASS: USB CRC-5 (residue 0x0C)")

    # 2. USB CRC-16 (poly=0x8005, init=0xFFFF, ref=1/1, xor=1, residue=0x800D)
    await csr_wr(dut, 0x45, 16 | (1 << 6) | (1 << 7) | (1 << 8))
    await csr_wr(dut, 0x46, 0x8005)
    await csr_wr(dut, 0x48, 0xFFFF)
    await csr_wr(dut, 0x4A, 0x800D)
    payload = bytes([0x01, 0x02, 0xFF, 0xFF, 0x5A])
    bits = [(byte >> i) & 1 for byte in payload for i in range(8)]
    exp = py_crc(bits, 16, 0x8005, 0xFFFF, True, True, True)
    await feed_crc_bits(dut, bits)
    lo, _ = await crc_op(dut, 2)
    assert lo == exp, f"USB CRC-16 mismatch: got {lo:#06x}, exp {exp:#06x}"
    for i in range(16):
        await crc_op(dut, 1, (exp >> i) & 1)
    _, err = await crc_op(dut, 4)
    assert err == 0, "USB CRC-16 residue check failed"
    dut._log.info(f"CRC PASS: USB CRC-16 = {lo:#06x} (residue 0x800D)")

    # 3. CAN CRC-15 (poly=0x4599, init=0x0000, ref=0/0, xor=0, residue=0x0000)
    await csr_wr(dut, 0x45, 15)
    await csr_wr(dut, 0x46, 0x4599)
    await csr_wr(dut, 0x48, 0x0000)
    await csr_wr(dut, 0x4A, 0x0000)
    cbytes = bytes([0x05, 0x55, 0xAA, 0xFF, 0x00])
    cbits = [(byte >> i) & 1 for byte in cbytes for i in range(7, -1, -1)]
    exp = py_crc(cbits, 15, 0x4599, 0x0000, False, False, False)
    await feed_crc_bits(dut, cbits)
    lo, _ = await crc_op(dut, 2)
    assert lo == exp, f"CAN CRC-15 mismatch: got {lo:#06x}, exp {exp:#06x}"
    for i in range(14, -1, -1):
        await crc_op(dut, 1, (exp >> i) & 1)
    _, err = await crc_op(dut, 4)
    assert err == 0, "CAN CRC-15 residue check failed"
    dut._log.info(f"CRC PASS: CAN CRC-15 = {lo:#06x} (residue 0x0000)")

    # 4. Ethernet CRC-32 (poly=0x04C11DB7, init=0xFFFFFFFF, ref=1/1, xor=1, vs zlib.crc32)
    await csr_wr(dut, 0x45, 32 | (1 << 6) | (1 << 7) | (1 << 8))
    await csr_wr(dut, 0x46, 0x1DB7)
    await csr_wr(dut, 0x47, 0x04C1)
    await csr_wr(dut, 0x48, 0xFFFF)
    await csr_wr(dut, 0x49, 0xFFFF)
    await csr_wr(dut, 0x4A, 0xDD7B)
    await csr_wr(dut, 0x4B, 0xC704)
    ebytes = b"123456789"
    ebits = [(byte >> i) & 1 for byte in ebytes for i in range(8)]
    exp32 = zlib.crc32(ebytes) & 0xFFFFFFFF
    await feed_crc_bits(dut, ebits)
    lo, _ = await crc_op(dut, 2)
    hi, _ = await crc_op(dut, 3)
    got32 = (hi << 16) | lo
    assert got32 == exp32, f"ETH CRC-32 mismatch: got {got32:#010x}, zlib {exp32:#010x}"
    fcs = exp32.to_bytes(4, "little")
    for byte in fcs:
        for i in range(8):
            await crc_op(dut, 1, (byte >> i) & 1)
    _, err = await crc_op(dut, 4)
    assert err == 0, "ETH CRC-32 residue check failed"
    dut._log.info(f"CRC PASS: ETH CRC-32 = {got32:#010x} == zlib.crc32 (residue 0xC704DD7B)")


@cocotb.test()
async def test_offset_field_matcher_zero_jitter(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    await init_dut(dut)

    # NRZ mode, fast_div=1, LSB-first, rx_en=1
    await csr_wr(dut, 0x40, 0 | (1 << 3) | (1 << 4) | (1 << 10) | (1 << 12))
    await csr_wr(dut, 0x43, 0xD500)  # Stage A sync: 0xD5 in [15:8]
    await csr_wr(dut, 0x44, 0xFF00)

    def send_byte_bits(b):
        return [(b >> i) & 1 for i in range(8)]

    frame = [0x55, 0x55, 0xD5, 0x11, 0x22, 0x08, 0x00, 0xCA, 0xFE, 0x99, 0x88]

    latencies = []
    for offset, target_val, mask, expect_hit in [
        (0, 0x1122, 0xFFFF, True),
        (2, 0x0800, 0xFFFF, True),
        (4, 0xCAFE, 0xFFFF, True),
        (2, 0x0806, 0xFFFF, False),
        (2, 0x0800, 0xFF00, True),
    ]:
        await csr_wr(dut, 0x4C, offset | (1 << 8))
        await csr_wr(dut, 0x4D, target_val)
        await csr_wr(dut, 0x4E, mask)

        # Arm Stage A sync matcher
        dut.pin_in.value = 0
        dut.rx_ctrl.value = 1
        dut.rx_flg.value = 1
        await RisingEdge(dut.clk)
        dut.rx_ctrl.value = 0
        dut.rx_flg.value = 0

        # Drive NRZ bits at 1 bit per clk (wait 2 cyc for 2-FF sync)
        bit_seq = [b for byte in frame for b in send_byte_bits(byte)]
        closing_bit_idx = (3 + offset + 2) * 8 - 1  # sync(3) + offset + 2 bytes
        hit_cyc = None
        for cyc, b in enumerate(bit_seq + [0] * 12):
            dut.pin_in.value = b
            await RisingEdge(dut.clk)
            await Timer(1, unit="ps")
            if int(dut.field_match_trig.value):
                assert hit_cyc is None, "Multiple triggers fired!"
                hit_cyc = cyc

        if expect_hit:
            assert hit_cyc is not None, (
                f"Expected field_match_trig for offset={offset} val={target_val:#06x} "
                f"(locked={int(dut.dut.rx_pat_locked_q.value)} pat={dut.dut.rx_pat_q.value.to_unsigned():#06x} "
                f"bcnt={dut.dut.rx_byte_cnt_q.value.to_unsigned()} fld_hi={dut.dut.fld_hi_q.value.to_unsigned():#04x})"
            )
            lat = hit_cyc - closing_bit_idx
            latencies.append(lat)
        else:
            assert hit_cyc is None, f"Unexpected trigger on mismatch offset={offset} val={target_val:#06x}"

    assert len(set(latencies)) == 1, f"Non-zero trigger jitter! latencies={latencies}"
    dut._log.info(f"FIELD MATCHER PASS: 0-cycle jitter across offsets 0/2/4, constant latency={latencies[0]} cyc")


@cocotb.test()
async def test_speculative_tx_commit_and_poison(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    await init_dut(dut)

    # Configure Ethernet CRC-32 + NRZ LSB-first + auto_crc_tx + spec_tx_en + hw_launch_en
    await csr_wr(dut, 0x45, 32 | (1 << 6) | (1 << 7) | (1 << 8))
    await csr_wr(dut, 0x46, 0x1DB7)
    await csr_wr(dut, 0x47, 0x04C1)
    await csr_wr(dut, 0x48, 0xFFFF)
    await csr_wr(dut, 0x49, 0xFFFF)
    await csr_wr(dut, 0x4A, 0xDD7B)
    await csr_wr(dut, 0x4B, 0xC704)
    # NRZ, fast_div=2 (2 cyc/bit), LSB-first, auto_crc_tx
    await csr_wr(dut, 0x40, 0 | (1 << 3) | (2 << 4) | (1 << 12) | (1 << 13))

    payload = [0xDE, 0xAD, 0xBE, 0xEF]
    valid_crc32 = zlib.crc32(bytes(payload)) & 0xFFFFFFFF

    for case in ("commit", "poison", "both_simul", "missing"):
        # Clear CRC + arm spec TX
        await crc_op(dut, 0)
        await csr_wr(dut, 0x4C, (1 << 9) | (1 << 10) | (1 << 11))  # spec_tx_en | hw_launch_en | spec_arm

        # Pre-stage 4 bytes
        for b in payload:
            dut.tx_push.value = 1
            dut.tx_data.value = b
            dut.tx_nbits.value = 7
            dut.tx_flg.value = 1
            await RisingEdge(dut.clk)
        dut.tx_push.value = 0

        # Queue CRC_EMIT
        await crc_op(dut, 5)

        # Launch zero-CPU via hw_tx_launch and sample every emitted NRZ bit
        dut.hw_tx_launch.value = 1
        await RisingEdge(dut.clk)
        dut.hw_tx_launch.value = 0

        bits = []
        oe_cycles = 0
        saw_tx = False
        for cyc in range(300):
            if cyc == 10:
                if case == "commit":
                    dut.spec_commit.value = 1
                elif case == "poison":
                    dut.spec_poison.value = 1
                elif case == "both_simul":
                    dut.spec_commit.value = 1
                    dut.spec_poison.value = 1
            elif cyc == 11:
                dut.spec_commit.value = 0
                dut.spec_poison.value = 0

            await RisingEdge(dut.clk)
            await Timer(1, unit="ps")
            if dut.pin_oe.value.to_unsigned() & 1:
                saw_tx = True
                oe_cycles += 1
                # First bit driven after 2 oe_cycles; subsequent bits every 2 cycles
                if oe_cycles >= 3 and (oe_cycles % 2 == 1):
                    bits.append(dut.pin_out.value.to_unsigned() & 1)
            elif saw_tx:
                # Capture last bit that was held on the final edge
                if oe_cycles >= 3 and (oe_cycles % 2 == 0):
                    bits.append(dut.pin_out.value.to_unsigned() & 1)
                break

        # Extract last 32 bits as FCS (LSB-first)
        assert len(bits) >= 64, f"{case}: too few TX bits ({len(bits)})"
        fcs_bits = bits[-32:]
        fcs_val = sum(b << i for i, b in enumerate(fcs_bits))
        if case == "commit":
            assert fcs_val == valid_crc32, f"commit: FCS {fcs_val:#010x} != valid {valid_crc32:#010x}"
        else:
            assert fcs_val == (valid_crc32 ^ 0xFFFFFFFF), (
                f"{case}: FCS {fcs_val:#010x} != poisoned {valid_crc32 ^ 0xFFFFFFFF:#010x}"
            )
        dut._log.info(f"SPEC TX PASS ({case:10s}): FCS={fcs_val:#010x} (valid={valid_crc32:#010x})")
