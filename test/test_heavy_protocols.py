# SPDX-FileCopyrightText: © 2026 Vidhyarth05
# SPDX-License-Identifier: Apache-2.0
"""
Phase 2 Stretch Protocols & 2-Lane Speculative Cut-Through Verification Suite.

Uses REAL assembled firmware (sw/wirecut_asm.py -> imem0/imem1) and INDEPENDENT
Python wire-level golden models:
  1. Low-Speed USB 1.5 Mbps Device (usb_ls.asm):
     OUT token (CRC-5) + DATA0 (0xFF stuffed, CRC-16) + EOP -> NRZI ACK + EOP.
     Tested at nominal, +1.5% drift, -1.5% drift, and bad CRC-5 / bad CRC-16.
  2. 10BASE-T Ethernet 10 Mbps Manchester (eth_10baset.asm):
     Preamble + SFD 0xD5 + MACs + EtherType + payload + CRC-32 + TP_IDL.
     Tested at nominal, +100 ppm, -100 ppm, and bad FCS; verifies HW CRC-32 reply
     + TP_IDL + 100 ns (6-cycle) NLP link pulse.
  3. CAN 2.0A 1 Mbps (can.asm):
     Standard 11-bit ID frame with 0x00/0xFF payload (N=5 stuffing), CRC-15,
     delimiter, and dominant ACK slot. Tested at nominal, ±1.0% drift, and bad CRC.
  4. 2-Lane Speculative Cut-Through Benchmark (eth_cutthrough_rx.asm + eth_cutthrough_tx.asm):
     Streams 20 mixed frames (valid-FCS match, corrupted-FCS match, non-match).
     Verifies PE1 launches mid-frame BEFORE PE0 finishes RX, valid matches emit
     valid zlib.crc32 FCS, corrupted matches are tail-poisoned (~valid_crc32),
     and trigger-to-TX-wire latency has 0-cycle jitter (min == max).
"""

import statistics
import sys
import zlib
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "sw"))
from wirecut_asm import assemble  # noqa: E402

CLK_HZ = 60_000_000
CLK_NS = 16.666  # 60 MHz (ps-precision representable)


# ---- Independent Python Golden Helpers ----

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


def bytes_to_lsb_bits(data):
    return [(b >> i) & 1 for b in data for i in range(8)]


def usb_stuff(bits):
    out = []
    ones = 0
    for b in bits:
        out.append(b)
        if b:
            ones += 1
            if ones == 6:
                out.append(0)
                ones = 0
        else:
            ones = 0
    return out


def nrzi_encode(bits, start_sym=1):
    """USB NRZI: 0 toggles, 1 holds. J=1, K=0."""
    syms = []
    s = start_sym
    for b in bits:
        if b == 0:
            s ^= 1
        syms.append(s)
    return syms


def nrzi_decode(syms, start_sym=1):
    bits = []
    prev = start_sym
    for s in syms:
        bits.append(1 if s == prev else 0)
        prev = s
    return bits


def can_stuff(bits):
    out = []
    run = 0
    last = None
    for b in bits:
        out.append(b)
        if b == last:
            run += 1
        else:
            last = b
            run = 1
        if run == 5:
            inv = 1 - b
            out.append(inv)
            last = inv
            run = 1
    return out


def manchester_encode_ieee(bits):
    """IEEE 802.3 Manchester: 0 = H->L (1,0), 1 = L->H (0,1)."""
    halves = []
    for b in bits:
        if b == 0:
            halves.extend([1, 0])
        else:
            halves.extend([0, 1])
    return halves


def manchester_decode_samples(samples, half_cyc=3):
    """Decode IEEE 802.3 Manchester waveform (list of 0/1 per clock cycle).
    Skips the initial idle half-bit startup interval before edge-tracking."""
    if len(samples) <= half_cyc:
        return [], None
    s = samples[half_cyc:]
    bits = []
    i = 1
    first_toggle = None
    blind = 0
    while i < len(s):
        if blind > 0:
            blind -= 1
            i += 1
            continue
        if s[i] != s[i - 1]:
            if first_toggle is None:
                first_toggle = i + half_cyc
            # Mid-bit edge: 1->0 is bit 0, 0->1 is bit 1
            bits.append(s[i])
            blind = half_cyc + 1
        i += 1
    return bits, first_toggle


def load_imem(imem, asm_name):
    src = (REPO_ROOT / "firmware" / asm_name).read_text()
    words, _ = assemble(src)
    assert len(words) <= 256, f"{asm_name} too large: {len(words)}"
    for i in range(256):
        imem[i].value = words[i] if i < len(words) else 0
    return len(words)


async def reset_dut(dut, pin0_idle=0x01, pin1_idle=0x00):
    dut.pin0_in.value = pin0_idle
    dut.pin1_in.value = pin1_idle
    dut.rst_n.value = 0
    for _ in range(5):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)


async def drive_usb_packet(dut, pkt_syms, bit_cyc_float):
    """Drive differential LS USB symbols (J=(0,1)=>pin=0b10, K=(1,0)=>pin=0b01, SE0=(0,0)=>pin=0b00)
    plus EOP (2 SE0 + 1 J) with fractional-cycle clock drift support."""
    acc = 0.0
    for s in pkt_syms:
        # LS USB: J=1 => D+=0,D-=1 (0b10); K=0 => D+=1,D-=0 (0b01)
        pin_val = 0b10 if s == 1 else 0b01
        acc += bit_cyc_float
        n = int(round(acc))
        acc -= n
        dut.pin0_in.value = pin_val
        for _ in range(n):
            await RisingEdge(dut.clk)
    # EOP: 2 bit times SE0 + 1 bit time J
    for pin_val, mult in ((0b00, 2), (0b10, 1)):
        acc += bit_cyc_float * mult
        n = int(round(acc))
        acc -= n
        dut.pin0_in.value = pin_val
        for _ in range(n):
            await RisingEdge(dut.clk)


def build_usb_out_token(addr=0x05, endp=0x2, bad_crc=False):
    val = (addr & 0x7F) | ((endp & 0xF) << 7)
    addr_bits = [(val >> i) & 1 for i in range(11)]
    crc5 = py_crc(addr_bits, 5, 0x05, 0x1F, True, True, True)
    if bad_crc:
        crc5 ^= 0x01
    crc_bits = [(crc5 >> i) & 1 for i in range(5)]
    sync_pid = bytes_to_lsb_bits([0x80, 0xE1])
    return nrzi_encode(usb_stuff(sync_pid + addr_bits + crc_bits))


def build_usb_data0(payload, bad_crc=False):
    pbits = bytes_to_lsb_bits(payload)
    crc16 = py_crc(pbits, 16, 0x8005, 0xFFFF, True, True, True)
    if bad_crc:
        crc16 ^= 0x0001
    cbits = [(crc16 >> i) & 1 for i in range(16)]
    sync_pid = bytes_to_lsb_bits([0x80, 0xC3])
    return nrzi_encode(usb_stuff(sync_pid + pbits + cbits))


# ---- Test 1: Low-Speed USB 1.5 Mbps Device ----

@cocotb.test()
async def test_usb_ls_device(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    nwords = load_imem(dut.imem0, "usb_ls.asm")
    load_imem(dut.imem1, "eth_cutthrough_tx.asm")  # idle
    dut._log.info(f"Loaded usb_ls.asm ({nwords} / 256 words)")

    for label, drift_pct, bad_crc_tok, bad_crc_data in [
        ("nominal", 0.0, False, False),
        ("+1.5%_drift", +1.5, False, False),
        ("-1.5%_drift", -1.5, False, False),
        ("bad_crc5", 0.0, True, False),
        ("bad_crc16", 0.0, False, True),
    ]:
        await reset_dut(dut, pin0_idle=0b10)  # USB LS idle J
        # Give firmware time to configure CSRs
        for _ in range(80):
            await RisingEdge(dut.clk)

        bit_cyc = 40.0 / (1.0 + drift_pct / 100.0)
        tok_syms = build_usb_out_token(addr=0x15, endp=0x3, bad_crc=bad_crc_tok)
        # Payload includes consecutive 0xFF bytes to force N=6 USB bit-stuffing!
        data_syms = build_usb_data0([0xFF, 0xFF, 0x5A, 0xFF], bad_crc=bad_crc_data)

        # Monitor PE0 TX concurrently so fast ACK during DATA0 EOP is never missed
        tx_bursts = []
        cur = []
        se0_seen = False
        done_usb = False

        async def mon_usb_tx():
            nonlocal se0_seen
            while not done_usb:
                await RisingEdge(dut.clk)
                await Timer(1, unit="ps")
                oe = dut.pin0_oe.value.to_unsigned() & 0x3
                out = dut.pin0_out.value.to_unsigned() & 0x3
                if oe == 0x3:
                    cur.append(out)
                    if out == 0b00:
                        se0_seen = True
                elif cur:
                    tx_bursts.append(list(cur))
                    cur.clear()

        mon_task = cocotb.start_soon(mon_usb_tx())
        await drive_usb_packet(dut, tok_syms, bit_cyc)
        # Inter-packet idle J (~4 bit times)
        for _ in range(160):
            await RisingEdge(dut.clk)
        await drive_usb_packet(dut, data_syms, bit_cyc)
        for _ in range(1500):
            await RisingEdge(dut.clk)
            if int(dut.pe0_halted.value):
                break
        done_usb = True
        await mon_task

        tx_oe_seen = len(tx_bursts) > 0
        halted = int(dut.pe0_halted.value)
        err_flag = (dut.pe0_flags.value.to_unsigned() >> 2) & 1

        if bad_crc_tok or bad_crc_data:
            assert not tx_oe_seen, f"USB {label}: ACK must be suppressed on bad CRC!"
            assert halted == 1 and err_flag == 1, f"USB {label}: expected halt with ERR=1 (halted={halted}, err={err_flag})"
            dut._log.info(f"USB LS PASS ({label:12s}): ACK suppressed, halted with ERR=1")
        else:
            assert tx_oe_seen, f"USB {label}: expected ACK transmission (halted={halted}, flags={dut.pe0_flags.value.to_unsigned():#x})"
            assert se0_seen, f"USB {label}: missing USB EOP (SE0)"
            # burst[0] = 16 bits of SYNC (0x80) + ACK (0xD2) at 40 cyc/bit
            # (with 1st bit held across the initial NCO startup tick)
            data_burst = tx_bursts[0]
            assert len(data_burst) >= 16 * 40 - 4, f"USB {label}: ACK burst too short ({len(data_burst)} cyc)"
            # Decode run lengths relative to 40 cyc/bit, skipping leading startup J if present
            runs = []
            pv, rcnt = data_burst[0], 0
            for x in data_burst:
                if x == pv:
                    rcnt += 1
                else:
                    runs.append((pv, rcnt))
                    pv, rcnt = x, 1
            runs.append((pv, rcnt))
            jk_syms = []
            for val, rcnt in runs:
                nb = max(1, round(rcnt / 40))
                jk_syms.extend([1 if val == 0b10 else 0] * nb)
            if len(jk_syms) > 16:
                jk_syms = jk_syms[-16:]
            rx_bits = nrzi_decode(jk_syms, start_sym=1)
            b0 = sum(rx_bits[i] << i for i in range(8))
            b1 = sum(rx_bits[8 + i] << i for i in range(8))
            assert b0 == 0x80 and b1 == 0xD2, (
                f"USB {label}: bad ACK bytes {[hex(b0), hex(b1)]} (len={len(data_burst)} runs={runs})"
            )
            dut._log.info(f"USB LS PASS ({label:12s}): OUT(CRC5)+DATA0(N=6 stuffed,CRC16) -> ACK [0x80, 0xD2] + EOP")


# ---- Test 2: 10BASE-T Ethernet 10 Mbps Manchester ----

def build_eth_frame(payload, ethertype=0x0800, bad_fcs=False):
    da = bytes([0x00, 0x11])
    sa = bytes([0x22, 0x33])  # Note: offset 2 from start of DA is EtherType at [2:4]!
    # Format for cut-through tests: [offset 0..1: 0x11, 0x22][offset 2..3: EtherType][payload...]
    hdr = bytes([0xAA, 0xBB]) + ethertype.to_bytes(2, "big")
    body = hdr + bytes(payload)
    fcs = zlib.crc32(body) & 0xFFFFFFFF
    if bad_fcs:
        fcs ^= 0x00000001
    frame = bytes([0x55] * 7 + [0xD5]) + body + fcs.to_bytes(4, "little")
    return frame


async def drive_eth_manchester(dut, frame_bytes, half_cyc_float=3.0, idle_cycles=40):
    bits = bytes_to_lsb_bits(frame_bytes)
    halves = manchester_encode_ieee(bits)
    acc = 0.0
    for h in halves:
        acc += half_cyc_float
        n = int(round(acc))
        acc -= n
        dut.pin0_in.value = h
        for _ in range(n):
            await RisingEdge(dut.clk)
    # TP_IDL: hold line high
    dut.pin0_in.value = 1
    for _ in range(idle_cycles):
        await RisingEdge(dut.clk)


@cocotb.test()
async def test_eth_10baset(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    nwords = load_imem(dut.imem0, "eth_10baset.asm")
    load_imem(dut.imem1, "eth_cutthrough_tx.asm")
    dut._log.info(f"Loaded eth_10baset.asm ({nwords} / 256 words)")

    for label, ppm, bad_fcs in [
        ("nominal", 0, False),
        ("+100ppm", +100, False),
        ("-100ppm", -100, False),
        ("bad_fcs", 0, True),
    ]:
        await reset_dut(dut, pin0_idle=1)
        for _ in range(80):
            await RisingEdge(dut.clk)

        half_cyc = 3.0 / (1.0 + ppm * 1e-6)
        frame = build_eth_frame(bytes([0x01, 0x02, 0x03, 0x04, 0x55, 0xAA]), ethertype=0x0800, bad_fcs=bad_fcs)
        # Capture TX waveform concurrently so fast reply during TP_IDL is never missed
        bursts = []
        cur = []
        done_tx = False

        async def capture_tx():
            nonlocal done_tx
            for _ in range(1800):
                await RisingEdge(dut.clk)
                await Timer(1, unit="ps")
                oe = dut.pin0_oe.value.to_unsigned() & 1
                out = dut.pin0_out.value.to_unsigned() & 1
                if oe:
                    cur.append(out)
                elif cur:
                    bursts.append(list(cur))
                    cur.clear()
                if int(dut.pe0_halted.value) and not cur:
                    break
            done_tx = True

        cap_task = cocotb.start_soon(capture_tx())
        await drive_eth_manchester(dut, frame, half_cyc_float=half_cyc, idle_cycles=40)
        await cap_task

        halted = int(dut.pe0_halted.value)
        err_flag = (dut.pe0_flags.value.to_unsigned() >> 2) & 1

        if bad_fcs:
            assert len(bursts) == 0, f"ETH {label}: expected reply suppressed on bad FCS, got {len(bursts)} bursts"
            assert halted == 1 and err_flag == 1, f"ETH {label}: expected halt with ERR=1 (halted={halted}, err={err_flag})"
            dut._log.info(f"ETH 10BASE-T PASS ({label:8s}): bad FCS suppressed reply, ERR=1")
        else:
            assert len(bursts) >= 3, f"ETH {label}: expected [frame, TP_IDL, NLP], got {[len(b) for b in bursts]}"
            frame_bits, _ = manchester_decode_samples(bursts[0], half_cyc=3)
            # Recover 4 reply bytes + 4 FCS bytes
            assert len(frame_bits) >= 64, f"ETH {label}: too few reply bits ({len(frame_bits)})"
            frame_bits = frame_bits[:64]
            rbytes = bytes(sum(frame_bits[i * 8 + b] << b for b in range(8)) for i in range(8))
            payload = rbytes[:4]
            fcs_rx = int.from_bytes(rbytes[4:8], "little")
            fcs_exp = zlib.crc32(payload) & 0xFFFFFFFF
            assert payload == bytes([0xAA, 0xBB, 0xCC, 0xDD]), f"ETH {label}: bad payload {payload.hex()}"
            assert fcs_rx == fcs_exp, f"ETH {label}: bad FCS {fcs_rx:#010x} != {fcs_exp:#010x}"
            assert all(x == 1 for x in bursts[1]), f"ETH {label}: bad TP_IDL burst"
            assert len(bursts[2]) == 6 and all(x == 1 for x in bursts[2]), (
                f"ETH {label}: bad NLP pulse (len={len(bursts[2])}, expected 6 cyc = 100 ns)"
            )
            dut._log.info(
                f"ETH 10BASE-T PASS ({label:8s}): reply={payload.hex()} FCS={fcs_rx:#010x} "
                f"TP_IDL={len(bursts[1])}cyc NLP={len(bursts[2])}cyc (100 ns)"
            )


# ---- Test 3: CAN 2.0A 1 Mbps ----

def build_can_frame(payload, arb_id=0x123, bad_crc=False):
    assert len(payload) == 2
    hdr = (0 << 18) | ((arb_id & 0x7FF) << 7) | (0 << 6) | (0 << 5) | (0 << 4) | 2
    raw_bits = [(hdr >> i) & 1 for i in range(18, -1, -1)]
    for b in payload:
        raw_bits.extend((b >> i) & 1 for i in range(7, -1, -1))
    crc15 = py_crc(raw_bits, 15, 0x4599, 0x0000, False, False, False)
    if bad_crc:
        crc15 ^= 0x0001
    crc_bits = [(crc15 >> i) & 1 for i in range(14, -1, -1)]
    stuffed = can_stuff(raw_bits + crc_bits)
    # Delimiter (1, unstuffed) + recessive ACK slot (1) + EOF (7x 1)
    return stuffed + [1], [1] + [1] * 7


@cocotb.test()
async def test_can_20a(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    nwords = load_imem(dut.imem0, "can.asm")
    load_imem(dut.imem1, "eth_cutthrough_tx.asm")
    dut._log.info(f"Loaded can.asm ({nwords} / 256 words)")

    for label, drift_pct, payload, bad_crc in [
        ("nominal_00FF", 0.0, [0x00, 0xFF], False),
        ("+1.0%_drift", +1.0, [0x00, 0xFF], False),
        ("-1.0%_drift", -1.0, [0xFF, 0x00], False),
        ("bad_crc15", 0.0, [0x00, 0xFF], True),
    ]:
        await reset_dut(dut, pin0_idle=1)  # CAN recessive idle = 1
        for _ in range(80):
            await RisingEdge(dut.clk)

        bit_cyc = 60.0 / (1.0 + drift_pct / 100.0)
        body_bits, tail_bits = build_can_frame(payload, arb_id=0x123, bad_crc=bad_crc)

        # Drive SOF..DELIM
        acc = 0.0
        for b in body_bits:
            acc += bit_cyc
            n = int(round(acc))
            acc -= n
            dut.pin0_in.value = b
            for _ in range(n):
                await RisingEdge(dut.clk)

        # Drive ACK slot + EOF and monitor PE0 dominant ACK assertion!
        ack_dominant_cycles = 0
        for bidx, b in enumerate(tail_bits):
            acc += bit_cyc
            n = int(round(acc))
            acc -= n
            dut.pin0_in.value = b
            for _ in range(n):
                await RisingEdge(dut.clk)
                await Timer(1, unit="ps")
                if bidx == 0:
                    oe = dut.pin0_oe.value.to_unsigned() & 1
                    out = dut.pin0_out.value.to_unsigned() & 1
                    if oe == 1 and out == 0:
                        ack_dominant_cycles += 1

        halted = int(dut.pe0_halted.value)
        err_flag = (dut.pe0_flags.value.to_unsigned() >> 2) & 1

        if bad_crc:
            assert ack_dominant_cycles == 0, f"CAN {label}: must NOT ACK bad CRC-15 (dom_cyc={ack_dominant_cycles})"
            assert halted == 1 and err_flag == 1, f"CAN {label}: expected halt ERR=1 (halted={halted}, err={err_flag})"
            dut._log.info(f"CAN 2.0A PASS ({label:12s}): ACK suppressed, halted with ERR=1")
        else:
            r1 = dut.pe0_r1.value.to_unsigned()
            r2 = dut.pe0_r2.value.to_unsigned()
            assert [r1, r2] == payload, f"CAN {label}: payload mismatch got {[hex(r1), hex(r2)]} exp {[hex(x) for x in payload]}"
            assert ack_dominant_cycles >= 30, f"CAN {label}: dominant ACK too short ({ack_dominant_cycles} cyc)"
            dut._log.info(
                f"CAN 2.0A PASS ({label:12s}): payload={[hex(r1), hex(r2)]} unstuffed OK, "
                f"dominant ACK={ack_dominant_cycles} cyc"
            )


# ---- Test 4: 2-Lane Speculative Cut-Through Benchmark (20 Frames) ----

@cocotb.test()
async def test_speculative_cutthrough_2lane(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    n0 = load_imem(dut.imem0, "eth_cutthrough_rx.asm")
    n1 = load_imem(dut.imem1, "eth_cutthrough_tx.asm")
    dut._log.info(f"Loaded cut-through firmware: PE0={n0}/256 words, PE1={n1}/256 words")

    await reset_dut(dut, pin0_idle=1, pin1_idle=0)
    for _ in range(100):
        await RisingEdge(dut.clk)

    # 20 frames: 10 valid-FCS match (0x0800), 6 bad-FCS match (0x0800), 4 non-match (0x0806)
    schedule = [
        ("valid", 0x0800), ("valid", 0x0800), ("bad", 0x0800), ("skip", 0x0806),
        ("valid", 0x0800), ("bad", 0x0800), ("valid", 0x0800), ("valid", 0x0800),
        ("skip", 0x0806), ("bad", 0x0800), ("valid", 0x0800), ("bad", 0x0800),
        ("valid", 0x0800), ("skip", 0x0806), ("valid", 0x0800), ("bad", 0x0800),
        ("valid", 0x0800), ("skip", 0x0806), ("bad", 0x0800), ("valid", 0x0800),
    ]
    exp_payload = bytes([0xDE, 0xAD, 0xBE, 0xEF, 0x11, 0x22, 0x33, 0x44,
                         0x55, 0x66, 0x77, 0x88, 0x99, 0xAA])
    exp_crc32 = zlib.crc32(exp_payload) & 0xFFFFFFFF

    latencies = []
    valid_commits = 0
    poisoned_aborts = 0
    skipped_ok = 0

    for idx, (kind, etype) in enumerate(schedule):
        # 6-byte ingress payload: PE0 finishes FCS check while PE1 is streaming its 14-byte reply!
        payload = bytes([(idx * 17 + j) & 0xFF for j in range(6)])
        frame = build_eth_frame(payload, ethertype=etype, bad_fcs=(kind == "bad"))
        bits = bytes_to_lsb_bits(frame)
        halves = manchester_encode_ieee(bits)
        # Closing bit of EtherType [offset 2..3]: preamble+SFD (8) + offset (2) + field (2) = 12 bytes
        # Each byte = 8 bits = 16 half-bits = 48 cycles
        closing_half_idx = 12 * 8 * 2 - 1

        cyc = 0
        closing_cyc = None
        rx_end_cyc = None
        pe1_tx_start_cyc = None
        pe1_wave = []

        # Drive frame + TP_IDL + drain PE1 speculative TX (18 bytes = 144 bits = 288 halves)
        total_halves = halves + [1] * 16 + [1] * 340
        for hidx, h in enumerate(total_halves):
            if hidx < len(halves):
                dut.pin0_in.value = h
            else:
                dut.pin0_in.value = 1
                if rx_end_cyc is None:
                    rx_end_cyc = cyc

            for _ in range(3):
                if hidx == closing_half_idx and closing_cyc is None:
                    closing_cyc = cyc
                await RisingEdge(dut.clk)
                await Timer(1, unit="ps")
                oe1 = dut.pin1_oe.value.to_unsigned() & 1
                out1 = dut.pin1_out.value.to_unsigned() & 1
                if oe1:
                    if pe1_tx_start_cyc is None:
                        pe1_tx_start_cyc = cyc
                    pe1_wave.append(out1)
                cyc += 1

        if kind == "skip":
            assert pe1_tx_start_cyc is None, f"Frame {idx}: non-matching EtherType {etype:#06x} triggered PE1!"
            skipped_ok += 1
            continue

        assert pe1_tx_start_cyc is not None, f"Frame {idx} ({kind}): PE1 failed to launch!"
        assert pe1_tx_start_cyc < rx_end_cyc, (
            f"Frame {idx} ({kind}): PE1 did NOT launch mid-frame "
            f"(tx_start={pe1_tx_start_cyc} >= rx_end={rx_end_cyc})"
        )

        # Measure trigger-to-first-TX-wire latency (closing half-bit -> PE1 first TX cycle)
        lat_cyc = pe1_tx_start_cyc - closing_cyc
        latencies.append(lat_cyc)

        # Decode PE1's outbound Manchester frame (14B payload + 4B FCS = 144 bits)
        tx_bits, _ = manchester_decode_samples(pe1_wave, half_cyc=3)
        assert len(tx_bits) >= 144, f"Frame {idx} ({kind}): too few TX bits ({len(tx_bits)})"
        tx_bits = tx_bits[:144]
        tx_bytes = bytes(sum(tx_bits[i * 8 + b] << b for b in range(8)) for i in range(18))
        tx_payload = tx_bytes[:14]
        tx_fcs = int.from_bytes(tx_bytes[14:18], "little")
        assert tx_payload == exp_payload, f"Frame {idx} ({kind}): PE1 payload mismatch {tx_payload.hex()}"

        if kind == "valid":
            assert tx_fcs == exp_crc32, f"Frame {idx}: valid frame got bad FCS {tx_fcs:#010x} != {exp_crc32:#010x}"
            valid_commits += 1
        else:
            assert tx_fcs == (exp_crc32 ^ 0xFFFFFFFF), (
                f"Frame {idx}: corrupted frame NOT tail-poisoned! got {tx_fcs:#010x} exp {exp_crc32 ^ 0xFFFFFFFF:#010x}"
            )
            poisoned_aborts += 1

    assert valid_commits == 10 and poisoned_aborts == 6 and skipped_ok == 4
    lat_min = min(latencies)
    lat_med = statistics.median(latencies)
    lat_max = max(latencies)
    assert lat_min == lat_max, f"Non-zero cut-through jitter! latencies={latencies}"
    dut._log.info(
        f"2-LANE CUT-THROUGH PASS (20 frames): commits={valid_commits}, "
        f"poisoned_aborts={poisoned_aborts}, skipped={skipped_ok}, "
        f"latency min/med/max = {lat_min}/{lat_med}/{lat_max} cyc "
        f"({lat_min * CLK_NS:.1f} ns @ 60 MHz, 0-cycle jitter!)"
    )
