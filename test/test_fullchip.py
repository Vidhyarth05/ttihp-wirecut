# SPDX-FileCopyrightText: © 2026 Vidhyarth05
# SPDX-License-Identifier: Apache-2.0
"""
Phase 3 Full-Chip Flagship Demo Suite (tt_um_vidhyarth05_wirecut).

Every demo boots assembled .asm firmware through the REAL 4-pin SPI bootloader
(ui_in[7]=1), configures Bank 5 global registers, drops BOOT_MODE=0, and drives/
observes ONLY top-level chip pins (ui_in, uo_out, uio_in, uio_out, uio_oe):

  Demo 1: End-to-End Speculative Cut-Through + Hardware Latency Telemetry
          (PE0 + PE1 + trace_sram0 read back over SPI Bank 4)
  Demo 2: Zero-Host Autonomous Protocol Bridge
          (SPI -> PE2 -> 1-cycle XFER -> PE3 -> UART TX @ 1 Mbps)
  Demo 3: Non-Bypassable TX Kill Switch, Jabber Watchdog & 1-Cycle Inline MitM Glitcher
"""

import statistics
import sys
import zlib
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "sw"))
from wirecut_asm import assemble  # noqa: E402

CLK_NS = 16.66  # 60 MHz (ps-precision representable)
SPI_HALF_CLKS = 4

CMD_WHOAMI = 0x00
CMD_WRITE_SRAM = 0x01
CMD_READ_SRAM = 0x02

# Bank 5 register addresses
REG_GLOBAL_CTRL  = 0x00
REG_GLITCH_CFG   = 0x01
REG_PIN_MAP0     = 0x02
REG_PIN_MAP1     = 0x03
REG_TX_GUARD_CFG = 0x04
REG_JABBER_LIMIT = 0x05
REG_TRACE_CFG    = 0x06
REG_GUARD_STATUS = 0x07
REG_GLOBAL_TS    = 0x08


def pack_ui(boot_mode, sclk=0, cs_n=1, mosi=0, kill=0, extra=0):
    return (
        ((boot_mode & 1) << 7)
        | ((kill & 1) << 6)
        | (extra & 0x38)
        | ((mosi & 1) << 2)
        | ((cs_n & 1) << 1)
        | (sclk & 1)
    )


async def reset_chip(dut, boot_mode=1):
    dut.ena.value = 1
    dut.uio_in.value = 0
    dut.ui_in.value = pack_ui(boot_mode=boot_mode, cs_n=1)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 6)


async def spi_transfer(dut, tx_bytes, boot_mode=1):
    rx_bytes = []
    dut.ui_in.value = pack_ui(boot_mode, sclk=0, cs_n=0, mosi=(tx_bytes[0] >> 7) & 1)
    await ClockCycles(dut.clk, 6)
    for b in tx_bytes:
        rx = 0
        for bit_idx in range(7, -1, -1):
            mosi = (b >> bit_idx) & 1
            dut.ui_in.value = pack_ui(boot_mode, sclk=0, cs_n=0, mosi=mosi)
            await ClockCycles(dut.clk, SPI_HALF_CLKS)
            dut.ui_in.value = pack_ui(boot_mode, sclk=1, cs_n=0, mosi=mosi)
            await ClockCycles(dut.clk, 1)
            miso = dut.uo_out.value.to_unsigned() & 1
            rx = (rx << 1) | miso
            await ClockCycles(dut.clk, SPI_HALF_CLKS - 1)
            dut.ui_in.value = pack_ui(boot_mode, sclk=0, cs_n=0, mosi=mosi)
            await ClockCycles(dut.clk, SPI_HALF_CLKS)
        rx_bytes.append(rx)
    dut.ui_in.value = pack_ui(boot_mode, sclk=0, cs_n=1, mosi=0)
    await ClockCycles(dut.clk, 8)
    return rx_bytes


async def spi_write(dut, bank, addr, word):
    await spi_transfer(dut, [CMD_WRITE_SRAM, bank, addr, (word >> 8) & 0xFF, word & 0xFF])


async def spi_read(dut, bank, addr):
    rx = await spi_transfer(dut, [CMD_READ_SRAM, bank, addr, 0x00, 0x00, 0x00])
    return (rx[4] << 8) | rx[5]


async def boot_firmware(dut, bank, asm_name):
    src = (REPO_ROOT / "firmware" / asm_name).read_text()
    words, _ = assemble(src)
    assert len(words) <= 256, f"{asm_name} too large ({len(words)})"
    for addr, w in enumerate(words):
        await spi_write(dut, bank, addr, w)
    return len(words)


# ---- Independent Ethernet Helpers ----

def bytes_to_lsb_bits(data):
    return [(b >> i) & 1 for b in data for i in range(8)]


def manchester_encode_ieee(bits):
    halves = []
    for b in bits:
        halves.extend([1, 0] if b == 0 else [0, 1])
    return halves


def manchester_decode_samples(samples, half_cyc=3):
    if len(samples) <= half_cyc:
        return []
    s = samples[half_cyc:]
    bits = []
    i = 1
    blind = 0
    while i < len(s):
        if blind > 0:
            blind -= 1
            i += 1
            continue
        if s[i] != s[i - 1]:
            bits.append(s[i])
            blind = half_cyc + 1
        i += 1
    return bits


def build_eth_frame(payload, ethertype=0x0800, bad_fcs=False):
    hdr = bytes([0xAA, 0xBB]) + ethertype.to_bytes(2, "big")
    body = hdr + bytes(payload)
    fcs = zlib.crc32(body) & 0xFFFFFFFF
    if bad_fcs:
        fcs ^= 0x00000001
    return bytes([0x55] * 7 + [0xD5]) + body + fcs.to_bytes(4, "little")


# ---- Demo 1: End-to-End Speculative Cut-Through + Hardware Latency Telemetry ----

@cocotb.test()
async def demo1_speculative_cutthrough_telemetry(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    await reset_chip(dut, boot_mode=1)

    n0 = await boot_firmware(dut, 0, "eth_cutthrough_rx.asm")
    n1 = await boot_firmware(dut, 1, "eth_cutthrough_tx.asm")
    dut._log.info(f"Demo 1 booted over SPI: PE0={n0}/256w, PE1={n1}/256w")

    # Configure Bank 5:
    #   GLOBAL_CTRL = lane_en(0011) | spec_dir(01 = PE0->PE1 -> 0x10) = 0x0013
    #   TRACE_CFG   = trace_en|log_match|log_launch|log_commit|log_poison|log_guard = 0x007D
    await spi_write(dut, 5, REG_GLOBAL_CTRL, 0x0013)
    await spi_write(dut, 5, REG_TRACE_CFG, 0x007D)

    # Drop BOOT_MODE=0 -> PE0 and PE1 release synchronously on exact same edge
    dut.ui_in.value = 0x01  # idle high on ui_in[0] (ETH RX)
    await ClockCycles(dut.clk, 120)

    schedule = [
        ("valid", 0x0800), ("bad", 0x0800), ("skip", 0x0806),
        ("valid", 0x0800), ("valid", 0x0800), ("bad", 0x0800),
        ("valid", 0x0800), ("skip", 0x0806), ("bad", 0x0800), ("valid", 0x0800),
    ]
    exp_payload = bytes([0xDE, 0xAD, 0xBE, 0xEF, 0x11, 0x22, 0x33, 0x44,
                         0x55, 0x66, 0x77, 0x88, 0x99, 0xAA])
    exp_crc32 = zlib.crc32(exp_payload) & 0xFFFFFFFF

    wire_latencies = []
    commits = 0
    poisons = 0
    skipped = 0

    for idx, (kind, etype) in enumerate(schedule):
        payload = bytes([(idx * 13 + j) & 0xFF for j in range(6)])
        frame = build_eth_frame(payload, ethertype=etype, bad_fcs=(kind == "bad"))
        halves = manchester_encode_ieee(bytes_to_lsb_bits(frame))
        closing_half_idx = 12 * 8 * 2 - 1

        cyc = 0
        closing_cyc = None
        rx_end_cyc = None
        tx_start_cyc = None
        tx_wave = []

        for hidx, h in enumerate(halves + [1] * 16 + [1] * 340):
            if hidx < len(halves):
                dut.ui_in.value = h  # PE0 RX on ui_in[0], BOOT_MODE=0
            else:
                dut.ui_in.value = 1
                if rx_end_cyc is None:
                    rx_end_cyc = cyc

            for _ in range(3):
                if hidx == closing_half_idx and closing_cyc is None:
                    closing_cyc = cyc
                await RisingEdge(dut.clk)
                await Timer(1, unit="ps")
                tx_bit = (dut.uo_out.value.to_unsigned() >> 1) & 1  # PE1 TX on uo_out[1]
                if tx_start_cyc is None and tx_bit == 1:
                    # Wait until actual mid-bit transition burst begins (tx_dp_q starts 0 -> 1!)
                    tx_start_cyc = cyc
                if tx_start_cyc is not None:
                    tx_wave.append(tx_bit)
                cyc += 1

        if kind == "skip":
            assert tx_start_cyc is None, f"Frame {idx}: non-match triggered PE1 on uo_out[1]!"
            skipped += 1
            continue

        assert tx_start_cyc is not None, f"Frame {idx} ({kind}): no TX activity on uo_out[1]!"
        assert tx_start_cyc < rx_end_cyc, f"Frame {idx}: PE1 did NOT launch mid-frame!"
        # Prepend 3 idle-0 cycles representing tx_drv_en startup before first 0->1 toggle
        full_wave = [0, 0, 0] + tx_wave
        tx_bits = manchester_decode_samples(full_wave, half_cyc=3)
        assert len(tx_bits) >= 144, f"Frame {idx}: too few TX bits ({len(tx_bits)})"
        tx_bytes = bytes(sum(tx_bits[i * 8 + b] << b for b in range(8)) for i in range(18))
        assert tx_bytes[:14] == exp_payload, f"Frame {idx}: bad payload {tx_bytes[:14].hex()}"
        fcs_rx = int.from_bytes(tx_bytes[14:18], "little")
        wire_latencies.append(tx_start_cyc - closing_cyc)

        if kind == "valid":
            assert fcs_rx == exp_crc32, f"Frame {idx}: bad FCS {fcs_rx:#010x} != {exp_crc32:#010x}"
            commits += 1
        else:
            assert fcs_rx == (exp_crc32 ^ 0xFFFFFFFF), f"Frame {idx}: bad frame NOT poisoned!"
            poisons += 1

    # Return to BOOT_MODE=1 and read back trace_sram0 over SPI Bank 4!
    dut.ui_in.value = pack_ui(boot_mode=1, cs_n=1)
    await ClockCycles(dut.clk, 10)
    guard_stat = await spi_read(dut, 5, REG_GUARD_STATUS)
    n_events = (guard_stat >> 8) & 0xFF
    raw_trace = []
    for a in range(n_events):
        w = await spi_read(dut, 4, a)
        raw_trace.append(((w >> 12) & 0xF, w & 0xFFF))

    # Extract hardware-stamped PE0 match (tag 1) -> PE1 launch (tag 7) deltas
    hw_deltas = []
    last_match = None
    n_commit_ev = 0
    n_poison_ev = 0
    for tag, ts in raw_trace:
        if tag == 1:
            last_match = ts
        elif tag == 7 and last_match is not None:
            hw_deltas.append((ts - last_match) & 0xFFF)
            last_match = None
        elif tag == 3:
            n_commit_ev += 1
        elif tag == 4:
            n_poison_ev += 1

    assert commits == 5 and poisons == 3 and skipped == 2
    assert len(hw_deltas) == 8, f"Expected 8 HW match->launch pairs in trace_sram0, got {len(hw_deltas)}: {raw_trace}"
    assert min(wire_latencies) == max(wire_latencies), f"Non-zero wire jitter: {wire_latencies}"
    assert min(hw_deltas) == max(hw_deltas), f"Non-zero HW trace jitter: {hw_deltas}"

    dut._log.info(
        f"DEMO 1 PASS: commits={commits} (trace={n_commit_ev}), poisoned={poisons} (trace={n_poison_ev}), "
        f"skipped={skipped} | HW trace match->launch min/med/max={min(hw_deltas)}/{statistics.median(hw_deltas)}/{max(hw_deltas)} cyc "
        f"({min(hw_deltas)*CLK_NS:.1f} ns) | Wire closing->uo[1] min/med/max={min(wire_latencies)}/{statistics.median(wire_latencies)}/{max(wire_latencies)} cyc "
        f"({min(wire_latencies)*CLK_NS:.1f} ns, 0-cycle jitter!)"
    )


# ---- Demo 2: Zero-Host Autonomous Protocol Bridge (SPI -> PE2 -> XFER -> PE3 -> UART) ----

@cocotb.test()
async def demo2_autonomous_spi_to_uart_bridge(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    await reset_chip(dut, boot_mode=1)

    n2 = await boot_firmware(dut, 2, "bridge_spi_rx.asm")
    n3 = await boot_firmware(dut, 3, "bridge_uart_tx.asm")
    dut._log.info(f"Demo 2 booted over SPI: PE2={n2}/256w, PE3={n3}/256w")

    # Enable PE2 + PE3 (lane_en = 4'b1100 = 0x000C)
    await spi_write(dut, 5, REG_GLOBAL_CTRL, 0x000C)

    # Drop BOOT_MODE=0; hold CS_N high (uio_in[0]=1) and SCLK/MOSI low (ui_in[5:4]=0)
    dut.uio_in.value = 0x01
    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 20)

    payload = [0x57, 0x43, 0xA5, 0x3C]
    uart_bytes = []

    # Independent UART 8N1 1 Mbps (60 cyc/bit) monitor on top-level uo_out[3]
    done = False

    async def uart_mon():
        bit_cyc = 60
        while not done and len(uart_bytes) < len(payload):
            await RisingEdge(dut.clk)
            await Timer(1, unit="ps")
            txd = (dut.uo_out.value.to_unsigned() >> 3) & 1
            if txd == 0:  # Start bit!
                await ClockCycles(dut.clk, bit_cyc + bit_cyc // 2)
                val = 0
                for bidx in range(8):
                    await Timer(1, unit="ps")
                    bit = (dut.uo_out.value.to_unsigned() >> 3) & 1
                    val |= (bit << bidx)
                    await ClockCycles(dut.clk, bit_cyc)
                uart_bytes.append(val)

    mon = cocotb.start_soon(uart_mon())

    # Stream 4 bytes into PE2's top-level SPI pins: ui_in[4]=SCLK, ui_in[5]=MOSI, uio_in[0]=CS_N
    dut.uio_in.value = 0x00  # CS_N low
    await ClockCycles(dut.clk, 20)
    for b in payload:
        for bit_idx in range(7, -1, -1):
            mosi = (b >> bit_idx) & 1
            dut.ui_in.value = (mosi << 5) | (0 << 4)
            await ClockCycles(dut.clk, 14)
            dut.ui_in.value = (mosi << 5) | (1 << 4)
            await ClockCycles(dut.clk, 14)
            dut.ui_in.value = (mosi << 5) | (0 << 4)
            await ClockCycles(dut.clk, 14)
        # Allow PE3 time to finish UART TX of this byte before streaming next
        await ClockCycles(dut.clk, 650)

    dut.uio_in.value = 0x01  # CS_N high
    for _ in range(1000):
        if len(uart_bytes) == len(payload):
            break
        await ClockCycles(dut.clk, 10)
    done = True
    await mon

    assert uart_bytes == payload, f"Demo 2 bridge mismatch: got {[hex(x) for x in uart_bytes]}, exp {[hex(x) for x in payload]}"
    dut._log.info(f"DEMO 2 PASS: SPI->PE2->XFER->PE3->UART autonomously bridged {[hex(x) for x in uart_bytes]}")


# ---- Demo 3: TX Kill Switch, Jabber Watchdog & 1-Cycle Inline MitM Glitcher ----

@cocotb.test()
async def demo3_tx_guard_and_inline_glitcher(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())

    # ---- 3a: External KILL switch (ui_in[6]) ----
    await reset_chip(dut, boot_mode=1)
    await boot_firmware(dut, 2, "demo_runaway_tx.asm")
    await spi_write(dut, 5, REG_TX_GUARD_CFG, 0x0001)  # kill_en=1
    await spi_write(dut, 5, REG_GLOBAL_CTRL, 0x0004)   # lane_en=PE2

    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 30)
    assert ((dut.uo_out.value.to_unsigned() >> 2) & 1) == 1, "PE2 failed to drive uo_out[2]=1 before KILL"
    assert ((dut.uio_oe.value.to_unsigned() >> 4) & 1) == 1, "PE2 failed to drive uio_oe[4]=1 before KILL"

    # Assert external KILL pin (ui_in[6] = 1) -> must cut outputs & latch
    dut.ui_in.value = (1 << 6)
    await ClockCycles(dut.clk, 5)
    assert dut.uo_out.value.to_unsigned() == 0x00, f"KILL failed to zero uo_out: {dut.uo_out.value}"
    assert dut.uio_oe.value.to_unsigned() == 0x00, f"KILL failed to zero uio_oe: {dut.uio_oe.value}"

    # Release KILL pin -> must STAY latched at 0 while runaway firmware keeps running
    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 40)
    assert dut.uo_out.value.to_unsigned() == 0x00, "KILL latch unexpectedly released!"
    assert dut.uio_oe.value.to_unsigned() == 0x00, "KILL uio_oe unexpectedly re-enabled!"
    dut._log.info("DEMO 3a PASS: Hardware KILL pin cut uo_out/uio_oe and stayed latched")

    # ---- 3b: Per-lane Jabber Watchdog ----
    await reset_chip(dut, boot_mode=1)
    await boot_firmware(dut, 2, "demo_runaway_tx.asm")
    await spi_write(dut, 5, REG_TX_GUARD_CFG, 0x0002)  # jabber_en=1
    await spi_write(dut, 5, REG_JABBER_LIMIT, 40)      # trip after 40 continuous active cycles
    await spi_write(dut, 5, REG_GLOBAL_CTRL, 0x0004)   # lane_en=PE2

    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 25)
    assert ((dut.uo_out.value.to_unsigned() >> 2) & 1) == 1, "PE2 should be active before jabber limit"
    await ClockCycles(dut.clk, 45)
    assert ((dut.uo_out.value.to_unsigned() >> 2) & 1) == 0, "Jabber watchdog failed to cut uo_out[2]!"
    assert ((dut.uio_oe.value.to_unsigned() >> 4) & 1) == 0, "Jabber watchdog failed to cut uio_oe[4]!"
    dut._log.info("DEMO 3b PASS: Jabber watchdog automatically tripped PE2 after 40 active cycles")

    # ---- 3c: 1-Cycle Inline MitM Glitcher (16.67 ns XOR_FLIP) ----
    await reset_chip(dut, boot_mode=1)
    await boot_firmware(dut, 2, "demo_glitch.asm")
    # GLOBAL_CTRL: lane_en=PE2(0x04) | glitch_en(0x80) | mode=XOR_FLIP(3<<8=0x300) | in_pin=4(4<<11=0x2000)
    await spi_write(dut, 5, REG_GLOBAL_CTRL, 0x2384)
    # GLITCH_CFG: out_pin=2 (uo_out[2]) | src_lane=2 (PE2) -> (2<<3)|2 = 0x12
    await spi_write(dut, 5, REG_GLITCH_CFG, 0x0012)

    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 20)

    # Drive rising edge on ui_in[4] and hold constant 1; observe uo_out[2] for exact 1-cycle dip to 0
    low_pulses = 0
    high_seen = False
    for c in range(60):
        dut.ui_in.value = (1 << 4)
        await RisingEdge(dut.clk)
        await Timer(1, unit="ps")
        v = (dut.uo_out.value.to_unsigned() >> 2) & 1
        if v == 1:
            high_seen = True
        elif high_seen and v == 0:
            low_pulses += 1

    assert high_seen and low_pulses == 1, (
        f"Expected exactly 1-cycle (16.67 ns) XOR_FLIP glitch on uo_out[2], got high_seen={high_seen}, low_pulses={low_pulses}"
    )
    dut._log.info("DEMO 3c PASS: 1-cycle (16.67 ns) inline MitM XOR_FLIP flipped exactly 1 cycle on uo_out[2]")
