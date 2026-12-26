# SPDX-FileCopyrightText: © 2026 Vidhyarth05
# SPDX-License-Identifier: Apache-2.0
"""
Phase 1 Protocol Verification Suite for `pe_lean_lane`:
  1. UART TX + RX at 115,200 baud and 1 Mbps (including -2%, 0%, +2% clock drift)
  2. SPI Controller across all 4 modes (Modes 0, 1, 2, 3) with full-duplex payloads
  3. I2C Open-Drain Controller at 100 kHz and 400 kHz with START/STOP, 7-bit addr + R/W,
     ACK/NACK, absent-device NACK, and target clock-stretching.

All firmware is assembled directly from firmware/*.asm using sw/wirecut_asm.py.
"""

import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, Timer

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sw"))
import wirecut_asm as asm

CLK_FREQ_HZ = 60_000_000
CLK_PERIOD_NS = 16.666  # ~60 MHz


async def load_and_reset(dut, words, pin_in_idle=0xFF):
    padded = list(words) + [0xF000] * max(0, 256 - len(words))
    for i in range(256):
        dut.imem[i].value = padded[i]
    dut.pin_in.value = pin_in_idle
    dut.rst_n.value = 0
    for _ in range(4):
        await RisingEdge(dut.clk)
    dut.rst_n.value = 1


async def _run_uart_case(dut, baud: int, drift_pct: float):
    """Assemble firmware/uart.asm, verify TX waveform & RX under clock drift."""
    src = (ROOT / "firmware" / "uart.asm").read_text()
    words, _ = asm.assemble(src)

    clk_div = round(CLK_FREQ_HZ / baud) - 1
    bit_clks_nom = clk_div + 1
    # Patch CLK_DIV immediate loads in words[0] (low) and words[1] (high)
    words[0] = asm.enc_ldi(0, clk_div & 0xFF, hi=0, keep=0)
    words[1] = asm.enc_ldi(0, (clk_div >> 8) & 0xFF, hi=1, keep=0)

    await load_and_reset(dut, words, pin_in_idle=0xFF)

    # Independent Python UART RX decoder monitoring pin_out[0]
    tx_expected = [0x57, 0x43, 0xA5, 0x5A]
    tx_decoded = []
    rx_stimulus = [0x12, 0xAB, 0x55, 0xF0]
    rx_bit_clks = round(bit_clks_nom * (1.0 + drift_pct / 100.0))

    # Build exact UART TX waveform (from external host -> DUT pin_in[1])
    # Wait until DUT finishes transmitting its 4 bytes before sending RX stream
    in_state = "IDLE"
    wait_cnt = 0
    bit_idx = 0
    cur_byte = 0
    prev_tx = 1

    host_bits = []
    host_started = False
    host_bit_idx = 0
    host_clk_cnt = 0

    max_cycles = 120 * bit_clks_nom
    for _ in range(max_cycles):
        await RisingEdge(dut.clk)
        await Timer(1, unit="ps")

        tx_pin = dut.pin_out.value.to_unsigned() & 1

        # Independent UART receiver sampling pin_out[0]
        if in_state == "IDLE":
            if prev_tx == 1 and tx_pin == 0:
                in_state = "START"
                wait_cnt = bit_clks_nom + bit_clks_nom // 2 - 1
                bit_idx = 0
                cur_byte = 0
        elif in_state == "START":
            if wait_cnt == 0:
                cur_byte |= (tx_pin << 0)
                bit_idx = 1
                wait_cnt = bit_clks_nom - 1
                in_state = "DATA"
            else:
                wait_cnt -= 1
        elif in_state == "DATA":
            if wait_cnt == 0:
                cur_byte |= (tx_pin << bit_idx)
                wait_cnt = bit_clks_nom - 1
                if bit_idx == 7:
                    in_state = "STOP"
                else:
                    bit_idx += 1
            else:
                wait_cnt -= 1
        elif in_state == "STOP":
            if wait_cnt == 0:
                assert tx_pin == 1, f"UART TX stop bit error at baud={baud}"
                tx_decoded.append(cur_byte)
                in_state = "IDLE"
                if len(tx_decoded) == len(tx_expected) and not host_started:
                    # Prepare external UART host waveform with requested clock drift
                    host_started = True
                    for b in rx_stimulus:
                        host_bits.append(0)  # start
                        for k in range(8):
                            host_bits.append((b >> k) & 1)
                        host_bits.append(1)  # stop
                        host_bits.append(1)  # idle gap
            else:
                wait_cnt -= 1

        prev_tx = tx_pin

        # Drive external UART host -> DUT pin_in[1]
        if host_started and host_bit_idx < len(host_bits):
            rxd = host_bits[host_bit_idx]
            dut.pin_in.value = (0xFD | (rxd << 1))
            host_clk_cnt += 1
            if host_clk_cnt >= rx_bit_clks:
                host_clk_cnt = 0
                host_bit_idx += 1
        else:
            dut.pin_in.value = 0xFF

        if int(dut.dbg_halted.value):
            break

    assert int(dut.dbg_halted.value) == 1, f"UART firmware did not halt (baud={baud}, drift={drift_pct}%)"
    assert tx_decoded == tx_expected, (
        f"UART TX mismatch (baud={baud}): got {[hex(x) for x in tx_decoded]}, exp {[hex(x) for x in tx_expected]}"
    )
    rx_got = [
        dut.dbg_r0.value.to_unsigned(),
        dut.dbg_r1.value.to_unsigned(),
        dut.dbg_r2.value.to_unsigned(),
        dut.dbg_r3.value.to_unsigned(),
    ]
    assert rx_got == rx_stimulus, (
        f"UART RX mismatch (baud={baud}, drift={drift_pct:+.1f}%): got {[hex(x) for x in rx_got]}, exp {[hex(x) for x in rx_stimulus]}"
    )
    dut._log.info(f"UART PASS: baud={baud} drift={drift_pct:+.1f}% TX={[hex(x) for x in tx_decoded]} RX={[hex(x) for x in rx_got]}")


@cocotb.test()
async def test_uart_115200_and_1mbps_with_drift(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    for baud in (115_200, 1_000_000):
        for drift in (-2.0, 0.0, +2.0):
            await _run_uart_case(dut, baud, drift)


@cocotb.test()
async def test_spi_all_4_modes(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    src = (ROOT / "firmware" / "spi.asm").read_text()
    base_words, _ = asm.assemble(src)

    tx_expected = [0xDE, 0xAD, 0xBE, 0xEF]
    miso_payload = [0x5A, 0xC3, 0x99, 0x66]

    for mode in range(4):
        cpol = (mode >> 1) & 1
        cpha = mode & 1
        phy_cfg = 0x10 | (cpha << 1) | cpol  # PIN_MODE=01 (SPI), MSB-first
        words = list(base_words)
        # Patch word[2] (LDI R0, phy_cfg) — check line order in spi.asm
        for idx, w in enumerate(words):
            if (w & 0xFC00) == 0x0000 and (w & 0xFF) == 0x10:
                words[idx] = asm.enc_ldi(0, phy_cfg)
                break

        await load_and_reset(dut, words, pin_in_idle=0xFF)

        # Independent Python SPI target modeling Modes 0, 1, 2, 3
        prev_sclk = cpol
        prev_cs_n = 1
        mosi_bytes = []
        cur_mosi = 0
        bit_cnt = 0
        byte_idx = 0
        miso_bit = 7

        def next_miso_val():
            if byte_idx < len(miso_payload):
                return (miso_payload[byte_idx] >> miso_bit) & 1
            return 0

        for _ in range(3000):
            await RisingEdge(dut.clk)
            await Timer(1, unit="ps")

            pout = dut.pin_out.value.to_unsigned()
            sclk = pout & 1
            mosi = (pout >> 1) & 1
            cs_n = (pout >> 3) & 1

            if prev_cs_n == 1 and cs_n == 0:
                byte_idx = 0
                bit_cnt = 0
                miso_bit = 7
                cur_mosi = 0
                # CPHA=0: drive MSB immediately on CS_N falling
                dut.pin_in.value = 0xFB | (next_miso_val() << 2)
            elif cs_n == 0 and sclk != prev_sclk:
                is_leading = (sclk != cpol)
                sample_edge = is_leading if cpha == 0 else (not is_leading)
                shift_edge = (not is_leading) if cpha == 0 else is_leading

                if sample_edge:
                    cur_mosi = ((cur_mosi << 1) | mosi) & 0xFF
                    bit_cnt += 1
                    if bit_cnt == 8:
                        mosi_bytes.append(cur_mosi)
                        cur_mosi = 0
                        bit_cnt = 0
                if shift_edge:
                    if cpha == 1 and bit_cnt == 0 and len(mosi_bytes) == byte_idx:
                        # Leading edge of bit 0: drive MSB of current byte
                        dut.pin_in.value = 0xFB | (next_miso_val() << 2)
                    else:
                        if miso_bit == 0:
                            miso_bit = 7
                            byte_idx += 1
                        else:
                            miso_bit -= 1
                        dut.pin_in.value = 0xFB | (next_miso_val() << 2)
            elif cs_n == 1:
                dut.pin_in.value = 0xFF

            prev_sclk = sclk
            prev_cs_n = cs_n
            if int(dut.dbg_halted.value):
                break

        assert int(dut.dbg_halted.value) == 1, f"SPI Mode {mode} did not halt"
        assert mosi_bytes == tx_expected, (
            f"SPI Mode {mode} MOSI mismatch: got {[hex(x) for x in mosi_bytes]}, exp {[hex(x) for x in tx_expected]}"
        )
        miso_got = [
            dut.dbg_r0.value.to_unsigned(),
            dut.dbg_r1.value.to_unsigned(),
            dut.dbg_r2.value.to_unsigned(),
            dut.dbg_r3.value.to_unsigned(),
        ]
        assert miso_got == miso_payload, (
            f"SPI Mode {mode} MISO mismatch: got {[hex(x) for x in miso_got]}, exp {[hex(x) for x in miso_payload]}"
        )
        dut._log.info(f"SPI Mode {mode} PASS: MOSI={[hex(x) for x in mosi_bytes]} MISO={[hex(x) for x in miso_got]}")


async def _run_i2c_case(dut, speed_khz: int):
    """Test open-drain I2C at 100 kHz or 400 kHz with target clock-stretching."""
    src = (ROOT / "firmware" / "i2c.asm").read_text()
    words, syms = asm.assemble(src)

    # Adjust half-period delay for 100 kHz (~290 cyc) or 400 kHz (~60 cyc)
    delay_cyc = 280 if speed_khz == 100 else 55
    words[syms["i2c_half_delay"]] = asm.enc_delay_imm(delay_cyc - 1)

    await load_and_reset(dut, words, pin_in_idle=0xFF)

    target_addr = 0x50
    target_read_data = 0x7E
    written_bytes = []

    # Open-drain bus model with pull-ups
    slave_sda_low = False
    slave_scl_low = False
    stretch_cnt = 0
    stretch_events = 0

    prev_scl = 1
    prev_sda = 1
    state = "IDLE"
    bit_cnt = 0
    shift_byte = 0
    is_read = False
    addr_acked = False
    stretch_armed = True

    max_cycles = 60000 if speed_khz == 100 else 20000
    for cyc in range(max_cycles):
        # Compute wired-AND open-drain bus state from master OE + slave pull-down
        po = dut.pin_out.value.to_unsigned()
        pe = dut.pin_oe.value.to_unsigned()
        # Master drives low only when oe==1 && out==0
        m_scl_low = bool((pe & 1) and not (po & 1))
        m_sda_low = bool((pe & 2) and not (po & 2))
        # Verify open-drain invariant: master NEVER actively drives '1' on SCL/SDA
        assert not ((pe & 1) and (po & 1)), "I2C open-drain violation: master drove SCL=1!"
        assert not ((pe & 2) and (po & 2)), "I2C open-drain violation: master drove SDA=1!"

        if slave_scl_low:
            stretch_cnt -= 1
            if stretch_cnt <= 0:
                slave_scl_low = False

        bus_scl = 0 if (m_scl_low or slave_scl_low) else 1
        bus_sda = 0 if (m_sda_low or slave_sda_low) else 1
        dut.pin_in.value = 0xFC | (bus_sda << 1) | bus_scl

        await RisingEdge(dut.clk)
        await Timer(1, unit="ps")

        # I2C target state machine observing wired-AND bus
        if prev_scl == 1 and bus_scl == 1 and prev_sda == 1 and bus_sda == 0:
            # START condition
            state = "ADDR"
            bit_cnt = 0
            shift_byte = 0
            slave_sda_low = False
            addr_acked = False
        elif prev_scl == 1 and bus_scl == 1 and prev_sda == 0 and bus_sda == 1:
            # STOP condition
            state = "IDLE"
            slave_sda_low = False
        elif prev_scl == 0 and bus_scl == 1:
            # Rising edge of SCL: sample SDA
            if state == "ADDR":
                shift_byte = ((shift_byte << 1) | bus_sda) & 0xFF
                bit_cnt += 1
                if bit_cnt == 8:
                    is_read = bool(shift_byte & 1)
                    addr_acked = ((shift_byte >> 1) == target_addr)
                    state = "ACK_ADDR"
            elif state == "WRITE_DATA":
                shift_byte = ((shift_byte << 1) | bus_sda) & 0xFF
                bit_cnt += 1
                if bit_cnt == 8:
                    written_bytes.append(shift_byte)
                    state = "ACK_WRITE"
        elif prev_scl == 1 and bus_scl == 0:
            # Falling edge of SCL: update slave SDA drive / inject clock stretch
            if state == "ACK_ADDR":
                slave_sda_low = addr_acked  # ACK=0 if address matches
                state = "AFTER_ACK_ADDR"
                if addr_acked and not is_read and stretch_armed:
                    # Inject target clock stretching during ACK!
                    slave_scl_low = True
                    stretch_cnt = delay_cyc * 3
                    stretch_events += 1
                    stretch_armed = False
            elif state == "AFTER_ACK_ADDR":
                if not addr_acked:
                    slave_sda_low = False
                    state = "IDLE"
                elif is_read:
                    state = "READ_DATA"
                    bit_cnt = 0
                    slave_sda_low = not bool((target_read_data >> 7) & 1)
                else:
                    slave_sda_low = False
                    state = "WRITE_DATA"
                    bit_cnt = 0
                    shift_byte = 0
            elif state == "ACK_WRITE":
                slave_sda_low = True  # ACK data byte
                state = "AFTER_ACK_WRITE"
            elif state == "AFTER_ACK_WRITE":
                slave_sda_low = False
                state = "WRITE_DATA"
                bit_cnt = 0
                shift_byte = 0
            elif state == "READ_DATA":
                bit_cnt += 1
                if bit_cnt == 8:
                    slave_sda_low = False  # release for master ACK/NACK
                    state = "READ_ACK"
                else:
                    slave_sda_low = not bool((target_read_data >> (7 - bit_cnt)) & 1)
            elif state == "READ_ACK":
                slave_sda_low = False
                state = "IDLE"

        prev_scl = bus_scl
        prev_sda = bus_sda

        if int(dut.dbg_halted.value):
            break

    assert int(dut.dbg_halted.value) == 1, f"I2C {speed_khz}kHz did not halt"
    assert stretch_events >= 1, "Clock stretching was not exercised"
    assert written_bytes == [0xC3], f"I2C write mismatch ({speed_khz}kHz): got {[hex(x) for x in written_bytes]}"
    r1 = dut.dbg_r1.value.to_unsigned()
    r2 = dut.dbg_r2.value.to_unsigned()
    assert r1 == target_read_data, f"I2C read mismatch ({speed_khz}kHz): got {r1:#04x}, exp {target_read_data:#04x}"
    # R2 bits: bit0=addrW(0=ACK), bit1=data(0=ACK), bit2=addrR(0=ACK), bit3=absent 0x51(1=NACK) -> 0b1000 = 0x8
    assert (r2 & 0x0F) == 0x08, f"I2C ACK/NACK flags mismatch ({speed_khz}kHz): R2={r2:#04x}, exp 0x08"
    dut._log.info(
        f"I2C {speed_khz} kHz PASS: wrote={[hex(x) for x in written_bytes]} read={r1:#04x} ack_flags={r2:#x} stretch_events={stretch_events}"
    )


@cocotb.test()
async def test_i2c_100khz_and_400khz_with_clock_stretch(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await _run_i2c_case(dut, 100)
    await _run_i2c_case(dut, 400)
