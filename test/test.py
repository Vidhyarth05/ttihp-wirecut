# SPDX-FileCopyrightText: © 2026 Vidhyarth05
# SPDX-License-Identifier: Apache-2.0

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

# 60 MHz system clock (16.666 ns -> 16666 ps rounded to 16.66 ns)
CLK_PERIOD_NS = 16.66
# SPI half-period in system clock cycles (SCLK = 60 MHz / 8 = 7.5 MHz)
SPI_HALF_CLKS = 4

CMD_WHOAMI = 0x00
CMD_WRITE_SRAM = 0x01
CMD_READ_SRAM = 0x02
EXPECTED_WHOAMI = 0x5743

NUM_BANKS = 5
TEST_ADDRS = [0x00, 0x01, 0x55, 0xAA, 0x7F, 0x80, 0xFE, 0xFF]


def pack_ui(boot_mode, sclk, cs_n, mosi):
    return ((boot_mode & 1) << 7) | ((mosi & 1) << 2) | ((cs_n & 1) << 1) | (sclk & 1)


async def reset_and_boot(dut, boot_mode=1):
    dut.ena.value = 1
    dut.uio_in.value = 0
    dut.ui_in.value = pack_ui(boot_mode=boot_mode, sclk=0, cs_n=1, mosi=0)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 6)


async def spi_transfer(dut, tx_bytes, boot_mode=1):
    """Execute one SPI Mode 0 transaction (MSB-first) and return rx_bytes."""
    rx_bytes = []
    # Assert CS_N low with SCLK low and let 2-FF sync settle
    dut.ui_in.value = pack_ui(boot_mode, sclk=0, cs_n=0, mosi=(tx_bytes[0] >> 7) & 1)
    await ClockCycles(dut.clk, 6)

    for b in tx_bytes:
        rx = 0
        for bit_idx in range(7, -1, -1):
            mosi = (b >> bit_idx) & 1
            # Setup MOSI with SCLK low
            dut.ui_in.value = pack_ui(boot_mode, sclk=0, cs_n=0, mosi=mosi)
            await ClockCycles(dut.clk, SPI_HALF_CLKS)

            # Rising edge of SCLK: target samples MOSI, master samples MISO
            dut.ui_in.value = pack_ui(boot_mode, sclk=1, cs_n=0, mosi=mosi)
            await ClockCycles(dut.clk, 1)
            miso = dut.uo_out.value.to_unsigned() & 1
            rx = (rx << 1) | miso
            await ClockCycles(dut.clk, SPI_HALF_CLKS - 1)

            # Falling edge of SCLK: target updates MISO
            dut.ui_in.value = pack_ui(boot_mode, sclk=0, cs_n=0, mosi=mosi)
            await ClockCycles(dut.clk, SPI_HALF_CLKS)

        rx_bytes.append(rx)

    # Deassert CS_N high and let synchronizer + FSM return to IDLE
    dut.ui_in.value = pack_ui(boot_mode, sclk=0, cs_n=1, mosi=0)
    await ClockCycles(dut.clk, 8)
    return rx_bytes


async def spi_whoami(dut):
    rx = await spi_transfer(dut, [CMD_WHOAMI, 0x00, 0x00])
    return (rx[1] << 8) | rx[2]


async def spi_write(dut, bank, addr, word):
    hi = (word >> 8) & 0xFF
    lo = word & 0xFF
    await spi_transfer(dut, [CMD_WRITE_SRAM, bank, addr, hi, lo])


async def spi_read(dut, bank, addr):
    rx = await spi_transfer(dut, [CMD_READ_SRAM, bank, addr, 0x00, 0x00, 0x00])
    return (rx[4] << 8) | rx[5]


def check_boot_mode_pins(dut):
    assert dut.uio_oe.value.to_unsigned() == 0x00, f"Expected uio_oe==0, got {dut.uio_oe.value}"
    assert dut.uio_out.value.to_unsigned() == 0x00, f"Expected uio_out==0, got {dut.uio_out.value}"
    assert (dut.uo_out.value.to_unsigned() & 0xFE) == 0x00, (
        f"Expected uo_out[7:1]==0, got {dut.uo_out.value}"
    )


@cocotb.test()
async def test_whoami_and_boot_mode_outputs(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await reset_and_boot(dut, boot_mode=1)

    check_boot_mode_pins(dut)
    got = await spi_whoami(dut)
    check_boot_mode_pins(dut)
    assert got == EXPECTED_WHOAMI, f"WHOAMI mismatch: got {got:#06x}, expected {EXPECTED_WHOAMI:#06x}"


@cocotb.test()
async def test_sram_patterns_all_banks(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await reset_and_boot(dut, boot_mode=1)

    # Fixed stress patterns (including 0x0000, 0xFFFF, 0x55AA, 0xAA55) plus pseudorandom
    rng = random.Random(2026)
    patterns = [0x0000, 0xFFFF, 0x55AA, 0xAA55]
    expected = {}

    for bank in range(NUM_BANKS):
        for idx, addr in enumerate(TEST_ADDRS):
            if idx < len(patterns):
                word = patterns[idx]
            else:
                word = rng.randrange(0x10000)
            expected[(bank, addr)] = word
            await spi_write(dut, bank, addr, word)
            check_boot_mode_pins(dut)

    # Read back across all 5 banks (also detects cross-bank aliasing!)
    for bank in range(NUM_BANKS):
        for addr in TEST_ADDRS:
            got = await spi_read(dut, bank, addr)
            exp = expected[(bank, addr)]
            assert got == exp, (
                f"bank {bank} addr {addr:#04x}: read {got:#06x}, expected {exp:#06x}"
            )
            check_boot_mode_pins(dut)


@cocotb.test()
async def test_boot_mode_zero_blocks_writes(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await reset_and_boot(dut, boot_mode=1)

    await spi_write(dut, 0, 0x55, 0x1234)
    assert await spi_read(dut, 0, 0x55) == 0x1234

    # Attempt a write while BOOT_MODE == 0
    dut.ui_in.value = pack_ui(boot_mode=0, sclk=0, cs_n=1, mosi=0)
    await ClockCycles(dut.clk, 6)
    await spi_transfer(dut, [CMD_WRITE_SRAM, 0, 0x55, 0xDE, 0xAD], boot_mode=0)

    # Re-enable BOOT_MODE and confirm original word is intact
    dut.ui_in.value = pack_ui(boot_mode=1, sclk=0, cs_n=1, mosi=0)
    await ClockCycles(dut.clk, 6)
    got = await spi_read(dut, 0, 0x55)
    assert got == 0x1234, f"Write slipped through while BOOT_MODE==0: got {got:#06x}"


@cocotb.test()
async def test_mid_transaction_reset_recovery(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await reset_and_boot(dut, boot_mode=1)

    # Preload known word in bank 4 (trace_sram0)
    await spi_write(dut, 4, 0xAA, 0xCAFE)
    assert await spi_read(dut, 4, 0xAA) == 0xCAFE

    # Start a WRITE_SRAM transaction and assert rst_n low mid-frame (after bank+addr bytes)
    dut.ui_in.value = pack_ui(boot_mode=1, sclk=0, cs_n=0, mosi=0)
    await ClockCycles(dut.clk, 6)
    partial = [CMD_WRITE_SRAM, 4, 0xAA]
    for b in partial:
        for bit_idx in range(7, -1, -1):
            mosi = (b >> bit_idx) & 1
            dut.ui_in.value = pack_ui(1, 0, 0, mosi)
            await ClockCycles(dut.clk, SPI_HALF_CLKS)
            dut.ui_in.value = pack_ui(1, 1, 0, mosi)
            await ClockCycles(dut.clk, SPI_HALF_CLKS)
            dut.ui_in.value = pack_ui(1, 0, 0, mosi)
            await ClockCycles(dut.clk, SPI_HALF_CLKS)

    # Assert reset mid-transaction
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 6)
    dut.ui_in.value = pack_ui(1, 0, 1, 0)
    await ClockCycles(dut.clk, 4)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 6)

    # Verify FSM recovered cleanly: WHOAMI works, previous data intact, new R/W works
    assert await spi_whoami(dut) == EXPECTED_WHOAMI
    assert await spi_read(dut, 4, 0xAA) == 0xCAFE
    await spi_write(dut, 2, 0x00, 0xBEEF)
    assert await spi_read(dut, 2, 0x00) == 0xBEEF
    check_boot_mode_pins(dut)


@cocotb.test()
async def test_fullchip_pe2_boot_and_kill_smoke(dut):
    """Compact GLS-ready full-chip smoke test: boot PE2 via SPI, drive uo[2], test KILL."""
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await reset_and_boot(dut, boot_mode=1)

    # Tiny pre-assembled demo_runaway_tx.asm program (avoids external import in CI GLS)
    #   PIN_SET 0; PIN_OE 0,1; PIN_SET 2; PIN_OE 2,1; hold: PIN_SET 0; PIN_SET 2; JMP hold
    prog = [0x3080, 0x3201, 0x30A0, 0x3221, 0x3080, 0x30A0, 0x9004]
    for addr, word in enumerate(prog):
        await spi_write(dut, 2, addr, word)

    # Bank 5: enable KILL switch (addr 0x04 = 0x0001) and enable PE2 (addr 0x00 = 0x0004)
    await spi_write(dut, 5, 0x04, 0x0001)
    await spi_write(dut, 5, 0x00, 0x0004)

    # Drop BOOT_MODE -> PE2 drives uo_out[2]=1 and uio_oe[4]=1
    dut.ui_in.value = pack_ui(boot_mode=0, sclk=0, cs_n=1, mosi=0)
    await ClockCycles(dut.clk, 30)
    assert ((dut.uo_out.value.to_unsigned() >> 2) & 1) == 1, "PE2 failed to drive uo_out[2]=1"
    assert ((dut.uio_oe.value.to_unsigned() >> 4) & 1) == 1, "PE2 failed to drive uio_oe[4]=1"

    # Assert KILL (ui_in[6]=1) -> cuts uo_out and uio_oe to 0 and latches
    dut.ui_in.value = 1 << 6
    await ClockCycles(dut.clk, 6)
    assert dut.uo_out.value.to_unsigned() == 0x00, f"KILL failed on uo_out: {dut.uo_out.value}"
    assert dut.uio_oe.value.to_unsigned() == 0x00, f"KILL failed on uio_oe: {dut.uio_oe.value}"

    dut.ui_in.value = 0x00
    await ClockCycles(dut.clk, 16)
    assert dut.uo_out.value.to_unsigned() == 0x00, "KILL did not stay latched"
    assert dut.uio_oe.value.to_unsigned() == 0x00, "KILL uio_oe did not stay latched"
