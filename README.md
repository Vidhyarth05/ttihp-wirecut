![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# WireCut (`tt_um_vidhyarth05_wirecut`)

A 60 MHz, 130 nm (`IHP SG13CMOS5L`) programmable protocol-fabric ASIC targeting an `8x4` Tiny Tapeout tile (`1724.16 × 710.64 µm`).

- [Interactive 3D Layout Viewer](https://vidhyarth05.github.io/ttihp-wirecut/)
- [Project Documentation (`docs/info.md`)](docs/info.md)

## Overview

WireCut is organized around four deterministic 16-bit protocol lanes backed by dedicated single-port SRAM macros:

- **4 protocol lanes** (planned full chip): 2 Heavy PHY lanes (`PE0`, `PE1`) for framed serial protocols and 2 Lean timing lanes (`PE2`, `PE3`) for byte/bit-oriented protocols.
- **5× `RM_IHPSG13_1P_256x16_c2_bm_bist` SRAM macros** (2.5 KB / 20,480 bits total): 4× dedicated per-lane instruction memories (`imem_pe0`..`imem_pe3`) plus 1× trace SRAM (`trace_sram0`).
- **4-pin muxed SPI Mode 0 bootloader** active when `ui_in[7]` (`BOOT_MODE`) is high (`ui_in[0]` `SCLK`, `ui_in[1]` `CS_N`, `ui_in[2]` `MOSI`, `uo_out[0]` `MISO`; forces `uio_oe = 0`, `uio_out = 0`, and `uo_out[7:1] = 0`).
- **Planned 1-cycle cut-through crossbar** connecting the four lanes and trace SRAM.

Unlike the RP2040 PIO, which shares a 32-instruction program memory across four state machines, WireCut dedicates a private 256×16-bit instruction SRAM to each lane so four independent protocol engines can execute concurrently without sharing instruction slots.

## Current Project Status

The repository separates the hardened physical bring-up shell (Phase 0) from the locally verified processor core and protocol toolchain (Phase 1) and unbuilt full-chip integration (Phases 2–3).

| Phase | Scope | Verification Environment | Status |
|---|---|---|---|
| **Phase 0** | 5× SRAM macros + 4-pin muxed SPI bootloader (`src/project.v`, `src/host_spi_loader.v`) | GitHub Actions (`tt-gds-action@ttihp27a`, LibreLane `3.1.0`) + local simulation/formal | **Complete — Hardened on `8x4` GDS (CI Green).** Physical bring-up shell only; not the full 4-lane chip. |
| **Phase 1** | Base PE core (`src/pe_core.v`), Lean PHY (`src/lean_phy.v`), lane wrapper (`src/pe_lean_lane.v`), assembler/disassembler (`sw/wirecut_asm.py`), golden simulator (`sw/wirecut_sim.py`), UART/SPI/I2C firmware (`firmware/*.asm`) | Local WSL simulation, differential fuzzing, formal proof, and Yosys synth | **Complete — Verified in simulation and formal only. Not yet integrated into `src/project.v` or hardened.** |
| **Phases 2–3** | Parameterized Heavy PHY (`heavy_phy.v`), 4-lane top-level integration, 1-cycle cut-through crossbar, triggered trace capture, full-chip 60 MHz sign-off | Planned | **Unbuilt.** |

### Phase 0 Metrics (Hardened Physical Bring-Up Shell, Commit `6966f20`)

- **Die / Tile:** `8x4` (`1724.16 × 710.64 µm`), core area `[2.88, 3.78] .. [1721.28, 706.86] µm`
- **Utilization (std-cell):** `1.255%`
- **Wire length:** `139,175 µm`
- **Flip-flops:** `101`
- **PDN / IR drop:** `100%` `VPWR` and `VGND` shapes connected
- **LVS (Netgen):** `Circuits match uniquely.`
- **Precheck & DRC:** `10/10` Tiny Tapeout Precheck checks passed, including KLayout DRC
- **STA (60 MHz target, `16.66 ns`):** `0` setup violations, `0` hold violations, **`122.05 MHz`** worst slow-corner Fmax (`1.08 V, 125 °C`)
- **Simulation:** `4/4` `cocotb` tests pass on both RTL and Gate-Level Simulation (`GATES=yes`)
- **Formal (`host_spi_loader.v`):** unbounded `yosys-abc pdr` proof (`0.06 s`, `75` clauses, `52/72` flops) and `bmc3 -F 20` (`0.04 s`)

### Phase 1 Metrics (Local RTL, Simulation & Formal Only)

- **Architecture (`pe_core.v` + `lean_phy.v`):** 2-stage Fetch/Execute for 1-cycle synchronous `256x16` SRAM (`imem_addr_o` driven directly from registered `pc_q`, `imem_wen_o` tied low), 2-entry skid queue for stall safety across `DELAY`/`WAIT_EV`/blocking `TX`/`RX`/`BARRIER`, 0-cycle HW loop wrap (including `len5 = 0`), 1-cycle `DISPATCH`, 4-entry HW call stack, 16-bit countdown `TIMER`, 4-entry TX/RX micro-FIFOs, 16-bit `CLK_DIV` shifter, and open-drain `OE` control.
- **Lint (Verilator `-Wall -Wno-DECLFILENAME`):** `0` errors, `0` warnings across `pe_core.v`, `lean_phy.v`, and `pe_lean_lane.v`.
- **Generic Yosys synthesis (`pe_lean_lane`, `synth -top pe_lean_lane; opt_clean; stat`):** `5,809` total cells (`631` `$_SDFF*` flip-flops, `5,178` combinational cells):
  - `pe_core` (`HAS_CRC=0`): `4,208` cells (`342` FFs)
  - `lean_phy`: `1,601` cells (`289` FFs)
- **Assembler / disassembler (`sw/test_asm.py`):** `3/3` `pytest` tests passed (full round-trip across all 16 opcodes).
- **Differential fuzzing (`test/test_pe_diff.py` vs. `sw/wirecut_sim.py`):** `2,048` constrained-random programs, `77,021` cycles, **`0` mismatches** on `PC`, `R0..R3`, `FLAGS`, `PIN_OUT`, `PIN_OE`, `SP`, and `HALTED`.
- **Formal (`formal/pe_core_formal.v`):** unbounded `yosys-abc pdr` proof (`0.12 s`, `97` clauses, `73/328` flops) proving reset state, `sp <= 4`, `HALT` freeze/gating, `imem_wen_o == 0`, and `imem_addr_o == dbg_pc`.
- **Protocol firmware (`test/test_protocols.py` on `pe_lean_lane.v`):** `3/3` `cocotb` tests passed against independent Python protocol models:
  - **UART (`firmware/uart.asm`):** TX/RX at `115,200` baud and `1 Mbps`, each passing at `-2.0%`, `0.0%`, and `+2.0%` clock drift.
  - **SPI Controller (`firmware/spi.asm`):** full-duplex 4-byte transfers passing across Modes `0`, `1`, `2`, and `3`.
  - **I2C Open-Drain Controller (`firmware/i2c.asm`):** `100 kHz` and `400 kHz` on a wired-AND pull-up bus (asserting master never drives `'1'`), START/STOP, 7-bit address + R/W, ACK/NACK, absent-address NACK, and target clock-stretching.

### Phases 2–3 Roadmap (Unbuilt)

- Parameterized Heavy PHY (`heavy_phy.v`): fractional DPLL, NRZ/NRZI/Manchester/differential codec, bit-stuffer, universal 32-bit CRC, and wire pattern matcher targeting USB, 10BASE-T, and CAN.
- Top-level 4-lane integration in `src/project.v` with `imem_pe0`..`imem_pe3` and `trace_sram0`.
- 1-cycle cut-through crossbar, triggered trace capture, and full-chip 60 MHz GDS, STA, DRC/LVS, and GLS sign-off.

## Physical Bring-Up Notes

Three physical-design issues encountered during Phase 0 hardening on `ihp-sg13cmos5l` / OpenROAD 26Q4 (`ttihp27a`) and their fixes:

1. **Top-left `Metal4` I/O pin-escape collision:** In `tt_block_8x4_pgvdd.def`, all 43 fixed top-level signal pins sit on `Metal4` at `x = [29.61, 191.19] µm`, `y = [709.64, 710.64] µm`. Initial macro placement at `x = 3.36 µm` placed `trace_sram0` `8.74 µm` below those pins and starved both stacked macros of inner power columns, causing `>1 hr` detailed routing runs with 10 shorts (7 `Metal4`, 3 `Metal3`). Moving all five macros into two PDN/site-aligned columns right of the pins (`x = 408.00 µm` and `x = 1352.16 µm`, `≥ 216.81 µm` horizontal pin clearance) with `FP_MACRO_HORIZONTAL_HALO = 12` and `FP_MACRO_VERTICAL_HALO = 12` reduced detailed routing to under 4 minutes with `0` violations.
2. **Stacked-macro rail-via overlap in `odb_stripes.py`:** When multiple SRAM macros share the same X-column, the original rail-via loop excluded only the current macro's Y-range, allowing `Metal1–Metal3` rail vias to be stamped inside vertically stacked sibling macros and redundantly rebuilding identical stripes. Updated `odb_stripes.py` with a `done_sram_spans` reuse guard and a full-`sram_rects` exclusion check.
3. **OpenROAD 26Q4 `[PSM-0043]` on `Metal4` `OBS` gap bars:** `RM_IHPSG13_1P_256x16_c2_bm_bist.lef` contains 16 `Metal4` `OBS` rectangles at `y = [39.085, 45.205] µm` filling the vertical gap between `VDD!` (`[0, 38.825]`) and `VDDARRAY!` (`[45.465, 118.78]`), even though the macro GDS has no `Metal4` in that gap at the column X positions. OpenROAD 26Q4 checks power shapes against `master OBS − master PINs` and flags every crossing `VPWR` stripe as `[PSM-0043]`, failing `[PSM-0069]`. Resolved via the `SramClassic` flow (`librelane_plugin_sram_pdn.py` + `trim_sram_lef.py`), which cuts only the matching power-column X spans out of those `OBS` bars while keeping every `PIN` section byte-identical. Full KLayout DRC and Netgen LVS still run against the real GDS.

## Repository Layout

```text
.
├── src/
│   ├── config.json              # LibreLane 3.1 config, 5-SRAM placement, PDN & halos
│   ├── pdn_cfg.tcl              # PDN config deferring SRAM power to ExtendPowerStripes
│   ├── sram_bb.v                # RM_IHPSG13_1P_256x16_c2_bm_bist blackbox declaration
│   ├── project.v                # Phase 0 top module (tt_um_vidhyarth05_wirecut)
│   ├── host_spi_loader.v        # 4-pin muxed SPI Mode 0 bootloader
│   ├── pe_core.v                # Phase 1 2-stage Fetch/Execute core (16-opcode ISA)
│   ├── lean_phy.v               # Phase 1 Lean PHY (shifter, micro-FIFOs, open-drain OE)
│   └── pe_lean_lane.v           # Phase 1 wrapper connecting pe_core + lean_phy
├── sw/
│   ├── wirecut_asm.py           # Two-pass assembler and disassembler
│   ├── test_asm.py              # pytest round-trip tests across all 16 opcodes
│   └── wirecut_sim.py           # Cycle-accurate Python golden model for pe_core
├── firmware/
│   ├── uart.asm                 # UART TX/RX firmware (115.2 kbps / 1 Mbps)
│   ├── spi.asm                  # SPI controller firmware (Modes 0–3)
│   └── i2c.asm                  # Open-drain I2C firmware (100 / 400 kHz, clock stretch)
├── test/
│   ├── Makefile                 # Phase 0 cocotb RTL / GLS Makefile
│   ├── Makefile.phase1          # Phase 1 differential fuzz & protocol suite Makefile
│   ├── requirements.txt         # pytest==8.4.2, cocotb==2.1.0
│   ├── tb.v / test.py           # Phase 0 testbench and tests
│   ├── tb_pe_core.v / test_pe_diff.py       # 2,048-program differential fuzzer
│   ├── tb_pe_lean_lane.v / test_protocols.py # UART, SPI, and I2C verification
│   └── sram_model/              # IHP behavioral Verilog model for simulation
├── formal/
│   ├── host_spi_loader.sby      # SymbiYosys config for Phase 0 bootloader
│   └── pe_core_formal.v         # Formal harness for Phase 1 pe_core
├── librelane_plugin_sram_pdn.py # SramClassic flow + Project.ExtendPowerStripes step
├── odb_stripes.py               # OpenDB script extending Metal4 stripes over SRAMs
├── trim_sram_lef.py             # Cuts power-column gaps from Metal4 OBS bars in LEF
├── docs/info.md                 # Tiny Tapeout datasheet source
└── info.yaml                    # Tiny Tapeout project manifest (8x4, 60 MHz)
```

## Reproducing Local Verification

Create a virtual environment and install Python test dependencies (`iverilog`, `verilator`, `yosys`, and `yosys-abc` must be on `PATH`):

```bash
python3 -m venv .venv
.venv/bin/pip install -r test/requirements.txt
```

### Phase 0 `cocotb` RTL Test

```bash
cd test
PATH="$PWD/../.venv/bin:$PATH" make clean
PATH="$PWD/../.venv/bin:$PATH" make
../.venv/bin/python -m cocotb_tools.check_results results.xml
```

### Phase 1 Assembler Unit Tests (`pytest`)

```bash
.venv/bin/pytest sw/test_asm.py -v
```

### Phase 1 Differential Fuzzer & Protocol Suite (`Makefile.phase1`)

```bash
cd test
# 2,048-program cycle-by-cycle differential fuzzer (pe_core.v vs. sw/wirecut_sim.py)
PATH="$PWD/../.venv/bin:$PATH" make -f Makefile.phase1 TEST_TARGET=diff
../.venv/bin/python -m cocotb_tools.check_results results.xml

# UART (115.2 kbps / 1 Mbps, ±2% drift), SPI (Modes 0–3), I2C (100 / 400 kHz + clock stretch)
PATH="$PWD/../.venv/bin:$PATH" make -f Makefile.phase1 TEST_TARGET=proto
../.venv/bin/python -m cocotb_tools.check_results results.xml
```

### Verilator Lint & Yosys Area Check (Phase 1)

```bash
verilator --lint-only -Wall -Wno-DECLFILENAME -Isrc \
  src/pe_core.v src/lean_phy.v src/pe_lean_lane.v --top-module pe_lean_lane

yosys -p "read_verilog src/pe_core.v src/lean_phy.v src/pe_lean_lane.v; synth -top pe_lean_lane; opt_clean; stat"
```

### Unbounded Formal Proofs (`yosys` → AIGER → `yosys-abc pdr`)

```bash
# Phase 0 bootloader (host_spi_loader.v)
cd formal
yosys -q -p "read_verilog -formal ../src/host_spi_loader.v; prep -top host_spi_loader; delete */t:\$print; hierarchy -simcheck; formalff -assume; flatten; setundef -undriven -anyseq; setattr -unset keep; delete -output; opt -full; techmap; opt -fast; memory_map -formal; formalff -clk2ff -ff2anyinit; simplemap; dffunmap; aigmap; opt_clean; write_aiger -I -B -zinit -no-startoffset host_spi_loader.aig"
yosys-abc -c "read_aiger host_spi_loader.aig; fold; strash; bmc3 -F 20 -v"
yosys-abc -c "read_aiger host_spi_loader.aig; fold; strash; pdr -v"
rm -f host_spi_loader.aig

# Phase 1 core (pe_core_formal.v)
yosys -q -p "read_verilog -formal ../src/pe_core.v pe_core_formal.v; prep -top pe_core_formal; delete */t:\$print; hierarchy -simcheck; formalff -assume; flatten; setundef -undriven -anyseq; setattr -unset keep; delete -output; opt -full; techmap; opt -fast; memory_map -formal; formalff -clk2ff -ff2anyinit; setundef -anyseq; simplemap; dffunmap; aigmap; opt_clean; write_aiger -I -B -zinit -no-startoffset pe_core_formal.aig"
yosys-abc -c "read_aiger pe_core_formal.aig; fold; strash; pdr -v"
rm -f pe_core_formal.aig
```

## Credits & License

- CMOS5L SRAM macro integration (`librelane_plugin_sram_pdn.py`, `odb_stripes.py`, `src/pdn_cfg.tcl`, `src/sram_bb.v`, and `test/sram_model/`) is adapted from Tiny Tapeout's [`ttihp-cmos5l-sram-example`](https://github.com/TinyTapeout/ttihp-cmos5l-sram-example). As noted upstream, this SG13CMOS5L SRAM power-delivery scheme has not yet been silicon-proven and should be treated as experimental until fabricated and tested.
- The `SramClassic` flow and [`trim_sram_lef.py`](trim_sram_lef.py) are adapted from Ken Pettit's [`ihp-um-janestreet-prism`](https://github.com/kdp1965/ihp-um-janestreet-prism) repository (Apache-2.0).

Licensed under the Apache License, Version 2.0. See [LICENSE](LICENSE).
