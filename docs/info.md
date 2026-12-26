<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

-->

## How it works

`tt_um_vidhyarth05_wirecut` is an `8x4`-tile IHP SG13CMOS5L design targeting 60 MHz.

**Phase 0** validates the multi-SRAM physical integration flow before Protocol Engine RTL is added:
- **5× `RM_IHPSG13_1P_256x16_c2_bm_bist`** macros (`imem_pe0`, `imem_pe1`, `imem_pe2`, `imem_pe3`, `trace_sram0`) placed around the perimeter of the `8x4` die (`1724.16 × 710.64 µm`), leaving the center open for logic routing.
- `trace_sram0` is X-aligned with `imem_pe0` (`x = 3.36 µm`) so `Project.ExtendPowerStripes` power columns line up cleanly across both macros.
- All SRAM macro input pins (`A_ADDR`, `A_DIN`, `A_BM`, `A_WEN`, `A_REN`, `A_MEN`) are driven directly from flip-flops; `A_DLY` is tied high and BIST pins are tied off safely.

## How to test

Assert `ui_in[7]` (`BOOT_MODE`) high and drive SPI Mode 0 on `ui_in[0]` (`SCLK`), `ui_in[1]` (`CS_N`), and `ui_in[2]` (`MOSI`). Responses appear on `uo_out[0]` (`MISO`) while `uo_out[7:1]`, `uio_out`, and `uio_oe` are forced low:

- `0x00` `WHOAMI`: `[0x00][0x57][0x43]` (returns `0x5743`)
- `0x01` `WRITE_SRAM`: `[0x01][bank 0..4][addr][hi][lo]`
- `0x02` `READ_SRAM`: `[0x02][bank 0..4][addr][dummy][hi][lo]`
