# HDX Transceiver Handoff & Verification Summary

## Architecture Summary (Half-Duplex Option A)
- **Half-duplex swapped CRAM bitstreams:** RX (`ddc_sdr_rx.bin`) and TX (`ddc_sdr_tx_122m.bin` / `ddc_sdr_tx_61m.bin`) are kept as separate iCE40UP5K-SG48 bitstreams loaded into FPGA CRAM by the RP2040 over SPI0 (`~994 ms` swap on `TX,1` / `TX,0`), avoiding the Pin 35 (`adc_data[7]`) / `SB_PLL40_CORE` pin conflict and fitting comfortably within the UP5K's 8 `SB_MAC16` DSP blocks.
- **Default TX rate (`122.88 MSPS` DDR):** `DAC_DDR_122M=1` is the default across `gateware/build_gateware.sh`, `firmware/build.sh`, `firmware/CMakeLists.txt`, and `tests/build_flash_test.sh`, pairing `122.88 MHz` DDR DAC output with the dithered `P=8` NCO (`nco_122m_p8.sv`) to push the first `14.050 MHz` Nyquist image up to `108.83 MHz`.
- **Selectable fallback (`61.44 MSPS` SDR):** Setting `DAC_DDR_122M=0` (or `tx_61m` / `--61m`) selects `ddc_sdr_tx_61m.bin` / `ddc_sdr_61m.uf2` (`P=10` quarter-wave NCO `nco_122m.sv`).
- **Auto-rebuild & sync:** `gateware/build_gateware.sh synth` / `all` builds both `ddc_sdr_rx.bin` and the selected TX bitstream; `firmware/build.sh` detects missing/stale RX or TX gateware (including `.nco` variant changes), rebuilds as needed, and synchronizes both into `firmware/bitstreams/`.

---

## Lean Toolchain Setup (`tools/setup_toolchains.sh`)

All toolchains install cleanly into `/tmp/toolchains` without leaving `.tar.*` archives on disk:

```bash
bash tools/setup_toolchains.sh oss_cad
bash tools/setup_toolchains.sh arm_gcc
bash tools/setup_toolchains.sh cmake
bash tools/setup_toolchains.sh pico_sdk
bash tools/setup_toolchains.sh tinyusb
bash tools/setup_toolchains.sh picotool
```

Verified tool versions:
- **Yosys:** `0.72+2` (`yosys -V`)
- **nextpnr-ice40:** `nextpnr-0.11.1-179-g2747fb63`
- **Icarus Verilog:** `14.0 (devel)` (`iverilog` + `vvp`)
- **CMake:** `4.5.1` (`/tmp/toolchains/cmake/bin`)
- **ARM GCC:** `arm-none-eabi-gcc (xPack GNU Arm Embedded GCC x86_64) 15.2.1 20251203`
- **pico-ice-sdk:** `https://github.com/frohro/pico-ice-sdk` (`/tmp/toolchains/pico-ice-sdk`, symlinked at `/tmp/toolchains/pico-sdk`)
- **TinyUSB:** `0.21.0` (`/tmp/toolchains/tinyusb`, via `PICO_TINYUSB_PATH`)
- **picotool:** `v2.3.1` (`/tmp/toolchains/picotool/picotool`)

---

## Build Commands

```bash
# 1. Simulate + synthesize default 122.88 MSPS DDR gateware (builds ddc_sdr_rx.bin + ddc_sdr_tx_122m.bin):
bash gateware/build_gateware.sh all

# 2. Simulate + synthesize 61.44 MSPS SDR gateware (builds ddc_sdr_rx.bin + ddc_sdr_tx_61m.bin):
DAC_DDR_122M=0 bash gateware/build_gateware.sh all

# 3. Build RP2040 firmware UF2 (default 122.88 MHz -> firmware/build/ddc_sdr_122m.uf2):
(cd firmware && ./build.sh)

# 4. Build RP2040 firmware UF2 (61.44 MHz -> firmware/build/ddc_sdr_61m.uf2):
(cd firmware && DAC_DDR_122M=0 ./build.sh)

# 5. Run offline Python DSP & consistency tests:
python3 tests/test_offline_dsp_vectors.py
```

---

## Verified Gateware PnR & Resource Results (`iCE40UP5K-SG48`)

All three bitstreams pass Yosys synthesis (zero driver-driver conflicts) and `nextpnr-ice40` timing (`<= 5280` LCs, `<= 30` EBRs, `<= 8` `SB_MAC16`):

| Bitstream | LCs | EBRs | `SB_MAC16` | `SB_GB` | PLL | Clock Fmax (Target) | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `ddc_sdr_rx.bin` (`104,090 B`) | `2563/5280` (`48%`) | `5/30` (`16%`) | `3/8` (`37%`) | `8/8` | `0/1` | `clk`: `38.32 MHz` (`30.72 MHz`); `spi_sck`: `58.39 MHz` (`30.72 MHz`) | PASS |
| `ddc_sdr_tx_122m.bin` (`104,090 B`) | `4030/5280` (`76%`) | `4/30` (`13%`) | `7/8` (`87%`) | `8/8` | `1/1` | `clk_122m`: `251.57 MHz` (`122.88 MHz`); `clk_61m`: `68.29 MHz` (`61.44 MHz`); `spi_sck`: `32.19 MHz` (`16.00 MHz`) | PASS |
| `ddc_sdr_tx_61m.bin` (`104,090 B`) | `3869/5280` (`73%`) | `1/30` (`3%`) | `5/8` (`62%`) | `8/8` | `1/1` | `clk_61m`: `70.71 MHz` (`61.44 MHz`); `spi_sck`: `37.83 MHz` (`16.00 MHz`) | PASS |

## Verified Firmware & Test Results

- **Default 122.88 MHz firmware (`firmware/build/ddc_sdr_122m.uf2`):** `ddc_sdr_122m.bin` = `272,832 B` (`267 KB / 2048 KB`), `.uf2` = `545,792 B` (`533 KB`), TinyUSB `0.21.0`.
- **61.44 MHz fallback (`firmware/build/ddc_sdr_61m.uf2`):** `ddc_sdr_61m.bin` = `272,832 B` (`267 KB / 2048 KB`), `.uf2` = `545,792 B` (`533 KB`), TinyUSB `0.21.0`.
- **RTL Simulations (`iverilog` / `vvp`):**
  - `nco_tb` (`P=10`, `DITHER_EN=0/1` + 1-EBR check): PASS (`+24.76 dB` comb spur reduction, `84.90 dB` SFDR).
  - `ddc_rx_top_tb` (`48/96 kHz` USB/LSB + OTR + idle DAC): PASS (`92.47–111.12 dB` image suppression).
  - `tx_cic_tb` (FIR -> CIC impulse, DC gain, `48/96 kHz` switching, reset recovery): PASS.
  - `ddc_tx_122m_tb` (`122.88 MSPS` DDR w/ `nco_122m_p8.sv` & `61.44 MSPS` SDR w/ `nco_122m.sv`): PASS (`0x01..0xFF` full swing, `89.09–100.68 dB` DDR sideband suppression, `-76.71 dBFS` suppressed `47.39 MHz` image).
- **Offline Python suite (`tests/test_offline_dsp_vectors.py`):** `10/10` tests PASS.
