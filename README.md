# HDX Transceiver (`DDC SDR 0.3`)

Half-duplex HF DDC/DUC SDR transceiver for the **Pico Dev-iCE** board (**RP2040** microcontroller + **Lattice iCE40UP5K-SG48** FPGA, clocked at `30.720 MHz` with `MS9280` 10-bit ADC and `MS9708` 8-bit DAC).

The system runs standalone half-duplex RX (`ddc_sdr_rx.bin`) by default and dynamically swaps FPGA CRAM over SPI on `TX,1` (`~994 ms`) to the `122.88 MSPS` DDR transmitter (`ddc_sdr_tx_122m.bin`, default) or the `61.44 MSPS` SDR transmitter (`ddc_sdr_tx_61m.bin`, selectable via `DAC_DDR_122M=0`), while streaming 16-bit (`S16_LE`) quadrature audio (`48 kHz` / `96 kHz`) over USB UAC1 and control commands over USB CDC-ACM.

---

## Repository Structure

```text
.
├── README.md                  # Project overview & build guide (this file)
├── HANDOFF.md                 # Toolchain setup, verified build/PnR stats & hardware test guide
├── ARCHITECTURE.ipynb         # Tutorial architecture, DSP/CIC/NCO, SFDR & SVG graph guide
├── tools/
│   └── setup_toolchains.sh    # Lean streaming installer for OSS CAD, ARM GCC, CMake, SDKs & TinyUSB
├── gateware/                  # iCE40UP5K SystemVerilog RTL, simulations & Yosys/nextpnr build
│   ├── common/                # Shared SPI parser, I2S modules, P=10 quarter-wave NCO & P=8 LUTs, PCFs
│   ├── half_duplex_rx/        # 30.72 MSPS DDC RX (NCO mixer -> 3-stage CIC -> 43-tap FIR -> I2S)
│   └── half_duplex_tx/        # 122.88M DDR (P=8 NCO, default) / 61.44M SDR (P=10 NCO) DUC TX
├── firmware/                  # RP2040 C/PIO firmware, TinyUSB UAC1/CDC/DFU, flashing tools & .uf2 build
└── tests/                     # Hardware carrier test, one-shot build/flash script & DSP verification
```

See the engineering manuals and interactive tutorial notebook for deep dives:
- [`HANDOFF.md`](HANDOFF.md) — Lean toolchain setup (`tools/setup_toolchains.sh`), TinyUSB `0.21.0`, verified PnR/firmware stats, and hardware test checklist
- [`ARCHITECTURE.ipynb`](ARCHITECTURE.ipynb) — Interactive tutorial covering system block diagrams, full-scale DAC gain budget (`0x01..0xFF`), CIC/FIR math & compensation, `P=10` quarter-wave + LFSR dithered (`nco.sv` / `nco_122m.sv`) & `P=8` DDR dithered (`nco_122m_p8.sv`) NCOs, SFDR/dither/sinc roll-off plots (pure-Python + inline SVG), and architectural pros & cons
- [`gateware/README.md`](gateware/README.md) — FPGA architecture, pinout, resource utilization, and RTL simulations
- [`firmware/README.md`](firmware/README.md) — USB descriptors, PIO I2S engine, CDC CLI, and flashing instructions
- [`tests/README.md`](tests/README.md) — Live RF carrier tests, safety interlocks, and verification workflow

---

## Full-Scale DAC Signal Path (`0x01..0xFF`)

At full TX gain (`TXGAIN=255`, default), the TX gateware drives the full symmetric dynamic range of the `MS9708` 8-bit offset-binary DAC (`[-127..+127]` $\rightarrow$ `0x01..0xFF` around `0x80` idle midscale, `0.00 dBFS` with zero DC bias):

- **`TONE` (`TXMODE,TONE`):** Constant-envelope full-scale `32767` amplitude with exact `256/256` (`1.000`) gain $\rightarrow$ `0x01..0xFF` (`0.00 dBFS`).
- **`CW` (`TXMODE,CW`, `CWKEY,1`):** Shaped `~2.54 ms` raised envelope ramping smoothly to `32767` with exact `256/256` gain $\rightarrow$ `0x01..0xFF` (`0.00 dBFS`).
- **`IQ` (`TXMODE,IQ` at `48 kHz` / `96 kHz`):** Full-scale USB `S16_LE` (`-32768..+32767`) passes through the unity-gain 2x FIR interpolator, `125/128` 3-stage CIC interpolator, and pre-mixer `131/128` CIC gain compensation (`262/256 * 125/128 = 0.9995`), reaching `0x01..0xFF` (`-0.02 dBFS`) with `> 88 dB` opposite-sideband suppression and `< -88 dBc` two-tone IMD3.
- **`TEST` (`TXMODE,TEST`):** Raw `7.68 MHz` rail-to-rail `0x00`/`0xFF` square wave bypassing NCO/DSP for hardware DAC checkout.

---

## Status LEDs (RX & TX)

The Dev-iCE iCE40UP5K tri-color LED pins (`led_red` = Pin 39, `led_yellow` = Pin 40, `led_green` = Pin 41) are **active-low** (`0` = ON, `1` = OFF), verified in `gateware/half_duplex_rx/ddc_rx_top.sv` and `gateware/half_duplex_tx/ddc_tx_122m_top.sv`. The RP2040 onboard LED (`GPIO 25`, `firmware/main.c`) is **active-high**.

| LED (Pin) | RX Mode (`ddc_sdr_rx.bin`) | TX Mode (`ddc_sdr_tx_122m.bin` & `ddc_sdr_tx_61m.bin`) |
| --- | --- | --- |
| **FPGA Green** (`Pin 41`, `led_green`) | **Solid ON** once 255-cycle `30.72 MHz` power-on reset finishes (`~internal_rst_n`) | **Solid ON** once `SB_PLL40_CORE` locks (`122.88 MHz` DDR or `61.44 MHz` SDR) and 256-cycle `clk_61m` POR finishes (`~internal_rst_n`) |
| **FPGA Yellow** (`Pin 40`, `led_yellow`) | **Pulses ON** (`~0.55 s`, `2^24` cycles @ `30.72 MHz`) on valid RX SPI commands (`FREQ`, `RATE`, `CLR_OTR`) | **Pulses ON** (`~341 ms` @ `48 kHz` / `~170 ms` @ `96 kHz` via `i2s_ws` timer) on any SPI command (`FREQ`, `TXFREQ`, `RATE`, `TX_CTRL`, `TX_GAIN`) |
| **FPGA Red** (`Pin 39`, `led_red`) | **Always OFF** (`1'b1`) | **Solid ON** while RF output is active (`~rf_active`: `tx_enable` with `IQ`/`TONE`/`TEST`, or `CW` with non-zero shaped envelope) |
| **RP2040 LED** (`GPIO 25`) | **Fast blink** (`200 ms`) while FPGA not ready; **1 Hz blink** when RX ready | **Solid ON** while `ptt_active` (`TX,1`) |

---

## Quick Start: Build & Flash

### Prerequisites
- **Gateware tools:** `yosys`, `nextpnr-ice40`, `icepack`, `iverilog`, `vvp`, `python3` (OSS CAD Suite is auto-detected in `/tmp/toolchains/oss-cad-suite/bin`, `~/opt/oss-cad-suite/bin`, etc.)
- **Firmware tools:** `cmake`, `arm-none-eabi-gcc`, `pico-sdk` (`frohro/pico-ice-sdk`), `tinyusb` (`0.21.0`), `picotool`
- **Host / Flashing:** Python 3.10+ with `pyserial` (and `dfu-util` / `picotool` as needed)
- **Automated lean installer:** `bash tools/setup_toolchains.sh all` (or install individual components into `/tmp/toolchains/`)

### 1. Simulate & Build Gateware Bitstreams
`gateware/build_gateware.sh` defaults to `DAC_DDR_122M=1` (`122.88 MSPS` DDR TX with `P=8` `nco_122m_p8.sv`) and automatically builds/simulates **both** RX (`ddc_sdr_rx.bin`) and the selected TX bitstream:
```bash
# Default: run all simulations (NCO P=10 + EBR check, RX, TX FIR->CIC, 122.88M DDR TX w/ P=8 NCO)
# and build BOTH ddc_sdr_rx.bin + ddc_sdr_tx_122m.bin:
bash gateware/build_gateware.sh all

# Optional 61.44 MSPS SDR TX variant (P=10 nco_122m.sv -> ddc_sdr_rx.bin + ddc_sdr_tx_61m.bin):
DAC_DDR_122M=0 bash gateware/build_gateware.sh all

# Optional: override which NCO .sv is used for TX (auto | p8 | p10 | /path/to/nco.sv) or RX (RX_NCO_SV=...):
TX_NCO=p10 bash gateware/build_gateware.sh all
```

### 2. Build RP2040 Firmware (`.uf2`)
`firmware/build.sh` automatically checks/rebuilds **both** `ddc_sdr_rx.bin` and the selected TX bitstream (`ddc_sdr_tx_122m.bin` default with `DAC_DDR_122M=1`, or `ddc_sdr_tx_61m.bin` with `DAC_DDR_122M=0`), syncs both into `firmware/bitstreams/`, and embeds them into a single flashable `.uf2`:
```bash
# Default 122.88 MSPS DDR firmware (P=8 dithered TX NCO) -> firmware/build/ddc_sdr_122m.uf2:
(cd firmware && ./build.sh)

# 61.44 MSPS SDR firmware (P=10 dithered TX NCO) -> firmware/build/ddc_sdr_61m.uf2:
(cd firmware && DAC_DDR_122M=0 ./build.sh)
```

### 3. Flash to Pico Dev-iCE & Verify TX Carrier
Connect a `50 Ω` dummy load or `>= 30 dB` attenuator before keying RF:
```bash
# Flash UF2 (works with running CDC firmware or in BOOTSEL mode):
python3 firmware/tools/flash_rp2040.py --sudo firmware/build/ddc_sdr_122m.uf2

# Or build, flash, and key a full-scale 14.050 MHz carrier in one command:
bash tests/build_flash_test.sh --sudo
```
