# HDX Transceiver (`DDC SDR 0.3`)

Half-duplex HF DDC/DUC SDR transceiver for the **Pico Dev-iCE** board (**RP2040** microcontroller + **Lattice iCE40UP5K-SG48** FPGA, clocked at `30.720 MHz` with `MS9280` 10-bit ADC and `MS9708` 8-bit DAC).

The system runs standalone half-duplex RX (`ddc_sdr_rx.bin`) by default and dynamically swaps FPGA CRAM over SPI on `TX,1` (`~994 ms`) to either the verified `61.44 MSPS` SDR transmitter (`ddc_sdr_tx_61m.bin`) or the `122.88 MSPS` DDR transmitter (`ddc_sdr_tx_122m.bin`), while streaming 16-bit (`S16_LE`) quadrature audio (`48 kHz` / `96 kHz`) over USB UAC1 and control commands over USB CDC-ACM.

---

## Repository Structure

```text
.
├── README.md                  # Project overview & build guide (this file)
├── ARCHITECTURE.ipynb         # Tutorial architecture, DSP/CIC/NCO, SFDR & SVG graph guide
├── gateware/                  # iCE40UP5K SystemVerilog RTL, simulations & Yosys/nextpnr build
│   ├── common/                # Shared SPI parser, I2S modules, P=10 quarter-wave NCO & P=8 LUTs, PCFs
│   ├── half_duplex_rx/        # 30.72 MSPS DDC RX (NCO mixer -> 3-stage CIC -> 43-tap FIR -> I2S)
│   └── half_duplex_tx/        # 61.44M SDR (P=10 NCO) / 122.88M DDR (P=8 NCO) DUC TX
├── firmware/                  # RP2040 C/PIO firmware, TinyUSB UAC1/CDC/DFU, flashing tools & .uf2 build
└── tests/                     # Hardware carrier test, one-shot build/flash script & DSP verification
```

See the engineering manuals and interactive tutorial notebook for deep dives:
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

## Quick Start: Build & Flash

### Prerequisites
- **Gateware tools:** `yosys`, `nextpnr-ice40`, `icepack`, `iverilog`, `vvp`, `python3` (OSS CAD Suite is auto-detected in `/tmp/toolchains/oss-cad-suite/bin`, `~/opt/oss-cad-suite/bin`, etc.)
- **Firmware tools:** `cmake`, `arm-none-eabi-gcc`, `pico-sdk`, `pico-ice-sdk`, `tinyusb`
- **Host / Flashing:** Python 3.10+ with `pyserial` (and `dfu-util` / `picotool` as needed)

### 1. Simulate & Build Gateware Bitstreams
```bash
# Run all simulations (NCO P=10 + EBR check, RX, TX FIR->CIC, 61.44M SDR TX w/ P=10 NCO) & build ddc_sdr_rx.bin + ddc_sdr_tx_61m.bin:
bash gateware/build_gateware.sh all

# Or simulate & build the 122.88 MSPS DDR TX variant (defaults to P=8 nco_122m_p8.sv for clean UP5K placement):
bash gateware/build_gateware.sh all_122m_ddr

# Optional: override which NCO .sv is used for TX (auto | p8 | p10 | /path/to/nco.sv) or RX (RX_NCO_SV=...):
TX_NCO=p8 bash gateware/build_gateware.sh all
```

### 2. Build RP2040 Firmware (`.uf2`)
`firmware/build.sh` automatically embeds both `ddc_sdr_rx.bin` and the selected TX bitstream (`ddc_sdr_tx_61m.bin` default with `P=10` NCO, or `ddc_sdr_tx_122m.bin` with `DAC_DDR_122M=1` defaulting to `P=8` NCO) into a single flashable `.uf2`:
```bash
# Default 61.44 MSPS SDR firmware (P=10 dithered TX NCO) -> firmware/build/ddc_sdr_61m.uf2:
(cd firmware && ./build.sh)

# 122.88 MSPS DDR firmware (P=8 TX NCO) -> firmware/build/ddc_sdr_122m.uf2:
(cd firmware && DAC_DDR_122M=1 ./build.sh)
```

### 3. Flash to Pico Dev-iCE & Verify TX Carrier
Connect a `50 Ω` dummy load or `>= 30 dB` attenuator before keying RF:
```bash
# Flash UF2 (works with running CDC firmware or in BOOTSEL mode):
python3 firmware/tools/flash_rp2040.py --sudo firmware/build/ddc_sdr_61m.uf2

# Or build, flash, and key a full-scale 14.050 MHz carrier in one command:
bash tests/build_flash_test.sh --sudo
```
