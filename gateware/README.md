# Dev-iCE iCE40UP5K-SG48 — Half-Duplex TX Gateware (`61.44 MSPS` SDR / `122.88 MSPS` DDR)

SystemVerilog gateware for the **Lattice iCE40UP5K-SG48** FPGA on the **Pico Dev-iCE** board, implementing the **Half-Duplex DUC Transmitter** (`ddc_tx_122m_top`):
- **Default (`DAC_DDR_122M=0` $\rightarrow$ `ddc_sdr_tx_61m.bin`, verified on hardware):** `61.44 MSPS` SDR DAC output, pushing the 20m (`14.050 MHz`) first Nyquist image from `16.67 MHz` up to `47.39 MHz`.
- **Optional (`DAC_DDR_122M=1` $\rightarrow$ `ddc_sdr_tx_122m.bin`, experimental):** `122.88 MSPS` DDR DAC output (`dac_odd_d1` half-cycle alignment + `posedge clk_122m` `dac_clk`), pushing the first Nyquist image up to `108.83 MHz`.

---

## Directory & Module Inventory

```text
gateware/
├── README.md                           # This file
├── build_gateware.sh                   # Icarus Verilog sim + Yosys / nextpnr-ice40 / icepack build
├── common/
│   ├── tx_122m.pcf                     # Half-duplex TX PCF omitting Pin 35 (adc_data[7]) to unlock UP5K PLL
│   ├── flat_response.pcf               # Reference board PCF (do not use for TX PLL build)
│   ├── spi_cmd_parser.sv               # 8-byte SPI command decoder, MISO status readback & toggle CDC
│   ├── i2s_clock_master.sv             # 48 kHz (3.072 MHz BCK) & 96 kHz (6.144 MHz BCK) master
│   ├── i2s_slave_rx.sv                 # Deserializes 32-bit I2S slots (16-bit I/Q in [31:16]) from RP2040
│   ├── i2s_serializer.sv               # Shared I2S serializer utility
│   ├── nco.sv                          # Shared 32-bit NCO utility
│   └── nco_sine.mem / nco_cosine.mem   # Signed 8-bit LUT initialization files
└── half_duplex_tx/
    ├── ddc_tx_122m_top.sv              # Half-duplex TX top (61.44M SDR default or -DDAC_DDR_122M=1 122.88M DDR)
    ├── tx_61m_datapath.sv              # Single-clock 61.44 MHz (ce_30m) I2S + FIR + CIC pipeline
    ├── nco_122m.sv                     # 16+16 pipelined dual-phase NCO
    ├── tx_upconverter_122m.sv          # 2x linear interp + pre-gain + even/odd quadrature mixers
    ├── clocks_122m.py                  # nextpnr-ice40 --pre-pack timing constraints (122.88 / 61.44 / 16 MHz)
    ├── ddc_tx_122m_tb.sv               # Self-checking RTL TB (61.44M SDR & 122.88M DDR image + USB/LSB + SPI)
    └── tx_duc_122m_model.py            # Python golden reference model for 122.88 MSPS DUC
```

---

## Target Images & Resource Baseline (`iCE40UP5K-SG48`)

Uses `common/tx_122m.pcf` and `half_duplex_tx/clocks_122m.py` (`--pre-pack`) to run internal DSP fabric at `clk_61m = 61.44 MHz`:

| Bitstream (`build/*.bin`) | DAC Mode | PLL / Clocks | DSP `SB_MAC16` (`8`) | Primary Clock `clk_61m` | Notes |
| --- | --- | --- | --- | --- | --- |
| `ddc_sdr_tx_61m.bin` | `61.44 MSPS` SDR *(Default)* | `DIVQ=4` $\rightarrow$ `61.44 MHz` | `5` (62%) | `71.04 MHz` (PASS at `61.44 MHz`) | Verified on Pico Dev-iCE hardware; `dac_clk` rises on `negedge clk_61m` |
| `ddc_sdr_tx_122m.bin` | `122.88 MSPS` DDR *(`--122m`)* | `DIVQ=3` $\rightarrow$ `122.88 MHz` / 2 | `7` (87%) | `68.10 MHz` (`67.1–71.7 MHz` seeds 0–5, PASS) | Experimental MS9708 DDR overclock (`dac_odd_d1` + `posedge clk_122m` `dac_clk`, `clk_122m = 251.57 MHz`) |

*(Keep DSP usage within `8/8` `SB_MAC16` blocks and avoid inline `= 0` `init` values on reset-free DSP registers so Yosys `ice40_dsp` does not create driver conflicts.)*

---

## FPGA Pinout (`common/tx_122m.pcf`)

| Signal Group | Pin(s) | Notes |
| --- | --- | --- |
| Master Clock (`clk`) | `37` (`GBIN`) | `30.720 MHz` master oscillator |
| MS9280 ADC (`adc_clk`, `adc_data[6:0]`, `adc_otr`) | `23`, `25–28,31–34`, `36` | `adc_clk = 0` in TX-only build; **Pin 35 (`adc_data[7]`) is omitted** to unlock `SB_PLL40_CORE` |
| MS9708 DAC (`dac_clk`, `dac_data[7:0]`) | `6`, `4,3,2,48,47,46,45,44` | `61.44 MSPS` SDR (default) or `122.88 MSPS` DDR via `SB_IO`; `0x80` idle midscale |
| Pico SPI0 (`spi_miso/mosi/sck/cs`) | `14, 17, 15, 16` | `4 MHz` runtime SPI control (`0x03` shifts 32-bit `status_word` out on `spi_miso`) |
| I2S (`i2s_bck`, `i2s_ws`, `i2s_rx_data`, `i2s_tx_data`) | `12, 9, 11, 10` | Maps to Pico GPIOs `15, 16, 14, 13` respectively |
| `fpga_int` | `13` | Maps to Pico `GPIO 0` (tied `0` in TX-only build) |
| Rotary Encoder (`a`, `b`, `button`) | `38, 42, 43` | Declared on top ports; reserved/unused |
| PMOD Header (`pmod[3:0]`) | `21, 19, 18, 20` | Declared on top ports; reserved/unused |
| Tri-Color RGB LED (`red`, `yellow`, `green`) | `39, 40, 41` | Active-low: green=`internal_rst_n`, yellow=SPI activity pulse, red=`rf_active` |

---

## Architecture Notes

### 1. Common Interfaces (`common/`)
* **`spi_cmd_parser.sv`**: Parses 8-byte SPI frames (`0xD5` sync, `0x01` version, `command`, `0x04` length, 4-byte LE payload) on `posedge spi_sck` (`spi_csn` active-low async reset), shifts out 32-bit `status_word` on `negedge spi_sck` over `spi_miso` when `command == 0x03`, and crosses to `clk_61m` via a toggle handshake:
  * `0x01`: `cmd_freq_val` (32-bit NCO FCW, scaled for `30.72 MHz` — divided by 4 inside `nco_122m.sv`)
  * `0x02`: `cmd_rate_val` (`96000` or `1` sets `rate_select_reg = 1`)
  * `0x03`: `CMD_GET_STATUS` — latches `{8'hA5, spi_rx_count, tx_gain, lock_s2, rst_n, fcw_nz, rf_active, cw_key, tx_mode, tx_en}` onto `spi_miso`
  * `0x04`: `cmd_clear_otr`
  * `0x05`: `cmd_tx_ctrl_val` (`[0]=tx_enable`, `[2:1]=tx_mode` (`0: IQ`, `1: CW`, `2: TONE`, `3: TEST`), `[3]=cw_key`)
  * `0x06`: `cmd_tx_gain_val` (`[7:0]=tx_gain`)
  * `0x07`: `cmd_tx_freq_val` (32-bit split TX NCO FCW)
* **`i2s_clock_master.sv` & `i2s_slave_rx.sv`**:
  * `48 kHz` (`rate_96 = 0`): `3.072 MHz` `BCK` (50% duty cycle).
  * `96 kHz` (`rate_96 = 1`): `6.144 MHz` `BCK` (3 cycles low / 2 cycles high = 60/40% duty cycle).
  * Uses **Left-Justified bit timing with Philips channel order**: `WS = 0` is Left (**I**), `WS = 1` is Right (**Q**), zero dummy delay bit after `WS` transitions. `i2s_slave_rx.sv` matches a 2-stage data synchronizer with 2-cycle delays on `i2s_bck`/`i2s_ws` and outputs `sample_i`/`sample_q` (`[31:8]`).

### 2. Half-Duplex TX Pipeline (`half_duplex_tx/`)
* **PLL & Clocking (`tx_122m.pcf` + `ddc_tx_122m_top.sv`)**:
  * **Default (`61.44 MSPS` SDR)**: `SB_PLL40_CORE` (`DIVR=0, DIVF=31, DIVQ=4`) multiplies `30.72 MHz` (Pin 37) to `clk_61m = 61.44 MHz` via `SB_GB` plus synchronous `ce_30m` clock enable; `dac_data[7:0]` updates on `posedge clk_61m` and `dac_clk` rises on `negedge clk_61m` (`~8.14 ns` setup/hold/PW).
  * **DDR Option (`-DDAC_DDR_122M=1`, `122.88 MSPS` DDR)**: `SB_PLL40_CORE` (`DIVQ=3`) outputs `clk_122m = 122.88 MHz`, divided by 2 in fabric to `clk_61m = 61.44 MHz`; `dac_odd_d1` aligns `odd` samples for `negedge clk_61m` capture in `SB_IO` DDR while `dac_clk` rises on `posedge clk_122m`.
* **Single-Clock Datapath (`tx_61m_datapath.sv`)**: Runs I2S master/slave, 2x CIC-compensating FIR (`1 SB_MAC16`), and 3-stage CIC (`R=320` @ 48 kHz, `R=160` @ 96 kHz) on `clk_61m` gated by `ce_30m`, avoiding CDC FIFOs.
* **16+16 Pipelined Dual-Phase NCO (`nco_122m.sv`)**: Divides the `30.72 MHz`-scaled FCW by 4 internally, splits the 32-bit accumulator into a `16+16`-bit registered carry pipeline (`<=16`-bit carries), and reads `SB_RAM40_4K` EBR LUTs (`nco_sine.mem` / `nco_cosine.mem`) every `61.44 MHz` cycle.
* **Upconverter (`tx_upconverter_122m.sv`)**: Pre-multiplies I/Q by `tx_gain` (`SB_MAC16`), linearly interpolates `(x_n + x_{n+1})/2`, drives parallel quadrature mixers (`SB_MAC16`) decoupled by async-reset fabric FFs (`prod_*_r`), and clamps idle output to `0x80`. Mode `3` (`TEST`) bypasses the NCO/DSP chain with a `7.68 MHz` `0x00`/`0xFF` square wave to verify DAC pins directly.

---

## Simulation & Synthesis

Run from repo root via `gateware/build_gateware.sh` (which `cd`s into `common` so `$readmemh("nco_*.mem")` resolves cleanly):

```bash
# Default verified 61.44 MSPS SDR build (ddc_sdr_tx_61m.bin):
./gateware/build_gateware.sh

# Experimental 122.88 MSPS DDR build (ddc_sdr_tx_122m.bin):
./gateware/build_gateware.sh all_122m_ddr
```

### Local Hardware Deployment (User Runs Locally)
```bash
# 61.44 MSPS SDR (default):
(cd firmware && ./build.sh)
python3 firmware/tools/flash_rp2040.py --sudo firmware/build/ddc_sdr_61m.uf2

# Or temporary DFU load to CRAM:
python3 firmware/tools/dfu_fpga.py gateware/build/ddc_sdr_tx_61m.bin
```
