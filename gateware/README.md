# Dev-iCE iCE40UP5K-SG48 — 122.88 MSPS Half-Duplex TX Gateware

SystemVerilog gateware for the **Lattice iCE40UP5K-SG48** FPGA on the **Pico Dev-iCE** board, implementing the **122.88 MSPS Half-Duplex DUC Transmitter** (`ddc_sdr_tx_122m.bin`), which pushes the 20m (`14.050 MHz`) first Nyquist image from `16.67 MHz` up to `108.83 MHz`.

---

## Directory & Module Inventory

```text
gateware/
├── README.md                           # This file
├── build_gateware.sh                   # Icarus Verilog sim + Yosys / nextpnr-ice40 / icepack build
├── common/
│   ├── tx_122m.pcf                     # Half-duplex TX PCF omitting Pin 35 (adc_data[7]) to unlock UP5K PLL
│   ├── flat_response.pcf               # Reference board PCF (do not use for 122.88 MSPS PLL build)
│   ├── spi_cmd_parser.sv               # 8-byte SPI command decoder & clock-domain synchronizer
│   ├── i2s_clock_master.sv             # 48 kHz (3.072 MHz BCK) & 96 kHz (6.144 MHz BCK) master
│   ├── i2s_slave_rx.sv                 # Deserializes 32-bit I2S slots (16-bit I/Q in [31:16]) from RP2040
│   ├── i2s_serializer.sv               # Shared I2S serializer utility
│   ├── nco.sv                          # Shared 32-bit NCO utility
│   └── nco_sine.mem / nco_cosine.mem   # Signed 8-bit LUT initialization files
└── half_duplex_tx/
    ├── ddc_tx_122m_top.sv              # 122.88 MSPS half-duplex TX top (ddc_sdr_tx_122m.bin)
    ├── tx_61m_datapath.sv              # Single-clock 61.44 MHz (ce_30m) I2S + FIR + CIC pipeline
    ├── nco_122m.sv                     # 16+16 pipelined dual-phase 122.88 MSPS NCO
    ├── tx_upconverter_122m.sv          # 2x linear interp + pre-gain + even/odd quadrature mixers
    ├── clocks_122m.py                  # nextpnr-ice40 --pre-pack timing constraints (122.88 / 61.44 MHz)
    ├── ddc_tx_122m_tb.sv               # Self-checking 122.88 MSPS RTL TB (14.050 MHz image-free + USB/LSB)
    └── tx_duc_122m_model.py            # Python golden reference model for 122.88 MSPS DUC
```

---

## Target Image & Resource Baseline (`iCE40UP5K-SG48`)

Uses `common/tx_122m.pcf` and `half_duplex_tx/clocks_122m.py` (`--pre-pack`) to drive `clk_61m = 61.44 MHz` internal fabric logic and `122.88 MSPS` DDR `dac_data`/`dac_clk`.

| Bitstream (`build/*.bin`) | Top Module | LCs (`5280`) | EBR RAM (`30`) | DSP `SB_MAC16` (`8`) | Primary Clock $F_{\max}$ | `spi_sck` $F_{\max}$ |
| --- | --- | --- | --- | --- | --- | --- |
| `ddc_sdr_tx_122m.bin` | `ddc_tx_122m_top` | `3238` (61%) | `2` (6%) | `7` (87%) | `71.79 MHz` default (`69.29–74.11 MHz` across seeds; `122.88 MSPS` DDR) | `55.72 MHz` |

*(Only **1 `SB_MAC16`** DSP block remains free—keep DSP usage within `8/8` when modifying the datapath.)*

---

## FPGA Pinout (`common/tx_122m.pcf`)

| Signal Group | Pin(s) | Notes |
| --- | --- | --- |
| Master Clock (`clk`) | `37` (`GBIN`) | `30.720 MHz` master oscillator |
| MS9280 ADC (`adc_clk`, `adc_data[6:0]`, `adc_otr`) | `23`, `25–28,31–34`, `36` | `adc_clk = 0` in TX-only build; **Pin 35 (`adc_data[7]`) is omitted** to unlock `SB_PLL40_CORE` |
| MS9708 DAC (`dac_clk`, `dac_data[7:0]`) | `6`, `4,3,2,48,47,46,45,44` | `122.88 MSPS` DDR via `SB_IO`; `0x80` idle midscale |
| Pico SPI0 (`spi_miso/mosi/sck/cs`) | `14, 17, 15, 16` | `10 MHz` runtime SPI control (`spi_miso` held `0`) |
| I2S (`i2s_bck`, `i2s_ws`, `i2s_rx_data`, `i2s_tx_data`) | `12, 9, 11, 10` | Maps to Pico GPIOs `15, 16, 14, 13` respectively |
| `fpga_int` | `13` | Maps to Pico `GPIO 0` (tied `0` in TX-only build) |
| Rotary Encoder (`a`, `b`, `button`) | `38, 42, 43` | Declared on top ports; reserved/unused |
| PMOD Header (`pmod[3:0]`) | `21, 19, 18, 20` | Declared on top ports; reserved/unused |
| Tri-Color RGB LED (`red`, `yellow`, `green`) | `39, 40, 41` | Active-low: green=reset, yellow=SPI activity pulse, red=`rf_active` |

---

## Architecture Notes

### 1. Common Interfaces (`common/`)
* **`spi_cmd_parser.sv`**: Parses 8-byte SPI frames (`0xD5` sync, `0x01` version, `command`, `0x04` length, 4-byte LE payload) on `posedge spi_sck` (`spi_csn` active-low async reset) and crosses to the DSP clock via a toggle handshake:
  * `0x01`: `cmd_freq_val` (32-bit NCO FCW, scaled for `30.72 MHz` — divided by 4 inside `nco_122m.sv`)
  * `0x02`: `cmd_rate_val` (`96000` or `1` sets `rate_select_reg = 1`)
  * `0x04`: `cmd_clear_otr`
  * `0x05`: `cmd_tx_ctrl_val` (`[0]=tx_enable`, `[2:1]=tx_mode`, `[3]=cw_key`)
  * `0x06`: `cmd_tx_gain_val` (`[7:0]=tx_gain`)
  * `0x07`: `cmd_tx_freq_val` (32-bit split TX NCO FCW)
* **`i2s_clock_master.sv` & `i2s_slave_rx.sv`**:
  * `48 kHz` (`rate_96 = 0`): `3.072 MHz` `BCK` (50% duty cycle).
  * `96 kHz` (`rate_96 = 1`): `6.144 MHz` `BCK` (3 cycles low / 2 cycles high = 60/40% duty cycle).
  * Uses **Left-Justified bit timing with Philips channel order**: `WS = 0` is Left (**I**), `WS = 1` is Right (**Q**), zero dummy delay bit after `WS` transitions. `i2s_slave_rx.sv` matches a 2-stage data synchronizer with 2-cycle delays on `i2s_bck`/`i2s_ws` and outputs `sample_i`/`sample_q` (`[31:8]`).

### 2. 122.88 MSPS TX Pipeline (`half_duplex_tx/`)
* **PLL & Clocking (`tx_122m.pcf` + `ddc_tx_122m_top.sv`)**: `SB_PLL40_CORE` (`DIVR=0, DIVF=31, DIVQ=3`) multiplies `30.72 MHz` (Pin 37) to `clk_122m = 122.88 MHz`, feeding a register-divided `clk_61m = 61.44 MHz` global buffer (`SB_GB`) and synchronous `ce_30m` clock enable.
* **Single-Clock Datapath (`tx_61m_datapath.sv`)**: Runs I2S master/slave, 2x CIC-compensating FIR (`1 SB_MAC16`), and 3-stage CIC (`R=320` @ 48 kHz, `R=160` @ 96 kHz) on `clk_61m` gated by `ce_30m`, avoiding CDC FIFOs.
* **16+16 Pipelined Dual-Phase NCO (`nco_122m.sv`)**: Divides the `30.72 MHz`-scaled FCW by 4 internally, splits the 32-bit accumulator into a `16+16`-bit registered carry pipeline (`<=16`-bit carries), and outputs simultaneous `even` and `odd` `(cos, sin)` pairs every `61.44 MHz` cycle using `nco_sine.mem` / `nco_cosine.mem`.
* **Upconverter (`tx_upconverter_122m.sv`)**: Pre-multiplies I/Q by `tx_gain` (`2x SB_MAC16`), linearly interpolates `(x_n + x_{n+1})/2` to suppress the `30.72 MHz` baseband image, drives four parallel quadrature mixers (`4x SB_MAC16`), and streams alternating `even`/`odd` offset-binary bytes into `SB_IO` DDR pins at `122.88 MSPS` (clamped to `0x80` when idle).

---

## Simulation & Synthesis

Run simulation from `gateware/common` (or via `build_gateware.sh`, which `cd`s into `common` so `$readmemh("nco_*.mem")` resolves cleanly):

```bash
./gateware/build_gateware.sh sim
./gateware/build_gateware.sh synth
```

### Baseline Testbench (`ddc_tx_122m_tb.sv`)
* Verifies `122.88 MSPS` TONE @ `14.050 MHz` (`carrier = -0.23 dBFS`, `16.67 MHz` image suppressed to `-50.87 dBFS`), `+3 kHz` USB (`97.92 dB` suppression), and `-3 kHz` LSB (`99.54 dB` suppression), cross-checked against `tx_duc_122m_model.py`.

### Local Hardware Deployment (User Runs Locally)
```bash
(cd firmware && ./build.sh)
python3 firmware/tools/flash_rp2040.py --sudo firmware/build/ddc_sdr.uf2
# Or load CRAM temporarily via DFU:
python3 firmware/tools/dfu_fpga.py gateware/build/ddc_sdr_tx_122m.bin
```
