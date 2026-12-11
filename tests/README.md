# Dev-iCE Transceiver Test Suite

Verification scripts and hardware bring-up utilities for the **Pico Dev-iCE** half-duplex HF DDC/DUC transceiver (`61.44 MSPS` SDR default and `122.88 MSPS` DDR). For the full DSP architecture, CIC/NCO design analysis, and SFDR plots, see [`../ARCHITECTURE.ipynb`](../ARCHITECTURE.ipynb).

---

## Test & Script Inventory

| File | Hardware Needed? | What It Runs |
| --- | --- | --- |
| `gateware/build_gateware.sh` | None | Runs NCO (`P=10`, EBR check), RX (`ddc_rx_top_tb`), TX FIR/CIC (`tx_cic_tb`), and TX DUC (`ddc_tx_122m_tb`, `P=10` SDR / `P=8` DDR) Icarus Verilog simulations plus Yosys/nextpnr FPGA builds (configurable via `TX_NCO` / `RX_NCO_SV`) |
| `gateware/half_duplex_tx/tx_duc_122m_model.py` | None | Self-contained Python bit-exact golden model verifying full `0x01..0xFF` DAC swing and `>81–95 dB` sideband suppression for both `P=10` and `P=8` dithered NCOs |
| `tx_carrier_test.py` | Yes (USB + RF load/attenuator) | Keys continuous `TONE`, `CW` (`CWKEY,1`), or `TEST` (`7.68 MHz` `0x00`/`0xFF` square wave) carrier at `--gain 255` (full DAC swing `0x01..0xFF`) with SPI `fpga_stat` readback while holding CDC DTR high |
| `build_flash_test.sh` | Yes (USB + RF load/attenuator) | End-to-end gateware sim + synth (`61.44 MSPS` SDR w/ `P=10` NCO or `--122m` DDR w/ `P=8` NCO) + firmware build (`ddc_sdr_{61m,122m}.uf2`) + flash + `tx_carrier_test.py --gain 255` |
| `test_offline_dsp_vectors.py` / `test_tx_modulation.py` | — | Legacy stage3/FDX DSP check scripts (reference `gateware/stage3_ddc_tx` and `gateware/full_duplex` from an earlier layout) |

---

## Prerequisites

1. **Host Software:**
   - Python 3.10+ with `pyserial` (`pip install pyserial`)
   - Gateware simulation/build tools: `iverilog`, `vvp`, `yosys`, `nextpnr-ice40`, `icepack` (auto-detected from `/tmp/toolchains/oss-cad-suite/bin` if present)
   - Firmware flashing: `picotool` or RP2040 `BOOTSEL` mass storage
2. **Linux `udev` Rule (run once on the machine wired to the Pico Dev-iCE):**
   ```bash
   sudo cp firmware/tools/99-ddc-sdr.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger
   sudo usermod -aG dialout,plugdev,audio "$USER"
   ```
   *(Stops `ModemManager` from grabbing `/dev/ttyACM*` and allows non-root access to CDC, DFU, and RP2040 `BOOTSEL`.)*
3. **RF Safety:**
   - Connect a `50 Ω` dummy load or `>= 30 dB` attenuation before keying live RF into an oscilloscope, spectrum analyzer, or test receiver (`tx_carrier_test.py` now defaults to `--gain 255` for full `0x01..0xFF` DAC output).

---

## Offline Gateware & Golden Model Checks (No Hardware)

```bash
# Golden Python TX DUC check (verifies 0x01..0xFF DAC span and >90 dB USB/LSB suppression):
python3 gateware/half_duplex_tx/tx_duc_122m_model.py

# Full 61.44 MSPS SDR simulation + synthesis + timing suite:
bash gateware/build_gateware.sh all

# Full 122.88 MSPS DDR simulation + synthesis + timing suite:
bash gateware/build_gateware.sh all_122m_ddr

# Targeted simulations only:
bash gateware/build_gateware.sh nco
bash gateware/build_gateware.sh rx
bash gateware/build_gateware.sh tx_cic
```

---

## One-Shot Hardware Build, Flash & Carrier Test

```bash
# 61.44 MSPS SDR (default -> firmware/build/ddc_sdr_61m.uf2):
bash tests/build_flash_test.sh --sudo

# 122.88 MSPS DDR (-> firmware/build/ddc_sdr_122m.uf2):
bash tests/build_flash_test.sh --122m --sudo
```

### Standalone Continuous Carrier Check (`tx_carrier_test.py`)
Runs pre-flight checks (`VER`, `FPGA,STATUS`, `REF,0` interlock), disables the optional TX auto-timeout (`TXTIMEOUT,0`), sets `TXFREQ,0`, prints decoded SPI `fpga_stat` readback, and holds CDC **DTR** high until you press **ENTER** or **Ctrl+C** (cleanly unkeying `TX,0` on exit):

```bash
# Full-scale 14.050 MHz TONE (default --gain 255 -> 0x01..0xFF DAC output):
python3 tests/tx_carrier_test.py --freq 14050000 --mode tone

# Full-scale CW key-down or reduced-power bring-up:
python3 tests/tx_carrier_test.py --freq 7030000 --gain 255 --mode cw --port /dev/ttyACM0

# Raw 7.68 MHz 0x00/0xFF DAC square wave (bypasses NCO/DSP):
python3 tests/tx_carrier_test.py --mode test
```

> **Note on 20m (`14.050 MHz`) Scope Waveforms:** The default `61.44 MSPS` SDR TX bitstream (`ddc_sdr_tx_61m.bin`) places the first `14.050 MHz` Nyquist image at `47.39 MHz`. The `122.88 MSPS` DDR TX bitstream (`ddc_sdr_tx_122m.bin`, built via `--122m` or `DAC_DDR_122M=1`) pushes that first image up to `108.83 MHz`.

---

## Troubleshooting

- **Stuck in `TX,1`:** Closing CDC DTR immediately drops PTT, or send `TX,0` over `/dev/ttyACM0`.
- **Audio device busy / rate rejected:** Set `DDC SDR 2026` to **Off** in `pavucontrol` (PulseAudio/PipeWire), as `tud_audio_set_itf_cb()` requires matching `48000` or `96000` rates when capture and playback are both open.
- **Unattended recovery:** Firmware includes a 4 s RP2040 hardware watchdog (`wdog=1` in `DEBUG` if triggered) and a `RESET` CDC command.
