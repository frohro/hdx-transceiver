# Dev-iCE Transceiver Test Suite

Staged verification suite for the **Pico Dev-iCE** HF DDC/DUC transceiver, progressing from zero-hardware DSP and RTL checks up to live full-duplex `48 kHz` / `96 kHz` RF verification.

---

## Test Inventory

| Script | Hardware Needed? | What It Verifies |
| --- | --- | --- |
| `test_offline_dsp_vectors.py` | None | DUC FIR + CIC³ passband flatness (`<= 0.08 dB`), stopband (`< -48 dB`), USB/LSB parity at `48`/`96 kHz`, CW ramp, USB descriptor length (`396 B`), SPI opcode parity, and `OPMODE`/watchdog tokens |
| `test_tx_modulation.py` | Optional (`--live`) | `TONE`, `CW`, `IQ` USB/LSB (`48`/`96 kHz`), and Two-Tone SSB (`700 + 1900 Hz`) IMD3 in DSP model + `ddc_fdx_top` Icarus Verilog RTL (including 14.050 MHz Nyquist image beat vs post-15 MHz LPF), plus `--live` FDX loopback |
| `test_stage1_i2s_loopback.py` | Yes (USB) | Bit-exact 16-bit (`S16_LE`) full-duplex UAC1 $\leftrightarrow$ PIO $\leftrightarrow$ FPGA I2S loopback (`WS=0` I, `WS=1` Q) and async feedback tracking at `48 kHz` and `96 kHz` |
| `test_stage2_ptt_cdc.py` | Yes (USB) | Default half-duplex `FPGA,LOAD,RX` / `TX` CRAM swap (~994 ms), `GPIO 28` T/R switching, `REF,1` safety interlock, `TXTIMEOUT` watchdog, and rapid PTT cycles |
| `test_stage3_rf_signals.py` | Yes (USB + RF load/attenuator) | Live RF emission in `tone`, `cw`, `iq` (`48`/`96 kHz`, USB/LSB), and `safe` (`TX,0`) modes |
| `tx_carrier_test.py` | Yes (USB + RF load/attenuator) | Interactive continuous `TONE`, `CW` (`CWKEY,1`), or `TEST` (`7.68 MHz` DAC check) carrier bring-up with SPI `fpga_stat` readback while holding CDC DTR high |
| `build_flash_test.sh` | Yes (USB) | End-to-end gateware sim + synth (`61.44 MSPS` default or `--122m` DDR) + firmware build (`ddc_sdr_{61m,122m}.uf2`) + flash + `tx_carrier_test.py` |
| `test_full_duplex.py` | Yes (USB) | Unified `FDX` bitstream: no-swap PTT (`< 30 ms`), `REF,1` interlock, `OPMODE` switching (`SIMPLEX` \| `PURESIGNAL` \| `FDX`), Simplex RX blanking, and simultaneous `48`/`96 kHz` PureSignal loopback |

---

## Prerequisites

1. **Host Software:**
   - Python 3.10+ with `pyserial` (`pip install pyserial`)
   - ALSA CLI utilities (`aplay`, `arecord` from `alsa-utils`)
   - Optional for RTL cross-checks: `iverilog` + `vvp`
   - Optional for Stage 1 / 122.88M CRAM loading: `dfu-util`
2. **Linux `udev` Rule (run once on the machine wired to the Pico Dev-iCE):**
   ```bash
   sudo cp firmware/tools/99-ddc-sdr.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger
   sudo usermod -aG dialout,plugdev,audio "$USER"
   ```
   *(Stops `ModemManager` from grabbing `/dev/ttyACM*` and allows non-root access to CDC, DFU, and RP2040 `BOOTSEL`.)*
3. **RF Safety (Stage 3 / Live RF Tests):**
   - Connect a `50 Ω` dummy load or `>= 30 dB` attenuation before keying live RF into a TinySA, oscilloscope, or test receiver.

---

## Stage 0: Offline DSP, RTL & Protocol Verification (No Hardware)

Run these anytime after editing gateware, DSP coefficients, USB descriptors, or firmware logic:

```bash
python3 tests/test_offline_dsp_vectors.py
python3 tests/test_tx_modulation.py --freq 14050000 --gain 128
python3 tests/test_tx_modulation.py --freq 7074000 --gain 128 --skip-rtl
./gateware/build_gateware.sh sim
```

Notes on `test_tx_modulation.py`:
- Uses `gateware/stage3_ddc_tx/tx_duc_model.py` and runs `gateware/full_duplex/tx_modulation_tb.sv` via Icarus Verilog (pass `--skip-rtl` if `iverilog` is not installed).
- At `14.050 MHz` (`30.72 MSPS` DAC), the raw Zero-Order-Hold DAC exhibits an ~85% envelope beat against its `16.670 MHz` (`30.72 - 14.05`) first Nyquist image; `test_tx_modulation.py` verifies both the clean in-band SFDR (`~48.4 dB`, zero real `2.62 MHz` baseband beat) and that passing the raw ZOH DAC waveform through a `15 MHz` reconstruction LPF collapses envelope ripple to `< 8%`.

---

## Preparing Hardware: Build Gateware & Flash Unified `.uf2`

Hardware tests require `DDC SDR 0.3` firmware on the RP2040. Build the gateware + rate-tagged `.uf2` and flash it in one step (works both locally and remotely over SSH without pressing `BOOTSEL`):

```bash
# One-shot build, synth, flash & carrier check (61.44 MSPS SDR default -> ddc_sdr_61m.uf2):
bash tests/build_flash_test.sh

# Or test experimental 122.88 MSPS DDR (-> ddc_sdr_122m.uf2):
bash tests/build_flash_test.sh --122m

# Manual step-by-step build:
./gateware/build_gateware.sh
(cd firmware && ./build.sh)
python3 firmware/tools/flash_rp2040.py firmware/build/ddc_sdr_61m.uf2
```

*(If flashing from another workstation, copy `firmware/build/ddc_sdr_61m.uf2` or `ddc_sdr_122m.uf2` over with `scp` and run `flash_rp2040.py --sudo` over `ssh`. See `firmware/README.md` for manual fallback and first-time physical `BOOTSEL` steps.)*

---

## Stage 1: USB Audio $\leftrightarrow$ RP2040 PIO $\leftrightarrow$ FPGA I2S Loopback

Loads `gateware/build/i2s_tx_loopback.bin` temporarily into iCE40 CRAM over USB DFU (`--dfu`) and verifies bit-exact 16-bit (`S16_LE`) stereo I/Q framing (MSB-aligned in 32-bit Left-Justified-with-Philips-channel-order I2S slots) and UAC1 async feedback tracking:

```bash
python3 tests/test_stage1_i2s_loopback.py --rate 48000 --dfu gateware/build/i2s_tx_loopback.bin
python3 tests/test_stage1_i2s_loopback.py --rate 96000 --dfu gateware/build/i2s_tx_loopback.bin
```

*Important:* Stage 1 replaces FPGA CRAM with the loopback test image (`FPGA,DFU`). Restore `FDX` or `RX` afterwards (`FPGA,LOAD,FDX` or `FPGA,LOAD,RX`, which Stage 2 and `test_full_duplex.py` also do automatically).

---

## Stage 2: Half-Duplex PTT, T/R Pin, Watchdog & CRAM Swap

Verifies default half-duplex `FPGA,LOAD,RX` $\leftrightarrow$ `TX` bitstream swapping (~994 ms), `GPIO 28` T/R pin polarity, `REF,1` VNA interlock, `TXTIMEOUT` auto-release, and repeated swap cycles:

```bash
python3 tests/test_stage2_ptt_cdc.py
python3 tests/test_stage2_ptt_cdc.py --cycles 10
```

---

## Stage 3: Live RF Emission (`TONE`, `CW`, `IQ`, `safe`)

Use low `--gain` (default `16/255`) into `>= 30 dB` attenuation:

```bash
python3 tests/test_stage3_rf_signals.py tone --freq 7074000 --gain 16 --duration 3
python3 tests/test_stage3_rf_signals.py cw   --freq 7030000 --gain 16 --cycles 4
python3 tests/test_stage3_rf_signals.py iq   --freq 7074000 --tone 1500 --sideband usb --gain 16
python3 tests/test_stage3_rf_signals.py iq   --freq 7074000 --tone 1500 --sideband lsb --gain 16
python3 tests/test_stage3_rf_signals.py iq   --freq 7074000 --tone 1500 --sideband usb --gain 16 --rate 96000
python3 tests/test_stage3_rf_signals.py safe
```

### Interactive Continuous Carrier Bring-Up (`tx_carrier_test.py`)
Runs pre-flight checks (`VER`, `FPGA,STATUS`, `REF,0` interlock), ensures the optional TX auto-timeout is disabled (`TXTIMEOUT,0`), sets `TXFREQ,0`, and holds CDC **DTR** high with a continuous `TONE` or `CW` (`CWKEY,1`) carrier until you press **ENTER** or **Ctrl+C** (then cleanly unkeys `TX,0`):

```bash
python3 tests/tx_carrier_test.py --freq 14050000 --gain 255 --mode tone
python3 tests/tx_carrier_test.py --freq 7030000 --gain 64 --mode cw --port /dev/ttyACM0
python3 tests/tx_carrier_test.py --gain 255 --mode test
```

> **Note on 20m (`14.050 MHz`) Scope Waveforms:** The default `61.44 MSPS` SDR TX bitstream (`ddc_sdr_tx_61m.bin`) places the first `14.050 MHz` Nyquist image at `47.39 MHz`. The optional `122.88 MSPS` DDR TX bitstream (`ddc_sdr_tx_122m.bin`, built via `--122m` or `DAC_DDR_122M=1`) pushes that first image up to `108.83 MHz`.

---

## Full-Duplex (`OPMODE`) & Live Modulation Self-Tests

### 1. Unified FDX + `OPMODE` Verification (`test_full_duplex.py`)
Tests `FPGA,LOAD,FDX`, fast no-swap PTT (`< 30 ms`), `REF,1` & `TXTIMEOUT` safety guards, software `OPMODE` (`SIMPLEX` \| `PURESIGNAL` \| `FDX`) including Simplex RX blanking during TX, and simultaneous `48`/`96 kHz` PureSignal feedback capture:

```bash
python3 tests/test_full_duplex.py --rate 48000 --freq 7074000 --tone 1500 --gain 32 --pga 0
python3 tests/test_full_duplex.py --rate 96000 --freq 7074000 --tone 1500 --gain 32 --pga 0
```

### 2. Live FDX Modulation & Two-Tone IMD3 (`test_tx_modulation.py --live`)
Uses `OPMODE,FDX` split-LO (`FREQ = f_tx - 1500`, `TXFREQ = f_tx`) to check `TONE` carrier envelope ripple inside the passband, then `OPMODE,PURESIGNAL` to measure live USB/LSB suppression and Two-Tone (`700 + 1900 Hz`) IMD3 over internal RF-leakage loopback:

```bash
python3 tests/test_tx_modulation.py --live --freq 14050000 --gain 128 --pga 0
```

---

## Common CLI Flags & Troubleshooting

- **Explicit ports/devices:** All live scripts accept `--port /dev/ttyACM0` and audio-streaming scripts accept `--alsa plughw:X,0` (defaults auto-detect VID:PID `1209:b1c0` and `arecord -l`).
- **Stuck in `TX,1`:** Run `python3 tests/test_stage3_rf_signals.py safe` (or close CDC DTR, which immediately drops PTT).
- **Audio device busy / rate rejected:** Set `DDC SDR 2026` to **Off** in `pavucontrol` (PulseAudio/PipeWire), as `tud_audio_set_itf_cb()` requires matching `48000` or `96000` rates when capture and playback are both open.
- **Unattended recovery:** Firmware includes a 4 s RP2040 hardware watchdog (`wdog=1` in `DEBUG` if triggered) and a `RESET` CDC command.
