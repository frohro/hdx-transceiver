# Dev-iCE RP2040 Half-Duplex Transceiver Firmware (`DDC SDR 0.3`)

This directory contains the RP2040 C/PIO firmware, TinyUSB USB descriptors, host `.uf2` flashing & FPGA DFU utilities, and embedded FPGA bitstreams for the **Pico Dev-iCE** HF DDC/DUC SDR transceiver (**source-built `ddc_sdr_rx.bin` RX (with prebuilt fallback in `bitstreams/`) + `61.44 MSPS` `ddc_sdr_tx_61m.bin` or `122.88 MSPS` `ddc_sdr_tx_122m.bin` TX**).

---

## Which Flashing Method Do I Want?

There are **two different kinds of firmware/bitstream uploads** on the Pico Dev-iCE:

| Method | Tool | What It Updates | Survives Power Cycle? | When to Use |
| --- | --- | --- | --- | --- |
| **1. Flash RP2040 `.uf2`** *(Permanent)* | `tools/flash_rp2040.py` (or `BOOTSEL` drive copy) | RP2040 flash memory (`ddc_sdr_61m.uf2` or `ddc_sdr_122m.uf2`, including C/PIO firmware **plus** embedded `RX` and rate-tagged `TX` bitstreams) | **Yes** | Whenever you build or update RP2040 firmware or the TX bitstream |
| **2. Temporary FPGA CRAM DFU** *(Volatile)* | `tools/dfu_fpga.py` (`dfu-util`) | iCE40UP5K FPGA SRAM only (`*.bin`) | **No** (reverts on reboot or `FPGA,LOAD,...`) | Quick testing of `ddc_sdr_tx_61m.bin` / `ddc_sdr_tx_122m.bin` without reflashing the RP2040 |

---

## Directory & File Inventory

| File | Purpose |
| --- | --- |
| `main.c` | Core firmware loop: 16-bit USB UAC1 capture/playback + async feedback, ping-pong RX/TX DMA (`dma_stop_pair`), PIO control, `OPMODE` state machine, PTT sequencer, TX watchdog, RX AGC, and CDC CLI |
| `usb_descriptors.c` | Composite USB device configuration descriptor (`CDC` + `UAC1 Capture` + `UAC1 Async Playback + FB` + `DFU`) |
| `tusb_config.h` | TinyUSB endpoint/FIFO sizing (`CONFIG_TOTAL_LEN = 396`, `3104`-byte SW audio FIFOs, `1024`-byte CDC TX FIFO) |
| `ddc_protocol.h` | Shared RP2040 $\leftrightarrow$ FPGA 8-byte SPI framing (`0xD5` sync, opcodes `0x01..0x07`), 32-bit FCW math, TX mode & PGA step helpers |
| `agc_control.h` | RX ADC overload (`OTR`) stepped PGA attenuator (`0x0 -> 0x1 -> 0x3 -> 0xF`) and `2000 ms` quiet recovery timer |
| `i2s_rx.pio` | RP2040 PIO0 SM0 program receiving 32-bit I2S slots (`WS=0` I, `WS=1` Q; 16-bit I/Q in `[31:16]`) from FPGA (`GPIO 14/15/16`) |
| `i2s_tx.pio` | RP2040 PIO0 SM1 program transmitting 32-bit I2S slots (`WS=0` I, `WS=1` Q; 16-bit I/Q in `[31:16]`) to FPGA (`GPIO 13/15/16`) |
| `CMakeLists.txt` / `build.sh` | CMake + `pico-sdk` + `pico-ice-sdk` + TinyUSB build scripts producing `build/ddc_sdr_61m.uf2` (default) or `build/ddc_sdr_122m.uf2` (`DAC_DDR_122M=1`) |
| `bitstreams/ddc_sdr_rx.bin` | Fallback prebuilt RX FPGA bitstream (`boot default` when `FPGA_BOOT_MODE=STORED` if `../gateware/build/ddc_sdr_rx.bin` is absent) |
| `bitstreams/ddc_sdr_tx_61m.bin` / `ddc_sdr_tx_122m.bin` | Synced copy of `gateware/build/ddc_sdr_tx_{61m,122m}.bin` (swapped into CRAM on `TX,1`) |
| `tools/bin2header.py` | Converts `.bin` FPGA bitstreams into C `uint8_t[]` headers during build |
| `tools/dfu_fpga.py` | Sends `DFU,PREPARE` over CDC and loads a temporary bitstream into iCE40 CRAM via `dfu-util` |
| `tools/flash_rp2040.py` | Automated `.uf2` flasher (works locally and over SSH via CDC `BOOTSEL` / `1200` baud $\rightarrow$ `picotool` or `RPI-RP2`) |
| `tools/99-ddc-sdr.rules` | Linux `udev` permissions for `1209:b1c0` (CDC/DFU), `2e8a:0003` (RP2040 BOOTSEL), and `ModemManager` ignore |

---

## Building `firmware/build/ddc_sdr_<rate>.uf2`

### 1. Required Tools & SDKs
`build.sh` automatically searches `/tmp/toolchains/`, user home, sibling checkouts, and `/opt/devtools/` for:
- `PICO_ICE_SDK_PATH` (including `tinyuf2` submodule)
- `PICO_SDK_PATH`
- `PICO_TINYUSB_PATH` (TinyUSB `>= 0.21.0` with `AUDIO_FEEDBACK_METHOD_FIFO_COUNT`)
- `arm-none-eabi-gcc` / `newlib` and `cmake`
- `../gateware/build/ddc_sdr_rx.bin` (or fallback `firmware/bitstreams/ddc_sdr_rx.bin`)
- `../gateware/build/ddc_sdr_tx_61m.bin` (default) or `ddc_sdr_tx_122m.bin` (`DAC_DDR_122M=1`), automatically running `../gateware/build_gateware.sh synth` if missing or older than `gateware/` sources when `yosys`/`nextpnr-ice40`/`icepack` are available

If your SDKs live in custom folders, export `PICO_SDK_PATH`, `PICO_ICE_SDK_PATH`, and `PICO_TINYUSB_PATH` before running `./build.sh`.

### 2. Compile `firmware/build/ddc_sdr_61m.uf2` (or `ddc_sdr_122m.uf2`)
```bash
# Default verified 61.44 MSPS SDR TX:
(cd firmware && ./build.sh)

# Experimental 122.88 MSPS DDR TX:
(cd firmware && DAC_DDR_122M=1 ./build.sh)
```
`build.sh` embeds `firmware/bitstreams/ddc_sdr_rx.bin` and the matching TX bitstream directly into `firmware/build/ddc_sdr_61m.uf2` or `firmware/build/ddc_sdr_122m.uf2`.

Optional environment / CMake overrides:
- `DAC_DDR_122M=0|1` (`0` = `ddc_sdr_61m.uf2` / `61.44 MSPS` SDR w/ `P=10` NCO, `1` = `ddc_sdr_122m.uf2` / `122.88 MSPS` DDR w/ `P=8` NCO)
- `TX_NCO=auto|p8|p10|/path/to/nco.sv` (override TX NCO variant; `build.sh` tracks changes automatically)
- `RX_NCO_SV=/path/to/nco.sv` (override RX NCO `.sv` source when synthesizing `ddc_sdr_rx.bin`)
- `FPGA_BOOT_MODE=STORED|DFU` (defaults to `STORED`)
- `FPGA_DEFAULT_IMAGE=RX|TX` (defaults to `RX`)
- `FPGA_RX_BITSTREAM_BIN=/path/to/rx.bin`
- `FPGA_TX_BITSTREAM_BIN=/path/to/tx.bin`

---

## Flashing the `.uf2` Firmware (Local & Remote SSH)

### 1. One-Time Linux Permissions (`udev` + User Groups)
Run this once on whichever Linux machine has the Pico Dev-iCE plugged into its USB port:

```bash
sudo cp firmware/tools/99-ddc-sdr.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout,plugdev,audio "$USER"
```
Log out and log back in once if you were newly added to `dialout`, `plugdev`, or `audio`.

### 2. Local Flashing

#### Option A: Scripted One-Step Flash (Recommended)
If working SDR firmware (`0.2` or `0.3`) is already running on the board:
```bash
python3 firmware/tools/flash_rp2040.py firmware/build/ddc_sdr_61m.uf2
```

#### Option B: Physical `BOOTSEL` Button (First-Time Flash or Unbricking)
1. Unplug USB, hold **`BOOTSEL`**, plug USB back in, then release `BOOTSEL`.
2. Verify `lsusb | grep 2e8a:0003`.
3. Run `python3 firmware/tools/flash_rp2040.py firmware/build/ddc_sdr_61m.uf2` (or copy `ddc_sdr_61m.uf2` / `ddc_sdr_122m.uf2` onto `RPI-RP2`, or run `picotool load -v -x ...`).

### 3. Remote Flashing Over SSH
```bash
scp firmware/build/ddc_sdr_61m.uf2 user@remote-host:~/transceiver/firmware/build/ddc_sdr_61m.uf2
ssh -t user@remote-host 'cd ~/transceiver && python3 firmware/tools/flash_rp2040.py --sudo firmware/build/ddc_sdr_61m.uf2'
```
- `--sudo`: Uses `sudo` for `picotool` or `mount`/`umount` when `RPI-RP2` is flashed (recommended over SSH).
- `--port /dev/ttyACM0`: Pin a specific serial device if needed.

### 4. Temporary FPGA CRAM Updates (`tools/dfu_fpga.py`)
To temporarily test a TX bitstream in FPGA CRAM without reflashing `.uf2`:
```bash
python3 firmware/tools/dfu_fpga.py gateware/build/ddc_sdr_tx_61m.bin
# or 122.88 MSPS DDR:
python3 firmware/tools/dfu_fpga.py gateware/build/ddc_sdr_tx_122m.bin
```
On power cycle (or `FPGA,LOAD,RX`), the FPGA reverts to the bitstream stored inside RP2040 flash.

---

## Architecture Deep Dive

For the full end-to-end hardware, gateware DSP (CIC/FIR/NCO), full-scale `0x01..0xFF` DAC gain chain, SFDR analysis, and system pros/cons tutorial, see [`../ARCHITECTURE.ipynb`](../ARCHITECTURE.ipynb).

### 1. USB Composite Device & UAC1 Descriptors (`usb_descriptors.c`, `tusb_config.h`)

The firmware enumerates as VID:PID **`1209:b1c0`** (`Manufacturer: "WWU CPTR 480"`, `Product: "DDC SDR 2026"`) with 6 USB interfaces (`CONFIG_TOTAL_LEN = 396`, `_Static_assert`-checked at compile time):

| Interface | Function | Endpoints | Notes |
| --- | --- | --- | --- |
| `0`, `1` | USB CDC-ACM (`"SDR Control"`) | `0x83` (notif, 8 B), `0x04` (OUT, 64 B), `0x84` (IN, 64 B) | `115200` baud CLI; `1200` baud line-coding triggers `reset_usb_boot(0, 0)` |
| `2` | Audio Control (`UAC 1.0`) | — | Dual topology: Capture (`Mic 0x01 -> FU 0x02 -> USB 0x03`) & Playback (`USB 0x11 -> FU 0x12 -> Spk 0x13`) |
| `3` | AudioStreaming Capture | `0x81` (Isochronous Async IN) | Alt 0 idle; Alt 1 `48 kHz` `S16_LE` stereo (`196 B`); Alt 2 `96 kHz` (`388 B`) |
| `4` | AudioStreaming Playback | `0x01` (Isochronous Async OUT), `0x82` (Feedback IN, `bInterval=4`) | Alt 0 idle; Alt 1 `48 kHz` (`196 B`); Alt 2 `96 kHz` (`388 B`) |
| `5` | DFU (`"iCE40 DFU (CRAM)"`) | Control EP0 | `DFU_ATTR_CAN_DOWNLOAD`, `256 B` transfer size |

**Asynchronous Clock Locking:** Playback uses `AUDIO_FEEDBACK_METHOD_FIFO_COUNT` via `tud_audio_feedback_params_cb()` so TinyUSB reports the exact FIFO-derived sample rate on `EP 0x82` (`10.14` UAC1 format).

---

### 2. PIO I2S Engine (`i2s_rx.pio`, `i2s_tx.pio`)

The iCE40UP5K is always the I2S clock master (`BCK` on `GPIO 15`, `WS` on `GPIO 16`). Framing is **Left-Justified bit timing with Philips channel order**:
- `WS = 0`: Left channel (**I**, 32 BCK cycles, 16-bit signed audio in MSB `[31:16]`)
- `WS = 1`: Right channel (**Q**, 32 BCK cycles, 16-bit signed audio in MSB `[31:16]`)
- Both PIO state machines run on `pio0` (`SM0` = RX, `SM1` = TX) at `clkdiv = 1.0` (`125 MHz` RP2040 system clock, `set_sys_clock_khz(125000, true)` at `1.10 V` VREG).

**Critical Startup Sync Anchor:** Both `.pio` programs execute `wait 1 pin 2` **before `.wrap_target`** (one-time startup sync) rather than inside the loop, because the FPGA transitions `WS` (`1 -> 0`) on the exact rising `BCK` edge of bit 63.

---

### 3. Ping-Pong DMA & Audio Packing (`main.c`)

- **Buffer sizing (`DDC_MAX_WORDS_PER_BUFFER = 192`):** `words_per_buffer = 96` (1 ms @ 48 kHz) or `192` (1 ms @ 96 kHz).
- **RX path (`dma_channel_a` $\leftrightarrow$ `dma_channel_b`):** `audio_task()` packs `[31:16]` into `S16_LE` bytes and pushes them into TinyUSB's IN FIFO (zeroing the RX packet when `ptt_active && op_mode == DDC_OP_MODE_SIMPLEX`).
- **TX path (`tx_dma_channel_a` $\leftrightarrow$ `tx_dma_channel_b`):** `tx_task()` reads `words_per_buffer * 2` bytes from TinyUSB's OUT FIFO and left-aligns `sample << 16` into `tx_audio_buffer_a/b` for `i2s_tx.pio`. If no buffer is ready on DMA swap, `dma_handler()` chains to `tx_silence_buffer` and increments `tx_underflows` while `ptt_active == true`.

---

### 4. FPGA CRAM Swapping, Runtime SPI & PTT Sequencer

#### Runtime SPI Protocol (`ddc_protocol.h`, `4 MHz` SPI0 Mode 0)
Shared pins with boot CRAM configuration (`runtime_spi_stop()` releases CS and de-inits SPI0 before any CRAM upload). Every command is 8 bytes:

| Byte | Field | Value |
| --- | --- | --- |
| `0` | Sync | `0xD5` (`DDC_FPGA_SYNC`) |
| `1` | Version | `0x01` (`DDC_FPGA_PROTOCOL_VERSION`) |
| `2` | Command | `0x01` RX/Shared Freq, `0x02` Sample Rate, `0x03` Status Readback (`fpga_stat`), `0x04` Clear OTR, `0x05` TX Ctrl, `0x06` TX Gain, `0x07` Split TX Freq (`0` = shared RX NCO) |
| `3` | Length | `0x04` |
| `4..7` | Payload | `uint32_t` little-endian |

Frequency Control Word calculation:
$$\text{FCW} = \left\lfloor \frac{f_{\text{Hz}} \cdot 2^{32} + f_{\text{clk}}/2}{30{,}720{,}000} \right\rfloor$$
`TX_CTRL` (`0x05`) bitfield: `bit 0 = tx_enable`, `bits [2:1] = tx_mode` (`0: IQ`, `1: CW`, `2: TONE`, `3: TEST`), `bit 3 = cw_key`.

#### Half-Duplex PTT Sequencer (`ptt_set`)
1. **Interlocks:** `TX,1` is rejected (`ERROR,TX rejected`) if `!fpga_ready`, `update_prepared`, `GPIO 26` (`DDC_REF_PIN`) is high, or `DDC_FPGA_IMAGE_RX` is active with no `DDC_HAS_STORED_TX`.
2. **Half-Duplex `RX`/`TX` Swap (~994 ms CRAM Swap):** In the default `RX` image, `TX,1` stops I2S/SPI $\rightarrow$ loads the stored TX bitstream (`ddc_sdr_tx_61m.bin` or `ddc_sdr_tx_122m.bin`) into CRAM $\rightarrow$ syncs `FREQ`/`TXGAIN`/`TX_CTRL` $\rightarrow$ restarts I2S $\rightarrow$ switches `GPIO 28 = 0` $\rightarrow$ enables DAC; `TX,0` reverses cleanly back to `ddc_sdr_rx.bin`.
3. **Watchdogs:** The TX timeout watchdog is disabled by default (`DDC_DEFAULT_TX_TIMEOUT_MS = 0`); the RP2040 hardware watchdog (`watchdog_enable(4000, true)`) resets the MCU within 4 s if the main loop stalls (`wdog=1` in `DEBUG`).

---

### 5. RX Overload AGC (`agc_control.h`)

Active during RX (`!ptt_active && fpga_ready && !update_prepared`):
- Rising edges on `GPIO 0` (`DDC_FPGA_INT_PIN`) trigger `fpga_interrupt_handler()`, stepping `pga_code` along `0x0 -> 0x1 -> 0x3 -> 0xF` on `GPIO 8..11` and issuing `DDC_FPGA_CMD_CLEAR_OTR`.
- `agc_task()` steps back down every `DDC_AGC_DECAY_MS` (`2000 ms`) of continuous quiet signal.

---

## CDC Command Reference

Commands are ASCII lines (`max 79 chars`, `DDC_LINE_BUFFER_SIZE = 80`), terminated with `\r` or `\n`. Ctrl-C (`0x03`) clears the line buffer; Ctrl-D (`0x04`) prints `SDR ready`.

- `VER` $\rightarrow$ `VER,DDC SDR 0.3`
- `MODE` $\rightarrow$ `MODE,DDC`
- `XTAL` $\rightarrow$ `XTAL,30720000`
- `FPGA,STATUS` $\rightarrow$ `FPGA,<RX|TX|FDX|DFU>`
- `FPGA,LOAD,<RX|TX>` $\rightarrow$ Switches stored FPGA bitstream cleanly (unkeying TX first)
- `FREQ,<hz>` / `FREQ` $\rightarrow$ Set/get RX frequency (`1..30000000`)
- `TXFREQ,<hz>` / `TXFREQ` $\rightarrow$ Set/get split TX frequency (`0` tracks RX `FREQ`)
- `TX,<0|1>` / `TX` $\rightarrow$ Key/unkey PTT
- `TXMODE,<IQ|CW|TONE|TEST>` / `TXMODE` $\rightarrow$ Select modulator mode (`TEST` = raw 7.68 MHz 0x00/0xFF DAC square wave)
- `CWKEY,<0|1>` $\rightarrow$ Key/unkey CW envelope (`TXMODE,CW`)
- `TXGAIN,<0..255>` / `TXGAIN` $\rightarrow$ Set/get TX scale (`255` = exact unity `256/256`; full `S16_LE` `-32768..+32767` maps to symmetric `0x01..0xFF` DAC swing around `0x80`)
- `TXTIMEOUT,<ms>` $\rightarrow$ Set optional TX watchdog timeout (`0` = disabled, default)
- `RATE,<48000|96000>` $\rightarrow$ Switch I2S/DMA/FPGA sample rate
- `REF,<0|1>` / `REF` $\rightarrow$ Set/get `GPIO 26` VNA mux
- `PGA,<0..15>` / `PGA` $\rightarrow$ Set/get 4-bit PGA attenuator
- `DFU,PREPARE` / `DFU,CANCEL` / `DFU,STATUS` $\rightarrow$ Prepare/abort/query DFU CRAM update state
- `DEBUG` $\rightarrow$ Returns `ready`, `img`, `rx_crc`, `tx_crc`, `opmode`, `cap_alt`, `play_alt`, `tx`, `tx_mode`, `tx_gain`, `tx_to`, `freq`, `txfreq`, `tx_cnt`, `tx_uf`, `g13`, `g14`, `g15`, `g16`, `g28`, `ref`, `wdog`, `fpga_stat`
- `RESET` $\rightarrow$ Unkey TX and soft-reset RP2040 into SDR firmware
- `BOOTSEL` / `RESET,BOOTSEL` $\rightarrow$ Unkey TX and enter ROM BOOTSEL

---

## Firmware Limitations & Notes

1. **Line Buffer & Reply Limits:** Input commands are limited to `79` characters (`DDC_LINE_BUFFER_SIZE = 80`); `handle_line()` uses a `320`-byte reply buffer and TinyUSB uses a `1024`-byte CDC TX FIFO (`CFG_TUD_CDC_TX_BUFSIZE`).
2. **Simultaneous Capture & Playback Rate Lock:** `tud_audio_set_itf_cb()` enforces that if Capture and Playback are both open (`alt != 0`), they must share the same sample rate (`48000` or `96000`).
3. **CRAM Swap Latency:** `configure_stored_fpga()` writes ~104 KB to the iCE40 over SPI (`~994 ms` round-trip). `i2s_running` and `tx_running` are stopped cleanly during the swap and restarted once configuration finishes.
4. **Silent Frame Counter (`tx_uf`):** `tx_underflows` counts 1 ms DMA frames transferred from `tx_silence_buffer` whenever `ptt_active` is `1` and no host audio buffer is queued.
