# Getting Started: Half-Duplex HF Transceiver (Pico-Dev-iCE + SDRoxide)

This guide walks you through building and flashing the **Half-Duplex HF DDC/DUC Transceiver (`hdx-transceiver`)** onto your **Pico-Dev-iCE** board (with a **YD-RP2040** or **Raspberry Pi Pico W**), installing the **SoapySDR driver (`soapy-dev-ice`)**, and running **SDRoxide** on **Linux**, **macOS**, or **Windows**.

---

## 1. Hardware Setup (Pico-Dev-iCE + Antenna)

Before powering up or transmitting:

1. **Install filter slot wire jumpers:**
   - Your Pico-Dev-iCE board has two `IN-GND-GND-OUT` 0.1" filter sandbox sockets:
     - **Band Sandbox** (shared by RX and TX)
     - **TX Pre-Sandbox** (before the TX amplifier)
   - Unless you are inserting physical filter modules, place wire jumpers across **`IN` to `OUT`** on the filter slots (do **not** short to the two middle `GND` pins).
2. **Connect an antenna (or dummy load):**
   - Connect your HF antenna to the **`SDR_ANT` (BNC)** connector on the Pico-Dev-iCE board.
   - **Important:** Always connect a 50 Ω dummy load (or a resonant antenna you are licensed to transmit on) before using TX!
3. **YD-RP2040 note:**
   - The YD-RP2040 (16 MB flash) uses the exact same `pico_dev_ice` firmware build as the Pico W.
   - As noted in the `pico-dev-ice` README (`https://github.com/frohro/pico-dev-ice`), if you have not already done the YD-RP2040 USB layout modification and encounter occasional USB `-71` errors, refer to `pico-dev-ice` for details.

---

## 2. Check Prerequisites & SDKs

You should already have the **OSS CAD Suite** (`yosys`, `nextpnr-ice40`, `icepack`, `iverilog`, `vvp`) and the **`pico-dev-ice`** repository (`https://github.com/frohro/pico-dev-ice`) on your computer.

To build the RP2040 firmware for `hdx-transceiver`, you also need:
- `cmake` and `arm-none-eabi-gcc`
- `frohro/pico-ice-sdk` (with submodules)
- **TinyUSB `0.21.0`** (`PICO_TINYUSB_PATH` — note that `hdx-transceiver` uses TinyUSB `0.21.0`, whereas `pico-ice-sdk` bundles `0.18.0`)
- `picotool`
- Python 3.10+ with `pyserial` (for Linux `flash_rp2040.py`)

### Linux (automated setup for any missing tools)
After cloning `hdx-transceiver` in Step 3, `tools/setup_toolchains.sh` can install any missing Linux `x86_64` tools cleanly into `/tmp/toolchains`:

```bash
# Run only the ones you are missing (from inside hdx-transceiver/):
bash tools/setup_toolchains.sh pico_sdk   # installs frohro/pico-ice-sdk + pico-sdk symlink
bash tools/setup_toolchains.sh tinyusb    # installs TinyUSB 0.21.0
bash tools/setup_toolchains.sh arm_gcc    # if arm-none-eabi-gcc is not installed
bash tools/setup_toolchains.sh cmake      # if cmake is missing/too old
bash tools/setup_toolchains.sh picotool   # installs picotool
```

### Manual `pico-ice-sdk` install (Linux / macOS / WSL2)
If you prefer installing `pico-ice-sdk` in your own folder instead of `/tmp/toolchains`:

```bash
git clone https://github.com/frohro/pico-ice-sdk.git
cd pico-ice-sdk
git submodule update --init --recursive
cd ..
```

> **Path note:** `firmware/build.sh` automatically checks `../pico-ice-sdk`, `../../pico-ice-sdk`, `/tmp/toolchains/pico-ice-sdk`, and `/opt/devtools/pico-ice-sdk`. If you put `pico-ice-sdk` or TinyUSB `0.21.0` somewhere else, export `PICO_ICE_SDK_PATH=/path/to/pico-ice-sdk` and `PICO_TINYUSB_PATH=/path/to/tinyusb` before building.

### Windows & macOS build notes
- **Windows:** `firmware/build.sh` and `tools/setup_toolchains.sh` are Linux `bash` scripts, so run Step 3 inside **WSL2 (Ubuntu)** (or use a prebuilt `ddc_sdr_122m.uf2` if your instructor provides one). You will flash the resulting `.uf2` directly from Windows File Explorer in Step 3.
- **macOS:** `tools/setup_toolchains.sh` installs Linux binaries, so install native macOS versions of `cmake`, `coreutils` (for `nproc` used by `firmware/build.sh`: `brew install cmake coreutils`), `arm-none-eabi-gcc`, OSS CAD Suite, `pico-ice-sdk`, and TinyUSB `0.21.0`, and set `PICO_ICE_SDK_PATH`, `PICO_SDK_PATH`, and `PICO_TINYUSB_PATH` as needed.

---

## 3. Download, Build, and Flash `hdx-transceiver`

1. **Download the repository** (`git clone`, or download and extract the ZIP from `https://github.com/frohro/hdx-transceiver`):
   ```bash
   git clone https://github.com/frohro/hdx-transceiver.git
   cd hdx-transceiver
   ```

2. **Build the firmware (and FPGA bitstreams):**
   Make sure your OSS CAD Suite environment is active (or installed in `/tmp/toolchains/oss-cad-suite`, `~/opt/oss-cad-suite`, or `~/oss-cad-suite`), then run from inside `hdx-transceiver/`:
   ```bash
   ./firmware/build.sh
   ```
   This automatically synthesizes any missing/stale RX and 122.88 MSPS DDR TX FPGA bitstreams, embeds them, and builds `firmware/build/ddc_sdr_122m.uf2` (configured for `PICO_BOARD=pico_dev_ice`, which works on both YD-RP2040 and Pico W).

   *(Optional fallback: `DAC_DDR_122M=0 ./firmware/build.sh` builds the 61.44 MSPS SDR version `firmware/build/ddc_sdr_61m.uf2`.)*

3. **Flash the YD-RP2040 / Pico W:**

   #### On macOS and Windows (or first-time flash on Linux):
   *(Note: `firmware/tools/flash_rp2040.py` uses Linux-only `/sys` and `/dev` paths, so macOS and Windows users should flash via `RPI-RP2` drag-and-drop.)*
   1. Unplug the board's USB cable.
   2. **Hold down the `BOOTSEL` button** on the YD-RP2040 (or Pico W) while plugging it into your computer (or hold `BOOTSEL` and tap `RST` on the YD-RP2040), then release `BOOTSEL`.
   3. A USB drive named **`RPI-RP2`** will appear in Finder (macOS), File Explorer (Windows), or your Linux file manager.
   4. Drag and drop (or copy) **`firmware/build/ddc_sdr_122m.uf2`** onto the **`RPI-RP2`** drive. The board will reboot automatically. *(On WSL2, copy the `.uf2` from `\\wsl$\...` onto the Windows `RPI-RP2` drive.)*

   #### On Linux (automated script):
   - **First-time flash** (when not yet running DDC SDR firmware): put the board into `BOOTSEL` mode as above, then run:
     ```bash
     python3 firmware/tools/flash_rp2040.py firmware/build/ddc_sdr_122m.uf2
     ```
   - **Subsequent flashes** (once the transceiver firmware is already on the board): no `BOOTSEL` button needed—just run:
     ```bash
     python3 firmware/tools/flash_rp2040.py firmware/build/ddc_sdr_122m.uf2
     ```
     *(Tip: Pass `firmware/build/ddc_sdr_122m.uf2` explicitly, because running `flash_rp2040.py` with no argument prefers `ddc_sdr_61m.uf2` if one exists in `firmware/build/`.)*

---

## 4. Build and Install `soapy-dev-ice`

Clone (or download and extract the ZIP) from `https://github.com/frohro/soapy-dev-ice`, then follow the steps for your OS.

### Linux (Ubuntu / Debian)

1. Install build tools and SoapySDR:
   ```bash
   sudo apt update
   sudo apt install git build-essential cmake libsoapysdr-dev soapysdr-tools
   ```
2. Build and install from the `Soapy-Dev-iCE` subdirectory:
   ```bash
   git clone https://github.com/frohro/soapy-dev-ice.git
   cd soapy-dev-ice
   cmake -S Soapy-Dev-iCE -B build -DCMAKE_BUILD_TYPE=Release
   cmake --build build -j$(nproc)
   sudo cmake --install build
   ```
   *(Installs `lib2026sdrSupport.so` into `/usr/local/lib/SoapySDR/modules0.8/`.)*
3. Grant serial port permissions, then **log out and log back in**:
   ```bash
   sudo usermod -aG dialout $USER
   ```
   *(If using SSH/headless, add yourself to `audio` as well.)*

### macOS *(not yet tested per `soapy-dev-ice` README)*

1. Install the Xcode Command Line Tools (`xcode-select --install`) and [Homebrew](https://brew.sh).
2. Install dependencies, build, and install:
   ```bash
   brew install cmake soapysdr
   git clone https://github.com/frohro/soapy-dev-ice.git
   cd soapy-dev-ice
   cmake -S Soapy-Dev-iCE -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$(brew --prefix)"
   cmake --build build
   cmake --install build
   ```
3. **Important:** When macOS prompts for **Microphone access**, click **Allow**—the radio's I/Q stream arrives as a USB audio input.

### Windows *(not yet tested per `soapy-dev-ice` README)*

1. Install **Visual Studio Build Tools** (C++ desktop workload) and a conda environment such as [radioconda](https://github.com/ryanvolz/radioconda).
2. Open a **Developer PowerShell** with your conda/radioconda environment activated, then run:
   ```powershell
   conda install -c conda-forge soapysdr cmake
   git clone https://github.com/frohro/soapy-dev-ice.git
   cd soapy-dev-ice
   cmake -S Soapy-Dev-iCE -B build -DCMAKE_PREFIX_PATH="$env:CONDA_PREFIX\Library" -DCMAKE_INSTALL_PREFIX="$env:CONDA_PREFIX\Library" -DCMAKE_CXX_FLAGS="/EHsc /DNOMINMAX"
   cmake --build build --config Release
   cmake --install build --config Release
   ```

### Verify the SoapySDR driver detects your board (all OSes)

Plug in your flashed Pico-Dev-iCE and run (on Windows, run from your activated `radioconda` shell):

```bash
SoapySDRUtil --check=2026sdr
SoapySDRUtil --find="driver=2026sdr"
SoapySDRUtil --probe="driver=2026sdr"
```

*(Note: The driver registers under both `2026sdr` and `devicesdr`, so an unfiltered `SoapySDRUtil --find` shows each board twice. Either entry works.)*

Optional receive-only test (needs Python SoapySDR bindings and NumPy — on Ubuntu/Debian: `sudo apt install python3-soapysdr python3-numpy`; on Windows use `python` in `radioconda`):
```bash
python3 Soapy-Dev-iCE/test_driver.py --mode rx --freq 7100000
```
> **Warning:** Always include `--mode rx` when running `test_driver.py` unless you have a dummy load connected or are licensed to transmit—`duplex` is the default mode!

---

## 5. Download and Run SDRoxide (SoapySDR Version)

1. Go to the SDRoxide Releases page:
   - **https://github.com/dividebysandwich/sdroxide/releases**
2. Download the **`-soapysdr`** build matching your OS and CPU architecture (look for **`soapysdr`** in the release asset filename—do **not** download the default non-SoapySDR `.dmg`/`.msi`/`.deb`).
3. Install SDRoxide:
   - **Linux:** e.g., `sudo apt install ./sdroxide-*-soapysdr.deb` (or extract the `-soapysdr.tar.gz`).
   - **macOS / Windows:** Install/extract the `-soapysdr` release package. Make sure SoapySDR is on your system/environment library path (Homebrew `$(brew --prefix)/lib` on macOS, or launch SDRoxide from your activated `radioconda` prompt / add `$env:CONDA_PREFIX\Library\bin` to `PATH` on Windows so it finds `SoapySDR.dll` and `lib2026sdrSupport.dll`).
4. **Audio setup before launching SDRoxide:**
   - **Linux only:** Because `soapy-dev-ice` opens the board's ALSA hardware device directly, PipeWire/PulseAudio can block it. Open **`pavucontrol`**, go to **Configuration**, and set the Pico-Dev-iCE / DDC SDR audio device profile to **Off**.
   - **macOS:** Make sure Microphone access is allowed in *System Settings -> Privacy & Security -> Microphone*.
   - **All OSes:** Close any other SDR or serial terminal apps using the board.
5. Verify SDRoxide sees the radio and launch it:
   ```bash
   sdroxide --probe
   sdroxide --device driver=2026sdr
   ```
   *(Or launch `sdroxide` normally and choose **WWU Dev-iCE DDC/DUC SDR** under **Settings -> Radio**.)*

---

## Troubleshooting Quick Checks

- **Linux `flash_rp2040.py` says `Neither BOOTSEL (2e8a:0003) nor DDC SDR CDC port found`:** Hold `BOOTSEL` while plugging in USB to mount `RPI-RP2`, then re-run `python3 firmware/tools/flash_rp2040.py firmware/build/ddc_sdr_122m.uf2`.
- **`SoapySDRUtil --find="driver=2026sdr"` finds nothing:**
  - Close any serial monitor or other SDR program holding the COM/`ttyACM` port.
  - On Linux, verify `ls /dev/ttyACM*` and that you logged out/in after `usermod -aG dialout $USER`.
  - On Windows, check Device Manager for the USB serial (`COM`) port and run `SoapySDRUtil` from the same `radioconda` environment where you installed `soapy-dev-ice`.
- **Audio device fails to open / no TX channel:**
  - On Linux, set the radio's profile to **Off** in `pavucontrol` and verify `arecord -l` and `aplay -l` both list the board.
  - On macOS, verify Microphone permission is granted.
- **Module not found by SoapySDR:** Run `SoapySDRUtil --info` to see where SoapySDR searches for plugins and verify `lib2026sdrSupport` was installed into one of those paths (or set `SOAPY_SDR_PLUGIN_PATH`).