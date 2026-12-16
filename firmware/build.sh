#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${SCRIPT_DIR}/build"

# Resolve SDK & TinyUSB paths across /tmp/toolchains, user home, sibling checkout, or /opt/devtools
if [ -z "${PICO_ICE_SDK_PATH:-}" ]; then
    if [ -f "${SCRIPT_DIR}/../pico-ice-sdk/cmake/preinit_pico_ice_sdk.cmake" ]; then
        export PICO_ICE_SDK_PATH="${SCRIPT_DIR}/../pico-ice-sdk"
    elif [ -f "${SCRIPT_DIR}/../../pico-ice-sdk/cmake/preinit_pico_ice_sdk.cmake" ]; then
        export PICO_ICE_SDK_PATH="${SCRIPT_DIR}/../../pico-ice-sdk"
    elif [ -f "/tmp/toolchains/pico-ice-sdk/cmake/preinit_pico_ice_sdk.cmake" ]; then
        export PICO_ICE_SDK_PATH="/tmp/toolchains/pico-ice-sdk"
    elif [ -f "/opt/devtools/pico-ice-sdk/cmake/preinit_pico_ice_sdk.cmake" ]; then
        export PICO_ICE_SDK_PATH="/opt/devtools/pico-ice-sdk"
    else
        export PICO_ICE_SDK_PATH="${SCRIPT_DIR}/../pico-ice-sdk"
    fi
fi

if [ -z "${PICO_SDK_PATH:-}" ]; then
    if [ -d "${HOME}/Projects/pico-sdk" ]; then
        export PICO_SDK_PATH="${HOME}/Projects/pico-sdk"
    elif [ -d "${HOME}/.pico-sdk/sdk/2.1.1" ]; then
        export PICO_SDK_PATH="${HOME}/.pico-sdk/sdk/2.1.1"
    elif [ -d "/tmp/toolchains/pico-sdk" ]; then
        export PICO_SDK_PATH="/tmp/toolchains/pico-sdk"
    elif [ -d "/opt/devtools/pico-sdk" ]; then
        export PICO_SDK_PATH="/opt/devtools/pico-sdk"
    fi
fi

# Ensure CMake is in PATH (auto-detect /tmp/toolchains/cmake/bin)
if ! command -v cmake >/dev/null 2>&1; then
    if [ -d "/tmp/toolchains/cmake/bin" ]; then
        export PATH="/tmp/toolchains/cmake/bin:${PATH}"
    fi
fi

# If arm-none-eabi-gcc is not in PATH, check common local and /tmp toolchain locations
if ! command -v arm-none-eabi-gcc >/dev/null 2>&1; then
    if [ -d "${HOME}/.bin/arm-gnu-toolchain/bin" ]; then
        export PICO_TOOLCHAIN_PATH="${PICO_TOOLCHAIN_PATH:-${HOME}/.bin/arm-gnu-toolchain/bin}"
        export PATH="${HOME}/.bin/arm-gnu-toolchain/bin:${HOME}/.bin:${PATH}"
    elif [ -d "/tmp/toolchains/arm-gnu-toolchain/bin" ]; then
        export PICO_TOOLCHAIN_PATH="${PICO_TOOLCHAIN_PATH:-/tmp/toolchains/arm-gnu-toolchain/bin}"
        export PATH="/tmp/toolchains/arm-gnu-toolchain/bin:${PATH}"
    elif [ -x "${HOME}/.bin/arm-none-eabi-gcc" ]; then
        export PATH="${HOME}/.bin:${PATH}"
    fi
fi

# Ensure pico-ice-sdk submodules (like tinyuf2) are initialized
if [ -d "${PICO_ICE_SDK_PATH}/.git" ] || [ -f "${PICO_ICE_SDK_PATH}/.git" ]; then
    if [ ! -f "${PICO_ICE_SDK_PATH}/lib/tinyuf2/src/uf2.h" ]; then
        echo "Initializing pico-ice-sdk tinyuf2 submodule..."
        git -C "${PICO_ICE_SDK_PATH}" submodule update --init --recursive lib/tinyuf2 || true
    fi
fi

# If the folder was moved or renamed, clear stale CMake cache
if [ -f "${BUILD_DIR}/CMakeCache.txt" ]; then
    cached_source_dir=$(grep "^CMAKE_HOME_DIRECTORY:INTERNAL=" "${BUILD_DIR}/CMakeCache.txt" 2>/dev/null | cut -d= -f2 || true)
    if [ -n "${cached_source_dir}" ] && [ "${cached_source_dir}" != "${SCRIPT_DIR}" ]; then
        echo "Detected moved/renamed directory. Clearing stale CMake cache..."
        rm -rf "${BUILD_DIR}/CMakeCache.txt" "${BUILD_DIR}/CMakeFiles"
    fi
fi

mkdir -p "${BUILD_DIR}"
cd "${BUILD_DIR}"

GATEWARE_DIR="${SCRIPT_DIR}/../gateware"
GATEWARE_BUILD_DIR="${GATEWARE_DIR}/build"

# Ensure FPGA synthesis tools are discoverable when rebuilding gateware automatically
if ! command -v yosys >/dev/null 2>&1; then
    for suite_dir in \
        "/tmp/toolchains/oss-cad-suite/bin" \
        "${HOME}/opt/oss-cad-suite/bin" \
        "/opt/oss-cad-suite/bin" \
        "${HOME}/oss-cad-suite/bin"; do
        if [ -d "${suite_dir}" ]; then
            export PATH="${suite_dir}:${PATH}"
            break
        fi
    done
fi

DAC_DDR_122M="${DAC_DDR_122M:-1}"
if [ "${DAC_DDR_122M}" = "1" ]; then
    TX_TARGET_BIN="ddc_sdr_tx_122m.bin"
    FW_BASE_NAME="ddc_sdr_122m"
else
    TX_TARGET_BIN="ddc_sdr_tx_61m.bin"
    FW_BASE_NAME="ddc_sdr_61m"
fi

# Rebuild ddc_sdr_rx.bin and/or the selected TX bitstream from gateware/ sources if missing, stale, or NCO selection changed.
if [ "${FPGA_BOOT_MODE:-STORED}" != "DFU" ] && [ -f "${GATEWARE_DIR}/build_gateware.sh" ]; then
    need_tx_synth=0
    need_rx_synth=0
    rx_bin_path="${GATEWARE_BUILD_DIR}/ddc_sdr_rx.bin"
    tx_bin_path="${GATEWARE_BUILD_DIR}/${TX_TARGET_BIN}"
    tx_nco_stamp="${GATEWARE_BUILD_DIR}/.${TX_TARGET_BIN%.bin}.nco"
    tx_nco_req="${TX_NCO:-${TX_NCO_SV:-${TX_NCO_P:-auto}}}"
    case "${tx_nco_req}" in
        auto|"")
            if [ "${DAC_DDR_122M}" = "1" ]; then
                expected_tx_nco="nco_122m_p8.sv"
            else
                expected_tx_nco="nco_122m.sv"
            fi
            ;;
        p8|P8|8|nco_122m_p8.sv) expected_tx_nco="nco_122m_p8.sv" ;;
        p10|P10|10|nco_122m.sv|nco_122m_p10.sv) expected_tx_nco="nco_122m.sv" ;;
        *) expected_tx_nco="$(basename "${tx_nco_req}")" ;;
    esac
    if [ ! -f "${tx_bin_path}" ]; then
        need_tx_synth=1
    elif [ ! -f "${tx_nco_stamp}" ] || [ "$(cat "${tx_nco_stamp}" 2>/dev/null || true)" != "${expected_tx_nco}" ]; then
        need_tx_synth=1
    elif [ -n "$(find "${GATEWARE_DIR}" -maxdepth 3 -path "${GATEWARE_BUILD_DIR}" -prune -o -type f \( -name '*.sv' -o -name '*.pcf' -o -name '*.mem' -o -name '*.py' -o -name 'build_gateware.sh' \) -newer "${tx_bin_path}" -print 2>/dev/null | head -n 1)" ]; then
        need_tx_synth=1
    fi
    if [ -d "${GATEWARE_DIR}/half_duplex_rx" ]; then
        if [ ! -f "${rx_bin_path}" ]; then
            need_rx_synth=1
        elif [ -n "$(find "${GATEWARE_DIR}/half_duplex_rx" "${GATEWARE_DIR}/common" "${GATEWARE_DIR}/build_gateware.sh" -maxdepth 2 -type f \( -name '*.sv' -o -name '*.pcf' -o -name '*.mem' -o -name '*.py' -o -name 'build_gateware.sh' \) -newer "${rx_bin_path}" -print 2>/dev/null | head -n 1)" ]; then
            need_rx_synth=1
        fi
    fi
    if [ "${need_tx_synth}" -eq 1 ] || [ "${need_rx_synth}" -eq 1 ]; then
        if command -v yosys >/dev/null 2>&1 && command -v nextpnr-ice40 >/dev/null 2>&1 && command -v icepack >/dev/null 2>&1; then
            if [ "${need_tx_synth}" -eq 1 ]; then
                echo "Synthesizing ddc_sdr_rx.bin + ${TX_TARGET_BIN} in ${GATEWARE_BUILD_DIR} (DAC_DDR_122M=${DAC_DDR_122M}, TX_NCO=${expected_tx_nco})..."
                DAC_DDR_122M="${DAC_DDR_122M}" bash "${GATEWARE_DIR}/build_gateware.sh" synth
            else
                echo "Synthesizing ddc_sdr_rx.bin in ${GATEWARE_BUILD_DIR}..."
                DAC_DDR_122M="${DAC_DDR_122M}" bash "${GATEWARE_DIR}/build_gateware.sh" synth_rx
            fi
        else
            echo "WARNING: Gateware bitstream(s) missing or older than sources, and yosys/nextpnr-ice40/icepack were not found in PATH." >&2
        fi
    fi
fi

# RX bitstream (prefer override -> gateware/build -> firmware/bitstreams)
RX_BITSTREAM="${FPGA_RX_BITSTREAM_BIN:-}"
if [ -z "${RX_BITSTREAM}" ]; then
    if [ -f "${GATEWARE_BUILD_DIR}/ddc_sdr_rx.bin" ]; then
        RX_BITSTREAM="${GATEWARE_BUILD_DIR}/ddc_sdr_rx.bin"
    elif [ -f "${SCRIPT_DIR}/bitstreams/ddc_sdr_rx.bin" ]; then
        RX_BITSTREAM="${SCRIPT_DIR}/bitstreams/ddc_sdr_rx.bin"
    fi
fi

# TX bitstream (prefer override -> gateware/build -> firmware/bitstreams)
TX_BITSTREAM="${FPGA_TX_BITSTREAM_BIN:-}"
if [ -z "${TX_BITSTREAM}" ]; then
    if [ -f "${GATEWARE_BUILD_DIR}/${TX_TARGET_BIN}" ]; then
        TX_BITSTREAM="${GATEWARE_BUILD_DIR}/${TX_TARGET_BIN}"
    elif [ -f "${SCRIPT_DIR}/bitstreams/${TX_TARGET_BIN}" ]; then
        TX_BITSTREAM="${SCRIPT_DIR}/bitstreams/${TX_TARGET_BIN}"
    fi
fi

# Optional prebuilt FDX bitstream if explicitly provided
FDX_BITSTREAM="${FPGA_FDX_BITSTREAM_BIN:-}"

# Keep firmware/bitstreams/ synchronized when gateware/build/ outputs are used
mkdir -p "${SCRIPT_DIR}/bitstreams"
if [ -n "${RX_BITSTREAM}" ] && [ -f "${RX_BITSTREAM}" ] && [ "$(dirname "${RX_BITSTREAM}")" = "${GATEWARE_BUILD_DIR}" ]; then
    cp -f "${RX_BITSTREAM}" "${SCRIPT_DIR}/bitstreams/$(basename "${RX_BITSTREAM}")"
fi
if [ -n "${TX_BITSTREAM}" ] && [ -f "${TX_BITSTREAM}" ] && [ "$(dirname "${TX_BITSTREAM}")" = "${GATEWARE_BUILD_DIR}" ]; then
    cp -f "${TX_BITSTREAM}" "${SCRIPT_DIR}/bitstreams/$(basename "${TX_BITSTREAM}")"
fi

DEFAULT_IMAGE="${FPGA_DEFAULT_IMAGE:-RX}"
BOOT_MODE="${FPGA_BOOT_MODE:-STORED}"
if [ "${BOOT_MODE}" = "DFU" ]; then
    echo "Notice: FPGA_BOOT_MODE=DFU requested; building DFU-only firmware."
fi

describe_bitstream() {
    local label="$1"
    local path="$2"
    if [ -n "${path}" ] && [ -f "${path}" ]; then
        local info
        info=$(python3 -c 'import pathlib, sys, zlib; d=pathlib.Path(sys.argv[1]).read_bytes(); print(f"{len(d)} B, crc32={zlib.crc32(d)&0xffffffff:08x}")' "${path}")
        echo "  ${label}: ${path} (${info})"
    else
        echo "  ${label}: <none>"
    fi
}

if [ "${BOOT_MODE}" = "STORED" ]; then
    echo "Embedded FPGA bitstreams (DEFAULT_IMAGE=${DEFAULT_IMAGE}):"
    describe_bitstream "RX " "${RX_BITSTREAM}"
    describe_bitstream "TX " "${TX_BITSTREAM}"
    describe_bitstream "FDX" "${FDX_BITSTREAM}"
    if [ "${DEFAULT_IMAGE}" = "RX" ] && [ -z "${RX_BITSTREAM}" ]; then
        echo "ERROR: Prebuilt RX bitstream not found. Copy your working ddc_sdr_rx.bin to ${SCRIPT_DIR}/bitstreams/ddc_sdr_rx.bin" >&2
        exit 1
    fi
fi

TINYUSB_ARG=""
if [ -n "${PICO_TINYUSB_PATH:-}" ]; then
    TINYUSB_ARG="-DPICO_TINYUSB_PATH=${PICO_TINYUSB_PATH}"
elif [ -d "/tmp/toolchains/tinyusb/src" ]; then
    TINYUSB_ARG="-DPICO_TINYUSB_PATH=/tmp/toolchains/tinyusb"
elif [ -d "${HOME}/tinyusb/src" ]; then
    TINYUSB_ARG="-DPICO_TINYUSB_PATH=${HOME}/tinyusb"
elif [ -d "/opt/devtools/tinyusb/src" ]; then
    TINYUSB_ARG="-DPICO_TINYUSB_PATH=/opt/devtools/tinyusb"
fi

PICO_ICE_SDK_ARG=""
if [ -n "${PICO_ICE_SDK_PATH:-}" ]; then
    PICO_ICE_SDK_ARG="-DPICO_ICE_SDK_PATH=${PICO_ICE_SDK_PATH}"
fi

PICOTOOL_ARG=""
if [ -n "${PICOTOOL_EXECUTABLE:-}" ] && [ -x "${PICOTOOL_EXECUTABLE}" ]; then
    PICOTOOL_ARG="-DPICOTOOL_EXECUTABLE=${PICOTOOL_EXECUTABLE}"
elif [ -x "/tmp/toolchains/picotool/picotool" ]; then
    PICOTOOL_ARG="-DPICOTOOL_EXECUTABLE=/tmp/toolchains/picotool/picotool"
elif [ -x "/tmp/toolchains/picotool/picotool/picotool" ]; then
    PICOTOOL_ARG="-DPICOTOOL_EXECUTABLE=/tmp/toolchains/picotool/picotool/picotool"
elif command -v picotool >/dev/null 2>&1; then
    PICOTOOL_ARG="-DPICOTOOL_EXECUTABLE=$(command -v picotool)"
elif [ -f "${SCRIPT_DIR}/../ddc_sdr_firmware/build-picow/_deps/picotool/picotool" ]; then
    PICOTOOL_ARG="-DPICOTOOL_EXECUTABLE=${SCRIPT_DIR}/../ddc_sdr_firmware/build-picow/_deps/picotool/picotool"
elif [ -n "${PICO_NO_PICOTOOL:-}" ]; then
    PICOTOOL_ARG="-DPICO_NO_PICOTOOL=${PICO_NO_PICOTOOL}"
fi

rm -rf "${BUILD_DIR}"/fpga_bitstream_*.h \
       "${BUILD_DIR}"/CMakeFiles/ddc_sdr.dir/main.c.o* \
       "${BUILD_DIR}"/CMakeFiles/ddc_sdr.dir/main.c.obj* \
       "${BUILD_DIR}/${FW_BASE_NAME}".uf2 \
       "${BUILD_DIR}/${FW_BASE_NAME}".elf \
       "${BUILD_DIR}/${FW_BASE_NAME}".bin

cmake .. \
    -DPICO_BOARD=pico_dev_ice \
    -DPICO_DEV_ICE=1 \
    -DCMAKE_BUILD_TYPE=Release \
    -DDDC_FIRMWARE_NAME="${FW_BASE_NAME}" \
    -DFPGA_BOOT_MODE="${BOOT_MODE}" \
    -DFPGA_DEFAULT_IMAGE="${DEFAULT_IMAGE}" \
    -DFPGA_RX_BITSTREAM_BIN="${RX_BITSTREAM}" \
    -DFPGA_TX_BITSTREAM_BIN="${TX_BITSTREAM}" \
    -DFPGA_FDX_BITSTREAM_BIN="${FDX_BITSTREAM}" \
    ${TINYUSB_ARG} \
    ${PICO_ICE_SDK_ARG} \
    ${PICOTOOL_ARG}

make -j"$(nproc)"

if [ -f "${BUILD_DIR}/${FW_BASE_NAME}.bin" ]; then
    PICO_W_FLASH_LIMIT_BYTES=2097152
    FLASH_BYTES=$(wc -c < "${BUILD_DIR}/${FW_BASE_NAME}.bin")
    FLASH_KB=$(( (FLASH_BYTES + 1023) / 1024 ))
    echo "RP2040/Pico W flash image: ${FLASH_BYTES} B (${FLASH_KB} KB / 2048 KB max)"
    if [ "${FLASH_BYTES}" -gt "${PICO_W_FLASH_LIMIT_BYTES}" ]; then
        echo "ERROR: Firmware image (${FLASH_BYTES} B) exceeds 2 MB Pico W flash (${PICO_W_FLASH_LIMIT_BYTES} B)!" >&2
        exit 1
    fi
fi

echo ""
echo "=== Build Complete! ==="
if [ -f "${BUILD_DIR}/${FW_BASE_NAME}.uf2" ]; then
    echo "Firmware UF2: ${BUILD_DIR}/${FW_BASE_NAME}.uf2"
    ls -lh "${BUILD_DIR}/${FW_BASE_NAME}.uf2"
else
    echo "Firmware ELF: ${BUILD_DIR}/${FW_BASE_NAME}.elf"
    ls -lh "${BUILD_DIR}/${FW_BASE_NAME}.elf"
fi
