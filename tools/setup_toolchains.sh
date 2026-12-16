#!/usr/bin/env bash
set -euo pipefail

TOOLCHAIN_DIR="${TOOLCHAIN_DIR:-/tmp/toolchains}"
CURL_OPTS=(-fSL --connect-timeout 15 --speed-time 20 --speed-limit 10000 --max-time 300 --retry 2)

mkdir -p "$TOOLCHAIN_DIR"

fetch_github_asset_url() {
    local repo="$1"
    local regex="$2"
    local url
    url=$(curl "${CURL_OPTS[@]}" "https://api.github.com/repos/${repo}/releases/latest" \
        | python3 -c "import sys, json, re
data = json.load(sys.stdin)
pat = re.compile(r'${regex}')
for a in data.get('assets', []):
    u = a.get('browser_download_url', '')
    if pat.search(u):
        print(u)
        break
")
    if [ -z "$url" ]; then
        # Fallback: check recent releases if 'latest' was a tag without matching asset
        url=$(curl "${CURL_OPTS[@]}" "https://api.github.com/repos/${repo}/releases?per_page=10" \
            | python3 -c "import sys, json, re
releases = json.load(sys.stdin)
pat = re.compile(r'${regex}')
for r in releases:
    for a in r.get('assets', []):
        u = a.get('browser_download_url', '')
        if pat.search(u):
            print(u)
            sys.exit(0)
")
    fi
    if [ -z "$url" ]; then
        echo "ERROR: Could not find release asset matching '$regex' in '$repo'" >&2
        exit 1
    fi
    echo "$url"
}

install_oss_cad() {
    echo "=== Installing lean oss-cad-suite into ${TOOLCHAIN_DIR}/oss-cad-suite ==="
    local url
    url=$(fetch_github_asset_url "YosysHQ/oss-cad-suite-build" "oss-cad-suite-linux-x64-.*\.tgz$")
    echo "Streaming: $url"
    rm -rf "${TOOLCHAIN_DIR}/oss-cad-suite"
    curl "${CURL_OPTS[@]}" "$url" | tar -xz -C "${TOOLCHAIN_DIR}" \
        --exclude='*nextpnr-ecp5*' \
        --exclude='*nextpnr-gowin*' \
        --exclude='*nextpnr-nexus*' \
        --exclude='*nextpnr-himbaechel*' \
        --exclude='*nextpnr-machxo2*' \
        --exclude='*nextpnr-mistral*' \
        --exclude='*nextpnr-generic*' \
        --exclude='*verilator*' \
        --exclude='*ghdl*' \
        --exclude='*gtkwave*' \
        --exclude='*openocd*' \
        --exclude='*clang*' \
        --exclude='*llvm*' \
        --exclude='*/share/yosys/xilinx*' \
        --exclude='*/share/yosys/ecp5*' \
        --exclude='*/share/yosys/gowin*' \
        --exclude='*/share/yosys/nexus*' \
        --exclude='*/share/yosys/intel*' \
        --exclude='*/share/yosys/anlogic*' \
        --exclude='*/share/yosys/quicklogic*' \
        --exclude='*/share/yosys/efinix*' \
        --exclude='*/share/yosys/sf2*' \
        --exclude='*/share/trellis*' \
        --exclude='*/share/oxide*' \
        --exclude='*/share/apicula*' \
        --exclude='*/share/nextpnr*' \
        --exclude='*/share/mcy*' \
        --exclude='*/share/openFPGALoader*' \
        --exclude='*/share/fonts*' \
        --exclude='*/share/icons*' \
        --exclude='*/examples*' \
        --exclude='*/super_prove*' \
        --exclude='*/lib/libLLVM*' \
        --exclude='*/lib/libgallium*' \
        --exclude='*/lib/libgtk*' \
        --exclude='*/lib/dri*' \
        --exclude='*/lib/qt6*' \
        --exclude='*/lib/python3.11/test*' \
        --exclude='*/libexec/surfer*' \
        --exclude='*/libexec/z3*' \
        --exclude='*/libexec/cvc*' \
        --exclude='*/libexec/pono*' \
        --exclude='*/libexec/aigcexmin*' \
        --exclude='*/libexec/prjoxide*' \
        --exclude='*/libexec/slang*' \
        --exclude='*/libexec/avy*'
    "${TOOLCHAIN_DIR}/oss-cad-suite/bin/yosys" -V
    "${TOOLCHAIN_DIR}/oss-cad-suite/bin/nextpnr-ice40" -V
    "${TOOLCHAIN_DIR}/oss-cad-suite/bin/iverilog" -V | head -n 2
    command -v "${TOOLCHAIN_DIR}/oss-cad-suite/bin/icepack"
}

install_arm_gcc() {
    echo "=== Installing stripped xPack arm-none-eabi-gcc into ${TOOLCHAIN_DIR}/arm-gnu-toolchain ==="
    local url
    url=$(fetch_github_asset_url "xpack-dev-tools/arm-none-eabi-gcc-xpack" "xpack-arm-none-eabi-gcc-.*-linux-x64\.tar\.gz$")
    echo "Streaming: $url"
    rm -rf "${TOOLCHAIN_DIR}/arm-gnu-toolchain"
    mkdir -p "${TOOLCHAIN_DIR}/arm-gnu-toolchain"
    curl "${CURL_OPTS[@]}" "$url" | tar -xz --strip-components=1 -C "${TOOLCHAIN_DIR}/arm-gnu-toolchain" \
        --exclude='*/thumb/v7*' \
        --exclude='*/thumb/v8*' \
        --exclude='*/lib/arm/*' \
        --exclude='*/lib/gcc/arm-none-eabi/*/arm/*' \
        --exclude='*gdb*' \
        --exclude='*/share/doc*' \
        --exclude='*/share/man*'
    "${TOOLCHAIN_DIR}/arm-gnu-toolchain/bin/arm-none-eabi-gcc" --version | head -n 2
    "${TOOLCHAIN_DIR}/arm-gnu-toolchain/bin/arm-none-eabi-g++" --version | head -n 2
    printf '#include <cassert>\nint test_fn(int x) { assert(x > 0); return x; }\n' \
        | "${TOOLCHAIN_DIR}/arm-gnu-toolchain/bin/arm-none-eabi-g++" -mcpu=cortex-m0plus -mthumb -x c++ -c - -o /tmp/arm_cxx_check.o
    rm -f /tmp/arm_cxx_check.o
    echo "arm-none-eabi-g++ Cortex-M0+ C++ check passed."
}

install_cmake() {
    echo "=== Installing CMake into ${TOOLCHAIN_DIR}/cmake ==="
    local url
    url=$(fetch_github_asset_url "Kitware/CMake" "cmake-.*-linux-x86_64\.tar\.gz$")
    echo "Streaming: $url"
    rm -rf "${TOOLCHAIN_DIR}/cmake"
    mkdir -p "${TOOLCHAIN_DIR}/cmake"
    curl "${CURL_OPTS[@]}" "$url" | tar -xz --strip-components=1 -C "${TOOLCHAIN_DIR}/cmake" \
        --exclude='*/doc/*' \
        --exclude='*/man/*'
    "${TOOLCHAIN_DIR}/cmake/bin/cmake" --version
}

install_pico_sdk() {
    echo "=== Cloning frohro/pico-ice-sdk into ${TOOLCHAIN_DIR}/pico-ice-sdk ==="
    rm -rf "${TOOLCHAIN_DIR}/pico-ice-sdk" "${TOOLCHAIN_DIR}/pico-sdk"
    git clone --depth 1 --shallow-submodules --recursive https://github.com/frohro/pico-ice-sdk.git "${TOOLCHAIN_DIR}/pico-ice-sdk"
    ln -sfn "${TOOLCHAIN_DIR}/pico-ice-sdk/lib/pico-sdk" "${TOOLCHAIN_DIR}/pico-sdk"
    ls -la "${TOOLCHAIN_DIR}/pico-sdk/pico_sdk_init.cmake"
}

install_tinyusb() {
    echo "=== Cloning TinyUSB 0.21.0 into ${TOOLCHAIN_DIR}/tinyusb ==="
    rm -rf "${TOOLCHAIN_DIR}/tinyusb"
    git clone --depth 1 --branch 0.21.0 https://github.com/hathach/tinyusb.git "${TOOLCHAIN_DIR}/tinyusb"
    git -C "${TOOLCHAIN_DIR}/tinyusb" describe --tags --always
}

install_picotool() {
    echo "=== Installing picotool into ${TOOLCHAIN_DIR}/picotool ==="
    local url
    url=$(fetch_github_asset_url "raspberrypi/pico-sdk-tools" "picotool-.*-x86_64-lin\.tar\.gz$")
    echo "Streaming: $url"
    rm -rf "${TOOLCHAIN_DIR}/picotool"
    mkdir -p "${TOOLCHAIN_DIR}/picotool"
    curl "${CURL_OPTS[@]}" "$url" | tar -xz --strip-components=1 -C "${TOOLCHAIN_DIR}/picotool"
    find "${TOOLCHAIN_DIR}/picotool" -maxdepth 3 -name picotool
}

usage() {
    echo "Usage: $0 {oss_cad|arm_gcc|cmake|pico_sdk|tinyusb|picotool|all}"
    exit 1
}

if [ $# -lt 1 ]; then
    usage
fi

for comp in "$@"; do
    case "$comp" in
        oss_cad)  install_oss_cad ;;
        arm_gcc)  install_arm_gcc ;;
        cmake)    install_cmake ;;
        pico_sdk) install_pico_sdk ;;
        tinyusb)  install_tinyusb ;;
        picotool) install_picotool ;;
        all)
            install_oss_cad
            install_arm_gcc
            install_cmake
            install_pico_sdk
            install_tinyusb
            install_picotool
            ;;
        *) usage ;;
    esac
done
