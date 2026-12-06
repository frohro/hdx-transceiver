#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${REPO_ROOT}"

FLASH_ARGS=()
TEST_ARGS=(--gain 255)
DAC_DDR_122M="${DAC_DDR_122M:-0}"
for arg in "$@"; do
    case "${arg}" in
        --sudo)
            FLASH_ARGS+=(--sudo)
            ;;
        --122m)
            DAC_DDR_122M=1
            ;;
        --61m)
            DAC_DDR_122M=0
            ;;
        *)
            TEST_ARGS+=("${arg}")
            ;;
    esac
done
export DAC_DDR_122M

if [ "${DAC_DDR_122M}" = "1" ]; then
    RATE_TAG="122m"
else
    RATE_TAG="61m"
fi
TX_LOG_BASE="gateware/build/ddc_sdr_tx_${RATE_TAG}"
FW_UF2="firmware/build/ddc_sdr_${RATE_TAG}.uf2"

echo "=== [1/4] Simulate & Synthesize Gateware (DAC_DDR_122M=${DAC_DDR_122M}) ==="
bash gateware/build_gateware.sh

echo ""
echo "=== [2/4] Gateware Synthesis & Timing Summary (${TX_LOG_BASE}) ==="
if [ -f "${TX_LOG_BASE}_synth.log" ]; then
    if grep -q "Driver-driver conflict" "${TX_LOG_BASE}_synth.log"; then
        echo "ERROR: Yosys reported a Driver-driver conflict (would corrupt DSP/logic)!" >&2
        grep "Driver-driver conflict" "${TX_LOG_BASE}_synth.log" | head -n 10 >&2
        exit 1
    fi
    grep -E "Warning|Error|SB_MAC16|SB_RAM40_4K|SB_PLL40|SB_IO|Number of cells" \
        "${TX_LOG_BASE}_synth.log" || true
fi
if [ -f "${TX_LOG_BASE}_pnr.log" ]; then
    grep -E "Max frequency|ERROR|Warning|Info: Max" \
        "${TX_LOG_BASE}_pnr.log" | tail -n 12 || true
fi

echo ""
echo "=== [3/4] Build & Flash Firmware (${FW_UF2}) ==="
(cd firmware && ./build.sh)
python3 firmware/tools/flash_rp2040.py "${FLASH_ARGS[@]}" "${FW_UF2}"

echo ""
echo "=== [4/4] Run TX Carrier Diagnostic (${TEST_ARGS[*]}) ==="
python3 tests/tx_carrier_test.py "${TEST_ARGS[@]}"
