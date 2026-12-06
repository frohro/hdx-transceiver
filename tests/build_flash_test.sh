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

echo "=== [1/4] Simulate & Synthesize Gateware (DAC_DDR_122M=${DAC_DDR_122M}) ==="
bash gateware/build_gateware.sh

echo ""
echo "=== [2/4] Gateware Synthesis & Timing Summary ==="
if [ -f gateware/build/ddc_sdr_tx_122m_synth.log ]; then
    if grep -q "Driver-driver conflict" gateware/build/ddc_sdr_tx_122m_synth.log; then
        echo "ERROR: Yosys reported a Driver-driver conflict (would corrupt DSP/logic)!" >&2
        grep "Driver-driver conflict" gateware/build/ddc_sdr_tx_122m_synth.log | head -n 10 >&2
        exit 1
    fi
    grep -E "Warning|Error|SB_MAC16|SB_RAM40_4K|SB_PLL40|SB_IO|Number of cells" \
        gateware/build/ddc_sdr_tx_122m_synth.log || true
fi
if [ -f gateware/build/ddc_sdr_tx_122m_pnr.log ]; then
    grep -E "Max frequency|ERROR|Warning|Info: Max" \
        gateware/build/ddc_sdr_tx_122m_pnr.log | tail -n 12 || true
fi

echo ""
echo "=== [3/4] Build & Flash Firmware ==="
(cd firmware && ./build.sh)
python3 firmware/tools/flash_rp2040.py "${FLASH_ARGS[@]}" firmware/build/ddc_sdr.uf2

echo ""
echo "=== [4/4] Run TX Carrier Diagnostic (${TEST_ARGS[*]}) ==="
python3 tests/tx_carrier_test.py "${TEST_ARGS[@]}"
