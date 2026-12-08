#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
COMMON="${ROOT_DIR}/common"
OUT_DIR="${OUT_DIR:-${ROOT_DIR}/build}"
mkdir -p "${OUT_DIR}"

if ! command -v yosys >/dev/null 2>&1; then
    for suite_dir in \
        "/tmp/toolchains/oss-cad-suite/bin" \
        "${HOME}/opt/oss-cad-suite/bin" \
        "/opt/oss-cad-suite/bin" \
        "${HOME}/oss-cad-suite/bin"; do
        if [[ -d "${suite_dir}" ]]; then
            export PATH="${suite_dir}:${PATH}"
            break
        fi
    done
fi

TARGET="${1:-all}"
DAC_DDR_122M="${DAC_DDR_122M:-0}"

case "${TARGET}" in
    all_122m_ddr|sim_122m_ddr|synth_122m_ddr|tx_122m_ddr)
        DAC_DDR_122M=1
        ;;
esac

VLOG_DEFS=()
IVLOG_DEFS=()
if [[ "${DAC_DDR_122M}" == "1" ]]; then
    VLOG_DEFS+=("-DDAC_DDR_122M=1")
    IVLOG_DEFS+=("-DDAC_DDR_122M=1")
    MODE_DESC="122.88 MSPS DDR"
    BITSTREAM_NAME="ddc_sdr_tx_122m"
else
    MODE_DESC="61.44 MSPS SDR"
    BITSTREAM_NAME="ddc_sdr_tx_61m"
fi

build_image_opts() {
    local name="$1"
    local top="$2"
    local pcf="$3"
    local freq="$4"
    local pre_pack="$5"
    shift 5
    local srcs=("$@")

    echo "=== Building ${name} (top: ${top}, ${MODE_DESC}) ==="
    yosys -q -p "read_verilog -sv ${VLOG_DEFS[*]} ${srcs[*]}; synth_ice40 -dsp -top ${top} -json ${OUT_DIR}/${name}.json; stat" \
        > "${OUT_DIR}/${name}_synth.log" 2>&1
    local extra_args=()
    if [[ -n "${pre_pack}" ]]; then
        extra_args+=(--pre-pack "${pre_pack}")
    fi
    nextpnr-ice40 -q --up5k --package sg48 \
        --pcf "${pcf}" \
        --json "${OUT_DIR}/${name}.json" \
        --asc "${OUT_DIR}/${name}.asc" \
        --freq "${freq}" \
        "${extra_args[@]}" \
        --log "${OUT_DIR}/${name}_pnr.log"
    icepack "${OUT_DIR}/${name}.asc" "${OUT_DIR}/${name}.bin"
    echo "Packed: ${OUT_DIR}/${name}.bin"
}

sim_tb() {
    local name="$1"
    local tb="$2"
    shift 2
    local srcs=("$@")
    echo "=== Simulating ${name} (${MODE_DESC}) ==="
    iverilog -g2012 ${IVLOG_DEFS[@]+"${IVLOG_DEFS[@]}"} -o "${OUT_DIR}/${name}.vvp" "${srcs[@]}" "${tb}"
    vvp "${OUT_DIR}/${name}.vvp"
}

ensure_nco_mem() {
    if [[ ! -f "${COMMON}/nco_qw_256x16.mem" || "${COMMON}/nco_model.py" -nt "${COMMON}/nco_qw_256x16.mem" ]]; then
        echo "=== Generating nco_qw_256x16.mem ==="
        python3 "${COMMON}/nco_model.py"
    fi
}

check_nco_ebr() {
    local dither="$1"
    local log="${OUT_DIR}/nco_d${dither}_synth.log"
    local json="${OUT_DIR}/nco_d${dither}.json"
    yosys -p "read_verilog -sv ${COMMON}/nco.sv; chparam -set DITHER_EN ${dither} nco; synth_ice40 -top nco -json ${json}; stat" \
        > "${log}" 2>&1
    local ebr_cnt
    ebr_cnt="$(python3 - "${json}" <<'PY'
import json
import sys
from collections import Counter

with open(sys.argv[1], "r", encoding="utf-8") as f:
    data = json.load(f)

mods = data.get("modules", {})
top_mod = mods.get("nco")
if top_mod is None:
    for mod in mods.values():
        attrs = mod.get("attributes", {})
        if not attrs.get("blackbox") and attrs.get("top"):
            top_mod = mod
            break

cells = (top_mod or {}).get("cells", {})
counts = Counter(cell.get("type", "") for cell in cells.values())
ebr = sum(n for t, n in counts.items() if t.startswith("SB_RAM40_4K"))
if ebr != 1:
    sys.stderr.write(f"nco cell counts: {dict(sorted(counts.items()))}\n")
print(ebr)
PY
)"
    if [[ "${ebr_cnt}" -ne 1 ]]; then
        echo "ERROR: nco (DITHER_EN=${dither}) inferred ${ebr_cnt} SB_RAM40_4K EBRs (expected 1)" >&2
        exit 1
    fi
    echo "PASS: nco (DITHER_EN=${dither}) inferred ${ebr_cnt} SB_RAM40_4K EBR"
}

sim_nco() {
    ensure_nco_mem
    echo "=== Verifying NCO Golden Model & Quarter-Wave 256x16 LUT ==="
    python3 "${COMMON}/nco_model.py" --verify
    echo "=== Simulating nco (P=10, DITHER_EN=0/1) ==="
    iverilog -g2012 -o "${OUT_DIR}/nco_tb.vvp" "${COMMON}/nco.sv" "${COMMON}/nco_tb.sv"
    vvp "${OUT_DIR}/nco_tb.vvp"
    echo "=== Checking nco Yosys EBR inference ==="
    check_nco_ebr 0
    check_nco_ebr 1
}

cd "${COMMON}" # ensures $readmemh("nco_*.mem") resolves in simulation & synthesis

case "${TARGET}" in
    all|sim|synth|tx_61m|tx_122m|all_122m_ddr|sim_122m_ddr|synth_122m_ddr|tx_122m_ddr|nco|mem)
        ;;
    *)
        echo "Usage: $0 [all|sim|synth|tx_61m|tx_122m|all_122m_ddr|sim_122m_ddr|synth_122m_ddr|tx_122m_ddr|nco|mem]" >&2
        exit 2
        ;;
esac

if [[ "${TARGET}" == "mem" ]]; then
    python3 "${COMMON}/nco_model.py" --verify
    exit 0
fi

if [[ "${TARGET}" == "nco" || "${TARGET}" == "sim" || "${TARGET}" == "all" || "${TARGET}" == "sim_122m_ddr" || "${TARGET}" == "all_122m_ddr" ]]; then
    sim_nco
fi

if [[ "${TARGET}" == "sim" || "${TARGET}" == "all" || "${TARGET}" == "sim_122m_ddr" || "${TARGET}" == "all_122m_ddr" ]]; then
    sim_tb "half_duplex_tx" \
        "${ROOT_DIR}/half_duplex_tx/ddc_tx_122m_tb.sv" \
        "${COMMON}/spi_cmd_parser.sv" \
        "${ROOT_DIR}/half_duplex_tx/tx_61m_datapath.sv" \
        "${ROOT_DIR}/half_duplex_tx/nco_122m.sv" \
        "${ROOT_DIR}/half_duplex_tx/tx_upconverter_122m.sv" \
        "${ROOT_DIR}/half_duplex_tx/ddc_tx_122m_top.sv"
fi

if [[ "${TARGET}" == "tx_61m" || "${TARGET}" == "tx_122m" || "${TARGET}" == "synth" || "${TARGET}" == "all" || "${TARGET}" == "tx_122m_ddr" || "${TARGET}" == "synth_122m_ddr" || "${TARGET}" == "all_122m_ddr" ]]; then
    ensure_nco_mem
    build_image_opts "${BITSTREAM_NAME}" "ddc_tx_122m_top" \
        "${COMMON}/tx_122m.pcf" "61.44" "${ROOT_DIR}/half_duplex_tx/clocks_122m.py" \
        "${COMMON}/spi_cmd_parser.sv" \
        "${ROOT_DIR}/half_duplex_tx/tx_61m_datapath.sv" \
        "${ROOT_DIR}/half_duplex_tx/nco_122m.sv" \
        "${ROOT_DIR}/half_duplex_tx/tx_upconverter_122m.sv" \
        "${ROOT_DIR}/half_duplex_tx/ddc_tx_122m_top.sv"
fi
