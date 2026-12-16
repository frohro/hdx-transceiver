#!/usr/bin/env bash
set -euo pipefail

CALLER_DIR="${PWD}"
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
DAC_DDR_122M="${DAC_DDR_122M:-1}"

case "${TARGET}" in
    all_122m_ddr|sim_122m_ddr|synth_122m_ddr|tx_122m_ddr|tx_122m)
        DAC_DDR_122M=1
        ;;
    tx_61m)
        DAC_DDR_122M=0
        ;;
esac

TX_NCO_SEL="${TX_NCO:-${TX_NCO_SV:-${TX_NCO_P:-auto}}}"
resolve_tx_nco() {
    local sel="$1"
    case "${sel}" in
        auto|"")
            if [[ "${DAC_DDR_122M}" == "1" ]]; then
                echo "${ROOT_DIR}/half_duplex_tx/nco_122m_p8.sv"
            else
                echo "${ROOT_DIR}/half_duplex_tx/nco_122m.sv"
            fi
            ;;
        p8|P8|8|nco_122m_p8.sv)
            echo "${ROOT_DIR}/half_duplex_tx/nco_122m_p8.sv"
            ;;
        p10|P10|10|nco_122m.sv|nco_122m_p10.sv)
            echo "${ROOT_DIR}/half_duplex_tx/nco_122m.sv"
            ;;
        *)
            if [[ -f "${sel}" ]]; then
                echo "$(cd "$(dirname "${sel}")" && pwd)/$(basename "${sel}")"
            elif [[ -f "${CALLER_DIR}/${sel}" ]]; then
                echo "$(cd "$(dirname "${CALLER_DIR}/${sel}")" && pwd)/$(basename "${sel}")"
            elif [[ -f "${ROOT_DIR}/${sel}" ]]; then
                echo "$(cd "$(dirname "${ROOT_DIR}/${sel}")" && pwd)/$(basename "${ROOT_DIR}/${sel}")"
            elif [[ -f "${ROOT_DIR}/half_duplex_tx/${sel}" ]]; then
                echo "${ROOT_DIR}/half_duplex_tx/${sel}"
            else
                echo "ERROR: Unknown TX_NCO selection '${sel}' (expected auto, p8, p10, or path to .sv)" >&2
                exit 2
            fi
            ;;
    esac
}
TX_NCO_FILE="$(resolve_tx_nco "${TX_NCO_SEL}")"
TX_NCO_BASE="$(basename "${TX_NCO_FILE}")"

RX_NCO_FILE=""
if [[ -n "${RX_NCO_SV:-}" ]]; then
    if [[ -f "${RX_NCO_SV}" ]]; then
        RX_NCO_FILE="$(cd "$(dirname "${RX_NCO_SV}")" && pwd)/$(basename "${RX_NCO_SV}")"
    elif [[ -f "${CALLER_DIR}/${RX_NCO_SV}" ]]; then
        RX_NCO_FILE="$(cd "$(dirname "${CALLER_DIR}/${RX_NCO_SV}")" && pwd)/$(basename "${RX_NCO_SV}")"
    elif [[ -f "${ROOT_DIR}/${RX_NCO_SV}" ]]; then
        RX_NCO_FILE="$(cd "$(dirname "${ROOT_DIR}/${RX_NCO_SV}")" && pwd)/$(basename "${RX_NCO_SV}")"
    elif [[ -f "${COMMON}/${RX_NCO_SV}" ]]; then
        RX_NCO_FILE="${COMMON}/${RX_NCO_SV}"
    else
        echo "ERROR: RX_NCO_SV '${RX_NCO_SV}' not found" >&2
        exit 2
    fi
fi

VLOG_DEFS=()
IVLOG_DEFS=()
if [[ "${DAC_DDR_122M}" == "1" ]]; then
    VLOG_DEFS+=("-DDAC_DDR_122M=1")
    IVLOG_DEFS+=("-DDAC_DDR_122M=1")
    MODE_DESC="122.88 MSPS DDR, NCO: ${TX_NCO_BASE}"
    BITSTREAM_NAME="ddc_sdr_tx_122m"
else
    MODE_DESC="61.44 MSPS SDR, NCO: ${TX_NCO_BASE}"
    BITSTREAM_NAME="ddc_sdr_tx_61m"
fi

build_image_opts() {
    local name="$1"
    local top="$2"
    local pcf="$3"
    local freq="$4"
    local pre_pack="$5"
    local desc="$6"
    shift 6
    local srcs=("$@")

    echo "=== Building ${name} (top: ${top}, ${desc}) ==="
    yosys -q -p "read_verilog -sv -I${COMMON} ${VLOG_DEFS[@]+"${VLOG_DEFS[@]}"} ${srcs[*]}; synth_ice40 -dsp -top ${top} -json ${OUT_DIR}/${name}.json; stat" \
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
    local desc="$3"
    shift 3
    local srcs=("$@")
    echo "=== Simulating ${name} (${desc}) ==="
    iverilog -g2012 -I"${COMMON}" ${IVLOG_DEFS[@]+"${IVLOG_DEFS[@]}"} -o "${OUT_DIR}/${name}.vvp" "${srcs[@]}" "${tb}"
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
if top_mod is None:
    for mod in mods.values():
        if not mod.get("attributes", {}).get("blackbox"):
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

find_rx_dir() {
    if [[ -n "${RX_DIR:-}" ]]; then
        if [[ -d "${RX_DIR}" ]]; then
            echo "${RX_DIR}"
        fi
        return 0
    fi
    local candidate
    for candidate in \
        "${ROOT_DIR}/half_duplex_rx" \
        "${ROOT_DIR}/ddc_rx" \
        "${ROOT_DIR}/rx" \
        "${ROOT_DIR}/stage1_rx" \
        "${ROOT_DIR}/stage1_ddc_rx"; do
        if [[ -d "${candidate}" ]] && compgen -G "${candidate}/*.sv" >/dev/null; then
            echo "${candidate}"
            return 0
        fi
    done
    local d
    for d in "${ROOT_DIR}"/*/; do
        [[ -d "${d}" ]] || continue
        d="${d%/}"
        case "$(basename "${d}")" in
            common|half_duplex_tx|build|.*) continue ;;
        esac
        if compgen -G "${d}/*.sv" >/dev/null || compgen -G "${d}/*.v" >/dev/null; then
            echo "${d}"
            return 0
        fi
    done
}

collect_rx_context() {
    local rx_dir="$1"
    RX_RTL_SRCS=()
    RX_TB_SRCS=()
    local -A rx_names=()
    local f base

    while IFS= read -r -d '' f; do
        base="$(basename "${f}")"
        case "${base}" in
            *tb*.sv|*tb*.v|*testbench*.sv|*testbench*.v)
                RX_TB_SRCS+=("${f}")
                ;;
            *)
                RX_RTL_SRCS+=("${f}")
                rx_names["${base}"]=1
                ;;
        esac
    done < <(find "${rx_dir}" -maxdepth 2 -type f \( -name '*.sv' -o -name '*.v' \) -print0 | sort -z)

    while IFS= read -r -d '' f; do
        base="$(basename "${f}")"
        case "${base}" in
            *tb*.sv|*tb*.v) continue ;;
        esac
        if [[ "${base}" == "nco.sv" && -n "${RX_NCO_FILE}" ]]; then
            if [[ -z "${rx_names[nco.sv]+_}" ]]; then
                RX_RTL_SRCS+=("${RX_NCO_FILE}")
            fi
            continue
        fi
        if [[ -z "${rx_names[${base}]+_}" ]]; then
            RX_RTL_SRCS+=("${f}")
        fi
    done < <(find "${COMMON}" -maxdepth 1 -type f \( -name '*.sv' -o -name '*.v' \) -print0 | sort -z)

    RX_TOP_MOD="${RX_TOP:-}"
    if [[ -z "${RX_TOP_MOD}" ]]; then
        RX_TOP_MOD="$(python3 - "${rx_dir}" <<'PY'
import pathlib, re, sys

rx_dir = pathlib.Path(sys.argv[1])
files = sorted(
    p for p in rx_dir.rglob("*")
    if p.suffix in (".sv", ".v") and "tb" not in p.name.lower() and "testbench" not in p.name.lower()
)

def strip_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//.*", "", text)
    return text

mods_by_file = {}
all_mods = set()
texts = {}
for p in files:
    t = strip_comments(p.read_text(encoding="utf-8", errors="ignore"))
    texts[p] = t
    found = re.findall(r"\bmodule\s+([A-Za-z_][A-Za-z0-9_$]*)", t)
    mods_by_file[p] = found
    all_mods.update(found)

for preferred in ("ddc_rx_top.sv", "rx_top.sv", "lab09_top.sv", "lab06_top.sv"):
    for p in files:
        if p.name == preferred and mods_by_file[p]:
            print(mods_by_file[p][0])
            sys.exit(0)

for p in files:
    if p.stem.endswith("_top") and mods_by_file[p]:
        print(mods_by_file[p][0])
        sys.exit(0)

instantiated = set()
for p, t in texts.items():
    for m in all_mods:
        if re.search(rf"(?<!module)\b{re.escape(m)}\b\s*(?:#\s*\(|\w+\s*\()", t):
            if m not in mods_by_file[p]:
                instantiated.add(m)

roots = [m for p in files for m in mods_by_file[p] if m not in instantiated]
if roots:
    print(roots[0])
elif files and mods_by_file[files[0]]:
    print(mods_by_file[files[0]][0])
PY
)"
    fi

    RX_PCF_FILE="${RX_PCF:-}"
    if [[ -z "${RX_PCF_FILE}" ]]; then
        RX_PCF_FILE="$(find "${rx_dir}" -maxdepth 2 -type f -name '*.pcf' | sort | head -n 1 || true)"
    fi
    if [[ -z "${RX_PCF_FILE}" ]]; then
        RX_PCF_FILE="${COMMON}/flat_response.pcf"
    fi

    RX_PRE_PACK_FILE="${RX_PRE_PACK:-}"
    if [[ -z "${RX_PRE_PACK_FILE}" ]]; then
        RX_PRE_PACK_FILE="$(find "${rx_dir}" -maxdepth 2 -type f -name 'clocks*.py' | sort | head -n 1 || true)"
    fi

    RX_CLK_FREQ="${RX_FREQ:-30.72}"
}

prepare_rx_mem_workdir() {
    local rx_dir="$1"
    local workdir="${OUT_DIR}/.rx_work"
    rm -rf "${workdir}"
    mkdir -p "${workdir}"
    local f
    for f in "${COMMON}"/*.mem "${COMMON}"/*.hex "${rx_dir}"/*.mem "${rx_dir}"/*.hex; do
        [[ -e "${f}" ]] || continue
        ln -sf "${f}" "${workdir}/$(basename "${f}")"
    done
    echo "${workdir}"
}

run_rx_sim() {
    local rx_dir="$1"
    ensure_nco_mem
    collect_rx_context "${rx_dir}"
    if [[ ${#RX_TB_SRCS[@]} -eq 0 ]]; then
        echo "=== Skipping RX simulation (no *tb*.sv found in ${rx_dir}) ==="
        return 0
    fi
    local workdir
    workdir="$(prepare_rx_mem_workdir "${rx_dir}")"
    (
        cd "${workdir}"
        local tb tb_name
        for tb in "${RX_TB_SRCS[@]}"; do
            tb_name="$(basename "${tb}" .sv)"
            tb_name="$(basename "${tb_name}" .v)"
            echo "=== Simulating RX (${tb_name}) ==="
            iverilog -g2012 -I"${COMMON}" -I"${rx_dir}" -o "${OUT_DIR}/${tb_name}.vvp" "${RX_RTL_SRCS[@]}" "${tb}"
            vvp "${OUT_DIR}/${tb_name}.vvp"
        done
    )
}

run_rx_synth() {
    local rx_dir="$1"
    ensure_nco_mem
    collect_rx_context "${rx_dir}"
    if [[ -z "${RX_TOP_MOD}" ]]; then
        echo "ERROR: Could not determine RX top module in ${rx_dir}. Set RX_TOP=<module>." >&2
        exit 1
    fi
    local workdir
    workdir="$(prepare_rx_mem_workdir "${rx_dir}")"
    (
        cd "${workdir}"
        echo "=== Building ddc_sdr_rx (top: ${RX_TOP_MOD}, dir: $(basename "${rx_dir}"), pcf: $(basename "${RX_PCF_FILE}")) ==="
        yosys -q -p "read_verilog -sv -I${COMMON} -I${rx_dir} ${RX_RTL_SRCS[*]}; synth_ice40 -dsp -top ${RX_TOP_MOD} -json ${OUT_DIR}/ddc_sdr_rx.json; stat" \
            > "${OUT_DIR}/ddc_sdr_rx_synth.log" 2>&1
        local extra_args=()
        if [[ -n "${RX_PRE_PACK_FILE}" ]]; then
            extra_args+=(--pre-pack "${RX_PRE_PACK_FILE}")
        fi
        nextpnr-ice40 -q --up5k --package sg48 \
            --pcf "${RX_PCF_FILE}" \
            --json "${OUT_DIR}/ddc_sdr_rx.json" \
            --asc "${OUT_DIR}/ddc_sdr_rx.asc" \
            --freq "${RX_CLK_FREQ}" \
            "${extra_args[@]}" \
            --log "${OUT_DIR}/ddc_sdr_rx_pnr.log"
        icepack "${OUT_DIR}/ddc_sdr_rx.asc" "${OUT_DIR}/ddc_sdr_rx.bin"
        echo "Packed: ${OUT_DIR}/ddc_sdr_rx.bin"
    )
}

cd "${COMMON}" # ensures $readmemh("nco_*.mem") resolves in simulation & synthesis

case "${TARGET}" in
    all|sim|synth|hdx|rx|sim_rx|synth_rx|tx_61m|tx_122m|tx_cic|all_122m_ddr|sim_122m_ddr|synth_122m_ddr|tx_122m_ddr|nco|mem)
        ;;
    *)
        echo "Usage: $0 [all|sim|synth|hdx|rx|sim_rx|synth_rx|tx_61m|tx_122m|tx_cic|all_122m_ddr|sim_122m_ddr|synth_122m_ddr|tx_122m_ddr|nco|mem]" >&2
        exit 2
        ;;
esac

if [[ "${TARGET}" == "mem" ]]; then
    python3 "${COMMON}/nco_model.py" --verify
    exit 0
fi

if [[ "${TARGET}" == "tx_cic" ]]; then
    sim_tb "tx_cic" \
        "${ROOT_DIR}/half_duplex_tx/tx_cic_tb.sv" \
        "TX FIR -> CIC 48k/96k & reset recovery" \
        "${ROOT_DIR}/half_duplex_tx/tx_61m_datapath.sv"
    exit 0
fi

RX_FOUND_DIR="$(find_rx_dir)"

if [[ "${TARGET}" == "rx" || "${TARGET}" == "sim_rx" || "${TARGET}" == "synth_rx" ]]; then
    if [[ -z "${RX_FOUND_DIR}" ]]; then
        echo "ERROR: No RX gateware folder found in ${ROOT_DIR} (e.g. gateware/half_duplex_rx/ or RX_DIR=/path/to/rx)." >&2
        exit 1
    fi
    if [[ "${TARGET}" == "rx" || "${TARGET}" == "sim_rx" ]]; then
        sim_nco
        run_rx_sim "${RX_FOUND_DIR}"
    fi
    if [[ "${TARGET}" == "rx" || "${TARGET}" == "synth_rx" ]]; then
        run_rx_synth "${RX_FOUND_DIR}"
    fi
    exit 0
fi

if [[ "${TARGET}" == "nco" || "${TARGET}" == "sim" || "${TARGET}" == "all" || "${TARGET}" == "sim_122m_ddr" || "${TARGET}" == "all_122m_ddr" ]]; then
    sim_nco
fi

if [[ "${TARGET}" == "sim" || "${TARGET}" == "all" || "${TARGET}" == "sim_122m_ddr" || "${TARGET}" == "all_122m_ddr" ]]; then
    if [[ -n "${RX_FOUND_DIR}" ]]; then
        run_rx_sim "${RX_FOUND_DIR}"
    fi
    sim_tb "tx_cic" \
        "${ROOT_DIR}/half_duplex_tx/tx_cic_tb.sv" \
        "TX FIR -> CIC 48k/96k & reset recovery" \
        "${ROOT_DIR}/half_duplex_tx/tx_61m_datapath.sv"
    sim_tb "half_duplex_tx" \
        "${ROOT_DIR}/half_duplex_tx/ddc_tx_122m_tb.sv" \
        "${MODE_DESC}" \
        "${COMMON}/spi_cmd_parser.sv" \
        "${ROOT_DIR}/half_duplex_tx/tx_61m_datapath.sv" \
        "${TX_NCO_FILE}" \
        "${ROOT_DIR}/half_duplex_tx/tx_upconverter_122m.sv" \
        "${ROOT_DIR}/half_duplex_tx/ddc_tx_122m_top.sv"
fi

if [[ "${TARGET}" == "tx_61m" || "${TARGET}" == "tx_122m" || "${TARGET}" == "synth" || "${TARGET}" == "hdx" || "${TARGET}" == "all" || "${TARGET}" == "tx_122m_ddr" || "${TARGET}" == "synth_122m_ddr" || "${TARGET}" == "all_122m_ddr" ]]; then
    ensure_nco_mem
    if [[ "${TARGET}" == "synth" || "${TARGET}" == "hdx" || "${TARGET}" == "all" || "${TARGET}" == "synth_122m_ddr" || "${TARGET}" == "all_122m_ddr" ]]; then
        if [[ -n "${RX_FOUND_DIR}" ]]; then
            run_rx_synth "${RX_FOUND_DIR}"
        else
            echo "=== Skipping ddc_sdr_rx (no RX gateware folder in ${ROOT_DIR}; using prebuilt firmware/bitstreams/ddc_sdr_rx.bin) ==="
        fi
    fi
    build_image_opts "${BITSTREAM_NAME}" "ddc_tx_122m_top" \
        "${COMMON}/tx_122m.pcf" "61.44" "${ROOT_DIR}/half_duplex_tx/clocks_122m.py" \
        "${MODE_DESC}" \
        "${COMMON}/spi_cmd_parser.sv" \
        "${ROOT_DIR}/half_duplex_tx/tx_61m_datapath.sv" \
        "${TX_NCO_FILE}" \
        "${ROOT_DIR}/half_duplex_tx/tx_upconverter_122m.sv" \
        "${ROOT_DIR}/half_duplex_tx/ddc_tx_122m_top.sv"
    printf '%s\n' "${TX_NCO_BASE}" > "${OUT_DIR}/.${BITSTREAM_NAME}.nco"
fi
