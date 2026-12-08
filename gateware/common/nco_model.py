#!/usr/bin/env python3
"""P=10 Quarter-Wave NCO (256x16 packed {sin, cos}) generator and bit-exact Python golden model.

Matches gateware/common/nco.sv cycle-for-cycle:
  - 32-bit phase accumulator (no dither feedback)
  - Optional 32-bit LFSR (taps 32, 22, 2, 1) stepped 8 bits/cycle for feedforward
    1-LSB rectangular phase dither (DITHER_EN=1)
  - 1024-step phase resolution (P=10) via a single 256x16 quarter-wave LUT
    packing {sin(k), cos(k)} scaled by 127 for theta_k = 2*pi*k/1024, k = 0..255
  - 1-clock-cycle pipeline latency with out_valid reset gating
"""

from __future__ import annotations

import argparse
import cmath
import math
import os
from typing import List, Tuple

COMMON_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MEM_PATH = os.path.join(COMMON_DIR, "nco_qw_256x16.mem")
DEFAULT_LFSR_SEED = 0xACE11357


def generate_qw_table() -> List[Tuple[int, int]]:
    """Return 256 quarter-wave (sin_q0, cos_q0) integer pairs for k = 0..255."""
    table: List[Tuple[int, int]] = []
    for k in range(256):
        theta = 2.0 * math.pi * k / 1024.0
        s = int(round(127.0 * math.sin(theta)))
        c = int(round(127.0 * math.cos(theta)))
        if not (0 <= s <= 127 and 0 <= c <= 127):
            raise ValueError(f"Out-of-range quarter-wave entry at k={k}: sin={s}, cos={c}")
        table.append((s, c))
    return table


def write_qw_mem(mem_path: str = DEFAULT_MEM_PATH) -> List[int]:
    """Write 256x16 hex .mem file packing {sin(k)[7:0], cos(k)[7:0]}."""
    words = [((s & 0xFF) << 8) | (c & 0xFF) for s, c in generate_qw_table()]
    with open(mem_path, "w", encoding="utf-8") as fh:
        for w in words:
            fh.write(f"{w:04X}\n")
    return words


def load_qw_mem(mem_path: str = DEFAULT_MEM_PATH) -> List[Tuple[int, int]]:
    """Load 256x16 hex .mem file into signed (sin_q0, cos_q0) tuples."""
    entries: List[Tuple[int, int]] = []
    with open(mem_path, "r", encoding="utf-8") as fh:
        for line in fh:
            txt = line.strip()
            if not txt:
                continue
            w = int(txt, 16)
            s = (w >> 8) & 0xFF
            c = w & 0xFF
            if s >= 128:
                s -= 256
            if c >= 128:
                c -= 256
            entries.append((s, c))
    if len(entries) != 256:
        raise ValueError(f"Expected 256 entries in {mem_path}, got {len(entries)}")
    return entries


def step_lfsr_8(state: int) -> int:
    """Step 32-bit Fibonacci LFSR (taps 32, 22, 2, 1) left by 8 bits."""
    s = state & 0xFFFFFFFF
    for _ in range(8):
        fb = ((s >> 31) ^ (s >> 21) ^ (s >> 1) ^ s) & 1
        s = ((s << 1) | fb) & 0xFFFFFFFF
    return s


class NcoModel:
    """Bit-exact Python model of gateware/common/nco.sv."""

    def __init__(
        self,
        dither_en: bool = False,
        seed: int = DEFAULT_LFSR_SEED,
        mem_path: str | None = None,
    ) -> None:
        self.dither_en = bool(dither_en)
        self.seed = seed & 0xFFFFFFFF
        if self.seed == 0:
            raise ValueError("LFSR seed must be non-zero")
        self.qw_rom = (
            load_qw_mem(mem_path)
            if mem_path and os.path.exists(mem_path)
            else generate_qw_table()
        )
        self.phase_acc = 0
        self.lfsr = self.seed
        self.qw_q = (0, 0)
        self.quad_d1 = 0
        self.out_valid = False
        self.sine_out = 0
        self.cosine_out = 0

    def reset(self) -> Tuple[int, int]:
        self.phase_acc = 0
        self.lfsr = self.seed
        self.quad_d1 = 0
        self.out_valid = False
        self.sine_out = 0
        self.cosine_out = 0
        return (self.sine_out, self.cosine_out)

    def _current_phase_10(self) -> int:
        if self.dither_en:
            dithered = ((self.phase_acc >> 14) + (self.lfsr & 0xFF)) & 0x3FFFF
            return (dithered >> 8) & 0x3FF
        return (self.phase_acc >> 22) & 0x3FF

    def _compute_outputs(self) -> Tuple[int, int]:
        if not self.out_valid:
            return (0, 0)
        sin_q0, cos_q0 = self.qw_q
        q = self.quad_d1 & 0x3
        if q == 0:
            return (sin_q0, cos_q0)
        if q == 1:
            return (cos_q0, -sin_q0)
        if q == 2:
            return (-sin_q0, -cos_q0)
        return (-cos_q0, sin_q0)

    def step(self, tuning_word: int) -> Tuple[int, int]:
        """Advance one posedge clk_30m and return (sine_out, cosine_out)."""
        phase_10 = self._current_phase_10()
        # Synchronous BRAM read (no reset)
        self.qw_q = self.qw_rom[phase_10 & 0xFF]
        # Registered control & accumulator
        self.quad_d1 = (phase_10 >> 8) & 0x3
        self.out_valid = True
        self.phase_acc = (self.phase_acc + (tuning_word & 0xFFFFFFFF)) & 0xFFFFFFFF
        if self.dither_en:
            self.lfsr = step_lfsr_8(self.lfsr)
        self.sine_out, self.cosine_out = self._compute_outputs()
        return (self.sine_out, self.cosine_out)


def complex_spur_scan_db(samples: List[Tuple[int, int]]) -> Tuple[float, float, float]:
    """Compute complex Hann-windowed DFT (fund_dBFS, worst_spur_dBFS, sfdr_dB)."""
    n = len(samples)
    # Use Cooley-Tukey radix-2 FFT (power of two)
    if n & (n - 1):
        raise ValueError("FFT length must be a power of 2")
    buf = [complex(c, s) for s, c in samples]
    # Hann window
    win = [0.5 * (1.0 - math.cos(2.0 * math.pi * k / (n - 1))) for k in range(n)]
    w_sum = sum(win)
    buf = [b * w for b, w in zip(buf, win)]

    # Bit-reversal permutation
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            buf[i], buf[j] = buf[j], buf[i]

    length = 2
    while length <= n:
        ang = -2.0 * math.pi / length
        wlen = complex(math.cos(ang), math.sin(ang))
        half = length >> 1
        for i in range(0, n, length):
            w = 1.0 + 0.0j
            for k in range(half):
                u = buf[i + k]
                v = buf[i + k + half] * w
                buf[i + k] = u + v
                buf[i + k + half] = u - v
                w *= wlen
        length <<= 1

    mags = [20.0 * math.log10(max(abs(z) / (127.0 * w_sum), 1e-12)) for z in buf]
    fund_idx = max(range(n), key=lambda idx: mags[idx])
    fund_db = mags[fund_idx]

    # Exclude Hann mainlobe (+/- 4 bins cyclically)
    worst_spur = -200.0
    for idx, db in enumerate(mags):
        dist = min((idx - fund_idx) % n, (fund_idx - idx) % n)
        if dist <= 4:
            continue
        if db > worst_spur:
            worst_spur = db
    return fund_db, worst_spur, fund_db - worst_spur


def verify_model() -> None:
    model = NcoModel(dither_en=False)
    assert (model.sine_out, model.cosine_out) == (0, 0)
    # Full 1024-step phase sweep
    step_1024 = 1 << 22
    max_err = 0.0
    for k in range(1024):
        s, c = model.step(step_1024)
        exp_s = 127.0 * math.sin(2.0 * math.pi * k / 1024.0)
        exp_c = 127.0 * math.cos(2.0 * math.pi * k / 1024.0)
        max_err = max(max_err, abs(s - exp_s), abs(c - exp_c))
        assert -127 <= s <= 127 and -127 <= c <= 127
    print(f"1024-step quarter-wave accuracy check: max error = {max_err:.4f} LSB (PASS)")
    assert max_err <= 0.6

    # Spur reduction check using a coherent-grid tone with small fractional phase truncation error
    # N = 16384: hits phase truncation comb strongly when DITHER_EN=0 (~60 dBc), dither pushes to amplitude-quant floor
    n_fft = 16384
    fcw = int(round((17.0 / 1024.0 + 1.0 / 16384.0) * (1 << 32)))
    m_off = NcoModel(dither_en=False)
    m_on = NcoModel(dither_en=True)
    seq_off = [m_off.step(fcw) for _ in range(n_fft)]
    seq_on = [m_on.step(fcw) for _ in range(n_fft)]

    f0, spur0, sfdr0 = complex_spur_scan_db(seq_off)
    f1, spur1, sfdr1 = complex_spur_scan_db(seq_on)
    print(
        f"FFT Spur Check (N={n_fft}, fcw=0x{fcw:08X}):\n"
        f"  DITHER_EN=0: fund={f0:.2f} dBFS, worst_spur={spur0:.2f} dBFS, SFDR={sfdr0:.2f} dB\n"
        f"  DITHER_EN=1: fund={f1:.2f} dBFS, worst_spur={spur1:.2f} dBFS, SFDR={sfdr1:.2f} dB "
        f"(+{sfdr1 - sfdr0:.2f} dB spur reduction)"
    )
    assert sfdr1 > sfdr0 + 5.0, f"Expected >5 dB spur reduction with dither, got {sfdr1 - sfdr0:.2f} dB"


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate P=10 quarter-wave NCO .mem and run golden checks")
    parser.add_argument("-o", "--output", default=DEFAULT_MEM_PATH, help="Output 256x16 .mem path")
    parser.add_argument("--verify", action="store_true", help="Run 1024-step & FFT dither spur checks")
    args = parser.parse_args()

    words = write_qw_mem(args.output)
    print(f"Wrote {len(words)} quarter-wave 256x16 entries to {args.output}")
    if args.verify:
        verify_model()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
