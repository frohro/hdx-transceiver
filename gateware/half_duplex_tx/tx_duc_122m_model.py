#!/usr/bin/env python3
"""Self-contained bit-exact Python DSP golden model for the half-duplex DUC TX.

Models (matching gateware/half_duplex_tx/*.sv and gateware/common/nco_*.mem):
  - tx_fir_interp_61m: 19-tap (H0..H9) 2x polyphase CIC-compensating FIR interpolator
  - tx_cic_interp_61m: 3-stage CIC interpolator (R=320 @ 48 kHz, R=160 @ 96 kHz)
    with 5/4 normalization (125/128 DC gain)
  - 2x monotonic linear interpolation (30.72 -> 61.44 MSPS)
  - nco_122m.sv (P=10 QW, default for 61.44M SDR) / nco_122m_p8.sv (P=8 FW, default for 122.88M DDR):
    32-bit dual-phase NCO (step_122 = round(fcw / 4))
  - tx_upconverter_122m: pre-mixer TX_GAIN (255 -> 256/256 unity, +3/128 IQ
    compensation -> 262/256 * 125/128 = 0.9995), full-scale TONE/CW amplitudes
    (32767), quadrature mixer, and symmetric [-127..+127] DAC saturation
    (0x01..0xFF around 0x80 midscale)
"""

from __future__ import annotations

import math
import os
from typing import Iterable, List, Tuple

DAC_CLOCK_30M_HZ = 30_720_000
DAC_CLOCK_122M_HZ = 122_880_000
COEFFS_Q2_14 = (18070, 10770, -987, -3714, 176, 1582, -29, -613, -3, 167)
TX_LFSR_SEED = 0xACE11357
TX_P8_LFSR_SEED = 0xACE15


def _sat_signed(val: int, bits: int) -> int:
    hi = (1 << (bits - 1)) - 1
    lo = -(1 << (bits - 1))
    if val > hi:
        return hi
    if val < lo:
        return lo
    return val


def frequency_to_fcw(freq_hz: int, clock_hz: int = DAC_CLOCK_30M_HZ) -> int:
    return ((freq_hz << 32) + clock_hz // 2) // clock_hz & 0xFFFFFFFF


def load_qw_nco_rom(common_dir: str | None = None) -> List[Tuple[int, int]]:
    """Load packed 256x16 quarter-wave LUT {sin(k), cos(k)} from nco_qw_256x16.mem."""
    if common_dir is None:
        common_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "common"))
    path = os.path.join(common_dir, "nco_qw_256x16.mem")
    entries: List[Tuple[int, int]] = []
    with open(path, "r", encoding="utf-8") as fh:
        for line in fh:
            txt = line.strip()
            if not txt:
                continue
            w = int(txt, 16) & 0xFFFF
            s = (w >> 8) & 0xFF
            c = w & 0xFF
            if s >= 128:
                s -= 256
            if c >= 128:
                c -= 256
            entries.append((s, c))
    if len(entries) != 256:
        raise ValueError(f"Expected 256 entries in {path}, got {len(entries)}")
    return entries


def load_fw_p8_nco_rom(common_dir: str | None = None) -> Tuple[List[int], List[int]]:
    """Load 256x8 full-wave P=8 nco_sine.mem and nco_cosine.mem tables."""
    if common_dir is None:
        common_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "common"))
    out: List[List[int]] = []
    for fname in ("nco_sine.mem", "nco_cosine.mem"):
        path = os.path.join(common_dir, fname)
        vals: List[int] = []
        with open(path, "r", encoding="utf-8") as fh:
            for line in fh:
                txt = line.strip()
                if not txt:
                    continue
                v = int(txt, 16) & 0xFF
                vals.append(v - 256 if v >= 128 else v)
        if len(vals) != 256:
            raise ValueError(f"Expected 256 entries in {path}, got {len(vals)}")
        out.append(vals)
    return out[0], out[1]


def step_tx_lfsr_16(state: int) -> int:
    """Step depth-1 32-bit Fibonacci LFSR (taps 32, 30, 29, 23) left by 16 bits."""
    s = state & 0xFFFFFFFF
    for _ in range(16):
        fb = ((s >> 31) ^ (s >> 29) ^ (s >> 28) ^ (s >> 22)) & 1
        s = ((s << 1) | fb) & 0xFFFFFFFF
    return s


def step_p8_lfsr_8(state: int) -> int:
    """Step 20-bit Fibonacci LFSR (taps 20, 17) left by 8 bits (matches nco_122m_p8.sv)."""
    s = state & 0xFFFFF
    for _ in range(8):
        fb = ((s >> 19) ^ (s >> 16)) & 1
        s = ((s << 1) | fb) & 0xFFFFF
    return s


def dft_tone_db(samples: List[int], freq_hz: float, clock_hz: int = DAC_CLOCK_122M_HZ) -> float:
    n = len(samples)
    if n < 8:
        return -200.0
    w = 2.0 * math.pi * freq_hz / clock_hz
    re = 0.0
    im = 0.0
    w_sum = 0.0
    for k, s in enumerate(samples):
        win = 0.5 * (1.0 - math.cos(2.0 * math.pi * k / (n - 1)))
        w_sum += win
        xw = (s - 128.0) * win
        ang = w * k
        re += xw * math.cos(ang)
        im -= xw * math.sin(ang)
    amp = 2.0 * math.hypot(re, im) / max(w_sum, 1e-12)
    return 20.0 * math.log10(max(amp / 127.0, 1e-12))


class TxFirInterpolatorModel:
    """Bit-accurate model of tx_fir_interp_61m."""

    def __init__(self) -> None:
        self.delay = [0] * 10

    def _run_phase(self, odd: bool) -> int:
        if odd:
            pairs = (
                (self.delay[4], self.delay[5], COEFFS_Q2_14[1]),
                (self.delay[3], self.delay[6], COEFFS_Q2_14[3]),
                (self.delay[2], self.delay[7], COEFFS_Q2_14[5]),
                (self.delay[1], self.delay[8], COEFFS_Q2_14[7]),
                (self.delay[0], self.delay[9], COEFFS_Q2_14[9]),
            )
        else:
            pairs = (
                (0, self.delay[5], COEFFS_Q2_14[0]),
                (self.delay[4], self.delay[6], COEFFS_Q2_14[2]),
                (self.delay[3], self.delay[7], COEFFS_Q2_14[4]),
                (self.delay[2], self.delay[8], COEFFS_Q2_14[6]),
                (self.delay[1], self.delay[9], COEFFS_Q2_14[8]),
            )
        acc = 0
        for a, b, coeff in pairs:
            pre = (a + b) >> 1
            acc += pre * coeff
        scaled = (acc + (1 << 12)) >> 13
        return _sat_signed(scaled, 16)

    def step_sample(self, s24: int) -> Tuple[int, int]:
        s16 = _sat_signed((s24 + 128) >> 8, 16)
        self.delay = [s16] + self.delay[:9]
        return self._run_phase(False), self._run_phase(True)


class TxCicInterpolatorModel:
    """Bit-accurate model of tx_cic_interp_61m (R=320 @ 48k, R=160 @ 96k, 125/128 DC gain)."""

    def __init__(self, rate_select: int = 0) -> None:
        self.rate_select = rate_select & 1
        self.r = 160 if self.rate_select else 320
        self.c1 = 0
        self.c2 = 0
        self.c3 = 0
        self.i1 = 0
        self.i2 = 0
        self.i3 = 0

    def step_2x_sample(self, x16: int) -> List[int]:
        d1 = x16 - self.c1
        self.c1 = x16
        d2 = d1 - self.c2
        self.c2 = d1
        d3 = d2 - self.c3
        self.c3 = d2

        out: List[int] = []
        shift = 15 if self.rate_select else 17
        for idx in range(self.r):
            self.i1 += d3 if idx == 0 else 0
            self.i2 += self.i1
            self.i3 += self.i2
            raw = self.i3 >> shift
            out.append(_sat_signed(raw + (raw >> 2), 16))
        return out


class TxDuc122mModel:
    """Half-duplex DUC model matching ddc_tx_122m_top.sv (nco_p=10 QW+dither or nco_p=8 FW+dither)."""

    def __init__(
        self,
        sample_rate: int = 48_000,
        carrier_hz: int = 14_050_000,
        tx_gain: int = 255,
        tx_mode: int = 0,
        tx_enable: bool = True,
        cw_key: bool = False,
        dither_en: bool = True,
        nco_p: int = 10,
        common_dir: str | None = None,
    ) -> None:
        if sample_rate not in (48_000, 96_000):
            raise ValueError("sample_rate must be 48000 or 96000")
        if nco_p not in (8, 10):
            raise ValueError("nco_p must be 8 or 10")
        self.sample_rate = sample_rate
        self.rate_select = 1 if sample_rate == 96_000 else 0
        self.fcw_30m = frequency_to_fcw(carrier_hz)
        if (self.fcw_30m & 0xFFFFFFFC) == 0xFFFFFFFC:
            self.step_122 = (self.fcw_30m >> 2) & 0x3FFFFFFF
        else:
            self.step_122 = ((self.fcw_30m + 2) >> 2) & 0x3FFFFFFF
        self.tx_gain = tx_gain & 0xFF
        self.tx_mode = tx_mode & 0x03
        self.tx_enable = bool(tx_enable)
        self.cw_key = bool(cw_key)
        self.nco_p = nco_p
        self.dither_en = bool(dither_en)

        self.qw_rom = load_qw_nco_rom(common_dir) if nco_p == 10 else []
        self.fw_sin, self.fw_cos = load_fw_p8_nco_rom(common_dir) if nco_p == 8 else ([], [])
        self.phase_acc = 0
        self.lfsr = TX_LFSR_SEED
        self.lfsr_p8 = TX_P8_LFSR_SEED

        self.fir_i = TxFirInterpolatorModel()
        self.fir_q = TxFirInterpolatorModel()
        self.cic_i = TxCicInterpolatorModel(self.rate_select)
        self.cic_q = TxCicInterpolatorModel(self.rate_select)

        self.prev_i = 0
        self.prev_q = 0
        self.cw_tick = 0
        self.cw_env = 0

    def _step_cw_env(self) -> int:
        if not self.tx_enable or self.tx_mode != 1:
            self.cw_tick = 0
            self.cw_env = 0
            return 0
        if self.cw_tick >= 306:
            self.cw_tick = 0
            if self.cw_key and self.cw_env < 255:
                self.cw_env += 1
            elif not self.cw_key and self.cw_env > 0:
                self.cw_env -= 1
        else:
            self.cw_tick += 1
        return self.cw_env

    def _qw_lookup(self, phase10: int) -> Tuple[int, int]:
        quad = (phase10 >> 8) & 0x3
        sin_q0, cos_q0 = self.qw_rom[phase10 & 0xFF]
        if quad == 0:
            return sin_q0, cos_q0
        if quad == 1:
            return cos_q0, -sin_q0
        if quad == 2:
            return -sin_q0, -cos_q0
        return -cos_q0, sin_q0

    def step_nco_pair(self) -> Tuple[Tuple[int, int], Tuple[int, int]]:
        """Advance one 61.44 MHz tick and return ((sin_e, cos_e), (sin_o, cos_o))."""
        ph_e = self.phase_acc
        ph_o = (self.phase_acc + self.step_122) & 0xFFFFFFFF
        self.phase_acc = (self.phase_acc + 2 * self.step_122) & 0xFFFFFFFF

        if self.nco_p == 8:
            if self.dither_en:
                lfsr_next = step_p8_lfsr_8(self.lfsr_p8)
                p8_e = ((((ph_e >> 20) + (self.lfsr_p8 & 0xF)) & 0xFFF) >> 4) & 0xFF
                p8_o = ((((ph_o >> 20) + ((lfsr_next >> 4) & 0xF)) & 0xFFF) >> 4) & 0xFF
                self.lfsr_p8 = lfsr_next
            else:
                p8_e = (ph_e >> 24) & 0xFF
                p8_o = (ph_o >> 24) & 0xFF
            return (self.fw_sin[p8_e], self.fw_cos[p8_e]), (self.fw_sin[p8_o], self.fw_cos[p8_o])

        if self.dither_en:
            lfsr_next = step_tx_lfsr_16(self.lfsr)
            p10_e = ((((ph_e >> 14) + (self.lfsr & 0xFF)) & 0x3FFFF) >> 8) & 0x3FF
            p10_o = ((((ph_o >> 14) + ((lfsr_next >> 8) & 0xFF)) & 0x3FFFF) >> 8) & 0x3FF
            self.lfsr = lfsr_next
        else:
            p10_e = (ph_e >> 22) & 0x3FF
            p10_o = (ph_o >> 22) & 0x3FF

        return self._qw_lookup(p10_e), self._qw_lookup(p10_o)

    def _mix_to_dac(self, i_g: int, q_g: int, nco_sin: int, nco_cos: int, rf_active: bool) -> int:
        rf_sum = i_g * nco_cos - q_g * nco_sin
        dac_round = (rf_sum + 16384) >> 15
        if dac_round > 127:
            dac_round = 127
        elif dac_round < -127:
            dac_round = -127
        return ((dac_round ^ 0x80) & 0xFF) if rf_active else 0x80

    def run_dac_samples(self, iq_samples_s24: Iterable[Tuple[int, int]]) -> List[int]:
        """Generate 122.88 MSPS 8-bit offset-binary DAC samples for baseband I/Q pairs."""
        gain_base = 256 if self.tx_gain == 255 else self.tx_gain
        iq_corr = (gain_base >> 6) + (gain_base >> 7) if self.tx_mode == 0 else 0
        gain_mult = gain_base + iq_corr
        dac_out: List[int] = []
        for i_s24, q_s24 in iq_samples_s24:
            fi_even, fi_odd = self.fir_i.step_sample(i_s24)
            fq_even, fq_odd = self.fir_q.step_sample(q_s24)
            cic_i_vec = self.cic_i.step_2x_sample(fi_even) + self.cic_i.step_2x_sample(fi_odd)
            cic_q_vec = self.cic_q.step_2x_sample(fq_even) + self.cic_q.step_2x_sample(fq_odd)

            for curr_i, curr_q in zip(cic_i_vec, cic_q_vec):
                env = self._step_cw_env()
                rf_active = self.tx_enable and ((self.tx_mode != 1) or (env != 0))
                mid_i = (self.prev_i + curr_i) >> 1
                mid_q = (self.prev_q + curr_q) >> 1
                self.prev_i = curr_i
                self.prev_q = curr_q

                for bb_i, bb_q in ((curr_i, curr_q), (mid_i, mid_q)):
                    if self.tx_mode == 1:
                        i_val, q_val = (env << 8) | (env >> 1), 0
                    elif self.tx_mode == 2:
                        i_val, q_val = 32767, 0
                    else:
                        i_val, q_val = bb_i, bb_q

                    i_g = _sat_signed((i_val * gain_mult + 128) >> 8, 16)
                    q_g = _sat_signed((q_val * gain_mult + 128) >> 8, 16)
                    (sin_e, cos_e), (sin_o, cos_o) = self.step_nco_pair()
                    dac_out.append(self._mix_to_dac(i_g, q_g, sin_e, cos_e, rf_active))
                    dac_out.append(self._mix_to_dac(i_g, q_g, sin_o, cos_o, rf_active))
        return dac_out


def main() -> None:
    fc = 14_050_000
    f_bb = 1500.0
    rate = 48_000
    n_bb = 48
    iq_usb = [
        (
            (int(32767 * math.cos(2.0 * math.pi * f_bb * n / rate)) << 8),
            (int(32767 * math.sin(2.0 * math.pi * f_bb * n / rate)) << 8),
        )
        for n in range(n_bb)
    ]

    for label, p_val, dith in (("P=10 dithered", 10, True), ("P=8 dithered", 8, True)):
        model_122 = TxDuc122mModel(
            sample_rate=rate, carrier_hz=fc, tx_gain=255, tx_mode=0, dither_en=dith, nco_p=p_val
        )
        dac_122 = model_122.run_dac_samples(iq_usb)
        tail = dac_122[len(dac_122) // 3 :]

        p_usb = dft_tone_db(tail, fc + f_bb, clock_hz=DAC_CLOCK_122M_HZ)
        p_lsb = dft_tone_db(tail, fc - f_bb, clock_hz=DAC_CLOCK_122M_HZ)
        p_old_img = dft_tone_db(tail, DAC_CLOCK_30M_HZ - (fc + f_bb), clock_hz=DAC_CLOCK_122M_HZ)
        p_new_img = dft_tone_db(tail, DAC_CLOCK_122M_HZ - (fc + f_bb), clock_hz=DAC_CLOCK_122M_HZ)
        print(f"[{label}] 122.88M IQ DAC span:    0x{min(tail):02X}..0x{max(tail):02X} ({min(tail)-128}..+{max(tail)-128})")
        print(f"[{label}] 122.88M USB (14.0515M):   {p_usb:.2f} dBFS | LSB (14.0485M): {p_lsb:.2f} dBFS (supp: {p_usb - p_lsb:.2f} dB)")
        print(f"[{label}] Images: 30.72M={p_old_img:.2f} dBFS, 122.88M={p_new_img:.2f} dBFS")

        tone = TxDuc122mModel(sample_rate=rate, carrier_hz=fc, tx_gain=255, tx_mode=2, dither_en=dith, nco_p=p_val)
        dac_tone = tone.run_dac_samples([(0, 0)] * 4)
        print(f"[{label}] TONE DAC span:          0x{min(dac_tone):02X}..0x{max(dac_tone):02X}")
        assert min(tail) == 0x01 and max(tail) == 0xFF
        assert min(dac_tone) == 0x01 and max(dac_tone) == 0xFF


if __name__ == "__main__":
    main()
