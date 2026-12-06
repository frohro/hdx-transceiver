#!/usr/bin/env python3
"""Bit-exact Python DSP golden model for the 122.88 MSPS half-duplex DUC TX.

Models:
  - tx_fir_interp_61m + tx_cic_interp_61m (30.72 MSPS baseband, via tx_duc_model.py)
  - 2x monotonic linear interpolation (30.72 -> 61.44 MSPS)
  - nco_122m (32-bit polyphase phase accumulator: step_122 = round(fcw / 4))
  - tx_upconverter_122m (pre-mixer TX_GAIN + parallel even/odd 122.88 MSPS quadrature mixer)

Also compares 30.72 MSPS vs 122.88 MSPS on 20m (14.050 MHz), demonstrating that the
first Nyquist image moves from 16.670 MHz (0 dBc relative to 14.05 MHz) up to 108.830 MHz.
"""

from __future__ import annotations

import math
import os
import sys
from typing import Iterable, List, Tuple

STAGE3_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "stage3_ddc_tx"))
if STAGE3_DIR not in sys.path:
    sys.path.insert(0, STAGE3_DIR)

import tx_duc_model as base_duc  # noqa: E402

DAC_CLOCK_122M_HZ = 122_880_000


class TxDuc122mModel:
    """122.88 MSPS half-duplex DUC matching ddc_tx_122m_top.sv."""

    def __init__(
        self,
        sample_rate: int = 48_000,
        carrier_hz: int = 14_050_000,
        tx_gain: int = 255,
        tx_mode: int = 0,
        tx_enable: bool = True,
        cw_key: bool = False,
        common_dir: str | None = None,
    ) -> None:
        if sample_rate not in (48_000, 96_000):
            raise ValueError("sample_rate must be 48000 or 96000")
        self.sample_rate = sample_rate
        self.rate_select = 1 if sample_rate == 96_000 else 0
        self.fcw_30m = base_duc.frequency_to_fcw(carrier_hz)
        if (self.fcw_30m & 0xFFFFFFFC) == 0xFFFFFFFC:
            self.step_122 = (self.fcw_30m >> 2) & 0x3FFFFFFF
        else:
            self.step_122 = ((self.fcw_30m + 2) >> 2) & 0x3FFFFFFF
        self.tx_gain = tx_gain & 0xFF
        self.tx_mode = tx_mode & 0x03
        self.tx_enable = bool(tx_enable)
        self.cw_key = bool(cw_key)

        self.sin_rom, self.cos_rom = base_duc.load_nco_roms(common_dir)
        self.phase_acc = 0

        self.fir_i = base_duc.TxFirInterpolatorModel()
        self.fir_q = base_duc.TxFirInterpolatorModel()
        self.cic_i = base_duc.TxCicInterpolatorModel(self.rate_select)
        self.cic_q = base_duc.TxCicInterpolatorModel(self.rate_select)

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

    def _rf_sample(self, i_g: int, q_g: int, rf_active: bool) -> int:
        idx = (self.phase_acc >> 24) & 0xFF
        nco_sin = self.sin_rom[idx]
        nco_cos = self.cos_rom[idx]
        self.phase_acc = (self.phase_acc + self.step_122) & 0xFFFFFFFF

        rf_sum = i_g * nco_cos - q_g * nco_sin
        dac_round = (rf_sum + 16384) >> 15
        if dac_round > 127:
            dac_round = 127
        elif dac_round < -127:
            dac_round = -127
        return ((dac_round ^ 0x80) & 0xFF) if rf_active else 0x80

    def run_dac_samples(self, iq_samples_s24: Iterable[Tuple[int, int]]) -> List[int]:
        """Generate 122.88 MSPS 8-bit offset-binary DAC samples for baseband I/Q pairs."""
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
                        i_val, q_val = env << 7, 0
                    elif self.tx_mode == 2:
                        i_val, q_val = 32000, 0
                    else:
                        i_val, q_val = bb_i, bb_q

                    i_g = base_duc._sat_signed((i_val * self.tx_gain + 128) >> 8, 16)
                    q_g = base_duc._sat_signed((q_val * self.tx_gain + 128) >> 8, 16)
                    dac_out.append(self._rf_sample(i_g, q_g, rf_active))
                    dac_out.append(self._rf_sample(i_g, q_g, rf_active))
        return dac_out


def main() -> None:
    fc = 14_050_000
    f_bb = 1500.0
    rate = 48_000
    n_bb = 48
    scale = int(0.85 * ((1 << 23) - 1))
    iq_usb = [
        (
            int(scale * math.cos(2.0 * math.pi * f_bb * n / rate)),
            int(scale * math.sin(2.0 * math.pi * f_bb * n / rate)),
        )
        for n in range(n_bb)
    ]

    model_122 = TxDuc122mModel(sample_rate=rate, carrier_hz=fc, tx_gain=255, tx_mode=0)
    dac_122 = model_122.run_dac_samples(iq_usb)
    tail = dac_122[len(dac_122) // 3 :]

    p_usb = base_duc.dft_tone_db(tail, fc + f_bb, clock_hz=DAC_CLOCK_122M_HZ)
    p_lsb = base_duc.dft_tone_db(tail, fc - f_bb, clock_hz=DAC_CLOCK_122M_HZ)
    p_old_img = base_duc.dft_tone_db(tail, 30_720_000 - (fc + f_bb), clock_hz=DAC_CLOCK_122M_HZ)
    p_new_img = base_duc.dft_tone_db(tail, DAC_CLOCK_122M_HZ - (fc + f_bb), clock_hz=DAC_CLOCK_122M_HZ)
    print(f"122.88M USB (14.0515 MHz):      {p_usb:.2f} dBFS")
    print(f"122.88M LSB (14.0485 MHz):      {p_lsb:.2f} dBFS (supp: {p_usb - p_lsb:.2f} dB)")
    print(f"Old 30.72M img (16.6685 MHz):   {p_old_img:.2f} dBFS")
    print(f"First 122.88M Nyquist image:    {p_new_img:.2f} dBFS @ 108.8285 MHz")


if __name__ == "__main__":
    main()
