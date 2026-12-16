#!/usr/bin/env python3
"""Offline verification suite (stdlib-only) for Dev-iCE half-duplex RX/TX gateware & firmware."""

from __future__ import annotations

import ast
import math
import os
import re
import sys
import unittest

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "gateware", "half_duplex_tx"))

import tx_duc_122m_model as hdx  # noqa: E402


class TestDucDsp(unittest.TestCase):
    def test_fir_polyphase_dc_unity(self) -> None:
        h = hdx.COEFFS_Q2_14
        even_sum = h[0] + 2 * (h[2] + h[4] + h[6] + h[8])
        odd_sum = 2 * (h[1] + h[3] + h[5] + h[7] + h[9])
        self.assertEqual(even_sum, 16384)
        self.assertEqual(odd_sum, 16384)

    def test_fir_plus_cic3_passband_flatness_and_stopband(self) -> None:
        h = hdx.COEFFS_Q2_14
        taps = [h[i] / 32768.0 for i in range(9, 0, -1)] + [h[0] / 32768.0] + [
            h[i] / 32768.0 for i in range(1, 10)
        ]

        def combined_mag_db(f_over_fs: float) -> float:
            omega = math.pi * f_over_fs
            re_v = sum(c * math.cos(omega * (k - 9)) for k, c in enumerate(taps))
            im_v = sum(c * math.sin(omega * (k - 9)) for k, c in enumerate(taps))
            fir_mag = math.hypot(re_v, im_v)
            if abs(omega) < 1e-12:
                cic_mag = 1.0
            else:
                x = math.pi * f_over_fs / 2.0
                cic_mag = abs(math.sin(x) / x) ** 3
            return 20.0 * math.log10(max(fir_mag * cic_mag, 1e-12))

        dc_db = combined_mag_db(0.0)
        self.assertAlmostEqual(dc_db, 0.0, places=6)
        passband_pts = [combined_mag_db(0.35 * i / 35.0) for i in range(1, 36)]
        self.assertLessEqual(max(abs(v) for v in passband_pts), 0.08)
        stopband_pts = [combined_mag_db(0.65 + 0.35 * i / 35.0) for i in range(36)]
        self.assertLess(max(stopband_pts), -48.0)

    def test_rx_fir_plus_cic3_passband_flatness_and_stopband(self) -> None:
        rx_fir_path = os.path.join(REPO_ROOT, "gateware", "half_duplex_rx", "rx_fir_decimator.sv")
        with open(rx_fir_path, "r", encoding="utf-8") as fh:
            sv = fh.read()
        pairs = re.findall(r"H(\d+)\s*=\s*(-?)16'sd(\d+)", sv)
        coeffs = {int(idx): (-int(val) if sign == "-" else int(val)) for idx, sign, val in pairs}
        self.assertEqual(len(coeffs), 22)
        h = [coeffs[i] for i in range(22)]
        self.assertEqual(h[0] + 2 * sum(h[1:]), 32768)

        def combined_mag_db(f_over_fs: float) -> float:
            omega = math.pi * f_over_fs
            fir_mag = (h[0] + 2.0 * sum(h[k] * math.cos(k * omega) for k in range(1, 22))) / 32768.0
            if f_over_fs == 0.0:
                cic_mag = 1.0
            else:
                x = math.pi * f_over_fs / 2.0
                cic_mag = abs(math.sin(x) / x) ** 3
            return 20.0 * math.log10(max(abs(fir_mag * cic_mag), 1e-12))

        self.assertAlmostEqual(combined_mag_db(0.0), 0.0, places=6)
        passband_pts = [combined_mag_db(0.43 * i / 86.0) for i in range(1, 87)]
        self.assertLessEqual(max(abs(v) for v in passband_pts), 0.05)
        self.assertGreater(combined_mag_db(0.45), -0.5)
        stopband_pts = [combined_mag_db(0.57 + 0.43 * i / 86.0) for i in range(87)]
        self.assertLess(max(stopband_pts), -50.0)

    def _run_sideband_check(self, rate: int, lsb: bool, nco_p: int = 8) -> float:
        fc = 7_074_000
        f_bb = 1500.0
        n_bb = 48 if rate == 48_000 else 96
        scale = int(0.85 * ((1 << 23) - 1))
        iq = []
        sign = -1.0 if lsb else 1.0
        for n in range(n_bb):
            ang = 2.0 * math.pi * f_bb * n / rate
            iq.append((int(scale * math.cos(ang)), int(sign * scale * math.sin(ang))))
        model = hdx.TxDuc122mModel(sample_rate=rate, carrier_hz=fc, tx_gain=255, nco_p=nco_p)
        dac = model.run_dac_samples(iq)
        self.assertEqual(len(dac), n_bb * (hdx.DAC_CLOCK_122M_HZ // rate))
        tail = dac[len(dac) // 3 :]
        p_usb = hdx.dft_tone_db(tail, fc + f_bb, clock_hz=hdx.DAC_CLOCK_122M_HZ)
        p_lsb = hdx.dft_tone_db(tail, fc - f_bb, clock_hz=hdx.DAC_CLOCK_122M_HZ)
        if lsb:
            supp = p_lsb - p_usb
            self.assertGreater(p_lsb, -6.0)
        else:
            supp = p_usb - p_lsb
            self.assertGreater(p_usb, -6.0)
        self.assertGreater(supp, 55.0)
        return p_lsb if lsb else p_usb

    def test_usb_and_lsb_48khz_and_96khz_parity(self) -> None:
        for nco_p in (8, 10):
            p48_usb = self._run_sideband_check(48_000, lsb=False, nco_p=nco_p)
            p48_lsb = self._run_sideband_check(48_000, lsb=True, nco_p=nco_p)
            p96_usb = self._run_sideband_check(96_000, lsb=False, nco_p=nco_p)
            p96_lsb = self._run_sideband_check(96_000, lsb=True, nco_p=nco_p)
            self.assertLess(abs(p48_usb - p96_usb), 0.25)
            self.assertLess(abs(p48_lsb - p96_lsb), 0.25)

    def test_idle_clamp_tone_and_cw_ramp(self) -> None:
        for nco_p in (8, 10):
            idle = hdx.TxDuc122mModel(tx_enable=False, tx_gain=255, nco_p=nco_p)
            dac_idle = idle.run_dac_samples([(5_000_000, -5_000_000)] * 4)
            self.assertEqual(set(dac_idle), {0x80})

            tone = hdx.TxDuc122mModel(carrier_hz=14_050_000, tx_mode=2, tx_enable=True, tx_gain=255, nco_p=nco_p)
            dac_tone = tone.run_dac_samples([(0, 0)] * 16)
            self.assertEqual(min(dac_tone), 0x01)
            self.assertEqual(max(dac_tone), 0xFF)
            self.assertGreater(hdx.dft_tone_db(dac_tone, 14_050_000, clock_hz=hdx.DAC_CLOCK_122M_HZ), -0.5)

            cw = hdx.TxDuc122mModel(carrier_hz=7_000_000, tx_mode=1, tx_enable=True, cw_key=False, nco_p=nco_p)
            self.assertEqual(set(cw.run_dac_samples([(0, 0)] * 4)), {0x80})
            cw.cw_key = True
            dac_down = cw.run_dac_samples([(0, 0)] * 150)
            head_span = max(abs(b - 128) for b in dac_down[:2000])
            tail_span = max(abs(b - 128) for b in dac_down[-8192:])
            self.assertLess(head_span, 20)
            self.assertEqual(tail_span, 127)

    def test_122m_half_duplex_20m_image_elimination(self) -> None:
        fc = 14_050_000
        f_bb = 1500.0
        for nco_p in (8, 10):
            for rate in (48_000, 96_000):
                n_bb = 48 if rate == 48_000 else 96
                scale = int(0.85 * ((1 << 23) - 1))
                iq = [
                    (
                        int(scale * math.cos(2.0 * math.pi * f_bb * n / rate)),
                        int(scale * math.sin(2.0 * math.pi * f_bb * n / rate)),
                    )
                    for n in range(n_bb)
                ]
                model = hdx.TxDuc122mModel(sample_rate=rate, carrier_hz=fc, tx_gain=255, nco_p=nco_p)
                dac = model.run_dac_samples(iq)
                self.assertEqual(len(dac), n_bb * (hdx.DAC_CLOCK_122M_HZ // rate))
                tail = dac[len(dac) // 3 :]

                p_usb = hdx.dft_tone_db(tail, fc + f_bb, clock_hz=hdx.DAC_CLOCK_122M_HZ)
                p_lsb = hdx.dft_tone_db(tail, fc - f_bb, clock_hz=hdx.DAC_CLOCK_122M_HZ)
                p_old_img = hdx.dft_tone_db(
                    tail, 30_720_000 - (fc + f_bb), clock_hz=hdx.DAC_CLOCK_122M_HZ
                )
                self.assertGreater(p_usb, -3.0)
                self.assertGreater(p_usb - p_lsb, 55.0)
                self.assertLess(p_old_img, -55.0)


class TestFirmwareGatewareConsistency(unittest.TestCase):
    def test_uac1_config_total_len(self) -> None:
        cfg_path = os.path.join(REPO_ROOT, "firmware", "tusb_config.h")
        desc_path = os.path.join(REPO_ROOT, "firmware", "usb_descriptors.c")
        with open(cfg_path, "r", encoding="utf-8") as fh:
            cfg = fh.read()
        with open(desc_path, "r", encoding="utf-8") as fh:
            desc = fh.read()

        m = re.search(r"#define\s+CONFIG_TOTAL_LEN\s+(\d+)", cfg)
        self.assertIsNotNone(m)
        config_total_len = int(m.group(1))

        tud_config_desc_len = 9
        tud_cdc_desc_len = 66
        tud_dfu_desc_len = 18
        audio_cs_ac_len = 12 + 13 + 9 + 12 + 13 + 9
        audio_cap_alt_len = 9 + 7 + 11 + 9 + 7
        audio_play_alt_len = 9 + 7 + 11 + 9 + 7 + 9
        audio_block_len = (
            8 + 9 + 10 + audio_cs_ac_len + 9 + 2 * audio_cap_alt_len + 9 + 2 * audio_play_alt_len
        )
        expected_total = tud_config_desc_len + tud_cdc_desc_len + audio_block_len + tud_dfu_desc_len

        self.assertEqual(expected_total, 396)
        self.assertEqual(config_total_len, expected_total)
        self.assertIn("TUD_AUDIO10_DESC_STD_AS_ISO_SYNC_EP(EPNUM_AUDIO_FB, 0x04)", desc)
        self.assertIn("CFG_TUD_AUDIO_ENABLE_FEEDBACK_EP 1", cfg)
        self.assertIn("CFG_TUD_AUDIO_FUNC_1_EP_IN_SZ_MAX 388", cfg)
        self.assertIn("CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX 388", cfg)
        self.assertIn("CFG_TUD_AUDIO_FUNC_1_EP_IN_SW_BUF_SZ 3104", cfg)
        self.assertIn("CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ 3104", cfg)
        self.assertEqual(desc.count("11, TUSB_DESC_CS_INTERFACE, 0x02, 0x01, 2, 2, 16, 1"), 4)
        self.assertEqual(desc.count("196, 0x01,"), 2)
        self.assertEqual(desc.count("388, 0x01,"), 2)

    def test_spi_protocol_opcode_parity(self) -> None:
        hdr_path = os.path.join(REPO_ROOT, "firmware", "ddc_protocol.h")
        sv_path = os.path.join(REPO_ROOT, "gateware", "common", "spi_cmd_parser.sv")
        with open(hdr_path, "r", encoding="utf-8") as fh:
            hdr = fh.read()
        with open(sv_path, "r", encoding="utf-8") as fh:
            sv = fh.read()

        self.assertIn("DDC_FPGA_CMD_SET_TX_CTRL = 0x05", hdr)
        self.assertIn("DDC_FPGA_CMD_SET_TX_GAIN = 0x06", hdr)
        self.assertIn("DDC_FPGA_CMD_SET_TX_FREQUENCY = 0x07", hdr)
        self.assertIn("CMD_SET_TX_CTRL = 8'h05", sv)
        self.assertIn("CMD_SET_TX_GAIN = 8'h06", sv)
        self.assertIn("CMD_SET_TX_FREQUENCY = 8'h07", sv)

    def test_hdx_firmware_and_gateware_parity(self) -> None:
        fw_path = os.path.join(REPO_ROOT, "firmware", "main.c")
        build_sh_path = os.path.join(REPO_ROOT, "firmware", "build.sh")
        cmake_path = os.path.join(REPO_ROOT, "firmware", "CMakeLists.txt")
        bin2hdr_path = os.path.join(REPO_ROOT, "firmware", "tools", "bin2header.py")
        gateware_sh_path = os.path.join(REPO_ROOT, "gateware", "build_gateware.sh")
        flash_test_path = os.path.join(REPO_ROOT, "tests", "build_flash_test.sh")

        with open(fw_path, "r", encoding="utf-8") as fh:
            fw = fh.read()
        with open(build_sh_path, "r", encoding="utf-8") as fh:
            build_sh = fh.read()
        with open(cmake_path, "r", encoding="utf-8") as fh:
            cmake = fh.read()
        with open(bin2hdr_path, "r", encoding="utf-8") as fh:
            bin2hdr = fh.read()
        with open(gateware_sh_path, "r", encoding="utf-8") as fh:
            gateware_sh = fh.read()
        with open(flash_test_path, "r", encoding="utf-8") as fh:
            flash_test = fh.read()

        for token in (
            "DDC_OP_MODE_SIMPLEX",
            "DDC_OP_MODE_PURESIGNAL",
            "DDC_OP_MODE_FDX",
            "OPMODE,",
            "watchdog_enable(",
            "watchdog_update()",
            "tud_mounted()",
            "schedule_reboot(",
            "wdog=%d",
            "static ddc_op_mode_t op_mode = DDC_OP_MODE_SIMPLEX;",
            "#define DDC_DEFAULT_TX_TIMEOUT_MS 0u",
            "configure_stored_fpga_with_retry(",
            "tx_to=%lu",
            "rx_crc=%08lx",
        ):
            self.assertIn(token, fw)

        self.assertIn('DAC_DDR_122M="${DAC_DDR_122M:-1}"', build_sh)
        self.assertIn('TX_TARGET_BIN="ddc_sdr_tx_122m.bin"', build_sh)
        self.assertIn('TX_TARGET_BIN="ddc_sdr_tx_61m.bin"', build_sh)
        self.assertIn('if [ -f "${GATEWARE_BUILD_DIR}/ddc_sdr_rx.bin" ]; then', build_sh)
        self.assertIn('synth_rx', build_sh)
        self.assertIn('/tmp/toolchains/cmake/bin', build_sh)
        self.assertIn('/tmp/toolchains/picotool/picotool', build_sh)
        self.assertIn('/tmp/toolchains/tinyusb', build_sh)
        self.assertIn("main.c.o*", build_sh)
        self.assertIn("PICO_W_FLASH_LIMIT_BYTES=2097152", build_sh)

        self.assertIn('set(DDC_FIRMWARE_NAME "ddc_sdr_122m"', cmake)
        self.assertIn('set(_fpga_default_image_init "RX")', cmake)
        self.assertIn('if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../gateware/build/ddc_sdr_rx.bin")', cmake)
        self.assertIn('if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../gateware/build/ddc_sdr_tx_122m.bin")', cmake)
        self.assertIn("_CRC32 0x", bin2hdr)

        self.assertIn('DAC_DDR_122M="${DAC_DDR_122M:-1}"', gateware_sh)
        self.assertIn('run_rx_synth', gateware_sh)
        self.assertIn('run_rx_sim', gateware_sh)
        self.assertIn('BITSTREAM_NAME="ddc_sdr_tx_122m"', gateware_sh)
        self.assertIn('BITSTREAM_NAME="ddc_sdr_tx_61m"', gateware_sh)
        self.assertLess(
            gateware_sh.index('run_rx_synth "${RX_FOUND_DIR}"'),
            gateware_sh.index('build_image_opts "${BITSTREAM_NAME}"'),
        )

        self.assertIn('DAC_DDR_122M="${DAC_DDR_122M:-1}"', flash_test)

    def test_python_ast_validity(self) -> None:
        for root, dirs, files in os.walk(REPO_ROOT):
            dirs[:] = [d for d in dirs if d not in ("node_modules", ".git", "dist", "build")]
            for name in files:
                if name.endswith(".py"):
                    path = os.path.join(root, name)
                    with open(path, "r", encoding="utf-8") as fh:
                        ast.parse(fh.read(), filename=path)


if __name__ == "__main__":
    unittest.main(verbosity=2)
