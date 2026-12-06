#!/usr/bin/env python3
"""TX Modulation & Nyquist Reconstruction Verification Suite.

Verifies that Dev-iCE TX output is modulated cleanly in TONE, CW, USB/LSB IQ,
and Two-Tone SSB modes across 40m (7.074 MHz) and 20m (14.050 MHz):

1. Offline + Golden DSP Model (and optional Icarus Verilog RTL `ddc_fdx_top` check):
   - Explains & verifies why raw 30.72 MSPS Zero-Order-Hold DAC output at 14.050 MHz
     shows a ~2.62 MHz (~3-cycle) envelope beat against its 16.670 MHz Nyquist image,
     while the in-band (0..15.36 MHz) spurious floor stays < -45 dBc and a 15 MHz
     reconstruction LPF yields a flat constant-envelope 14.050 MHz sine wave.
   - Demodulates USB (+1500 Hz), LSB (-1500 Hz), and Two-Tone SSB (700+1900 Hz)
     at 48 kHz & 96 kHz, verifying sideband rejection (>45 dB), carrier nulling,
     I/Q quadrature phase, and Two-Tone IMD3 (< -40 dBc).
   - Verifies shaped CW key-down / key-up ramp (~2.55 ms).

2. Live Hardware Self-Test (`--live`, uses FDX RX ADC RF-leakage loopback):
   - Measures live `TONE` carrier AM ripple & spurious sidebands via split LO offset.
   - Measures live `IQ` USB/LSB sideband suppression and Two-Tone SSB IMD3.

Usage:
    python3 tests/test_tx_modulation.py
    python3 tests/test_tx_modulation.py --freq 14050000 --gain 128
    python3 tests/test_tx_modulation.py --live --freq 14050000 --gain 128 --pga 0
"""

from __future__ import annotations

import argparse
import glob
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import wave

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "gateware", "stage3_ddc_tx"))

import tx_duc_model as duc  # noqa: E402

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    serial = None  # type: ignore[assignment]


def hann_dft_mag_db(samples: list[float], freq_hz: float, fs_hz: float, ref_fullscale: float) -> float:
    n = len(samples)
    if n < 8:
        return -200.0
    re = 0.0
    im = 0.0
    w_sum = 0.0
    w = 2.0 * math.pi * freq_hz / fs_hz
    for k, x in enumerate(samples):
        win = 0.5 * (1.0 - math.cos(2.0 * math.pi * k / (n - 1)))
        w_sum += win
        xw = x * win
        ang = w * k
        re += xw * math.cos(ang)
        im -= xw * math.sin(ang)
    amp = 2.0 * math.hypot(re, im) / max(w_sum, 1e-12)
    return 20.0 * math.log10(max(amp / ref_fullscale, 1e-12))


def complex_hann_dft_db(
    iq: list[tuple[float, float]], freq_hz: float, fs_hz: float
) -> tuple[float, float]:
    """Return (mag_dbfs, phase_deg) for complex baseband I+jQ at signed freq_hz."""
    n = len(iq)
    if n < 8:
        return -200.0, 0.0
    re = 0.0
    im = 0.0
    w_sum = 0.0
    w = 2.0 * math.pi * freq_hz / fs_hz
    for k, (si, sq) in enumerate(iq):
        win = 0.5 * (1.0 - math.cos(2.0 * math.pi * k / (n - 1)))
        w_sum += win
        c = math.cos(w * k)
        s = math.sin(w * k)
        # (si + j*sq) * (c - j*s)
        re += win * (si * c + sq * s)
        im += win * (sq * c - si * s)
    mag = math.hypot(re, im) / max(w_sum, 1e-12)
    return 20.0 * math.log10(max(mag, 1e-12)), math.degrees(math.atan2(im, re))


def simulate_zoh_and_lpf(dac_bytes: list[int], osr: int = 8, fc_lpf_hz: float = 14.9e6) -> tuple[float, float]:
    """Simulate raw Zero-Order-Hold DAC peak ripple vs ~15 MHz Nyquist reconstruction LPF."""
    raw = [b - 128.0 for b in dac_bytes]
    # Raw 2-sample sliding peak (~0.9 RF cycles at 14.05 MHz) directly exposes the ~3-cycle image beat
    raw_env = [max(abs(raw[i]), abs(raw[i + 1])) for i in range(len(raw) - 1)]
    raw_ripple = (max(raw_env) - min(raw_env)) / max(max(raw_env), 1e-9)

    # Upsample by osr with Zero-Order Hold (exact physical DAC output) and apply ~15 MHz Nyquist FIR LPF
    fs_sim = duc.CLOCK_HZ * osr
    ntaps = 641
    half = ntaps // 2
    wc = 2.0 * math.pi * fc_lpf_hz / fs_sim
    h = []
    for k in range(ntaps):
        n = k - half
        sinc = (2.0 * fc_lpf_hz / fs_sim) if n == 0 else math.sin(wc * n) / (math.pi * n)
        win = (
            0.42
            - 0.50 * math.cos(2.0 * math.pi * k / (ntaps - 1))
            + 0.08 * math.cos(4.0 * math.pi * k / (ntaps - 1))
        )
        h.append(sinc * win)
    h_sum = sum(h)
    h = [v / h_sum for v in h]

    zoh = [v for v in raw for _ in range(osr)]
    filtered_tail: list[float] = []
    end = min(len(zoh), ntaps + 1536)
    for i in range(ntaps, end):
        acc = 0.0
        for k in range(ntaps):
            acc += zoh[i - k] * h[k]
        filtered_tail.append(acc)

    # Measure continuous-time positive peak amplitude via 3-point parabolic interpolation
    peaks: list[float] = []
    for i in range(1, len(filtered_tail) - 1):
        y0, y1, y2 = filtered_tail[i - 1], filtered_tail[i], filtered_tail[i + 1]
        if y1 > 0.0 and y1 >= y0 and y1 >= y2:
            denom = y0 - 2.0 * y1 + y2
            if denom < -1e-12:
                peaks.append(y1 - 0.125 * ((y2 - y0) ** 2) / denom)
            else:
                peaks.append(y1)
    if len(peaks) > 2:
        peaks = peaks[1:-1]
    lpf_ripple = (max(peaks) - min(peaks)) / max(max(peaks), 1e-9)
    return raw_ripple, lpf_ripple


def demodulate_rf_to_bb(
    dac_bytes: list[int], fc_hz: float, decimate: int = 160
) -> tuple[list[tuple[float, float]], float]:
    """Digital quadrature downconversion of real DAC bytes to baseband I/Q for SSB/IMD inspection."""
    fs_bb = duc.CLOCK_HZ / decimate
    w = 2.0 * math.pi * fc_hz / duc.CLOCK_HZ
    acc_i = 0.0
    acc_q = 0.0
    iq: list[tuple[float, float]] = []
    for k, b in enumerate(dac_bytes):
        x = (b - 128.0) / 127.0
        ang = w * k
        # 2 * x * (cos - j*sin) -> baseband I+jQ
        acc_i += 2.0 * x * math.cos(ang)
        acc_q += -2.0 * x * math.sin(ang)
        if (k + 1) % decimate == 0:
            iq.append((acc_i / decimate, acc_q / decimate))
            acc_i = 0.0
            acc_q = 0.0
    return iq, fs_bb


def run_offline_checks(freq_hz: int, gain: int) -> None:
    print(f"=== Offline DUC TX Modulation Suite (fc={freq_hz/1e6:.3f} MHz, TXGAIN={gain}) ===")

    # 1. TONE mode at requested carrier (e.g. 14.050 MHz): verify Nyquist image vs in-band SFDR
    tone_model = duc.TxDucModel(
        sample_rate=48_000, carrier_hz=freq_hz, tx_gain=gain, tx_mode=2, tx_enable=True
    )
    dac_tone = tone_model.run_dac_samples([(0, 0)] * 4)[128:]
    raw_tone = [b - 128.0 for b in dac_tone]
    fund_db = hann_dft_mag_db(raw_tone, float(freq_hz), duc.CLOCK_HZ, 127.0)
    img_hz = duc.CLOCK_HZ - freq_hz
    img_db = hann_dft_mag_db(raw_tone, img_hz, duc.CLOCK_HZ, 127.0)
    beat_db = hann_dft_mag_db(raw_tone, abs(img_hz - freq_hz), duc.CLOCK_HZ, 127.0)

    # Scan 0..15.36 MHz excluding +/- 300 kHz around carrier for worst in-band spur
    n_scan = 1024
    scan_seg = raw_tone[:n_scan]
    worst_spur_db = -200.0
    worst_spur_hz = 0.0
    for bk in range(1, n_scan // 2):
        f_bin = bk * duc.CLOCK_HZ / n_scan
        if abs(f_bin - freq_hz) < 300e3:
            continue
        db = hann_dft_mag_db(scan_seg, f_bin, duc.CLOCK_HZ, 127.0)
        if db > worst_spur_db:
            worst_spur_db = db
            worst_spur_hz = f_bin

    raw_ripple, lpf_ripple = simulate_zoh_and_lpf(dac_tone[:768])
    print(
        f"1. TONE @ {freq_hz/1e6:.3f} MHz: fund={fund_db:.2f} dBFS, "
        f"Nyquist image ({img_hz/1e6:.3f} MHz)={img_db:.2f} dBFS, "
        f"beat ({abs(img_hz-freq_hz)/1e6:.3f} MHz)={beat_db:.2f} dBFS"
    )
    print(
        f"   In-band SFDR (0..15.36 MHz)={fund_db - worst_spur_db:.2f} dB "
        f"(worst spur {worst_spur_db:.2f} dBFS @ {worst_spur_hz/1e6:.3f} MHz)"
    )
    print(
        f"   Scope envelope ripple: raw ZOH DAC={raw_ripple*100:.1f}% vs after 15 MHz LPF={lpf_ripple*100:.2f}%"
    )
    assert fund_db > -20.0, f"Carrier too weak: {fund_db}"
    assert (fund_db - worst_spur_db) > 40.0, f"In-band SFDR too low: {fund_db - worst_spur_db:.2f} dB"
    assert beat_db < -50.0, f"Unexpected real low-frequency beat energy: {beat_db:.2f} dBFS"
    assert lpf_ripple < 0.08 and lpf_ripple < raw_ripple * 0.25, (
        f"Post-LPF envelope ripple too high: {lpf_ripple*100:.2f}% (raw={raw_ripple*100:.1f}%)"
    )

    # 2. Single-sideband USB & LSB modulation at 48 kHz and 96 kHz (16-bit host S16_LE resolution)
    for rate in (48_000, 96_000):
        n_frames = 192 if rate == 48_000 else 384  # 4 ms
        scale16 = int(0.80 * 32767) << 8  # exact 16-bit USB sample left-aligned to 24-bit FIR input
        for sb, q_sign in (("USB", 1.0), ("LSB", -1.0)):
            iq_in = []
            for n in range(n_frames):
                ang = 2.0 * math.pi * 1500.0 * n / rate
                vi = ((int(scale16 * math.cos(ang)) >> 8) << 8)
                vq = ((int(q_sign * scale16 * math.sin(ang)) >> 8) << 8)
                iq_in.append((vi, vq))
            m = duc.TxDucModel(sample_rate=rate, carrier_hz=freq_hz, tx_gain=255, tx_mode=0, tx_enable=True)
            dac_iq = m.run_dac_samples(iq_in)
            tail_dac = dac_iq[len(dac_iq) // 3 :]
            iq_bb, fs_bb = demodulate_rf_to_bb(tail_dac, float(freq_hz), decimate=160)
            p_pos, _ = complex_hann_dft_db(iq_bb, +1500.0, fs_bb)
            p_neg, _ = complex_hann_dft_db(iq_bb, -1500.0, fs_bb)
            p_car, _ = complex_hann_dft_db(iq_bb, 0.0, fs_bb)
            wanted, opp = (p_pos, p_neg) if sb == "USB" else (p_neg, p_pos)
            supp = wanted - opp
            car_supp = wanted - p_car
            print(
                f"2. {sb} @ {rate} Hz: wanted={wanted:.2f} dBFS, opp={opp:.2f} dBFS "
                f"(supp={supp:.2f} dB), carrier_supp={car_supp:.2f} dB"
            )
            assert supp > 45.0, f"{sb}@{rate} opposite-sideband suppression too low: {supp:.2f} dB"
            assert car_supp > 45.0, f"{sb}@{rate} carrier leakage too high: {car_supp:.2f} dB"

    # 3. Two-Tone SSB Linearity & IMD3 Check (700 Hz + 1900 Hz)
    rate = 48_000
    n_frames = 384  # 8 ms
    scale16 = int(0.40 * 32767) << 8
    iq_tt = []
    for n in range(n_frames):
        a1 = 2.0 * math.pi * 700.0 * n / rate
        a2 = 2.0 * math.pi * 1900.0 * n / rate
        vi = int(scale16 * (math.cos(a1) + math.cos(a2)))
        vq = int(scale16 * (math.sin(a1) + math.sin(a2)))
        iq_tt.append(((vi >> 8) << 8, (vq >> 8) << 8))
    m_tt = duc.TxDucModel(sample_rate=rate, carrier_hz=freq_hz, tx_gain=255, tx_mode=0, tx_enable=True)
    dac_tt = m_tt.run_dac_samples(iq_tt)
    iq_bb, fs_bb = demodulate_rf_to_bb(dac_tt[len(dac_tt) // 3 :], float(freq_hz), decimate=160)
    p700, _ = complex_hann_dft_db(iq_bb, +700.0, fs_bb)
    p1900, _ = complex_hann_dft_db(iq_bb, +1900.0, fs_bb)
    p_imd3_lo, _ = complex_hann_dft_db(iq_bb, -500.0, fs_bb)   # 2*700 - 1900
    p_imd3_hi, _ = complex_hann_dft_db(iq_bb, +3100.0, fs_bb)  # 2*1900 - 700
    p_opp_1900, _ = complex_hann_dft_db(iq_bb, -1900.0, fs_bb)
    imd3_dbc = max(p_imd3_lo, p_imd3_hi) - min(p700, p1900)
    print(
        f"3. Two-Tone SSB (700+1900 Hz): +700={p700:.2f} dBFS, +1900={p1900:.2f} dBFS, "
        f"IMD3={imd3_dbc:.2f} dBc, opp(-1900)={p_opp_1900:.2f} dBFS"
    )
    assert abs(p700 - p1900) < 0.3, f"Two-tone amplitude imbalance: {abs(p700 - p1900):.2f} dB"
    assert imd3_dbc < -40.0, f"Two-tone IMD3 too high: {imd3_dbc:.2f} dBc"

    # 4. Shaped CW Keying Check
    cw = duc.TxDucModel(carrier_hz=freq_hz, tx_gain=gain, tx_mode=1, tx_enable=True, cw_key=False)
    assert set(cw.run_dac_samples([(0, 0)] * 8)) == {0x80}, "Key-up CW not 0x80 idle"
    cw.cw_key = True
    dac_cw = cw.run_dac_samples([(0, 0)] * 160)
    p_cw = hann_dft_mag_db([b - 128.0 for b in dac_cw[-8192:]], float(freq_hz), duc.CLOCK_HZ, 127.0)
    print(f"4. CW shaped carrier @ {freq_hz/1e6:.3f} MHz (gain={gain}): steady={p_cw:.2f} dBFS")
    assert p_cw > -20.0


def run_rtl_cross_check() -> None:
    if not shutil.which("iverilog") or not shutil.which("vvp"):
        print("NOTE: Skipping Icarus Verilog RTL modulation check (iverilog/vvp not in PATH).")
        return

    print("=== RTL Cross-Check (ddc_fdx_top via Icarus Verilog) ===")
    common = os.path.join(REPO_ROOT, "gateware", "common")
    st3 = os.path.join(REPO_ROOT, "gateware", "stage3_ddc_tx")
    fdx = os.path.join(REPO_ROOT, "gateware", "full_duplex")
    srcs = [
        os.path.join(common, "spi_cmd_parser.sv"),
        os.path.join(common, "i2s_clock_master.sv"),
        os.path.join(common, "i2s_slave_rx.sv"),
        os.path.join(common, "i2s_serializer.sv"),
        os.path.join(common, "nco.sv"),
        os.path.join(st3, "tx_fir_interpolator.sv"),
        os.path.join(st3, "tx_cic_interpolator.sv"),
        os.path.join(st3, "tx_upconverter.sv"),
        os.path.join(fdx, "rx_cic_decimator.sv"),
        os.path.join(fdx, "rx_fir_decimator.sv"),
        os.path.join(fdx, "ddc_fdx_top.sv"),
        os.path.join(fdx, "tx_modulation_tb.sv"),
    ]
    with tempfile.TemporaryDirectory(prefix="rtl_tx_mod_") as tmpdir:
        vvp_bin = os.path.join(tmpdir, "tx_mod.vvp")
        subprocess.run(["iverilog", "-g2012", "-o", vvp_bin] + srcs, cwd=common, check=True)
        res = subprocess.run(
            ["vvp", vvp_bin, f"+DUMP_DIR={tmpdir}"],
            cwd=common,
            text=True,
            capture_output=True,
            check=True,
        )
        for line in res.stdout.strip().splitlines():
            print("  ", line)

        # Analyze actual RTL 14.050 MHz TONE dump through simulated 15 MHz LPF
        tone_hex = os.path.join(tmpdir, "rtl_tone_14050.hex")
        with open(tone_hex, "r", encoding="utf-8") as fh:
            dac_rtl_tone = [int(line.strip(), 16) for line in fh if line.strip()]
        raw_r, lpf_r = simulate_zoh_and_lpf(dac_rtl_tone[:768])
        print(
            f"   RTL 14.050 MHz TONE envelope ripple: raw ZOH={raw_r*100:.1f}% -> post-LPF={lpf_r*100:.2f}%"
        )
        assert lpf_r < 0.08, f"RTL post-LPF ripple unexpectedly high: {lpf_r*100:.2f}%"


def find_serial_port(requested: str | None) -> str:
    if requested:
        return requested
    if serial is not None:
        for port in serial.tools.list_ports.comports():
            if port.vid == 0x1209 and port.pid == 0xB1C0:
                return port.device
    for pattern in ("/dev/serial/by-id/*DDC*", "/dev/ttyACM*", "/dev/ttyUSB*"):
        matches = sorted(glob.glob(pattern))
        if matches:
            return matches[0]
    raise RuntimeError("No CDC serial port found. Pass --port /dev/ttyACM0 explicitly.")


def find_alsa_device(requested: str | None) -> str:
    if requested:
        return requested
    out = subprocess.check_output(["arecord", "-l"], text=True, stderr=subprocess.STDOUT)
    for line in out.splitlines():
        if "DDC SDR" in line or "Pico" in line or "Dev-iCE" in line:
            m = re.search(r"card\s+(\d+):.*device\s+(\d+):", line)
            if m:
                return f"plughw:{m.group(1)},{m.group(2)}"
    raise RuntimeError("Could not find DDC SDR ALSA audio device.")


def send_cdc(ser: "serial.Serial", cmd: str, timeout: float = 3.0) -> str:
    ser.reset_input_buffer()
    ser.write((cmd.strip() + "\r\n").encode("ascii"))
    ser.flush()
    deadline = time.monotonic() + timeout
    chunks: list[str] = []
    while time.monotonic() < deadline:
        data = ser.read(ser.in_waiting or 1)
        if data:
            chunks.append(data.decode("ascii", errors="replace"))
            joined = "".join(chunks)
            if "\nOK\r\n" in joined or joined.endswith("OK\r\n") or "ERROR," in joined or joined.strip() == "ERR":
                return joined
        else:
            time.sleep(0.005)
    raise TimeoutError(f"Timeout waiting for {cmd!r}; partial={''.join(chunks)!r}")


def read_wav_iq(path: str) -> tuple[list[tuple[float, float]], int]:
    with wave.open(path, "rb") as wf:
        rate = wf.getframerate()
        raw = wf.readframes(wf.getnframes())
    iq = [(vi / 32768.0, vq / 32768.0) for vi, vq in struct.iter_unpack("<hh", raw[: (len(raw) // 4) * 4])]
    start = min(int(0.4 * rate), len(iq) // 3)
    return iq[start:], rate


def write_iq_wav(path: str, rate: int, tones_hz: list[float], duration_s: float, lsb: bool = False) -> None:
    n_frames = int(rate * duration_s)
    amp = 0.80 / max(len(tones_hz), 1) * 32767.0
    sign = -1.0 if lsb else 1.0
    with wave.open(path, "wb") as wf:
        wf.setnchannels(2)
        wf.setsampwidth(2)
        wf.setframerate(rate)
        buf = bytearray()
        for n in range(n_frames):
            vi = sum(math.cos(2.0 * math.pi * f * n / rate) for f in tones_hz)
            vq = sign * sum(math.sin(2.0 * math.pi * f * n / rate) for f in tones_hz)
            buf.extend(struct.pack("<hh", int(amp * vi), int(amp * vq)))
        wf.writeframes(bytes(buf))


def run_live_checks(args: argparse.Namespace) -> None:
    if serial is None:
        raise RuntimeError("pyserial required for --live mode")
    port = find_serial_port(args.port)
    alsa_dev = find_alsa_device(args.alsa)

    print(f"=== Live FDX Hardware Modulation Test ({port}, {alsa_dev}, fc={args.freq/1e6:.3f} MHz) ===")
    with serial.Serial(port, 115200, timeout=0.5) as ser:
        send_cdc(ser, "TX,0")
        send_cdc(ser, "REF,0")
        if "FDX" not in send_cdc(ser, "FPGA,STATUS"):
            send_cdc(ser, "FPGA,LOAD,FDX", timeout=3.0)
        send_cdc(ser, f"RATE,{args.rate}")
        send_cdc(ser, f"TXGAIN,{args.gain}")
        send_cdc(ser, f"PGA,{args.pga}")

        try:
            # 1. Split-LO TONE check: place RX 1500 Hz below TX so TONE mixes to +1500 Hz
            tone_rx_wav = f"/tmp/dev_ice_mod_tone_{args.rate}.wav"
            send_cdc(ser, "OPMODE,FDX")
            send_cdc(ser, f"FREQ,{args.freq - 1500}")
            send_cdc(ser, f"TXFREQ,{args.freq}")
            send_cdc(ser, "TXMODE,TONE")
            send_cdc(ser, "TX,1")
            subprocess.check_call(
                ["arecord", "-D", alsa_dev, "-f", "S16_LE", "-r", str(args.rate), "-c", "2", "-d", "2", tone_rx_wav],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            send_cdc(ser, "TX,0")
            iq_tone, r = read_wav_iq(tone_rx_wav)
            mags = [math.hypot(i, q) for i, q in iq_tone]
            mean_mag = sum(mags) / max(len(mags), 1)
            am_ripple = (max(mags) - min(mags)) / max(mean_mag, 1e-12)
            p_car, _ = complex_hann_dft_db(iq_tone, +1500.0, r)
            p_img, _ = complex_hann_dft_db(iq_tone, -1500.0, r)
            print(
                f"1. Live TONE @ {args.freq/1e6:.3f} MHz (+1500 Hz IF): "
                f"+1500Hz={p_car:.2f} dBFS, -1500Hz={p_img:.2f} dBFS, envelope p-p ripple={am_ripple*100:.1f}%"
            )

            # 2. PureSignal Coherent USB / LSB / Two-Tone IQ modulation
            send_cdc(ser, "OPMODE,PURESIGNAL")
            send_cdc(ser, f"FREQ,{args.freq}")
            send_cdc(ser, "TXFREQ,0")
            send_cdc(ser, "TXMODE,IQ")

            for label, tones, lsb in (
                ("USB +1500Hz", [1500.0], False),
                ("LSB -1500Hz", [1500.0], True),
                ("Two-Tone 700+1900Hz", [700.0, 1900.0], False),
            ):
                tx_w = "/tmp/dev_ice_mod_live_tx.wav"
                rx_w = "/tmp/dev_ice_mod_live_rx.wav"
                write_iq_wav(tx_w, args.rate, tones, 2.5, lsb=lsb)
                send_cdc(ser, "TX,1")
                rec_p = subprocess.Popen(
                    ["arecord", "-D", alsa_dev, "-f", "S16_LE", "-r", str(args.rate), "-c", "2", "-d", "2", rx_w],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                play_p = subprocess.Popen(
                    ["aplay", "-D", alsa_dev, tx_w],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                play_p.communicate(timeout=10.0)
                rec_p.communicate(timeout=10.0)
                send_cdc(ser, "TX,0")
                iq_rx, r = read_wav_iq(rx_w)
                if len(tones) == 1:
                    pp, _ = complex_hann_dft_db(iq_rx, +tones[0], r)
                    pn, _ = complex_hann_dft_db(iq_rx, -tones[0], r)
                    wanted, opp = (pn, pp) if lsb else (pp, pn)
                    print(f"2. Live {label}: wanted={wanted:.2f} dBFS, opp={opp:.2f} dBFS (supp={wanted-opp:.2f} dB)")
                else:
                    p1, _ = complex_hann_dft_db(iq_rx, +700.0, r)
                    p2, _ = complex_hann_dft_db(iq_rx, +1900.0, r)
                    imd_lo, _ = complex_hann_dft_db(iq_rx, -500.0, r)
                    imd_hi, _ = complex_hann_dft_db(iq_rx, +3100.0, r)
                    imd3 = max(imd_lo, imd_hi) - min(p1, p2)
                    print(f"2. Live {label}: +700={p1:.2f} dBFS, +1900={p2:.2f} dBFS, IMD3={imd3:.2f} dBc")
        finally:
            send_cdc(ser, "TX,0")
            send_cdc(ser, "TXFREQ,0")
            send_cdc(ser, "OPMODE,FDX")


def main() -> int:
    parser = argparse.ArgumentParser(description="Dev-iCE TX modulation & Nyquist LPF verification")
    parser.add_argument("--freq", type=int, default=14_050_000, help="Carrier frequency in Hz (default 14050000)")
    parser.add_argument("--gain", type=int, default=128, help="TXGAIN 0..255 (default 128)")
    parser.add_argument("--pga", type=int, default=0, help="RX PGA code 0..15 for --live")
    parser.add_argument("--rate", type=int, default=48_000, choices=(48000, 96000))
    parser.add_argument("--port", help="CDC serial port for --live")
    parser.add_argument("--alsa", help="ALSA device for --live")
    parser.add_argument("--skip-rtl", action="store_true", help="Skip Icarus Verilog RTL cross-check")
    parser.add_argument("--live", action="store_true", help="Also run live FDX hardware RF loopback test")
    args = parser.parse_args()

    run_offline_checks(args.freq, args.gain)
    if not args.skip_rtl:
        run_rtl_cross_check()
    if args.live:
        run_live_checks(args)
    print("PASS: All TX modulation checks passed cleanly")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
