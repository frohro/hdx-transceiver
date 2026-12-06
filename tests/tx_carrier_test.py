#!/usr/bin/env python3
"""
Continuous CW / TONE carrier test for the Pico Dev-iCE HF SDR Transceiver.
Keys the transmitter at 14.050 MHz and holds CDC DTR high until stopped.
"""

import argparse
import sys
import time
import serial
from serial.tools import list_ports


def find_default_port():
    for p in list_ports.comports():
        if "ttyACM" in p.device or "CDC" in (p.description or ""):
            return p.device
    return "/dev/ttyACM0"


def send_cmd(ser: serial.Serial, cmd: str) -> list[str]:
    ser.reset_input_buffer()
    ser.write((cmd + "\r\n").encode("ascii"))
    ser.flush()

    lines = []
    deadline = time.monotonic() + 3.0  # >994 ms to cover half-duplex CRAM swap
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("ascii", errors="replace").strip()
        if not line:
            continue
        if line == "OK":
            return lines
        if line == "ERR" or line.startswith("ERROR"):
            raise RuntimeError(f"Command '{cmd}' failed: {line}")
        lines.append(line)
    raise TimeoutError(f"Timed out waiting for OK on command '{cmd}' (got: {lines})")


def main():
    parser = argparse.ArgumentParser(description="Key a continuous HF carrier until stopped.")
    parser.add_argument("--port", default=None, help="CDC serial port (default: auto-detect ttyACM)")
    parser.add_argument("--freq", type=int, default=14_050_000, help="TX frequency in Hz (default: 14050000)")
    parser.add_argument("--gain", type=int, default=128, help="TXGAIN 0..255 (default: 128; 255 = max)")
    parser.add_argument(
        "--mode",
        choices=["tone", "cw"],
        default="tone",
        help="'tone' = continuous NCO carrier (default); 'cw' = TXMODE,CW + CWKEY,1",
    )
    args = parser.parse_args()

    if not (1 <= args.freq <= 30_000_000):
        sys.exit("Frequency must be between 1 and 30000000 Hz.")
    if not (0 <= args.gain <= 255):
        sys.exit("TXGAIN must be between 0 and 255.")

    port = args.port or find_default_port()
    print(f"Opening {port} at 115200 baud (keeping DTR high)...")

    # Keeping DTR=True is critical: dropping DTR immediately unkeys TX in firmware.
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 1.0
    ser.dtr = True
    ser.open()

    tx_active = False
    timeout_disabled = False

    try:
        # 1. Pre-flight diagnostics
        print("VER:        ", send_cmd(ser, "VER"))
        print("FPGA,STATUS:", send_cmd(ser, "FPGA,STATUS"))
        ref_state = send_cmd(ser, "REF")
        print("REF:        ", ref_state)
        if any("1" in line.split(",")[-1] for line in ref_state):
            raise RuntimeError("REF,1 (GPIO 26 VNA mode) is active; TX is interlocked off. Run REF,0 if RF TX is desired.")

        # 2. Configure frequency, gain, mode, and ensure TX watchdog stays disabled
        send_cmd(ser, f"FREQ,{args.freq}")
        send_cmd(ser, "TXFREQ,0")  # Track FREQ directly (PureSignal/standard behavior)
        send_cmd(ser, f"TXGAIN,{args.gain}")
        send_cmd(ser, f"TXMODE,{args.mode.upper()}")
        send_cmd(ser, "TXTIMEOUT,0")  # Ensure TX auto-unkey watchdog stays disabled
        timeout_disabled = True

        # 3. Key transmitter
        print(f"Keying {args.mode.upper()} carrier at {args.freq / 1e6:.6f} MHz (TXGAIN={args.gain})...")
        send_cmd(ser, "TX,1")
        tx_active = True
        if args.mode == "cw":
            send_cmd(ser, "CWKEY,1")

        # 4. Print firmware DEBUG state so you can verify tx=1, GPIO 28=0, etc.
        for line in send_cmd(ser, "DEBUG"):
            print("DEBUG:      ", line)

        print("\n>>> Carrier is ON. Press ENTER (or Ctrl+C) to turn carrier OFF... <<<")
        input()

    except KeyboardInterrupt:
        print("\nCtrl+C received, unkeying...")
    finally:
        try:
            if tx_active:
                if args.mode == "cw":
                    send_cmd(ser, "CWKEY,0")
                send_cmd(ser, "TX,0")
                print("Carrier OFF (TX,0).")
            if timeout_disabled:
                send_cmd(ser, "TXTIMEOUT,0")  # Leave TX watchdog disabled (default)
        except Exception as exc:
            print(f"Cleanup warning: {exc}", file=sys.stderr)
        ser.close()


if __name__ == "__main__":
    main()
