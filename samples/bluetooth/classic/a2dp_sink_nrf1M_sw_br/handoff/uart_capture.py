"""Capture a Nordic DK VCOM console to a file (and to stdout).

Run with the NCS toolchain Python, which already has pyserial:

    C:/ncs/toolchains/4f5b6ad6dd/opt/bin/python.exe -I uart_capture.py --port COM5 --seconds 60 --out log.txt

Notes:
- Only one process can hold a COM port. Close any other serial terminal first.
- Nordic DK VCOM lines stay silent until DTR is asserted; this script asserts it.
- After a board power cycle, reopen the port (rerun this script) or nothing arrives.
- Boot output is printed once: start this capture FIRST, then reset or flash the board.
"""
import argparse
import sys
import time

import serial


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", required=True, help="e.g. COM3 (nRF52840DK) or COM5 (nRF54L15DK)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=30.0, help="0 = run until Ctrl+C")
    ap.add_argument("--out", default=None, help="append captured lines to this file")
    args = ap.parse_args()

    out = open(args.out, "a", encoding="utf-8") if args.out else None
    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    ser.dtr = True
    ser.rts = True
    end = time.monotonic() + args.seconds if args.seconds > 0 else None
    buf = b""
    try:
        while end is None or time.monotonic() < end:
            buf += ser.read(4096)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("utf-8", errors="replace").rstrip("\r")
                print(text, flush=True)
                if out:
                    out.write(text + "\n")
                    out.flush()
    except KeyboardInterrupt:
        pass
    finally:
        if buf:
            text = buf.decode("utf-8", errors="replace")
            print(text, flush=True)
            if out:
                out.write(text + "\n")
        ser.close()
        if out:
            out.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
