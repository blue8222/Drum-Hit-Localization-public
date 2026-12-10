"""
  ******************************************************************************
  * @file    raw_probe.py
  * @brief   Report what is actually on the CDC link, without interpreting it.
  *
  * "no hits captured" has three very different causes, and calibrate_grid.py
  * cannot tell them apart because it only counts parsed hit frames:
  *
  *   * nothing at all is arriving   -> wrong port, board not running, or the
  *                                     USB device is not enumerated
  *   * frames arrive, but not 'DH' -> the firmware is streaming status ('DS')
  *                                     or live wave ('DW') frames instead of
  *                                     hit events
  *   * 'DH' frames arrive          -> the link is fine and the calibration
  *                                     tool opened a different port
  *
  * Usage:
  *   py host\raw_probe.py                 auto-detect, listen 5 s
  *   py host\raw_probe.py --port COM7     explicit port
  *   py host\raw_probe.py --seconds 15    longer window
  *
  * Strike the drum while it runs.  The magic counts are a byte-pattern scan,
  * so they are a strong hint rather than a frame-accurate tally.
  ******************************************************************************
  """

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from protocol import PID, VID

MAGICS = {b"DH": "hit event", b"DS": "status", b"DW": "live wave"}


def list_ports() -> list:
    from serial.tools import list_ports as lister
    return list(lister.comports())


def choose_port(ports, requested: str | None) -> str | None:
    if requested:
        return requested
    exact = [p for p in ports if (p.vid, p.pid) == (VID, PID)]
    if exact:
        return exact[0].device
    named = [p for p in ports if p.description and "STM32" in p.description]
    return named[0].device if named else None


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Show what the drum board is sending over CDC")
    parser.add_argument("--port", help="COM port; auto-detected when omitted")
    parser.add_argument("--seconds", type=float, default=5.0,
                        help="how long to listen (default 5)")
    args = parser.parse_args(argv)

    try:
        import serial
    except ImportError:
        print("pyserial is required: py -m pip install -r host/requirements.txt",
              file=sys.stderr)
        return 2

    ports = list_ports()
    print(f"{len(ports)} serial port(s):")
    for port in ports:
        vid_pid = (f"{port.vid:04X}:{port.pid:04X}"
                   if port.vid is not None else "----:----")
        print(f"  {port.device:<8} {vid_pid}  {port.description}")

    device = choose_port(ports, args.port)
    if device is None:
        print("\nNo STM32 CDC device found.  Check the USB cable, that the board "
              "is powered, and that Device Manager shows a COM port.",
              file=sys.stderr)
        return 1

    print(f"\nlistening on {device} for {args.seconds:g} s - strike the drum now")
    total = bytearray()
    deadline = time.monotonic() + args.seconds
    try:
        with serial.Serial(device, 115200, timeout=0.1) as link:
            while time.monotonic() < deadline:
                total.extend(link.read(4096))
    except Exception as exc:                      # noqa: BLE001 - report verbatim
        print(f"\ncould not read {device}: {exc}", file=sys.stderr)
        print("  if another tool has the port open (hit_view, drum_monitor), "
              "close it first", file=sys.stderr)
        return 1

    data = bytes(total)
    print(f"\nreceived {len(data)} byte(s)")
    if data:
        head = data[:32]
        print(f"  first bytes  {head.hex(' ')}")
        print(f"  as text      {''.join(chr(b) if 32 <= b < 127 else '.' for b in head)}")

    counts = {magic: data.count(magic) for magic in MAGICS}
    for magic, label in MAGICS.items():
        print(f"  {magic.decode()} ({label:<10}) x {counts[magic]}")

    print()
    if not data:
        print("VERDICT: no bytes at all.  The port is open but the board sends "
              "nothing.\n  - is this the right COM port?  Each STM32 board "
              "enumerates its own CDC device.\n  - is the board running the "
              "firmware that owns this port?\n  - power-cycle it after flashing.")
        return 1
    if not counts[b"DH"]:
        print("VERDICT: data is arriving but no hit events ('DH').\n"
              "  - 'DS' only  -> the firmware's detector never latched a hit "
              "(trigger threshold, or the head sensor is not connected).\n"
              "  - 'DW' only  -> the board runs a live-wave streaming build, "
              "not the hit-event firmware.")
        return 1
    print("VERDICT: hit events are on the wire.  The link is fine; if the "
          "calibration\ntool sees nothing it opened a different port - pass "
          "--port explicitly.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
