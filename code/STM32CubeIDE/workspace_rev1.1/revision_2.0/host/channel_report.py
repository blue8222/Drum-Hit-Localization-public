r"""
  ******************************************************************************
  * @file    channel_report.py
  * @brief   Per-channel behaviour of the pre-onset part of each captured window.
  *
  * A healthy channel sits near mid-rail (2048) with a flat, quiet baseline until
  * the strike.  This tool measures, per channel and per hit, the baseline level,
  * how fast it is moving before the strike, the noise, how often the ADC rails,
  * and where the first rail contact happens relative to the onset - which is
  * what distinguishes "noisy" from "drifting into the clamp".
  *
  * Input is the raw CDC stream saved by drum_monitor.py --record, or a live
  * port.  Frames must carry the debug waveform tail (USB_STREAM_DEBUG_WAVE=1).
  *
  *   py host\drum_monitor.py --record ch3.bin      (strike a few times)
  *   py host\channel_report.py --replay ch3.bin
  *   py host\channel_report.py --port COM6 --hits 10
  ******************************************************************************
  """

from __future__ import annotations

import argparse
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from halfwave import CLIP_HI, CLIP_LO
from protocol import CHANNELS, FS_HZ, MID, FrameParser, HitFrame

PRE_ROLL_FRACTION = 5          # first fifth of the window is the quiet baseline
RAIL_MARGIN = 40               # codes from a rail that still counts as "there"


def window_stats(frame: HitFrame) -> dict | None:
    """Baseline, drift, noise and rail contact for every channel of one hit."""
    samples = frame.samples
    if samples is None:
        return None

    decim = frame.decim if frame.decim else 1
    per_channel = []
    length = min(len(channel) for channel in samples)
    pre = max(8, length // PRE_ROLL_FRACTION)

    for ch in range(CHANNELS):
        values = samples[ch]
        head = values[:pre]

        mean = statistics.fmean(head)
        spread = statistics.pstdev(head) if len(head) > 1 else 0.0
        # Least-squares slope over the pre-roll, in codes per millisecond.
        n = len(head)
        if n > 1:
            x_mean = (n - 1) / 2.0
            cov = sum((i - x_mean) * (v - mean) for i, v in enumerate(head))
            var = sum((i - x_mean) ** 2 for i in range(n))
            slope = cov / var if var else 0.0
            slope *= (FS_HZ / decim) / 1000.0
        else:
            slope = 0.0

        rails = sum(1 for v in values if v <= CLIP_LO or v >= CLIP_HI)
        low = sum(1 for v in values if v <= CLIP_LO)

        # First rail contact in the second half of the pre-roll onwards.
        contact = next((i for i in range(pre // 2, len(values))
                        if values[i] <= CLIP_LO or values[i] >= CLIP_HI), None)

        onset = frame.onset[ch] if ch < len(frame.onset) else None
        if onset is None or onset == 0xFFFF:
            onset_samples = None
        else:
            onset_samples = onset / decim          # tail index

        per_channel.append({
            "mean": mean,
            "slope": slope,
            "spread": spread,
            "min": min(values),
            "max": max(values),
            "rails": rails,
            "low": low,
            "contact": contact,
            "onset": onset_samples,
            "gap": (None if (contact is None or onset_samples is None)
                    else onset_samples - contact),
            "ms": length * decim * 1000.0 / FS_HZ,
        })
    return {"channels": per_channel}


def aggregate(records: list[dict]) -> list[dict]:
    """Median of each statistic across hits, per channel."""
    out = []
    for ch in range(CHANNELS):
        rows = [record["channels"][ch] for record in records]

        def med(key):
            values = [row[key] for row in rows if row[key] is not None]
            return statistics.median(values) if values else None

        out.append({
            "ch": ch,
            "n": len(rows),
            "mean": med("mean"),
            "slope": med("slope"),
            "spread": med("spread"),
            "min": min(row["min"] for row in rows),
            "max": max(row["max"] for row in rows),
            "rails": med("rails"),
            "low": med("low"),
            "gap": med("gap"),
        })
    return out


def verdict(row: dict) -> str:
    """One short phrase describing what stands out about a channel."""
    notes = []
    if row["mean"] is not None and abs(row["mean"] - MID) > 400:
        notes.append(f"baseline {row['mean'] - MID:+.0f} off mid")
    if row["slope"] is not None and abs(row["slope"]) > 150:
        notes.append(f"drifts {row['slope']:+.0f} codes/ms")
    if row["low"] and row["low"] >= 2:
        notes.append("railing at 0")
    elif row["low"]:
        notes.append("touches 0")
    if row["spread"] is not None and row["spread"] > 60:
        notes.append(f"noisy (sd {row['spread']:.0f})")
    if (row["gap"] is not None and row["gap"] >= 0 and row["gap"] < 60
            and row["low"]):
        notes.append("0 V contact just before onset")
    return ", ".join(notes) if notes else "clean"


def print_report(records: list[dict]) -> None:
    rows = aggregate(records)
    window_ms = records[0]["channels"][0]["ms"]
    print(f"\n{len(records)} hit window(s), {window_ms:.2f} ms each, "
          f"{len(rows)} channel(s), mid rail {MID}\n")
    print(f"{'ch':>2} {'n':>3} {'baseline':>9} {'drift':>9} {'sd':>6} "
          f"{'min':>5} {'max':>5} {'at0':>5} {'gap':>6}  verdict")
    for row in rows:
        mean = "--" if row["mean"] is None else f"{row['mean']:.0f}"
        slope = "--" if row["slope"] is None else f"{row['slope']:+.0f}"
        spread = "--" if row["spread"] is None else f"{row['spread']:.0f}"
        gap = "--" if row["gap"] is None else f"{row['gap']:.0f}"
        low = "--" if row["low"] is None else f"{row['low']:.0f}"
        print(f"{row['ch']:>2} {row['n']:>3} {mean:>9} {slope:>9} {spread:>6} "
              f"{row['min']:>5} {row['max']:>5} {low:>5} {gap:>6}  "
              f"{verdict(row)}")
    print("\nbaseline/drift/sd are medians over hits; drift is codes per ms.")
    print("gap = samples between the first rail contact and the onset (negative"
          " = rail after the onset).")


def frames_from_stream(stream, limit: int, seconds: float | None) -> list[HitFrame]:
    parser = FrameParser()
    frames: list[HitFrame] = []
    deadline = None if seconds is None else time.monotonic() + seconds

    while len(frames) < limit:
        if deadline is not None and time.monotonic() >= deadline:
            break
        chunk = stream.read(4096)
        if not chunk:
            if hasattr(stream, "readinto") or not hasattr(stream, "in_waiting"):
                break                        # end of file
            continue
        for frame in parser.feed(chunk):
            if isinstance(frame, HitFrame):
                frames.append(frame)
                if len(frames) >= limit:
                    break
    return frames


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Per-channel baseline/drift/rail report from hit windows")
    parser.add_argument("--replay", metavar="FILE",
                        help="raw stream saved by drum_monitor.py --record")
    parser.add_argument("--port", help="live COM port; auto-detected when omitted")
    parser.add_argument("--hits", type=int, default=20,
                        help="how many hits to analyse (default 20)")
    parser.add_argument("--seconds", type=float, default=30.0,
                        help="how long to listen live (default 30)")
    args = parser.parse_args(argv)

    if args.replay:
        with open(args.replay, "rb") as handle:
            frames = frames_from_stream(handle, args.hits, None)
    else:
        try:
            import serial
        except ImportError:
            print("pyserial is required: py -m pip install -r host/requirements.txt",
                  file=sys.stderr)
            return 2
        from raw_probe import choose_port, list_ports

        device = choose_port(list_ports(), args.port)
        if device is None:
            print("No STM32 CDC device found; pass --port COMx", file=sys.stderr)
            return 1
        print(f"listening on {device} for {args.hits} hit(s); strike the drum")
        with serial.Serial(device, 115200, timeout=0.1) as link:
            frames = frames_from_stream(link, args.hits, args.seconds)

    if not frames:
        print("no hit frames read; the capture has status/params frames but "
              "no DH events.  Strike while the monitor is recording: a DH is "
              "sent only when a channel trips the hit detector.",
              file=sys.stderr)
        return 1

    records = [stats for stats in map(window_stats, frames) if stats]
    if not records:
        print("no frame carried a waveform tail (build with "
              "USB_STREAM_DEBUG_WAVE=1)", file=sys.stderr)
        return 1

    print_report(records)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
