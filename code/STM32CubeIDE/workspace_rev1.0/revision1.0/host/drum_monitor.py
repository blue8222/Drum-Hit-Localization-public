"""Live monitor for the drum-hit USB CDC stream.

Usage:
    py host\\drum_monitor.py --plot
    py host\\drum_monitor.py --port COM5 --no-plot
    py host\\drum_monitor.py --record session.bin
    py host\\drum_monitor.py --replay session.bin --plot
    py host\\drum_monitor.py --live --span 5
"""

from __future__ import annotations

import argparse
import queue
import sys
import threading
import time
from collections import deque
from pathlib import Path

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit(
        "pyserial is required: py -m pip install -r host/requirements.txt"
    )

from protocol import (
    ADC_FULL_SCALE,
    CHANNELS,
    FS_HZ,
    INVALID_FLAG,
    MID,
    PID,
    VID,
    VREF,
    VERSION,
    FrameParser,
    HitFrame,
    StatusFrame,
    WaveFrame,
)


class StatusPrinter:
    def __init__(self, realtime: bool = True) -> None:
        self.realtime = realtime
        self._prev: StatusFrame | None = None
        self._prev_time: float | None = None

    def reset(self) -> None:
        self._prev = None
        self._prev_time = None

    def __call__(self, frame: StatusFrame) -> None:
        rate = ""
        if self.realtime and self._prev is not None:
            delta = (frame.written - self._prev.written) & 0xFFFFFFFF
            elapsed = time.monotonic() - self._prev_time
            if elapsed > 0.0:
                rate = f" rate={delta / elapsed / 1000.0:6.2f}kS/s"
        self._prev = frame
        self._prev_time = time.monotonic()
        print(
            f"STATUS t={frame.time_s:10.3f}s{rate} "
            f"written={frame.written} dropped={frame.dropped} "
            f"adc_err={frame.adc_errors} missed={frame.missed} "
            f"sent={frame.sent} frames_dropped={frame.frames_dropped}",
            flush=True,
        )


def print_hit(frame: HitFrame) -> None:
    clipped = ",".join(f"CH{ch}" for ch in frame.clipped_channels) or "-"

    if frame.version == VERSION:
        # v2 solver event: print the fix and a per-channel table, even when the
        # event also carries an optional waveform tail.
        zone = "none" if frame.zone == 0xFF else str(frame.zone)
        residual = (
            "none" if frame.residual_mm == 0xFFFF else f"{frame.residual_mm}mm"
        )
        invalid = "  SOLVER-INVALID" if frame.flags & INVALID_FLAG else ""
        print(
            f"HIT seq={frame.seq} t={frame.time_s:10.3f}s zone={zone} "
            f"x={frame.x_mm}mm y={frame.y_mm}mm r={frame.radius_mm}mm "
            f"residual={residual} iter={frame.iterations} "
            f"clipped={clipped}{invalid}",
            flush=True,
        )
        print("       ch  onset(ms)  tdoa(smp)   peak  clip", flush=True)
        for ch in range(CHANNELS):
            onset = frame.onset[ch] if ch < len(frame.onset) else None
            if onset is None:
                onset_ms = "       --"
            else:
                onset_ms = f"{onset * 1000.0 / FS_HZ:9.3f}"
            tdoa = frame.tdoa[ch] if ch < len(frame.tdoa) else 0
            peak = frame.peak[ch] if ch < len(frame.peak) else 0
            mark = "yes" if ch in frame.clipped_channels else "  -"
            print(
                f"       {ch}  {onset_ms}  {tdoa:9d}  {peak:5d}  {mark}",
                flush=True,
            )
        return

    print(
        f"HIT seq={frame.seq} t={frame.time_s:10.3f}s "
        f"peak={list(frame.peak)} clip_n={list(frame.clip_n)} clipped={clipped}",
        flush=True,
    )


class LivePlot:
    def __init__(self, overlay: int = 1, per_channel_scale: bool = False,
                 stats: bool = False) -> None:
        import matplotlib.pyplot as plt

        self.plt = plt
        self.overlay = max(1, overlay)
        self.per_channel_scale = per_channel_scale
        self.stats = stats
        self.history: deque[HitFrame] = deque(maxlen=self.overlay)

        plt.ion()
        self.fig, self.axes = plt.subplots(4, 1, sharex=True, figsize=(9, 7))
        try:
            self.fig.canvas.manager.set_window_title("Drum hit monitor")
        except Exception:
            pass
        self.axes[-1].set_xlabel("time from window start (ms)")

        self.lines: list[list] = []
        for ch, ax in enumerate(self.axes):
            per_channel = []
            for k in range(self.overlay):
                alpha = 1.0 if k == 0 else max(0.15, 0.6 - 0.1 * k)
                (line,) = ax.plot([], [], color=f"C{ch}", alpha=alpha, lw=1.0)
                per_channel.append(line)
            ax.set_ylabel(f"CH{ch} (V)")
            ax.grid(True, alpha=0.3)
            self.lines.append(per_channel)
        self.fig.tight_layout()

    def update(self, frame: HitFrame) -> None:
        if frame.samples is None:
            self.pump()
            return

        self.history.append(frame)
        scale = VREF / ADC_FULL_SCALE
        vmax = [0.0] * CHANNELS

        for k in range(self.overlay):
            if k < len(self.history):
                hit = self.history[len(self.history) - 1 - k]
                x = hit.sample_times_ms()
                assert hit.samples is not None
                for ch in range(CHANNELS):
                    y = [(raw - MID) * scale for raw in hit.samples[ch]]
                    self.lines[ch][k].set_data(x, y)
                    vmax[ch] = max(vmax[ch], max(abs(value) for value in y))
            else:
                for ch in range(CHANNELS):
                    self.lines[ch][k].set_data([], [])

        if self.stats:
            self.print_stats(frame, scale)

        shared = max(vmax) if vmax else 0.0
        for ch, ax in enumerate(self.axes):
            limit = vmax[ch] if self.per_channel_scale else shared
            if limit <= 0.0:
                limit = 0.01
            ax.set_xlim(0.0, frame.duration_s * 1000.0)
            ax.set_ylim(-limit * 1.1, limit * 1.1)

        title = (
            f"hit seq={frame.seq}  t={frame.time_s:.3f} s  "
            f"window={frame.duration_s * 1000.0:.2f} ms"
        )
        if frame.clipped_channels:
            names = ",".join(f"CH{ch}" for ch in frame.clipped_channels)
            title += f"  clipped: {names}"
        self.axes[0].set_title(title)
        self.pump()

    def print_stats(self, frame: HitFrame, scale: float) -> None:
        """Per-channel DC / peak-to-peak / RMS so flat traces can be diagnosed."""
        assert frame.samples is not None
        fields = []
        for ch in range(CHANNELS):
            y = [(raw - MID) * scale for raw in frame.samples[ch]]
            dc = sum(y) / len(y)
            pp = max(y) - min(y)
            rms = (sum(value * value for value in y) / len(y)) ** 0.5
            fields.append(f"CH{ch} dc={dc:+.3f}V pp={pp:.3f}V rms={rms:.3f}V")
        print(f"WAVE seq={frame.seq} " + "  ".join(fields), flush=True)

    def pump(self) -> None:
        try:
            self.plt.pause(0.001)
        except Exception:
            pass

    def hold(self) -> None:
        self.plt.ioff()
        self.plt.show()

    def close(self) -> None:
        try:
            self.plt.close(self.fig)
        except Exception:
            pass


class LiveScope:
    """Scrolling view of the decimated live stream (DW frames)."""

    def __init__(self, span: float = 5.0) -> None:
        import matplotlib.pyplot as plt

        self.plt = plt
        self.span = max(0.5, span)
        self.t0: float | None = None
        self.last_draw = 0.0
        self.rate_hz = 0.0
        self.t: deque[float] = deque()
        self.v: list[deque[float]] = [deque() for _ in range(CHANNELS)]

        plt.ion()
        self.fig, self.axes = plt.subplots(4, 1, sharex=True, figsize=(10, 7))
        try:
            self.fig.canvas.manager.set_window_title("Drum live scope")
        except Exception:
            pass

        self.lines = []
        for ch, ax in enumerate(self.axes):
            (line,) = ax.plot([], [], lw=0.8, color=f"C{ch}")
            ax.set_ylabel(f"CH{ch} (V)")
            ax.grid(True, alpha=0.3)
            self.lines.append(line)
        self.axes[-1].set_xlabel("capture time (s)")
        self.fig.tight_layout()

    def update(self, frame: WaveFrame) -> None:
        if self.t0 is None:
            self.t0 = frame.time_s
        base = frame.time_s - self.t0
        step = frame.decim / FS_HZ
        self.rate_hz = FS_HZ / frame.decim

        for i in range(frame.n):
            self.t.append(base + i * step)
        for ch in range(CHANNELS):
            self.v[ch].extend(frame.volts(ch))

        cutoff = base - self.span
        while self.t and self.t[0] < cutoff:
            self.t.popleft()
            for ch in range(CHANNELS):
                self.v[ch].popleft()

        wall = time.monotonic()
        if wall - self.last_draw >= 0.1:
            self.last_draw = wall
            self._draw()

    def _draw(self) -> None:
        import numpy as np

        if not self.t:
            return

        t = np.fromiter(self.t, dtype=float, count=len(self.t))
        stride = max(1, len(t) // 4000)
        t = t[::stride]

        ymax = 0.0
        values = []
        for ch in range(CHANNELS):
            y = np.fromiter(self.v[ch], dtype=float, count=len(self.v[ch]))[::stride]
            values.append(y)
            if len(y):
                ymax = max(ymax, float(np.max(np.abs(y))))
        if ymax <= 0.0:
            ymax = 0.01
        ymax *= 1.1

        for ch, line in enumerate(self.lines):
            line.set_data(t, values[ch])
        self.axes[-1].set_xlim(max(0.0, t[-1] - self.span), t[-1] + 0.001)
        for ax in self.axes:
            ax.set_ylim(-ymax, ymax)
        self.axes[0].set_title(
            f"live {self.rate_hz / 1000.0:.2f} kS/s/ch, span {self.span:.1f} s"
        )
        self.pump()

    def pump(self) -> None:
        try:
            self.plt.pause(0.001)
        except Exception:
            pass

    def hold(self) -> None:
        self.plt.ioff()
        self.plt.show()

    def close(self) -> None:
        try:
            self.plt.close(self.fig)
        except Exception:
            pass


class Reader(threading.Thread):
    def __init__(self, port: str, baud: int, out: queue.Queue, stop: threading.Event):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.out = out
        self.stop = stop

    def run(self) -> None:
        while not self.stop.is_set():
            try:
                ser = serial.Serial(self.port, self.baud, timeout=0.05)
            except (serial.SerialException, OSError) as exc:
                self.out.put(("error", f"open {self.port}: {exc}"))
                self.stop.wait(1.0)
                continue

            try:
                with ser:
                    self.out.put(("open", self.port))
                    while not self.stop.is_set():
                        data = ser.read(4096)
                        if data:
                            self.out.put(("data", data))
            except (serial.SerialException, OSError) as exc:
                self.out.put(("error", f"read {self.port}: {exc}"))
                self.stop.wait(1.0)

        self.out.put(("done", None))


def find_port(explicit: str | None) -> str:
    if explicit:
        return explicit

    ports = list(list_ports.comports())
    matches = [p for p in ports if (p.vid, p.pid) == (VID, PID)]
    if not matches:
        matches = [p for p in ports if p.description and "STM32" in p.description]
    if not matches:
        sys.exit("No STM32 CDC device found; pass --port COMx")
    if len(matches) > 1:
        listing = ", ".join(
            f"{p.device} ({p.serial_number or 'no serial'})" for p in matches
        )
        sys.exit(f"Multiple STM32 devices found: {listing}; pass --port")
    return matches[0].device


def serial_loop(
    port: str,
    baud: int,
    plot: LivePlot | LiveScope | None,
    record_path: str | None,
) -> None:
    inbox: queue.Queue = queue.Queue()
    stop = threading.Event()
    reader = Reader(port, baud, inbox, stop)
    reader.start()

    parser = FrameParser()
    status = StatusPrinter(realtime=True)
    record = open(record_path, "wb") if record_path else None
    print(f"listening on {port} (baud is ignored by the firmware)", flush=True)

    try:
        while True:
            try:
                kind, payload = inbox.get(timeout=0.1)
            except queue.Empty:
                if plot is not None:
                    plot.pump()
                continue

            if kind == "data":
                if record is not None:
                    record.write(payload)
                for frame in parser.feed(payload):
                    if isinstance(frame, HitFrame):
                        print_hit(frame)
                        if isinstance(plot, LivePlot):
                            plot.update(frame)
                    elif isinstance(frame, WaveFrame):
                        if isinstance(plot, LiveScope):
                            plot.update(frame)
                    else:
                        status(frame)
            elif kind == "open":
                parser.reset()
                status.reset()
                print(f"connected: {payload}", flush=True)
            elif kind == "error":
                print(payload, file=sys.stderr, flush=True)
            elif kind == "done":
                break
    finally:
        stop.set()
        reader.join(timeout=2.0)
        if record is not None:
            record.close()
        if parser.resync_bytes:
            print(f"resynchronised over {parser.resync_bytes} byte(s)")


def replay(path: Path, plot: LivePlot | LiveScope | None) -> None:
    parser = FrameParser()
    status = StatusPrinter(realtime=False)
    hits = 0

    with path.open("rb") as stream:
        while True:
            chunk = stream.read(8192)
            if not chunk:
                break
            for frame in parser.feed(chunk):
                if isinstance(frame, HitFrame):
                    hits += 1
                    print_hit(frame)
                    if isinstance(plot, LivePlot):
                        plot.update(frame)
                        time.sleep(0.02)
                elif isinstance(frame, WaveFrame):
                    if isinstance(plot, LiveScope):
                        plot.update(frame)
                        time.sleep(0.002)
                else:
                    status(frame)

    print(f"replayed {hits} hit(s) from {path}")
    if parser.resync_bytes:
        print(f"resynchronised over {parser.resync_bytes} byte(s)")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Monitor the STM32 drum-hit USB CDC stream"
    )
    parser.add_argument("--port", help="COM port; auto-detected when omitted")
    parser.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="accepted for convenience; USB CDC ignores it",
    )
    parser.add_argument(
        "--no-plot",
        dest="plot",
        action="store_false",
        help="console output only",
    )
    parser.add_argument(
        "--overlay",
        type=int,
        default=1,
        help="number of recent hits drawn per channel (default 1)",
    )
    parser.add_argument(
        "--live",
        action="store_true",
        help="scrolling live view (requires the live-stream firmware build)",
    )
    parser.add_argument(
        "--span",
        type=float,
        default=5.0,
        help="seconds of history in --live view (default 5)",
    )
    parser.add_argument(
        "--per-channel-scale",
        action="store_true",
        help="scale each channel's y-axis independently (default: shared)",
    )
    parser.add_argument(
        "--stats",
        action="store_true",
        help="print per-channel DC / peak-to-peak / RMS for every window",
    )
    parser.add_argument("--record", metavar="FILE", help="save the raw byte stream")
    parser.add_argument(
        "--replay", metavar="FILE", help="parse a recorded stream instead of a port"
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.record and args.replay:
        sys.exit("--record and --replay are mutually exclusive")

    if args.plot:
        plot = (
            LiveScope(args.span)
            if args.live
            else LivePlot(args.overlay, args.per_channel_scale, args.stats)
        )
    else:
        plot = None
    try:
        if args.replay:
            replay(Path(args.replay), plot)
        else:
            serial_loop(find_port(args.port), args.baud, plot, args.record)
    except KeyboardInterrupt:
        pass
    finally:
        if plot is not None:
            if args.replay:
                plot.hold()
            else:
                plot.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
