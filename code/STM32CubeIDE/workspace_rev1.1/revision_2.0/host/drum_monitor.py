"""Live monitor for the drum-hit USB CDC stream.

Usage:
    py host\\drum_monitor.py --plot
    py host\\drum_monitor.py --port COM5 --no-plot
    py host\\drum_monitor.py --record session.bin
    py host\\drum_monitor.py --replay session.bin --plot
    py host\\drum_monitor.py --live --span 3
    py host\\drum_monitor.py --snapshot --rate 5
    py host\\drum_monitor.py --legacy-live --span 5

`--live` sends STREAM ON and accumulates decimated DW v2 chunks into a
scrolling scope (default 3 s).  `--snapshot` refreshes a single 10.24 ms
window with CAPTURE at `--rate` Hz.  `--legacy-live` is the old DW v1 scope
for the legacy live-stream firmware.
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
    LEGACY_VERSION,
    PRODUCT,
    MID,
    PID,
    VERSION,
    VID,
    VREF,
    FrameParser,
    HitFrame,
    ParamsFrame,
    StatusFrame,
    TuningFrame,
    WaveFrame,
    cmd_stream_off,
    cmd_stream_on,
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


class FramePrinter:
    """Console output for every frame type the firmware emits.

    The firmware interleaves DP (zone mapping) with the DH/DS frames, and a
    DT readback after GET TUNING.  Dispatching on the type here keeps a
    non-status frame from being handed to StatusPrinter, which only knows
    StatusFrame and would raise on `time_s`.
    """

    def __init__(self, realtime: bool = True) -> None:
        self.status = StatusPrinter(realtime=realtime)
        self._params: tuple | None = None

    def reset(self) -> None:
        self.status.reset()
        self._params = None

    def __call__(self, frame: object) -> None:
        if isinstance(frame, StatusFrame):
            self.status(frame)
        elif isinstance(frame, ParamsFrame):
            key = (frame.mapping, frame.divisions, frame.note_base,
                   frame.channel, frame.midi_enabled)
            if key != self._params:
                self._params = key
                print(
                    f"PARAMS map={frame.mapping} divisions={frame.divisions} "
                    f"note={frame.note_base} ch={frame.channel} "
                    f"midi={'on' if frame.midi_enabled else 'off'}",
                    flush=True,
                )

        elif isinstance(frame, TuningFrame):
            print(
                f"TUNING speed={frame.speed_mm_s:.0f}mm/s "
                f"gains={','.join(f'{g:.2f}' for g in frame.gain_factors)} "
                f"offsets={','.join(f'{o:+.2f}' for o in frame.onset_offsets)} "
                f"record={'loaded' if frame.record_loaded else 'defaults'}"
                f"{', dirty' if frame.ram_dirty else ''}",
                flush=True,
            )


def print_hit(frame: HitFrame) -> None:
    clipped = ",".join(f"CH{ch}" for ch in frame.clipped_channels) or "-"

    if frame.version > LEGACY_VERSION:
        # v2 solver event: print the fix and a per-channel table.  The optional
        # debug waveform, when present, is drawn by LivePlot.
        zone = "none" if frame.zone == 0xFF else str(frame.zone)
        residual = (
            "none" if frame.residual_mm == 0xFFFF else f"{frame.residual_mm}mm"
        )
        invalid = "  SOLVER-INVALID" if frame.solver_invalid else ""
        if frame.low_confidence:
            invalid += "  LOW-CONF"
        # 0 means the firmware did not measure it (no centre onset, or the
        # half-wave clipped); omit it rather than print a misleading 0.
        half = (f" half={frame.half_wave_q8 / 8.0:.2f}smp"
                if frame.half_wave_q8 else "")
        print(
            f"HIT seq={frame.seq} t={frame.time_s:10.3f}s zone={zone} "
            f"x={frame.x_mm}mm y={frame.y_mm}mm r={frame.radius_mm}mm "
            f"residual={residual} iter={frame.iterations} "
            f"clipped={clipped}{half}{invalid}",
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
    def __init__(self, overlay: int = 1) -> None:
        import matplotlib.pyplot as plt

        self.plt = plt
        self.overlay = max(1, overlay)
        self.history: deque[HitFrame] = deque(maxlen=self.overlay)

        plt.ion()
        self.fig, self.axes = plt.subplots(CHANNELS, 1, sharex=True, figsize=(9, 8))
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
            # No waveform in this build; print_hit() already showed the fix.
            self.pump()
            return

        self.history.append(frame)
        scale = VREF / ADC_FULL_SCALE
        vmax = 0.0

        for k in range(self.overlay):
            if k < len(self.history):
                hit = self.history[len(self.history) - 1 - k]
                x = hit.sample_times_ms()
                assert hit.samples is not None
                for ch in range(len(hit.samples)):
                    y = [(raw - MID) * scale for raw in hit.samples[ch]]
                    self.lines[ch][k].set_data(x, y)
                    vmax = max(vmax, max(abs(value) for value in y))
            else:
                for ch in range(CHANNELS):
                    self.lines[ch][k].set_data([], [])

        if vmax <= 0.0:
            vmax = 0.01
        vmax *= 1.1
        for ax in self.axes:
            ax.set_xlim(0.0, frame.duration_s * 1000.0)
            ax.set_ylim(-vmax, vmax)

        title = (
            f"hit seq={frame.seq}  t={frame.time_s:.3f} s  "
            f"window={frame.duration_s * 1000.0:.2f} ms"
        )
        if frame.clipped_channels:
            names = ",".join(f"CH{ch}" for ch in frame.clipped_channels)
            title += f"  clipped: {names}"
        self.axes[0].set_title(title)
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


class LiveScope:
    """Scrolling view of the decimated live stream (DW frames).

    `ylim` fixes every channel to +/- ylim volts, which keeps the trace
    readable while the noise floor changes.  None restores autoscaling.
    """

    def __init__(self, span: float = 5.0, ylim: float | None = None) -> None:
        import matplotlib.pyplot as plt

        self.plt = plt
        self.span = max(0.5, span)
        self.ylim = ylim
        self.t0: float | None = None
        self.last_draw = 0.0
        self.rate_hz = 0.0
        self.t: deque[float] = deque()
        self.v: list[deque[float]] = [deque() for _ in range(CHANNELS)]

        plt.ion()
        self.fig, self.axes = plt.subplots(CHANNELS, 1, sharex=True, figsize=(10, 9))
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
        # A legacy DW frame carries four channels while the scope has five
        # axes; pad the missing one so every deque stays the same length and
        # the trim below can pop all five.  (The v3 firmware never emits DW,
        # but --live is still an advertised option.)
        for ch in range(CHANNELS):
            if ch < len(frame.samples):
                self.v[ch].extend(frame.volts(ch))
            else:
                self.v[ch].extend([0.0] * frame.n)

        cutoff = base - self.span
        while self.t and self.t[0] < cutoff:
            self.t.popleft()
            for ch in range(CHANNELS):
                self.v[ch].popleft()

        wall = time.monotonic()
        if wall - self.last_draw >= 0.2:
            self.last_draw = wall
            self._draw()

    def _draw(self) -> None:
        import numpy as np

        if not self.t:
            return

        t = np.fromiter(self.t, dtype=float, count=len(self.t))
        stride = max(1, len(t) // 500)
        t = t[::stride]

        values = []
        for ch in range(CHANNELS):
            values.append(
                np.fromiter(self.v[ch], dtype=float, count=len(self.v[ch]))[::stride]
            )

        if self.ylim is not None:
            ymax = self.ylim
        else:
            ymax = 0.0
            for y in values:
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
        scale = f", +/-{ymax:g} V" if self.ylim is not None else ""
        self.axes[0].set_title(
            f"live {self.rate_hz / 1000.0:.2f} kS/s/ch, span {self.span:.1f} s"
            f"{scale}"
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
    matches = [p for p in ports if (p.vid, p.pid) in ((VID, PID), (0x0483, 0x5740))]
    if not matches:
        matches = [p for p in ports if p.product and PRODUCT in p.product]
    if not matches:
        matches = [p for p in ports if p.description and "Drum Hit" in p.description]
    if not matches:
        matches = [p for p in ports if p.description and "STM32" in p.description]
    if not matches:
        sys.exit("No drum CDC device found; pass --port COMx")
    if len(matches) > 1:
        listing = ", ".join(
            f"{p.device} ({p.serial_number or 'no serial'})" for p in matches
        )
        sys.exit(f"Multiple drum devices found: {listing}; pass --port")
    return matches[0].device


def print_capture(frame: HitFrame) -> None:
    """One line of per-channel extents for --live --no-plot."""
    if frame.samples is None:
        return
    parts = []
    for ch in range(len(frame.samples)):
        values = frame.samples[ch]
        parts.append(f"CH{ch}={min(values)}..{max(values)}")
    print(f"CAP seq={frame.seq} t={frame.time_s:10.3f}s " + " ".join(parts),
          flush=True)


def snapshot_loop(
    port: str,
    baud: int,
    plot: LivePlot | None,
    rate_hz: float,
    seconds: float = 0.0,
) -> None:
    """Ask the firmware for a window at a fixed rate and display the latest.

    Each CAPTURE latches BUF_WINDOW samples and returns a normal DH event with
    the debug tail, so this works whether or not anything is striking.  The
    command is refused while a real hit window is in flight, which keeps the
    hit path intact; the next period retries.

    The rate is clamped to 1..20 Hz and the serial write has a timeout: a
    typo such as `--rate 10000` must not turn into a CDC flood or a blocking
    write.  Drawing is throttled separately to 5 Hz so a GUI that falls
    behind cannot stall the serial loop.
    """
    rate_hz = min(max(float(rate_hz), 1.0), 20.0)
    period = 1.0 / rate_hz
    draw_period = 0.2                       # never redraw faster than 5 Hz
    parser = FrameParser()
    misses = 0
    warned_tail = False
    warned_capture = False
    last_draw = 0.0
    stop_at = (time.monotonic() + seconds) if seconds > 0.0 else None
    limit = f" for {seconds:g} s" if stop_at is not None else ""
    print(f"live window on {port} at {rate_hz:g} Hz{limit}; Ctrl+C to stop",
          flush=True)

    try:
        link = serial.Serial(port, baud, timeout=0.05, write_timeout=0.2)
    except (serial.SerialException, OSError) as exc:
        sys.exit(f"open {port}: {exc}")

    with link:
        while True:
            if stop_at is not None and time.monotonic() >= stop_at:
                return

            try:
                link.write(b"CAPTURE\n")
            except serial.SerialTimeoutException:
                print(f"write {port}: timeout (firmware not draining the "
                      "CDC OUT endpoint)", file=sys.stderr, flush=True)
                return
            except (serial.SerialException, OSError) as exc:
                print(f"write {port}: {exc}", file=sys.stderr, flush=True)
                return

            deadline = time.monotonic() + period
            seen = False
            while time.monotonic() < deadline:
                data = link.read(8192)
                if not data:
                    # Never spin on an empty read; the timeout is short.
                    time.sleep(0.002)
                    continue

                for frame in parser.feed(data):
                    if not isinstance(frame, HitFrame):
                        continue
                    if frame.samples is None:
                        if not warned_tail:
                            print("no waveform tail in the DH event; build with "
                                  "USB_STREAM_DEBUG_WAVE=1", file=sys.stderr,
                                  flush=True)
                            warned_tail = True
                        continue

                    if plot is not None:
                        now = time.monotonic()
                        if now - last_draw >= draw_period:
                            plot.update(frame)
                            last_draw = now
                    else:
                        print_capture(frame)
                    seen = True

            if plot is not None and not seen:
                plot.pump()

            if seen:
                misses = 0
            else:
                misses += 1
                if misses == 20 and not warned_capture:
                    print("no CAPTURE windows returned; flash the firmware "
                          "with the CAPTURE command", file=sys.stderr,
                          flush=True)
                    warned_capture = True


def stream_loop(
    port: str,
    baud: int,
    plot: LiveScope | None,
    decim: int,
    seconds: float = 0.0,
    record_path: str | None = None,
) -> None:
    """Low-rate debug feed into the scrolling LiveScope.

    Sends STREAM ON once, then consumes DW v2 frames.  At decim 100 the host
    receives ~1 kS/s/ch.  STREAM OFF is sent on exit, including Ctrl+C; the
    optional record file stores the raw bytes for later --live --replay.
    """
    parser = FrameParser()
    stop_at = (time.monotonic() + seconds) if seconds > 0.0 else None
    limit = f" for {seconds:g} s" if stop_at is not None else ""
    last_report = time.monotonic()
    last_warn = time.monotonic()
    warned = False
    seen = False
    frames = 0
    status: StatusFrame | None = None
    last_written: int | None = None
    record = open(record_path, "wb") if record_path else None
    print(f"live stream on {port}, decim {decim}{limit}; Ctrl+C to stop",
          flush=True)
    if plot is not None:
        plot.axes[0].set_title("waiting for DW v2 frames (STREAM ON)")
        plot.pump()

    try:
        link = serial.Serial(port, baud, timeout=0.05, write_timeout=0.2)
    except (serial.SerialException, OSError) as exc:
        sys.exit(f"open {port}: {exc}")

    with link:
        try:
            link.write(cmd_stream_on(decim))
        except (serial.SerialException, OSError) as exc:
            print(f"write {port}: {exc}", file=sys.stderr, flush=True)
            return

        try:
            while True:
                if stop_at is not None and time.monotonic() >= stop_at:
                    return

                data = link.read(8192)
                if not data:
                    time.sleep(0.002)
                    if plot is not None:
                        plot.pump()
                    if (not seen and not warned
                            and time.monotonic() - last_warn > 2.0):
                        warned = True
                        print("no DW v2 frames; flash the firmware with the "
                              "STREAM command", file=sys.stderr, flush=True)
                        if plot is not None:
                            plot.axes[0].set_title(
                                "no DW v2 frames; flash firmware / check STREAM")
                            plot.pump()
                    continue

                if record is not None:
                    record.write(data)

                now = time.monotonic()
                for frame in parser.feed(data):
                    if isinstance(frame, StatusFrame):
                        status = frame
                        continue
                    if not isinstance(frame, WaveFrame):
                        continue
                    seen = True
                    frames += 1
                    if plot is not None:
                        plot.update(frame)
                    elif now - last_report >= 1.0:
                        parts = []
                        for ch in range(len(frame.samples)):
                            values = frame.samples[ch]
                            parts.append(f"CH{ch}={min(values)}..{max(values)}")
                        rate = frames / max(1e-9, now - last_report)
                        counters = ""
                        if status is not None:
                            delta = (0 if last_written is None
                                     else status.written - last_written)
                            last_written = status.written
                            counters = (
                                f" written/s={delta} dropped={status.dropped}"
                                f" adc={status.adc_errors} missed={status.missed}"
                                f" sent={status.sent}"
                                f" usb_drop={status.frames_dropped}")
                        print(f"WAVE {rate:.0f} frames/s seq={frame.seq} "
                              f"n={frame.n} decim={frame.decim} "
                              + " ".join(parts) + counters, flush=True)
                        frames = 0
                        last_report = now
        finally:
            try:
                link.write(cmd_stream_off())
            except (serial.SerialException, OSError):
                pass
            if record is not None:
                record.close()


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
    printer = FramePrinter(realtime=True)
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
                        printer(frame)
            elif kind == "open":
                parser.reset()
                printer.reset()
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
    printer = FramePrinter(realtime=False)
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
                    printer(frame)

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
        help="scrolling debug feed (STREAM ON, 1 kS/s; 3 s); default mode",
    )
    parser.add_argument(
        "--hits",
        action="store_true",
        help="compact hit events only, no waveform",
    )
    parser.add_argument(
        "--snapshot",
        action="store_true",
        help="single 10.24 ms raw window refreshed with CAPTURE, --rate Hz",
    )
    parser.add_argument(
        "--legacy-live",
        action="store_true",
        help="old scrolling DW v1 scope (legacy live-stream firmware)",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=5.0,
        help="CAPTURE requests per second in --snapshot, clamped to 1..20 "
             "(default 5)",
    )
    parser.add_argument(
        "--decim",
        type=int,
        default=100,
        help="full-rate samples per debug point in --live (50..255, "
             "default 100 = 1 kS/s)",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=0.0,
        help="stop --live/--snapshot after N seconds (0 = until Ctrl+C)",
    )
    parser.add_argument(
        "--span",
        type=float,
        default=3.0,
        help="seconds of history in --live/--legacy-live (default 3)",
    )
    parser.add_argument(
        "--ylim",
        type=float,
        default=1.8,
        help="fixed +/- volts on every channel in --live/--legacy-live; "
             "0 = autoscale (default 1.8)",
    )
    parser.add_argument("--record", metavar="FILE", help="save raw bytes (default/live/hits; replay with --live --replay)")
    parser.add_argument(
        "--replay", metavar="FILE", help="parse a recorded stream instead of a port"
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.record and args.replay:
        sys.exit("--record and --replay are mutually exclusive")
    if sum((args.live, args.hits, args.snapshot, args.legacy_live)) > 1:
        sys.exit("--live, --hits, --snapshot and --legacy-live are mutually "
                 "exclusive")
    if args.snapshot and args.record:
        sys.exit("--snapshot does not record; use --live --record")
    if args.rate <= 0.0:
        sys.exit("--rate must be greater than 0")
    if args.seconds < 0.0:
        sys.exit("--seconds must be 0 or greater")
    if not 50 <= args.decim <= 255:
        sys.exit("--decim must be 50..255")
    if args.ylim < 0.0:
        sys.exit("--ylim must be 0 or greater")

    ylim = args.ylim if args.ylim > 0.0 else None
    plot = None

    try:
        if args.replay:
            if args.hits or args.snapshot:
                plot = LivePlot(args.overlay) if args.plot else None
            else:
                plot = LiveScope(args.span, ylim) if args.plot else None
            replay(Path(args.replay), plot)
        elif args.snapshot:
            plot = LivePlot(args.overlay) if args.plot else None
            snapshot_loop(
                find_port(args.port),
                args.baud,
                plot if isinstance(plot, LivePlot) else None,
                args.rate,
                args.seconds,
            )
        elif args.legacy_live:
            plot = LiveScope(args.span, ylim) if args.plot else None
            serial_loop(find_port(args.port), args.baud, plot, args.record)
        elif args.hits:
            plot = LivePlot(args.overlay) if args.plot else None
            serial_loop(find_port(args.port), args.baud, plot, args.record)
        else:
            # Default and --live: the 1 kS/s debug feed.
            plot = LiveScope(args.span, ylim) if args.plot else None
            stream_loop(
                find_port(args.port),
                args.baud,
                plot if isinstance(plot, LiveScope) else None,
                args.decim,
                args.seconds,
                args.record,
            )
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






