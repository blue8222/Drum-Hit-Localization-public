"""Live top-down map of where the stick lands on the drum head.

    py host\\hit_view.py                          # stream from the USB CDC port
    py host\\hit_view.py --port COM5
    py host\\hit_view.py --replay session.bin     # paced replay, window stays open
    py host\\hit_view.py --replay session.bin --fast --save-png frame.png
    py host\\hit_view.py --device-tune            # live command console

The disc is the head, seen from above: 165 mm radius by default (the head of a
13" snare), the twelve 12 mm solver rings as faint guides, the four sensors you
physically tap, and one marker per *positioned* v2 solver event.

`--device-tune` adds a compact command console along the bottom of the window.
It sends arbitrary lines verbatim to the firmware over the CDC OUT endpoint
(`SET SPEED`, `SET OFFSET`, `SET SENSOR`, `SET GATE`, `SET TRIG`, `SAVE`,
`RESET`, ...).  There is no ACK on this channel; the console reports SENT
locally.  Device tuning is live-only: a replay has no chip to talk to.

The map always draws the firmware's raw x/y.  There is no host-side geometry
correction or quadrant scaling - the chip owns the solve and the view only
reports what it received.

Design notes
------------
Intensity is encoded in *both* colour and marker size on purpose.  Colour alone
is the usual choice, but the map has to survive a projector at the back of the
room and the ~8% of the audience with a colour vision deficiency; size alone
reads fine at a glance but loses the "this one was hot" reading.  Carrying both
costs nothing and makes every hit redundant, so a hard strike is unmistakably
bigger *and* hotter.  Size is intensity only - age is carried by alpha alone,
so a large marker always means a hard strike rather than a recent one.

A hard hit rails the ADC at 2048, so `peak` is censored at the top: a linear
map dumps every ordinary accent into one flat band.  The map is a power law
instead,

    u = (peak / 2048) ** 0.45

which spends most of the ramp on 200..1200 where real hits live.  Everything
measurable stops at 0.93 of the ramp; a hit that actually railed is pinned to
1.0 and ringed in white, so "louder than we can measure" never looks the same
as "loudest measurable".

An invalid solve (flags bit 4) gets no map position at all.  The firmware
leaves x_mm/y_mm at zero when the solver fails - that is an uninitialised
struct, not a strike at the centre - so plotting it would invent a location at
the busiest point of the disc and make a dead-centre hit indistinguishable
from a failed fix.  Invalid frames are counted in the card instead, and the
last-hit panel still shows their real onset/tdoa.  For the same reason they
never enter the trail or the ripple: a line drawn to a fabricated point is the
same lie in another form.

Age fades by rank, not by capture time: `frame.time_s` comes from the sample
counter, so it is monotonic inside a recording but has nothing to do with the
wall clock.  Only `time.monotonic()` drives the ripple that fires on each new
hit - `frame.time_s` is never used for animation.
"""

from __future__ import annotations

import argparse
import math
import queue
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import matplotlib
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Circle
from matplotlib.widgets import Button, TextBox

from map_sensors import NOISE_FLOOR_MIN, NOISE_SIGMA
from protocol import (
    ADC_FULL_SCALE,
    CHANNELS,
    FS_HZ,
    INVALID_FLAG,
    LEGACY_VERSION,
    MID,
    PID,
    VID,
    VREF,
    FrameParser,
    HitFrame,
    StatusFrame,
)
from solve import ZONE_COUNT, ZONE_WIDTH_MM, load_amplitude, load_calibration

# --------------------------------------------------------------------------
# look

BG = "#0B0E12"
PANEL = "#121821"
PANEL_EDGE = "#1E2733"
RULE = "#212B37"

INK = "#E9EFF6"          # primary readout text
SOFT = "#B6C4D3"         # secondary
MUTED = "#75859A"        # labels
DIM = "#4A5768"          # hairlines, muted rules
WARN = "#E5A85C"         # legacy / no-fix notes
OK = "#6FA88C"

HEAD_CENTRE = "#202B37"
HEAD_EDGE = "#10161C"
RING = "#4A5C70"          # minor zone guide, blended over the head fill
RING_MAJOR = "#5A6E84"    # every third ring, one step brighter
RIM = "#56697E"
RIM_HI = "#8AA1B6"
SENSOR_GLOW = "#7FA0BE"
SENSOR_CORE = "#C3D1DE"
SENSOR_LABEL = "#A9BACB"
RING_LABEL = "#93A4B5"   # zone numbers: legible, still quieter than a hit

EMBER = LinearSegmentedColormap.from_list(
    "ember",
    [
        (0.00, "#343C86"),   # soft, cool
        (0.25, "#7A4699"),
        (0.50, "#C7557B"),
        (0.72, "#F08A4B"),
        (0.88, "#FFC46A"),
        (1.00, "#FFE1A8"),   # railed: warm gold, ringed in white
    ],
)

# marker geometry (points^2 for scatter, points for markersize).  Size carries
# intensity only; the 1.9 exponent keeps a soft and a hard strike ~2x apart in
# diameter across the peak range real hits occupy.
S_MIN, S_MAX = 36.0, 660.0
SIZE_POWER = 1.9
ALPHA_MIN = 0.14
FADE_POWER = 1.6
RIPPLE_S = 0.75

DEFAULT_HEAD_MM = 165.0
SENSOR_RADIUS_MM = 125.0
SENSOR_ANGLE_DEG = {2: 0.0, 1: 90.0, 0: 180.0, 3: 270.0}

# Same hue order as the monitor's default C0..C3 cycle, lifted for the dark
# panel: the trace is barely a millimetre tall, so the raw cycle colours would
# lose the blue channel against this background.
CH_COLOURS = ("#4F9DE0", "#F2A65A", "#5CC8A0", "#E36A72")

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_CALIB = SCRIPT_DIR / "calib.json"

PNG_DPI = 140
FIG_W, FIG_H = 11.6, 7.4

EM_DASH = "\u2014"
MID_DOT = "\u00b7"
DIAMETER = "\u00d8"

DEVICE_SAVE_COMMAND = "SAVE"


# --------------------------------------------------------------------------
# data


def intensity(peak: int, clipped: bool = False) -> float:
    """Power-law map of a railed-prone ADC peak onto 0..1 (see module docstring).

    A railed event is pinned to the very top of the ramp; everything else stops
    at 0.93, so the loudest measurable strike is still measurably cooler than
    "louder than the ADC can see".
    """
    if clipped:
        return 1.0
    return float(min(0.93, max(0.0, (peak / MID) ** 0.45)))


def onset_ms(frame: HitFrame, ch: int) -> float | None:
    """Arrival time of channel `ch` in milliseconds, or None if it never crossed.

    v2 events carry the firmware onset in full-rate samples.  Legacy v1 frames
    carry only the decimated tail, so the first sample clear of the pre-roll
    noise floor is used instead - the same rule `map_sensors.analyse` applies.
    A v2 ``None`` is authoritative (the channel never crossed) and stays None.
    """
    raw = frame.onset[ch] if ch < len(frame.onset) else None
    if raw is not None and raw != 0xFFFF:
        return raw * 1000.0 / FS_HZ
    if frame.version != LEGACY_VERSION:
        return None
    if frame.samples is None or ch >= len(frame.samples):
        return None

    dev = [abs(value - MID) for value in frame.samples[ch]]
    if not dev:
        return None
    pre = max(8, len(dev) // 5)
    head = sorted(dev[:pre])
    floor = head[len(head) // 2]
    threshold = max(NOISE_FLOOR_MIN, NOISE_SIGMA * floor)
    for index, value in enumerate(dev):
        if value > threshold:
            return index * frame.decim * 1000.0 / FS_HZ
    return None


@dataclass
class Hit:
    seq: int
    x: float
    y: float
    radius: float
    zone: int
    peak: int
    invalid: bool
    clipped: tuple[int, ...]
    residual: int
    onset: tuple[int | None, ...]
    tdoa: tuple[int, ...]
    capture_s: float

    @property
    def u(self) -> float:
        return intensity(self.peak, bool(self.clipped))

    @classmethod
    def from_frame(cls, frame: HitFrame,
                   peak_gain: tuple[float, ...] | None = None) -> "Hit":
        peaks = tuple(frame.peak) + (0,) * (CHANNELS - len(frame.peak))
        if peak_gain is not None and len(peak_gain) == CHANNELS:
            peaks = tuple(p * g for p, g in zip(peaks, peak_gain))
        return cls(
            seq=frame.seq,
            x=float(frame.x_mm),
            y=float(frame.y_mm),
            radius=float(frame.radius_mm),
            zone=frame.zone,
            peak=int(round(max(peaks))),
            invalid=bool(frame.flags & INVALID_FLAG),
            clipped=tuple(frame.clipped_channels),
            residual=frame.residual_mm,
            onset=tuple(frame.onset),
            tdoa=tuple(frame.tdoa),
            capture_s=frame.time_s,
        )


def sensor_positions(calib: Path | None) -> tuple[list[tuple[float, float]], str]:
    """Channel-ordered sensor centres from calib.json, else the documented default."""
    if calib is not None:
        try:
            if Path(calib).is_file():
                points, _ = load_calibration(Path(calib))
                if len(points) >= CHANNELS:
                    return ([(float(x), float(y)) for x, y in points[:CHANNELS]],
                            str(calib))
        except (OSError, ValueError, KeyError, TypeError, SystemExit):
            pass

    points = []
    for ch in range(CHANNELS):
        angle = math.radians(SENSOR_ANGLE_DEG[ch])
        points.append(
            (SENSOR_RADIUS_MM * math.cos(angle), SENSOR_RADIUS_MM * math.sin(angle))
        )
    return points, "built-in geometry"


def _font_stack(candidates: list[str], fallback: str) -> list[str]:
    from matplotlib import font_manager

    installed = {entry.name for entry in font_manager.fontManager.ttflist}
    return [name for name in candidates if name in installed] + [fallback]


def apply_typography() -> None:
    """Editorial serif for the title, humanist sans for readouts, mono for numbers."""
    matplotlib.rcParams["font.family"] = _font_stack(
        ["Segoe UI", "Calibri", "Helvetica Neue"], "DejaVu Sans"
    )
    matplotlib.rcParams["font.monospace"] = _font_stack(
        ["Cascadia Mono", "Consolas", "Lucida Console"], "DejaVu Sans Mono"
    )
    matplotlib.rcParams["font.serif"] = _font_stack(
        ["Cambria", "Georgia", "Constantia"], "DejaVu Serif"
    )
    matplotlib.rcParams["axes.unicode_minus"] = False


# --------------------------------------------------------------------------
# the view


class _SafeTextBox(TextBox):
    """TextBox whose resize handler tolerates matplotlib 3.11 ResizeEvent.

    matplotlib 3.11 wraps ``TextBox._resize`` in a decorator that dereferences
    ``event.inaxes``; ``ResizeEvent`` has no such attribute, so every window
    resize raises from inside the widget callback.  The original handler only
    stops typing, so provide that directly without the decorator.
    """

    def _resize(self, event) -> None:  # noqa: ARG002 - event unused
        self.stop_typing()


class HitView:
    """Figure, disc and readout panel.  Feed it frames, then render()."""

    def __init__(
        self,
        plt,
        *,
        head_radius: float = DEFAULT_HEAD_MM,
        trail: int = 60,
        sensors: list[tuple[float, float]] | None = None,
        mode: str = "",
        interactive: bool = True,
        peak_gain: tuple[float, ...] | None = None,
        device_tune: bool = False,
    ) -> None:
        self.plt = plt
        self.head_radius = float(head_radius)
        self.trail = max(1, int(trail))
        self.sensors = sensors or sensor_positions(None)[0]
        self.mode = mode
        self.interactive = interactive
        self.peak_gain = peak_gain
        self.device_tune = bool(device_tune)
        self.closed = False

        # device command channel.  The sender is `SerialReader.send_line` in
        # live mode; tests inject a plain list.append.  Nothing here opens a
        # second port - the reader owns the one serial object.
        self._device_sender = None
        self.device_send_count = 0
        self.last_device_command = ""
        self._cmd_box = None
        self._cmd_button = None
        self._cmd_status = None

        # session state.  `hits` holds positioned (trusted) fixes only; an
        # invalid solve is counted in `no_fix` and remembered in `last_event`
        # so the readout can still show it, but it never reaches the disc.
        self.hits: deque[Hit] = deque(maxlen=self.trail)
        self.last_event: Hit | None = None
        # raw frame behind last_event, kept for the per-channel onset strip.
        # Legacy v1 frames have no map position but still carry a tail, so this
        # is set before handle() returns early for them.
        self.last_frame: HitFrame | None = None
        self.total = 0
        self.no_fix = 0
        self.legacy = 0
        self.status: StatusFrame | None = None
        self.note = ""
        self.note_colour = WARN
        self.source_note = ""
        self._arrivals: deque[float] = deque(maxlen=256)  # live rate, wall clock
        self._t_first: float | None = None
        self._t_last: float | None = None
        self._last_wall = 0.0

        apply_typography()
        self._build_figure()

    # -- construction ------------------------------------------------------

    def _build_figure(self) -> None:
        self.fig = self.plt.figure(figsize=(FIG_W, FIG_H), facecolor=BG)
        try:
            self.fig.canvas.manager.set_window_title("Drum hit localizer")
        except Exception:  # pragma: no cover - backend dependent
            pass
        self.fig.canvas.mpl_connect("close_event", self._on_close)

        # The device console takes a compact slice at the bottom, so the map and
        # card give up that height only in device mode.  Both stay the same
        # width and keep their square-ish proportions; the disc's equal-aspect
        # box centres itself.
        if self.device_tune:
            self._disc_rect = (0.026, 0.190, 0.518, 0.694)
            self._panel_rect = (0.560, 0.190, 0.414, 0.694)
            self._panel_inner = (0.576, 0.206, 0.382, 0.660)
            self._controls_rect = (0.026, 0.056, 0.948, 0.108)
        else:
            self._disc_rect = (0.026, 0.072, 0.518, 0.812)
            self._panel_rect = (0.560, 0.072, 0.414, 0.812)
            self._panel_inner = (0.576, 0.092, 0.382, 0.772)
            self._controls_rect = None

        self._build_header()
        self._build_disc()
        self._build_panel()
        if self.device_tune:
            self._build_device_console()
        self._build_strip()
        self.render()

    def _build_header(self) -> None:
        self.fig.text(
            0.026, 0.968, "Drum Hit Localizer",
            family="serif", fontsize=20, color=INK, va="top",
        )
        self.fig.text(
            0.027, 0.929, f"STRIKE MAP  {MID_DOT}  4 SENSORS  {MID_DOT}  HYPERBOLIC FIX",
            family="monospace", fontsize=8.0, color=MUTED, va="top",
        )
        self.fig.text(
            0.974, 0.930, f"{DIAMETER} {self.head_radius * 2:.0f} mm HEAD",
            family="monospace", fontsize=8.0, color=DIM, va="top", ha="right",
        )

    # -- disc --------------------------------------------------------------

    def _build_disc(self) -> None:
        ax = self.fig.add_axes(self._disc_rect)
        ax.set_facecolor("none")
        ax.set_axis_off()
        self.ax = ax

        r_head = self.head_radius
        span = r_head * 1.16

        # head: radial vignette, clipped to the disc
        n = 320
        yy, xx = np.mgrid[-1:1:n * 1j, -1:1:n * 1j]
        rr = np.clip(np.hypot(xx, yy), 0.0, 1.0)
        shade = (1.0 - rr ** 1.5) ** 0.8
        head_cmap = LinearSegmentedColormap.from_list(
            "head", [HEAD_EDGE, HEAD_CENTRE]
        )
        image = ax.imshow(
            head_cmap(shade), extent=(-r_head, r_head, -r_head, r_head),
            origin="lower", interpolation="bilinear", zorder=1,
        )
        image.set_clip_path(Circle((0, 0), r_head, transform=ax.transData))

        # imshow re-autoscales and touches the aspect, so pin both after it
        ax.set_xlim(-span, span)
        ax.set_ylim(-span, span)
        ax.set_aspect("equal", adjustable="box")

        # halo / hoop, so the head sits on the page instead of floating
        ax.add_patch(Circle((0, 0), r_head * 1.012, fill=False, ec="#26313D",
                            lw=6.0, alpha=0.55, zorder=0.6))
        ax.add_patch(Circle((0, 0), r_head * 1.042, fill=False, ec="#1C2531",
                            lw=10.0, alpha=0.45, zorder=0.5))

        # lug ticks, every 30 deg, outside the rim.  Offset by 15 deg so no lug
        # sits on a sensor ray: the four sensor callouts own those lanes.
        for k in range(12):
            a = math.radians(15.0 + k * 30.0)
            ax.plot(
                [math.cos(a) * r_head * 1.008, math.cos(a) * r_head * 1.048],
                [math.sin(a) * r_head * 1.008, math.sin(a) * r_head * 1.048],
                color="#26313D", lw=3.0, solid_capstyle="butt", zorder=0.7,
            )

        # zone guides: 12 rings of 12 mm.  Countable, but never louder than the
        # rim: the blended centre of a ring lands ~1.8:1 (minor) / 2.2:1 (major)
        # against the head fill, versus ~2.8:1 for the rim.
        for k in range(1, ZONE_COUNT + 1):
            radius = k * ZONE_WIDTH_MM
            if radius > r_head:
                break
            major = k % 3 == 0
            ax.add_patch(Circle(
                (0, 0), radius, fill=False,
                ec=RING_MAJOR if major else RING,
                lw=1.0 if major else 0.8,
                alpha=0.70 if major else 0.72,
                zorder=2,
            ))

        # ring numbers in the upper-right quadrant: off both sensor axes and
        # off the 45 deg diagonal, where test patterns and stick travel cluster.
        # Secondary information, but it has to be readable: mid slate, not the
        # old near-background DIM.
        diag = math.radians(67.5)
        for k in (4, 8, 12):
            radius = k * ZONE_WIDTH_MM
            if radius > r_head:
                continue
            ax.text(
                math.cos(diag) * radius, math.sin(diag) * radius, f"z{k}",
                fontsize=6.4, color=RING_LABEL, ha="center", va="center",
                zorder=2.5,
                bbox=dict(boxstyle="round,pad=0.2", fc="#161E27", ec="none",
                          alpha=0.95),
            )

        # rim, with a thin lit inner edge for a little bevel
        ax.add_patch(Circle((0, 0), r_head, fill=False, ec=RIM, lw=1.6, zorder=3))
        ax.add_patch(Circle((0, 0), r_head - 1.6, fill=False, ec=RIM_HI,
                            lw=0.5, alpha=0.5, zorder=3.1))

        # centre mark
        ax.plot([-4, 4], [0, 0], color="#46566A", lw=1.0, zorder=3.4)
        ax.plot([0, 0], [-4, 4], color="#46566A", lw=1.0, zorder=3.4)
        ax.add_patch(Circle((0, 0), 2.6, fill=False, ec="#46566A",
                            lw=0.7, alpha=0.8, zorder=3.4))

        # trail, then hits, then sensors
        self._trail = LineCollection([], linewidths=1.0, zorder=4.5,
                                     capstyle="round", joinstyle="round")
        ax.add_collection(self._trail)

        self._scatter = ax.scatter([], [], s=[], marker="o", zorder=6,
                                   linewidths=0.6, clip_on=True)
        self._ring = ax.scatter([], [], s=[], marker="o", facecolors="none",
                                edgecolors=INK, linewidths=1.3, zorder=7)
        self._ripple, = ax.plot([], [], marker="o", ms=10, mfc="none",
                                mec=INK, mew=0.9, zorder=7.2, alpha=0.0)

        self._draw_sensors()

    def _draw_sensors(self) -> None:
        """Pads sit under the data, labels sit outside the rim.

        A strike anywhere out to the rim must be fully visible - the region
        around a sensor is exactly where someone aims during a directional
        test ("hit near CH2"), so the pad glyph can never be allowed to band
        the marker.  It is drawn below the hit markers and the trail stays
        below it.  The channel label is pushed out past the rim, where no hit
        can ever reach it, and a short leader keeps it tied to its own ray.
        """
        ax = self.ax
        r_head = self.head_radius
        for ch, (sx, sy) in enumerate(self.sensors):
            ax.add_patch(Circle((sx, sy), 10.0, fc=SENSOR_GLOW, ec="none",
                                alpha=0.10, zorder=4.6))
            ax.add_patch(Circle((sx, sy), 5.0, fc="#0C1116", ec="#7F93A9",
                                lw=1.0, alpha=0.95, zorder=4.7))
            ax.add_patch(Circle((sx, sy), 2.0, fc=SENSOR_CORE, ec="none", zorder=4.8))

            reach = math.hypot(sx, sy)
            if reach < 1e-6:
                ux, uy = 0.0, 1.0
            else:
                ux, uy = sx / reach, sy / reach

            # leader from the rim out to the label, so the callout is not
            # ambiguous even when a hit covers the pad itself
            ax.plot(
                [ux * r_head * 1.009, ux * r_head * 1.036],
                [uy * r_head * 1.009, uy * r_head * 1.036],
                color="#55697F", lw=1.4, solid_capstyle="butt",
                alpha=0.65, zorder=8.8,
            )
            ax.text(ux * r_head * 1.085, uy * r_head * 1.085, f"CH{ch}",
                    fontsize=8.0, color=SENSOR_LABEL, weight="bold",
                    ha="center", va="center", zorder=9,
                    bbox=dict(boxstyle="round,pad=0.26", fc=BG, ec="none",
                              alpha=0.82))

    # -- side panel --------------------------------------------------------

    def _build_panel(self) -> None:
        card = self.fig.add_axes(self._panel_rect)
        card.set_facecolor(PANEL)
        card.set_xticks([])
        card.set_yticks([])
        for spine in card.spines.values():
            spine.set_color(PANEL_EDGE)
            spine.set_linewidth(0.9)
        card.plot([0.0, 0.30], [0.9965, 0.9965], transform=card.transAxes,
                  color=EMBER(0.72), lw=2.4, solid_capstyle="butt", alpha=0.9)

        p = self.fig.add_axes(self._panel_inner)
        p.set_facecolor("none")
        p.set_axis_off()
        p.set_xlim(0, 1)
        p.set_ylim(0, 1)
        self.panel = p

        def label(x, y, text, **kw):
            return p.text(x, y, text, family="monospace", fontsize=7.2,
                          color=MUTED, va="top", ha="left", **kw)

        label(0.0, 0.985, "TOTAL HITS")
        label(0.560, 0.985, "HITS / SEC")
        label(0.790, 0.985, "NO FIX")
        self._t_total = p.text(0.0, 0.945, "0", fontsize=40, color=INK, va="top",
                               ha="left")
        self._t_rate = p.text(0.560, 0.947, "0.0", fontsize=20, color=SOFT,
                              va="top", ha="left")
        # an invalid solve has no position, so this counter is the only place
        # it appears on the disc side of the card.  Amber once it is non-zero.
        self._t_nofix = p.text(0.790, 0.947, "0", fontsize=20, color=SOFT,
                               va="top", ha="left")

        self._rule(p, 0.850)
        label(0.0, 0.822, "LAST HIT")
        self._t_seq = p.text(1.0, 0.822, "", family="monospace", fontsize=7.2,
                             color=DIM, ha="right", va="top")

        self._t_badge = p.text(
            0.0, 0.762, "NO HITS", fontsize=12.5, color=MUTED, va="center",
            ha="left", weight="bold",
            bbox=dict(boxstyle="round,pad=0.34", fc="#1A2230", ec="#232C38", lw=0.8),
        )
        self._t_badge_sub = p.text(0.34, 0.762, "", family="monospace",
                                   fontsize=7.4, color=MUTED, va="center", ha="left")

        # The device console shortens the card; the five-line key/value block
        # gets a slightly tighter leading and starts a little higher so its
        # last line never reaches the channel section rule below it.
        kv_y = 0.727 if self.device_tune else 0.700
        kv_leading = 1.48 if self.device_tune else 1.62
        self._kv_labels = p.text(
            0.0, kv_y, "x\ny\nradius\nresidual\nclipped",
            family="monospace", fontsize=8.2, color=MUTED, va="top", ha="left",
            linespacing=kv_leading,
        )
        self._kv_values = p.text(
            0.255, kv_y, (EM_DASH + "\n") * 4 + EM_DASH,
            family="monospace", fontsize=8.2, color=INK, va="top", ha="left",
            linespacing=kv_leading,
        )

        self._rule(p, 0.508)
        label(0.0, 0.482, f"CHANNELS {MID_DOT} ONSET / PEAK")
        p.text(1.0, 0.482, "10.24 ms window", family="monospace", fontsize=6.6,
               color=DIM, va="top", ha="right")
        p.text(0.315, 0.458, "onset ms", family="monospace", fontsize=6.6,
               color=DIM, va="top", ha="right")
        p.text(0.445, 0.458, "peak adc", family="monospace", fontsize=6.6,
               color=DIM, va="top", ha="right")
        self._build_onset_strip(p)

        self._rule(p, 0.292)
        label(0.0, 0.266, f"INTENSITY {MID_DOT} PEAK ADC")
        self._build_ramp(p)
        self._build_key(p)

        self._rule(p, 0.076)
        self._t_note = p.text(0.0, 0.050, "", family="monospace", fontsize=7.4,
                              color=WARN, va="top", ha="left")
        self._t_trail = p.text(1.0, 0.050, "", family="monospace", fontsize=7.4,
                               color=DIM, va="top", ha="right")

    def _build_onset_strip(self, p) -> None:
        """Four one-line 10.24 ms sparklines under the last-hit block.

        A full monitor would swamp the card, so each channel gets a single
        strip: label and number on the left, waveform on the right.  The onset
        is a channel-coloured dashed rule (it belongs to that channel) and the
        peak is a warm triangle on the waveform, echoing the intensity ramp's
        gold.  All four strips share one vertical scale for the frame, so the
        sensor that actually took the strike reads biggest instead of every
        row being normalised to itself.
        """
        rows = (0.426, 0.388, 0.350, 0.312)
        self._onset_axes = []
        self._onset_wave = []
        self._onset_onset_line = []
        self._onset_peak_mark = []
        self._onset_on_text = []
        self._onset_peak_text = []
        self._onset_nowave = []

        for ch, y in enumerate(rows):
            colour = CH_COLOURS[ch]
            p.text(0.0, y, f"CH{ch}", family="monospace", fontsize=8.4,
                   color=colour, va="center", ha="left", weight="bold")
            self._onset_on_text.append(p.text(
                0.315, y, EM_DASH, family="monospace", fontsize=8.4,
                color=INK, va="center", ha="right"))
            self._onset_peak_text.append(p.text(
                0.445, y, EM_DASH, family="monospace", fontsize=8.4,
                color=SOFT, va="center", ha="right"))

            ax = p.inset_axes((0.475, y - 0.016, 0.525, 0.032))
            ax.set_facecolor("none")
            ax.set_xlim(0.0, 10.24)
            ax.set_ylim(-0.5, 0.5)
            ax.set_xticks([])
            ax.set_yticks([])
            for spine in ax.spines.values():
                spine.set_visible(False)
            ax.axhline(0.0, color=DIM, lw=0.6, alpha=0.45, zorder=1)
            (wave,) = ax.plot([], [], color=colour, lw=0.9, alpha=0.9,
                              solid_capstyle="round", zorder=2)
            (mark,) = ax.plot([], [], color=colour, lw=1.0, alpha=0.95,
                              linestyle=(0, (1.6, 1.4)), zorder=3)
            (peak,) = ax.plot([], [], linestyle="none", marker="^", ms=4.0,
                              mfc="#FFC46A", mec=BG, mew=0.5, zorder=4)
            nowave = ax.text(0.985, 0.5, "", transform=ax.transAxes,
                             family="monospace", fontsize=6.2, color=DIM,
                             va="center", ha="right",
                             bbox=dict(boxstyle="round,pad=0.14", fc=PANEL,
                                       ec="none", alpha=1.0))
            self._onset_axes.append(ax)
            self._onset_wave.append(wave)
            self._onset_onset_line.append(mark)
            self._onset_peak_mark.append(peak)
            self._onset_nowave.append(nowave)

    def _build_ramp(self, p) -> None:
        cb = p.inset_axes((0.0, 0.198, 1.0, 0.026))
        cb.imshow(np.linspace(0.0, 1.0, 256)[None, :], aspect="auto", cmap=EMBER,
                  extent=(0, 1, 0, 1), origin="lower", interpolation="bilinear")
        cb.set_xlim(0, 1)
        cb.set_ylim(0, 1)
        cb.set_yticks([])
        for side in ("top", "right", "left"):
            cb.spines[side].set_visible(False)
        cb.spines["bottom"].set_color("#2C3746")
        cb.spines["bottom"].set_linewidth(0.8)

        ticks = (200, 512, 1024)
        cb.set_xticks([intensity(t) for t in ticks])
        cb.set_xticklabels([str(t) for t in ticks])
        cb.tick_params(axis="x", colors=MUTED, labelsize=6.2, length=0, pad=3)
        self._ramp_axes = cb

        p.text(0.0, 0.162, "soft", family="monospace", fontsize=6.6, color=DIM,
               va="top", ha="left")
        p.text(1.0, 0.162, "2048 " + MID_DOT + " railed", family="monospace",
               fontsize=6.6, color=DIM, va="top", ha="right")

    def _build_key(self, p) -> None:
        # no "invalid" swatch: an invalid solve has no map position, so the
        # card's NO FIX counter is where it is reported instead
        entries = (
            (0.02, "fix", dict(facecolor=EMBER(0.62), edgecolor="#0B0E12",
                               linewidths=0.6)),
            (0.42, "railed", dict(facecolor=EMBER(1.0), edgecolor="#FFFFFF",
                                  linewidths=1.5)),
        )
        for x, text, style in entries:
            p.scatter([x], [0.100], s=34, marker="o", zorder=3, clip_on=False,
                      **style)
            p.text(x + 0.055, 0.103, text, family="monospace", fontsize=7.0,
                   color=MUTED, va="center", ha="left")

    def _rule(self, p, y: float) -> None:
        p.plot([0, 1], [y, y], color=RULE, lw=0.8, clip_on=False)

    # -- device command console -------------------------------------------

    def _build_device_console(self) -> None:
        """One compact strip: command entry, SEND, SAVE and a status line.

        The console is a pass-through.  Every line typed here goes to the
        firmware verbatim, so the chip's own grammar is the only contract:
        SET SPEED, SET OFFSET, SET SENSOR, SET GATE, SET TRIG, SAVE, RESET, ...
        There is no ACK on this channel, so the status line reports what the
        host sent, not what the chip accepted.
        """
        ctrl = self.fig.add_axes(self._controls_rect)
        ctrl.set_facecolor(PANEL)
        ctrl.set_xlim(0.0, 1.0)
        ctrl.set_ylim(0.0, 1.0)
        ctrl.set_xticks([])
        ctrl.set_yticks([])
        for spine in ctrl.spines.values():
            spine.set_color(PANEL_EDGE)
            spine.set_linewidth(0.9)
        self._controls = ctrl

        ctrl.plot([0.0, 0.075], [0.994, 0.994], transform=ctrl.transAxes,
                  color=EMBER(0.72), lw=2.4, solid_capstyle="butt", alpha=0.9)

        ctrl.text(0.012, 0.800, "DEVICE CONSOLE",
                  family="monospace", fontsize=8.4, color=INK, weight="bold",
                  va="center", ha="left")
        ctrl.text(0.180, 0.800,
                  "live only " + MID_DOT + " raw x/y from firmware "
                  + MID_DOT + " no ACK",
                  family="monospace", fontsize=6.2, color=DIM,
                  va="center", ha="left")
        ctrl.text(0.988, 0.800,
                  "SET SPEED " + MID_DOT + " SET OFFSET " + MID_DOT
                  + " SET SENSOR " + MID_DOT + " SET GATE " + MID_DOT
                  + " SET TRIG " + MID_DOT + " SAVE " + MID_DOT + " RESET",
                  family="monospace", fontsize=5.8, color=DIM,
                  va="center", ha="right")

        ctrl.text(0.012, 0.450, "CMD", family="monospace", fontsize=7.2,
                  color=MUTED, va="center", ha="left", weight="bold")

        cmd_ax = ctrl.inset_axes((0.052, 0.290, 0.600, 0.340))
        box = _SafeTextBox(
            cmd_ax, "", initial="", color="#0E141C", hovercolor="#141C26",
            textalignment="left",
        )
        box.label.set_visible(False)
        box.text_disp.set_fontfamily("monospace")
        box.text_disp.set_fontsize(7.6)
        box.text_disp.set_color(INK)
        try:
            box.cursor.set_color(INK)
        except Exception:  # pragma: no cover - older matplotlib
            pass
        for spine in cmd_ax.spines.values():
            spine.set_color("#2C3746")
            spine.set_linewidth(0.8)
        box.on_submit(self._on_command_submit)
        self._cmd_box = box

        send_ax = ctrl.inset_axes((0.660, 0.290, 0.076, 0.340))
        self._cmd_button = self._style_button(
            Button(send_ax, "SEND", color="#1F2C3A", hovercolor="#2A3B4D"),
            self._send_command_box,
        )

        save_ax = ctrl.inset_axes((0.744, 0.290, 0.076, 0.340))
        self._save_button = self._style_button(
            Button(save_ax, "SAVE", color="#7A4B2A", hovercolor="#9A6036"),
            self._send_save,
        )

        ctrl.text(0.832, 0.450,
                  "Enter sends " + MID_DOT + " SAVE = flash",
                  family="monospace", fontsize=6.2, color=DIM,
                  va="center", ha="left")

        self._cmd_status = ctrl.text(
            0.012, 0.105, "ready " + MID_DOT + " no ACK on this channel",
            family="monospace", fontsize=6.4, color=DIM, va="center", ha="left",
        )

    def _style_button(self, button: Button, action) -> Button:
        button.label.set_fontfamily("monospace")
        button.label.set_fontsize(7.4)
        button.label.set_fontweight("bold")
        button.label.set_color(INK)
        for spine in button.ax.spines.values():
            spine.set_color(PANEL_EDGE)
            spine.set_linewidth(0.8)
        button.on_clicked(action)
        return button

    # -- device command channel -------------------------------------------

    def set_device_sender(self, sender) -> None:
        """Attach a ``callable(str)`` that writes one command line to the chip.

        In live mode the callable is `SerialReader.send_line`, so the reader
        keeps sole ownership of the port.
        """
        self._device_sender = sender if callable(sender) else None
        if self._device_sender is None:
            self._set_command_status("no device sender", WARN)

    def send_device_command(self, command: str) -> bool:
        """Send one firmware command line verbatim (newline added by sender)."""
        line = "" if command is None else str(command).rstrip("\r\n")
        if not line.strip():
            self._set_command_status("empty " + MID_DOT + " nothing sent", WARN)
            return False
        if self._device_sender is None:
            self._set_command_status("no device sender", WARN)
            return False
        if not self._device_write(line):
            self._set_command_status("SEND FAILED", WARN)
            return False
        self.device_send_count += 1
        self.last_device_command = line
        shown = line if len(line) <= 60 else line[:57] + "..."
        self._set_command_status("SENT " + MID_DOT + " " + shown, OK)
        return True

    def _device_write(self, line: str) -> bool:
        sender = self._device_sender
        if sender is None:
            return False
        try:
            result = sender(line)
        except Exception as exc:  # port vanished mid-session
            self._set_command_status(f"SEND FAILED {exc}", WARN)
            return False
        # SerialReader.send_line returns False while the port is still opening;
        # a plain list.append (tests) returns None and counts as success.
        return result is not False

    def _set_command_status(self, text: str, colour: str) -> None:
        if self._cmd_status is None:
            return
        self._cmd_status.set_text(text)
        self._cmd_status.set_color(colour)
        try:
            self.fig.canvas.draw_idle()
        except Exception:  # pragma: no cover - window already gone
            self.closed = True

    def _on_command_submit(self, text) -> None:
        # no parsing here: the firmware owns the grammar and the user is
        # expected to type the same words the commands are documented with
        self.send_device_command("" if text is None else text)

    def _send_command_box(self, _event=None) -> None:
        if self._cmd_box is not None:
            self.send_device_command(self._cmd_box.text)

    def _send_save(self, _event=None) -> None:
        self.send_device_command(DEVICE_SAVE_COMMAND)
    def _build_strip(self) -> None:
        self.fig.add_artist(Line2D([0.026, 0.974], [0.046, 0.046],
                                   transform=self.fig.transFigure,
                                   color=RULE, lw=0.8))
        self._t_health = self.fig.text(
            0.030, 0.021, "", family="monospace", fontsize=7.6, color=MUTED,
            va="bottom", ha="left",
        )
        self._t_dot = self.fig.text(0.0225, 0.0195, "\u25cf", fontsize=7.0,
                                    color=DIM, va="bottom", ha="left")
        self._t_mode = self.fig.text(
            0.974, 0.021, self.mode, family="monospace", fontsize=7.6,
            color=MUTED, va="bottom", ha="right",
        )

    def _on_close(self, _event=None) -> None:
        self.closed = True

    # -- state -------------------------------------------------------------

    def handle(self, frame) -> bool:
        """Absorb one decoded frame.  Returns True when the view changed."""
        if isinstance(frame, HitFrame):
            self.last_frame = frame
            if frame.version == LEGACY_VERSION:
                self.legacy += 1
                self.note = "legacy v1 frame " + MID_DOT + " no position from firmware"
                self.note_colour = WARN
                return True

            hit = Hit.from_frame(frame, self.peak_gain)
            self.total += 1
            if self._t_first is None:
                self._t_first = hit.capture_s
            self._t_last = hit.capture_s
            self.last_event = hit
            self._arrivals.append(time.monotonic())
            self.note = ""

            if hit.invalid:
                # no trusted position: count it, never place it on the map and
                # never let it seed a trail segment or a ripple
                self.no_fix += 1
            else:
                self.hits.append(hit)
                self._last_wall = time.monotonic()

            return True

        if isinstance(frame, StatusFrame):
            self.status = frame
            return True

        return False

    @property
    def rate_hz(self) -> float:
        """Hits per second: wall-clock window when live, capture span on replay."""
        if self.mode.startswith("LIVE") and self._arrivals:
            now = time.monotonic()
            while self._arrivals and now - self._arrivals[0] > 3.0:
                self._arrivals.popleft()
            if len(self._arrivals) < 2:
                return 0.0
            span = now - self._arrivals[0]
            return (len(self._arrivals) - 1) / span if span > 0 else 0.0

        if self._t_first is None or self._t_last is None:
            return 0.0
        span = self._t_last - self._t_first
        if span <= 0 or self.total < 2:
            return 0.0
        return (self.total - 1) / span

    # -- drawing -----------------------------------------------------------

    def render(self) -> None:
        self._render_hits()
        self._render_panel()
        self._render_strip()

    def _render_hits(self) -> None:
        # every Hit in the trail has a trusted position; invalid solves never
        # enter it, so nothing here can invent a location
        hits = list(self.hits)
        n = len(hits)

        if n == 0:
            self._scatter.set_offsets(np.empty((0, 2)))
            self._scatter.set_sizes(np.array([]))
            self._scatter.set_facecolors(np.empty((0, 4)))
            self._scatter.set_edgecolors(np.empty((0, 4)))
            self._trail.set_segments([])
            self._ring.set_offsets(np.empty((0, 2)))
            self._ring.set_sizes(np.array([]))
            self._ripple.set_data([], [])
            return

        # the disc draws the firmware's raw x/y; there is no host-side warp
        xy = np.array([(h.x, h.y) for h in hits], dtype=float)
        warped = xy
        u = np.array([h.u for h in hits], dtype=float)
        clipped = np.array([bool(h.clipped) for h in hits])

        idx = np.arange(n, dtype=float)
        age = (n - 1 - idx) / (n - 1) if n > 1 else np.zeros(1)
        alpha = ALPHA_MIN + (1.0 - ALPHA_MIN) * (1.0 - age) ** FADE_POWER

        # size is intensity and nothing else: age is carried by alpha, so a big
        # marker always means a hard strike, never merely a recent one
        size = S_MIN + S_MAX * u ** SIZE_POWER

        base = EMBER(np.clip(u, 0.0, 1.0))
        face = np.column_stack((base[:, :3], alpha))

        edge = np.empty((n, 4))
        edge_width = np.empty(n)
        for i, is_clipped in enumerate(clipped):
            if is_clipped:
                # railed: a white rim separates "over range" from "loudest seen"
                edge[i] = (1.0, 1.0, 1.0, min(1.0, 0.45 + 0.55 * alpha[i]))
                edge_width[i] = 1.5
            else:
                edge[i] = (0.043, 0.055, 0.071, min(0.9, 0.95 * alpha[i]))
                edge_width[i] = 0.6

        self._scatter.set_offsets(xy)
        self._scatter.set_sizes(size)
        self._scatter.set_facecolors(face)
        self._scatter.set_edgecolors(edge)
        self._scatter.set_linewidths(edge_width)

        # trail: segments coloured by the newer endpoint, held well back
        segments = []
        colours = []
        for i in range(1, n):
            b = hits[i]
            segments.append([tuple(warped[i - 1]), tuple(warped[i])])
            r, g, bl, _ = EMBER(b.u)
            colours.append((r, g, bl, 0.28 * alpha[i]))
        self._trail.set_segments(segments)
        self._trail.set_color(colours)

        # newest trusted fix: a ring so the last strike is unmistakable
        last = hits[-1]
        last_xy = warped[-1]
        self._ring.set_offsets(np.array([last_xy], dtype=float))
        self._ring.set_sizes(np.array([max(float(size[-1]), 60.0) * 2.4]))
        self._ring.set_edgecolors([EMBER(last.u)])

        self._update_ripple(last, last_xy)

    def _update_ripple(self, last: Hit, xy: np.ndarray) -> None:
        if not self.interactive:
            self._ripple.set_data([], [])
            self._ripple.set_alpha(0.0)
            return

        age = time.monotonic() - self._last_wall
        if age < 0 or age > RIPPLE_S:
            self._ripple.set_alpha(0.0)
            return

        progress = age / RIPPLE_S
        r, g, b, _ = EMBER(last.u)
        self._ripple.set_data([xy[0]], [xy[1]])
        self._ripple.set_markersize(11.0 + 58.0 * progress ** 0.65)
        self._ripple.set_markeredgecolor((r, g, b))
        self._ripple.set_alpha(0.55 * (1.0 - progress) ** 1.4)

    def _render_panel(self) -> None:
        total_txt = f"{self.total:,}"
        # keep the headline from shouldering into the two small stats after a
        # long session: 40 pt reads best, but 9 digits at 40 pt do not fit
        self._t_total.set_text(total_txt)
        # the device console shortens the card by ~20%; step the headline down
        # so a six-digit session total cannot collide with the rule below it
        base = 34 if self.device_tune else 40
        self._t_total.set_fontsize(
            base if len(total_txt) <= 3
            else base - 6 if len(total_txt) <= 5
            else base - 13
        )
        self._t_rate.set_text(f"{self.rate_hz:.1f}")
        self._t_nofix.set_text(f"{self.no_fix:,}")
        self._t_nofix.set_color(WARN if self.no_fix else SOFT)

        if self.last_event is None:
            self._t_seq.set_text("")
            self._t_badge.set_text("NO HITS")
            self._t_badge.set_color(MUTED)
            self._t_badge.get_bbox_patch().set_edgecolor("#232C38")
            self._t_badge_sub.set_text("")
            self._kv_values.set_text((EM_DASH + "\n") * 4 + EM_DASH)
        else:
            self._render_last_hit(self.last_event)

        # the strip reads the raw frame, not Hit: onset/peak are per-channel
        # arrays that the map summary does not carry
        self._render_onset_strip(self.last_frame)

        if self.note:
            self._t_note.set_text(self.note)
            self._t_note.set_color(self.note_colour)
        elif self.source_note:
            self._t_note.set_text(self.source_note)
            self._t_note.set_color(DIM)
        elif self.total == 0:
            self._t_note.set_text("waiting for the first hit")
            self._t_note.set_color(DIM)
        else:
            self._t_note.set_text("")
        self._t_trail.set_text(f"trail {len(self.hits)} / {self.trail}")

    def _render_last_hit(self, hit: Hit) -> None:
        self._t_seq.set_text(f"seq {hit.seq}  {MID_DOT}  t {hit.capture_s:6.2f}s")

        if hit.zone == 0xFF or hit.invalid:
            self._t_badge.set_text("NO FIX")
            self._t_badge.set_color(WARN)
            self._t_badge.get_bbox_patch().set_edgecolor("#5A4526")
            self._t_badge_sub.set_text(
                "position untrusted" if hit.invalid else ""
            )
        else:
            self._t_badge.set_text(f"ZONE {hit.zone:02d}")
            self._t_badge.set_color(INK)
            self._t_badge.get_bbox_patch().set_edgecolor("#2C3746")
            self._t_badge_sub.set_text(
                f"{hit.zone * ZONE_WIDTH_MM:.0f}-"
                f"{(hit.zone + 1) * ZONE_WIDTH_MM:.0f} mm"
            )

        residual = "no fix" if hit.residual == 0xFFFF else f"{hit.residual} mm"
        clipped = " ".join(f"CH{ch}" for ch in hit.clipped) or EM_DASH
        if hit.invalid:
            # the firmware's zeros are an uninitialised struct, not a position:
            # showing "0 mm" here would be the same lie the map used to tell
            pos_x = pos_y = pos_r = EM_DASH
        else:
            # readout follows the map: the firmware's raw solver position
            pos_x = f"{hit.x:+7.0f} mm"
            pos_y = f"{hit.y:+7.0f} mm"
            pos_r = f"{hit.radius:7.0f} mm"
        self._kv_values.set_text(
            f"{pos_x}\n{pos_y}\n{pos_r}\n{residual:>7}\n{clipped}"
        )

    def _render_onset_strip(self, frame: HitFrame | None) -> None:
        """Redraw the four sparklines from the last raw frame.

        Marker x values are full-rate times: the firmware onset is already a
        full-rate sample index, while the peak marker comes from the decimated
        tail and is converted with `index * decim`.
        """
        scale = VREF / ADC_FULL_SCALE
        duration_ms = (
            frame.n * frame.decim * 1000.0 / FS_HZ
            if frame is not None and frame.n and frame.decim
            else 1024 * 1000.0 / FS_HZ
        )
        samples = frame.samples if frame is not None else None

        peak_v = 0.0
        if samples is not None:
            for ch in range(min(CHANNELS, len(samples))):
                if samples[ch]:
                    peak_v = max(
                        peak_v,
                        max(abs(value - MID) for value in samples[ch]) * scale,
                    )
        ymax = max(0.02, peak_v * 1.28)

        for ch in range(CHANNELS):
            ax = self._onset_axes[ch]
            ax.set_xlim(0.0, duration_ms)
            ax.set_ylim(-ymax, ymax)

            if frame is None:
                self._onset_on_text[ch].set_text(EM_DASH)
                self._onset_peak_text[ch].set_text(EM_DASH)
                self._onset_wave[ch].set_data([], [])
                self._onset_onset_line[ch].set_data([], [])
                self._onset_peak_mark[ch].set_data([], [])
                self._onset_nowave[ch].set_text("")
                continue

            onset = onset_ms(frame, ch)
            peak_raw = frame.peak[ch] if ch < len(frame.peak) else 0
            self._onset_on_text[ch].set_text(
                EM_DASH if onset is None else f"{onset:.3f}"
            )
            self._onset_peak_text[ch].set_text(f"{peak_raw:,}")

            if samples is not None and ch < len(samples) and samples[ch]:
                step_ms = frame.decim * 1000.0 / FS_HZ
                x = np.arange(len(samples[ch])) * step_ms
                y = (np.asarray(samples[ch], dtype=float) - MID) * scale
                self._onset_wave[ch].set_data(x, y)

                index = int(np.argmax(np.abs(y)))
                self._onset_peak_mark[ch].set_marker("^" if y[index] >= 0 else "v")
                self._onset_peak_mark[ch].set_data([x[index]], [y[index]])
                self._onset_nowave[ch].set_text("")
            else:
                # v2 without a tail: keep the numeric onset/peak but no trace
                self._onset_wave[ch].set_data([], [])
                self._onset_peak_mark[ch].set_data([], [])
                self._onset_nowave[ch].set_text("no waveform")

            if onset is not None and 0.0 <= onset <= duration_ms:
                self._onset_onset_line[ch].set_data([onset, onset],
                                                    [-ymax, ymax])
            else:
                self._onset_onset_line[ch].set_data([], [])

    def _render_strip(self) -> None:
        # DEV marks the command-console state; the map is still raw solver
        # output, but the window now has a live channel to the chip.
        if self.device_tune:
            self._t_mode.set_text(f"{self.mode}  {MID_DOT}  DEV")
        else:
            self._t_mode.set_text(self.mode)
        self._t_mode.set_color(WARN if self.device_tune else MUTED)

        if self.status is None:
            self._t_health.set_text(
                f"written {EM_DASH}    dropped {EM_DASH}    adc_err {EM_DASH}    "
                f"missed {EM_DASH}    sent {EM_DASH}    frames_dropped {EM_DASH}"
            )
            self._t_dot.set_color(DIM)
            return

        s = self.status
        self._t_health.set_text(
            f"written {s.written:,}    dropped {s.dropped}    "
            f"adc_err {s.adc_errors}    missed {s.missed}    "
            f"sent {s.sent}    frames_dropped {s.frames_dropped}"
        )
        bad = s.adc_errors + s.missed + s.frames_dropped + s.dropped
        self._t_dot.set_color(WARN if bad else OK)

    # -- output ------------------------------------------------------------

    def draw(self) -> None:
        try:
            self.fig.canvas.draw_idle()
            self.plt.pause(0.001)
        except Exception:  # pragma: no cover - window already gone
            self.closed = True

    def pump(self, seconds: float = 0.001) -> None:
        try:
            self.plt.pause(max(0.001, seconds))
        except Exception:  # pragma: no cover
            self.closed = True

    def save_png(self, path: Path) -> Path:
        path = Path(path)
        self.render()
        path.parent.mkdir(parents=True, exist_ok=True)
        self.fig.savefig(path, dpi=PNG_DPI, facecolor=BG, edgecolor="none")
        return path

    def hold(self) -> None:
        """Keep the window up until the user closes it."""
        try:
            self.plt.show()
        except KeyboardInterrupt:
            pass

    def close(self) -> None:
        try:
            self.plt.close(self.fig)
        except Exception:  # pragma: no cover
            pass


# --------------------------------------------------------------------------
# transport


class SerialReader(threading.Thread):
    """Owns the CDC port: reads here, writes command lines from the GUI thread.

    The reader is the only object that opens the port; the view gets a
    `send_line` callback so tuning commands share the same connection as the
    hit stream instead of racing a second handle.  pyserial allows a read and
    a write at the same time but not concurrent writers, so `send` takes a
    lock.  `_ser` is assigned only while the port is open and cleared before
    the context manager closes it, so a send during a reconnect is a clean
    `False` rather than an exception on the GUI thread.
    """

    def __init__(self, port: str, baud: int, out: queue.Queue,
                 stop: threading.Event) -> None:
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.out = out
        self.stop = stop
        self._ser = None
        self._write_lock = threading.Lock()

    # -- writes ------------------------------------------------------------

    def send(self, data: bytes) -> bool:
        """Write raw bytes; returns False when the port is not open."""
        with self._write_lock:
            ser = self._ser
            if ser is None or not getattr(ser, "is_open", False):
                return False
            try:
                ser.write(data)
                ser.flush()
            except Exception as exc:  # SerialException / OSError while unplugged
                self.out.put(("error", f"write {self.port}: {exc}"))
                return False
        return True

    def send_line(self, text: str) -> bool:
        """Send one newline-terminated ASCII command line."""
        line = str(text).rstrip("\r\n")
        return self.send((line + "\n").encode("ascii", "replace"))

    def _attach(self, ser) -> None:
        with self._write_lock:
            self._ser = ser

    def _detach(self, ser) -> None:
        with self._write_lock:
            if self._ser is ser:
                self._ser = None

    # -- reads -------------------------------------------------------------

    def run(self) -> None:
        try:
            import serial
        except ImportError:
            self.out.put(("fatal", "pyserial is required: "
                                   "python -m pip install -r host/requirements.txt"))
            self.out.put(("done", None))
            return

        while not self.stop.is_set():
            try:
                ser = serial.Serial(self.port, self.baud, timeout=0.05)
            except (serial.SerialException, OSError) as exc:
                self.out.put(("error", f"cannot open {self.port}: {exc}"))
                if self.stop.wait(1.0):
                    break
                continue

            try:
                with ser:
                    self._attach(ser)
                    try:
                        self.out.put(("open", self.port))
                        while not self.stop.is_set():
                            data = ser.read(4096)
                            if data:
                                self.out.put(("data", data))
                    finally:
                        self._detach(ser)
            except (serial.SerialException, OSError) as exc:
                self.out.put(("error", f"read {self.port}: {exc}"))
                if self.stop.wait(1.0):
                    break

        self.out.put(("done", None))


def find_port(explicit: str | None) -> str:
    if explicit:
        return explicit

    try:
        from serial.tools import list_ports
    except ImportError:
        sys.exit("pyserial is required: python -m pip install -r host/requirements.txt")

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


# --------------------------------------------------------------------------
# modes


def run_replay(view: HitView, args) -> int:
    path = Path(args.replay)
    if not path.is_file():
        sys.exit(f"{path} not found")

    parser = FrameParser()
    hits = 0
    with path.open("rb") as stream:
        while not view.closed:
            chunk = stream.read(8192)
            if not chunk:
                break
            for frame in parser.feed(chunk):
                if view.handle(frame) and isinstance(frame, HitFrame):
                    hits += 1
                    if not args.fast:
                        view.render()
                        view.pump(args.delay)

    view.render()

    if args.save_png:
        out = view.save_png(Path(args.save_png))
        print(f"wrote {out} ({out.stat().st_size:,} bytes)")
        return 0

    print(f"replayed {hits} hit frame(s) from {path} "
          f"({view.total - view.no_fix} positioned, {view.no_fix} invalid, "
          f"{view.legacy} legacy)")
    if args.fast:
        return 0

    view.draw()
    view.hold()
    return 0


def run_live(view: HitView, args) -> int:
    port = find_port(args.port)
    inbox: queue.Queue = queue.Queue()
    stop = threading.Event()
    reader = SerialReader(port, args.baud, inbox, stop)
    # the reader owns the port; the view writes through it, never by opening
    # a second handle on the same COM device
    if view.device_tune:
        view.set_device_sender(reader.send_line)
    reader.start()

    parser = FrameParser()
    dirty = True
    last_draw = 0.0
    frame_budget = 1.0 / 30.0

    try:
        while not view.closed:
            tick = time.monotonic()
            got_data = False

            while True:
                try:
                    kind, payload = inbox.get_nowait()
                except queue.Empty:
                    break

                if kind == "data":
                    got_data = True
                    for frame in parser.feed(payload):
                        if view.handle(frame):
                            dirty = True
                elif kind == "open":
                    parser.reset()
                    dirty = True
                    print(f"connected: {payload}", flush=True)
                elif kind == "error":
                    print(payload, file=sys.stderr, flush=True)
                elif kind == "fatal":
                    sys.exit(payload)
                elif kind == "done":
                    return 0

            now = time.monotonic()
            if dirty and (got_data or now - last_draw > 0.2):
                view.render()
                view.draw()
                last_draw = now
                dirty = False
            else:
                view.pump(0.005)

            time.sleep(max(0.0, frame_budget - (time.monotonic() - tick)))
    finally:
        stop.set()
        reader.join(timeout=2.0)

    return 0


# --------------------------------------------------------------------------
# entry point


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="hit_view.py",
        description="Live top-down map of drum hits: position, intensity, health.",
    )
    parser.add_argument("--port", help="CDC port; auto-detected by VID/PID when omitted")
    parser.add_argument("--baud", type=int, default=115200,
                        help="accepted for convenience; USB CDC ignores it")
    parser.add_argument("--replay", metavar="FILE",
                        help="parse a recorded stream instead of a port")
    parser.add_argument("--fast", action="store_true",
                        help="replay every frame with no pacing, then exit")
    parser.add_argument("--save-png", metavar="PATH",
                        help="render the final state to a PNG and exit (headless)")
    parser.add_argument("--trail", type=int, default=60,
                        help="hits kept on the disc; older ones fall off (default 60)")
    parser.add_argument("--head-radius", type=float, default=DEFAULT_HEAD_MM,
                        help="drum head radius in mm (default 165, a 13\" snare)")
    parser.add_argument("--calib", metavar="FILE", default=str(DEFAULT_CALIB),
                        help="sensor map; defaults to calib.json next to this script")
    parser.add_argument("--delay", type=float, default=0.10,
                        help="seconds between hits in a paced replay (default 0.10)")
    parser.add_argument("--device-tune", action="store_true",
                        help="show the live device command console "
                             "(sends SET .../SAVE/RESET to the chip); "
                             "live capture only")
    return parser


def _headless_backend() -> bool:
    name = matplotlib.get_backend().lower()
    return name.startswith(("agg", "pdf", "ps", "svg", "template", "cairo"))


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.replay and not Path(args.replay).is_file():
        sys.exit(f"{args.replay} not found")
    if args.device_tune and args.replay:
        sys.exit("--device-tune is live-capture only; it cannot be used "
                 "with --replay (there is no chip to send commands to)")
    if args.device_tune and args.fast:
        sys.exit("--device-tune needs the live window; "
                 "drop --fast (or use --save-png for a headless view)")
    if args.trail < 1:
        sys.exit("--trail must be at least 1")
    if args.head_radius < 20.0:
        sys.exit("--head-radius must be at least 20 mm")

    wants_window = not (args.save_png or args.fast)
    if wants_window and _headless_backend():
        sys.exit("no display available; use --fast --save-png PATH to render headlessly")

    if args.save_png or args.fast:
        matplotlib.use("Agg", force=True)

    import matplotlib.pyplot as plt

    sensors, source = sensor_positions(Path(args.calib) if args.calib else None)
    peak_gain = None
    if args.calib and Path(args.calib).is_file():
        try:
            peak_gain = load_amplitude(Path(args.calib))
        except (OSError, ValueError, KeyError, TypeError):
            peak_gain = None
    mode = f"REPLAY {MID_DOT} {Path(args.replay).name}" if args.replay else "LIVE"

    view = HitView(
        plt,
        head_radius=args.head_radius,
        trail=args.trail,
        sensors=sensors,
        mode=mode,
        interactive=wants_window,
        peak_gain=peak_gain,
        device_tune=args.device_tune,
    )

    if source == "built-in geometry":
        view.source_note = "calib.json not found " + MID_DOT + " nominal sensors"
    if peak_gain is not None:
        view.source_note = (
            view.source_note + " " + MID_DOT + " amp cal"
            if view.source_note else "amp cal"
        )

    try:
        if args.device_tune and args.save_png:
            # headless console view: no chip, no live loop, just the strip
            out = view.save_png(Path(args.save_png))
            print(f"wrote {out} ({out.stat().st_size:,} bytes)")
            return 0
        if args.replay:
            return run_replay(view, args)
        return run_live(view, args)
    except KeyboardInterrupt:
        return 0
    finally:
        if wants_window:
            view.close()


if __name__ == "__main__":
    raise SystemExit(main())
