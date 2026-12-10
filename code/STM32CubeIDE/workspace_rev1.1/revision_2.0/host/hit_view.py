"""Live top-down map of where the stick lands on the drum head.

    py host\\hit_view.py                          # stream from the USB CDC port
    py host\\hit_view.py --port COM5
    py host\\hit_view.py --replay session.bin     # paced replay, window stays open
    py host\\hit_view.py --replay session.bin --fast --save-png frame.png
    py host\\hit_view.py --fade 4.0               # hits live four seconds
    py host\\hit_view.py --halfwave-test          # centre half-wave radial test

`--halfwave-test` adds a readout and a dashed ring for the centre sensor's
half-wave radial estimate (the ``DH`` v3 field at offset 22).  A model ships in
``halfwave_model.json``; it may carry a ``direction_models`` set, in which case
the curve is selected from the hit's TDOA bearing, otherwise the global curve
is used.  TDOA is trusted inside ``[tdoa_min_mm, tdoa_max_mm]``.  The half-wave is a
fallback only outside that range, and only when its mapped radius is inside the
calibrated band.  In test mode the ring is drawn at the half-wave fallback
radius.  Without a model the width is shown in samples and the ring is hidden.

In normal mode a hit whose TDOA radius is outside the trusted range and whose
centre half-wave maps inside the calibrated band is drawn as a plain concentric
ring at that radius instead of the filled marker, so the two are easy to tell
apart.  Inside the TDOA range the TDOA marker stays.  A missing model means no
ring is drawn.

The disc is the head, seen from above: 177.8 mm radius by default (a 14" head,
matching ``HIT_HEAD_RADIUS_MM``; the device's ``DP`` frame overrides it), the
zone bands of the active mapping, the four sensors you physically tap, and one
marker per *positioned* v2 solver event.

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

A low-confidence position (flags bit 7) is a guess the firmware made when the
solver could not give a clean fix: the radius was clamped to the rim, an onset
was cut off by the window edge, the residual gate was missed, or fewer than
three channels crossed.  It is still placed on the map, but drawn hollow with an
amber edge and labelled `LOW CONFIDENCE`, so it never looks like a solved fix.
An invalid frame (flags bit 5) has no position at all: it is either a ring-down
echo or a window below the `MINPEAK` amplitude gate.  It is counted under
`ECHOES`, never placed and never given a trail segment.  It also does not
replace the last positioned hit on the card, so a guessed marker still fading
on the disc is never contradicted by a "no position" badge.

Age is wall-clock age.  Every hit records `time.monotonic()` when it arrives,
and its alpha decays from fully opaque to zero over `--fade` seconds (default
2.5).  Once a hit is older than that lifetime it is dropped from the model
entirely, so it stops contributing to the trail as well as the markers.  The
ripple uses the same clock.  `frame.time_s` still comes from the sample
counter, so it is only ever displayed, never used for animation.

Mapping and runtime controls
----------------------------
The device computes zone->MIDI notes, so the view mirrors its mapping rather
than inventing one.  The firmware reports the active mode, division count and
head radius in a ``DP`` params frame; on connect the view sends ``GET PARAMS``
and applies the reply.  Zone bands are drawn for the current mapping - radial
rings for ``RADIAL``, vertical strips for ``LINEAR``, angular sectors for
``SLICES`` - and the band containing the most recent hit is highlighted with
the same wall-clock fade.

Keys (live or replay; with no port open they only change local state):

    m       cycle RADIAL / LINEAR / SLICES
    + / -   more / fewer divisions
    [ / ]   lower / higher note base
    c       cycle MIDI channel 1..16
    k       toggle MIDI on / off
    s       save the runtime block to device flash
    q / Esc quit (closing the window does the same)

The card's CONTROLS row has the same actions as clickable buttons: NOTE and
ZONES arrows, the RADIAL / LINEAR / SLICES map toggle, and SAVE.  In a replay
they change the host state only; in a live session they are sent as SET
commands.

`--record FILE` writes the raw stream while live.  It is flushed on every read,
so the capture is complete even if the window is killed rather than closed.

Every edit is sent as one newline-terminated command on the CDC OUT endpoint
(``SET MAP``, ``SET DIV``, ``SET NOTE``, ``SET CHAN``, ``SET MIDI``).  Sends go
through a queue drained by the reader thread, so the UI never blocks on the
serial link.
"""

from __future__ import annotations

import argparse
import json
import math
import queue
import signal
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import matplotlib
from matplotlib.colors import LinearSegmentedColormap, to_rgba
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Rectangle, Wedge
from matplotlib.widgets import Button

from direction_scale import (
    DEFAULT_SCALES_Q8,
    DEFAULT_START_MM,
    multiplier_for_point,
    scales_from_names,
)
from halfwave import HALF_WAVE_SCALE, DirectionModelSet, HalfWaveModel
from protocol import (
    CHANNELS,
    FS_HZ,
    LEGACY_VERSION,
    MID,
    PID,
    PRODUCT,
    TDOA_CHANNELS,
    VID,
    DeviceParams,
    DirectionFrame,
    FrameParser,
    HitFrame,
    ParamsFrame,
    StatusFrame,
    ZoneRadiiFrame,
    cmd_get_params,
    cmd_get_direction,
    cmd_get_zone_radii,
    cmd_set_channel,
    cmd_set_divisions,
    cmd_set_map,
    cmd_set_midi,
    cmd_set_note,
    cmd_set_zone_radii,
    encode_command,
)
from solve import ZONE_COUNT, ZONE_WIDTH_MM, load_calibration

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
RIM = "#56697E"
RIM_HI = "#8AA1B6"
SENSOR_GLOW = "#7FA0BE"
SENSOR_CORE = "#C3D1DE"
SENSOR_LABEL = "#A9BACB"
HALF = "#71CFDC"          # half-wave test overlay: distinct from ember and amber

# The wire carries the radius as whole millimetres and the host model is a
# slightly different fit from the firmware's compile-time table, so "the
# reported radius is the half-wave radius" is a near-equality, never exact.
# A measured half-wave radius at or above this is used as the hit's radius: the
# hit is drawn as a cyan ring at that radius instead of a filled marker.  Below
# it the half-wave is too close to the centre to be a useful radius, so the TDOA
# fix keeps the marker.
HALF_WAVE_TDOA_MIN_MM = 0.0
HALF_WAVE_TDOA_MAX_MM = 100.0
HALF_WAVE_BAND_MIN_MM = 100.0
HALF_WAVE_BAND_MAX_MM = 177.8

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
FADE_POWER = 1.6
RIPPLE_S = 0.75
DEFAULT_FADE_S = 2.5

DEFAULT_HEAD_MM = 177.8     # matches HIT_HEAD_RADIUS_MM in hit_geom.h (14" head)
SENSOR_RADIUS_MM = 125.72   # 4.9497 in: sensor distance from the centre
SENSOR_ANGLE_DEG = {0: 90.0, 1: 180.0, 2: 270.0, 3: 0.0}

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_CALIB = SCRIPT_DIR / "calib.json"
DEFAULT_HALF_MODEL = SCRIPT_DIR / "halfwave_model.json"

PNG_DPI = 140
FIG_W, FIG_H = 11.6, 7.4

EM_DASH = "\u2014"
MID_DOT = "\u00b7"
DIAMETER = "\u00d8"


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


def fade_alpha(age_s: float, fade_s: float = DEFAULT_FADE_S) -> float:
    """Wall-clock fade: 1 at receipt, strictly decreasing to 0 at the lifetime.

    The exponent is the old ``FADE_POWER`` shaping, kept because it holds a
    marker readable for most of its life instead of washing out immediately.
    Ages at or beyond the lifetime return 0; callers also drop those hits from
    the model so they no longer contribute to the trail.
    """
    if fade_s <= 0:
        return 0.0
    t = min(1.0, max(0.0, age_s / fade_s))
    return float((1.0 - t) ** FADE_POWER)


def zone_bands(
    mode: str,
    divisions: int,
    head_radius_mm: float,
    radial_radii_mm=None,
) -> list[tuple[float, float]]:
    """Band boundaries for the current mapping, one ``(low, high)`` per zone.

    ``RADIAL`` bands are concentric rings measured from the centre.  With
    ``radial_radii_mm`` they use those explicit boundaries (the last zone
    extends to the head edge); otherwise they split the radius evenly.
    ``LINEAR`` bands are vertical strips across the head's full width, so they
    run from ``-r`` to ``+r``.  ``SLICES`` bands are angular sectors in degrees,
    CCW from +x, so the first is ``(0, 360 / n)`` and the last ends at 360.
    Boundaries are returned in axis order, low to high.
    """
    r = float(head_radius_mm)
    if mode.strip().upper() == "RADIAL" and radial_radii_mm:
        edges = [0.0]
        edges.extend(float(value) for value in radial_radii_mm)
        edges.append(r)
        return [
            (edges[index], edges[index + 1])
            for index in range(len(edges) - 1)
        ]

    n = max(1, int(divisions))
    if mode.strip().upper() == "LINEAR":
        step = 2.0 * r / n
        return [(-r + k * step, -r + (k + 1) * step) for k in range(n)]
    if mode.strip().upper() == "SLICES":
        step = 360.0 / n
        return [(k * step, (k + 1) * step) for k in range(n)]
    step = r / n
    return [(k * step, (k + 1) * step) for k in range(n)]


def expire_hits(hits: deque["Hit"], now_s: float, fade_s: float) -> int:
    """Drop hits at or beyond the fade lifetime, oldest first.

    Hits are appended in receipt order, so a prefix scan is enough.  Returns
    the number removed.  Expiry is real removal, not alpha = 0: an expired hit
    must stop drawing trail segments and stop occupying the ``--trail`` cap.
    """
    dropped = 0
    while hits and (now_s - hits[0].received_s) >= fade_s:
        hits.popleft()
        dropped += 1
    return dropped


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
    received_s: float = 0.0
    half_wave_q8: int = 0
    low_conf: bool = False

    @property
    def u(self) -> float:
        return intensity(self.peak, bool(self.clipped))

    @property
    def half_wave_samples(self) -> float | None:
        """Centre-sensor first half-wave, in full-rate samples, or None.

        The v3 event carries the firmware measurement at offset 22 in
        1/8-sample units; 0 means it was not measured (no crossing, or the
        centre channel railed somewhere in the window).
        """
        if not self.half_wave_q8:
            return None
        return self.half_wave_q8 / HALF_WAVE_SCALE

    def alpha(self, now_s: float, fade_s: float = DEFAULT_FADE_S) -> float:
        return fade_alpha(now_s - self.received_s, fade_s)

    @classmethod
    def from_frame(
        cls, frame: HitFrame, received_s: float | None = None
    ) -> "Hit":
        # Only the TDOA channels carry geometry, so only they may set the
        # marker's colour/size: the aux channel has no position and can be the
        # loudest input on a strike, which would misrepresent a fix computed
        # from the other four.
        peaks = tuple(frame.peak)[:TDOA_CHANNELS]
        peaks = peaks + (0,) * (TDOA_CHANNELS - len(peaks))
        return cls(
            seq=frame.seq,
            x=float(frame.x_mm),
            y=float(frame.y_mm),
            radius=float(frame.radius_mm),
            zone=frame.zone,
            peak=int(max(peaks)),
            invalid=frame.solver_invalid,
            clipped=tuple(frame.clipped_channels),
            residual=frame.residual_mm,
            onset=tuple(frame.onset),
            tdoa=tuple(frame.tdoa),
            capture_s=frame.time_s,
            received_s=time.monotonic() if received_s is None else float(received_s),
            half_wave_q8=frame.half_wave_q8,
            low_conf=frame.low_confidence,
        )


def _halfwave_estimator(hit: Hit,
                        model: HalfWaveModel | DirectionModelSet | None):
    """The single curve to use for this hit (per-direction or global)."""
    if isinstance(model, DirectionModelSet):
        if hit.x == 0.0 and hit.y == 0.0:
            return model.fallback
        return model.model_for_bearing(math.degrees(math.atan2(hit.y, hit.x)))
    return model


def half_wave_estimate(
    hit: Hit,
    model: HalfWaveModel | DirectionModelSet | None,
    head_radius: float,
    *,
    tdoa_min_mm: float | None = None,
    tdoa_max_mm: float | None = None,
    band_mm: tuple[float, float] | None = None,
) -> tuple[float | None, str]:
    """Radial estimate from the centre half-wave, plus whether it is usable.

    The model maps width (samples) to radius (mm), non-increasing.  A
    ``DirectionModelSet`` selects the curve from the hit's TDOA bearing.
    TDOA is trusted inside ``[tdoa_min_mm, tdoa_max_mm]``; the half-wave is
    only a fallback outside that range.  Statuses:

      unmeasured   the firmware reported 0 (clip / no crossing)
      no_model     a width exists but no width->radius model is loaded
      tdoa_zone    the TDOA fix is inside its trusted range, so it stands
      out_of_band  the width maps outside the model's calibrated band
      ok           the estimate is in the band and may be used
    """
    width = hit.half_wave_samples
    if width is None:
        return None, "unmeasured"
    estimator = _halfwave_estimator(hit, model)
    if estimator is None:
        return None, "no_model"

    tdoa_min = 0.0 if tdoa_min_mm is None else tdoa_min_mm
    tdoa_max = 100.0 if tdoa_max_mm is None else tdoa_max_mm
    if (not hit.invalid
            and tdoa_min <= hit.radius <= tdoa_max):
        return None, "tdoa_zone"

    radius = min(max(float(estimator.radius(width)), 0.0), float(head_radius))
    if band_mm is not None:
        # Reject widths outside the fitted range as well as radii outside the
        # band: a width below the smallest breakpoint clamps to the first
        # radius, which would otherwise look like a valid in-band estimate.
        if not (estimator.widths[0] <= float(width) <= estimator.widths[-1]):
            return None, "out_of_band"
        if not (band_mm[0] <= radius <= band_mm[1]):
            return None, "out_of_band"
    return radius, "ok"


def half_wave_radius(hit: Hit,
                     model: HalfWaveModel | DirectionModelSet | None,
                     head_radius: float, **kwargs) -> float | None:
    """Radial prediction from the centre half-wave, or None (see estimate)."""
    return half_wave_estimate(hit, model, head_radius, **kwargs)[0]


def half_wave_fused_radius(
    hit: Hit,
    model: HalfWaveModel | DirectionModelSet | None,
    head_radius: float,
    *,
    band_mm: tuple[float, float] | None = None,
    tdoa_min_mm: float | None = None,
    tdoa_max_mm: float | None = None,
) -> float | None:
    """Radius the centre half-wave contributes, or ``None`` when TDOA stands.

    TDOA is trusted inside ``[tdoa_min_mm, tdoa_max_mm]``.  Only when the TDOA
    radius is outside that range does the half-wave become a fallback: if its
    width maps inside the model band, that radius is used and the TDOA marker
    is not drawn.  A ``DirectionModelSet`` selects the curve from the TDOA
    bearing.

    The measurement itself still has to be trustworthy: a valid hit, an
    unclipped centre channel, and a width inside the fitted table.  A missing
    model returns ``None`` - no ring rather than a misleading guess.
    """
    if hit.invalid or hit.radius <= 0.0:
        return None
    if TDOA_CHANNELS in hit.clipped:
        return None
    tdoa_min = 0.0 if tdoa_min_mm is None else tdoa_min_mm
    tdoa_max = 100.0 if tdoa_max_mm is None else tdoa_max_mm
    if tdoa_min <= hit.radius <= tdoa_max:
        return None
    estimator = _halfwave_estimator(hit, model)
    if estimator is None:
        return None
    width = hit.half_wave_samples
    if width is None:
        return None
    # ``half_wave_estimate`` only applies the table check when a band is given,
    # so repeat it here to keep the gate faithful on its own.
    if not (estimator.widths[0] <= float(width) <= estimator.widths[-1]):
        return None

    half, status = half_wave_estimate(
        hit, model, head_radius,
        tdoa_min_mm=tdoa_min, tdoa_max_mm=tdoa_max, band_mm=band_mm,
    )
    if half is None or status != "ok":
        return None
    return half


def half_wave_is_fused(
    hit: Hit,
    model: HalfWaveModel | None,
    head_radius: float,
    **kwargs,
) -> bool:
    """True when the reported radius came from the centre half-wave sensor."""
    return half_wave_fused_radius(hit, model, head_radius, **kwargs) is not None


def max_note_base(divisions: int) -> int:
    """Highest note_base that keeps base + zones - 1 <= 127."""
    return max(0, 128 - max(1, int(divisions)))


def max_divisions(note_base: int) -> int:
    """Most zones that fit between note_base and note 127 (device max 32)."""
    return max(1, min(32, 128 - max(0, int(note_base))))


def sensor_positions(calib: Path | None) -> tuple[list[tuple[float, float]], str]:
    """Channel-ordered sensor centres from calib.json, else the documented default."""
    if calib is not None:
        try:
            if Path(calib).is_file():
                points, _ = load_calibration(Path(calib))
                if len(points) >= TDOA_CHANNELS:
                    return ([(float(x), float(y)) for x, y in points[:TDOA_CHANNELS]],
                            str(calib))
        except (OSError, ValueError, KeyError, TypeError, SystemExit):
            pass

    points = []
    for ch in range(TDOA_CHANNELS):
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
        fade: float = DEFAULT_FADE_S,
        halfwave_test: bool = False,
        halfwave_model: HalfWaveModel | DirectionModelSet | None = None,
        halfwave_provisional: bool = False,
        halfwave_tdoa_min: float | None = None,
        halfwave_tdoa_max: float | None = None,
        halfwave_band: tuple[float, float] | None = None,
        direction_scales_q8: tuple[int, ...] | None = None,
    ) -> None:
        self.plt = plt
        self.head_radius = float(head_radius)
        self.trail = max(1, int(trail))
        self.sensors = sensors or sensor_positions(None)[0]
        self.mode = mode
        self.interactive = interactive
        self.fade = max(0.01, float(fade))
        self.halfwave_test = bool(halfwave_test)
        self.halfwave_model = halfwave_model
        self.halfwave_provisional = bool(halfwave_provisional)
        self.halfwave_tdoa_min = halfwave_tdoa_min
        self.halfwave_tdoa_max = halfwave_tdoa_max
        self.halfwave_band = halfwave_band
        self.direction_scales_q8 = (
            tuple(direction_scales_q8) if direction_scales_q8 is not None
            else tuple(DEFAULT_SCALES_Q8)
        )
        self.closed = False

        # mirror of the device's runtime configuration; replaced wholesale by
        # each DP frame and updated optimistically after a SET command
        # Start from the firmware's compile-time defaults; the DP frame that is
        # requested on connect replaces them with the device's saved record.
        self.params = DeviceParams(
            divisions=ZONE_COUNT,
            note_base=36,
            channel=10,
            midi_enabled=True,
            head_radius_mm=self.head_radius,
            zone_width_mm=ZONE_WIDTH_MM,
        )
        self.writer: "CommandWriter | None" = None
        self._band_patches: list = []
        self._band_ranges: list[tuple[float, float]] = []
        self.zone_radii_mm: list[float] | None = None

        # session state.  `hits` holds positioned (trusted) fixes only; an
        # invalid solve is counted in `no_fix` and remembered in `last_event`
        # so the readout can still show it, but it never reaches the disc.
        self.hits: deque[Hit] = deque(maxlen=self.trail)
        self.last_event: Hit | None = None
        self.total = 0
        self.no_fix = 0
        self.no_half = 0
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
        try:
            self.fig.canvas.mpl_connect("key_press_event", self._on_key)
        except Exception:  # pragma: no cover - backend dependent
            pass

        self._build_header()
        self._build_disc()
        self._build_panel()
        self._build_strip()
        self.render()

    def _build_header(self) -> None:
        self.fig.text(
            0.026, 0.968, "Drum Hit Localizer",
            family="serif", fontsize=20, color=INK, va="top",
        )
        self.fig.text(
            0.027, 0.929,
            (f"HALF-WAVE TEST {MID_DOT} CENTRE SENSOR {MID_DOT} RADIAL OBSERVABLE"
             if self.halfwave_test else
             f"STRIKE MAP  {MID_DOT}  4 SENSORS  {MID_DOT}  HYPERBOLIC FIX"),
            family="monospace", fontsize=8.0, color=MUTED, va="top",
        )
        self._t_head = self.fig.text(
            0.974, 0.930, f"{DIAMETER} {self.head_radius * 2:.0f} mm HEAD",
            family="monospace", fontsize=8.0, color=DIM, va="top", ha="right",
        )
        self._t_params = self.fig.text(
            0.974, 0.898, "", family="monospace", fontsize=7.6,
            color=SOFT, va="top", ha="right",
        )

    # -- disc --------------------------------------------------------------

    def _build_disc(self) -> None:
        ax = self.fig.add_axes((0.026, 0.072, 0.518, 0.812))
        self.ax = ax
        self._draw_disc()

    def _draw_disc(self) -> None:
        """(Re)draw the head, zone bands and hit artists for the current radius."""
        ax = self.ax
        ax.clear()
        ax.set_facecolor("none")
        ax.set_axis_off()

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

        # zone bands for the active mapping, behind the markers
        self._draw_bands(ax, r_head)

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
        self._ripple, = ax.plot([], [], marker="o", ms=10, mfc="none",
                                mec=INK, mew=0.9, zorder=7.2, alpha=0.0)

        # a hit whose radius came from the half-wave is a plain ring at that
        # radius instead of the usual filled marker
        self._fused_rings: list[Circle] = []

        if self.halfwave_test:
            # test overlay: the radial guess as a dashed ring, plus a fixed-angle
            # needle so the distance reads as a position without implying a
            # direction (the half-wave sensor has no bearing).
            self._half_ring = Circle((0.0, 0.0), 1.0, fill=False, ec=HALF,
                                     lw=1.2, ls=(0.0, (4.0, 3.0)),
                                     zorder=5.4, alpha=0.0)
            ax.add_patch(self._half_ring)
            self._half_needle, = ax.plot(
                [], [], color=HALF, lw=1.0, alpha=0.0, zorder=5.35,
                solid_capstyle="round",
            )
            self._half_dot, = ax.plot(
                [], [], marker="o", ms=4.5, mfc=HALF, mec="none",
                alpha=0.0, zorder=5.45,
            )
            self._half_label = ax.text(
                0.0, 1.0, "", family="monospace", fontsize=7.2, color=HALF,
                ha="center", va="bottom", zorder=5.5, alpha=0.0,
            )

        self._draw_sensors()

    def _draw_bands(self, ax, r_head: float) -> None:
        """Guide fills for every zone of the current mapping.

        The patches live behind the hit markers so a strike is never obscured.
        They are rebuilt only when the mapping, division count or head radius
        changes; ``_render_bands`` just retints the highlighted one each frame.
        """
        mode = self.params.mapping
        self._band_ranges = zone_bands(
            mode, self.params.divisions, r_head, self.zone_radii_mm
        )
        self._band_patches = []
        self._band_base_alpha = []
        clip = Circle((0, 0), r_head, transform=ax.transData)

        for index, (low, high) in enumerate(self._band_ranges):
            base_alpha = 0.052 if index % 2 == 0 else 0.034
            self._band_base_alpha.append(base_alpha)
            fill = (0.24, 0.31, 0.39, base_alpha)
            if mode == "LINEAR":
                patch = Rectangle(
                    (low, -r_head), max(0.0, high - low), 2.0 * r_head,
                    facecolor=fill, edgecolor=RING, lw=0.7, alpha=1.0,
                    zorder=2.2,
                )
                patch.set_clip_path(clip)
            elif mode == "SLICES":
                patch = Wedge(
                    (0.0, 0.0), r_head, low, high,
                    facecolor=fill, edgecolor=RING, lw=0.7, alpha=1.0,
                    zorder=2.2,
                )
            else:
                patch = Wedge(
                    (0.0, 0.0), max(1e-6, high), 0.0, 360.0,
                    width=max(0.0, high - low),
                    facecolor=fill, edgecolor=RING, lw=0.7, alpha=1.0,
                    zorder=2.2,
                )
            ax.add_patch(patch)
            self._band_patches.append(patch)

    def _rebuild_bands(self) -> None:
        """Refresh band geometry after a mapping / division / radius change."""
        ax = self.ax
        for patch in getattr(self, "_band_patches", []):
            try:
                patch.remove()
            except (ValueError, AttributeError):  # pragma: no cover
                pass
        self._draw_bands(ax, self.head_radius)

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
        card = self.fig.add_axes((0.560, 0.072, 0.414, 0.812))
        card.set_facecolor(PANEL)
        card.set_xticks([])
        card.set_yticks([])
        for spine in card.spines.values():
            spine.set_color(PANEL_EDGE)
            spine.set_linewidth(0.9)
        card.plot([0.0, 0.30], [0.9965, 0.9965], transform=card.transAxes,
                  color=EMBER(0.72), lw=2.4, solid_capstyle="butt", alpha=0.9)

        p = self.fig.add_axes((0.576, 0.092, 0.382, 0.772))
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
        # in test mode the third counter is the half-wave sensor's failure count:
        # events where the firmware reported no width (the field is 0).
        label(0.790, 0.985,
              "NOT MEASURED" if self.halfwave_test else "ECHOES")
        self._t_total = p.text(0.0, 0.945, "0", fontsize=40, color=INK, va="top",
                               ha="left")
        self._t_rate = p.text(0.560, 0.947, "0.0", fontsize=20, color=SOFT,
                              va="top", ha="left")
        # ring-down echoes have no position, so this counter is the only place
        # they appear on the disc side of the card.  Amber once it is non-zero.
        # In half-wave test mode it counts events with no measured width.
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

        if self.halfwave_test:
            kv_rows = ["width", "half r", "TDOA r", "fused r"]
        else:
            kv_rows = ["x", "y", "radius", "residual", "clipped"]
        self._kv_rows = len(kv_rows)
        self._kv_labels = p.text(
            0.0, 0.700, "\n".join(kv_rows),
            family="monospace", fontsize=8.2, color=MUTED, va="top", ha="left",
            linespacing=1.62,
        )
        self._kv_values = p.text(
            0.255, 0.700, (EM_DASH + "\n") * (self._kv_rows - 1) + EM_DASH,
            family="monospace", fontsize=8.2, color=INK, va="top", ha="left",
            linespacing=1.62,
        )

        self._rule(p, 0.508)
        if self.halfwave_test:
            # The solver's x/y marker stays hidden: the half-wave has no bearing.
            # Only the radial estimates are shown, with the fused value used
            # outside the TDOA zone.
            p.text(0.0, 0.478,
                   f"RADIAL ESTIMATE {MID_DOT} TDOA + HALF-WAVE",
                   family="monospace", fontsize=7.6, color=DIM,
                   va="top", ha="left")
        else:
            label(0.0, 0.482, f"CHANNELS {MID_DOT} ONSET / TDOA")
            self._tbl_head = p.text(
                0.0, 0.448, f"{'ch':<4}{'onset ms':>10}{'tdoa':>9}",
                family="monospace", fontsize=7.2, color=DIM, va="top", ha="left",
            )
            self._tbl_body = p.text(
                0.0, 0.432, EM_DASH, family="monospace", fontsize=8.0, color=SOFT,
                va="top", ha="left", linespacing=1.50,
            )

            self._rule(p, 0.292)
            label(0.0, 0.284, f"INTENSITY {MID_DOT} PEAK ADC")
            self._build_ramp(p)

        self._build_controls(p)

        self._rule(p, 0.076)
        self._t_note = p.text(0.0, 0.050, "", family="monospace", fontsize=7.4,
                              color=WARN, va="top", ha="left")
        self._t_trail = p.text(1.0, 0.050, "", family="monospace", fontsize=7.4,
                               color=DIM, va="top", ha="right")

    def _build_ramp(self, p) -> None:
        cb = p.inset_axes((0.0, 0.232, 1.0, 0.024))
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

        p.text(0.0, 0.210, "soft", family="monospace", fontsize=6.6, color=DIM,
               va="top", ha="left")
        p.text(1.0, 0.210, "2048 " + MID_DOT + " railed", family="monospace",
               fontsize=6.6, color=DIM, va="top", ha="right")

    def _build_controls(self, p) -> None:
        """Live SET buttons.  In replay they change local state only."""
        p.text(0.0, 0.188, f"CONTROLS {MID_DOT} SET", family="monospace",
               fontsize=7.2, color=MUTED, va="top", ha="left")

        def mk_button(x, width, text, callback, size=8.6, y=0.100,
                      height=0.045):
            ax = p.inset_axes((x, y, width, height))
            button = Button(ax, text, color="#1A2230", hovercolor="#2C3746")
            button.label.set_fontfamily("monospace")
            button.label.set_fontsize(size)
            button.label.set_color(INK)
            button.on_clicked(callback)
            return button

        y = 0.1225
        p.text(0.0, y, "NOTE", family="monospace", fontsize=7.2, color=MUTED,
               va="center", ha="left")
        # Keep every Button referenced: matplotlib registers the click callback
        # through a WeakMethod, so an unstored widget is collected and goes dead.
        self._btn_note_down = mk_button(
            0.095, 0.042, "\u2190", lambda _e: self.adjust_note(-1))
        self._t_note_value = p.text(0.145, y, "36", family="monospace",
                                    fontsize=8.8, color=INK, va="center",
                                    ha="left")
        self._btn_note_up = mk_button(
            0.205, 0.042, "\u2192", lambda _e: self.adjust_note(1))

        p.text(0.275, y, "ZONES", family="monospace", fontsize=7.2, color=MUTED,
               va="center", ha="left")
        self._btn_zone_down = mk_button(
            0.375, 0.042, "\u2190", lambda _e: self.adjust_divisions(-1))
        self._t_zone_value = p.text(0.425, y, "12", family="monospace",
                                    fontsize=8.8, color=INK, va="center",
                                    ha="left")
        self._btn_zone_up = mk_button(
            0.485, 0.042, "\u2192", lambda _e: self.adjust_divisions(1))

        self._btn_map = mk_button(
            0.565, 0.20, "RADIAL", lambda _e: self.toggle_mapping(), size=7.4)
        self._btn_save = mk_button(
            0.795, 0.18, "SAVE", lambda _e: self._save(), size=7.4)
        self._btn_radii = mk_button(
            0.565, 0.19, "RADII", lambda _e: self._edit_radii(),
            size=7.4, y=0.150, height=0.032)

    def _refresh_controls(self) -> None:
        if not hasattr(self, "_t_note_value"):
            return
        self._t_note_value.set_text(f"{self.params.note_base:3d}")
        self._t_zone_value.set_text(f"{self.params.divisions:2d}")
        self._btn_map.label.set_text(self.params.mapping)

    def _save(self) -> None:
        """Persist the current runtime block to the device flash."""
        self._send(encode_command("SAVE"))
        self.note = "settings saved to flash"
        self.note_colour = DIM
        self.render()
        self._request_redraw()

    def _edit_radii(self) -> None:
        """Ask for comma-separated radial boundaries in millimetres."""
        try:
            from tkinter import simpledialog

            current = (", ".join(f"{value:g}" for value in self.zone_radii_mm)
                       if self.zone_radii_mm else "AUTO")
            text = simpledialog.askstring(
                "Radial zone radii",
                "Comma-separated boundary radii in mm.\n"
                "Blank or AUTO restores even spacing.",
                initialvalue=current,
            )
        except Exception as exc:  # pragma: no cover - backend dependent
            self.note = f"radii editor unavailable: {exc}"
            self.note_colour = WARN
            self.render()
            self._request_redraw()
            return

        if text is None:
            return
        text = text.strip()
        if not text or text.upper() in ("AUTO", "EVEN", "NONE"):
            self.set_zone_radii(None)
            self.note = "radial zones restored to even spacing"
            self.note_colour = DIM
            self.render()
            self._request_redraw()
            return

        try:
            values = [float(part.strip())
                      for part in text.replace(";", ",").split(",")
                      if part.strip()]
        except ValueError:
            self.note = "radii must be comma-separated numbers in mm"
            self.note_colour = WARN
            self.render()
            self._request_redraw()
            return

        if (not 1 <= len(values) <= 31
                or values[0] <= 0.0
                or values[-1] > self.head_radius
                or any(b <= a for a, b in zip(values, values[1:]))):
            self.note = ("radii must be 1..31 increasing values, "
                         f"0 < r <= {self.head_radius:.1f} mm")
            self.note_colour = WARN
            self.render()
            self._request_redraw()
            return

        self.set_zone_radii(values)
        self.note = (f"radial zones set to {len(values) + 1} zones: "
                     + ", ".join(f"{value:g}" for value in values) + " mm")
        self.note_colour = DIM
        self.render()
        self._request_redraw()

    def _rule(self, p, y: float) -> None:
        p.plot([0, 1], [y, y], color=RULE, lw=0.8, clip_on=False)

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

    # -- controls ----------------------------------------------------------

    def _send(self, command: bytes | None) -> None:
        """Queue one command for the serial thread; never blocks the UI."""
        if command is not None and self.writer is not None:
            self.writer.send(command)

    def _request_redraw(self) -> None:
        """Schedule a repaint without entering the backend's event loop."""
        try:
            self.fig.canvas.draw_idle()
        except Exception:  # pragma: no cover - window already gone
            self.closed = True

    def _commit(self, params: DeviceParams, command: bytes | None = None) -> None:
        """Apply local state optimistically, then push the SET command."""
        previous = self.params
        self.params = params
        self._send(command)
        if params.divisions != previous.divisions:
            self.zone_radii_mm = None
        if (
            params.mapping != previous.mapping
            or params.divisions != previous.divisions
        ):
            self._rebuild_bands()
        self.render()
        self._request_redraw()

    def apply_params(self, params: DeviceParams) -> None:
        """Adopt a ``DP`` snapshot from the device (its state is authoritative)."""
        previous = self.params
        self.params = params
        if (self.zone_radii_mm is not None
                and len(self.zone_radii_mm) != max(1, params.divisions) - 1):
            self.zone_radii_mm = None
        radius = params.head_radius_mm
        if radius > 0 and abs(radius - self.head_radius) > 1e-6:
            self.head_radius = radius
            self._t_head.set_text(
                f"{DIAMETER} {self.head_radius * 2:.0f} mm HEAD"
            )
            self._draw_disc()
            self._rebuild_bands()
        elif (
            params.mapping != previous.mapping
            or params.divisions != previous.divisions
        ):
            self._rebuild_bands()
        self.render()
        self._request_redraw()

    def request_params(self) -> None:
        self._send(cmd_get_params())

    def request_direction(self) -> None:
        self._send(cmd_get_direction())

    def request_zone_radii(self) -> None:
        self._send(cmd_get_zone_radii())

    def set_zone_radii(self, radii_mm: list[float] | None) -> None:
        """Send custom radial boundaries, or ``None`` for even spacing."""
        if radii_mm is None:
            self.zone_radii_mm = None
            self._send(encode_command("SET ZRADII NONE"))
        else:
            values = [float(value) for value in radii_mm]
            if not values or len(values) > 31:
                return
            if values[0] <= 0.0 or values[-1] > self.head_radius:
                return
            if any(b <= a for a, b in zip(values, values[1:])):
                return
            self.zone_radii_mm = values
            self.params = replace(self.params,
                                  divisions=len(values) + 1)
            self._send(cmd_set_zone_radii(values))
        self._rebuild_bands()
        self._refresh_controls()
        self.render()
        self._request_redraw()

    def set_mapping(self, mode: str) -> None:
        mode = mode.strip().upper()
        if mode not in ("RADIAL", "LINEAR", "SLICES"):
            return
        if mode == self.params.mapping:
            return
        self._commit(
            replace(
                self.params,
                linear=(mode == "LINEAR"),
                slices=(mode == "SLICES"),
            ),
            cmd_set_map(mode),
        )

    def toggle_mapping(self) -> None:
        order = ("RADIAL", "LINEAR", "SLICES")
        try:
            index = order.index(self.params.mapping)
        except ValueError:
            index = 0
        self.set_mapping(order[(index + 1) % len(order)])

    def adjust_divisions(self, delta: int) -> None:
        divisions = max(1, min(max_divisions(self.params.note_base),
                               self.params.divisions + delta))
        if divisions == self.params.divisions:
            return
        self._commit(
            replace(self.params, divisions=divisions),
            cmd_set_divisions(divisions),
        )

    def adjust_note(self, delta: int) -> None:
        note = max(0, min(max_note_base(self.params.divisions),
                          self.params.note_base + delta))
        if note == self.params.note_base:
            return
        self._commit(replace(self.params, note_base=note), cmd_set_note(note))

    def cycle_channel(self) -> None:
        channel = self.params.channel % 16 + 1
        self._commit(
            replace(self.params, channel=channel), cmd_set_channel(channel)
        )

    def toggle_midi(self) -> None:
        enabled = not self.params.midi_enabled
        self._commit(
            replace(self.params, midi_enabled=enabled), cmd_set_midi(enabled)
        )

    def _on_key(self, event) -> bool:
        key = event.key
        if key in ("m", "M"):
            self.toggle_mapping()
        elif key in ("+", "="):
            self.adjust_divisions(1)
        elif key in ("-", "_"):
            self.adjust_divisions(-1)
        elif key == "]":
            self.adjust_note(1)
        elif key == "[":
            self.adjust_note(-1)
        elif key in ("c", "C"):
            self.cycle_channel()
        elif key in ("k", "K"):
            self.toggle_midi()
        elif key in ("s", "S"):
            self._save()
        elif key in ("q", "Q", "escape"):
            # a figure window swallows Ctrl+C: the console keeps focus only
            # while it is the active window, so quitting from the plot itself
            # is the reliable way out.
            self.closed = True
        else:
            return False
        return True

    # -- state -------------------------------------------------------------

    def handle(self, frame) -> bool:
        """Absorb one decoded frame.  Returns True when the view changed."""
        if isinstance(frame, HitFrame):
            if frame.version <= LEGACY_VERSION:
                self.legacy += 1
                self.note = "legacy v1 frame " + MID_DOT + " no position from firmware"
                self.note_colour = WARN
                return True

            now = time.monotonic()
            hit = Hit.from_frame(frame, now)
            self.total += 1
            if self._t_first is None:
                self._t_first = hit.capture_s
            self._t_last = hit.capture_s
            self._arrivals.append(now)

            if self.halfwave_test and hit.half_wave_samples is None:
                self.no_half += 1

            if hit.invalid:
                # A ring-down echo: count it but keep the last *positioned* hit
                # on the card, so the badge cannot say "no position" while a
                # guessed marker from the real strike is still fading on the
                # disc.  Echoes never enter the trail or the ripple.
                self.no_fix += 1
                self.note = "no position " + MID_DOT + " echo or below MINPEAK"
                self.note_colour = DIM
            else:
                self.last_event = hit
                self.note = ""
                self.hits.append(hit)
                self._last_wall = now

            return True

        if isinstance(frame, ParamsFrame):
            self.apply_params(frame.params)
            return True

        if isinstance(frame, DirectionFrame):
            self.direction_scales_q8 = tuple(frame.scales_q8)
            self.render()
            return True

        if isinstance(frame, ZoneRadiiFrame):
            self.zone_radii_mm = (
                list(frame.radii_mm) if frame.valid and frame.count > 0
                else None
            )
            self.params = replace(self.params, divisions=frame.divisions)
            self._rebuild_bands()
            self._refresh_controls()
            self.render()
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

    def needs_animation(self, now_s: float | None = None) -> bool:
        """True while a live hit or ripple still needs wall-clock repaints."""
        now = time.monotonic() if now_s is None else now_s
        if self.hits:
            return True
        return (
            self.interactive
            and self._last_wall > 0.0
            and now - self._last_wall <= RIPPLE_S
        )

    def render(self) -> None:
        expire_hits(self.hits, time.monotonic(), self.fade)
        self._render_bands()
        self._render_hits()
        self._render_halfwave()
        self._render_panel()
        self._render_strip()

    def _render_halfwave(self) -> None:
        """Test mode: ring at the radial estimate actually in use.

        The half-wave only contributes outside the TDOA's accurate zone and
        inside the model's calibrated band.  There the ring is drawn at the
        fused radius (the larger of TDOA and half-wave, because the TDOA radial
        scale compresses with distance).  Anywhere else the ring is hidden.
        """
        if not self.halfwave_test:
            return

        hit = self.last_event
        half = None
        status = "unmeasured"
        if hit is not None:
            half, status = half_wave_estimate(
                hit, self.halfwave_model, self.head_radius,
                tdoa_min_mm=self.halfwave_tdoa_min,
                tdoa_max_mm=self.halfwave_tdoa_max,
                band_mm=self.halfwave_band,
            )
        # The policy uses the half-wave directly when TDOA is outside its
        # trusted range; status "ok" only happens in that case.
        radius = half if (hit is not None and status == "ok") else None
        if radius is None:
            self._half_ring.set_alpha(0.0)
            self._half_label.set_alpha(0.0)
            self._half_needle.set_alpha(0.0)
            self._half_dot.set_alpha(0.0)
            return

        # 45 deg is a fixed gauge angle, not a bearing: the centre sensor only
        # measures distance, so the needle carries the distance, not a direction.
        tip = (radius * math.cos(math.pi / 4.0),
               radius * math.sin(math.pi / 4.0))
        self._half_ring.set_radius(radius)
        self._half_ring.set_alpha(0.8)
        self._half_needle.set_data([0.0, tip[0]], [0.0, tip[1]])
        self._half_needle.set_alpha(0.55)
        self._half_dot.set_data([tip[0]], [tip[1]])
        self._half_dot.set_alpha(0.9)
        self._half_label.set_position((0.0, radius + 3.0))
        self._half_label.set_text(
            f"fused r {radius:.0f} mm"
            + (" (prov.)" if self.halfwave_provisional else "")
        )
        self._half_label.set_alpha(0.95)

    def _render_bands(self) -> None:
        """Highlight the band containing the most recent hit.

        Base fills stay faint so the guides never compete with the markers;
        the active band is retinted from the same wall-clock alpha as the hit,
        so it fades out with the strike instead of lingering.
        """
        last = self.last_event
        active = -1
        alpha = 0.0
        if (
            not self.halfwave_test
            and last is not None
            and not last.invalid
            and 0 <= last.zone < len(self._band_patches)
        ):
            active = int(last.zone)
            alpha = last.alpha(time.monotonic(), self.fade)

        for index, patch in enumerate(self._band_patches):
            base = self._band_base_alpha[index]
            if index == active and alpha > 0.0:
                patch.set_facecolor(
                    (0.53, 0.63, 0.73, base + 0.26 * alpha)
                )
            else:
                patch.set_facecolor((0.24, 0.31, 0.39, base))

    def _fused_radii(self, hits: list[Hit]) -> list[float | None]:
        """Half-wave radius per hit when the half-wave is in use, else ``None``.

        The firmware applies the direction scale after fusion, so mirror the
        same ramp here or the cyan ring will not match the reported fix.
        """
        if self.halfwave_model is None:
            return [None] * len(hits)

        radii: list[float | None] = []
        for hit in hits:
            radius = half_wave_fused_radius(
                hit, self.halfwave_model, self.head_radius,
                band_mm=self.halfwave_band,
                tdoa_min_mm=self.halfwave_tdoa_min,
                tdoa_max_mm=self.halfwave_tdoa_max,
            )
            if radius is None:
                radii.append(None)
                continue
            scale = multiplier_for_point(
                hit.x, hit.y, self.direction_scales_q8, radius,
                DEFAULT_START_MM, self.head_radius,
            )
            radii.append(min(self.head_radius, radius * scale))
        return radii

    def _render_fused_rings(self, radii: list[float | None],
                            alpha: np.ndarray) -> None:
        """Draw a plain concentric ring for each half-wave-derived hit."""
        count = sum(radius is not None for radius in radii)
        while len(self._fused_rings) < count:
            ring = Circle((0.0, 0.0), 1.0, fill=False, ec=HALF, lw=1.4,
                          zorder=5.2)
            ring.set_visible(False)
            self.ax.add_patch(ring)
            self._fused_rings.append(ring)
        slot = 0
        for i, radius in enumerate(radii):
            if radius is None:
                continue
            ring = self._fused_rings[slot]
            slot += 1
            ring.set_center((0.0, 0.0))
            ring.set_radius(max(0.5, min(float(radius), self.head_radius)))
            ring.set_alpha(float(alpha[i]))
            ring.set_visible(True)
        for ring in self._fused_rings[slot:]:
            ring.set_visible(False)

    def _render_hits(self) -> None:
        # every Hit in the trail has a trusted position; invalid solves never
        # enter it, so nothing here can invent a location
        hits = list(self.hits)
        n = len(hits)

        if self.halfwave_test or n == 0:
            # test mode hides the TDOA fix entirely: only the half-wave ring is
            # drawn, so there is no position to compare against
            self._scatter.set_offsets(np.empty((0, 2)))
            self._scatter.set_sizes(np.array([]))
            self._scatter.set_facecolors(np.empty((0, 4)))
            self._scatter.set_edgecolors(np.empty((0, 4)))
            self._trail.set_segments([])
            self._ripple.set_data([], [])
            self._ripple.set_alpha(0.0)
            return

        # wall-clock age, not rank: hits expire together regardless of how many
        # arrived in between, and an old hit is removed from the model above
        now = time.monotonic()
        alpha = np.array(
            [fade_alpha(now - h.received_s, self.fade) for h in hits], dtype=float
        )

        # a half-wave-derived hit is a plain ring at its radius, not a marker
        radii = self._fused_radii(hits)
        fused = np.array([radius is not None for radius in radii], dtype=bool)
        self._render_fused_rings(radii, alpha)

        # ordinary markers exclude the fused hits, whose radius is a ring
        ordinary = [i for i in range(n) if not fused[i]]
        m = len(ordinary)
        xy = np.array([(hits[i].x, hits[i].y) for i in ordinary],
                      dtype=float).reshape(-1, 2)
        u = np.array([hits[i].u for i in ordinary], dtype=float)
        clipped = np.array([bool(hits[i].clipped) for i in ordinary])
        low = np.array([bool(hits[i].low_conf) for i in ordinary])
        a = alpha[ordinary]

        # size is intensity and nothing else: age is carried by alpha, so a
        # big marker always means a hard strike, never merely a recent one
        size = S_MIN + S_MAX * u ** SIZE_POWER

        base = EMBER(np.clip(u, 0.0, 1.0))
        # a guessed (low-confidence) position is drawn hollow so it never
        # looks like a solved one
        face_alpha = np.where(low, np.clip(0.22 * a, 0.0, 1.0), a)
        face = np.column_stack((base[:, :3], face_alpha))

        edge = np.empty((m, 4))
        edge_width = np.empty(m)
        warn_rgb = to_rgba(WARN)[:3]
        for k in range(m):
            if low[k]:
                edge[k] = (*warn_rgb, min(1.0, 0.9 * a[k]))
                edge_width[k] = 1.2
            elif clipped[k]:
                # railed: a white rim separates "over range" from "loudest seen"
                edge[k] = (1.0, 1.0, 1.0, min(1.0, 0.45 + 0.55 * a[k]))
                edge_width[k] = 1.5
            else:
                edge[k] = (0.043, 0.055, 0.071, min(0.9, 0.95 * a[k]))
                edge_width[k] = 0.6

        self._scatter.set_offsets(xy)
        self._scatter.set_sizes(size)
        self._scatter.set_facecolors(face)
        self._scatter.set_edgecolors(edge)
        self._scatter.set_linewidths(edge_width)

        # trail: segments coloured by the newer endpoint, held well back
        segments = []
        colours = []
        for i in range(1, n):
            a, b = hits[i - 1], hits[i]
            segments.append([(a.x, a.y), (b.x, b.y)])
            r, g, bl, _ = EMBER(b.u)
            colours.append((r, g, bl, 0.28 * alpha[i]))
        self._trail.set_segments(segments)
        self._trail.set_color(colours)

        # newest trusted fix
        last = hits[-1]

        # a half-wave hit is the ring and nothing else: the ripple is a marker
        # at the hit position, so it would be the hit circle this style exists
        # to replace
        self._update_ripple(last, bool(fused[-1]))

    def _update_ripple(self, last: Hit, fused: bool = False) -> None:
        if fused or not self.interactive:
            self._ripple.set_data([], [])
            self._ripple.set_alpha(0.0)
            return

        age = time.monotonic() - self._last_wall
        if age < 0 or age > RIPPLE_S:
            self._ripple.set_alpha(0.0)
            return

        progress = age / RIPPLE_S
        r, g, b, _ = EMBER(last.u)
        self._ripple.set_data([last.x], [last.y])
        self._ripple.set_markersize(11.0 + 58.0 * progress ** 0.65)
        self._ripple.set_markeredgecolor((r, g, b))
        self._ripple.set_alpha(0.55 * (1.0 - progress) ** 1.4)

    def _render_panel(self) -> None:
        total_txt = f"{self.total:,}"
        # keep the headline from shouldering into the two small stats after a
        # long session: 40 pt reads best, but 9 digits at 40 pt do not fit
        self._t_total.set_text(total_txt)
        self._t_total.set_fontsize(
            40 if len(total_txt) <= 3 else 34 if len(total_txt) <= 5 else 27
        )
        self._t_rate.set_text(f"{self.rate_hz:.1f}")
        if self.halfwave_test:
            self._t_nofix.set_text(f"{self.no_half:,}")
            self._t_nofix.set_color(WARN if self.no_half else SOFT)
        else:
            self._t_nofix.set_text(f"{self.no_fix:,}")
            self._t_nofix.set_color(WARN if self.no_fix else SOFT)

        if self.last_event is None:
            self._t_seq.set_text("")
            self._t_badge.set_text("NO HITS")
            self._t_badge.set_color(MUTED)
            self._t_badge.get_bbox_patch().set_edgecolor("#232C38")
            self._t_badge_sub.set_text("")
            self._kv_values.set_text(
                (EM_DASH + "\n") * (self._kv_rows - 1) + EM_DASH
            )
            if not self.halfwave_test:
                self._tbl_body.set_text(
                    "\n".join(f"CH{ch:<2}{EM_DASH:>10}{EM_DASH:>9}"
                              for ch in range(CHANNELS))
                )
        else:
            self._render_last_hit(self.last_event)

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
        if self.halfwave_test:
            self._t_trail.set_text("")
        else:
            self._t_trail.set_text(f"trail {len(self.hits)} / {self.trail}")

        last_zone = EM_DASH
        if (
            not self.halfwave_test
            and self.last_event is not None
            and not self.last_event.invalid
            and self.last_event.zone != 0xFF
        ):
            last_zone = f"{self.last_event.zone + 1:02d}"
        note_top = min(127, self.params.note_base + self.params.divisions - 1)
        self._t_params.set_text(
            f"{self.params.mapping} {MID_DOT} {self.params.divisions} DIV "
            f"{MID_DOT} ZONE {last_zone} {MID_DOT} "
            f"NOTE {self.params.note_base:d}-{note_top:d} "
            f"{MID_DOT} CH {self.params.channel:02d} {MID_DOT} "
            f"MIDI {'ON' if self.params.midi_enabled else 'OFF'}"
        )
        self._refresh_controls()

    def _render_last_hit(self, hit: Hit) -> None:
        self._t_seq.set_text(f"seq {hit.seq}  {MID_DOT}  t {hit.capture_s:6.2f}s")

        if self.halfwave_test:
            self._render_last_halfwave(hit)
            return

        if hit.zone == 0xFF or hit.invalid:
            self._t_badge.set_text("NO POSITION")
            self._t_badge.set_color(WARN)
            self._t_badge.get_bbox_patch().set_edgecolor("#5A4526")
            self._t_badge_sub.set_text(
                "echo or below MINPEAK" if hit.invalid else ""
            )
        else:
            self._t_badge.set_text(f"ZONE {hit.zone + 1:02d}")
            self._t_badge.set_color(INK)
            self._t_badge.get_bbox_patch().set_edgecolor("#2C3746")
            if hit.low_conf:
                # a guessed position: still placed, but not a clean solve
                self._t_badge.set_color(WARN)
                self._t_badge.get_bbox_patch().set_edgecolor("#5A4526")
                self._t_badge_sub.set_text("LOW CONFIDENCE")
            else:
                if 0 <= hit.zone < len(self._band_ranges):
                    low, high = self._band_ranges[hit.zone]
                else:
                    width = self.params.zone_width_mm
                    low, high = hit.zone * width, (hit.zone + 1) * width
                unit = "deg" if self.params.mapping == "SLICES" else "mm"
                self._t_badge_sub.set_text(f"{low:.0f}-{high:.0f} {unit}")

        residual = "no fix" if hit.residual == 0xFFFF else f"{hit.residual} mm"
        clipped = " ".join(f"CH{ch}" for ch in hit.clipped) or EM_DASH
        if hit.invalid:
            # the firmware's zeros are an uninitialised struct, not a position:
            # showing "0 mm" here would be the same lie the map used to tell
            pos_x = pos_y = pos_r = EM_DASH
        else:
            pos_x = f"{hit.x:+7.0f} mm"
            pos_y = f"{hit.y:+7.0f} mm"
            pos_r = f"{hit.radius:7.0f} mm"
        values = [pos_x, pos_y, pos_r, f"{residual:>7}", clipped]
        self._kv_values.set_text("\n".join(values))

        rows = []
        for ch in range(CHANNELS):
            onset = hit.onset[ch] if ch < len(hit.onset) else None
            onset_txt = EM_DASH if onset is None else f"{onset * 1000.0 / FS_HZ:.3f}"
            tdoa = hit.tdoa[ch] if ch < len(hit.tdoa) else 0
            rows.append(f"CH{ch:<2}{onset_txt:>10}{tdoa:>9}")
        self._tbl_body.set_text("\n".join(rows))

    def _render_last_halfwave(self, hit: Hit) -> None:
        """Test-mode card: radial estimates, not a TDOA x/y marker."""
        width = hit.half_wave_samples
        centre_clipped = TDOA_CHANNELS in hit.clipped
        half, status = half_wave_estimate(
            hit, self.halfwave_model, self.head_radius,
            tdoa_min_mm=self.halfwave_tdoa_min,
            tdoa_max_mm=self.halfwave_tdoa_max,
            band_mm=self.halfwave_band,
        )
        tdoa = (float(hit.radius)
                if (not hit.invalid and hit.radius > 0) else None)
        fused = half if half is not None else tdoa

        if status == "unmeasured":
            self._t_badge.set_text("NOT MEASURED")
            self._t_badge.set_color(WARN)
            self._t_badge.get_bbox_patch().set_edgecolor("#5A4526")
            self._t_badge_sub.set_text(
                "centre clipped" if centre_clipped else "no crossing"
            )
        elif status == "out_of_band":
            band = self.halfwave_band
            self._t_badge.set_text("OUT OF BAND")
            self._t_badge.set_color(WARN)
            self._t_badge.get_bbox_patch().set_edgecolor("#5A4526")
            self._t_badge_sub.set_text(
                f"outside {band[0]:g}-{band[1]:g} mm" if band else ""
            )
        elif status == "tdoa_zone":
            self._t_badge.set_text("TDOA ZONE")
            self._t_badge.set_color(MUTED)
            self._t_badge.get_bbox_patch().set_edgecolor("#232C38")
            self._t_badge_sub.set_text("half-wave idle")
        elif status == "no_model":
            self._t_badge.set_text("HALF-WAVE")
            self._t_badge.set_color(INK)
            self._t_badge.get_bbox_patch().set_edgecolor("#2C3746")
            self._t_badge_sub.set_text("no model")
        else:
            self._t_badge.set_text("HALF-WAVE")
            self._t_badge.set_color(INK)
            self._t_badge.get_bbox_patch().set_edgecolor("#2C3746")
            suffix = " prov." if self.halfwave_provisional else ""
            self._t_badge_sub.set_text(f"fused r {fused:.0f} mm{suffix}")

        def mm(value: float | None) -> str:
            return f"{EM_DASH:>12}" if value is None else f"{value:7.1f} mm"

        values = [
            (EM_DASH if width is None else f"{width:7.2f} smp"),
            mm(half),
            mm(tdoa),
            mm(fused),
        ]
        self._kv_values.set_text("\n".join(values))

    def _render_strip(self) -> None:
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


class CommandWriter:
    """Non-blocking outbound CDC queue.

    UI callbacks only ever append to a ``queue.Queue``; the serial reader
    thread drains it between reads.  A missing port therefore costs nothing
    beyond a few unsent commands, and the keyboard never waits on USB.
    """

    def __init__(self) -> None:
        self._queue: queue.Queue[bytes] = queue.Queue()

    def send(self, command: bytes | str) -> None:
        if isinstance(command, str):
            command = encode_command(command)
        self._queue.put_nowait(command)

    def pending(self) -> int:
        return self._queue.qsize()

    def drain(self) -> list[bytes]:
        items: list[bytes] = []
        while True:
            try:
                items.append(self._queue.get_nowait())
            except queue.Empty:
                return items


class SerialReader(threading.Thread):
    """Reads the CDC port off the GUI thread and hands raw bytes to a queue."""

    def __init__(self, port: str, baud: int, out: queue.Queue,
                 stop: threading.Event,
                 commands: "CommandWriter | None" = None,
                 record: Path | None = None) -> None:
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.out = out
        self.stop = stop
        self.commands = commands
        self.record = record
        self.rec_file = None

    def _flush(self, ser) -> None:
        if self.commands is None:
            return
        for command in self.commands.drain():
            try:
                ser.write(command)
            except OSError:   # pyserial's SerialException is an OSError
                return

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
                ser = serial.Serial(
                    self.port, self.baud, timeout=0.05, write_timeout=0.5
                )
            except (serial.SerialException, OSError) as exc:
                self.out.put(("error", f"cannot open {self.port}: {exc}"))
                if self.stop.wait(1.0):
                    break
                continue

            try:
                with ser:
                    self.out.put(("open", self.port))
                    if self.record is not None:
                        self.rec_file = open(self.record, "wb")
                        self.out.put(("record", str(self.record)))
                    while not self.stop.is_set():
                        self._flush(ser)
                        data = ser.read(4096)
                        if data:
                            # tee the raw stream before anything parses it, so a
                            # live session can be replayed later frame for frame.
                            # Flushed every read: a capture must survive a kill,
                            # and the whole file is often smaller than the buffer.
                            if self.rec_file is not None:
                                self.rec_file.write(data)
                                self.rec_file.flush()
                            self.out.put(("data", data))
                        self._flush(ser)
            except (serial.SerialException, OSError) as exc:
                self.out.put(("error", f"read {self.port}: {exc}"))
                if self.stop.wait(1.0):
                    break

        if self.rec_file is not None:
            self.rec_file.close()
            self.rec_file = None
        self.out.put(("done", None))


def find_port(explicit: str | None) -> str:
    if explicit:
        return explicit

    try:
        from serial.tools import list_ports
    except ImportError:
        sys.exit("pyserial is required: python -m pip install -r host/requirements.txt")

    ports = list(list_ports.comports())
    matches = [p for p in ports if (p.vid, p.pid) in ((VID, PID), (0x0483, 0x5740))]
    if not matches:
        matches = [p for p in ports
                   if p.product and PRODUCT in p.product]
    if not matches:
        matches = [p for p in ports
                   if p.description and "Drum Hit" in p.description]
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
    commands = CommandWriter()
    view.writer = commands
    reader = SerialReader(port, args.baud, inbox, stop, commands,
                          record=Path(args.record) if args.record else None)
    reader.start()

    parser = FrameParser()
    dirty = True
    last_draw = 0.0
    frame_budget = 1.0 / 30.0

    # Ctrl+C only reaches the process when the *console* has focus; once the
    # figure is up, the window owns the keyboard.  Handle SIGINT anyway (it
    # works whenever the console is foreground) and print how to leave.
    def _interrupt(_signum, _frame):
        stop.set()
        view.closed = True

    try:
        signal.signal(signal.SIGINT, _interrupt)
    except (ValueError, OSError):       # not the main thread / unsupported
        pass

    print("press q (or Esc) in the window to quit, or Ctrl+C in this console",
          flush=True)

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
                    # mirror the device's mapping/MIDI and scale state on the card
                    view.request_params()
                    view.request_direction()
                    view.request_zone_radii()
                elif kind == "error":
                    print(payload, file=sys.stderr, flush=True)
                elif kind == "record":
                    print(f"recording raw stream to {payload}", flush=True)
                elif kind == "fatal":
                    sys.exit(payload)
                elif kind == "done":
                    return 0

            now = time.monotonic()
            animating = view.needs_animation(now)
            if animating:
                dirty = True
            redraw_every = frame_budget if animating else 0.2
            if dirty and (got_data or now - last_draw > redraw_every):
                view.render()
                view.draw()
                last_draw = now
                dirty = False
            else:
                view.pump(0.005)

            time.sleep(max(0.0, frame_budget - (time.monotonic() - tick)))
    except KeyboardInterrupt:
        print("stopped", flush=True)
    finally:
        stop.set()
        reader.join(timeout=2.0)
        if args.record:
            print(f"recording complete: {args.record}",
                  file=sys.stderr, flush=True)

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
    parser.add_argument("--fade", type=float, default=DEFAULT_FADE_S,
                        help="seconds a hit lives before it is removed from the "
                             "model (default 2.5)")
    parser.add_argument("--head-radius", type=float, default=DEFAULT_HEAD_MM,
                        help="drum head radius in mm (default 177.8, a 14\" head)")
    parser.add_argument("--calib", metavar="FILE", default=str(DEFAULT_CALIB),
                        help="sensor map; defaults to calib.json next to this script")
    parser.add_argument("--delay", type=float, default=0.10,
                        help="seconds between hits in a paced replay (default 0.10)")
    parser.add_argument("--record", metavar="FILE",
                        help="while live, also write the raw stream to FILE; "
                             "replay it later with --replay FILE")
    parser.add_argument("--halfwave-test", action="store_true",
                        help="test mode: show the centre half-wave width and its "
                             "radial prediction (the DH v3 offset-22 field)")
    parser.add_argument("--halfwave-model", metavar="FILE",
                        help="width->radius model JSON from calibrate_grid "
                             "--halfwave; implies --halfwave-test (default: "
                             "halfwave_model.json next to this script, if present)")
    parser.add_argument("--ui-only", action="store_true",
                        help="show the empty UI with no device or replay attached")
    return parser


def _headless_backend() -> bool:
    name = matplotlib.get_backend().lower()
    return name.startswith(("agg", "pdf", "ps", "svg", "template", "cairo"))


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.replay and not Path(args.replay).is_file():
        sys.exit(f"{args.replay} not found")
    if args.trail < 1:
        sys.exit("--trail must be at least 1")
    if args.fade <= 0:
        sys.exit("--fade must be greater than 0")
    if args.head_radius < 20.0:
        sys.exit("--head-radius must be at least 20 mm")

    wants_window = not (args.save_png or args.fast)
    if wants_window and _headless_backend():
        sys.exit("no display available; use --fast --save-png PATH to render headlessly")

    if args.save_png or args.fast:
        matplotlib.use("Agg", force=True)

    import matplotlib.pyplot as plt

    halfwave_test = bool(args.halfwave_test or args.halfwave_model)
    halfwave_model = None
    halfwave_provisional = False
    halfwave_band = (HALF_WAVE_BAND_MIN_MM, HALF_WAVE_BAND_MAX_MM)
    halfwave_tdoa_min = HALF_WAVE_TDOA_MIN_MM
    halfwave_tdoa_max = HALF_WAVE_TDOA_MAX_MM

    # The model is loaded even without --halfwave-test: the normal-mode map
    # classifies each hit as half-wave-derived or TDOA-only from it.  A missing
    # model simply means the ring never appears (the safe fallback).
    model_path = (Path(args.halfwave_model) if args.halfwave_model
                  else DEFAULT_HALF_MODEL)
    if model_path.is_file():
        try:
            payload = json.loads(model_path.read_text(encoding="utf-8"))
            if isinstance(payload, dict) and payload.get("direction_models"):
                halfwave_model = DirectionModelSet.from_dict(
                    payload["direction_models"]
                )
            else:
                halfwave_model = HalfWaveModel.from_dict(payload)
            if isinstance(payload, dict):
                halfwave_provisional = bool(payload.get("provisional"))
                band = payload.get("band_mm")
                if band and len(band) == 2:
                    halfwave_band = (float(band[0]), float(band[1]))
                if payload.get("tdoa_min_mm") is not None:
                    halfwave_tdoa_min = float(payload["tdoa_min_mm"])
                if payload.get("tdoa_max_mm") is not None:
                    halfwave_tdoa_max = float(payload["tdoa_max_mm"])
        except (OSError, ValueError, KeyError, TypeError) as exc:
            if args.halfwave_model:
                sys.exit(f"{model_path}: {exc}")
            if halfwave_test:
                print(f"half-wave model ignored ({model_path}: {exc}); "
                      f"showing width only", file=sys.stderr)
    elif args.halfwave_model:
        sys.exit(f"{model_path} not found")
    elif halfwave_test:
        print(f"half-wave test: no model at {model_path}; showing width "
              f"only. Write one with: calibrate_grid.py --halfwave "
              f"\"{model_path}\"", file=sys.stderr)

    sensors, source = sensor_positions(Path(args.calib) if args.calib else None)
    if args.replay:
        mode = f"REPLAY {MID_DOT} {Path(args.replay).name}"
    elif args.ui_only:
        mode = "UI ONLY" + MID_DOT + " NO DEVICE"
    else:
        mode = "LIVE"
    if halfwave_test:
        mode += f" {MID_DOT} HALF-WAVE TEST"
        if halfwave_band:
            mode += f" {MID_DOT} {halfwave_band[0]:g}-{halfwave_band[1]:g} mm"
        if halfwave_provisional:
            mode += f" {MID_DOT} PROVISIONAL MODEL"

    view = HitView(
        plt,
        head_radius=args.head_radius,
        trail=args.trail,
        sensors=sensors,
        mode=mode,
        interactive=wants_window,
        fade=args.fade,
        halfwave_test=halfwave_test,
        halfwave_model=halfwave_model,
        halfwave_provisional=halfwave_provisional,
        halfwave_tdoa_min=halfwave_tdoa_min,
        halfwave_tdoa_max=halfwave_tdoa_max,
        halfwave_band=halfwave_band,
    )

    if source == "built-in geometry":
        view.source_note = "calib.json not found " + MID_DOT + " nominal sensors"

    try:
        if args.ui_only:
            view.draw()
            view.hold()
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
