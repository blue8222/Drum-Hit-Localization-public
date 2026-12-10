"""Known-position calibration for the drum TDOA solver.

Record strikes at known points on the head, then fit the global wave speed and
the per-channel onset offsets by minimising the position error of the host
solver.  This is the metric companion to map_sensors.py:

    map_sensors.py       channel -> angle mapping
    calibrate_grid.py    speed + residual onset offsets from known positions

Typical use:

    py host\\calibrate_grid.py --hits 6
    py host\\calibrate_grid.py --load-session grid.json
    py host\\calibrate_grid.py --load-session grid.json --apply

The default grid is the one used on the 125.72 mm (4.9497 in) sensor square:

    the four sensors, the centre, the four centre-to-sensor midpoints, four
    85 mm diagonal points, and four 146 mm diagonal points between adjacent
    sensors.

The measurement phase makes **zero writes** to the device: centre strikes,
grid captures and the fit only read.  Device values are written once, at the
end, through the single apply step (``--apply-live``) after an operator prompt
(``--confirm``) or an explicit ``--yes``.  ``--dry-run`` prints the resolved
plan without touching the device or any file.  The device flash record is the
runtime source of truth; ``--apply`` rewriting host/calib.json and
Core/Inc/hit_geom.h is optional and only happens after a successful apply (or
after an offline fit when no live step was requested).

The rev2 firmware has five captured channels: the four TDOA sensors plus an
auxiliary input.  The fitted offsets cover the TDOA channels; the auxiliary
entry in calib.json is always written as 0.0.

``peak_gain_q8`` normalises the *reported* peak (telemetry and MIDI velocity).
Detection is peak-relative and therefore intentionally gain-invariant: changing
a channel's gain does not move its onset and must not be expected to.
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from map_sensors import (
    DEFAULT_CALIB,
    DEFAULT_HEADER,
    HitFeatures,
    TimingCal,
    _resolve_port,
    collect_live,
    render_sensor_block,
    render_timing_block,
    sync_header,
)
from protocol import FS_HZ
from protocol import FrameParser, TuningFrame, encode_command, encode_get_tuning
from protocol import CHANNELS as BUF_CH
from protocol import TDOA_CHANNELS as CHANNELS
from halfwave import (
    HALF_WAVE_EDGE_MM,
    WidthSample,
    direction_of,
    direction_report,
    evaluate_direction_models,
    fit_direction_models,
    fit_samples,
    render_direction_model_summary,
    render_direction_report,
    write_halfwave_header,
    write_model_json,
)
from solve import load_calibration, load_timing, solve

SCRIPT_DIR = Path(__file__).resolve().parent

RADIUS_MM = 125.72          # 4.9497 in: sensor distance from the centre
INNER_EDGE_MM = 85.0
OUTER_EDGE_MM = 146.0
INNER_DIAG = INNER_EDGE_MM / math.sqrt(2.0)
OUTER_DIAG = OUTER_EDGE_MM / math.sqrt(2.0)

DEFAULT_GRID = (
    ("N sensor", 0.0, RADIUS_MM),
    ("E sensor", RADIUS_MM, 0.0),
    ("S sensor", 0.0, -RADIUS_MM),
    ("W sensor", -RADIUS_MM, 0.0),
    ("centre", 0.0, 0.0),
    ("N midpoint", 0.0, RADIUS_MM / 2.0),
    ("E midpoint", RADIUS_MM / 2.0, 0.0),
    ("S midpoint", 0.0, -RADIUS_MM / 2.0),
    ("W midpoint", -RADIUS_MM / 2.0, 0.0),
    ("NE inner", INNER_DIAG, INNER_DIAG),
    ("SE inner", INNER_DIAG, -INNER_DIAG),
    ("SW inner", -INNER_DIAG, -INNER_DIAG),
    ("NW inner", -INNER_DIAG, INNER_DIAG),
    ("NE edge", OUTER_DIAG, OUTER_DIAG),
    ("SE edge", OUTER_DIAG, -OUTER_DIAG),
    ("SW edge", -OUTER_DIAG, -OUTER_DIAG),
    ("NW edge", -OUTER_DIAG, OUTER_DIAG),
)

DEFAULT_SPEED = 69000.0
MIN_SPEED = 30000.0
MAX_SPEED = 100000.0

# Centre-strike gain normalisation.  The new table is absolute: it scales the
# current device Q8 values by the ratio needed to bring every TDOA channel to
# the quietest median peak, so re-measuring under the new table converges in
# one step.  The bounds keep a pathological median from writing a table that
# makes the channel deaf (0.25 ~ -12 dB) or that the firmware rejects.
GAIN_Q8_SCALE = 256.0
GAIN_Q8_MIN = 64
GAIN_Q8_MAX = 1024
MIN_CLEAN_HITS = 2

# Detector thresholds are fixed rather than fitted.  The 90 s recording and the
# per-channel sigma/trigger fit did not move these values in practice, so the
# calibration stamps them with the geometry apply.  Adjust by hand with the
# firmware's SET commands (SET SIGMA / FLOOR / TRIG / HOLDOFF + SAVE) if a head
# or room needs different values.
DETECTOR_SIGMA = 1.25
DETECTOR_FLOOR = 12.0
DETECTOR_TRIG_MARGIN = 4
DETECTOR_HOLDOFF = 2048


def detector_default_commands() -> list[str]:
    """The fixed detector set, without the trailing SAVE (the apply adds it)."""
    return [
        f"SET SIGMA {DETECTOR_SIGMA:.6f}",
        f"SET FLOOR {DETECTOR_FLOOR:.6f}",
        f"SET TRIG {DETECTOR_TRIG_MARGIN}",
        f"SET HOLDOFF {DETECTOR_HOLDOFF}",
    ]


# Live push tolerances.  The firmware stores speed, offsets and sensor mm in
# 0.1 units, so 0.05 is the exact half-step of the x10 wire format; a value on
# that boundary can be off by a float ulp and would flake, hence 0.06.  Gains
# are still compared exactly in Q8 because an accepted SET must round-trip to
# the same integer.
LIVE_SPEED_TOL = 0.06
LIVE_OFFSET_TOL = 0.06
LIVE_SENSOR_TOL = 0.06
LIVE_TIMEOUT_S = 2.0
LIVE_BAUD = 115200

# The firmware's CDC command ring is a byte FIFO drained by the main loop
# between ADC/DSP work.  Writing a whole calibration in one burst overflows
# that ring and CDC_Receive_FS silently drops the tail: the SET lines arrive
# first so their values apply, but SAVE and GET TUNING are lost and the push
# readback times out.  One line per interval lets the ring drain.
LIVE_PUSH_LINE_DELAY_S = 0.004
# A lost frame is usually congestion rather than a dead device, so re-ask for
# the readback before giving up; each attempt gets its own LIVE_TIMEOUT_S.
LIVE_READBACK_ATTEMPTS = 3
LIVE_READBACK_RETRY_S = 0.1


class LivePushError(RuntimeError):
    """A live tuning push did not round-trip through the device."""


@dataclass
class PointCapture:
    name: str
    x_mm: float
    y_mm: float
    hits: list[HitFeatures]


@dataclass(frozen=True)
class CentreGain:
    """Per-channel centre-strike gain, before it is pushed to the device.

    `median_peak` covers the four TDOA channels; `factor` and `q8` have one
    entry per captured channel (the auxiliary channel keeps its device value).
    `factor` is the absolute multiplier versus unity (``q8 / 256``), and
    `current_q8` records the device table the measurement started from.
    `skipped` lists TDOA channels with too few clean hits: their gain is kept
    unchanged rather than aborting a run that is already on the drum.
    """

    median_peak: tuple[float, ...]
    factor: tuple[float, ...]
    q8: tuple[int, ...]
    target_peak: float
    hits: int
    current_q8: tuple[int, ...] = ()
    skipped: tuple[int, ...] = ()

    @property
    def partial(self) -> bool:
        return bool(self.skipped)

    def payload(self) -> dict:
        return {
            "q8": [int(value) for value in self.q8],
            "factor": [round(float(value), 6) for value in self.factor],
            "target_peak": round(float(self.target_peak), 3),
            "hits": self.hits,
        }

    @classmethod
    def from_q8(cls, q8) -> "CentreGain":
        """Wrap an absolute Q8 table (no new measurement) for file writing."""
        gains = tuple(int(value) for value in q8)
        return cls(
            median_peak=(),
            factor=tuple(value / GAIN_Q8_SCALE for value in gains),
            q8=gains,
            target_peak=0.0,
            hits=0,
            current_q8=gains,
        )


@dataclass(frozen=True)
class CentreOffsets:
    """Raw centre-strike onset medians and their zero-mean gauge.

    `median_raw` is in full-rate samples for the four TDOA channels; `offsets`
    has one entry per captured channel, with the auxiliary channel at 0.0.
    """

    median_raw: tuple[float, ...]
    offsets: tuple[float, ...]
    hits: int
    missing: tuple[int, ...] = ()

    def as_timing(self, speed_mm_s: float = DEFAULT_SPEED) -> TimingCal:
        """The same measurement in the vocabulary `fit()` and the header use."""
        return TimingCal(
            onset_offset_samples=tuple(self.offsets[:CHANNELS]),
            hits=self.hits,
            used_hits=self.hits,
            speed_mm_s=speed_mm_s,
            method="centre",
        )


# --------------------------------------------------------------- session ----


def save_session(path: Path, captures: list[PointCapture],
                 shape: dict[int, tuple[float, float, float]] | None = None) -> None:
    payload = {
        "schema": 1,
        "points": [
            {
                "name": capture.name,
                "x_mm": capture.x_mm,
                "y_mm": capture.y_mm,
                "hits": [
                    {
                        "onsets_s": list(hit.onsets_s),
                        "peaks": list(hit.peaks),
                        "energies": list(hit.energies),
                        "clipped": list(hit.clipped),
                        "half_wave_samples": hit.half_wave_samples,
                    }
                    for hit in capture.hits
                ],
            }
            for capture in captures
        ],
    }
    if shape is not None:
        payload["sensor_map"] = [
            {"channel": ch, "angle_deg": angle, "x_mm": x_mm, "y_mm": y_mm}
            for ch, (angle, x_mm, y_mm) in sorted(shape.items())
        ]
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"  saved session {path}")


def load_session_map(path: Path) -> dict[int, tuple[float, float, float]] | None:
    """The channel->sensor mapping a saved session carried, if any.

    Sessions written by the auto-mapping flow store it alongside the points, so
    a refit does not have to fall back to whatever calib.json last held.
    """
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None

    rows = payload.get("sensor_map")
    if not isinstance(rows, list) or len(rows) != CHANNELS:
        return None

    shape: dict[int, tuple[float, float, float]] = {}
    for row in rows:
        try:
            shape[int(row["channel"])] = (float(row["angle_deg"]),
                                          float(row["x_mm"]),
                                          float(row["y_mm"]))
        except (KeyError, TypeError, ValueError):
            return None
    return shape if len(shape) == CHANNELS else None


# Compass label per bearing, in the order a drum is most naturally struck.
COMPASS_ORDER = ("N", "E", "S", "W")
_COMPASS_ANGLES = {"N": 90.0, "E": 0.0, "S": 270.0, "W": 180.0}


def compass_of(angle_deg: float) -> str | None:
    """Compass label for a bearing, or None when it is not near a cardinal."""
    for name, target in _COMPASS_ANGLES.items():
        delta = abs((angle_deg - target + 180.0) % 360.0 - 180.0)
        if delta <= 30.0:
            return name
    return None


def sensor_names(calib_path: Path, count: int) -> list[str]:
    """Point name per channel, from the bearings recorded in calib.json.

    The `sensors` array is not in channel order, so the channel field is the
    key.  Anything off the four cardinals falls back to "ch N" rather than
    inventing a direction.
    """
    names = [f"ch {ch}" for ch in range(count)]
    try:
        payload = json.loads(calib_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return names

    for sensor in payload.get("sensors", []):
        try:
            ch = int(sensor["channel"])
            angle = float(sensor["angle_deg"])
        except (KeyError, TypeError, ValueError):
            continue
        if 0 <= ch < count:
            compass = compass_of(angle)
            names[ch] = f"{compass} sensor" if compass else f"ch {ch}"
    return names


# Auto-mapping margin: the loudest channel should beat its runner-up by this
# factor on the median reported peak; below it the step is still usable but
# worth a warning.
MIN_STRIKE_MARGIN = 1.3


@dataclass(frozen=True)
class StrikeLoudness:
    """Loudness ranking for one auto-mapping strike step.

    `loudest` and `runner_up` are the median reported peaks across that step's
    hits.  `margin` is their ratio (infinite when the runner-up is silent), so
    the caller can warn about an ambiguous strike without re-reading the peaks.
    """

    step: int
    channel: int
    loudest: float
    runner_up: float

    @property
    def margin(self) -> float:
        return (math.inf if self.runner_up <= 0.0
                else self.loudest / self.runner_up)


def strike_loudness(captures: list[PointCapture]) -> list[StrikeLoudness]:
    """Loudest channel per strike step, by the median reported peak of its hits.

    Peaks are always reported, even when a channel missed an onset, so this is
    the robust observable for mapping.  A capture with no hits is skipped, which
    lets anonymous step captures be mapped before they are named.
    """
    rows: list[StrikeLoudness] = []
    for step, capture in enumerate(captures, 1):
        if not capture.hits:
            continue
        medians = [
            statistics.median([float(hit.peaks[ch]) for hit in capture.hits])
            for ch in range(CHANNELS)
        ]
        order = sorted(range(CHANNELS), key=lambda ch: medians[ch],
                       reverse=True)
        loudest = order[0]
        runner_up = medians[order[1]] if len(order) > 1 else 0.0
        rows.append(StrikeLoudness(step, loudest, medians[loudest], runner_up))
    return rows


def mapping_from_strikes(
    captures: list[PointCapture], radius_mm: float
) -> dict[int, tuple[float, float, float]] | None:
    """Map loudest channels to positions, clockwise from the first strike.

    Strike step i (0-based) gets angle ``90 - 90*i`` degrees - North, East,
    South, West in that order - at `radius_mm` from the centre.  The returned
    shape is ``{channel: (angle_deg, x_mm, y_mm)}``.

    Returns None unless there are at least four steps whose loudest channels are
    all distinct: a repeated channel means a dead/mislabelled channel or a
    missed strike, and no fit can recover from a made-up mapping.  The
    runner-up ratio per step is available separately from
    :func:`strike_loudness`, so the caller can warn on a weak margin.
    """
    rows = strike_loudness(captures)
    if len(rows) < CHANNELS:
        return None
    shape: dict[int, tuple[float, float, float]] = {}
    for row in rows[:CHANNELS]:
        angle = (90.0 - 90.0 * (row.step - 1)) % 360.0
        radians = math.radians(angle)
        shape[row.channel] = (
            angle,
            radius_mm * math.cos(radians),
            radius_mm * math.sin(radians),
        )
    if len(shape) < CHANNELS:
        return None
    return shape


def shape_from_captures(
    captures: list[PointCapture],
) -> dict[int, tuple[float, float, float]] | None:
    """Channel-ordered shape from captures that already carry positions.

    A session saved by the auto-mapping mode keeps each step's derived
    position; the loudest channel in its peaks recovers which channel owns that
    position, so ``--load-session`` can refit the measured mapping without
    another capture.  Returns None when the mapping is ambiguous or incomplete,
    letting the caller keep the calib.json order.
    """
    if len(captures) != CHANNELS:
        return None
    rows = strike_loudness(captures)
    if len(rows) != CHANNELS:
        return None
    by_channel: dict[int, tuple[float, float]] = {}
    for row in rows:
        if row.channel in by_channel:
            return None
        capture = captures[row.step - 1]
        by_channel[row.channel] = (capture.x_mm, capture.y_mm)
    if any(ch not in by_channel for ch in range(CHANNELS)):
        return None
    return {
        ch: (math.degrees(math.atan2(y_mm, x_mm)) % 360.0, x_mm, y_mm)
        for ch, (x_mm, y_mm) in by_channel.items()
    }


def _format_mm(value: float) -> str:
    """Signed millimetres, with an exact zero printed without a sign."""
    if abs(value) < 5e-3:
        return "0.0"
    return f"{value:+.2f}"


def print_mapping_table(rows: list[StrikeLoudness],
                        shape: dict[int, tuple[float, float, float]]) -> None:
    print("\nsensor map (clockwise from the first strike):")
    for row in rows[:CHANNELS]:
        angle, x_mm, y_mm = shape[row.channel]
        label = compass_of(angle) or f"ch {row.channel}"
        print(f"  step {row.step} -> ch{row.channel} at {label} "
              f"({_format_mm(x_mm)}, {_format_mm(y_mm)})")


def _compass_rank(name: str) -> int:
    letter = name.split()[0]
    return (COMPASS_ORDER.index(letter)
            if letter in COMPASS_ORDER else len(COMPASS_ORDER))


def inner_grid(rows: list[StrikeLoudness],
               shape: dict[int, tuple[float, float, float]]
               ) -> tuple[tuple[str, float, float], ...]:
    """Centre + the point halfway from each sensor to the centre.

    For a sensor at radius R these sit at R/2 on the same bearing: 62.9 mm from
    the centre and 62.9 mm from their own sensor, which is well off the hotspot
    (a direct hit on the sensor rails its channel; this point does not).  They
    are the only off-sensor marks the head carries, and they are pure geometry
    from the sensor positions, so no template is needed.
    """
    grid: list[tuple[str, float, float]] = [("centre", 0.0, 0.0)]

    for index, row in enumerate(rows[:CHANNELS]):
        angle, x_mm, y_mm = shape[row.channel]
        label = compass_of(angle)
        grid.append((f"{label} midpoint" if label else
                     f"midpoint {index + 1}", x_mm / 2.0, y_mm / 2.0))

    return tuple(grid)


def load_session(path: Path) -> list[PointCapture]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if payload.get("schema") != 1:
        sys.exit(f"{path}: unexpected schema {payload.get('schema')}")
    captures = []
    for point in payload["points"]:
        hits = [
            HitFeatures(
                onsets_s=tuple(hit["onsets_s"]),
                peaks=tuple(hit["peaks"]),
                energies=tuple(hit["energies"]),
                clipped=tuple(hit["clipped"]),
                half_wave_samples=hit.get("half_wave_samples"),
            )
            for hit in point["hits"]
        ]
        captures.append(PointCapture(
            str(point["name"]), float(point["x_mm"]), float(point["y_mm"]), hits
        ))
    return captures


def load_grid(path: Path | None) -> tuple[tuple[str, float, float], ...]:
    if path is None:
        return DEFAULT_GRID
    payload = json.loads(path.read_text(encoding="utf-8"))
    rows = payload.get("points", payload)
    grid = []
    for row in rows:
        grid.append((str(row["name"]), float(row["x_mm"]), float(row["y_mm"])))
    if not grid:
        sys.exit(f"{path}: empty grid")
    return tuple(grid)


# --------------------------------------------------------------- centre ----


def centre_gain_from_hits(hits: list[HitFeatures],
                          current_q8) -> CentreGain | None:
    """Absolute per-channel centre gain from the median peak of clean hits.

    At the head centre every sensor is equidistant, so any *reported* peak
    difference is per-channel analog gain.  The peaks are measured through the
    device's current Q8 table, so the update must scale that table rather than
    assume unity::

        new_q8[ch] = clamp(round(current_q8[ch] * target / median[ch]))

    ``target`` is the loudest *measured* median: the quietest channels are
    lifted towards the best-resolved one, nothing is scaled down, and no channel
    is driven above the level the head already produces.  The target channel
    keeps its current gain, so measuring again under the new table reproduces
    the same table (up to Q8 rounding) - the update is idempotent.

    A channel with fewer than `MIN_CLEAN_HITS` unclipped hits is kept at its
    current gain and reported in `skipped`; only a capture with no usable
    channel at all returns None.  Aborting there would throw away a run the
    operator has already performed, and the fit does not depend on the gains.

    Detection is peak-relative, so this table normalises the reported peak
    (telemetry / MIDI velocity) only; it intentionally does not change onsets.
    """
    if not hits:
        return None

    current = tuple(int(value) for value in current_q8)
    if len(current) < BUF_CH:
        current = current + (int(GAIN_Q8_SCALE),) * (BUF_CH - len(current))
    else:
        current = current[:BUF_CH]

    medians: list[float] = []
    measured: list[int] = []
    for ch in range(CHANNELS):
        clean = [float(hit.peaks[ch]) for hit in hits if not hit.clipped[ch]]
        value = (float(statistics.median(clean))
                 if len(clean) >= MIN_CLEAN_HITS else 0.0)
        if value <= 0.0:
            medians.append(0.0)
            continue
        medians.append(value)
        measured.append(ch)

    if not measured:
        return None

    target = max(medians[ch] for ch in measured)
    factors: list[float] = []
    q8: list[int] = []
    skipped: list[int] = []
    for ch in range(CHANNELS):
        if ch not in measured:
            q8.append(current[ch])
            factors.append(current[ch] / GAIN_Q8_SCALE)
            skipped.append(ch)
            continue
        scaled = current[ch] * target / medians[ch]
        level = min(GAIN_Q8_MAX, max(GAIN_Q8_MIN, int(round(scaled))))
        q8.append(level)
        factors.append(level / GAIN_Q8_SCALE)

    # The auxiliary channel is not part of the TDOA path: keep its device value.
    factors.extend(current[ch] / GAIN_Q8_SCALE for ch in range(CHANNELS, BUF_CH))
    q8.extend(current[ch] for ch in range(CHANNELS, BUF_CH))

    return CentreGain(
        median_peak=tuple(medians),
        factor=tuple(factors),
        q8=tuple(q8),
        target_peak=target,
        hits=len(hits),
        current_q8=current,
        skipped=tuple(skipped),
    )


def centre_offsets_from_hits(hits: list[HitFeatures]) -> CentreOffsets | None:
    """Zero-mean onset offsets from raw centre-strike sample indices.

    A channel with no onset in a hit (`None`, sentinel 0xFFFF on the wire) is
    skipped for that hit.  Taking the median per channel and subtracting the
    mean of the measured medians fixes the gauge the same way `fit()` does, so
    the result can seed the grid fit directly.

    A soft centre strike often never crosses the threshold on the quietest
    channel.  That channel keeps offset 0.0 and is listed in `missing`; it must
    not end the run, because these offsets are only a fit seed.  None is
    returned only when no channel crossed at all.
    """
    if not hits:
        return None

    medians = [0.0] * CHANNELS
    measured: list[float] = []
    missing: list[int] = []
    for ch in range(CHANNELS):
        seen: list[int] = []
        for hit in hits:
            onset = hit.onsets_s[ch]
            if onset is not None:
                seen.append(round(onset * FS_HZ))
        if not seen:
            missing.append(ch)
            continue
        value = float(statistics.median(seen))
        medians[ch] = value
        measured.append(value)

    if not measured:
        return None

    gauge = statistics.fmean(measured)
    offsets = [0.0] * BUF_CH
    for ch in range(CHANNELS):
        if ch not in missing:
            offsets[ch] = medians[ch] - gauge

    return CentreOffsets(
        median_raw=tuple(medians),
        offsets=tuple(offsets),
        hits=len(hits),
        missing=tuple(missing),
    )


def print_gain_table(gain: CentreGain) -> None:
    print("\ncentre gain (median peak across hits):")
    print("  ch  median peak   cur q8   new q8   factor")
    for ch in range(CHANNELS):
        current = (gain.current_q8[ch] if ch < len(gain.current_q8)
                   else int(GAIN_Q8_SCALE))
        median = gain.median_peak[ch] if ch < len(gain.median_peak) else 0.0
        shown = f"{median:11.1f}" if median > 0.0 else f"{'--':>11}"
        note = "   (kept: too few clean hits)" if ch in gain.skipped else ""
        print(f"  {ch}   {shown}   "
              f"{current:6d}   {gain.q8[ch]:6d}   {gain.factor[ch]:6.3f}{note}")
    for ch in range(CHANNELS, BUF_CH):
        current = (gain.current_q8[ch] if ch < len(gain.current_q8)
                   else int(GAIN_Q8_SCALE))
        print(f"  {ch}   {'--':>11}   {current:6d}   "
              f"{gain.q8[ch]:6d}   {gain.factor[ch]:6.3f}  (aux)")


def onset_coverage(captures: list[PointCapture]) -> tuple[int, list[int]]:
    """(hits, per-TDOA-channel count of hits that produced an onset)."""
    total = sum(len(capture.hits) for capture in captures)
    counts = [
        sum(1 for capture in captures for hit in capture.hits
            if hit.onsets_s[ch] is not None)
        for ch in range(CHANNELS)
    ]
    return total, counts


def peak_map(captures: list[PointCapture]) -> list[tuple[str, int, float]]:
    """(point name, loudest channel, its median reported peak) per capture.

    A strike on a sensor should make *that* channel loudest.  When it does not,
    the channel-to-sensor mapping is wrong, which no speed/offset fit can fix.
    """
    rows: list[tuple[str, int, float]] = []
    for capture in captures:
        if not capture.hits:
            continue
        medians = [statistics.median([float(hit.peaks[ch])
                                      for hit in capture.hits])
                   for ch in range(CHANNELS)]
        loudest = max(range(CHANNELS), key=lambda ch: medians[ch])
        rows.append((capture.name, loudest, medians[loudest]))
    return rows


def print_capture_diagnostics(captures: list[PointCapture],
                              label: str = "capture") -> None:
    """Surface the two failures a TDOA fit cannot recover from."""
    total, counts = onset_coverage(captures)
    if not total:
        return
    print(f"\n{label}: {total} hit(s)")
    print("  onset coverage: "
          + ", ".join(f"ch{ch} {counts[ch]}/{total}"
                      for ch in range(CHANNELS)))
    missing = [ch for ch in range(CHANNELS) if counts[ch] == 0]
    if missing:
        print("  channels " + ", ".join(str(ch) for ch in missing)
              + " never produced an onset", file=sys.stderr)
    for name, ch, peak in peak_map(captures):
        print(f"  loudest channel at {name}: ch{ch} "
              f"(median peak {peak:.0f})")


def print_offset_table(cal: CentreOffsets) -> None:
    print("\ncentre onset offsets (raw full-rate samples):")
    print("  ch  median raw   offset")
    for ch in range(CHANNELS):
        if ch in cal.missing:
            print(f"  {ch}   {'--':>10}   {0.0:+8.3f}   (never crossed)")
            continue
        print(f"  {ch}   {cal.median_raw[ch]:10.1f}   "
              f"{cal.offsets[ch]:+8.3f}")
    for ch in range(CHANNELS, BUF_CH):
        print(f"  {ch}   {'--':>10}   {cal.offsets[ch]:+8.3f}  (aux)")


# The centre steps are measurement-only.  The old build wrote SET GAIN/SET
# OFFSET here, which mutated the device mid-measurement and made an abort
# impossible; all writes now happen in one gated apply step at the end.


# ------------------------------------------------------------- live push ----


def _open_serial(device: str, baud: int = LIVE_BAUD, timeout: float = 0.05):
    """Open the CDC port.  Kept separate so tests can substitute a fake link."""
    try:
        import serial
    except ImportError:
        sys.exit("pyserial is required: py -m pip install -r host/requirements.txt")
    return serial.Serial(device, baud, timeout=timeout)


def _pace(seconds: float = LIVE_PUSH_LINE_DELAY_S) -> None:
    """Sleep between command lines; separate so tests can use a virtual clock."""
    time.sleep(seconds)


def _now() -> float:
    """Monotonic clock; separate so tests can use a virtual clock."""
    return time.monotonic()


def _wait_for_tuning(link, parser: FrameParser,
                     timeout_s: float = LIVE_TIMEOUT_S) -> TuningFrame | None:
    """Read until a DT frame arrives or this attempt's deadline passes."""
    deadline = _now() + timeout_s
    while _now() < deadline:
        data = link.read(4096)
        if not data:
            continue
        for item in parser.feed(data):
            if isinstance(item, TuningFrame):
                return item
    return None


def verify_tuning(frame: TuningFrame, speed_mm_s: float,
                  offsets, gains_q8, sensors) -> list[str]:
    """Compare a readback frame with what was sent; one line per mismatch.

    Speed, offsets and sensor mm are checked at the x10 half-step tolerance
    (0.06, just above 0.05 so a boundary float cannot flake); gains are exact
    in Q8.  The returned lines are already formatted for the operator,
    including the channel/parameter that did not take.
    """
    problems: list[str] = []

    if abs(frame.speed_mm_s - float(speed_mm_s)) > LIVE_SPEED_TOL + 1e-9:
        problems.append(
            f"  MISMATCH speed: sent {float(speed_mm_s):.1f} mm/s, "
            f"device {frame.speed_mm_s:.1f} mm/s"
        )

    for ch, sent in enumerate(offsets):
        got = frame.onset_offsets[ch] if ch < len(frame.onset_offsets) else None
        if got is None or abs(got - float(sent)) > LIVE_OFFSET_TOL + 1e-9:
            shown = "missing" if got is None else f"{got:+.3f}"
            problems.append(
                f"  MISMATCH offset ch{ch}: sent {float(sent):+.3f} samples, "
                f"device {shown} samples"
            )

    for ch, sent in enumerate(gains_q8):
        got = frame.gains_q8[ch] if ch < len(frame.gains_q8) else None
        if got != int(sent):
            shown = "missing" if got is None else str(got)
            problems.append(
                f"  MISMATCH gain ch{ch}: sent q8 {int(sent)}, device q8 {shown}"
            )

    for ch, (x_mm, y_mm) in enumerate(sensors):
        got_x = frame.sensor_x_mm[ch] if ch < len(frame.sensor_x_mm) else None
        got_y = frame.sensor_y_mm[ch] if ch < len(frame.sensor_y_mm) else None
        if (got_x is None or got_y is None
                or abs(got_x - float(x_mm)) > LIVE_SENSOR_TOL + 1e-9
                or abs(got_y - float(y_mm)) > LIVE_SENSOR_TOL + 1e-9):
            shown = ("missing" if got_x is None or got_y is None
                     else f"({got_x:+.2f}, {got_y:+.2f})")
            problems.append(
                f"  MISMATCH sensor ch{ch}: sent ({float(x_mm):+.2f}, "
                f"{float(y_mm):+.2f}) mm, device {shown} mm"
            )

    return problems


def _set_commands(speed_mm_s: float, offsets, gains_q8, sensors) -> list[str]:
    """The SET lines for one complete calibration, in firmware-safe order."""
    commands = [f"SET SPEED {float(speed_mm_s):.1f}"]
    for ch, (x_mm, y_mm) in enumerate(sensors):
        commands.append(f"SET SENSOR {ch} {float(x_mm):.3f} {float(y_mm):.3f}")
    for ch, value in enumerate(offsets):
        commands.append(f"SET OFFSET {ch} {float(value):.6f}")
    for ch, value in enumerate(gains_q8):
        commands.append(f"SET GAIN {ch} {int(value) / GAIN_Q8_SCALE:.6f}")
    return commands


def _send_commands(link, commands) -> None:
    """Write one line per `LIVE_PUSH_LINE_DELAY_S` so the CDC ring drains."""
    for command in commands:
        link.write(encode_command(command))
        print(f"  {command}")
        _pace()
    link.flush()


def _get_tuning_on_link(link, parser: FrameParser) -> TuningFrame | None:
    """Ask for a DT frame on an open link, retrying up to the attempt limit."""
    link.write(encode_get_tuning())
    link.flush()
    _pace()
    for attempt in range(1, LIVE_READBACK_ATTEMPTS + 1):
        frame = _wait_for_tuning(link, parser)
        if frame is not None:
            return frame
        if attempt < LIVE_READBACK_ATTEMPTS:
            _pace(LIVE_READBACK_RETRY_S)
            link.write(encode_get_tuning())
            link.flush()
            _pace()
    return None


def read_device_tuning(port: str | None) -> TuningFrame:
    """Read the device's current tuning snapshot (a ``DT`` frame).

    This is the rollback source and the gain-math input, so it must not write
    anything.  Retries ``GET TUNING`` up to :data:`LIVE_READBACK_ATTEMPTS` times
    with :data:`LIVE_READBACK_RETRY_S` between attempts and raises
    :class:`LivePushError` when the device never answers.
    """
    device = port if port is not None else _resolve_port(None)
    parser = FrameParser()
    with _open_serial(device) as link:
        frame = _get_tuning_on_link(link, parser)
    if frame is None:
        raise LivePushError(
            f"device did not answer GET TUNING with a DT frame within "
            f"{LIVE_TIMEOUT_S:.1f} s x {LIVE_READBACK_ATTEMPTS} attempt(s)"
        )
    print(f"  device snapshot speed {frame.speed_mm_s:.1f} mm/s  "
          f"offsets " + ", ".join(f"{value:+.2f}"
                                  for value in frame.onset_offsets[:BUF_CH]))
    print("  device snapshot gains (q8) "
          + ", ".join(str(value) for value in frame.gains_q8[:BUF_CH])
          + f"  record_loaded={int(frame.record_loaded)} "
          f"ram_dirty={int(frame.ram_dirty)}")
    return frame


def _previous_values(previous: TuningFrame) -> tuple[float, tuple[float, ...],
                                                     tuple[int, ...],
                                                     tuple[tuple[float, float], ...]]:
    """The previous frame as (speed, BUF_CH offsets, BUF_CH gains, sensors)."""
    offsets = tuple(float(value) for value in previous.onset_offsets[:BUF_CH])
    if len(offsets) < BUF_CH:
        offsets += (0.0,) * (BUF_CH - len(offsets))
    gains = tuple(int(value) for value in previous.gains_q8[:BUF_CH])
    if len(gains) < BUF_CH:
        gains += (int(GAIN_Q8_SCALE),) * (BUF_CH - len(gains))
    sensors = tuple((float(x_mm), float(y_mm))
                    for x_mm, y_mm in zip(previous.sensor_x_mm,
                                          previous.sensor_y_mm))
    return float(previous.speed_mm_s), offsets, gains, sensors


def _restore_values(link, parser: FrameParser, previous: TuningFrame,
                    *, save: bool = False) -> list[str]:
    """Re-send `previous` on an open link and confirm it; return mismatches.

    A mismatch report here means the restore itself did not take; the caller
    prints the exact previous values so the operator can retype them.
    """
    speed, offsets, gains, sensors = _previous_values(previous)
    print("  restoring the previous device values:",
          file=sys.stderr)
    _send_commands(link, _set_commands(speed, offsets, gains, sensors))
    if save:
        link.write(encode_command("SAVE"))
        print("  SAVE (restore)", file=sys.stderr)
        _pace()
        link.flush()
    frame = _get_tuning_on_link(link, parser)
    if frame is None:
        return ["  restore readback: the device did not answer GET TUNING"]
    problems = verify_tuning(frame, speed, offsets, gains, sensors)
    if save and frame.ram_dirty:
        problems.append("  restore SAVE: ram_dirty is still set")
    return problems


def _warn_unrestored(previous: TuningFrame) -> None:
    """Loud fallback: print every previous value so it can be retyped."""
    speed, offsets, gains, sensors = _previous_values(previous)
    print("", file=sys.stderr)
    print("!! WARNING: THE DEVICE RESTORE COULD NOT BE CONFIRMED !!",
          file=sys.stderr)
    print("   The device may still hold the rejected values.  Retype the "
          "previous record:", file=sys.stderr)
    print(f"   SET SPEED {speed:.1f}", file=sys.stderr)
    for ch, value in enumerate(offsets):
        print(f"   SET OFFSET {ch} {value:.6f}", file=sys.stderr)
    for ch, value in enumerate(gains):
        print(f"   SET GAIN {ch} {value / GAIN_Q8_SCALE:.6f}   (q8 {value})",
              file=sys.stderr)
    for ch, (x_mm, y_mm) in enumerate(sensors):
        print(f"   SET SENSOR {ch} {x_mm:.3f} {y_mm:.3f}", file=sys.stderr)
    print("   then SAVE", file=sys.stderr)
    print("", file=sys.stderr)


def apply_to_device(port: str | None, speed_mm_s: float, offsets, gains_q8,
                    sensors, previous: TuningFrame, *, save: bool = True,
                    verify: bool = True, extra_commands=None) -> TuningFrame:
    """Apply one complete calibration, verify it, then optionally persist it.

    This is the single device-write entry point.  It sends speed, sensor
    geometry, offsets and gains one line at a time with
    :data:`LIVE_PUSH_LINE_DELAY_S` between lines so the firmware's command ring
    drains.  It then reads back a ``DT`` frame and compares it with the target:
    on any mismatch it restores `previous` (without a ``SAVE``) and raises
    :class:`LivePushError`, so the device ends up holding the values it started
    with.  Only after a clean match does it send ``SAVE``; if the RAM-dirty bit
    is still set it restores `previous`, saves, and raises.  If the restore
    itself cannot be confirmed the caller prints the exact previous values.
    """
    if len(offsets) != BUF_CH:
        raise ValueError(f"offsets needs {BUF_CH} entries")
    if len(gains_q8) != BUF_CH:
        raise ValueError(f"gains_q8 needs {BUF_CH} entries")
    if len(sensors) != CHANNELS:
        raise ValueError(f"sensors needs {CHANNELS} entries")

    device = port if port is not None else _resolve_port(None)
    target = _set_commands(speed_mm_s, offsets, gains_q8, sensors)
    if extra_commands:
        target.extend(extra_commands)

    print(f"live apply: {device}")
    frame: TuningFrame | None = None
    final: TuningFrame | None = None
    failure: str | None = None
    restore_problems: list[str] = []
    parser = FrameParser()

    with _open_serial(device) as link:
        _send_commands(link, target)
        frame = _get_tuning_on_link(link, parser)

        if frame is None:
            problems = [f"  MISMATCH readback: no DT frame within "
                        f"{LIVE_TIMEOUT_S:.1f} s x {LIVE_READBACK_ATTEMPTS} "
                        f"attempt(s)"]
        elif verify:
            problems = verify_tuning(frame, speed_mm_s, offsets, gains_q8,
                                     sensors)
        else:
            problems = []

        if problems:
            for line in problems:
                print(line, file=sys.stderr)
            print("  the device did not match the target; rolling back",
                  file=sys.stderr)
            restore_problems = _restore_values(link, parser, previous)
            if restore_problems:
                failure = (f"{len(problems)} parameter(s) did not take effect on "
                           f"the device; the rollback could NOT be confirmed")
            else:
                failure = (f"{len(problems)} parameter(s) did not take effect on "
                           f"the device; the previous values were restored and "
                           f"nothing was saved")
        else:
            assert frame is not None
            print(f"  readback speed {frame.speed_mm_s:.1f} mm/s  offsets "
                  + ", ".join(f"{value:+.2f}"
                              for value in frame.onset_offsets[:BUF_CH]))
            print("  readback gains (q8) "
                  + ", ".join(str(value) for value in frame.gains_q8[:BUF_CH])
                  + "  sensors "
                  + ", ".join(f"({x:+.1f},{y:+.1f})"
                              for x, y in zip(frame.sensor_x_mm,
                                              frame.sensor_y_mm)))
            print(f"  device flags: record_loaded={int(frame.record_loaded)} "
                  f"ram_dirty={int(frame.ram_dirty)}")

            if save:
                link.write(encode_command("SAVE"))
                print("  SAVE")
                _pace()
                link.flush()
                after = _get_tuning_on_link(link, parser)
                if after is None:
                    print("  SAVE readback: the device did not answer",
                          file=sys.stderr)
                    restore_problems = _restore_values(link, parser, previous,
                                                       save=True)
                    if restore_problems:
                        failure = ("persistence could not be confirmed; the "
                                   "previous record could NOT be restored")
                    else:
                        failure = ("persistence could not be confirmed; the "
                                   "previous record was restored")
                elif after.ram_dirty:
                    print("  SAVE did not clear ram_dirty; rolling back",
                          file=sys.stderr)
                    restore_problems = _restore_values(link, parser, previous,
                                                       save=True)
                    if restore_problems:
                        failure = ("the device did not persist the push (SAVE "
                                   "was not accepted); the previous record could "
                                   "NOT be restored")
                    else:
                        failure = ("the device did not persist the push (SAVE "
                                   "was not accepted); the previous record was "
                                   "restored")
                else:
                    final = after
                    print(f"  SAVE accepted; ram_dirty=0 "
                          f"record_loaded={int(after.record_loaded)}")
            else:
                final = frame

    if failure is not None:
        if restore_problems:
            for line in restore_problems:
                print(line, file=sys.stderr)
            _warn_unrestored(previous)
        raise LivePushError(failure)

    assert final is not None
    if verify:
        print(f"  live apply verified: speed {final.speed_mm_s:.1f} mm/s")
        print("  final offsets " + ", ".join(
            f"{value:+.3f}" for value in final.onset_offsets[:BUF_CH])
            + " samples")
        print("  final gains (q8) " + ", ".join(
            str(value) for value in final.gains_q8[:BUF_CH]))
        print("  final sensors " + ", ".join(
            f"({x:+.2f},{y:+.2f})"
            for x, y in zip(final.sensor_x_mm, final.sensor_y_mm)) + " mm")
        print(f"  final flags: record_loaded={int(final.record_loaded)} "
              f"ram_dirty={int(final.ram_dirty)}")
    else:
        print("  live apply sent (readback verification skipped)")
    return final



def _gain_q8_from_payload(payload: dict) -> tuple[int, ...]:
    """BUF_CH Q8 gains from a calib.json payload; unity when absent."""
    gains = [int(GAIN_Q8_SCALE)] * BUF_CH
    block = payload.get("gain")
    if isinstance(block, dict) and isinstance(block.get("q8"), list):
        for ch, value in enumerate(block["q8"][:BUF_CH]):
            try:
                gains[ch] = int(value)
            except (TypeError, ValueError):
                pass
    return tuple(gains)


def load_gain_q8(calib_path: Path) -> tuple[int, ...]:
    payload = json.loads(calib_path.read_text(encoding="utf-8"))
    return _gain_q8_from_payload(payload)


def load_push_values(calib_path: Path) -> tuple[float, tuple[float, ...],
                                                tuple[int, ...],
                                                tuple[tuple[float, float], ...]]:
    """Speed, BUF_CH offsets, BUF_CH Q8 gains and sensor positions from calib."""
    payload = json.loads(calib_path.read_text(encoding="utf-8"))
    speed, offsets = load_timing(calib_path)

    gains = _gain_q8_from_payload(payload)

    sensors: list[tuple[float, float]] = []
    for sensor in sorted(payload.get("sensors", []),
                         key=lambda entry: entry.get("channel", 0)):
        try:
            sensors.append((float(sensor["x_mm"]), float(sensor["y_mm"])))
        except (KeyError, TypeError, ValueError):
            continue
    if len(sensors) < CHANNELS:
        sys.exit(f"{calib_path}: need {CHANNELS} sensor positions to push live")

    return (float(speed), tuple(offsets[:BUF_CH]), gains,
            tuple(sensors[:CHANNELS]))


def push_loaded(port: str | None, calib_path: Path) -> int:
    """Apply what calib.json already holds; return a process exit code.

    Kept for callers that want the raw apply without the CLI plan/prompt; the
    CLI itself uses the gated path in `main`.  The rollback snapshot is read
    first so a rejected push always leaves the device unchanged.
    """
    speed, offsets, gains, sensors = load_push_values(calib_path)
    try:
        previous = read_device_tuning(port)
        apply_to_device(port, speed, offsets, gains, sensors, previous)
    except LivePushError as exc:
        print(f"live push failed: {exc}", file=sys.stderr)
        return 1
    return 0


# ------------------------------------------------------------------- fit ----


def corrected_distances(hit: HitFeatures, offsets: tuple[float, ...],
                        speed_mm_s: float) -> tuple[list[float], int] | None:
    """Extra path length per channel for one hit, or None with <3 onsets."""
    corrected: list[float | None] = []
    for ch in range(CHANNELS):
        onset = hit.onsets_s[ch]
        corrected.append(None if onset is None else onset * FS_HZ - offsets[ch])

    seen = [ch for ch in range(CHANNELS) if corrected[ch] is not None]
    if len(seen) < 3:
        return None

    ref = min(seen, key=lambda ch: corrected[ch])  # type: ignore[arg-type]
    base = corrected[ref]
    assert base is not None
    dist = [float("nan")] * CHANNELS
    for ch in seen:
        value = corrected[ch]
        assert value is not None
        dist[ch] = (value - base) * speed_mm_s / FS_HZ
    return dist, ref


def evaluate(captures: list[PointCapture], points: list[tuple[float, float]],
             speed_mm_s: float, offsets: tuple[float, ...]) -> dict:
    per_point: list[tuple[str, list[float]]] = []
    errors: list[float] = []
    total = 0

    for capture in captures:
        point_errors: list[float] = []
        for hit in capture.hits:
            total += 1
            measurement = corrected_distances(hit, offsets, speed_mm_s)
            if measurement is None:
                continue
            dist, ref = measurement
            fix = solve(points, dist, ref)
            if not fix.valid:
                continue
            point_errors.append(math.hypot(fix.x_mm - capture.x_mm,
                                           fix.y_mm - capture.y_mm))
        per_point.append((capture.name, point_errors))
        errors.extend(point_errors)

    ordered = sorted(errors)
    if ordered:
        trim = int(len(ordered) * 0.10)
        used = ordered[:len(ordered) - trim] if trim else ordered
        trimmed_mean = statistics.fmean(used)
        median = statistics.median(ordered)
        p95 = ordered[round(0.95 * (len(ordered) - 1))]
        maximum = ordered[-1]
    else:
        trimmed_mean = median = p95 = maximum = float("inf")

    valid_rate = len(errors) / total if total else 0.0
    objective = trimmed_mean + 100.0 * (1.0 - valid_rate)
    return {
        "objective": objective,
        "per_point": per_point,
        "errors": errors,
        "count": len(errors),
        "total": total,
        "valid_rate": valid_rate,
        "median": median,
        "p95": p95,
        "max": maximum,
    }


def fit_speed(captures: list[PointCapture], points: list[tuple[float, float]],
              offsets: tuple[float, ...]) -> float:
    def objective(speed: float) -> float:
        return evaluate(captures, points, speed, offsets)["objective"]

    best_speed = DEFAULT_SPEED
    best = float("inf")
    speed = MIN_SPEED
    while speed <= MAX_SPEED:
        value = objective(speed)
        if value < best:
            best, best_speed = value, speed
        speed += 1000.0

    for step, span in ((100.0, 2000.0), (10.0, 300.0), (2.0, 50.0)):
        center = best_speed
        speed = max(MIN_SPEED, center - span)
        stop = min(MAX_SPEED, center + span)
        while speed <= stop:
            value = objective(speed)
            if value < best:
                best, best_speed = value, speed
            speed += step
    return best_speed


def offsets_from_known_positions(captures: list[PointCapture],
                                 points: list[tuple[float, float]],
                                 speed_mm_s: float) -> tuple[float, ...] | None:
    """One-shot offset estimate from TDOA residuals at known positions.

    With a candidate speed, every hit at a known point gives
        r_ch = (onset_ch - onset_ref) - (d_ch - d_ref) / v
    which equals offset_ch - offset_ref (the common strike time cancels).
    Taking the median across hits recovers the offsets without the local
    minima of coordinate descent.
    """
    residuals: list[list[float]] = [[] for _ in range(CHANNELS)]

    for capture in captures:
        for hit in capture.hits:
            onsets = [hit.onsets_s[ch] for ch in range(CHANNELS)]
            if any(onset is None for onset in onsets):
                continue
            distances = [
                math.hypot(capture.x_mm - sensor[0], capture.y_mm - sensor[1])
                for sensor in points
            ]
            ref = onsets[0]
            assert ref is not None
            ref_onset = ref * FS_HZ
            for ch in range(1, CHANNELS):
                onset = onsets[ch]
                assert onset is not None
                measured = (onset * FS_HZ) - ref_onset
                predicted = ((distances[ch] - distances[0])
                             / speed_mm_s * FS_HZ)
                residuals[ch].append(measured - predicted)

    if not any(residuals[ch] for ch in range(1, CHANNELS)):
        return None

    offsets = [0.0]
    for ch in range(1, CHANNELS):
        offsets.append(statistics.median(residuals[ch])
                       if residuals[ch] else 0.0)
    median = statistics.median(offsets)
    return tuple(value - median for value in offsets)


FIT_DIST_SCALE_MM = 100.0


def fit_linear(captures: list[PointCapture], points: list[tuple[float, float]],
               initial_offsets: tuple[float, ...] | None = None):
    """Wave speed and onset offsets by least squares on timing residuals.

    For a hit at a known point, with k = samples per mm and o the per-channel
    onset offsets::

        (t_i - t_0) * FS  =  (d_i - d_0) * k  +  (o_i - o_0)

    which is linear in (k, o_1 .. o_{n-1}).  No solver is involved, so a strike
    recorded at a sensor position - exactly on the TDOA singularity - is fine.

    Two details matter for real data:
      * the distance column is divided by FIT_DIST_SCALE_MM so it stays the
        same order as the unit offset columns.  Unscaled, the system is about
        1e5 ill-conditioned and lstsq truncates, returning a solution that fits
        worse than the starting guess;
      * hits whose residual is far above the median are dropped and the fit is
        repeated.  One bad onset (a light strike, or crosstalk arriving before
        the acoustic wave) otherwise drags the speed wildly.

    A linear solve has no starting point, so `initial_offsets` can only choose
    the free common gauge (a common shift cancels in TDOA).  Passing the centre
    measurement keeps calib.json's zero-mean convention.

    Returns (speed_mm_s, offsets, metrics), or None when there is not enough
    data, the strikes span too little geometry, or the fit is not physical.
    """
    n = min(len(points), CHANNELS)
    if n < 3:
        return None

    blocks: list[tuple[list[list[float]], list[float]]] = []

    for capture in captures:
        distances = [
            math.hypot(capture.x_mm - x, capture.y_mm - y) for x, y in points[:n]
        ]
        for hit in capture.hits:
            onsets = [hit.onsets_s[ch] for ch in range(n)]
            if any(onset is None for onset in onsets):
                continue
            base_onset = onsets[0]
            assert base_onset is not None
            base = base_onset * FS_HZ
            rows: list[list[float]] = []
            rhs: list[float] = []
            for ch in range(1, n):
                onset = onsets[ch]
                assert onset is not None
                row = [0.0] * n
                row[0] = (distances[ch] - distances[0]) / FIT_DIST_SCALE_MM
                row[ch] = 1.0                 # this channel's own offset
                rows.append(row)
                rhs.append(onset * FS_HZ - base)
            blocks.append((rows, rhs))

    if len(blocks) < 2:
        return None

    keep = list(range(len(blocks)))
    solution = None

    for _ in range(4):
        matrix = np.array([row for i in keep for row in blocks[i][0]], dtype=float)
        target = np.array([value for i in keep for value in blocks[i][1]],
                          dtype=float)

        # Strikes that never move give duplicate rows: speed and offsets cannot
        # be separated, so refuse rather than return a made-up answer.
        if np.linalg.matrix_rank(matrix) < n:
            return None

        solution, *_ = np.linalg.lstsq(matrix, target, rcond=None)

        per_hit = []
        for i in keep:
            residual = (np.array(blocks[i][0], dtype=float) @ solution
                        - np.array(blocks[i][1], dtype=float))
            per_hit.append(float(np.sqrt(np.mean(residual ** 2))))

        limit = max(3.0 * statistics.median(per_hit), 6.0)
        trimmed = [i for i, value in zip(keep, per_hit) if value <= limit]
        if len(trimmed) == len(keep) or len(trimmed) < 2:
            break
        keep = trimmed

    assert solution is not None
    k = float(solution[0]) / FIT_DIST_SCALE_MM        # samples per mm
    if not math.isfinite(k) or k <= 0.0:
        return None

    residual = (
        np.array([row for i in keep for row in blocks[i][0]], dtype=float) @ solution
        - np.array([value for i in keep for value in blocks[i][1]], dtype=float)
    )
    rms = float(np.sqrt(np.mean(residual ** 2)))

    metrics = {
        "count": len(keep),
        "total": len(blocks),
        "dropped": len(blocks) - len(keep),
        "rms_samples": rms,
        "rms_mm": rms / k,
        "max_mm": float(np.max(np.abs(residual))) / k,
    }
    offsets = [0.0] + [float(value) for value in solution[1:n]]
    if initial_offsets is not None:
        gauge = statistics.fmean(initial_offsets[:n])
        offsets = [value - statistics.fmean(offsets) + gauge for value in offsets]
    return FS_HZ / k, tuple(offsets), metrics


def fit_offsets(captures: list[PointCapture], points: list[tuple[float, float]],
                speed_mm_s: float, offsets: tuple[float, ...]) -> tuple[float, ...]:
    current = list(offsets)

    for step in (2.0, 1.0, 0.5, 0.25):
        for _ in range(2):
            improved = False
            for ch in range(CHANNELS):
                best_value = evaluate(captures, points, speed_mm_s,
                                      tuple(current))["objective"]
                best_offset = current[ch]
                for delta in (-step, step):
                    trial = current.copy()
                    trial[ch] += delta
                    value = evaluate(captures, points, speed_mm_s,
                                     tuple(trial))["objective"]
                    if value + 1e-9 < best_value:
                        best_value = value
                        best_offset = trial[ch]
                        improved = True
                current[ch] = best_offset
            median = statistics.median(current)
            current = [value - median for value in current]
            if not improved:
                break
    return tuple(current)


def fit(captures: list[PointCapture], points: list[tuple[float, float]],
        initial_speed: float, initial_offsets: tuple[float, ...]) -> tuple[float, tuple[float, ...]]:
    speed = initial_speed
    offsets = tuple(initial_offsets)

    # The linear offset estimate is much better conditioned than coordinate
    # descent on its own; alternate it with the 1D speed search.
    for _ in range(3):
        linear = offsets_from_known_positions(captures, points, speed)
        if linear is not None:
            offsets = linear
        else:
            offsets = fit_offsets(captures, points, speed, offsets)
        speed = fit_speed(captures, points, offsets)

    # Small coordinate-descent pass to clean up the last fraction of a sample.
    offsets = fit_offsets(captures, points, speed, offsets)
    speed = fit_speed(captures, points, offsets)
    return speed, offsets


def fit_geometry(captures: list[PointCapture], initial_points: list[tuple[float, float]],
                 initial_speed: float, initial_offsets: tuple[float, ...],
                 model: str = "angles", exclude_clipped: bool = False,
                 exclude_names: frozenset[str] = frozenset(),
                 prior_mm: float = 10.0,
                 prior_deg: float = 10.0) -> tuple[np.ndarray, float, tuple[float, ...], int, int]:
    """Fit sensor positions, speed and offsets from known-position TDOA.

    model="angles" keeps the sensors on a common circle and fits the radius and
    four angles (5 geometry parameters).  model="free" fits all eight x/y
    coordinates with a prior toward the current positions.  In both cases the
    fit uses raw onset differences, so the current speed/offset values do not
    bias it.
    """
    try:
        from scipy.optimize import least_squares
    except ImportError:
        sys.exit("--fit-geometry needs scipy: python -m pip install scipy")

    observations = []
    skipped = 0
    for capture in captures:
        if capture.name in exclude_names:
            continue
        for hit in capture.hits:
            if exclude_clipped and any(hit.clipped):
                skipped += 1
                continue
            onsets = [None if onset is None else onset * FS_HZ
                      for onset in hit.onsets_s]
            if any(onset is None for onset in onsets):
                skipped += 1
                continue
            observations.append((capture.x_mm, capture.y_mm,
                                 np.asarray(onsets, dtype=float)))
    if len(observations) < 8:
        raise ValueError(f"only {len(observations)} usable hits for geometry fit")

    initial_sensors = np.asarray(initial_points, dtype=float)
    initial_angles = np.arctan2(initial_sensors[:, 1], initial_sensors[:, 0])
    initial_radius = float(np.mean(np.linalg.norm(initial_sensors, axis=1)))
    initial_offsets = tuple(float(value) for value in initial_offsets)
    initial_tail = np.asarray(initial_offsets[1:], dtype=float)

    if model == "angles":
        def unpack_angles(params):
            radius = params[0]
            angles = params[1:5]
            sensors = np.column_stack([radius * np.cos(angles),
                                       radius * np.sin(angles)])
            speed = params[5]
            offsets = np.array([0.0, params[6], params[7], params[8]])
            return sensors, speed, offsets

        start = np.r_[initial_radius, initial_angles, initial_speed, initial_tail]

        def residuals_angles(params):
            sensors, speed, offsets = unpack_angles(params)
            out = []
            for x_mm, y_mm, onsets in observations:
                point = np.array([x_mm, y_mm])
                distances = np.linalg.norm(point[None, :] - sensors, axis=1)
                predicted = ((distances - distances[0]) / speed * FS_HZ
                             + (offsets - offsets[0]))
                out.extend((onsets - onsets[0] - predicted)[1:])
            out.append((params[0] - initial_radius) / 5.0)
            out.extend((params[1:5] - initial_angles) / np.radians(prior_deg))
            return np.asarray(out)

        unpack = unpack_angles
        residuals = residuals_angles
    elif model == "free":
        def unpack_free(params):
            sensors = params[:8].reshape(4, 2)
            speed = params[8]
            offsets = np.array([0.0, params[9], params[10], params[11]])
            return sensors, speed, offsets

        start = np.r_[initial_sensors.ravel(), initial_speed, initial_tail]

        def residuals_free(params):
            sensors, speed, offsets = unpack_free(params)
            out = []
            for x_mm, y_mm, onsets in observations:
                point = np.array([x_mm, y_mm])
                distances = np.linalg.norm(point[None, :] - sensors, axis=1)
                predicted = ((distances - distances[0]) / speed * FS_HZ
                             + (offsets - offsets[0]))
                out.extend((onsets - onsets[0] - predicted)[1:])
            out.extend((params[:8] - initial_sensors.ravel()) / prior_mm)
            return np.asarray(out)

        unpack = unpack_free
        residuals = residuals_free
    else:
        raise ValueError(f"unknown geometry model {model!r}")

    result = least_squares(residuals, start, loss="soft_l1", f_scale=1.0,
                           max_nfev=10000)
    sensors, speed, offsets = unpack(result.x)
    median = float(np.median(offsets))
    offsets = offsets - median
    return (sensors, float(speed), tuple(float(value) for value in offsets),
            len(observations), skipped)


def sensor_shape(sensors: np.ndarray) -> dict[int, tuple[float, float, float]]:
    shape = {}
    for ch, (x_mm, y_mm) in enumerate(sensors):
        angle = math.degrees(math.atan2(float(y_mm), float(x_mm))) % 360.0
        shape[ch] = (angle, float(x_mm), float(y_mm))
    return shape


def print_geometry(sensors: np.ndarray, speed_mm_s: float,
                   offsets: tuple[float, ...]) -> None:
    print("\nFitted geometry:")
    for ch, (x_mm, y_mm) in enumerate(sensors):
        angle = math.degrees(math.atan2(float(y_mm), float(x_mm))) % 360.0
        radius = math.hypot(float(x_mm), float(y_mm))
        print(f"  ch{ch}: ({x_mm:+8.2f}, {y_mm:+8.2f}) mm  "
              f"angle {angle:6.1f} deg  r {radius:6.2f} mm")
    print(f"  speed {speed_mm_s:.1f} mm/s")
    print("  offsets (samples): "
          + ", ".join(f"{value:+.3f}" for value in offsets))


# --------------------------------------------------------------- reports ----


def print_metrics(label: str, metrics: dict) -> None:
    print(
        f"{label}: valid {metrics['count']}/{metrics['total']}  "
        f"median {metrics['median']:.1f} mm  "
        f"p95 {metrics['p95']:.1f} mm  "
        f"max {metrics['max']:.1f} mm"
    )


def print_per_point(metrics: dict) -> None:
    print("\n  point              n   median   max")
    for name, errors in metrics["per_point"]:
        if errors:
            print(f"  {name:<18} {len(errors):2d}  "
                  f"{statistics.median(errors):7.1f}  {max(errors):7.1f}")
        else:
            print(f"  {name:<18}  0       --      --")


def timing_metrics(captures: list[PointCapture], points: list[tuple[float, float]],
                   speed_mm_s: float, offsets: tuple[float, ...]) -> dict:
    """Timing residual for a given speed and offset set, in samples and mm.

    Same model as `fit_linear`, so a sensor-only run can show a before/after
    comparison without ever invoking the solver on a strike that sits on a
    sensor, where the TDOA fix is singular.
    """
    n = min(len(points), CHANNELS)
    k = FS_HZ / speed_mm_s
    residual: list[float] = []
    used = 0

    for capture in captures:
        distances = [
            math.hypot(capture.x_mm - x, capture.y_mm - y) for x, y in points[:n]
        ]
        for hit in capture.hits:
            onsets = [hit.onsets_s[ch] for ch in range(n)]
            if any(onset is None for onset in onsets):
                continue
            base_onset = onsets[0]
            assert base_onset is not None
            used += 1
            base = base_onset * FS_HZ
            for ch in range(1, n):
                onset = onsets[ch]
                assert onset is not None
                predicted = ((distances[ch] - distances[0]) * k
                             + (offsets[ch] - offsets[0]))
                residual.append(onset * FS_HZ - base - predicted)

    if not residual:
        return {"count": used, "rms_mm": float("inf"), "max_mm": float("inf")}

    rms = math.sqrt(sum(value * value for value in residual) / len(residual))
    return {
        "count": used,
        "rms_samples": rms,
        "rms_mm": rms / k,
        "max_mm": max(abs(value) for value in residual) / k,
    }


def print_timing(label: str, metrics: dict) -> None:
    print(f"{label}: timing residual rms {metrics['rms_mm']:.2f} mm  "
          f"max {metrics['max_mm']:.2f} mm  ({metrics['count']} hit(s))")


def print_firmware(speed_mm_s: float, offsets: tuple[float, ...],
                   shape: dict[int, tuple[float, float, float]] | None = None,
                   radius_mm: float = RADIUS_MM) -> None:
    print("\nFirmware values:")
    print(f"  #define HIT_SPEED_MM_PER_S   {speed_mm_s:.1f}f")
    timing = TimingCal(
        onset_offset_samples=tuple(offsets),
        hits=0,
        used_hits=0,
        speed_mm_s=speed_mm_s,
    )
    print(render_timing_block(timing))
    if shape is not None:
        print(render_sensor_block(shape, radius_mm))


def halfwave_samples_from_captures(captures: list[PointCapture]):
    """(direction, radius, width) for every hit that carried a half-wave."""
    samples = []
    for capture in captures:
        radius = math.hypot(capture.x_mm, capture.y_mm)
        direction = direction_of(capture.x_mm, capture.y_mm)
        for hit in capture.hits:
            if hit.half_wave_samples:
                samples.append(WidthSample(
                    direction, radius, float(hit.half_wave_samples)
                ))
    return samples


def fit_halfwave(captures: list[PointCapture], band_mm=None):
    """Fit the centre-channel half-wave width to radius, or None.

    Pairs every hit that recorded a half-wave with the radius of the point it
    was struck at.  The mapping is monotone (a longer half-wave means closer to
    the centre), velocity-independent, and does not depend on the wave-speed
    model, so it can serve as a radial prior for branch picking as well as a
    standalone radial estimate.

    Only points inside ``band_mm`` are fitted.  The near-centre width is
    non-monotonic (it collides with the outer band), so the default calibration
    run records those points for the per-direction diagnostic but keeps them
    out of the global curve.
    """
    return fit_samples(halfwave_samples_from_captures(captures), band_mm)


def write_halfwave(args, captures: list[PointCapture]) -> int:
    """Fit global + per-direction models, print the report, write the JSON."""
    fit_band = tuple(args.halfwave_band) if args.halfwave_band else None
    usage_band = (args.halfwave_max_tdoa, HALF_WAVE_EDGE_MM)
    samples = halfwave_samples_from_captures(captures)
    model = fit_samples(samples, fit_band)
    if model is None:
        sys.exit("--halfwave: no hit carried a measurable centre half-wave "
                 "in the fit band; check the centre sensor (a clipped centre "
                 "strike reports no width)")

    direction_models = fit_direction_models(samples, band_mm=fit_band)
    evaluation = evaluate_direction_models(
        samples, direction_models, usage_band,
        tdoa_min_mm=args.halfwave_min_tdoa,
        tdoa_max_mm=args.halfwave_max_tdoa,
    )
    report = direction_report(samples, model, usage_band)
    print()
    print(render_direction_report(report))
    print()
    print(render_direction_model_summary(direction_models, evaluation))

    fit_txt = (f"{fit_band[0]:g}-{fit_band[1]:g} mm"
               if fit_band else "all points")
    source = args.halfwave_source or (
        f"halfwave calibration {time.strftime('%Y-%m-%dT%H:%M')}, "
        f"{model.samples} hit(s), fit {fit_txt}, "
        f"TDOA {args.halfwave_min_tdoa:g}-{args.halfwave_max_tdoa:g} mm, "
        f"global RMS {model.rms_mm:.1f} mm, "
        f"fallback RMS {evaluation['rms_mm']:.1f} mm"
    )
    write_model_json(Path(args.halfwave), model, samples, usage_band,
                     args.halfwave_min_tdoa, source,
                     direction_models=direction_models,
                     tdoa_min_mm=args.halfwave_min_tdoa,
                     tdoa_max_mm=args.halfwave_max_tdoa)
    print(f"\ncentre half-wave model: global {len(model.widths)} breakpoints, "
          f"{model.samples} hit(s), RMS {model.rms_mm:.1f} mm -> "
          f"{args.halfwave}")
    print(f"per-direction models: {len(direction_models.models)}; "
          f"report: {len(report['directions'])} direction(s)")
    if args.halfwave_header:
        write_halfwave_header(
            Path(args.halfwave_header), direction_models, usage_band,
            args.halfwave_min_tdoa, args.halfwave_max_tdoa, source,
        )
        print(f"firmware header -> {args.halfwave_header}")
    return 0


def write_calib_json(calib_path: Path, speed_mm_s: float,
                     offsets: tuple[float, ...], metrics: dict,
                     captures: list[PointCapture],
                     shape: dict[int, tuple[float, float, float]] | None = None,
                     gain: CentreGain | None = None) -> TimingCal:
    """Rewrite calib.json (with a .bak) from the values just applied/fitted.

    This is the host's own record: it must be updated after a successful live
    apply even when no header is requested, so a later ``--push-only`` cannot
    push stale values.  Returns the `TimingCal` written, so `write_header` can
    reuse it without re-deriving the timing block.
    """
    payload = json.loads(calib_path.read_text(encoding="utf-8"))
    original = calib_path.read_text(encoding="utf-8")
    calib_path.with_name(calib_path.name + ".bak").write_text(
        original, encoding="utf-8"
    )

    captured_hits = sum(len(capture.hits) for capture in captures)
    if not captured_hits:
        # A --push-only apply has no captures; keep the existing hit counts
        # instead of zeroing useful calibration metadata.
        existing = payload.get("timing")
        if isinstance(existing, dict):
            try:
                captured_hits = int(existing.get("hits", 0) or 0)
            except (TypeError, ValueError):
                captured_hits = 0

    timing_cal = TimingCal(
        onset_offset_samples=tuple(round(float(value), 6) for value in offsets),
        hits=captured_hits,
        used_hits=metrics["count"],
        speed_mm_s=round(float(speed_mm_s), 1),
        method="grid",
    )
    timing = payload.get("timing")
    if not isinstance(timing, dict):
        timing = {}
    timing.update(timing_cal.payload())
    payload["timing"] = timing

    if gain is not None:
        payload["gain"] = gain.payload()

    if shape is not None:
        sensors = []
        for ch in range(CHANNELS):
            angle, x_mm, y_mm = shape[ch]
            sensors.append({
                "channel": ch,
                "angle_deg": round(angle, 3),
                "x_mm": round(x_mm, 3),
                "y_mm": round(y_mm, 3),
            })
        payload["sensors"] = sensors
        payload["radius_mm"] = round(
            statistics.fmean(math.hypot(x_mm, y_mm)
                             for _angle, x_mm, y_mm in shape.values()), 3
        )
    calib_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"  updated {calib_path} (backup {calib_path.name}.bak)")
    return timing_cal


def write_header(header_path: Path, calib_path: Path, speed_mm_s: float,
                 shape: dict[int, tuple[float, float, float]] | None = None,
                 timing_cal: TimingCal | None = None) -> None:
    """Rewrite hit_geom.h from the freshly written calib.json.

    The device flash record is the runtime source of truth, so this is only
    called when the operator explicitly asked for the header (`--apply`).
    """
    payload = json.loads(calib_path.read_text(encoding="utf-8"))

    shape = shape or {
        int(sensor["channel"]): (
            float(sensor["angle_deg"]),
            float(sensor["x_mm"]),
            float(sensor["y_mm"]),
        )
        for sensor in payload["sensors"]
    }
    radius = float(payload.get("radius_mm", RADIUS_MM))

    gain_q8 = None
    gain_block = payload.get("gain")
    if isinstance(gain_block, dict) and isinstance(gain_block.get("q8"), list):
        try:
            gain_q8 = [int(value) for value in gain_block["q8"]]
        except (TypeError, ValueError):
            gain_q8 = None

    if timing_cal is None:
        block = payload.get("timing")
        if not isinstance(block, dict):
            block = {}
        raw_offsets = block.get("onset_offset_samples", [])
        try:
            offset_samples = tuple(float(value)
                                   for value in raw_offsets[:CHANNELS])
        except (TypeError, ValueError):
            offset_samples = ()
        timing_cal = TimingCal(
            onset_offset_samples=offset_samples,
            hits=int(block.get("hits", 0) or 0),
            used_hits=int(block.get("used_hits", 0) or 0),
            speed_mm_s=float(speed_mm_s),
            method=str(block.get("method", "grid")),
        )

    sync_header(header_path, shape, radius, timing_cal,
                speed_mm_s=speed_mm_s, gain_q8=gain_q8)
    print(f"  updated {header_path}")


def apply_calibration(calib_path: Path, header_path: Path, speed_mm_s: float,
                      offsets: tuple[float, ...], metrics: dict,
                      captures: list[PointCapture],
                      shape: dict[int, tuple[float, float, float]] | None = None,
                      gain: CentreGain | None = None) -> None:
    """Write both calib.json and hit_geom.h (legacy convenience wrapper)."""
    timing_cal = write_calib_json(calib_path, speed_mm_s, offsets, metrics,
                                  captures, shape=shape, gain=gain)
    write_header(header_path, calib_path, speed_mm_s, shape=shape,
                 timing_cal=timing_cal)


# -------------------------------------------------------------------- cli ----


def _plan_lines(speed_mm_s: float, offsets, gains_q8, sensors, previous:
                TuningFrame | None,
                title: str = "Device apply plan:",
                extra: list[str] | None = None) -> list[str]:
    """Human-readable plan, with before -> after deltas when we have a frame."""
    lines = [title]
    if extra:
        lines.append("  detector thresholds (applied with the calibration):")
        lines.extend(f"    {command}" for command in extra)
    if previous is None:
        lines.append(f"  speed    {float(speed_mm_s):10.1f} mm/s")
        for ch, value in enumerate(offsets):
            lines.append(f"  offset ch{ch}  {float(value):+9.3f} samples")
        for ch, value in enumerate(gains_q8):
            lines.append(f"  gain   ch{ch}  q8 {int(value):4d}  "
                         f"(x{int(value) / GAIN_Q8_SCALE:.3f})")
        for ch, (x_mm, y_mm) in enumerate(sensors):
            lines.append(f"  sensor ch{ch}  ({float(x_mm):+.2f}, "
                         f"{float(y_mm):+.2f}) mm")
        return lines

    old_speed, old_offsets, old_gains, old_sensors = _previous_values(previous)
    lines.append(f"  speed    {old_speed:10.1f} -> {float(speed_mm_s):10.1f} "
                 f"mm/s")
    for ch, value in enumerate(offsets):
        old = old_offsets[ch] if ch < len(old_offsets) else float("nan")
        lines.append(f"  offset ch{ch}  {old:+9.3f} -> {float(value):+9.3f} "
                     f"samples")
    for ch, value in enumerate(gains_q8):
        old = old_gains[ch] if ch < len(old_gains) else 0
        lines.append(f"  gain   ch{ch}  q8 {old:4d} -> {int(value):4d}  "
                     f"(x{int(value) / GAIN_Q8_SCALE:.3f})")
    for ch, (x_mm, y_mm) in enumerate(sensors):
        if ch < len(old_sensors):
            old_x, old_y = old_sensors[ch]
            lines.append(f"  sensor ch{ch}  ({old_x:+.2f}, {old_y:+.2f}) -> "
                         f"({float(x_mm):+.2f}, {float(y_mm):+.2f}) mm")
        else:
            lines.append(f"  sensor ch{ch}  ({float(x_mm):+.2f}, "
                         f"{float(y_mm):+.2f}) mm")
    return lines


def _confirm_apply(plan_lines: list[str]) -> bool:
    """Print the plan and ask for consent; anything but yes is an abort."""
    print()
    for line in plan_lines:
        print(line)
    print()
    try:
        answer = input("Apply these settings to the device? "
                       "[a]pply / [q]uit: ")
    except EOFError:
        answer = ""
    if answer.strip().lower() in {"a", "apply", "y", "yes"}:
        return True
    print("Aborted; the device and files were not changed.")
    return False


def _run_push_only(args, calib_path: Path) -> int:
    """The one `--push-only`/`--push` path: snapshot, plan, gate, apply."""
    speed, offsets, gains, sensors = load_push_values(calib_path)

    previous: TuningFrame | None = None
    try:
        previous = read_device_tuning(args.port)
    except LivePushError as exc:
        if not args.dry_run:
            print(f"cannot read the device snapshot: {exc}", file=sys.stderr)
            print("nothing was written", file=sys.stderr)
            return 1
        print(f"warning: cannot read the device snapshot: {exc}",
              file=sys.stderr)

    plan = _plan_lines(speed, offsets, gains, sensors, previous)
    if args.dry_run:
        for line in plan:
            print(line)
        print("\ndry run: the device and files were not changed.")
        return 0

    if args.yes:
        for line in plan:
            print(line)
    elif not _confirm_apply(plan):
        return 3

    try:
        assert previous is not None
        apply_to_device(args.port, speed, offsets, gains, sensors, previous)
    except LivePushError as exc:
        print(f"live apply failed: {exc}", file=sys.stderr)
        return 1

    # Keep the host record truthful even without --apply: a later --push-only
    # must not push the values that were just replaced on the device.
    shape = {ch: (math.degrees(math.atan2(y_mm, x_mm)) % 360.0,
                  x_mm, y_mm)
             for ch, (x_mm, y_mm) in enumerate(sensors)}
    payload = json.loads(calib_path.read_text(encoding="utf-8"))
    timing = payload.get("timing")
    used = 0
    if isinstance(timing, dict):
        try:
            used = int(timing.get("used_hits", timing.get("hits", 0)) or 0)
        except (TypeError, ValueError):
            used = 0
    timing_cal = write_calib_json(
        calib_path, speed, offsets, {"count": used}, [], shape=shape,
        gain=CentreGain.from_q8(gains))
    if args.apply:
        write_header(Path(args.header), calib_path, speed, shape=shape,
                     timing_cal=timing_cal)
        print("  rebuild and reflash the firmware "
              "(optional: the device record wins at boot)")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Known-position TDOA calibration: fit speed and onset offsets"
    )
    parser.add_argument("--port", help="COM port; auto-detected when omitted")
    parser.add_argument("--hits", type=int, default=6,
                        help="strikes per point (default 6)")
    parser.add_argument("--centre-gain", action="store_true",
                        help="measure and normalise the per-channel reported "
                             "peak gain; the table is applied only at the end")
    parser.add_argument("--centre-offsets", action="store_true",
                        help="measure zero-mean centre onset offsets as the fit "
                             "seed; applied only at the end")
    parser.add_argument("--centre-hits", type=int, default=6,
                        help="strikes per centre step (default 6)")
    parser.add_argument("--timeout", type=float, default=30.0,
                        help="seconds to wait per point (default 30)")
    parser.add_argument("--calib", metavar="FILE", default=str(DEFAULT_CALIB),
                        help=f"calibration file (default {DEFAULT_CALIB})")
    parser.add_argument("--header", metavar="FILE", default=str(DEFAULT_HEADER),
                        help=f"firmware header (default {DEFAULT_HEADER})")
    parser.add_argument("--grid", metavar="FILE",
                        help="JSON list of {name,x_mm,y_mm} points")
    parser.add_argument("--sensor-points", action="store_true",
                        help="map the sensors, then fit speed and offsets on "
                             "the centre + the four points halfway from each "
                             "sensor to the centre (all off the sensor "
                             "hotspots).  No template needed: strike the "
                             "sensors clockwise for the mapping, and the fit "
                             "points are computed from their positions")
    parser.add_argument("--map-hits", type=int, default=2,
                        help="taps per sensor for the mapping step (default 2)")
    parser.add_argument("--with-detector", action="store_true",
                        help="also apply the fixed SIGMA/FLOOR/TRIG/HOLDOFF "
                             "defaults with the calibration (no recording or "
                             "fitting)")
    parser.add_argument("--assume-order", action="store_true",
                        help="--sensor-points: strike the positions in calib.json "
                             "order (the old behaviour) instead of deriving the "
                             "mapping from the loudest channel of each strike")
    parser.add_argument("--speed", type=float, default=None,
                        help="initial wave speed mm/s (default from calib or 69000)")
    parser.add_argument("--save-session", metavar="FILE",
                        help="save captured features for later refitting")
    parser.add_argument("--load-session", metavar="FILE",
                        help="refit a previously saved session")
    parser.add_argument("--no-fit", action="store_true",
                        help="capture/report only; do not fit speed/offsets")
    parser.add_argument("--halfwave", metavar="FILE",
                        help="fit the centre-channel half-wave width to radius "
                             "and write a halfwave model JSON (the v3 event "
                             "carries the width; no debug tail is required)")
    parser.add_argument("--halfwave-band", type=float, nargs=2,
                        default=(80.0, 140.0), metavar=("MIN", "MAX"),
                        help="radial band used for the half-wave fit and the "
                             "per-direction report (default 80 140)")
    parser.add_argument("--halfwave-min-tdoa", type=float, default=0.0,
                        metavar="MM",
                        help="lower bound of the trusted TDOA radius; the "
                             "half-wave is used outside it (default 0)")
    parser.add_argument("--halfwave-max-tdoa", type=float, default=100.0,
                        metavar="MM",
                        help="upper bound of the trusted TDOA radius; the "
                             "half-wave is used outside it (default 100)")
    parser.add_argument("--halfwave-source", metavar="TEXT",
                        help="provenance string stored in the halfwave JSON")
    parser.add_argument("--halfwave-header", metavar="FILE",
                        help="also generate the per-direction firmware header "
                             "from the halfwave model")
    parser.add_argument("--fit-geometry", nargs="?", const="angles",
                        choices=("angles", "free"), default=None,
                        help="also fit sensor geometry: 'angles' (common radius "
                             "+ per-sensor angle) or 'free' (x/y with a prior)")
    parser.add_argument("--exclude-clipped", action="store_true",
                        help="exclude hits with any clipped channel from fitting")
    parser.add_argument("--fit-exclude", action="append", default=[],
                        metavar="NAME",
                        help="exclude this point name from fitting (repeatable; "
                             "still evaluated as a holdout)")
    parser.add_argument("--apply", action="store_true",
                        help="write the applied values to calib.json and "
                             "hit_geom.h (only after a successful device apply, "
                             "or after an offline fit)")
    live = parser.add_mutually_exclusive_group()
    live.add_argument("--apply-live", action="store_true",
                      help="apply the fitted speed/offsets/gains/sensors to the "
                           "running device over USB CDC and verify the readback")
    live.add_argument("--no-live", action="store_true",
                      help="offline fit only: never open the serial port")
    parser.add_argument("--push-only", action="store_true",
                        help="skip capture and fit; apply the values already in "
                             "calib.json through the same snapshot/verify path")
    parser.add_argument("--push", action="store_true",
                        help="deprecated alias for --push-only")
    consent = parser.add_mutually_exclusive_group()
    consent.add_argument("--confirm", action="store_true",
                         help="print the plan and wait for an explicit apply "
                              "before writing to the device")
    consent.add_argument("--yes", action="store_true",
                         help="skip the apply prompt (implies consent)")
    parser.add_argument("--dry-run", action="store_true",
                        help="print the resolved plan/readback deltas and exit "
                             "before any device or file write")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.push:
        args.push_only = True
    if args.push_only and args.no_live:
        parser.error("--push-only/--push needs the serial port; it cannot be "
                     "combined with --no-live")
    if args.no_live and not args.load_session:
        parser.error("--no-live needs --load-session; there is no offline capture")
    if args.hits < 1:
        sys.exit("--hits must be at least 1")
    if args.sensor_points and args.fit_geometry:
        sys.exit("--fit-geometry needs spread-out strike points; it cannot be "
                 "combined with --sensor-points")
    if args.assume_order and not args.sensor_points:
        parser.error("--assume-order only applies to --sensor-points")

    low, high = args.halfwave_band
    if not (0.0 <= low < high):
        sys.exit("--halfwave-band must be MIN < MAX and non-negative")
    if args.halfwave_header and not args.halfwave:
        parser.error("--halfwave-header needs --halfwave")

    calib_path = Path(args.calib)
    if not calib_path.is_file():
        sys.exit(f"{calib_path} not found; run map_sensors.py first")

    if args.push_only:
        return _run_push_only(args, calib_path)

    points, _radius = load_calibration(calib_path)

    loaded_speed, loaded_offsets = load_timing(calib_path)
    initial_offsets = tuple(loaded_offsets[:CHANNELS])
    if len(initial_offsets) != CHANNELS:
        initial_offsets = (0.0,) * CHANNELS
    initial_speed = args.speed if args.speed is not None else loaded_speed

    print(f"sensors: {points}")
    print(f"initial speed: {initial_speed:.1f} mm/s")
    print("initial offsets (samples): "
          + ", ".join(f"{value:+.3f}" for value in initial_offsets))
    if args.sensor_points:
        if args.assume_order:
            print("sensor mapping: assumed (strike the positions in calib.json "
                  "order)")
        elif args.load_session:
            print("sensor mapping: from the loaded session's point coordinates")
        else:
            print("sensor mapping: auto (strike clockwise; the first sensor "
                  "becomes North)")

    if args.centre_hits < 1:
        sys.exit("--centre-hits must be at least 1")
    if (args.centre_gain or args.centre_offsets) and (args.load_session
                                                      or args.no_live):
        reason = "--load-session" if args.load_session else "--no-live"
        print(f"warning: --centre-gain/--centre-offsets need a live capture; "
              f"skipping the centre step(s) because {reason} was given",
              file=sys.stderr)
        args.centre_gain = False
        args.centre_offsets = False

    # Snapshot before any capture: it is the rollback source and the gain-math
    # input.  A live apply cannot proceed without it, and nothing is written.
    snapshot: TuningFrame | None = None
    wants_capture = not args.load_session
    if not args.no_live and (wants_capture or args.apply_live):
        print(f"\nreading device snapshot{'' if wants_capture else ' (rollback)'}:")
        try:
            snapshot = read_device_tuning(args.port)
        except LivePushError as exc:
            if args.apply_live:
                print(f"cannot read the required device snapshot: {exc}",
                      file=sys.stderr)
                print("nothing was captured or written", file=sys.stderr)
                return 1
            print(f"warning: continuing without a device snapshot: {exc}",
                  file=sys.stderr)

    if snapshot is not None:
        current_q8 = tuple(snapshot.gains_q8[:BUF_CH])
    else:
        current_q8 = load_gain_q8(calib_path)
        if args.centre_gain:
            print("warning: no device snapshot; using the gains already in "
                  f"{calib_path.name} for the centre-gain step", file=sys.stderr)

    # Detector thresholds first, so one run covers the whole calibration and a
    # single apply pushes everything.  These settings are not in the DT
    # readback, so they can only be verified by the SAVE acceptance below.
    detector_cmds: list[str] = []
    if args.with_detector:
        if args.no_live:
            sys.exit("--with-detector needs the live device, not --no-live")
        print("\n=== detector thresholds: fixed defaults ===")
        detector_cmds = detector_default_commands()
        for command in detector_cmds:
            print(f"  {command}")
        print("  no recording or fit; adjust by hand with the SET commands if "
              "needed", flush=True)

    centre_gain_cal: CentreGain | None = None
    centre_offsets_cal: CentreOffsets | None = None

    # A run strikes each physical point once.  The centre is the common
    # overlap -- gain, offset seeding and the timing grid all use (0, 0) --
    # so a later step reuses the earlier capture instead of asking for it
    # again.  Mapping taps are deliberately not cached: they are hotspot
    # strikes used only to identify the channels, not timing data.
    captures_by_point: dict[tuple[float, float],
                            tuple[str, list[HitFeatures]]] = {}

    def capture_at(label: str, x_mm: float, y_mm: float,
                   count: int) -> list[HitFeatures]:
        key = (round(x_mm, 3), round(y_mm, 3))
        earlier = captures_by_point.get(key)
        if earlier is not None:
            hits = earlier[1]
            if len(hits) >= count:
                print(f"  reusing the {len(hits)} hit(s) captured for "
                      f"{earlier[0]} (no strikes needed)", flush=True)
                return hits
            print(f"  {len(hits)} hit(s) were captured for {earlier[0]}; "
                  f"striking {count - len(hits)} more here", flush=True)
            hits.extend(collect_live(args.port, count - len(hits),
                                     args.timeout))
            return hits
        fresh = collect_live(args.port, count, args.timeout)
        captures_by_point[key] = (label, fresh)
        return fresh

    # Both centre steps construct their own (0, 0) point: they never depend on
    # the capture grid carrying a "centre" entry.  They are measurement-only;
    # gain sets the reported peak (detection is peak-relative and therefore
    # gain-invariant), while offsets seed the fit and are re-fitted.
    if args.centre_gain:
        print(f"\n=== centre step 1/2: gain, {args.centre_hits} hit(s) "
              f"at (0.00, 0.00) mm ===")
        gain_hits = capture_at("the centre gain step", 0.0, 0.0,
                               args.centre_hits)
        centre_gain_cal = centre_gain_from_hits(gain_hits, current_q8)
        if centre_gain_cal is None:
            print("  centre gain: no usable hit was captured; aborting before "
                  "anything is written", file=sys.stderr)
            return 1
        print_gain_table(centre_gain_cal)
        if centre_gain_cal.partial:
            print("  channels " + ", ".join(str(ch) for ch in
                                            centre_gain_cal.skipped)
                  + " kept their current gain (too few clean hits)",
                  file=sys.stderr)

    if args.centre_offsets:
        print(f"\n=== centre step 2/2: timing, {args.centre_hits} hit(s) "
              f"at (0.00, 0.00) mm ===")
        offset_hits = capture_at("the centre timing step", 0.0, 0.0,
                                 args.centre_hits)
        centre_offsets_cal = centre_offsets_from_hits(offset_hits)
        if centre_offsets_cal is None:
            print("  centre offsets: no channel crossed in any hit; keeping "
                  "the current offsets as the fit seed", file=sys.stderr)
        else:
            print_offset_table(centre_offsets_cal)
            if centre_offsets_cal.missing:
                print("  channels " + ", ".join(
                          str(ch) for ch in centre_offsets_cal.missing)
                      + " never crossed; their offset stays 0.0 and the fit "
                        "will estimate it from the grid points",
                      file=sys.stderr)
            centre_capture = PointCapture("centre", 0.0, 0.0, offset_hits)
            print_timing("centre (previous offsets)",
                         timing_metrics([centre_capture], points,
                                        initial_speed, initial_offsets))
            initial_offsets = tuple(centre_offsets_cal.offsets[:CHANNELS])
            print_timing("centre (measured seed)  ",
                         timing_metrics([centre_capture], points,
                                        initial_speed, initial_offsets))

    # A mapped --sensor-points run derives `shape` from the strike order; it is
    # then used for the fit and for --apply/--apply-live.  A --fit-geometry run
    # also sets it later (the combination with --sensor-points is rejected).
    shape: dict[int, tuple[float, float, float]] | None = None
    mapping_mode = (bool(args.sensor_points) and not args.assume_order
                    and not args.load_session)

    if args.load_session:
        captures = load_session(Path(args.load_session))
        print(f"loaded {len(captures)} point(s) from {args.load_session}")
        if args.sensor_points and not args.assume_order:
            # Prefer the mapping the session stored; fall back to the one
            # implied by its four point positions (old sessions), then to
            # calib.json's order.
            loaded_shape = load_session_map(Path(args.load_session))
            if loaded_shape is None:
                loaded_shape = shape_from_captures(captures)
            if loaded_shape is not None:
                shape = loaded_shape
                points = [shape[ch][1:] for ch in range(CHANNELS)]
    else:
        if mapping_mode:
            print("\n=== sensor mapping ===")
            print("Strike each sensor DIRECTLY, in CLOCKWISE order, one sensor "
                  "per step.  The first sensor you strike becomes North "
                  "(0, +R).  The hotspot makes each sensor's own channel the "
                  "loudest, so the mapping is unambiguous.  These taps are "
                  "only used to identify the sensors.")
            map_captures: list[PointCapture] = []
            for step in range(1, CHANNELS + 1):
                suffix = (" (clockwise, becomes North)" if step == 1
                          else " (clockwise)")
                print(f"\n=== map {step}/{CHANNELS}{suffix}, "
                      f"{args.map_hits} tap(s) ===")
                hits = collect_live(args.port, args.map_hits, args.timeout)
                if not hits:
                    print(f"  no hits captured for sensor {step}",
                          file=sys.stderr)
                    return 1
                # No pre-assigned position: the loudest channel decides it.
                map_captures.append(
                    PointCapture(f"map {step}", 0.0, 0.0, hits)
                )

            rows = strike_loudness(map_captures)
            channels = [row.channel for row in rows]
            duplicates = sorted({ch for ch in channels
                                 if channels.count(ch) > 1})
            if len(rows) < CHANNELS or duplicates:
                if duplicates:
                    ch = duplicates[0]
                    print(f"  duplicate loudest channel: ch{ch} was loudest "
                          f"in more than one step; record that sensor with "
                          f"host\\fit_detector.py --record and inspect it, "
                          f"then re-run", file=sys.stderr)
                else:
                    print(f"  only {len(rows)} usable strike step(s); need "
                          f"{CHANNELS}", file=sys.stderr)
                return 1

            strike_radius = _radius if _radius > 0.0 else RADIUS_MM
            derived = mapping_from_strikes(map_captures, strike_radius)
            if derived is None:
                print("  could not derive a distinct channel mapping from "
                      "the loudest channels; record each sensor with "
                      "host\\fit_detector.py --record to see which channel "
                      "responds", file=sys.stderr)
                return 1
            shape = derived
            # The fit geometry is channel ordered, not strike ordered.
            points = [shape[ch][1:] for ch in range(CHANNELS)]
            print_mapping_table(rows, shape)
            for row in rows:
                if row.margin < MIN_STRIKE_MARGIN:
                    print(f"  warning: step {row.step}: ch{row.channel} is "
                          f"only {row.margin:.2f}x its runner-up median peak; "
                          f"record that sensor with host\\fit_detector.py to "
                          f"check its noise floor", file=sys.stderr)

            # Timing fit off the hotspots: centre + midpoints between sensors.
            grid = inner_grid(rows, shape)
            print("\n=== timing fit ===")
            print("These points are all away from the sensor hotspots: "
                  "strike them normally, not on a sensor.")
            captures = []
            for index, (name, x_mm, y_mm) in enumerate(grid, 1):
                print(f"\n=== point {index}/{len(grid)}: {name} "
                      f"({x_mm:+.2f}, {y_mm:+.2f}) mm ===")
                hits = capture_at(f"point {index} ({name})", x_mm, y_mm,
                                  args.hits)
                if not hits:
                    print(f"  no hits captured at {name}", file=sys.stderr)
                    return 1
                captures.append(PointCapture(name, x_mm, y_mm, hits))
        else:
            if args.sensor_points:
                # --assume-order: strike the four sensors in calib.json order.
                names = sensor_names(calib_path, len(points))
                grid = tuple(sorted(
                    ((names[ch], points[ch][0], points[ch][1])
                     for ch in range(len(points))),
                    key=lambda entry: _compass_rank(entry[0]),
                ))
            else:
                grid = load_grid(Path(args.grid) if args.grid else None)
            print(f"\n{len(grid)} point(s), {args.hits} hit(s) each")
            captures = []
            for index, (name, x_mm, y_mm) in enumerate(grid, 1):
                print(f"\n=== point {index}/{len(grid)}: {name} "
                      f"({x_mm:+.2f}, {y_mm:+.2f}) mm ===")
                hits = capture_at(f"point {index} ({name})", x_mm, y_mm,
                                  args.hits)
                if not hits:
                    print(f"  no hits captured at {name}", file=sys.stderr)
                    return 1
                captures.append(PointCapture(name, x_mm, y_mm, hits))

        if args.save_session:
            save_session(Path(args.save_session), captures, shape)

    print_capture_diagnostics(captures, "captured")

    if len(captures) < 3:
        sys.exit("need at least 3 calibration points")

    if args.sensor_points:
        before = timing_metrics(captures, points, initial_speed, initial_offsets)
    else:
        before = evaluate(captures, points, initial_speed, initial_offsets)
    print()
    if args.sensor_points:
        print_timing("before", before)
    else:
        print_metrics("before", before)
        print_per_point(before)

    if args.no_fit:
        if args.apply:
            sys.exit("--apply cannot be combined with --no-fit")
        if args.fit_geometry:
            sys.exit("--fit-geometry cannot be combined with --no-fit")
        # Without a fit an explicit live apply still means "push calib.json".
        if args.apply_live:
            return _run_push_only(args, calib_path)
        if args.halfwave:
            return write_halfwave(args, captures)
        return 0

    exclude_names = frozenset(args.fit_exclude)
    fit_captures = [capture for capture in captures
                    if capture.name not in exclude_names]
    if args.exclude_clipped:
        filtered = []
        for capture in fit_captures:
            hits = [hit for hit in capture.hits if not any(hit.clipped)]
            if hits:
                filtered.append(PointCapture(capture.name, capture.x_mm,
                                             capture.y_mm, hits))
        fit_captures = filtered
    if not fit_captures:
        sys.exit("no hits left for fitting after --fit-exclude/--exclude-clipped")
    if exclude_names or args.exclude_clipped:
        print(f"  fitting on {sum(len(c.hits) for c in fit_captures)} hit(s) "
              f"from {len(fit_captures)} point(s)")

    # `shape` is already set by a mapped --sensor-points run or a loaded
    # session; --fit-geometry below overwrites it for the spread-out grid path.
    if args.sensor_points:
        print("\nfitting speed + offsets on the sensor positions (timing only)...")
        fitted = fit_linear(fit_captures, points,
                            initial_offsets if centre_offsets_cal else None)
        if fitted is None:
            print_capture_diagnostics(fit_captures, "fit set")
            sys.exit("--sensor-points: no hit carried an onset on every "
                     "channel; the coverage/loudest-channel lines above say "
                     "which channels failed")
        speed, offsets, after = fitted
        print(f"  speed  {speed:.1f} mm/s")
        print_timing("after ", after)
        if not MIN_SPEED <= speed <= MAX_SPEED:
            print(f"  WARNING: fitted speed is outside "
                  f"{MIN_SPEED:.0f}..{MAX_SPEED:.0f} mm/s", file=sys.stderr)
    else:
        print("\nfitting speed + offsets...")
        speed, offsets = fit(fit_captures, points, initial_speed, initial_offsets)
        after = evaluate(captures, points, speed, offsets)

        if args.fit_geometry:
            print(f"\nfitting geometry ({args.fit_geometry})...")
            sensors, geom_speed, geom_offsets, used, skipped = fit_geometry(
                captures, points, speed, offsets, model=args.fit_geometry,
                exclude_clipped=args.exclude_clipped,
                exclude_names=exclude_names,
            )
            shape = sensor_shape(sensors)
            geom_points = [tuple(sensor) for sensor in sensors]
            after = evaluate(captures, geom_points, geom_speed, geom_offsets)
            speed, offsets = geom_speed, geom_offsets
            print_geometry(sensors, speed, offsets)
            print(f"  geometry fit used {used} hit(s), skipped {skipped}")

        print()
        print_metrics("after ", after)
        print_per_point(after)
    radius = _radius
    if shape is not None:
        radius = statistics.fmean(
            math.hypot(x_mm, y_mm) for _angle, x_mm, y_mm in shape.values()
        )
    print_firmware(speed, offsets, shape, radius)

    # The absolute values that would be (or were) applied.  Sensors come from
    # the geometry fit when there was one; gains are the measured table, else
    # the snapshot's table, else whatever calib.json holds.
    live_offsets = (tuple(offsets[:CHANNELS])
                    + (0.0,) * (BUF_CH - CHANNELS))
    if centre_gain_cal is not None:
        live_gains = tuple(centre_gain_cal.q8)
    elif snapshot is not None:
        live_gains = tuple(snapshot.gains_q8[:BUF_CH])
    else:
        live_gains = load_gain_q8(calib_path)
    live_sensors = (
        tuple((shape[ch][1], shape[ch][2]) for ch in range(CHANNELS))
        if shape is not None else tuple(points)
    )

    if snapshot is not None:
        for line in _plan_lines(speed, live_offsets, live_gains, live_sensors,
                                snapshot, title="Changes vs device snapshot:",
                                extra=detector_cmds):
            print(line)

    plan = _plan_lines(speed, live_offsets, live_gains, live_sensors, snapshot,
                       extra=detector_cmds)

    if args.dry_run:
        for line in plan:
            print(line)
        print("\ndry run: the device and files were not changed.")
        return 0

    # Live apply is the *only* device write and happens before any file write.
    if args.apply_live:
        if snapshot is None:
            print("cannot apply live: no device snapshot was read; nothing "
                  "was written", file=sys.stderr)
            return 1
        if args.yes:
            for line in plan:
                print(line)
        elif not _confirm_apply(plan):
            return 3
        try:
            apply_to_device(args.port, speed, live_offsets, live_gains,
                            live_sensors, snapshot,
                            extra_commands=detector_cmds)
        except LivePushError as exc:
            print(f"live apply failed: {exc}", file=sys.stderr)
            return 1

        # The device apply succeeded.  Always refresh the host's own record
        # with the values that were actually applied, even without --apply, so
        # a later --push-only cannot push stale data.
        gain_for_files = centre_gain_cal
        if gain_for_files is None:
            gain_for_files = CentreGain.from_q8(live_gains)
        timing_cal = write_calib_json(
            calib_path, speed, live_offsets, after, captures, shape=shape,
            gain=gain_for_files)
        if args.apply:
            write_header(Path(args.header), calib_path, speed, shape=shape,
                         timing_cal=timing_cal)
            print("  rebuild and reflash the firmware "
                  "(optional: the device record wins at boot)")
    elif args.apply:
        gain_for_files = centre_gain_cal
        if gain_for_files is None and snapshot is not None:
            gain_for_files = CentreGain.from_q8(live_gains)
        timing_cal = write_calib_json(
            calib_path, speed, offsets, after, captures, shape=shape,
            gain=gain_for_files)
        write_header(Path(args.header), calib_path, speed, shape=shape,
                     timing_cal=timing_cal)
        print("  rebuild and reflash the firmware "
              "(optional: the device record wins at boot)")

    if args.halfwave:
        return write_halfwave(args, captures)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
