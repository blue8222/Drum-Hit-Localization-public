"""Map ADC channels to sensor angles by striking each direction in turn.

The sensors sit at a known radius and known angles, but the wiring order
(channel 0..3 -> ADC1..ADC4) is not known.  Strike the head next to each
sensor; the channel that sees that strike first - and loudest - is the sensor
you just hit.  With four directions the whole assignment is solved exactly.

Collect in one interactive run:

    py host\\map_sensors.py --port COM5

or one direction at a time (useful with a replay of a `--record` session):

    py host\\map_sensors.py --dir 0 --save d0.json
    py host\\map_sensors.py --replay session.bin --dir 90 --save d90.json
    py host\\map_sensors.py --solve d0.json d90.json d180.json d270.json

`--solve` prints the mapping, writes calib.json, and prints the sensor table
to paste into Core/Inc/hit_geom.h.

Onset is the first sample above a noise-floor threshold in the pre-roll; the
window carries 5.12 ms of pre-roll, so the strike itself lands near the middle
of the frame.  Amplitude is only a tie breaker, because a hard strike clips.
"""

from __future__ import annotations

import argparse
import json
import re
import statistics
import sys
import time
from dataclasses import dataclass
from itertools import permutations
from pathlib import Path

from protocol import CHANNELS as BUF_CH
from protocol import TDOA_CHANNELS as CHANNELS
from protocol import FS_HZ, MID, PID, VID, FrameParser, HitFrame, encode_command

from halfwave import CENTRE_CHANNEL, HALF_WAVE_SCALE, half_wave_width

DEFAULT_ANGLES = (0.0, 90.0, 180.0, 270.0)
DEFAULT_RADIUS_MM = 125.72   # 4.9497 in: sensor distance from the centre
SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_CALIB = SCRIPT_DIR / "calib.json"
DEFAULT_HEADER = SCRIPT_DIR.parent / "Core" / "Inc" / "hit_geom.h"

NOISE_SIGMA = 6.0        # threshold = NOISE_SIGMA * pre-roll noise floor ...
NOISE_FLOOR_MIN = 12.0   # ... but never below this many counts (~10 mV)

# A strike can ring or bounce for well over 100 ms.  The calibration wants
# distinct independent strikes, so a window closer than this to the previous
# one is merged into that strike.  The gate is shared across capture steps, so
# a queued window from the previous step can never seed the next one.
CAPTURE_HOLDOFF_S = 0.15
# When a capture step opens the port, discard whatever the device/host queued
# while the operator moved the stick.
SETTLE_S = 0.25


class WindowGate:
    """One strike per holdoff, and no window older than the last step's.

    ``accept`` returns ``"new"``, ``"burst"`` (inside the holdoff, so the same
    strike) or ``"stale"`` (at or before the last window -- a queued copy from
    a previous capture step).  Bursts advance the clock too, so a ring-down
    that retriggers every 20 ms stays one strike until the head has been quiet
    for the whole holdoff.
    """

    def __init__(self, holdoff_s: float = CAPTURE_HOLDOFF_S):
        self._min_gap = int(holdoff_s * FS_HZ)
        self._last: int | None = None

    @property
    def last(self) -> int | None:
        return self._last

    def accept(self, start: int) -> str:
        if self._last is None:
            self._last = start
            return "new"
        gap = start - self._last
        if gap < -10 * FS_HZ:
            # The device restarted its sample counter.
            self._last = start
            return "new"
        if gap <= 0:
            return "stale"
        self._last = start
        return "new" if gap >= self._min_gap else "burst"


_SESSION_GATE = WindowGate()

HIT_SCHEMA = 1


# --------------------------------------------------------------- features ---


@dataclass(frozen=True)
class HitFeatures:
    """What one hit frame says about each channel."""

    onsets_s: tuple[float | None, ...]   # None: channel never crossed
    peaks: tuple[int, ...]
    energies: tuple[float, ...]
    clipped: tuple[bool, ...]
    # First half-wave of the centre channel in full-rate samples, when the frame
    # carried a waveform tail.  None otherwise.  Shortens as the strike moves
    # away from the centre sensor, so it is a velocity-independent radial
    # observable (see halfwave.py).
    half_wave_samples: float | None = None


@dataclass
class DirectionStats:
    """Median/mean behaviour of one direction over repeated strikes."""

    angle: float
    hits: int
    onset_s: list[float | None]
    peak: list[float]
    energy: list[float]
    clipped_frac: list[float]


@dataclass(frozen=True)
class TimingCal:
    """Per-channel onset offsets (full-rate samples) from a grid calibration.

    The firmware subtracts these from the onset before building TDOA.  The
    dataclass holds one entry per TDOA channel; :meth:`payload` appends the
    auxiliary channel's 0.0 so calib.json matches the firmware's BUF_CH layout.
    """

    onset_offset_samples: tuple[float, ...]
    hits: int
    used_hits: int
    speed_mm_s: float = 69000.0
    spread_before: float = 0.0
    spread_after: float = 0.0
    method: str = "grid"

    @property
    def onset_offset_ms(self) -> tuple[float, ...]:
        return tuple(value * 1000.0 / FS_HZ for value in self.onset_offset_samples)

    def calib_offsets(self) -> list[float]:
        """BUF_CH entries: the TDOA offsets then the auxiliary channel's zero."""
        values = list(self.onset_offset_samples[:CHANNELS])
        values.extend([0.0] * (BUF_CH - len(values)))
        return values[:BUF_CH]

    def payload(self) -> dict:
        return {
            "method": self.method,
            "hits": self.hits,
            "used_hits": self.used_hits,
            "speed_mm_s": self.speed_mm_s,
            "onset_offset_samples": self.calib_offsets(),
            "onset_offset_ms": [round(value * 1000.0 / FS_HZ, 6)
                                for value in self.calib_offsets()],
            "spread_before": self.spread_before,
            "spread_after": self.spread_after,
        }


def centre_half_wave(frame: HitFrame) -> float | None:
    """First half-wave of the centre channel, in full-rate samples, or None.

    The v3 event carries the firmware measurement at offset 22 (1/8-sample
    units), so a compact event without the debug tail is enough.  A zero means
    the firmware did not measure it: no centre onset, or the onset/half-wave
    touched an ADC rail.  Older recordings predate the field, so the decimated
    tail is used as a fallback and its width is scaled back to full-rate
    samples; `HalfWaveModel` is fitted in full-rate units.
    """
    q8 = frame.half_wave_q8
    if q8:
        return q8 / HALF_WAVE_SCALE

    if frame.samples is None or len(frame.samples) <= CENTRE_CHANNEL:
        return None
    if len(frame.onset) <= CENTRE_CHANNEL:
        return None

    onset = frame.onset[CENTRE_CHANNEL]
    if onset is None or onset == 0xFFFF:
        return None

    decim = frame.decim if frame.decim > 0 else 1
    width = half_wave_width(frame.samples[CENTRE_CHANNEL], onset / decim)
    return None if width is None else width * decim


def analyse(frame: HitFrame) -> HitFeatures:
    """Reduce one hit frame to per-channel onset, peak, energy and clip state.

    Solver events (v2/v3) carry the per-channel onset/peak themselves, so those
    device fields are preferred even when an optional debug waveform tail is
    attached.  Only legacy v1 frames, which carry no solver fields, have their
    onsets derived from the decimated waveform.
    """
    if frame.version >= 2 and frame.onset:
        onsets: list[float | None] = []
        peaks: list[int] = []
        for ch in range(CHANNELS):
            raw = frame.onset[ch] if ch < len(frame.onset) else None
            if raw is None or raw == 0xFFFF:
                onsets.append(None)
            else:
                onsets.append(raw / FS_HZ)
            peaks.append(int(frame.peak[ch]) if ch < len(frame.peak) else 0)

        # No energy in v2; peak only breaks ties in the solver.
        energies = [float(peak) for peak in peaks]
        clipped = [bool(frame.flags & (1 << ch)) for ch in range(CHANNELS)]
        return HitFeatures(
            onsets_s=tuple(onsets),
            peaks=tuple(peaks),
            energies=tuple(energies),
            clipped=tuple(clipped),
            half_wave_samples=centre_half_wave(frame),
        )

    step = frame.decim / FS_HZ
    onsets = []
    peaks = []
    energies = []
    clipped = []

    assert frame.samples is not None, "legacy hit frame carries no waveform"
    for ch in range(CHANNELS):
        dev = [abs(v - MID) for v in frame.samples[ch]]

        # The first fifth of the window is pre-roll: pure baseline plus noise.
        pre = max(8, len(dev) // 5)
        head = sorted(dev[:pre])
        floor = head[len(head) // 2]
        threshold = max(NOISE_FLOOR_MIN, NOISE_SIGMA * floor)

        onset = next((i for i, d in enumerate(dev) if d > threshold), None)
        onsets.append(None if onset is None else onset * step)

        # Energy after the onset separates "loud" from "early"; a channel that
        # never crossed contributes its noise only.
        start = onset if onset is not None else len(dev)
        energies.append(float(sum(dev[start:])))
        peaks.append(int(frame.peak[ch]))
        clipped.append(bool(frame.flags & (1 << ch)) or frame.clip_n[ch] > 0)

    return HitFeatures(
        onsets_s=tuple(onsets),
        peaks=tuple(peaks),
        energies=tuple(energies),
        clipped=tuple(clipped),
    )


def aggregate(angle: float, hits: list[HitFeatures]) -> DirectionStats:
    """Collapse repeated strikes at one angle into per-channel statistics."""
    if not hits:
        raise ValueError(f"no hits recorded at {angle:g} deg")

    onsets: list[float | None] = []
    peaks: list[float] = []
    energies: list[float] = []
    clipped: list[float] = []

    for ch in range(CHANNELS):
        seen: list[float] = []
        for hit in hits:
            onset = hit.onsets_s[ch]
            if onset is not None:
                seen.append(onset)
        onsets.append(statistics.median(seen) if seen else None)
        peaks.append(statistics.median([h.peaks[ch] for h in hits]))
        energies.append(sum(h.energies[ch] for h in hits) / len(hits))
        clipped.append(sum(1 for h in hits if h.clipped[ch]) / len(hits))

    return DirectionStats(
        angle=angle,
        hits=len(hits),
        onset_s=onsets,
        peak=peaks,
        energy=energies,
        clipped_frac=clipped,
    )


# ----------------------------------------------------------------- solver ---


def arrival_order(stats: DirectionStats) -> list[int]:
    """Channels that crossed, earliest first (channels with no onset dropped)."""
    times: dict[int, float] = {}
    for ch in range(CHANNELS):
        onset = stats.onset_s[ch]
        if onset is not None:
            times[ch] = onset
    return sorted(times, key=lambda c: times[c])


def cell_score(stats: DirectionStats, ch: int) -> float:
    """How well channel `ch` explains a strike at `stats.angle` (higher is better).

    Arrival order dominates - it is a propagation measurement, not a gain
    measurement, so clipping cannot fake it.  Energy only breaks near ties.
    """
    order = arrival_order(stats)
    loud = sorted(range(CHANNELS), key=lambda c: -stats.energy[c])

    score = 0.0
    if order and order[0] == ch:
        score += 3.0
    elif len(order) > 1 and order[1] == ch:
        score += 1.0
    if loud and loud[0] == ch:
        score += 1.0
    elif len(loud) > 1 and loud[1] == ch:
        score += 0.5
    return score


def solve(stats: list[DirectionStats]) -> tuple[dict[float, int], float, float]:
    """Find the channel -> angle assignment that best explains every direction.

    Returns (mapping, quality, margin) where quality is the fraction of the
    available score and margin is the lead over the runner-up assignment.
    """
    angles = [s.angle for s in stats]
    if len(angles) != CHANNELS:
        raise ValueError(f"need {CHANNELS} directions, got {len(angles)}")

    per_angle = {s.angle: s for s in stats}
    best_score = -1.0
    second_score = -1.0
    best_map: dict[float, int] = {}

    for perm in permutations(range(CHANNELS), len(angles)):
        total = sum(cell_score(per_angle[a], c) for a, c in zip(angles, perm))
        if total > best_score:
            second_score = best_score
            best_score = total
            best_map = dict(zip(angles, perm))
        elif total > second_score:
            second_score = total

    ceiling = 4.0 * len(angles)
    margin = best_score - max(second_score, 0.0)
    return best_map, best_score / ceiling, margin


def agreement(stats: list[DirectionStats], mapping: dict[float, int]) -> list[tuple[float, bool, bool]]:
    """Per direction: (angle, onset agrees, energy agrees)."""
    rows = []
    for s in stats:
        order = arrival_order(s)
        assigned = mapping[s.angle]
        rows.append((s.angle, bool(order) and order[0] == assigned,
                     max(range(CHANNELS), key=lambda c: s.energy[c]) == assigned))
    return rows


# ------------------------------------------------------------------ output --


def positions(mapping: dict[float, int], radius_mm: float) -> dict[int, tuple[float, float, float]]:
    """channel -> (angle_deg, x_mm, y_mm)."""
    from math import cos, radians, sin

    return {
        ch: (angle,
             round(radius_mm * cos(radians(angle)), 3) + 0.0,
             round(radius_mm * sin(radians(angle)), 3) + 0.0)
        for angle, ch in mapping.items()
    }


def render_sensor_block(shape: dict[int, tuple[float, float, float]],
                        radius_mm: float) -> str:
    """s_sensor[] block for Core/Inc/hit_geom.h."""
    lines = [
        f"/* r = {radius_mm:g} mm, angles measured CCW from +x.  Generated by",
        "   host/map_sensors.py --solve ... */",
        "static const hit_sensor_t s_sensor[HIT_CH] =",
        "{",
    ]
    for ch in sorted(shape):
        angle, x, y = shape[ch]
        lines.append(
            f"  {{ .ch = {ch}U, .angle_deg = {angle:.2f}f, "
            f".x_mm = {x:.2f}f, .y_mm = {y:.2f}f }},"
        )
    lines.append("};")
    return "\n".join(lines)


def render_timing_block(timing: TimingCal | None = None) -> str:
    """s_onset_offset_samples[] block for Core/Inc/hit_geom.h.

    The firmware table is HIT_CH entries (TDOA only); the auxiliary channel is
    not part of the TDOA solve and is omitted here.
    """
    values = (timing.onset_offset_samples if timing is not None
              else (0.0,) * CHANNELS)
    values = tuple(values[:CHANNELS])
    body = ", ".join(f"{value:+.6f}f" for value in values) + ","
    return (
        "/* Per-channel onset offsets in full-rate samples, subtracted before\n"
        "   TDOA.  Generated by host/calibrate_grid.py. */\n"
        f"static const float s_onset_offset_samples[HIT_CH] = {{ {body} }};"
    )


def render_gain_block(q8: tuple[int, ...] | list[int] | None = None, *,
                      include_define: bool = True) -> str:
    """s_peak_gain_q8[] block for Core/Inc/hit_geom.h.

    One Q8 gain per TDOA channel, normalised from a centre strike.  It scales
    only the reported peak (telemetry and MIDI velocity); detection thresholds
    are a fraction of each channel's own raw peak, so they are gain-invariant.
    The auxiliary channel is not part of the TDOA path and is dropped here.
    `HIT_GAIN_DEFAULT_Q8` is the compile-time default the firmware falls back
    to before calibration.

    `include_define=False` emits only the comment and array, for a header that
    already carries the default define (and its min/max range) elsewhere.
    """
    values = tuple(q8[:CHANNELS]) if q8 is not None else (256,) * CHANNELS
    values = values + (256,) * (CHANNELS - len(values))
    body = ", ".join(f"{int(value)}U" for value in values)
    lines = [
        "/* Per-channel peak gain (Q8) from a centre strike.  It normalises the",
        "   reported peak used for telemetry and MIDI velocity only; detection",
        "   thresholds are a fraction of each channel's own raw peak, so they",
        "   are gain-invariant.  Generated by host/calibrate_grid.py. */",
    ]
    if include_define:
        lines.append("#define HIT_GAIN_DEFAULT_Q8  256U")
    lines.append(
        f"static const uint16_t s_peak_gain_q8[HIT_CH] = {{ {body} }};"
        "  /* ch0..ch3 */"
    )
    return "\n".join(lines)


def render_header(shape: dict[int, tuple[float, float, float]],
                  radius_mm: float, timing: TimingCal | None = None,
                  gain_q8: tuple[int, ...] | list[int] | None = None) -> str:
    """Full geometry + timing + gain block to paste into Core/Inc/hit_geom.h."""
    return (render_sensor_block(shape, radius_mm) + "\n\n"
            + render_timing_block(timing) + "\n\n"
            + render_gain_block(gain_q8))


def _generated_span(text: str, marker: str,
                    comment_prefix: str) -> tuple[int, int] | None:
    """Span of a generated C array, including its comment block."""
    marker_at = text.find(marker)
    if marker_at < 0:
        return None
    start = marker_at
    comment = text.rfind(comment_prefix, 0, marker_at)
    if comment >= 0:
        comment_end = text.find("*/", comment, marker_at)
        if comment_end >= 0 and text[comment_end + 2:marker_at].strip() == "":
            start = comment
    end = text.find("};", marker_at)
    if end < 0:
        return None
    return start, end + 2


GAIN_ARRAY_MARKER = "static const uint16_t s_peak_gain_q8[HIT_CH] ="
GAIN_COMMENT = "/* Per-channel peak gain"
GAIN_DEFINE_MARKER = "#define HIT_GAIN_DEFAULT_Q8"


def _gain_span(text: str) -> tuple[int, int] | None:
    """Span of the generated gain block: comment, optional define, array.

    The firmware keeps `HIT_GAIN_DEFAULT_Q8` and its min/max range in a block
    above the array.  In that layout only the comment and array are generated
    here, so the defines are left alone; our own layout puts the define inside
    the block and is replaced whole, which keeps the rerun idempotent.
    """
    array_at = text.find(GAIN_ARRAY_MARKER)
    if array_at < 0:
        return None

    start = array_at
    comment = text.rfind(GAIN_COMMENT, 0, array_at)
    if comment >= 0:
        comment_end = text.find("*/", comment, array_at)
        if comment_end >= 0 and text[comment_end + 2:array_at].strip() == "":
            start = comment

    define = text.rfind(GAIN_DEFINE_MARKER, 0, start)
    if define >= 0:
        line_end = text.find("\n", define)
        if line_end >= 0 and text[line_end + 1:start].strip() == "":
            define_start = define
            comment = text.rfind(GAIN_COMMENT, 0, define)
            if comment >= 0:
                comment_end = text.find("*/", comment, define)
                if comment_end >= 0 and text[comment_end + 2:define].strip() == "":
                    define_start = comment
            start = define_start

    end = text.find("};", array_at)
    if end < 0:
        return None
    end += 2

    # Consume the "/* ch0..ch3 */" tail on the same line, or every rerun would
    # leave the previous one behind and the comment would pile up.
    line_end = text.find("\n", end)
    tail = text[end:line_end if line_end >= 0 else len(text)]
    comment_at = tail.find("/*")
    if comment_at >= 0 and tail[:comment_at].strip() == "":
        close = tail.find("*/", comment_at)
        if close >= 0:
            end += close + 2
    return start, end


def sync_header(path: Path, shape: dict[int, tuple[float, float, float]],
                radius_mm: float, timing: TimingCal | None = None,
                speed_mm_s: float | None = None,
                gain_q8: tuple[int, ...] | list[int] | None = None) -> None:
    """Rewrite the calibration blocks in Core/Inc/hit_geom.h.

    Replaces s_sensor[], s_onset_offset_samples[] and s_peak_gain_q8[] (or
    inserts the timing/gain tables if the file predates them), so host
    calib.json and the on-chip geometry/timing/gain cannot diverge.
    """
    if not path.exists():
        sys.exit(f"{path} not found")

    text = path.read_text(encoding="utf-8")
    sensor = _generated_span(
        text, "static const hit_sensor_t s_sensor[HIT_CH] =", "/* r ="
    )
    if sensor is None:
        sys.exit(f"{path}: s_sensor block not found")
    start, end = sensor
    text = text[:start] + render_sensor_block(shape, radius_mm) + text[end:]

    timing_block = render_timing_block(timing)
    timing_span = _generated_span(
        text, "static const float s_onset_offset_samples[HIT_CH] =",
        "/* Per-channel onset offsets",
    )
    if timing_span is not None:
        start, end = timing_span
        text = text[:start] + timing_block + text[end:]
    else:
        anchor = text.find("static const hit_sensor_t s_sensor[HIT_CH] =")
        anchor_end = text.find("};", anchor) + 2
        text = text[:anchor_end] + "\n\n" + timing_block + text[anchor_end:]

    gain_span = _gain_span(text)
    if gain_span is not None:
        start, end = gain_span
        has_define = text.find(GAIN_DEFINE_MARKER, 0, start) >= 0
    else:
        start = end = 0
        has_define = text.find(GAIN_DEFINE_MARKER) >= 0

    gain_block = render_gain_block(gain_q8, include_define=not has_define)
    if gain_span is not None:
        text = text[:start] + gain_block + text[end:]
    else:
        anchor = text.find("static const float s_onset_offset_samples[HIT_CH] =")
        if anchor < 0:
            anchor = text.find("static const hit_sensor_t s_sensor[HIT_CH] =")
        anchor_end = text.find("};", anchor) + 2
        text = text[:anchor_end] + "\n\n" + gain_block + text[anchor_end:]

    if speed_mm_s is not None:
        pattern = r"(#define\s+HIT_SPEED_MM_PER_S\s+)[0-9.]+f"
        text, count = re.subn(
            pattern, lambda match: f"{match.group(1)}{speed_mm_s:.1f}f",
            text, count=1,
        )
        if count == 0:
            print(f"  WARNING: HIT_SPEED_MM_PER_S not found in {path}")

    backup = path.with_name(path.name + ".bak")
    backup.write_text(path.read_text(encoding="utf-8"), encoding="utf-8")
    path.write_text(text, encoding="utf-8")
    print(f"  updated {path} (backup {path.name}.bak)")
    print("  rebuild and reflash the firmware to use this mapping/timing")


def print_direction(stats: DirectionStats) -> None:
    print(f"  {stats.angle:5.0f} deg  ({stats.hits} hit(s))")
    print("    ch   onset(ms)   peak   energy   clipped")
    for ch in range(CHANNELS):
        value = stats.onset_s[ch]
        onset = "     --  " if value is None else f"{value * 1e3:8.3f}"
        print(
            f"    {ch}   {onset}   {stats.peak[ch]:5.0f}  "
            f"{stats.energy[ch]:8.0f}   {stats.clipped_frac[ch] * 100:5.0f}%"
        )


def print_result(stats: list[DirectionStats], mapping: dict[float, int],
                 quality: float, margin: float, radius_mm: float) -> None:
    shape = positions(mapping, radius_mm)
    print("\nSENSOR MAP")
    print("  angle    channel   x(mm)     y(mm)")
    for angle in sorted(mapping):
        ch = mapping[angle]
        _, x, y = shape[ch]
        print(f"  {angle:5.0f}    ch{ch}    {x:8.2f}  {y:8.2f}")

    print(f"\n  quality {quality:.2f} of 1.00, margin {margin:+.1f} over runner-up")
    for angle, onset_ok, energy_ok in agreement(stats, mapping):
        note = "ok" if onset_ok and energy_ok else (
            "onset ok, energy disagrees (clipping?)" if onset_ok
            else "ENERGY ONLY - arrived last, check this one")
        print(f"  {angle:5.0f} deg: {note}")

    if quality < 0.75 or margin < 1.0:
        print("\n  WARNING: assignment is ambiguous.  Re-strike with fewer")
        print("  mis-hits, or check that the sensors really are 90 deg apart.")

    print("\n--- Core/Inc/hit_geom.h ---")
    print(render_header(shape, radius_mm))


def save_calibration(path: Path, stats: list[DirectionStats], mapping: dict[float, int],
                     quality: float, margin: float, radius_mm: float) -> None:
    payload = {
        "schema": HIT_SCHEMA,
        "fs_hz": FS_HZ,
        "radius_mm": radius_mm,
        "quality": quality,
        "margin": margin,
        "sensors": [
            {"channel": ch, "angle_deg": angle,
             "x_mm": round(positions(mapping, radius_mm)[ch][1], 3),
             "y_mm": round(positions(mapping, radius_mm)[ch][2], 3)}
            for angle, ch in sorted(mapping.items())
        ],
        "captured": [
            {
                "angle_deg": s.angle,
                "hits": s.hits,
                "onset_s": s.onset_s,
                "peak": s.peak,
                "energy": s.energy,
                "clipped_frac": s.clipped_frac,
            }
            for s in stats
        ],
    }
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"\nwrote {path}")


# ---------------------------------------------------------------- capture ----


def _resolve_port(port: str | None) -> str:
    """`port` if given, else the first STM32 CDC device, else exit."""
    try:
        from serial.tools import list_ports
    except ImportError:
        sys.exit("pyserial is required: py -m pip install -r host/requirements.txt")

    if port is not None:
        return port
    found = [p for p in list_ports.comports() if (p.vid, p.pid) == (VID, PID)]
    if not found:
        found = [p for p in list_ports.comports()
                 if p.description and "STM32" in p.description]
    if not found:
        sys.exit("No STM32 CDC device found; pass --port COMx")
    return found[0].device


def send_device_commands(port: str | None, commands, *, quiet_s: float = 0.25,
                         timeout_s: float = 2.0, baud: int = 115200) -> list[str]:
    """Write newline-terminated ASCII commands and wait for the device to quiet.

    The firmware does not acknowledge every command individually, so completion
    is "no bytes for `quiet_s` after the last command" (or `timeout_s`).  Any
    lines the device prints are returned so the caller can surface them.
    """
    try:
        import serial
    except ImportError:
        sys.exit("pyserial is required: py -m pip install -r host/requirements.txt")

    device = _resolve_port(port)
    lines: list[str] = []
    deadline = time.monotonic() + timeout_s

    with serial.Serial(device, baud, timeout=0.05) as link:
        for command in commands:
            link.write(encode_command(str(command)))
        link.flush()

        last_rx = time.monotonic()
        pending = ""
        while time.monotonic() < deadline:
            data = link.read(4096)
            now = time.monotonic()
            if data:
                last_rx = now
                pending += data.decode("ascii", "replace")
                *complete, pending = pending.split("\n")
                lines.extend(line.strip() for line in complete if line.strip())
            elif now - last_rx >= quiet_s:
                break

    if pending.strip():
        lines.append(pending.strip())
    return lines


def collect_live(port: str | None, hits: int, timeout_s: float,
                 record_path: Path | None = None) -> list[HitFeatures]:
    """Read hit frames from the CDC port until `hits` good strikes or timeout.

    When `record_path` is given the raw byte stream is saved too, so the same
    session can be replayed later against the solver.

    One physical strike can arrive as a short burst -- stick bounce and
    ring-down retriggers follow the real hit by over a hundred milliseconds.
    A capture counts each burst once (``CAPTURE_HOLDOFF_S``), and a window
    that cannot give three arrivals is not a strike at all.  The gate is
    shared across capture steps, so a window queued while the operator moved
    to the next point is rejected as stale instead of counting there.
    """
    try:
        import serial
    except ImportError:
        sys.exit("pyserial is required: py -m pip install -r host/requirements.txt")

    port = _resolve_port(port)

    parser = FrameParser()
    features: list[HitFeatures] = []
    skipped = 0
    record = record_path.open("wb") if record_path is not None else None
    with serial.Serial(port, 115200, timeout=0.05) as link:
        link.reset_input_buffer()
        print("  discarding windows queued by the previous step...",
              flush=True)
        settle_until = time.monotonic() + SETTLE_S
        while time.monotonic() < settle_until:
            data = link.read(4096)
            if not data:
                continue
            if record is not None:
                record.write(data)
            for frame in parser.feed(data):
                if isinstance(frame, HitFrame):
                    _SESSION_GATE.accept(frame.start)

        deadline = time.monotonic() + timeout_s
        print(f"listening on {port} for {hits} hit(s); Ctrl+C to abort",
              flush=True)
        while len(features) < hits and time.monotonic() < deadline:
            data = link.read(4096)
            if not data:
                continue
            if record is not None:
                record.write(data)
            for frame in parser.feed(data):
                if not isinstance(frame, HitFrame):
                    continue

                previous = _SESSION_GATE.last
                status = _SESSION_GATE.accept(frame.start)
                gap_s = (None if previous is None else
                         (frame.start - previous) / FS_HZ)
                gap = ("" if gap_s is None else
                       f", {gap_s * 1e3:+.1f} ms after the previous window")

                if status == "stale":
                    skipped += 1
                    print(f"  ignored stale window{gap} (queued before this "
                          f"step)", flush=True)
                    continue

                features_ = analyse(frame)
                crossings = [o for o in features_.onsets_s if o is not None]

                # Stick bounce and ring-down retriggers land within the
                # holdoff of the real hit; each such burst is one strike.
                if status == "burst":
                    skipped += 1
                    print(f"  ignored window: {len(crossings)} onset(s){gap} "
                          f"(inside the {CAPTURE_HOLDOFF_S * 1e3:.0f} ms "
                          f"holdoff)", flush=True)
                    continue

                # A window that cannot give three arrivals is not a strike
                # and must not count toward the requested hits.
                if len(crossings) < 3:
                    skipped += 1
                    print(f"  ignored window: {len(crossings)} onset(s){gap}",
                          flush=True)
                    continue

                features.append(features_)
                shown = f"{min(crossings) * 1e3:.2f} ms"
                print(f"  hit {len(features)}/{hits}: earliest onset "
                      f"{shown}{gap}", flush=True)
                if len(features) >= hits:
                    break

    if record is not None:
        record.close()
        print(f"  raw stream saved to {record_path}")

    if skipped:
        print(f"  ignored {skipped} window(s) (holdoff, stale or <3 onsets)",
              flush=True)

    if len(features) < hits:
        print(f"  only {len(features)} hit(s) in {timeout_s:.0f} s - hit harder or "
              f"raise --timeout", file=sys.stderr)
    return features


def collect_replay(path: Path, hits: int) -> list[HitFeatures]:
    parser = FrameParser()
    features: list[HitFeatures] = []

    with path.open("rb") as stream:
        while len(features) < hits:
            chunk = stream.read(8192)
            if not chunk:
                break
            for frame in parser.feed(chunk):
                if isinstance(frame, HitFrame):
                    features.append(analyse(frame))
                    if len(features) >= hits:
                        break

    print(f"  {len(features)} hit(s) from {path}")
    return features


# ------------------------------------------------------------------ files ----


def save_features(path: Path, angle: float, features: list[HitFeatures]) -> None:
    payload = {
        "schema": HIT_SCHEMA,
        "angle_deg": angle,
        "hits": [
            {
                "onsets_s": list(f.onsets_s),
                "peaks": list(f.peaks),
                "energies": list(f.energies),
                "clipped": list(f.clipped),
            }
            for f in features
        ],
    }
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"  saved {path}")


def load_features(path: Path) -> DirectionStats:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if payload.get("schema") != HIT_SCHEMA:
        sys.exit(f"{path}: unexpected schema {payload.get('schema')}")

    hits = [
        HitFeatures(
            onsets_s=tuple(h["onsets_s"]),
            peaks=tuple(h["peaks"]),
            energies=tuple(h["energies"]),
            clipped=tuple(h["clipped"]),
        )
        for h in payload["hits"]
    ]
    return aggregate(float(payload["angle_deg"]), hits)


# -------------------------------------------------------------------- cli ----


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Map ADC channels to sensor angles from strikes at known angles"
    )
    parser.add_argument("--port", help="COM port; auto-detected when omitted")
    parser.add_argument("--dir", type=float,
                        help="collect one direction only (default: all angles)")
    parser.add_argument("--hits", type=int, default=8,
                        help="strikes to accept per direction (default 8)")
    parser.add_argument("--timeout", type=float, default=30.0,
                        help="seconds to wait per direction (default 30)")
    parser.add_argument("--angles", default="0,90,180,270",
                        help="angles to probe, degrees (default 0,90,180,270)")
    parser.add_argument("--radius", type=float, default=DEFAULT_RADIUS_MM,
                        help="sensor radius in mm (default 125.72 = 4.9497 in)")
    parser.add_argument("--replay", metavar="FILE",
                        help="read a --record session instead of a port")
    parser.add_argument("--save", metavar="FILE",
                        help="save the captured features for this direction")
    parser.add_argument("--record", metavar="FILE",
                        help="also save the raw byte stream while collecting live")
    parser.add_argument("--solve", nargs="+", metavar="FILE",
                        help="combine saved direction files into a mapping")
    parser.add_argument("--out", metavar="FILE", default="calib.json",
                        help="calibration output (default calib.json)")
    return parser


def parse_angles(text: str) -> tuple[float, ...]:
    try:
        angles = tuple(float(a) for a in text.split(",") if a.strip())
    except ValueError:
        sys.exit(f"--angles: could not parse {text!r}")
    if len(angles) != CHANNELS:
        sys.exit(f"--angles needs {CHANNELS} entries, got {len(angles)}")
    return angles


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    if args.solve:
        stats = [load_features(Path(p)) for p in args.solve]
        if len(stats) != CHANNELS:
            sys.exit(f"--solve needs {CHANNELS} files, got {len(stats)}")
        for s in stats:
            print_direction(s)
        mapping, quality, margin = solve(stats)
        print_result(stats, mapping, quality, margin, args.radius)
        save_calibration(Path(args.out), stats, mapping, quality, margin, args.radius)
        return 0

    angles = parse_angles(args.angles)
    wanted = [args.dir] if args.dir is not None else list(angles)
    for angle in wanted:
        if angle not in angles:
            sys.exit(f"--dir {angle:g} is not in --angles {args.angles}")

    collected: list[DirectionStats] = []
    for angle in wanted:
        print(f"\n=== strike the head repeatedly at {angle:g} deg "
              f"(near the sensor at that angle) ===")
        if args.replay:
            features = collect_replay(Path(args.replay), args.hits)
        else:
            try:
                features = collect_live(
                    args.port, args.hits, args.timeout,
                    Path(args.record) if args.record else None,
                )
            except KeyboardInterrupt:
                print("\naborted")
                return 1
        if not features:
            print("  no hits captured", file=sys.stderr)
            return 1

        stats = aggregate(angle, features)
        print_direction(stats)
        collected.append(stats)

        if args.save:
            save_features(Path(args.save), angle, features)

    if len(collected) == CHANNELS:
        mapping, quality, margin = solve(collected)
        print_result(collected, mapping, quality, margin, args.radius)
        save_calibration(Path(args.out), collected, mapping, quality, margin,
                         args.radius)
    else:
        print("\ncaptured one direction; run again with --save for each angle,")
        print("then: py host\\map_sensors.py --solve d0.json d90.json ...")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
