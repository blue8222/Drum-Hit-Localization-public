"""Map ADC channels to sensor directions by striking each bearing in turn.

Compass reference - look straight down at the head from above:

    N = far / 12 o'clock      E = right / 3 o'clock
    S = near / 6 o'clock      W = left / 9 o'clock

The solver still uses internal angles measured CCW from +x (E=0, N=90,
W=180, S=270), but you never need to type angles: use N/E/S/W.

Collect all four cardinal directions in one interactive run:

    py host\\map_sensors.py --port COM5

or one direction at a time (useful with a replay of a `--record` session):

    py host\\map_sensors.py --compass N --save dN.json
    py host\\map_sensors.py --replay session.bin --compass E --save dE.json
    py host\\map_sensors.py --solve dN.json dE.json dS.json dW.json

Advanced/legacy: --dirs, --angles and --dir still accept explicit angles.

Add per-channel amplitude calibration (host-side intensity correction):

    py host\\map_sensors.py --hits 8 --amplitude        # all-in-one live run
    py host\\map_sensors.py --center --save center.json # separate centre capture
    py host\\map_sensors.py --solve ... --amplitude-file center.json

A centre strike is equidistant from all four sensors, so the response
differences are sensor/analog gain and the onset differences are fixed channel
delays.  `calib.json` gets `peak_gain[]` (applied by hit_view.py to the
intensity map) and `timing.onset_offset_samples[]`; the generated
`s_onset_offset_samples[]` block in Core/Inc/hit_geom.h is what the firmware
subtracts before TDOA.  Clipped centre strikes are excluded from the amplitude
gain - strike at normal force, not hard enough to rail an ADC.

Reset to raw/nominal behaviour:

    py host\\map_sensors.py --clear       # drop amplitude from host/calib.json
    py host\\map_sensors.py --clear-all   # back up + delete the calibration file

`--clear-all` leaves hit_view.py on the built-in nominal geometry and prints a
nominal hit_geom.h table.  Either way, set HIT_GAIN_ENABLE to 0 in
Core/Inc/hit_geom.h for raw detection and rebuild/reflash.  The waveform
monitor (drum_monitor.py) never reads calib.json - it always shows the raw
samples in the hit window.

`--solve` prints the mapping, writes calib.json, and prints the sensor table
to paste into Core/Inc/hit_geom.h.  The firmware table is separate from
calib.json: after re-wiring sensors, update both.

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

from protocol import CHANNELS, FS_HZ, MID, PID, VID, VERSION, FrameParser, HitFrame

DEFAULT_ANGLES = (0.0, 90.0, 180.0, 270.0)
DEFAULT_RADIUS_MM = 125.0
SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_CALIB = SCRIPT_DIR / "calib.json"
DEFAULT_HEADER = SCRIPT_DIR.parent / "Core" / "Inc" / "hit_geom.h"

# Compass reference, looking straight down at the head from above:
#   N = far / 12 o'clock   E = right / 3 o'clock
#   S = near / 6 o'clock   W = left / 9 o'clock
# Internal angles remain CCW from +x (E=0, N=90, W=180, S=270) because the
# solver and hit_geom.h use that convention.
COMPASS_TO_ANGLE = {"E": 0.0, "N": 90.0, "W": 180.0, "S": 270.0}
ANGLE_TO_COMPASS = {angle: name for name, angle in COMPASS_TO_ANGLE.items()}
COMPASS_ALIASES = {
    "NORTH": "N", "EAST": "E", "SOUTH": "S", "WEST": "W",
}
DEFAULT_DIRS = "N,E,S,W"
COMPASS_LEGEND = (
    "Compass reference (look straight down at the head):\n"
    "  N = far / 12 o'clock   E = right / 3 o'clock\n"
    "  S = near / 6 o'clock  W = left / 9 o'clock"
)

NOISE_SIGMA = 6.0        # threshold = NOISE_SIGMA * pre-roll noise floor ...
NOISE_FLOOR_MIN = 12.0   # ... but never below this many counts (~10 mV)

HIT_SCHEMA = 1


# --------------------------------------------------------------- features ---


@dataclass(frozen=True)
class HitFeatures:
    """What one hit frame says about each channel."""

    onsets_s: tuple[float | None, ...]   # None: channel never crossed
    peaks: tuple[int, ...]
    energies: tuple[float, ...]
    clipped: tuple[bool, ...]


@dataclass
class DirectionStats:
    """Median/mean behaviour of one direction over repeated strikes."""

    angle: float
    hits: int
    onset_s: list[float | None]
    peak: list[float]
    energy: list[float]
    clipped_frac: list[float]
    compass: str = ""


@dataclass(frozen=True)
class AmplitudeCal:
    """Per-channel gain from centre strikes.

    At the centre every sensor is the same distance from the strike, so any
    difference in peak/energy is sensor and analog-front-end gain.  The gain
    stored here makes a centre strike read equally on all four channels.
    """

    peak_gain: tuple[float, ...]
    energy_gain: tuple[float, ...]
    center_peak: tuple[float, ...]
    center_energy: tuple[float, ...]
    clipped_frac: tuple[float, ...]
    hits: int
    used_hits: int
    spread_before: float
    spread_after: float
    method: str = "center"

    def payload(self) -> dict:
        return {
            "method": self.method,
            "hits": self.hits,
            "used_hits": self.used_hits,
            "center_peak": list(self.center_peak),
            "center_energy": list(self.center_energy),
            "clipped_frac": list(self.clipped_frac),
            "peak_gain": list(self.peak_gain),
            "energy_gain": list(self.energy_gain),
            "spread_before": self.spread_before,
            "spread_after": self.spread_after,
        }


@dataclass(frozen=True)
class TimingCal:
    """Per-channel onset offset from centre strikes.

    A centre strike is equidistant from every sensor, so any residual onset
    difference is a fixed channel delay (cable, analog, comparator).  The
    firmware subtracts these from the onset before building TDOA.
    """

    onset_offset_samples: tuple[float, ...]
    channel_onset_ms: tuple[float | None, ...]
    hits: int
    used_hits: int
    spread_before: float
    spread_after: float
    method: str = "center"

    @property
    def onset_offset_ms(self) -> tuple[float, ...]:
        return tuple(value * 1000.0 / FS_HZ for value in self.onset_offset_samples)

    def payload(self) -> dict:
        return {
            "method": self.method,
            "hits": self.hits,
            "used_hits": self.used_hits,
            "onset_offset_samples": list(self.onset_offset_samples),
            "onset_offset_ms": list(self.onset_offset_ms),
            "channel_onset_ms": list(self.channel_onset_ms),
            "spread_before": self.spread_before,
            "spread_after": self.spread_after,
        }


def _spread(values: list[float]) -> float:
    """Coefficient of variation (std / mean); 0 means perfectly matched."""
    mean = statistics.fmean(values)
    return statistics.pstdev(values) / mean if mean > 0.0 else 0.0


def amplitude_from_features(features: list[HitFeatures]) -> AmplitudeCal:
    """Derive per-channel gain from repeated strikes at the head centre.

    Every centre strike where no channel clipped is used, so all four channels
    are compared on exactly the same excitations.  Gains are referenced to the
    median channel response, which keeps the overall intensity scale unchanged
    and makes corrected centre responses equal across channels.
    """
    if not features:
        raise ValueError("no centre strikes captured")

    good = [f for f in features if not any(f.clipped)]
    if not good:
        raise ValueError(
            "every centre strike railed at least one ADC; strike softer so the "
            "peaks stay below full scale"
        )

    peaks = [float(statistics.median([f.peaks[ch] for f in good]))
             for ch in range(CHANNELS)]
    energies = [float(statistics.median([f.energies[ch] for f in good]))
                for ch in range(CHANNELS)]

    peak_ref = statistics.median(peaks)
    energy_ref = statistics.median(energies)
    peak_gain = tuple(peak_ref / p for p in peaks)
    energy_gain = tuple(energy_ref / e for e in energies)

    corrected_peaks = [p * g for p, g in zip(peaks, peak_gain)]
    clipped_frac = [sum(1 for f in features if f.clipped[ch]) / len(features)
                    for ch in range(CHANNELS)]

    return AmplitudeCal(
        peak_gain=peak_gain,
        energy_gain=energy_gain,
        center_peak=tuple(peaks),
        center_energy=tuple(energies),
        clipped_frac=tuple(clipped_frac),
        hits=len(features),
        used_hits=len(good),
        spread_before=_spread(peaks),
        spread_after=_spread(corrected_peaks),
    )


def timing_from_features(features: list[HitFeatures]) -> TimingCal:
    """Per-channel onset offsets from repeated strikes at the head centre.

    Onsets are taken in full-rate samples.  For each channel the median centre
    onset is measured, then referenced to the median of the four medians:
        offset_ch = median_onset_ch - median_of_medians
    so subtracting it in the firmware makes a centre strike arrive together.
    """
    if not features:
        raise ValueError("no centre strikes captured")

    medians: list[float] = []
    channel_ms: list[float | None] = []
    for ch in range(CHANNELS):
        values: list[float] = []
        for f in features:
            onset = f.onsets_s[ch]
            if onset is not None:
                values.append(onset * FS_HZ)
        if values:
            median = statistics.median(values)
            medians.append(median)
            channel_ms.append(median * 1000.0 / FS_HZ)
        else:
            medians.append(0.0)
            channel_ms.append(None)

    valid = [value for value, ms in zip(medians, channel_ms) if ms is not None]
    if not valid:
        raise ValueError("no channel onsets in the centre strikes")

    reference = statistics.median(valid)
    offsets = tuple(
        median - reference if ms is not None else 0.0
        for median, ms in zip(medians, channel_ms)
    )
    corrected = [median - offset for median, offset, ms
                 in zip(medians, offsets, channel_ms) if ms is not None]

    return TimingCal(
        onset_offset_samples=offsets,
        channel_onset_ms=tuple(channel_ms),
        hits=len(features),
        used_hits=sum(1 for f in features
                      if any(onset is not None for onset in f.onsets_s)),
        spread_before=_spread(valid),
        spread_after=_spread(corrected),
    )


def analyse(frame: HitFrame) -> HitFeatures:
    """Reduce one hit frame to per-channel onset, peak, energy and clip state.

    Legacy v1 frames carry the waveform, so onsets are found from it.  v2
    solver events carry the per-channel onset/peak itself; the firmware fields
    are used even when the event also carries an optional waveform tail.
    """
    if frame.version == VERSION:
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
        )

    step = frame.decim / FS_HZ
    onsets = []
    peaks = []
    energies = []
    clipped = []

    assert frame.samples is not None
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


def aggregate(angle: float, hits: list[HitFeatures],
              compass: str = "") -> DirectionStats:
    """Collapse repeated strikes at one direction into per-channel statistics."""
    if not hits:
        raise ValueError(f"no hits recorded at {compass or f'{angle:g} deg'}")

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
        compass=compass,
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


def compass_for_angle(angle: float) -> str:
    """Cardinal label for an internal angle, or '' if it is not cardinal."""
    return ANGLE_TO_COMPASS.get(angle, "")


def direction_label(angle: float, compass: str = "") -> str:
    """Readable 'N (90 deg)' style label for prompts and reports."""
    name = compass or compass_for_angle(angle)
    return f"{name} ({angle:g} deg)" if name else f"{angle:g} deg"


def render_sensor_block(shape: dict[int, tuple[float, float, float]],
                        radius_mm: float) -> str:
    """s_sensor[] block for Core/Inc/hit_geom.h."""
    labels = ", ".join(
        f"ch{ch}={compass_for_angle(shape[ch][0]) or f'{shape[ch][0]:g}deg'}"
        for ch in sorted(shape)
    )
    lines = [
        f"/* compass: {labels} - looking down at the head;",
        "   N = far / 12 o'clock, E = right / 3, S = near / 6, W = left / 9. */",
        f"/* r = {radius_mm:g} mm, angles measured CCW from +x.  Generated by",
        "   host/map_sensors.py --solve ... */",
        "static const hit_sensor_t s_sensor[BUF_CH] =",
        "{",
    ]
    for ch in sorted(shape):
        angle, x, y = shape[ch]
        lines.append(
            f"  {{ .ch = {ch}U, .angle_deg = {angle:6.1f}f, "
            f".x_mm = {x:8.2f}f, .y_mm = {y:8.2f}f }},"
        )
    lines.append("};")
    return "\n".join(lines)


def render_timing_block(timing: TimingCal | None = None) -> str:
    """s_onset_offset_samples[] block for Core/Inc/hit_geom.h."""
    values = (timing.onset_offset_samples if timing is not None
              else (0.0,) * CHANNELS)
    lines = [
        "/* Per-channel onset offsets in full-rate samples, subtracted before",
        "   TDOA.  A centre strike is equidistant, so residual onset differences",
        "   are fixed channel delays.  Generated by host/map_sensors.py --center. */",
        "static const float s_onset_offset_samples[BUF_CH] =",
        "{",
        "  " + ", ".join(f"{value:+.6f}f" for value in values) + ",",
        "};",
    ]
    return "\n".join(lines)


def render_header(shape: dict[int, tuple[float, float, float]],
                  radius_mm: float, timing: TimingCal | None = None) -> str:
    """Full geometry + timing block to paste into Core/Inc/hit_geom.h."""
    return (render_sensor_block(shape, radius_mm) + "\n\n"
            + render_timing_block(timing))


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


def sync_header(path: Path, shape: dict[int, tuple[float, float, float]],
                radius_mm: float, timing: TimingCal | None = None,
                speed_mm_s: float | None = None) -> None:
    """Rewrite the calibration blocks in Core/Inc/hit_geom.h.

    Replaces s_sensor[] and s_onset_offset_samples[] (or inserts the timing
    table if the file predates it), so host calib.json and the on-chip
    geometry/timing cannot diverge.  Without this, run_view draws the new
    sensor labels but the firmware still reports positions in the old frame.
    """
    if not path.exists():
        sys.exit(f"{path} not found")

    text = path.read_text(encoding="utf-8")
    sensor = _generated_span(
        text, "static const hit_sensor_t s_sensor[BUF_CH] =", "/* compass:"
    )
    if sensor is None:
        sys.exit(f"{path}: s_sensor block not found")
    start, end = sensor
    text = text[:start] + render_sensor_block(shape, radius_mm) + text[end:]

    timing_block = render_timing_block(timing)
    timing_span = _generated_span(
        text, "static const float s_onset_offset_samples[BUF_CH] =",
        "/* Per-channel onset offsets"
    )
    if timing_span is not None:
        start, end = timing_span
        text = text[:start] + timing_block + text[end:]
    else:
        anchor = text.find("static const hit_sensor_t s_sensor[BUF_CH] =")
        anchor_end = text.find("};", anchor) + 2
        text = text[:anchor_end] + "\n\n" + timing_block + text[anchor_end:]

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
    print(f"  {direction_label(stats.angle, stats.compass)}  ({stats.hits} hit(s))")
    print("    ch   onset(ms)   peak   energy   clipped")
    for ch in range(CHANNELS):
        value = stats.onset_s[ch]
        onset = "     --  " if value is None else f"{value * 1e3:8.3f}"
        print(
            f"    {ch}   {onset}   {stats.peak[ch]:5.0f}  "
            f"{stats.energy[ch]:8.0f}   {stats.clipped_frac[ch] * 100:5.0f}%"
        )


def print_result(stats: list[DirectionStats], mapping: dict[float, int],
                 quality: float, margin: float, radius_mm: float,
                 timing: TimingCal | None = None) -> None:
    shape = positions(mapping, radius_mm)
    print("\nSENSOR MAP")
    print("  dir            channel   x(mm)     y(mm)")
    for angle in sorted(mapping):
        ch = mapping[angle]
        _, x, y = shape[ch]
        print(f"  {direction_label(angle):>12}  ch{ch}    {x:8.2f}  {y:8.2f}")

    print(f"\n  quality {quality:.2f} of 1.00, margin {margin:+.1f} over runner-up")
    for angle, onset_ok, energy_ok in agreement(stats, mapping):
        note = "ok" if onset_ok and energy_ok else (
            "onset ok, energy disagrees (clipping?)" if onset_ok
            else "ENERGY ONLY - arrived last, check this one")
        print(f"  {direction_label(angle)}: {note}")

    if quality < 0.75 or margin < 1.0:
        print("\n  WARNING: assignment is ambiguous.  Re-strike with fewer")
        print("  mis-hits, or check that the sensors really are 90 deg apart.")

    print("\n--- Core/Inc/hit_geom.h ---")
    print(render_header(shape, radius_mm, timing))


def print_amplitude(cal: AmplitudeCal) -> None:
    print(f"\nAMPLITUDE CALIBRATION (centre, {cal.used_hits}/{cal.hits} hit(s) used)")
    print("  ch   peak   energy   peak_gain   energy_gain   corrected")
    for ch in range(CHANNELS):
        corrected = cal.center_peak[ch] * cal.peak_gain[ch]
        print(
            f"  {ch}   {cal.center_peak[ch]:5.0f}  {cal.center_energy[ch]:8.0f}"
            f"   {cal.peak_gain[ch]:9.3f}   {cal.energy_gain[ch]:9.3f}"
            f"   {corrected:9.0f}"
        )
    print(f"  response spread {cal.spread_before * 100:.1f}% "
          f"-> {cal.spread_after * 100:.1f}% after gain")
    print("  host-side: hit_view.py applies these to the intensity map;")
    print("  firmware peak/onset values stay raw.")
    if cal.used_hits < 3:
        print("  WARNING: fewer than 3 usable centre strikes; re-capture with")
        print("  softer strikes so no channel clips.")
    if any(g < 0.25 or g > 4.0 for g in cal.peak_gain):
        print("  WARNING: a gain is outside 0.25..4; check the sensor wiring "
              "and strike the centre, not an edge.")


def print_timing(cal: TimingCal) -> None:
    print(f"\nTIMING CALIBRATION (centre, {cal.used_hits}/{cal.hits} "
          f"hit(s) with onsets)")
    print("  ch   onset(ms)   offset(ms)   offset(smp)")
    for ch in range(CHANNELS):
        onset = cal.channel_onset_ms[ch]
        onset_txt = "   --  " if onset is None else f"{onset:7.3f}"
        print(
            f"  {ch}   {onset_txt}   {cal.onset_offset_ms[ch]:+10.4f}"
            f"   {cal.onset_offset_samples[ch]:+10.3f}"
        )
    print(f"  onset spread {cal.spread_before * 100:.2f}% "
          f"-> {cal.spread_after * 100:.2f}% after offset")
    print("  firmware subtracts these before TDOA; onset[] on the wire stays raw.")


def save_calibration(path: Path, stats: list[DirectionStats], mapping: dict[float, int],
                     quality: float, margin: float, radius_mm: float,
                     amplitude: AmplitudeCal | None = None,
                     timing: TimingCal | None = None) -> None:
    payload = {
        "schema": HIT_SCHEMA,
        "fs_hz": FS_HZ,
        "radius_mm": radius_mm,
        "quality": quality,
        "margin": margin,
        "sensors": [
            {"channel": ch, "angle_deg": angle,
             "compass": compass_for_angle(angle),
             "x_mm": round(positions(mapping, radius_mm)[ch][1], 3),
             "y_mm": round(positions(mapping, radius_mm)[ch][2], 3)}
            for angle, ch in sorted(mapping.items())
        ],
        "captured": [
            {
                "angle_deg": s.angle,
                "compass": s.compass or compass_for_angle(s.angle),
                "hits": s.hits,
                "onset_s": s.onset_s,
                "peak": s.peak,
                "energy": s.energy,
                "clipped_frac": s.clipped_frac,
            }
            for s in stats
        ],
    }
    if amplitude is not None:
        payload["amplitude"] = amplitude.payload()
    if timing is not None:
        payload["timing"] = timing.payload()

    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"\nwrote {path}")


# ---------------------------------------------------------------- capture ----


def collect_live(port: str | None, hits: int, timeout_s: float,
                 record_path: Path | None = None) -> list[HitFeatures]:
    """Read hit frames from the CDC port until `hits` good strikes or timeout.

    When `record_path` is given the raw byte stream is saved too, so the same
    session can be replayed later against the solver.
    """
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        sys.exit("pyserial is required: py -m pip install -r host/requirements.txt")

    if port is None:
        found = [p for p in list_ports.comports() if (p.vid, p.pid) == (VID, PID)]
        if not found:
            found = [p for p in list_ports.comports()
                     if p.description and "STM32" in p.description]
        if not found:
            sys.exit("No STM32 CDC device found; pass --port COMx")
        port = found[0].device

    parser = FrameParser()
    features: list[HitFeatures] = []
    deadline = time.monotonic() + timeout_s
    print(f"listening on {port} for {hits} hit(s); Ctrl+C to abort", flush=True)

    record = record_path.open("wb") if record_path is not None else None
    with serial.Serial(port, 115200, timeout=0.05) as link:
        link.reset_input_buffer()
        while len(features) < hits and time.monotonic() < deadline:
            data = link.read(4096)
            if not data:
                continue
            if record is not None:
                record.write(data)
            for frame in parser.feed(data):
                if not isinstance(frame, HitFrame):
                    continue
                features.append(analyse(frame))
                crossings = [o for o in features[-1].onsets_s if o is not None]
                shown = f"{min(crossings) * 1e3:.2f} ms" if crossings else "--"
                print(f"  hit {len(features)}/{hits}: earliest onset {shown}",
                      flush=True)
                if len(features) >= hits:
                    break

    if record is not None:
        record.close()
        print(f"  raw stream saved to {record_path}")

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


def save_features(path: Path, angle: float | None, features: list[HitFeatures],
                  compass: str = "") -> None:
    payload = {
        "schema": HIT_SCHEMA,
        "kind": "center" if angle is None else "direction",
        "angle_deg": angle,
        "compass": compass,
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


def load_hit_features(path: Path) -> tuple[float | None, str, list[HitFeatures]]:
    """(angle or None for a centre capture, compass label, per-hit features)."""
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
    angle = payload.get("angle_deg")
    if payload.get("kind") == "center":
        angle = None
    compass = str(payload.get("compass") or "")
    return (None if angle is None else float(angle)), compass, hits


def load_features(path: Path) -> DirectionStats:
    angle, compass, hits = load_hit_features(path)
    if angle is None:
        sys.exit(f"{path}: centre capture, not a direction file")
    return aggregate(angle, hits, compass)


def load_centre_features(path: Path) -> list[HitFeatures]:
    angle, _compass, hits = load_hit_features(path)
    if angle is not None:
        sys.exit(f"{path}: direction capture, expected centre hits")
    return hits


def clear_calibration(path: Path, full: bool = False) -> None:
    """Reset calibration so the tools fall back to raw/nominal behaviour.

    `full=False` removes only the amplitude block (sensor positions stay);
    `full=True` backs up and deletes the whole file, so hit_view.py uses the
    built-in nominal sensor geometry.
    """
    if full:
        if path.exists():
            backup = path.with_name(path.name + ".bak")
            if backup.exists():
                backup.unlink()
            path.replace(backup)
            print(f"backed up {path} -> {backup}")
        else:
            print(f"{path} not found; nothing to clear")
        print("hit_view.py will use the built-in nominal sensor geometry")
    else:
        if not path.exists():
            print(f"{path} not found; nothing to clear")
        else:
            payload = json.loads(path.read_text(encoding="utf-8"))
            if "amplitude" in payload:
                del payload["amplitude"]
                path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
                print(f"removed amplitude calibration from {path}")
            else:
                print(f"{path}: no amplitude block to remove")

    print("\nAmplitude correction is host-side only (calib.json -> hit_view.py).")
    print("The firmware and drum_monitor.py always work on raw samples.")

    if full:
        nominal = {0.0: 2, 90.0: 1, 180.0: 0, 270.0: 3}
        print("\n--- nominal Core/Inc/hit_geom.h ---")
        print(render_header(positions(nominal, DEFAULT_RADIUS_MM),
                            DEFAULT_RADIUS_MM))


# -------------------------------------------------------------------- cli ----


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Map ADC channels to N/E/S/W sensor directions from "
                    "strikes at known bearings"
    )
    parser.add_argument("--port", help="COM port; auto-detected when omitted")
    parser.add_argument("--dir", type=float,
                        help="collect one direction only, as an internal angle")
    parser.add_argument("--compass", metavar="DIR",
                        help="collect one direction only, as N/E/S/W")
    parser.add_argument("--hits", type=int, default=8,
                        help="strikes to accept per direction (default 8)")
    parser.add_argument("--center-hits", type=int, default=8,
                        help="centre strikes for amplitude calibration (default 8)")
    parser.add_argument("--timeout", type=float, default=30.0,
                        help="seconds to wait per capture (default 30)")
    parser.add_argument("--dirs", default=None,
                        help=f"compass directions to probe "
                             f"(default {DEFAULT_DIRS}); look down at the head, "
                             f"N=far, E=right, S=near, W=left")
    parser.add_argument("--angles", default=None,
                        help="advanced: probe explicit internal angles in degrees "
                             "(default: compass N,E,S,W)")
    parser.add_argument("--radius", type=float, default=DEFAULT_RADIUS_MM,
                        help="sensor radius in mm (default 125)")
    parser.add_argument("--replay", metavar="FILE",
                        help="read a --record session instead of a port")
    parser.add_argument("--save", metavar="FILE",
                        help="save the captured features for this direction")
    parser.add_argument("--record", metavar="FILE",
                        help="also save the raw byte stream while collecting live")
    parser.add_argument("--center", action="store_true",
                        help="capture centre strikes only (amplitude + timing "
                             "calibration)")
    parser.add_argument("--amplitude", action="store_true",
                        help="after the four directions, capture centre strikes and "
                             "add amplitude + timing calibration")
    parser.add_argument("--amplitude-file", metavar="FILE",
                        help="centre-features file to merge during --solve "
                             "(amplitude + timing)")
    parser.add_argument("--solve", nargs="+", metavar="FILE",
                        help="combine saved direction files into a mapping")
    parser.add_argument("--out", metavar="FILE", default=str(DEFAULT_CALIB),
                        help=f"calibration output (default {DEFAULT_CALIB})")
    parser.add_argument("--sync-header", nargs="?", const=str(DEFAULT_HEADER),
                        default=None, metavar="FILE",
                        help="rewrite s_sensor + onset-offset blocks in hit_geom.h "
                             f"so the firmware uses the same mapping/timing "
                             f"(default {DEFAULT_HEADER}); rebuild + reflash "
                             "afterwards")
    parser.add_argument("--clear", action="store_true",
                        help="remove the amplitude block from the calibration "
                             "file (keeps the sensor map)")
    parser.add_argument("--clear-all", action="store_true",
                        help="back up and delete the calibration file (nominal "
                             "geometry, no amplitude correction)")
    return parser


def parse_angles(text: str) -> tuple[float, ...]:
    try:
        angles = tuple(float(a) for a in text.split(",") if a.strip())
    except ValueError:
        sys.exit(f"--angles: could not parse {text!r}")
    if len(angles) != CHANNELS:
        sys.exit(f"--angles needs {CHANNELS} entries, got {len(angles)}")
    return angles


def parse_dirs(text: str) -> tuple[tuple[str, float], ...]:
    """Parse 'N,E,S,W' into (compass label, internal angle) pairs."""
    raw = [part.strip().upper() for part in text.split(",") if part.strip()]
    if len(raw) != CHANNELS:
        sys.exit(f"--dirs needs {CHANNELS} entries, got {len(raw)}")
    dirs: list[tuple[str, float]] = []
    for item in raw:
        name = COMPASS_ALIASES.get(item, item)
        if name not in COMPASS_TO_ANGLE:
            sys.exit(f"--dirs: unknown direction {item!r}; use N, E, S or W")
        dirs.append((name, COMPASS_TO_ANGLE[name]))
    if len({name for name, _ in dirs}) != len(dirs):
        sys.exit("--dirs: duplicate direction")
    return tuple(dirs)


def _capture(args, hits: int, prompt: str,
             record: Path | None = None) -> list[HitFeatures] | None:
    """Collect `hits` strikes; None means the user aborted."""
    print(prompt)
    if args.replay:
        return collect_replay(Path(args.replay), hits)
    try:
        return collect_live(args.port, hits, args.timeout, record)
    except KeyboardInterrupt:
        print("\naborted")
        return None


def _centre_calibrations(
    features: list[HitFeatures],
) -> tuple[AmplitudeCal | None, TimingCal | None]:
    """Amplitude and timing calibration from one centre capture."""
    amplitude = None
    timing = None
    try:
        amplitude = amplitude_from_features(features)
    except ValueError as exc:
        print(f"  amplitude calibration skipped: {exc}", file=sys.stderr)
    else:
        print_amplitude(amplitude)

    try:
        timing = timing_from_features(features)
    except ValueError as exc:
        print(f"  timing calibration skipped: {exc}", file=sys.stderr)
    else:
        print_timing(timing)

    return amplitude, timing


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    if args.clear and args.clear_all:
        sys.exit("use --clear or --clear-all, not both")
    if args.clear or args.clear_all:
        if (args.solve or args.center or args.dir is not None
                or args.compass):
            sys.exit("--clear/--clear-all cannot be combined with capture or --solve")
        clear_calibration(Path(args.out), full=args.clear_all)
        return 0

    if args.hits < 1 or args.center_hits < 1:
        sys.exit("--hits and --center-hits must be at least 1")
    if args.dir is not None and args.compass:
        sys.exit("use --dir or --compass, not both")
    if args.center and (args.dir is not None or args.compass):
        sys.exit("use either --center or a direction, not both")
    if args.amplitude and (args.dir is not None or args.compass):
        sys.exit("--amplitude captures centre strikes in the all-directions flow; "
                 "use --center for a separate capture")
    if args.amplitude and args.amplitude_file:
        sys.exit("use --amplitude or --amplitude-file, not both")

    if args.solve:
        stats = [load_features(Path(p)) for p in args.solve]
        if len(stats) != CHANNELS:
            sys.exit(f"--solve needs {CHANNELS} files, got {len(stats)}")
        for s in stats:
            print_direction(s)

        amplitude = None
        timing = None
        if args.amplitude_file:
            amplitude, timing = _centre_calibrations(
                load_centre_features(Path(args.amplitude_file)))

        mapping, quality, margin = solve(stats)
        print_result(stats, mapping, quality, margin, args.radius, timing)
        if args.sync_header:
            sync_header(Path(args.sync_header),
                        positions(mapping, args.radius), args.radius, timing)
        save_calibration(Path(args.out), stats, mapping, quality, margin,
                         args.radius, amplitude, timing)
        return 0

    if args.center:
        features = _capture(
            args, args.center_hits,
            f"\n=== strike the head at the centre {args.center_hits} time(s) "
            f"- normal force, no channel should clip ===",
            Path(args.record) if args.record else None,
        )
        if features is None:
            return 1
        if not features:
            print("  no hits captured", file=sys.stderr)
            return 1
        _centre_calibrations(features)
        if args.save:
            save_features(Path(args.save), None, features)
        return 0

    if args.dirs and args.angles:
        sys.exit("use --dirs or --angles, not both")
    if args.angles:
        angles = parse_angles(args.angles)
        dirs = tuple((compass_for_angle(angle), angle) for angle in angles)
    else:
        dirs = parse_dirs(args.dirs or DEFAULT_DIRS)

    if args.compass:
        name = args.compass.strip().upper()
        name = COMPASS_ALIASES.get(name, name)
        if name not in COMPASS_TO_ANGLE:
            sys.exit(f"--compass: unknown direction {args.compass!r}; "
                     f"use N, E, S or W")
        wanted = [(name, COMPASS_TO_ANGLE[name])]
    elif args.dir is not None:
        wanted = [(compass_for_angle(args.dir), args.dir)]
    else:
        wanted = list(dirs)

    print(COMPASS_LEGEND)

    collected: list[DirectionStats] = []
    for compass, angle in wanted:
        label = direction_label(angle, compass)
        features = _capture(
            args, args.hits,
            f"\n=== strike the head repeatedly at {label} "
            f"(near the sensor at that bearing) ===",
            Path(args.record) if args.record else None,
        )
        if features is None:
            return 1
        if not features:
            print("  no hits captured", file=sys.stderr)
            return 1

        stats = aggregate(angle, features, compass)
        print_direction(stats)
        collected.append(stats)

        if args.save:
            save_features(Path(args.save), angle, features, compass)

    if len(collected) == CHANNELS:
        amplitude = None
        timing = None
        if args.amplitude_file:
            amplitude, timing = _centre_calibrations(
                load_centre_features(Path(args.amplitude_file)))
        elif args.amplitude:
            if args.replay:
                print("  --amplitude needs live capture for the centre strikes; "
                      "use --amplitude-file with --replay", file=sys.stderr)
                return 1
            features = _capture(
                args, args.center_hits,
                f"\n=== strike the head at the centre {args.center_hits} "
                f"time(s) for amplitude + timing calibration - normal force, "
                f"no channel should clip ===",
                None,
            )
            if features is None:
                return 1
            if features:
                amplitude, timing = _centre_calibrations(features)

        mapping, quality, margin = solve(collected)
        print_result(collected, mapping, quality, margin, args.radius, timing)
        if args.sync_header:
            sync_header(Path(args.sync_header),
                        positions(mapping, args.radius), args.radius, timing)
        save_calibration(Path(args.out), collected, mapping, quality, margin,
                         args.radius, amplitude, timing)
    else:
        print("\ncaptured one direction; run again with --compass N --save dN.json,")
        print("then: py host\\map_sensors.py --solve dN.json dE.json dS.json dW.json")
        print("for amplitude/timing calibration, also capture the centre with")
        print("      py host\\map_sensors.py --center --save center.json")
        print("and pass --amplitude-file center.json to --solve.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
