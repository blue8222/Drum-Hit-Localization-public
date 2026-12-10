"""Centre-sensor half-wave width - a radial observable for the strike position.

The duration of the first half-wave after the onset shortens as the strike
moves away from the centre sensor, and it is largely independent of hit
velocity (unlike peak amplitude).  It therefore gives a one-dimensional radial
estimate that does not depend on the propagation-speed model used by the TDOA
solve.

This module mirrors `half_wave_q8()` in `Core/Src/hit.c`:

  * the width is the distance from the onset to the first mid-rail crossing of
    the initial half-wave, linearly interpolated between the two straddling
    samples;
  * a half-wave that touches an ADC rail reports no width, because a railed
    wave is the amplifier's shape, not the drum's;
  * a channel that never crosses reports no width.

`HalfWaveModel` turns widths into radii with a monotone non-increasing
isotonic fit, so the mapping stays physical even when the calibration points
are noisy.  Widths are in samples and radii in mm; the caller is responsible
for measuring widths in the same sample units as the calibration pairs.

This module also owns the shared per-direction diagnostic used by the sweep
recorder and the calibration fit, the per-direction model set, the model JSON
writer, and the C header generator consumed by `Core/Inc/halfwave_model.h`.
The diagnostic reports the mean width and the model residual per compass
direction, so a direction-dependent scale is visible before it is baked into
the firmware table.

Usage:
    py host\\halfwave.py --calib calib.json --pairs widths.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

from protocol import MID, TDOA_CHANNELS

HALF_WAVE_SCALE = 8   # firmware reports width in 1/8 sample units
HALF_WAVE_EDGE_MM = 177.8  # 14-inch head edge; half-wave usage clamps here
CENTRE_CHANNEL = TDOA_CHANNELS   # the auxiliary input doubles as the centre

# Wire/tail rails, matching BUF_CLIP_HI / BUF_CLIP_LO and encode_hit().
CLIP_HI = 4092
CLIP_LO = 3

DEFAULT_CALIB = Path(__file__).resolve().parent / "calib.json"
DEFAULT_PAIRS = Path(__file__).resolve().parent / "halfwave_pairs.json"


def half_wave_width(samples, onset_sample, mid: int = MID) -> float | None:
    """Width of the first half-wave of one channel, in samples.

    `samples` is one channel of ADC counts (a `WINDOW`-long capture, decimated
    or not), `onset_sample` the strike onset as a sample index - int or
    sub-sample float, e.g. ``frame.onset[ch]`` (divided by ``frame.decim`` when
    indexing a decimated waveform tail).

    Shorter width = farther from the centre sensor.  Returns ``None`` when the
    onset sits exactly on the mid rail, when the initial half-wave touches an
    ADC rail (an inflated, meaningless width), when there is no crossing before
    the end of the sequence, or when the onset is outside the sequence.
    """
    count = len(samples)
    if count == 0:
        return None

    onset = float(onset_sample)
    start = int(math.floor(onset))
    if start < 0 or start >= count:
        return None

    v0 = samples[start] - mid
    if v0 == 0:
        return None
    if samples[start] >= CLIP_HI or samples[start] <= CLIP_LO:
        return None

    positive = v0 > 0
    for j in range(start + 1, count):
        value = samples[j]

        # A half-wave that reaches a rail has been reshaped by the amplifier;
        # its width no longer describes the drum.
        if value >= CLIP_HI or value <= CLIP_LO:
            return None

        v = value - mid
        if v == 0 or (v > 0) != positive:
            # Interpolate the crossing between j-1 and j, then measure from the
            # onset (which may lie between samples).
            prev = samples[j - 1] - mid
            frac = prev / (prev - v) if prev != v else 0.0
            width = (j - 1 + frac) - onset
            return width if width > 0.0 else None

    return None


def _interpolate(width: float, widths: tuple[float, ...],
                 radii: tuple[float, ...]) -> float:
    """Piecewise-linear radius lookup, clamped outside the breakpoint range."""
    if width <= widths[0]:
        return radii[0]
    if width >= widths[-1]:
        return radii[-1]

    for i in range(1, len(widths)):
        if width <= widths[i]:
            span = widths[i] - widths[i - 1]
            if span <= 0.0:
                return radii[i]
            t = (width - widths[i - 1]) / span
            return radii[i - 1] + t * (radii[i] - radii[i - 1])

    return radii[-1]


@dataclass(frozen=True)
class HalfWaveModel:
    """Monotone width -> radius mapping fitted by isotonic regression.

    `widths` are the pooled breakpoints in samples (ascending) and `radii` the
    matching radii in mm (non-increasing: a longer half-wave means a strike
    closer to the centre sensor).  `samples` is the number of calibration pairs
    and `rms_mm` the RMS fit residual.
    """

    widths: tuple[float, ...]
    radii: tuple[float, ...]
    samples: int = 0
    rms_mm: float = 0.0

    @classmethod
    def fit(cls, pairs) -> "HalfWaveModel":
        """Fit a non-increasing width -> radius curve to (width, radius) pairs.

        Raises ``ValueError`` with fewer than three distinct widths, since a
        monotone curve through two points carries no shape information.
        """
        data = sorted((float(width), float(radius)) for width, radius in pairs)
        if len({width for width, _ in data}) < 3:
            raise ValueError("need at least 3 distinct widths")

        # Pool-adjacent-violators: blocks are [sum_width, sum_radius, count].
        blocks: list[list[float]] = []
        for width, radius in data:
            blocks.append([width, radius, 1.0])
            while len(blocks) >= 2:
                left, right = blocks[-2], blocks[-1]
                if left[1] / left[2] >= right[1] / right[2]:
                    break
                blocks.pop()
                left[0] += right[0]
                left[1] += right[1]
                left[2] += right[2]

        widths = tuple(block[0] / block[2] for block in blocks)
        radii = tuple(block[1] / block[2] for block in blocks)
        model = cls(widths=widths, radii=radii, samples=len(data), rms_mm=0.0)

        errors = [model.radius(width) - radius for width, radius in data]
        rms = math.sqrt(sum(error * error for error in errors) / len(errors))
        return cls(widths=widths, radii=radii, samples=len(data), rms_mm=rms)

    def radius(self, width_mm_samples: float) -> float:
        """Radius for a half-wave width, clamped outside the fitted range."""
        return _interpolate(float(width_mm_samples), self.widths, self.radii)

    def to_dict(self) -> dict:
        return {
            "widths": list(self.widths),
            "radii_mm": list(self.radii),
            "samples": self.samples,
            "rms_mm": self.rms_mm,
        }

    @classmethod
    def from_dict(cls, payload: dict) -> "HalfWaveModel":
        widths = tuple(float(value) for value in payload["widths"])
        radii = tuple(float(value) for value in payload["radii_mm"])
        if not widths or len(widths) != len(radii):
            raise ValueError("widths and radii_mm must be non-empty and equal length")
        return cls(
            widths=widths,
            radii=radii,
            samples=int(payload.get("samples", 0)),
            rms_mm=float(payload.get("rms_mm", 0.0)),
        )


# Compass names for the eight calibration directions, CCW from +x.  The
# calibration layout (halfwave_layout.py) uses the same names.
_COMPASS = ("E", "NE", "N", "NW", "W", "SW", "S", "SE")
DIRECTION_ORDER = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")
_DIRECTION_SECTOR = {name: index for index, name in enumerate(_COMPASS)}


def direction_from_angle(angle_deg: float) -> str:
    """Nearest compass direction for a bearing in degrees, CCW from +x."""
    angle = angle_deg % 360.0
    return _COMPASS[int((angle + 22.5) // 45.0) % 8]


def direction_of(x_mm: float, y_mm: float, centre_mm: float = 0.5) -> str:
    """Nearest compass direction for a point, or ``CENTRE`` near the origin."""
    if math.hypot(x_mm, y_mm) < centre_mm:
        return "CENTRE"
    return direction_from_angle(math.degrees(math.atan2(y_mm, x_mm)))


@dataclass(frozen=True)
class WidthSample:
    """One measured half-wave width paired with the point it was struck at.

    ``tdoa_radius_mm`` is the TDOA radius the firmware reported for the same
    hit, when it is known.  It is used only to evaluate the firmware's
    min-TDOA gate; the fit itself uses the physical ``radius_mm``.
    """

    direction: str
    radius_mm: float
    width_samples: float
    tdoa_radius_mm: float | None = None


def fit_samples(samples, band_mm=None) -> "HalfWaveModel | None":
    """Fit the global monotone width -> radius model from width samples.

    Only points inside ``band_mm`` are used, so the non-monotonic near-centre
    points can be recorded and reported without corrupting the fit.  Returns
    ``None`` when there are fewer than three distinct widths.
    """
    pairs = [
        (float(sample.width_samples), float(sample.radius_mm))
        for sample in samples
        if band_mm is None
        or band_mm[0] <= float(sample.radius_mm) <= band_mm[1]
    ]
    if len({round(width, 6) for width, _radius in pairs}) < 3:
        return None
    return HalfWaveModel.fit(pairs)


def _mean(values) -> float:
    return sum(values) / len(values) if values else 0.0


def _rms(values) -> float:
    return math.sqrt(sum(value * value for value in values) / len(values)) \
        if values else 0.0


@dataclass(frozen=True)
class DirectionModelSet:
    """One width -> radius curve per compass direction.

    The centre half-wave is direction-dependent on this head: a 122 mm
    cardinal strike produces a much wider first lobe than a 120 mm diagonal
    strike.  A single global curve therefore has to compromise.  This set
    carries a model per direction and selects it from the TDOA bearing.

    ``provisional`` marks directions whose fit had fewer than three distinct
    radii inside ``band_mm`` (the cardinals in the current layout).  They are
    usable for a trial but need more radii before they are trusted.
    """

    models: dict[str, HalfWaveModel]
    fallback: HalfWaveModel | None = None
    band_mm: tuple[float, float] | None = None
    provisional: frozenset[str] = frozenset()

    def model_for_bearing(self, bearing_deg: float) -> "HalfWaveModel | None":
        return self.models.get(direction_from_angle(bearing_deg)) or self.fallback

    def radius(self, width_samples: float,
               bearing_deg: float) -> float | None:
        model = self.model_for_bearing(bearing_deg)
        return None if model is None else model.radius(width_samples)

    def radius_xy(self, width_samples: float, x_mm: float,
                  y_mm: float) -> float | None:
        return self.radius(
            width_samples, math.degrees(math.atan2(y_mm, x_mm))
        )

    def to_dict(self) -> dict:
        return {
            "band_mm": list(self.band_mm) if self.band_mm else None,
            "provisional": sorted(self.provisional),
            "models": {
                name: {
                    **model.to_dict(),
                    "provisional": name in self.provisional,
                }
                for name, model in self.models.items()
            },
            "fallback": self.fallback.to_dict() if self.fallback else None,
        }

    @classmethod
    def from_dict(cls, payload: dict) -> "DirectionModelSet":
        models = {
            str(name): HalfWaveModel.from_dict(item)
            for name, item in payload.get("models", {}).items()
        }
        fallback_payload = payload.get("fallback")
        fallback = (HalfWaveModel.from_dict(fallback_payload)
                    if fallback_payload else None)
        band = payload.get("band_mm")
        return cls(
            models=models,
            fallback=fallback,
            band_mm=tuple(band) if band else None,
            provisional=frozenset(payload.get("provisional", [])),
        )


def fit_direction_models(samples, band_mm=(80.0, 140.0),
                         fallback: str = "diagonals") -> DirectionModelSet:
    """Fit one monotone curve per direction, with a shared fallback.

    A diagonal has four radii inside ``band_mm`` (80/100/120/140), so its
    model is fitted there.  A cardinal currently has only 122 mm inside the
    band, so it uses all of its captured radii (60 + 122) and is marked
    provisional.  The fallback (diagonals by default) covers a direction with
    no model.
    """
    grouped: dict[str, list[WidthSample]] = {}
    for sample in samples:
        if sample.direction == "CENTRE":
            continue
        grouped.setdefault(sample.direction, []).append(sample)

    order = [name for name in DIRECTION_ORDER if name in grouped]
    order += sorted(name for name in grouped if name not in DIRECTION_ORDER)

    models: dict[str, HalfWaveModel] = {}
    provisional: set[str] = set()
    for name in order:
        group = grouped[name]
        in_band = [
            sample for sample in group
            if band_mm is None
            or band_mm[0] <= sample.radius_mm <= band_mm[1]
        ]
        distinct_in_band = {round(sample.radius_mm, 6) for sample in in_band}
        use = in_band if len(distinct_in_band) >= 3 else group
        if len(distinct_in_band) < 3:
            provisional.add(name)
        try:
            models[name] = HalfWaveModel.fit(
                [(sample.width_samples, sample.radius_mm) for sample in use]
            )
        except ValueError:
            continue

    if fallback == "diagonals":
        fallback_samples = [
            sample for sample in samples
            if sample.direction in ("NE", "SE", "SW", "NW")
            and (band_mm is None
                 or band_mm[0] <= sample.radius_mm <= band_mm[1])
        ]
    else:
        fallback_samples = [
            sample for sample in samples
            if band_mm is None
            or band_mm[0] <= sample.radius_mm <= band_mm[1]
        ]
    try:
        fallback_model = HalfWaveModel.fit(
            [(sample.width_samples, sample.radius_mm)
             for sample in fallback_samples]
        )
    except ValueError:
        fallback_model = None

    return DirectionModelSet(
        models=models,
        fallback=fallback_model,
        band_mm=tuple(band_mm) if band_mm else None,
        provisional=frozenset(provisional),
    )


def evaluate_direction_models(samples, model_set: DirectionModelSet,
                              band_mm=(100.0, HALF_WAVE_EDGE_MM),
                              tdoa_min_mm: float = 0.0,
                              tdoa_max_mm: float = 100.0,
                              min_half_mm: float = 100.0,
                              max_half_mm: float = HALF_WAVE_EDGE_MM) -> dict:
    """Residuals where the half-wave would be used as the TDOA fallback.

    TDOA is trusted inside ``[tdoa_min_mm, tdoa_max_mm]``; the half-wave is
    scored only outside that range.  Selection uses each sample's intended
    direction; the TDOA radius is used for the gate when it is present.
    """
    per_direction: dict[str, list[float]] = {}
    errors: list[float] = []
    for sample in samples:
        if band_mm is not None and not (
                band_mm[0] <= sample.radius_mm <= band_mm[1]):
            continue
        gate = (sample.tdoa_radius_mm
                if sample.tdoa_radius_mm is not None
                else sample.radius_mm)
        if tdoa_min_mm <= gate <= tdoa_max_mm:
            continue
        model = (model_set.models.get(sample.direction)
                 or model_set.fallback)
        if model is None:
            continue
        half = model.radius(sample.width_samples)
        if not (min_half_mm <= half <= max_half_mm):
            continue
        error = half - sample.radius_mm
        errors.append(error)
        per_direction.setdefault(sample.direction, []).append(error)

    def stats(values):
        return {
            "n": len(values),
            "bias_mm": _mean(values) if values else None,
            "rms_mm": _rms(values) if values else None,
        }

    return {
        "n": len(errors),
        "bias_mm": _mean(errors) if errors else None,
        "rms_mm": _rms(errors) if errors else None,
        "by_direction": {
            name: stats(values) for name, values in per_direction.items()
        },
    }


def render_direction_model_summary(model_set: DirectionModelSet,
                                   evaluation: dict | None = None) -> str:
    """Text summary of the per-direction models and their fallback-domain RMS."""
    lines = ["per-direction half-wave models"]
    for name in DIRECTION_ORDER:
        model = model_set.models.get(name)
        if model is None:
            continue
        prov = " prov" if name in model_set.provisional else ""
        lines.append(
            f"  {name:3s} n={model.samples:2d} bp={len(model.widths):2d} "
            f"rms={model.rms_mm:5.2f} mm "
            f"{model.widths[0]:6.1f}-{model.widths[-1]:6.1f} smp{prov}"
        )
    if evaluation is not None and evaluation.get("n"):
        lines.append(
            f"TDOA fallback: n={evaluation['n']} "
            f"bias={evaluation['bias_mm']:+.1f} mm "
            f"rms={evaluation['rms_mm']:.2f} mm"
        )
        for name in DIRECTION_ORDER:
            stats = evaluation["by_direction"].get(name)
            if stats and stats["n"]:
                lines.append(
                    f"  {name:3s} n={stats['n']:2d} "
                    f"bias={stats['bias_mm']:+5.1f} "
                    f"rms={stats['rms_mm']:5.2f}"
                )
    return "\n".join(lines)


def _c_uint16_array(name: str, values) -> list[str]:
    if not values:
        return []
    lines = [f"static const uint16_t {name}[] =", "{"]
    for start in range(0, len(values), 8):
        chunk = ", ".join(f"{int(value)}U" for value in values[start:start + 8])
        lines.append(f"  {chunk},")
    lines.append("};")
    return lines


def _model_c_values(model: HalfWaveModel):
    widths = [max(1, int(round(width * 8.0))) for width in model.widths]
    radii = [max(0, int(round(radius))) for radius in model.radii]
    return widths, radii


def render_halfwave_header(model_set: DirectionModelSet,
                           band_mm=None, tdoa_min_mm: float = 0.0,
                           tdoa_max_mm: float = 100.0,
                           source: str = "") -> str:
    """Render the firmware header for a per-direction model set.

    Widths are converted back to the Q8 sample units the firmware reports;
    radii stay integer mm.  The sector order matches ``direction_from_angle``:
    0 E, 1 NE, 2 N, 3 NW, 4 W, 5 SW, 6 S, 7 SE.
    """
    band = band_mm or model_set.band_mm or (100.0, HALF_WAVE_EDGE_MM)
    tdoa_min = 0.0 if tdoa_min_mm is None else float(tdoa_min_mm)
    tdoa_max = 100.0 if tdoa_max_mm is None else float(tdoa_max_mm)
    provenance = (source or "host/halfwave_model.json")
    provenance = provenance.replace("\n", " ").replace("*/", "* /")
    lines = [
        "/**",
        "  ******************************************************************************",
        "  * @file    halfwave_model.h",
        "  * @brief   Per-direction centre-sensor half-wave radial model.",
        "  *",
        f"  * Generated from {provenance}",
        "  * Do not edit by hand; regenerate it from the host model JSON.",
        "  *",
        "  * Sector order (CCW from +x, matching the host direction names):",
        "  *   0 E, 1 NE, 2 N, 3 NW, 4 W, 5 SW, 6 S, 7 SE.",
        "  *",
        "  * Widths are the DH v3 offset-22 Q8 samples; radii are mm.  The curve",
        "  * is selected from the TDOA bearing.  TDOA is trusted inside",
        f"  * [{tdoa_min:g}, {tdoa_max:g}] mm; outside that range the half-wave replaces",
        f"  * it when the mapped radius is inside {band[0]:g}-{band[1]:g} mm.",
        "  * Cardinals N/E/S/W are provisional (only 60/122 mm were captured).",
        "  * Set HALFWAVE_FUSION to 0 to compile the lookup and the fusion out.",
        "  ******************************************************************************",
        "  */",
        "#ifndef HALFWAVE_MODEL_H",
        "#define HALFWAVE_MODEL_H",
        "",
        "#include <stdint.h>",
        "",
        "#ifndef HALFWAVE_FUSION",
        "#define HALFWAVE_FUSION         1U",
        "#endif",
        "#define HALFWAVE_MODEL_VERSION  2U",
        f"#define HALFWAVE_BAND_MIN_MM    {int(round(band[0]))}U",
        f"#define HALFWAVE_BAND_MAX_MM    {int(round(band[1]))}U",
        f"#define HALFWAVE_TDOA_MIN_MM    {int(round(tdoa_min))}U",
        f"#define HALFWAVE_TDOA_MAX_MM    {int(round(tdoa_max))}U",
        "#define HALFWAVE_DIRECTIONS      8U",
        "",
        "#if HALFWAVE_FUSION",
        "typedef struct",
        "{",
        "  uint8_t        count;",
        "  const uint16_t *width_q8;",
        "  const uint16_t *radius_mm;",
        "} halfwave_model_t;",
        "",
    ]

    for name in _COMPASS:
        model = model_set.models.get(name)
        if model is None:
            continue
        widths, radii = _model_c_values(model)
        provisional = ", provisional" if name in model_set.provisional else ""
        lines.append(
            f"/* {name}: {model.samples} hit(s), RMS {model.rms_mm:.2f} mm"
            f"{provisional} */"
        )
        lines += _c_uint16_array(f"s_halfwave_{name}_width_q8", widths)
        lines += _c_uint16_array(f"s_halfwave_{name}_radius_mm", radii)
        lines.append("")

    fallback = model_set.fallback
    if fallback is not None:
        widths, radii = _model_c_values(fallback)
        lines.append(
            f"/* fallback: {fallback.samples} hit(s), "
            f"RMS {fallback.rms_mm:.2f} mm */"
        )
        lines += _c_uint16_array("s_halfwave_fallback_width_q8", widths)
        lines += _c_uint16_array("s_halfwave_fallback_radius_mm", radii)
        lines.append("")

    lines.append("static const halfwave_model_t "
                 "s_halfwave_models[HALFWAVE_DIRECTIONS] =")
    lines.append("{")
    for name in _COMPASS:
        index = _DIRECTION_SECTOR[name]
        model = model_set.models.get(name)
        if model is None:
            lines.append(f"  [{index}] = {{0}},")
        else:
            lines.append(
                f"  [{index}] = {{ .count = {len(model.widths)}U, "
                f".width_q8 = s_halfwave_{name}_width_q8, "
                f".radius_mm = s_halfwave_{name}_radius_mm }},"
            )
    lines.append("};")
    lines.append("")

    if fallback is not None:
        lines.append("static const halfwave_model_t s_halfwave_fallback =")
        lines.append("{")
        lines.append(f"  .count = {len(fallback.widths)}U,")
        lines.append("  .width_q8 = s_halfwave_fallback_width_q8,")
        lines.append("  .radius_mm = s_halfwave_fallback_radius_mm,")
        lines.append("};")
    else:
        lines.append("static const halfwave_model_t s_halfwave_fallback = {0};")

    lines += [
        "",
        "#endif /* HALFWAVE_FUSION */",
        "",
        "#endif /* HALFWAVE_MODEL_H */",
        "",
    ]
    return "\n".join(lines)


def write_halfwave_header(path: Path, model_set: DirectionModelSet,
                          band_mm=None, tdoa_min_mm: float = 0.0,
                          tdoa_max_mm: float = 100.0,
                          source: str = "") -> str:
    """Atomically write the generated firmware header and return its text."""
    text = render_halfwave_header(model_set, band_mm, tdoa_min_mm,
                                  tdoa_max_mm, source)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(text, encoding="utf-8")
    tmp.replace(path)
    return text


def direction_report(samples, model: "HalfWaveModel | None" = None,
                     band_mm=None, local_fit: bool = True) -> dict:
    """Per-direction and per-radius summary of the measured widths.

    The global model is one curve, so the interesting question is whether the
    same width means the same radius in every direction.  For each direction
    this reports the mean width at each radius, the global-model bias/RMS
    (all points and fit-band points only), and, when enough distinct widths
    exist, a local isotonic fit for comparison.  ``by_radius`` reports the
    width spread across directions at each radius and the radius spread that
    width spread implies under the global model.
    """
    grouped: dict[str, list[WidthSample]] = {}
    for sample in samples:
        grouped.setdefault(sample.direction, []).append(sample)

    order = [name for name in DIRECTION_ORDER if name in grouped]
    order += sorted(name for name in grouped if name not in DIRECTION_ORDER)

    directions = []
    for name in order:
        group = sorted(grouped[name],
                       key=lambda s: (s.radius_mm, s.width_samples))
        radii = sorted({round(s.radius_mm, 6) for s in group})
        mean_widths = []
        for radius in radii:
            widths = [s.width_samples for s in group
                      if abs(s.radius_mm - radius) < 1e-9]
            mean_widths.append({
                "radius_mm": radius,
                "mean_width": _mean(widths),
                "hits": len(widths),
            })

        errors = []
        band_errors = []
        if model is not None:
            for sample in group:
                error = model.radius(sample.width_samples) - sample.radius_mm
                errors.append(error)
                if (band_mm is None
                        or band_mm[0] <= sample.radius_mm <= band_mm[1]):
                    band_errors.append(error)

        local = None
        if local_fit:
            try:
                local_model = HalfWaveModel.fit(
                    [(s.width_samples, s.radius_mm) for s in group]
                )
            except ValueError:
                local_model = None
            if local_model is not None:
                local = local_model.to_dict()

        directions.append({
            "direction": name,
            "points": len(radii),
            "hits": len(group),
            "mean_widths": mean_widths,
            "bias_mm": _mean(errors) if errors else None,
            "rms_mm": _rms(errors) if errors else None,
            "band_bias_mm": _mean(band_errors) if band_errors else None,
            "band_rms_mm": _rms(band_errors) if band_errors else None,
            "local_model": local,
        })

    radii_all = sorted({round(s.radius_mm, 6) for s in samples})
    by_radius = []
    for radius in radii_all:
        group = [s for s in samples if abs(s.radius_mm - radius) < 1e-9]
        widths = [s.width_samples for s in group]
        per_direction: dict[str, list[float]] = {}
        for sample in group:
            per_direction.setdefault(sample.direction, []).append(
                sample.width_samples
            )
        implied = None
        if model is not None and widths:
            implied = abs(model.radius(max(widths))
                          - model.radius(min(widths)))
        by_radius.append({
            "radius_mm": radius,
            "hits": len(group),
            "mean_width": _mean(widths),
            "min_width": min(widths) if widths else None,
            "max_width": max(widths) if widths else None,
            "spread": (max(widths) - min(widths)) if widths else None,
            "implied_radius_spread": implied,
            "directions": {
                name: _mean(values)
                for name, values in per_direction.items()
            },
        })

    return {
        "band_mm": list(band_mm) if band_mm else None,
        "directions": directions,
        "by_radius": by_radius,
    }


def render_direction_report(report: dict) -> str:
    """Compact text table for ``direction_report`` output."""
    directions = report.get("directions", [])
    by_radius = report.get("by_radius", [])
    if not directions:
        return "no half-wave samples in this capture"

    radii = [entry["radius_mm"] for entry in by_radius]
    lines = ["mean half-wave width (samples) by direction and radius",
             f"{'dir':4s}" + "".join(f"{radius:7.0f}" for radius in radii)]
    for entry in directions:
        means = {round(item["radius_mm"], 6): item["mean_width"]
                 for item in entry["mean_widths"]}
        row = f"{entry['direction']:4s}"
        for radius in radii:
            value = means.get(round(radius, 6))
            row += "     --" if value is None else f"{value:7.1f}"
        lines.append(row)

    lines.append("")
    lines.append(f"{'dir':4s}{'radii':>6}{'hits':>5}{'bias':>8}{'rms':>7}"
                 f"{'band bias':>10}{'band rms':>9}{'local rms':>10}")
    for entry in directions:
        def fmt(value):
            return "     --" if value is None else f"{value:+7.1f}"

        local = entry.get("local_model")
        local_rms = "--" if local is None else f"{local['rms_mm']:.1f}"
        lines.append(
            f"{entry['direction']:4s}{entry['points']:6d}{entry['hits']:5d}"
            f"{fmt(entry['bias_mm'])}{fmt(entry['rms_mm'])}"
            f"{fmt(entry['band_bias_mm'])}{fmt(entry['band_rms_mm'])}"
            f"{local_rms:>10}"
        )

    lines.append("")
    lines.append(f"{'r(mm)':>5}{'n':>4}{'mean':>7}{'min':>7}{'max':>7}"
                 f"{'spread':>7}{'dR(mm)':>8}")
    for entry in by_radius:
        spread = entry["implied_radius_spread"]
        spread_txt = "--" if spread is None else f"{spread:.1f}"
        lines.append(
            f"{entry['radius_mm']:5.0f}{entry['hits']:4d}"
            f"{entry['mean_width']:7.1f}{entry['min_width']:7.1f}"
            f"{entry['max_width']:7.1f}{entry['spread']:7.1f}"
            f"{spread_txt:>8}"
        )

    band = report.get("band_mm")
    lines.append("")
    lines.append(f"fit band: {band[0]:g}-{band[1]:g} mm"
                 if band else "fit band: all points")
    lines.append("bias/rms are global-model residuals vs the intended radius; "
                 "the band columns use only the fit band.")
    return "\n".join(lines)


def write_model_json(path: Path, model: "HalfWaveModel", samples,
                     band_mm=None, min_tdoa_mm: float | None = None,
                     source: str = "", fusion: str | None = None,
                     direction_models: DirectionModelSet | None = None,
                     tdoa_min_mm: float | None = None,
                     tdoa_max_mm: float | None = None) -> dict:
    """Write the model JSON consumed by ``hit_view.py`` and the firmware.

    Besides the raw breakpoints this stores the fit band, the TDOA trust
    range, the fusion rule, a provenance string and the per-direction report.
    A ``direction_models`` set is stored under ``direction_models`` with its
    own fallback-domain evaluation.  Existing metadata (for example
    ``provisional``) is preserved when the file is rewritten.
    """
    tdoa_min = (tdoa_min_mm if tdoa_min_mm is not None
                else (min_tdoa_mm if min_tdoa_mm is not None else 0.0))
    tdoa_max = 100.0 if tdoa_max_mm is None else float(tdoa_max_mm)
    report = direction_report(samples, model, band_mm)
    existing: dict = {}
    try:
        if path.is_file():
            existing = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        existing = {}

    payload = dict(existing)
    payload.update(model.to_dict())
    payload["band_mm"] = list(band_mm) if band_mm else None
    payload["tdoa_min_mm"] = float(tdoa_min)
    payload["tdoa_max_mm"] = tdoa_max
    payload["min_tdoa_mm"] = float(tdoa_min)   # legacy key
    payload["fusion"] = fusion or (
        "per_direction_outside_tdoa" if direction_models is not None
        else "max_tdoa_halfwave"
    )
    payload["source"] = source or (
        f"halfwave calibration, {model.samples} hits, "
        f"RMS {model.rms_mm:.1f} mm"
    )
    payload["directions"] = report["directions"]
    payload["by_radius"] = report["by_radius"]
    if direction_models is not None:
        payload["direction_models"] = direction_models.to_dict()
        payload["direction_evaluation"] = evaluate_direction_models(
            samples, direction_models,
            band_mm or (80.0, 140.0),
            tdoa_min_mm=tdoa_min,
            tdoa_max_mm=tdoa_max,
        )

    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    tmp.replace(path)
    return report


def width_from_frame(frame) -> float | None:
    """Firmware-measured first half-wave, in full-rate samples, or ``None``.

    The v3 event carries the width at offset 22 in 1/8-sample units, so this is
    the authoritative value and needs no waveform tail.  ``0`` means the
    firmware did not measure it: the centre channel did not fire, or the onset
    or the half-wave touched an ADC rail (a hard centre strike).
    """
    q8 = frame.half_wave_q8
    if q8 == 0:
        return None
    return q8 / HALF_WAVE_SCALE


def radius_from_frame(frame, model: HalfWaveModel) -> float | None:
    """Radial estimate from a hit frame's centre channel, or ``None``.

    Prefers the firmware width (``frame.half_wave_q8``), which is available in
    the compact 54-byte event.  Older recordings have no measured width, so the
    decimated debug tail is used as a fallback; its width is measured in tail
    samples and scaled back to full-rate units.  Returns ``None`` when neither
    source can produce a width.
    """
    width = width_from_frame(frame)
    if width is not None:
        return model.radius(width)

    samples = frame.samples
    if samples is None or len(samples) <= CENTRE_CHANNEL:
        return None
    if len(frame.onset) <= CENTRE_CHANNEL:
        return None

    onset = frame.onset[CENTRE_CHANNEL]
    if onset is None or onset == 0xFFFF:
        return None

    decim = frame.decim if frame.decim > 0 else 1
    tail_width = half_wave_width(samples[CENTRE_CHANNEL], onset / decim)
    if tail_width is None:
        return None
    return model.radius(tail_width * decim)


def load_pairs(path: Path) -> list[tuple[float, float]]:
    """(width_samples, radius_mm) pairs from a JSON array of [width, radius]."""
    payload = json.loads(path.read_text(encoding="utf-8"))
    raw = payload["pairs"] if isinstance(payload, dict) else payload
    return [(float(pair[0]), float(pair[1])) for pair in raw]


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Fit and apply a centre-sensor half-wave radial model"
    )
    parser.add_argument("--calib", default=str(DEFAULT_CALIB),
                        help="sensor map, for the default radius (default calib.json)")
    parser.add_argument("--pairs", default=str(DEFAULT_PAIRS), metavar="FILE",
                        help="JSON [[width_samples, radius_mm], ...] calibration "
                             "(default halfwave_pairs.json)")
    parser.add_argument("--width", type=float, metavar="SAMPLES",
                        help="look up the radius for one half-wave width")
    parser.add_argument("--model-in", metavar="FILE",
                        help="model JSON with direction_models, used to generate "
                             "the firmware header")
    parser.add_argument("--header-out", metavar="FILE",
                        help="write the C header from --model-in")
    parser.add_argument("--header-source", metavar="TEXT",
                        help="provenance comment for the generated header")
    parser.add_argument("--min-tdoa", type=float, metavar="MM",
                        help="lower trusted TDOA radius for the generated "
                             "header (default: the model's tdoa_min_mm, else 0)")
    parser.add_argument("--max-tdoa", type=float, metavar="MM",
                        help="upper trusted TDOA radius for the generated "
                             "header (default: the model's tdoa_max_mm, else 100)")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    if args.model_in:
        if not args.header_out:
            sys.exit("--model-in requires --header-out")
        payload = json.loads(Path(args.model_in).read_text(encoding="utf-8"))
        if not isinstance(payload, dict) or "direction_models" not in payload:
            sys.exit(f"{args.model_in}: no direction_models; refit the layout first")
        model_set = DirectionModelSet.from_dict(payload["direction_models"])
        band = tuple(payload.get("band_mm") or (80.0, 140.0))
        min_tdoa = (args.min_tdoa if args.min_tdoa is not None
                    else float(payload.get("tdoa_min_mm") or 0.0))
        max_tdoa = (args.max_tdoa if args.max_tdoa is not None
                    else float(payload.get("tdoa_max_mm") or 100.0))
        source = args.header_source or (
            f"{Path(args.model_in).name}: {payload.get('source', '')}"
        )
        write_halfwave_header(Path(args.header_out), model_set, band,
                              min_tdoa, max_tdoa, source)
        print(f"header from {args.model_in}: {len(model_set.models)} "
              f"direction model(s) -> {args.header_out}")
        return 0
    if args.header_out:
        sys.exit("--header-out needs --model-in")

    pairs_path = Path(args.pairs)
    if not pairs_path.exists():
        sys.exit(f"{pairs_path} not found; collect width/radius pairs first")

    try:
        model = HalfWaveModel.fit(load_pairs(pairs_path))
    except (KeyError, ValueError, TypeError) as error:
        sys.exit(f"{pairs_path}: {error}")

    print(f"model from {model.samples} pairs, RMS residual {model.rms_mm:.2f} mm")
    print("  width(samples)   radius(mm)")
    for width, radius in zip(model.widths, model.radii):
        print(f"  {width:14.2f}   {radius:10.2f}")

    if args.width is not None:
        print(f"\nwidth {args.width:g} samples -> radius "
              f"{model.radius(args.width):.2f} mm")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
