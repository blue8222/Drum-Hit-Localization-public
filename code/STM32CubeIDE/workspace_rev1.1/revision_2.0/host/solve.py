"""Hyperbolic position fix - host reference implementation.

Mirrors `Core/Src/tdoa_solve.c` so the on-chip solver can be checked against
something that runs where you can see it.  Same algorithm, same constants, same
failure rules:

  * Gauss-Newton on the three (or more) hyperbola differences
  * initial guess at the array centre, retry from the reference sensor
  * 2x2 normal equations with a Levenberg damping term if the geometry is
    degenerate
  * step clamped, converged below 0.25 mm, RMS residual as the trust signal

Usage:
    py host\\solve.py --tdoa 0,120,240,120
    py host\\solve.py --calib host\\calib.json --tdoa 0,0,0,0
    py host\\solve.py --from-point 60,20

`--tdoa` takes extra path length per channel in mm, relative to the earliest
channel (which must be 0).  `--from-point` generates those numbers from a
position, which is how the tests exercise the solver.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

from protocol import CHANNELS as BUF_CH

DEFAULT_SPEED_MM_S = 69000.0

GATE_MM = 15.0
STEP_CLAMP_MM = 40.0
ITERATIONS = 12
CONVERGED_MM = 0.25
DEGENERATE_DET = 1e-3
BOX_MM = 500.0

ZONE_WIDTH_MM = 12.0
ZONE_COUNT = 12

# Multi-start seeding for solve_all() when no disc radius is supplied.
SEED_RADIUS_MM = 125.0
SEED_ANGLES_DEG = tuple(range(0, 360, 45))
SEED_DEDUPE_MM = 1.0


@dataclass(frozen=True)
class Fix:
    x_mm: float
    y_mm: float
    radius_mm: float
    residual_mm: float
    iterations: int
    valid: bool

    @property
    def zone(self) -> int | None:
        return zone_of(self.radius_mm) if self.valid else None


def zone_of(radius_mm: float) -> int:
    ring = int(radius_mm / ZONE_WIDTH_MM + 0.5)
    return max(0, min(ZONE_COUNT - 1, ring))


def _residuals(points, dist_mm, x, y, ref):
    """r_i = |p - s_i| - |p - s_ref| - (d_i - d_ref), plus usable terms.

    `dist_mm` arrives in whatever datum the caller used; subtracting
    `dist_mm[ref]` makes the reference channel the zero datum before the
    hyperbola difference is formed.
    """
    rx = x - points[ref][0]
    ry = y - points[ref][1]
    d_ref = math.hypot(rx, ry)
    datum = dist_mm[ref]
    rows = []

    for i, (sx, sy) in enumerate(points):
        if i == ref:
            continue
        dist_i = dist_mm[i] - datum
        if math.isnan(dist_i) or dist_i < -1e-3:
            continue
        dx = x - sx
        dy = y - sy
        d_i = math.hypot(dx, dy)
        rows.append((dx, dy, d_i, rx, ry, d_ref, d_i - d_ref - dist_i))

    return rows


def _step(rows):
    """Solve the 2x2 normal equations; returns (dx, dy, degenerate)."""
    a11 = a12 = a22 = b1 = b2 = 0.0

    for dx, dy, d_i, rx, ry, d_ref, r in rows:
        if d_i < 1e-3 or d_ref < 1e-3:
            continue
        jx = dx / d_i - rx / d_ref
        jy = dy / d_i - ry / d_ref
        a11 += jx * jx
        a12 += jx * jy
        a22 += jy * jy
        b1 -= jx * r
        b2 -= jy * r

    det = a11 * a22 - a12 * a12
    if abs(det) < DEGENERATE_DET:
        # Collinear or symmetric geometry: damp and try once more.
        a11 += 1e-2
        a22 += 1e-2
        det = a11 * a22 - a12 * a12
        if abs(det) < DEGENERATE_DET:
            return 0.0, 0.0, True

    return (b1 * a22 - b2 * a12) / det, (a11 * b2 - a12 * b1) / det, False


def _attempt(points, dist_mm, ref, start) -> Fix:
    x, y = start
    used = 0
    converged = False

    for _ in range(ITERATIONS):
        rows = _residuals(points, dist_mm, x, y, ref)
        if not rows:
            return Fix(0.0, 0.0, 0.0, float("inf"), 0, False)

        dx, dy, degenerate = _step(rows)
        used += 1
        if degenerate:
            break

        norm = math.hypot(dx, dy)
        if norm > STEP_CLAMP_MM:
            dx *= STEP_CLAMP_MM / norm
            dy *= STEP_CLAMP_MM / norm
            norm = STEP_CLAMP_MM

        x += dx
        y += dy

        if norm < CONVERGED_MM:
            converged = True
            break

    rows = _residuals(points, dist_mm, x, y, ref)
    residual = math.sqrt(sum(r[6] ** 2 for r in rows) / len(rows)) if rows else float("inf")
    radius = math.hypot(x, y)

    valid = (
        converged
        and residual <= GATE_MM
        and abs(x) <= BOX_MM
        and abs(y) <= BOX_MM
    )
    return Fix(x, y, radius, residual, used, valid)


def solve(points, dist_mm, ref: int = 0) -> Fix:
    """Least squares strike position from per-sensor extra path lengths (mm)."""
    n = len(points)
    if n < 3 or n != len(dist_mm) or not 0 <= ref < n:
        return Fix(0.0, 0.0, 0.0, float("inf"), 0, False)

    first = _attempt(points, dist_mm, ref, (0.0, 0.0))
    if first.valid:
        return first

    retry = _attempt(points, dist_mm, ref, points[ref])
    return retry if retry.residual_mm < first.residual_mm else first


def _seed_points(points, ref: int, radius_max_mm: float | None) -> list[tuple[float, float]]:
    """Multi-start seed set: centre, ref/centroid midpoint, three seed rings.

    The outermost ring sits at 2x the plausible radius on purpose: the ghost
    branch of a strike outside the sensor hull lives well beyond the head, and
    a seed set that stops at the head radius never enters its basin, so the
    ghost goes undiscovered instead of being rejected.
    """
    radius = SEED_RADIUS_MM if radius_max_mm is None else radius_max_mm
    cx = sum(point[0] for point in points) / len(points)
    cy = sum(point[1] for point in points) / len(points)

    seeds = [
        (0.0, 0.0),
        ((points[ref][0] + cx) / 2.0, (points[ref][1] + cy) / 2.0),
    ]
    for scale in (0.5, 1.0, 2.0):
        for angle_deg in SEED_ANGLES_DEG:
            angle = math.radians(angle_deg)
            seeds.append(
                (scale * radius * math.cos(angle), scale * radius * math.sin(angle))
            )
    return seeds


def _dedupe_seeds(seeds) -> list[tuple[float, float]]:
    """Drop seeds closer than SEED_DEDUPE_MM to an already-kept seed."""
    kept: list[tuple[float, float]] = []
    for seed in seeds:
        x, y = float(seed[0]), float(seed[1])
        if all(math.hypot(x - kx, y - ky) >= SEED_DEDUPE_MM for kx, ky in kept):
            kept.append((x, y))
    return kept


def solve_all(points, dist_mm, ref: int = 0, *, radius_max_mm: float | None = None,
              cluster_mm: float = 6.0,
              seeds=None) -> list[Fix]:
    """Every distinct converged fix, best residual first.

    TDOA returns more than one geometric solution when the strike is outside
    the sensor hull, and a single-start Gauss-Newton run may land on the ghost.
    This runs `_attempt` from a deterministic seed set - the array centre, the
    midpoint between the reference sensor and the centroid, and eight points on
    each of two rings at 0.5R and 1.0R - then keeps the converged, physically
    plausible fixes and collapses positions within `cluster_mm` to their lowest
    residual.

    `seeds` replaces the generated ring set when given; the array centre is
    always included.  `radius_max_mm` drops candidates outside the disc.
    """
    n = len(points)
    if n < 3 or n != len(dist_mm) or not 0 <= ref < n:
        return []

    if seeds is None:
        seed_list = _seed_points(points, ref, radius_max_mm)
    else:
        seed_list = [(0.0, 0.0)] + [(float(s[0]), float(s[1])) for s in seeds]

    candidates = []
    for seed in _dedupe_seeds(seed_list):
        fix = _attempt(points, dist_mm, ref, seed)
        if not fix.valid:
            continue
        if radius_max_mm is not None and fix.radius_mm > radius_max_mm:
            continue
        candidates.append(fix)

    clusters: list[Fix] = []
    for fix in sorted(candidates, key=lambda f: f.residual_mm):
        if all(
            math.hypot(fix.x_mm - kept.x_mm, fix.y_mm - kept.y_mm) > cluster_mm
            for kept in clusters
        ):
            clusters.append(fix)
    return clusters


def solve_robust(points, dist_mm, ref: int = 0, *, radius_max_mm: float | None = None,
                 radial_prior_mm: float | None = None,
                 prior_sigma_mm: float | None = None,
                 ambiguity_mm: float = 6.0,
                 cluster_mm: float = 6.0) -> tuple[Fix, bool]:
    """Pick one fix from solve_all(), and report whether a rival branch exists.

    Without a radial prior the lowest residual wins.  With `radial_prior_mm` the
    candidates whose radius is within `prior_sigma_mm` of the prior are
    preferred, lowest |delta radius| then lowest residual; if none is inside the
    window, every candidate is ranked that way instead.

    The second return value is True when a different cluster - a position more
    than `cluster_mm` away from the chosen fix - has a residual within
    `ambiguity_mm` of the chosen fix, i.e. the geometry does not decide the
    branch by itself.
    """
    candidates = solve_all(
        points, dist_mm, ref, radius_max_mm=radius_max_mm, cluster_mm=cluster_mm
    )
    if not candidates:
        return Fix(0.0, 0.0, 0.0, 0.0, 0, False), False

    if radial_prior_mm is None:
        best = candidates[0]
    else:
        if prior_sigma_mm is not None:
            window = [
                fix for fix in candidates
                if abs(fix.radius_mm - radial_prior_mm) <= prior_sigma_mm
            ]
        else:
            window = []
        pool = window if window else candidates
        best = min(
            pool,
            key=lambda fix: (abs(fix.radius_mm - radial_prior_mm),
                             fix.residual_mm),
        )

    ambiguous = any(
        math.hypot(fix.x_mm - best.x_mm, fix.y_mm - best.y_mm) > cluster_mm
        and fix.residual_mm <= best.residual_mm + ambiguity_mm
        for fix in candidates
    )
    return best, ambiguous


def nearest_sensor(points, x: float, y: float) -> int:
    """Channel whose sensor the strike is closest to - the first to arrive."""
    return min(
        range(len(points)),
        key=lambda i: math.hypot(x - points[i][0], y - points[i][1]),
    )


def distances_from_point(points, x: float, y: float, ref: int = 0) -> list[float]:
    """Extra path length per sensor for a strike at (x, y).

    The result satisfies distances[ref] == 0; pass the same `ref` to solve().
    """
    d_ref = math.hypot(x - points[ref][0], y - points[ref][1])
    return [
        math.hypot(x - sx, y - sy) - d_ref
        for sx, sy in points
    ]


def path_lengths(points, x: float, y: float) -> tuple[list[float], int]:
    """Distances for a strike at (x, y), referenced to the nearest sensor."""
    ref = nearest_sensor(points, x, y)
    return distances_from_point(points, x, y, ref), ref


def load_calibration(path: Path) -> tuple[list[tuple[float, float]], float]:
    """(channel ordered sensor positions, radius) from host/calib.json."""
    payload = json.loads(path.read_text(encoding="utf-8"))
    channels = sorted(payload["sensors"], key=lambda s: s["channel"])
    points = [(float(s["x_mm"]), float(s["y_mm"])) for s in channels]

    if len(points) < 3:
        sys.exit(f"{path}: need at least 3 sensors, found {len(points)}")
    return points, float(payload.get("radius_mm", 0.0))


def load_timing(path: Path) -> tuple[float, tuple[float, ...]]:
    """(wave speed mm/s, per-channel onset offsets) from host/calib.json.

    The offsets have BUF_CH entries: the four TDOA channels then the auxiliary
    channel.  A missing or malformed timing block falls back to the
    compile-time defaults: 69000 mm/s and all offsets zero.
    """
    defaults = (0.0,) * BUF_CH
    payload = json.loads(path.read_text(encoding="utf-8"))
    block = payload.get("timing")
    if not isinstance(block, dict):
        return DEFAULT_SPEED_MM_S, defaults

    try:
        speed = float(block.get("speed_mm_s", DEFAULT_SPEED_MM_S))
    except (TypeError, ValueError):
        speed = DEFAULT_SPEED_MM_S

    raw = block.get("onset_offset_samples")
    if not isinstance(raw, list) or not raw:
        return speed, defaults
    try:
        offsets = [float(value) for value in raw]
    except (TypeError, ValueError):
        return speed, defaults

    offsets = offsets[:BUF_CH]
    offsets.extend([0.0] * (BUF_CH - len(offsets)))
    return speed, tuple(offsets)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Hyperbolic position fix from per-channel path lengths"
    )
    parser.add_argument("--calib", default="calib.json",
                        help="sensor map (default calib.json)")
    parser.add_argument("--tdoa", metavar="MM",
                        help="extra path length per channel, mm, earliest = 0")
    parser.add_argument("--from-point", metavar="X,Y",
                        help="generate distances for a known strike position; "
                             "use the = form for negative coordinates, e.g. "
                             "--from-point=-100,-40")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)

    calib = Path(args.calib)
    if not calib.exists():
        sys.exit(f"{calib} not found; run map_sensors.py --solve first")
    points, _ = load_calibration(calib)

    if args.from_point:
        try:
            px, py = (float(v) for v in args.from_point.split(","))
        except ValueError:
            sys.exit("--from-point needs X,Y in mm")
        dist, ref = path_lengths(points, px, py)
        print(f"strike at ({px:g}, {py:g}) mm -> distances " +
              ", ".join(f"{d:.1f}" for d in dist) + f" (ref channel {ref})")
    elif args.tdoa:
        try:
            dist = [float(v) for v in args.tdoa.split(",")]
        except ValueError:
            sys.exit("--tdoa needs comma separated mm values")
        if len(dist) != len(points):
            sys.exit(f"--tdoa needs {len(points)} values, got {len(dist)}")
        # Distances are given relative to the earliest channel; that channel is
        # the one with zero extra path length.
        ref = dist.index(min(dist))
        if abs(dist[ref]) > 1e-6:
            sys.exit("--tdoa must be relative to the earliest channel (0 mm)")
    else:
        sys.exit("give --tdoa or --from-point")

    fix = solve(points, dist, ref)

    print(f"ref channel {ref}")
    print(f"x {fix.x_mm:8.2f} mm   y {fix.y_mm:8.2f} mm   r {fix.radius_mm:7.2f} mm")
    print(f"zone {fix.zone}   residual {fix.residual_mm:6.2f} mm   "
          f"iterations {fix.iterations}   valid {fix.valid}")
    return 0 if fix.valid else 1


if __name__ == "__main__":
    raise SystemExit(main())
