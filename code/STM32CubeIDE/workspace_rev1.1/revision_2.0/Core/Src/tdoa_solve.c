/**
  ******************************************************************************
  * @file    tdoa_solve.c
  * @brief   Gauss-Newton hyperbolic position fix.  See tdoa.h.
  *
  * Minimises the squared extra-path residuals
  *
  *   S(p) = sum_i ( |p - s_i| - |p - s_ref| - d_i )^2
  *
  * over p = (x, y), starting from the array centre.  The residual is geometry,
  * not timing: if the sensor positions and the measured path lengths are
  * consistent, S(p) has its minimum at the strike; if they are not, the fit is
  * untrusted and the caller is told so through tdoa_fix_t::valid.  A second run
  * from halfway to the reference sensor is attempted when the first one fails.
  *
  * Everything is float -- the target is a Cortex-M4F and the loop runs at most
  * a handful of iterations, so double precision buys nothing.  No static
  * mutable state, no allocation, no HAL: safe to call from any context that
  * does not already own the ADC buffers.
  ******************************************************************************
  */

#include "tdoa.h"

#include <math.h>

/* ------------------------------------------------------------ constants -- */

#define TDOA_NEAR_MM        1.0e-3f  /* closer than this the bearing is undefined */
#define TDOA_DET_MIN        1.0e-3f  /* |det A| below this: degenerate geometry   */
#define TDOA_DAMP_MM2       1.0e-2f  /* Levenberg damping on A's diagonal         */
#define TDOA_CONVERGED_MM   0.25f    /* step shorter than this ends the iteration */
#define TDOA_BOX_MM         500.0f   /* sane |x| and |y| bound for a valid fix    */
#define TDOA_DIST_MIN_MM    (-1.0e-3f) /* distances below this are not real       */

/* -------------------------------------------------------------- types ---- */

/* Accumulated normal equations at one trial point. */
typedef struct
{
  float   a00;
  float   a01;
  float   a11;
  float   b0;
  float   b1;
  float   rms_mm;      /* RMS residual over the terms that were used           */
  uint8_t used;        /* number of terms that contributed; 0 -> no geometry   */
} tdoa_normal_t;

/* -------------------------------------------------------------- helpers -- */

/**
  * @brief  Build A = sum J_i J_i^T and b = -sum J_i r_i at @p p.
  * @param  sensors  sensor positions, index = channel
  * @param  n        number of entries in @p sensors
  * @param  ref      index of the reference sensor
  * @param  dist_mm  extra path length per sensor
  * @param  dref     dist_mm[ref], subtracted so the reference is the datum
  * @param  px       trial x, in mm
  * @param  py       trial y, in mm
  * @retval accumulated normal equations; @c used is 0 when no term is usable
  *
  * Terms for i == ref are identically zero and are skipped, as are sensors
  * whose normalised distance is NaN or below -0.001 mm (a hit cannot arrive
  * early).  The reference's own distance is subtracted from every term, so the
  * caller does not have to guarantee dist_mm[ref] == 0 exactly.
  * If a sensor or the reference lies within 1e-3 mm of p, the direction is
  * undefined and that row is left at zero rather than dividing by ~0; the
  * residual of the term is still counted.
  */
__attribute__((optimize("O2")))
static tdoa_normal_t tdoa_normal(const tdoa_point_t *sensors, uint8_t n,
                                 uint8_t ref, const float *dist_mm, float dref,
                                 float px, float py)
{
  tdoa_normal_t acc;
  const float rx = px - sensors[ref].x_mm;
  const float ry = py - sensors[ref].y_mm;
  const float ref_dist = sqrtf(rx * rx + ry * ry);
  float sum_sq = 0.0f;
  uint8_t i;

  acc.a00 = 0.0f;
  acc.a01 = 0.0f;
  acc.a11 = 0.0f;
  acc.b0 = 0.0f;
  acc.b1 = 0.0f;
  acc.rms_mm = 0.0f;
  acc.used = 0U;

  for (i = 0U; i < n; ++i)
  {
    const float d = dist_mm[i] - dref;
    float vx;
    float vy;
    float dist;
    float r;
    float jx;
    float jy;

    if (i == ref)
    {
      continue;
    }
    if (isnan(d) || (d < TDOA_DIST_MIN_MM))
    {
      continue;
    }

    vx = px - sensors[i].x_mm;
    vy = py - sensors[i].y_mm;
    dist = sqrtf(vx * vx + vy * vy);
    r = dist - ref_dist - d;

    sum_sq += r * r;
    acc.used++;

    if ((dist < TDOA_NEAR_MM) || (ref_dist < TDOA_NEAR_MM))
    {
      continue;
    }

    jx = vx / dist - rx / ref_dist;
    jy = vy / dist - ry / ref_dist;

    acc.a00 += jx * jx;
    acc.a01 += jx * jy;
    acc.a11 += jy * jy;
    acc.b0 -= jx * r;
    acc.b1 -= jy * r;
  }

  if (acc.used > 0U)
  {
    acc.rms_mm = sqrtf(sum_sq / (float)acc.used);
  }

  return acc;
}

/**
  * @brief  Mean of all sensor positions.
  * @param  sensors  sensor positions, index = channel
  * @param  n        number of entries in @p sensors, at least 1
  * @retval array centroid, in mm
  */
__attribute__((optimize("O2")))
static tdoa_point_t tdoa_centroid(const tdoa_point_t *sensors, uint8_t n)
{
  tdoa_point_t c;
  float sx = 0.0f;
  float sy = 0.0f;
  uint8_t i;

  for (i = 0U; i < n; ++i)
  {
    sx += sensors[i].x_mm;
    sy += sensors[i].y_mm;
  }

  c.x_mm = sx / (float)n;
  c.y_mm = sy / (float)n;

  return c;
}

/**
  * @brief  One Gauss-Newton run from a fixed start point.
  * @param  sensors  sensor positions, index = channel
  * @param  n        number of entries in @p sensors
  * @param  ref      index of the reference sensor
  * @param  dist_mm  extra path length per sensor
  * @param  cfg      tuning, never NULL
  * @param  x0       start x, in mm
  * @param  y0       start y, in mm
  * @param  out      result, always fully written
  */
__attribute__((optimize("O2")))
static void tdoa_attempt(const tdoa_point_t *sensors, uint8_t n, uint8_t ref,
                         const float *dist_mm, const tdoa_config_t *cfg,
                         float x0, float y0, tdoa_fix_t *out)
{
  tdoa_normal_t eq;
  float px = x0;
  float py = y0;
  float residual;
  float clamp_mm = cfg->step_clamp_mm;
  const float dref = dist_mm[ref];
  uint8_t iters = 0U;
  bool converged = false;
  bool ok = true;

  if (clamp_mm < 0.0f)
  {
    clamp_mm = 0.0f;
  }

  while (iters < cfg->iterations)
  {
    float det;
    float dx;
    float dy;
    float step;

    eq = tdoa_normal(sensors, n, ref, dist_mm, dref, px, py);
    if (eq.used == 0U)
    {
      ok = false;
      break;
    }

    iters++;   /* the iteration runs even if the geometry then turns out bad */

    det = eq.a00 * eq.a11 - eq.a01 * eq.a01;
    if (fabsf(det) < TDOA_DET_MIN)
    {
      /* Flat or singular geometry: damp the diagonal once and try again. */
      det = (eq.a00 + TDOA_DAMP_MM2) * (eq.a11 + TDOA_DAMP_MM2)
            - eq.a01 * eq.a01;
      if (fabsf(det) < TDOA_DET_MIN)
      {
        ok = false;
        break;
      }
      eq.a00 += TDOA_DAMP_MM2;
      eq.a11 += TDOA_DAMP_MM2;
    }

    dx = (eq.a11 * eq.b0 - eq.a01 * eq.b1) / det;
    dy = (eq.a00 * eq.b1 - eq.a01 * eq.b0) / det;

    step = hypotf(dx, dy);
    if ((step > clamp_mm) && (step > 0.0f))
    {
      const float scale = clamp_mm / step;

      dx *= scale;
      dy *= scale;
      step = clamp_mm;
    }

    px += dx;
    py += dy;

    if (step < TDOA_CONVERGED_MM)
    {
      converged = true;
      break;
    }
  }

  /* Residual at the accepted point, not the one that produced the last step:
     the step has moved the estimate since that residual was evaluated. */
  eq = tdoa_normal(sensors, n, ref, dist_mm, dref, px, py);
  if (eq.used == 0U)
  {
    /* No usable term (e.g. the start coincides with the reference sensor).
       Do not report 0.0: the second start would lose the comparison and a
       recoverable geometry would look like a failure.  The host twin uses
       infinity here. */
    ok = false;
    residual = 1.0e30f;
  }
  else
  {
    residual = eq.rms_mm;
  }

  out->x_mm = px;
  out->y_mm = py;
  out->radius_mm = hypotf(px, py);
  out->residual_mm = residual;
  out->iterations = iters;
  out->valid = ok && converged
               && (residual <= cfg->residual_gate_mm)
               && (fabsf(px) <= TDOA_BOX_MM)
               && (fabsf(py) <= TDOA_BOX_MM);
}

/* ----------------------------------------------------------- public API -- */

/**
  * @brief  Solve for the strike position.
  *
  * Runs from the array centre first.  If that fix is not valid, one retry from
  * the midpoint between the reference sensor and the array centroid; the
  * lower-residual result is kept.  Every output field is written on every path
  * that has a writable @p out.
  *
  * @param  sensors  n sensor positions, index = channel
  * @param  n        sensor count, 3..TDOA_MAX_SENSORS
  * @param  ref      index into @p sensors whose path is the reference
  * @param  dist_mm  extra path length per sensor, in mm; NaN and values below
  *                  -0.001 mm are ignored
  * @param  cfg      tuning; NULL uses TDOA_CONFIG_DEFAULT
  * @param  out      result, written even when the solve fails
  * @retval true when out->valid is set
  */
__attribute__((optimize("O2")))
bool tdoa_solve(const tdoa_point_t *sensors, uint8_t n, uint8_t ref,
                const float *dist_mm, const tdoa_config_t *cfg,
                tdoa_fix_t *out)
{
  static const tdoa_config_t s_default_cfg = TDOA_CONFIG_DEFAULT;
  tdoa_fix_t best;
  tdoa_fix_t retry;

  if (out == NULL)
  {
    return false;
  }

  out->x_mm = 0.0f;
  out->y_mm = 0.0f;
  out->radius_mm = 0.0f;
  out->residual_mm = 0.0f;
  out->iterations = 0U;
  out->valid = false;

  if ((sensors == NULL) || (dist_mm == NULL) || (n < 3U)
      || (n > TDOA_MAX_SENSORS) || (ref >= n))
  {
    return false;
  }

  /* A NaN reference distance would poison every term; fail closed. */
  if (isnan(dist_mm[ref]))
  {
    return false;
  }

  if (cfg == NULL)
  {
    cfg = &s_default_cfg;
  }

  tdoa_attempt(sensors, n, ref, dist_mm, cfg, 0.0f, 0.0f, &best);

  if (!best.valid)
  {
    const tdoa_point_t centroid = tdoa_centroid(sensors, n);

    /* Halfway between the reference sensor and the array centre: a different
       basin from the (0,0) start, and away from every sensor unless the whole
       array collapses to a point, so the Jacobian rows survive the near
       coincidence guard that would zero them at sensors[ref] itself. */
    tdoa_attempt(sensors, n, ref, dist_mm, cfg,
                 0.5f * (sensors[ref].x_mm + centroid.x_mm),
                 0.5f * (sensors[ref].y_mm + centroid.y_mm), &retry);

    /* Keep the better (lower residual) of the two, as the host twin does. */
    if (retry.residual_mm < best.residual_mm)
    {
      best = retry;
    }
  }

  *out = best;

  return out->valid;
}
