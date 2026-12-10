/**
  ******************************************************************************
  * @file    tdoa.h
  * @brief   Hyperbolic position fix from per-channel arrival times.
  *
  * The four TDOA ADCs (plus the auxiliary input) sample on the same TIM3 edge,
  * so a hit reaches channel i after a delay that maps directly to extra path
  * length:
  *
  *   d_i = |p - s_i| - |p - s_ref|
  *
  * Given d_i for three or more sensors, p is the least squares solution of
  * that system.  Two unknowns (x, y) and up to four useful differences when
  * the centre sensor is included, so the fit also yields a residual that says
  * whether the fix can be trusted at all.
  *
  * Pure geometry: no HAL, no buffer, no USB.  Callable from the main loop.
  ******************************************************************************
  */
#ifndef TDOA_H
#define TDOA_H

#include <stdbool.h>
#include <stdint.h>

#define TDOA_MAX_SENSORS   5U   /* four perimeter channels + centre sensor */

typedef struct
{
  float x_mm;
  float y_mm;
} tdoa_point_t;

typedef struct
{
  float   residual_gate_mm;   /* RMS residual above this -> untrusted         */
  float   step_clamp_mm;      /* largest Gauss-Newton step per iteration      */
  uint8_t iterations;         /* hard cap on iterations                       */
} tdoa_config_t;

typedef struct
{
  float   x_mm;
  float   y_mm;
  float   radius_mm;          /* distance from the array centre               */
  float   residual_mm;        /* RMS hyperbola residual                       */
  uint8_t iterations;         /* iterations actually used                     */
  bool    valid;              /* converged and residual within the gate       */
} tdoa_fix_t;

#define TDOA_CONFIG_DEFAULT { 15.0f, 40.0f, 12U }

/**
  * @brief  Solve for the strike position.
  * @param  sensors  n sensor positions, index = channel
  * @param  n        3..TDOA_MAX_SENSORS sensors; two unknowns need three
  *                  sensors, so fewer arguments are rejected
  * @param  ref      index into @p sensors whose path is the reference
  * @param  dist_mm  extra path length per sensor, in mm.  dist_mm[ref] is the
  *                  datum and is subtracted from every term, so it does not
  *                  have to be exactly 0; a NaN there fails the solve.  NaN and
  *                  values below -0.001 mm on any other channel are ignored.
  *                  Pass the earliest arrival as @p ref so that no shifted term
  *                  lands below zero and every constraint is used; passing a
  *                  later channel is still geometrically correct, it just drops
  *                  the channels that precede it.
  * @param  cfg      tuning; NULL uses TDOA_CONFIG_DEFAULT
  * @param  out      result, always written
  * @retval true when out->valid is set
  *
  * Note that with n == 3 the system is exactly determined (two residuals, two
  * unknowns), so residual_mm is ~0 by construction and the residual gate
  * cannot detect a bad onset.  The gate only discriminates for n >= 4.
  */
bool tdoa_solve(const tdoa_point_t *sensors, uint8_t n, uint8_t ref,
                const float *dist_mm, const tdoa_config_t *cfg,
                tdoa_fix_t *out);

#endif /* TDOA_H */
