/**
  ******************************************************************************
  * @file    tdoa.h
  * @brief   Hyperbolic position fix from per-channel arrival times.
  *
  * The four ADCs sample on the same TIM3 edge, so a hit reaches channel i after
  * a delay that maps directly to extra path length:
  *
  *   d_i = |p - s_i| - |p - s_ref|
  *
  * Given d_i for three or more sensors, p is the least squares solution of
  * that overdetermined system.  Two unknowns (x, y) and up to three useful
  * differences for four sensors, so the fit also yields a residual that says
  * whether the fix can be trusted at all.
  *
  * Pure geometry: no HAL, no buffer, no USB.  Callable from the main loop.
  ******************************************************************************
  */
#ifndef TDOA_H
#define TDOA_H

#include <stdbool.h>
#include <stdint.h>

#define TDOA_MAX_SENSORS   4U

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
  * @param  n        2..TDOA_MAX_SENSORS sensors
  * @param  ref      index into @p sensors whose path is the reference;
  *                  dist_mm[ref] must be 0
  * @param  dist_mm  extra path length per sensor, in mm
  * @param  cfg      tuning; NULL uses TDOA_CONFIG_DEFAULT
  * @param  out      result, always written
  * @retval true when out->valid is set
  */
bool tdoa_solve(const tdoa_point_t *sensors, uint8_t n, uint8_t ref,
                const float *dist_mm, const tdoa_config_t *cfg,
                tdoa_fix_t *out);

#endif /* TDOA_H */
