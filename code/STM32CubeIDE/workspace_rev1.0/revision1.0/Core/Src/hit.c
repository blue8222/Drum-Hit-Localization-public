/**
  ******************************************************************************
  * @file    hit.c
  * @brief   Hit detection, onset refinement and position fix. See hit.h.
  *
  * Two stages, split by context:
  *
  *   interrupt   hit_chunk() keeps a fast-attack envelope and a slow noise
  *               floor per channel and asks buf.c for a window when one of them
  *               crosses.  Decimated sweep, no per-sample state, no floats.
  *
  *   main loop   hit_window() walks the finished snapshot, finds each channel's
  *               first threshold crossing, converts the differences into path
  *               lengths and runs the hyperbolic solve.
  *
  * Onsets are threshold crossings, not peaks: calibration showed the nearest
  * piezos rail at full scale on an ordinary strike, so peak amplitude carries
  * no position information.  Arrival order survives clipping intact.
  ******************************************************************************
  */

#include "main.h"
#include "buf.h"
#include "hit.h"
#include "hit_geom.h"
#include "tdoa.h"
#include "tuning.h"
#include "usb_stream.h"

#include <math.h>
#include <string.h>

/* -------------------------------------------------------- trigger tuning -- */

/* Only the structural decimation sweep stays compile-time; every threshold is
   read from g_tuning so the host can retune without a reflash. */
#define HIT_DECIM             8U     /* envelope sweep step: 80 us           */

/* ---------------------------------------------------------- onset tuning -- */

#define HIT_NOISE_FRACTION    5U     /* first fifth of the window is pre-roll */

/* ---------------------------------------------------------------- state --- */

typedef struct
{
  uint16_t env;      /* fast attack envelope, tau ~2.6 ms                  */
  uint16_t floor;    /* slow noise floor, tau ~330 ms                      */
  uint32_t last;     /* sample index of the last latch                     */
} hit_det_t;

static hit_det_t s_det[BUF_CH];

/* ---------------------------------------------------------------- helpers - */

/** dc-removed magnitude of one sample */
static uint16_t dev_of(uint16_t sample)
{
  int32_t x = (int32_t)sample - (int32_t)BUF_MID;

  return (uint16_t)((x < 0) ? -x : x);
}

/**
  * @brief  First threshold crossing of one channel, sub-sample interpolated.
  * @param  samples  window snapshot for this channel
  * @param  onset    sample index of the crossing (rounded, for the wire)
  * @param  fine     interpolated crossing position in samples
  * @retval true if the channel crossed at all
  */
static bool channel_onset(const uint16_t *samples, uint16_t *onset, float *fine)
{
  const uint16_t pre = (uint16_t)(BUF_WINDOW / HIT_NOISE_FRACTION);
  uint16_t noise = 0U;

  /* Pre-roll is a quiet baseline, so its largest excursion bounds the noise. */
  for (uint16_t i = 0U; i < pre; i++)
  {
    uint16_t d = dev_of(samples[i]);
    if (d > noise)
    {
      noise = d;
    }
  }

  float threshold = g_tuning.noise_sigma * (float)noise;
  if (threshold < g_tuning.noise_floor_min)
  {
    threshold = g_tuning.noise_floor_min;
  }

  /* Start of the search is runtime tunable.  Keep the previous-sample
     reference valid even if the host asks for sample 0. */
  uint16_t i = (g_tuning.onset_min < 1U) ? 1U : g_tuning.onset_min;
  uint16_t prev = dev_of(samples[i - 1U]);

  for (; i < BUF_WINDOW; i++)
  {
    uint16_t cur = dev_of(samples[i]);

    if ((float)cur > threshold)
    {
      /* Linear interpolation between the two samples that straddle the
         threshold.  Scales with the leading-edge slope, so a soft hit and a
         railed hit resolve to the same instant. */
      float span = (float)cur - (float)prev;
      float frac = (span > 0.5f) ? ((threshold - (float)prev) / span) : 0.5f;

      if (frac < 0.0f)
      {
        frac = 0.0f;
      }
      if (frac > 1.0f)
      {
        frac = 1.0f;
      }

      *fine  = ((float)(i - 1U)) + frac;
      *onset = (uint16_t)(*fine + 0.5f);
      return true;
    }

    prev = cur;
  }

  return false;
}

/** Radial ring for a fixed position, HIT_ZONE_NONE when untrusted. */
static uint8_t zone_of(float radius_mm)
{
  float    ring  = radius_mm / g_tuning.zone_width_mm;
  uint8_t  count = g_tuning.zone_count;

  if (count < 1U)
  {
    count = 1U;
  }

  if (ring < 0.0f)
  {
    ring = 0.0f;
  }
  if (ring > (float)(count - 1U))
  {
    return (uint8_t)(count - 1U);
  }

  return (uint8_t)(ring + 0.5f);
}

/* ----------------------------------------------------------------- API ---- */

void hit_init(void)
{
  memset(s_det, 0, sizeof(s_det));
  tuning_init();
}

/* Interrupt context.  `abs_index` is the first sample of this chunk. */
void hit_chunk(uint8_t ch, uint32_t abs_index, const uint16_t *samples)
{
  uint16_t peak = 0U;
  hit_det_t *d;

  if (ch >= BUF_CH)
  {
    return;
  }

  d = &s_det[ch];

  for (uint16_t i = 0U; i < BUF_CHUNK; i = (uint16_t)(i + HIT_DECIM))
  {
    int32_t  x = (int32_t)samples[i] - (int32_t)BUF_MID;
    uint16_t a = (uint16_t)((x < 0) ? -x : x);

    if (a > peak)
    {
      peak = a;
    }
  }

  d->env   = (uint16_t)(d->env   + (((int32_t)peak - (int32_t)d->env)   >> 1));
  d->floor = (uint16_t)(d->floor + (((int32_t)peak - (int32_t)d->floor) >> 8));

  uint32_t threshold = ((uint32_t)d->floor * g_tuning.trig_floor_mult)
                       + g_tuning.trig_margin;

  if (((uint32_t)d->env > threshold) &&
      ((abs_index - d->last) > g_tuning.holdoff_samples))
  {
    d->last = abs_index;

    /* Latch one chunk past this one.  buf_latch() accepts an index up to
       BUF_CHUNK ahead of the committed pointer, and doing it here puts the
       earliest onset 384..511 samples into the window, which leaves at least
       5.1 ms for the last sensor to arrive (worst span measured: 4.3 ms). */
    (void)buf_latch(abs_index + BUF_CHUNK);
  }
}

/* Main loop.  A latched window is complete and still resident in the ring. */
void hit_window(const buf_window_t *w)
{
  hit_result_t result;
  tdoa_point_t points[TDOA_MAX_SENSORS];
  float        dist_mm[TDOA_MAX_SENSORS];
  float        fine[BUF_CH];
  bool         seen[BUF_CH];
  uint8_t      n = 0U;
  uint8_t      ref = 0U;
  float        earliest = 0.0f;

  memset(&result, 0, sizeof(result));
  memset(fine, 0, sizeof(fine));
  memset(seen, 0, sizeof(seen));

  result.start   = w->start;
  result.zone    = HIT_ZONE_NONE;
  result.clipped = w->clipped;
  result.residual_mm = 0xFFFFU;

  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    result.peak[ch]  = w->peak[ch];
    result.onset[ch] = HIT_ONSET_NONE;
  }

  /* 1. Onsets. */
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    uint16_t onset = HIT_ONSET_NONE;

    seen[ch] = channel_onset(w->data[ch], &onset, &fine[ch]);
    if (seen[ch])
    {
      /* Remove the fixed channel delay before the TDOA differences.  The
         onset field sent to the host stays raw so recalibration can measure
         the same offsets again. */
      fine[ch] -= g_tuning.onset_offset[ch];
      result.onset[ch] = onset;
      if ((n == 0U) || (fine[ch] < earliest))
      {
        earliest = fine[ch];
      }
      n++;
    }
  }

  if (n >= 3U)
  {
    /* 2. Path lengths relative to the earliest arrival, and the compact sensor
          array the solver wants (it indexes by position, not by channel). */
    n = 0U;

    for (uint8_t ch = 0U; ch < BUF_CH; ch++)
    {
      if (!seen[ch])
      {
        continue;
      }

      result.tdoa[ch] = (int16_t)((fine[ch] - earliest) + 0.5f);

      points[n].x_mm = g_tuning.sensor_x[ch];
      points[n].y_mm = g_tuning.sensor_y[ch];
      dist_mm[n] = (fine[ch] - earliest) * g_tuning.speed_mm_s
                   / (float)BUF_FS_HZ;

      if (result.tdoa[ch] == 0)
      {
        ref = n;
      }
      n++;
    }

    /* 3. Fix. */
    tdoa_fix_t fix;
    tdoa_config_t cfg;

    cfg.residual_gate_mm = g_tuning.residual_gate_mm;
    cfg.step_clamp_mm    = g_tuning.step_clamp_mm;
    cfg.iterations       = g_tuning.iterations;

    result.valid = tdoa_solve(points, n, ref, dist_mm, &cfg, &fix);

    if (result.valid)
    {
      const float xf = fix.x_mm;
      const float yf = fix.y_mm;
      float       radius = hypotf(xf, yf);

      result.iterations = fix.iterations;
      result.residual_mm = (uint16_t)(fix.residual_mm + 0.5f);
      result.radius_mm   = (uint16_t)(radius + 0.5f);
      result.x_mm        = (int16_t)((xf < 0.0f) ? (xf - 0.5f) : (xf + 0.5f));
      result.y_mm        = (int16_t)((yf < 0.0f) ? (yf - 0.5f) : (yf + 0.5f));
      result.zone        = zone_of(radius);
    }

    /* An arrival pressed against the end of the window was cut off: the fix is
       computed but must not be trusted. */
    for (uint8_t ch = 0U; ch < BUF_CH; ch++)
    {
      if (seen[ch] && (fine[ch] > (float)(BUF_WINDOW - g_tuning.onset_edge)))
      {
        result.valid = false;
        break;
      }
    }
  }

  usb_stream_submit(&result, w);
}
