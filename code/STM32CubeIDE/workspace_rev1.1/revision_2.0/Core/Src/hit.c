/**
  ******************************************************************************
  * @file    hit.c
  * @brief   Hit trigger, onset timing, centre half-wave and position fix.
  *
  * Two stages:
  *
  *   hit_chunk()  runs from buf_poll() on every committed 128-sample chunk,
  *                outside interrupt context.  It scans EVERY sample with a
  *                per-channel slope + level test, so a single-sample piezo
  *                impulse is still seen.  A trigger only requests a window
  *                from buf.c; it does no smoothing or solving.
  *
 *   hit_window() runs from buf_poll() on a completed 10.24 ms window.  It
 *                finds each channel's first peak-relative crossing, rejects a
 *                window that is a continuation of the previous strike (its
 *                pre-roll swings as far as the window and it is not louder),
 *                solves TDOA on the four perimeter channels, and measures the
 *                centre channel's first half-wave for the radial estimate.  With
 *                HALFWAVE_FUSION the per-direction half-wave radius refines the
 *                TDOA radius, selected by the TDOA bearing (see
 *                halfwave_model.h).
 *
 * The auxiliary channel is not part of the primary perimeter set.  When that
 * set is underdetermined or fails, it is added as a fifth TDOA point, and a
 * two-onset hyperbola plus radius covers the one-perimeter cases.  A clean
 * fix from the previous 200 ms is the last-resort position before the
 * loudest-sensor guess.
  ******************************************************************************
  */

#include "main.h"
#include "buf.h"
#include "hit.h"
#include "hit_geom.h"
#include "halfwave_model.h"
#include "midi.h"
#include "tdoa.h"
#include "tuning.h"
#include "usb_stream.h"

#include <math.h>
#include <string.h>

/* Zone mapping lives with the geometry now that the MIDI transport has been
   removed.  The upcoming MIDI implementation consumes result.zone instead of
   owning this formula. */
static uint8_t hit_zone_of(float x_mm, float y_mm, float radius_mm)
{
  uint8_t divisions = g_tuning.divisions;
  float   index;

  if (divisions < 1U)
  {
    divisions = 1U;
  }

  if (g_tuning.map == TUNING_MAP_LINEAR)
  {
    const float span = 2.0f * HIT_HEAD_RADIUS_MM;

    index = ((x_mm + HIT_HEAD_RADIUS_MM) / span) * (float)divisions;
  }
  else if (g_tuning.map == TUNING_MAP_SLICES)
  {
    const float two_pi = 6.28318530718f;
    float angle = atan2f(y_mm, x_mm);

    if (angle < 0.0f)
    {
      angle += two_pi;
    }

    index = (angle / two_pi) * (float)divisions;
  }
  else if ((g_tuning.detector_flags & TUNING_FLAG_CUSTOM_RADII) != 0U)
  {
    const uint32_t r10 = (uint32_t)((radius_mm * 10.0f) + 0.5f);

    for (uint8_t i = 0U; (uint8_t)(i + 1U) < divisions; i++)
    {
      if (r10 < g_tuning.radial_zone_mm10[i])
      {
        return i;
      }
    }
    return (uint8_t)(divisions - 1U);
  }
  else
  {
    const float band = HIT_HEAD_RADIUS_MM / (float)divisions;

    index = radius_mm / band;
  }

  if (index < 0.0f)
  {
    index = 0.0f;
  }
  if (index >= (float)divisions)
  {
    return (uint8_t)(divisions - 1U);
  }

  /* radial ignores y; linear uses x; slices use both */
  return (uint8_t)index;
}

/* ------------------------------------------------------------- detector ---- */

typedef struct
{
  int32_t  base;        /* slow baseline in ADC codes                        */
  uint16_t slope_noise; /* slow mean of the chunk's steepest sample step     */
  uint16_t prev;        /* previous raw sample                               */
  uint32_t last;        /* absolute index of the last accepted trigger       */
} hit_det_t;

static hit_det_t s_det[BUF_CH];

/* Calibration-recording mode: a detected hit latches a diagnostic window, so
   the event carries the waveform tail and the host can fit the detector from
   real strikes.  Off by default and never persisted. */
static bool s_diag_hits;

/* Absolute index of the last window that was actually latched, across all
   channels.  The per-channel holdoff alone is not enough: a window occupies
   10.24 ms, so while channel A's window is being filled channel B's own
   holdoff can already have expired, and the ring-down latches a second window
   for the same strike.  One accepted window therefore blocks every channel for
   at least two window lengths. */
static uint32_t s_last_latch;

/* Most recent accepted window that was a playing event (diagnostic captures
   excluded), for the ring-down veto.  The comparison chains against the
   previous *window*, not the previous reported strike, so a tail that keeps
   latching every 20.48 ms stays one burst. */
static struct
{
  uint32_t start;                             /* absolute index of sample 0 */
  uint16_t peak_max;                          /* loudest raw window peak    */
  bool     valid;
} s_prev_window;

/* Last clean solver fix, used only when the current window has no usable TDOA
   geometry.  A fast repeat on the same pad is typically within 200 ms. */
typedef struct
{
  uint32_t start;
  int16_t  x_mm;
  int16_t  y_mm;
  uint16_t radius_mm;
  uint8_t  zone;
  bool     valid;
} hit_last_fix_t;

static hit_last_fix_t s_last_clean;

/* DWT cycle counter in microseconds, plus the trigger timestamp captured when
   a window is accepted.  The latency frame reports detection -> Note On. */
static uint32_t s_trigger_us;

static void latency_clock_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t latency_now_us(void)
{
  const uint32_t mhz = SystemCoreClock / 1000000U;

  if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
  {
    return HAL_GetTick() * 1000U;
  }
  return (mhz != 0U) ? (DWT->CYCCNT / mhz) : (DWT->CYCCNT >> 4);
}

#define HIT_LAST_FIX_WINDOW  20000U  /* samples = 200 ms at 100 kHz */

/* A centre onset later than the earliest perimeter arrival by more than this
   is a ring lobe, not the first arrival.  It still measures a half-wave, but it
   must not enter the TDOA fallback: on the old NE 80 mm captures it was 150
   samples late and the 3-point solve flew off the head. */
#define HIT_CENTRE_MAX_LATE  80.0f   /* samples = 0.8 ms = 47.6 mm */

/* Onset search starts after the quiet half of the pre-roll: the trigger is at
   BUF_PRE_ROLL, and a perimeter arrival cannot be earlier than the trigger. */
#define HIT_ONSET_START   (BUF_PRE_ROLL / 2U)

/* A window latched while the previous strike is still ringing is a continuation,
   not a new attack.  Two independent facts identify it and nothing else:

   - The pre-roll already swings as far as the window itself: the head is
     moving continuously through the trigger, so there is no quiet run-up to the
     attack.  The test is peak-to-peak over the whole 5.12 ms pre-roll, with no
     baseline subtracted.  A decaying head mode whose period is comparable to
     the pre-roll (100-300 Hz) then reads honestly; |x - mean| over the first
     2.56 ms does not, because that stretch can be a quarter of a period and
     the mean removes most of the swing.  That blind spot is why a low ring
     could latch and then solve to a point somewhere else on the head.
   - The window cannot be clearly louder than the previous one.  A phase or
     periodicity coincidence cannot fake this: an accent that lands on a ringing
     head is a new, stronger attack.

   A genuine second stroke a few tens of milliseconds after the first (a flam)
   has a quiet run-up, so the swing test alone already keeps it.  HIT_ECHO_GUARD
   and the "not louder" test bound the damage if one of them is ever wrong. */
#define HIT_ECHO_GUARD      6000U   /* samples = 60 ms, matches the host's
                                       fit_detector.DISTINCT_HOLDOFF_S burst
                                       merge, so device and host agree on what
                                       one strike is */
/* The last 1.28 ms of the pre-roll is excluded from the swing measurement.  A
   strike's own leading edge can begin before the trigger sample on a channel
   that is not the one that triggered the window - on a real recording the
   quietest perimeter channel rose from its baseline to 0.65x its own peak
   inside the last 0.6 ms.  Measuring that as "already swinging" would veto a
   genuine hit, and a flam is exactly a hit that follows another. */
#define HIT_ECHO_ATTACK_GUARD 128U
#define HIT_ECHO_SPAN       (BUF_PRE_ROLL - HIT_ECHO_ATTACK_GUARD)
_Static_assert(HIT_ONSET_START == BUF_ONSET_BASELINE,
               "window_fill baseline must match the onset baseline");
_Static_assert(HIT_ECHO_SPAN == BUF_PRE_P2P_SPAN,
               "window_fill swing span must match the ring-down span");
#define HIT_ECHO_SWING_NUM  3U      /* pre-roll swing > 3/5 of the window peak */
#define HIT_ECHO_SWING_DEN  5U
#define HIT_ECHO_GROW_NUM   3U      /* ... and peak < 3/2 of the previous one */
#define HIT_ECHO_GROW_DEN   2U
_Static_assert(HIT_ECHO_SPAN >= (BUF_PRE_ROLL / 2U),
               "the swing window must stay longer than the onset baseline");
/* A channel only votes when its pre-roll swing is this large in absolute
   codes.  A very soft tap can have a swing comparable to its own peak - the
   whole window is barely above the noise - so the ratio means nothing there.
   Recording the radial sweep, soft hits reached 1.2x their peak; requiring a
   real swing keeps those out of the vote while a decaying strike's residual
   (hundreds of codes) still votes. */
#define HIT_ECHO_MIN_SWING  160U

#define HIT_HALF_START_FRAC 5U   /* 1/5 of the lobe on the rising edge */

/* The trigger tests the sample-to-sample step, not the offset from baseline:
   a drifting or ringing channel moves a long way slowly, so an amplitude gate
   keeps raising its own bar until the real edge is refused.  The step still
   needs a minimum instantaneous amplitude so a one-code wiggle cannot pass
   while slope_noise is still zero; g_tuning.min_amp (SET MINAMP) is that
   registration floor and defaults to 24 codes, ~1% of full scale. */

/* The velocity reference is the mean of the unclipped perimeter peaks, which
   runs roughly half a full-scale peak; scale it back into 0..2047. */
#define HIT_VEL_SCALE        2U
#define HIT_CENTRE_DECIM     2U  /* centre trigger: every 2nd sample (20 us) */
#define HIT_CENTRE_SHIFT     1U  /* log2(HIT_CENTRE_DECIM) */
#define HIT_SCAN_DECIM       4U   /* perimeter trigger: every 4th sample (40 us) */
#define HIT_SCAN_SHIFT       2U   /* log2(HIT_SCAN_DECIM): shift, never a divide */
_Static_assert((1U << HIT_CENTRE_SHIFT) == HIT_CENTRE_DECIM,
               "HIT_CENTRE_SHIFT must be log2(HIT_CENTRE_DECIM)");
_Static_assert((1U << HIT_SCAN_SHIFT) == HIT_SCAN_DECIM,
               "HIT_SCAN_SHIFT must be log2(HIT_SCAN_DECIM)");

#define HIT_ABS(v) (((v) < 0) ? -(v) : (v))

__attribute__((optimize("O2")))
static uint16_t first_crossing(const uint16_t *samples, int32_t base,
                               uint32_t threshold, float *fine)
{
  uint32_t prev = (uint32_t)HIT_ABS((int32_t)samples[HIT_ONSET_START - 1U] - base);

  for (uint16_t i = HIT_ONSET_START; i < BUF_WINDOW; i++)
  {
    uint32_t cur = (uint32_t)HIT_ABS((int32_t)samples[i] - base);

    if (cur > threshold)
    {
      float span = (float)cur - (float)prev;
      float frac = (span > 0.5f) ? (((float)threshold - (float)prev) / span)
                                 : 0.5f;

      if (frac < 0.0f)
      {
        frac = 0.0f;
      }
      if (frac > 1.0f)
      {
        frac = 1.0f;
      }

      *fine = ((float)(i - 1U)) + frac;
      return i;
    }

    prev = cur;
  }

  return HIT_ONSET_NONE;
}

/**
  * @brief  Width of the centre channel's first half-wave, in 1/8 samples.
  *
  * Anchors on the first significant extremum after HIT_ONSET_START, not on the
  * largest excursion in the window: on a strike close to the centre sensor the
  * largest excursion is the late slow baseline swing, which often never crosses
  * again inside the window, so anchoring there reports no width.  The first
  * lobe is always a half-wave of the strike itself.  The start is a fixed
  * fraction of that lobe's own amplitude, so the width does not change with hit
  * strength.  A clipped window has no meaningful width and reports 0.
  */
#if HALFWAVE_FUSION
__attribute__((optimize("O2")))
static uint16_t half_wave_q8(const uint16_t *samples, int32_t base,
                             uint16_t peak, bool clipped)
{
  uint32_t low;
  uint16_t anchor;
  uint16_t start;
  uint16_t end = BUF_WINDOW;

  if (clipped || (peak == 0U))
  {
    return 0U;
  }

  /* First local extremum after the onset search start that is at least 20% of
     the window's largest excursion.  Noise and the early ring sit well below
     that floor; the strike's first lobe does not. */
  low = (uint32_t)peak / HIT_HALF_START_FRAC;

  for (anchor = HIT_ONSET_START;
       (uint16_t)(anchor + 1U) < BUF_WINDOW;
       anchor++)
  {
    const int32_t a = (int32_t)samples[anchor]
                      - (int32_t)samples[anchor - 1U];
    const int32_t b = (int32_t)samples[anchor + 1U]
                      - (int32_t)samples[anchor];
    const uint32_t dev =
        (uint32_t)HIT_ABS((int32_t)samples[anchor] - base);

    if ((((a > 0) && (b <= 0)) || ((a < 0) && (b >= 0))) && (dev >= low))
    {
      break;
    }
  }

  if ((uint16_t)(anchor + 1U) >= BUF_WINDOW)
  {
    return 0U;                          /* no lobe above the prominence floor */
  }

  /* Start at 20% of this lobe's own amplitude on its rising edge. */
  low = (uint32_t)HIT_ABS((int32_t)samples[anchor] - base)
        / HIT_HALF_START_FRAC;

  {
    const int32_t lobe_dev = (int32_t)samples[anchor] - base;
    const bool    positive = (lobe_dev > 0);

    start = anchor;
    while (start > 0U)
    {
      const int32_t v = (int32_t)samples[start - 1U] - base;

      /* Stop at the rising edge of the lobe: a zero crossing or the 20% level,
         whichever comes first. */
      if (((v > 0) != positive) ||
          ((uint32_t)HIT_ABS(v) < low))
      {
        break;
      }
      start--;
    }
  }

  for (uint16_t i = (uint16_t)(anchor + 1U); i < BUF_WINDOW; i++)
  {
    int32_t a = (int32_t)samples[i - 1U] - base;
    int32_t b = (int32_t)samples[i] - base;

    if (((a > 0) && (b <= 0)) || ((a < 0) && (b >= 0)))
    {
      end = i;
      break;
    }
  }

  if ((end >= BUF_WINDOW) || (start >= end))
  {
    return 0U;
  }

  {
    int32_t a = (int32_t)samples[end - 1U] - base;
    int32_t b = (int32_t)samples[end] - base;
    float frac = (a != b) ? ((float)a / (float)(a - b)) : 0.0f;
    float width = ((float)end - 1.0f + frac) - (float)start;

    if (width <= 0.0f)
    {
      return 0U;
    }
    if (width > 8191.0f)
    {
      width = 8191.0f;
    }
    return (uint16_t)((width * 8.0f) + 0.5f);
  }
}
#endif /* HALFWAVE_FUSION */

/* ------------------------------------------------------ half-wave model ---- */

#if HALFWAVE_FUSION
/**
  * @brief  Per-direction model selected from a bearing.
  *
  * The eight sectors match the host directions, CCW from +x:
  * 0 E, 1 NE, 2 N, 3 NW, 4 W, 5 SW, 6 S, 7 SE.  A hit exactly at the origin
  * has no bearing and uses the fallback curve.
  */
static const halfwave_model_t *halfwave_model_for_bearing(float x, float y)
{
  float angle;
  uint8_t sector;
  const halfwave_model_t *model;

  if ((x == 0.0f) && (y == 0.0f))
  {
    return &s_halfwave_fallback;
  }

  angle = atan2f(y, x) * 57.29577951308232f;
  if (angle < 0.0f)
  {
    angle += 360.0f;
  }
  sector = (uint8_t)((angle + 22.5f) / 45.0f) % HALFWAVE_DIRECTIONS;

  model = &s_halfwave_models[sector];
  return (model->count != 0U) ? model : &s_halfwave_fallback;
}

/**
  * @brief  Radius for a half-wave width, from one direction's table.
  *
  * Piecewise-linear between the transition breakpoints, clamped outside the
  * fitted range.  Width is the Q8 sample value from half_wave_q8(), so no
  * conversion is needed.  Integer maths keeps this out of the float path.
  */
static uint16_t halfwave_lookup(const halfwave_model_t *model,
                                uint16_t width_q8)
{
  uint8_t i;

  if ((model == NULL) || (model->count == 0U))
  {
    return 0U;
  }

  if (width_q8 <= model->width_q8[0])
  {
    return model->radius_mm[0];
  }

  for (i = 1U; i < model->count; i++)
  {
    if (width_q8 <= model->width_q8[i])
    {
      const int32_t w0 = (int32_t)model->width_q8[i - 1U];
      const int32_t w1 = (int32_t)model->width_q8[i];
      const int32_t r0 = (int32_t)model->radius_mm[i - 1U];
      const int32_t r1 = (int32_t)model->radius_mm[i];
      const int32_t dw = w1 - w0;

      if (dw <= 0)
      {
        return (uint16_t)r1;
      }

      return (uint16_t)(r0 + (((r1 - r0) * ((int32_t)width_q8 - w0)
                               + (dw / 2)) / dw));
    }
  }

  return model->radius_mm[model->count - 1U];
}

/** True when the width is inside this model's fitted range. */
static bool halfwave_width_in_model(const halfwave_model_t *model,
                                    uint16_t width_q8)
{
  return (model->count != 0U)
         && (width_q8 >= model->width_q8[0])
         && (width_q8 <= model->width_q8[model->count - 1U]);
}

/** Runtime switch: SET HALFWAVE OFF leaves the TDOA fix untouched. */
static bool halfwave_fusion_enabled(void)
{
  return (g_tuning.detector_flags & TUNING_FLAG_HALFWAVE_OFF) == 0U;
}
#endif /* HALFWAVE_FUSION */

/* ---------------------------------------------------- direction scaling ---- */

/** Compass sector in halfwave_model.h order: E, NE, N, NW, W, SW, S, SE. */
static uint8_t direction_sector(float x, float y)
{
  float angle;

  if ((x == 0.0f) && (y == 0.0f))
  {
    return 0U;
  }

  angle = atan2f(y, x) * 57.29577951308232f;
  if (angle < 0.0f)
  {
    angle += 360.0f;
  }
  return (uint8_t)((angle + 22.5f) / 45.0f) % TUNING_DIRECTION_COUNT;
}

/**
  * @brief  Apply the calibrated per-direction outward scale.
  *
  * The scale is held at 1.0 inside HIT_DIRSCALE_START_MM and ramps to the
  * direction's configured value at the head edge.  The point moves along its
  * own bearing, then the result is clamped to the rim and the zone is
  * recomputed so the DH position, radius and MIDI zone cannot disagree.
  */
static void apply_direction_scale(hit_result_t *r)
{
  float radius;
  float t;
  float scale;
  float dir_scale;

  if (!r->valid || (r->radius_mm == 0U))
  {
    return;
  }

  radius = (float)r->radius_mm;
  if (radius <= HIT_DIRSCALE_START_MM)
  {
    return;
  }

  dir_scale = (float)g_tuning.direction_scale_q8[direction_sector(
      (float)r->x_mm, (float)r->y_mm)] / 256.0f;
  if ((dir_scale <= 0.0f) || (dir_scale == 1.0f))
  {
    return;
  }

  t = (radius - HIT_DIRSCALE_START_MM)
      / (HIT_HEAD_RADIUS_MM - HIT_DIRSCALE_START_MM);
  if (t < 0.0f)
  {
    t = 0.0f;
  }
  else if (t > 1.0f)
  {
    t = 1.0f;
  }

  scale = 1.0f + ((dir_scale - 1.0f) * t);
  if (scale <= 0.0f)
  {
    return;
  }

  {
    float x = (float)r->x_mm * scale;
    float y = (float)r->y_mm * scale;
    float new_radius = radius * scale;

    if (new_radius > HIT_HEAD_RADIUS_MM)
    {
      const float rim = HIT_HEAD_RADIUS_MM / radius;

      x = (float)r->x_mm * rim;
      y = (float)r->y_mm * rim;
      new_radius = HIT_HEAD_RADIUS_MM;
    }

    r->x_mm = (int16_t)((x < 0.0f) ? (x - 0.5f) : (x + 0.5f));
    r->y_mm = (int16_t)((y < 0.0f) ? (y - 0.5f) : (y + 0.5f));
    r->radius_mm = (uint16_t)(new_radius + 0.5f);
    r->zone = hit_zone_of((float)r->x_mm, (float)r->y_mm,
                          (float)r->radius_mm);
  }
}

/**
  * @brief  A position to report when the solver could not give a clean fix.
  *
  * Never leaves a strike without a location: the loudest perimeter channel that
  * crossed picks the bearing (a strike that failed geometry is usually a
  * hotspot), and the radius is the centre half-wave estimate when it is in its
  * calibrated band, otherwise that sensor's ring radius.  With no perimeter
  * crossing at all (a centre-only trigger) the centre is the best guess.
  * The caller clamps to the head and flags the hit low confidence.
  */
static void guess_position(const hit_result_t *r, float *x, float *y)
{
  uint8_t  best_ch = 0xFFU;
  uint16_t best_peak = 0U;

  *x = 0.0f;
  *y = 0.0f;

  for (uint8_t ch = 0U; ch < HIT_CH; ch++)
  {
    if ((r->onset[ch] != HIT_ONSET_NONE) && (r->peak[ch] > best_peak))
    {
      best_peak = r->peak[ch];
      best_ch   = ch;
    }
  }

  if (best_ch < HIT_CH)
  {
    const float sx = g_tuning.sensor_x[best_ch];
    const float sy = g_tuning.sensor_y[best_ch];
    const float len = sqrtf((sx * sx) + (sy * sy));

    if (len >= 1.0f)
    {
      float radius = len;               /* sensor ring: hotspot-shaped miss */

#if HALFWAVE_FUSION
      {
        const halfwave_model_t *model = halfwave_model_for_bearing(sx, sy);

        if (halfwave_fusion_enabled()
            && halfwave_width_in_model(model, r->half_wave_q8))
        {
          const uint16_t half_mm = halfwave_lookup(model, r->half_wave_q8);

          if ((half_mm >= HALFWAVE_BAND_MIN_MM)
              && (half_mm <= HALFWAVE_BAND_MAX_MM))
          {
            radius = (float)half_mm;
          }
        }
      }
#endif

      *x = (sx / len) * radius;
      *y = (sy / len) * radius;
    }
  }
}

/* ----------------------------------------------------------------- API ----- */

void hit_init(void)
{
  memset(s_det, 0, sizeof(s_det));
  memset(&s_prev_window, 0, sizeof(s_prev_window));
  memset(&s_last_clean, 0, sizeof(s_last_clean));
  s_trigger_us = 0U;
  latency_clock_init();

  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    s_det[ch].base = (int32_t)BUF_MID;
    s_det[ch].prev = (uint16_t)BUF_MID;
  }

  tuning_init();
}

void hit_set_diag(bool on)
{
  s_diag_hits = on;
}

/*
 * Main-loop context, once per committed 128-sample chunk.  Every sample is
 * examined: a short piezo impulse has a large one-sample slope even when its
 * amplitude is modest, while a slow press has almost no slope and is ignored.
 */
__attribute__((optimize("O2")))
void hit_chunk(uint8_t ch, uint32_t abs_index, const uint16_t *samples)
{
  hit_det_t *d;

  if (ch >= BUF_CH)
  {
    return;
  }

  d = &s_det[ch];

  {
    /* The step is the whole test.  `slope_noise` tracks how steep this
       channel's own background is, so a ringing or drifting input raises its
       own bar while a real strike edge still clears it several times over.
       The amplitude floor is fixed and applied only when the step already
       passed, so the hot path costs less than the old amplitude gate did -
       this loop must stay well inside one 1.28 ms chunk period. */
    const uint32_t slope_level = ((uint32_t)d->slope_noise * 3U)
                                 + g_tuning.trig_margin;
    /* Never shorter than two windows: see s_last_latch. */
    const uint32_t holdoff = (g_tuning.holdoff_samples > (2U * BUF_WINDOW))
                             ? g_tuning.holdoff_samples
                             : (2U * BUF_WINDOW);
    uint32_t slope_max = 0U;
    /* The centre sensor is scanned every 2nd sample (20 us) and the perimeter
       sensors every 4th (40 us): the full-rate onset window still refines every
       arrival, and halving the centre's work keeps the main loop inside one
       1.28 ms chunk period. */
    const uint16_t step = (ch == HIT_CENTRE_CH) ? HIT_CENTRE_DECIM
                                                : HIT_SCAN_DECIM;
    /* Normalise to codes per sample with a shift: a runtime divide here costs
       enough to push the main loop past the 3 ms group timeout, which restarts
       the ADCs and blanks the detector permanently. */
    const uint8_t shift = (ch == HIT_CENTRE_CH) ? HIT_CENTRE_SHIFT
                                                : HIT_SCAN_SHIFT;

    for (uint16_t i = 0U; i < BUF_CHUNK; i += step)
    {
      const int32_t x = (int32_t)samples[i];
      const int32_t slope = x - (int32_t)d->prev;
      /* Normalise to codes per sample so one threshold fits both scan rates. */
      const uint32_t as = (uint32_t)HIT_ABS(slope) >> shift;

      d->prev = x;

      if (as > slope_max)
      {
        slope_max = as;
      }

      if (as > slope_level)
      {
        const uint32_t at = abs_index + i;

        /* One-sample impulse: no confirmation delay.  The step gate rejects
           drift and low-frequency ringing; the fixed amplitude floor rejects
           a one-count wiggle, and the global hold-off rejects retriggers on
           any channel. */
        if (((uint32_t)HIT_ABS(x - d->base) > g_tuning.min_amp)
            && ((at - d->last) > holdoff)
            && ((at - s_last_latch) > holdoff))
        {
          d->last = at;
          if (buf_latch(at, s_diag_hits))
          {
            s_last_latch = at;
            s_trigger_us = latency_now_us();
          }
        }
      }
    }

    /* Keep the inter-chunk slope on the same decimation phase. */
    d->prev = samples[BUF_CHUNK - step];

    /* Trackers once per chunk: cheap, and slow enough that a strike does not
       move the baseline before its own onset is processed. */
    d->base += ((int32_t)samples[0] - d->base) >> 6;
    d->slope_noise = (uint16_t)((int32_t)d->slope_noise
                                + (((int32_t)slope_max
                                    - (int32_t)d->slope_noise) >> 4));
  }
}

/**
  * @brief  Build a compact TDOA point set from the selected channels.
  *
  * @p mask selects channels (bit ch).  The centre channel is skipped when it
  * clipped.  The earliest selected arrival becomes the reference and every
  * offset is non-negative, so the solver never discards a channel for arriving
  * "early".
  */
static uint8_t build_tdoa_set(const bool *seen, const float *fine,
                              uint8_t mask, uint8_t clipped,
                              tdoa_point_t *points, float *dist_mm,
                              uint8_t *ref_out)
{
  uint8_t chans[TDOA_MAX_SENSORS];
  uint8_t n = 0U;
  uint8_t ref_ch = 0xFFU;
  float earliest = 0.0f;
  bool have = false;

  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    if (((mask & (uint8_t)(1U << ch)) == 0U) || !seen[ch])
    {
      continue;
    }
    if ((ch == HIT_CENTRE_CH)
        && ((clipped & (uint8_t)(1U << ch)) != 0U))
    {
      continue;
    }

    chans[n++] = ch;
    if (!have || (fine[ch] < earliest))
    {
      earliest = fine[ch];
      ref_ch = ch;
      have = true;
    }
  }

  if (!have)
  {
    *ref_out = 0U;
    return 0U;
  }

  *ref_out = 0U;
  for (uint8_t i = 0U; i < n; i++)
  {
    const uint8_t ch = chans[i];
    float d;

    points[i].x_mm = g_tuning.sensor_x[ch];
    points[i].y_mm = g_tuning.sensor_y[ch];

    d = fine[ch] - earliest;
    if (d < 0.0f)
    {
      d = 0.0f;
    }
    dist_mm[i] = d * g_tuning.speed_mm_s / (float)BUF_FS_HZ;

    if (ch == ref_ch)
    {
      *ref_out = i;
    }
  }

  return n;
}

/** Hyperbola residual at one angle on a circle of radius @p r. */
static float hyperbola_at(const tdoa_point_t *a, const tdoa_point_t *b,
                          float delta_mm, float r, float angle)
{
  const float px = r * cosf(angle);
  const float py = r * sinf(angle);
  const float da = hypotf(px - a->x_mm, py - a->y_mm);
  const float db = hypotf(px - b->x_mm, py - b->y_mm);

  return da - db - delta_mm;
}

/**
  * @brief  Position from two arrivals and a radius constraint.
  *
  * The two onsets define a hyperbola; @p radius_mm is the circle around the
  * array centre (half-wave, last clean fix, or the loudest sensor ring).  The
  * circle is sampled and each sign change is bisected, then the root nearest
  * @p prefer_x/@p prefer_y is kept.  This uses the timing that guess_position()
  * otherwise discards.
  */
static bool two_onset_guess(const tdoa_point_t *a, const tdoa_point_t *b,
                            float delta_mm, float radius_mm,
                            float prefer_x, float prefer_y,
                            float *x_out, float *y_out)
{
  const float two_pi = 6.28318530718f;
  const float step = two_pi / 128.0f;
  const float dist_ab = hypotf(a->x_mm - b->x_mm, a->y_mm - b->y_mm);
  float prev_ang = 0.0f;
  float prev_val;
  float best_d2 = 1.0e30f;
  float best_x = 0.0f;
  float best_y = 0.0f;
  float last_root = -1.0f;
  bool found = false;

  if ((radius_mm < 1.0f) || (radius_mm > (2.0f * HIT_HEAD_RADIUS_MM)))
  {
    return false;
  }
  if (fabsf(delta_mm) > (dist_ab + 1.0f))
  {
    return false;
  }

  prev_val = hyperbola_at(a, b, delta_mm, radius_mm, 0.0f);

  for (uint8_t i = 1U; i <= 128U; i++)
  {
    const float ang = (float)i * step;
    const float val = hyperbola_at(a, b, delta_mm, radius_mm, ang);

    /* A tangent intersection has no sign change; treat a sample that is
       already within the timing resolution as a root. */
    if ((fabsf(prev_val) < 1.0f)
        || ((prev_val < 0.0f) != (val < 0.0f)))
    {
      float root;

      if (fabsf(prev_val) < 1.0f)
      {
        root = prev_ang;
      }
      else
      {
        float lo = prev_ang;
        float hi = ang;
        float flo = prev_val;

        for (uint8_t k = 0U; k < 24U; k++)
        {
          const float mid = 0.5f * (lo + hi);
          const float fmid = hyperbola_at(a, b, delta_mm, radius_mm, mid);

          if ((flo < 0.0f) != (fmid < 0.0f))
          {
            hi = mid;
          }
          else
          {
            lo = mid;
            flo = fmid;
          }
        }
        root = 0.5f * (lo + hi);
      }

      if (!found || (fabsf(root - last_root) > 1.0e-3f))
      {
        const float px = radius_mm * cosf(root);
        const float py = radius_mm * sinf(root);
        const float dx = px - prefer_x;
        const float dy = py - prefer_y;
        const float d2 = (dx * dx) + (dy * dy);

        if (d2 < best_d2)
        {
          best_d2 = d2;
          best_x = px;
          best_y = py;
          found = true;
        }
        last_root = root;
      }
    }

    prev_ang = ang;
    prev_val = val;
  }

  if (found)
  {
    *x_out = best_x;
    *y_out = best_y;
  }
  return found;
}

/** Last clean fix, if it is recent enough to describe the same gesture. */
static bool last_fix_recent(uint32_t start, float *x, float *y, float *radius)
{
  int32_t age;

  if (!s_last_clean.valid)
  {
    return false;
  }

  age = (int32_t)(start - s_last_clean.start);
  if ((age < 0) || (age > (int32_t)HIT_LAST_FIX_WINDOW))
  {
    return false;
  }

  *x = (float)s_last_clean.x_mm;
  *y = (float)s_last_clean.y_mm;
  if (radius != NULL)
  {
    *radius = (float)s_last_clean.radius_mm;
  }
  return true;
}

/** Last fix, but only when it is on the same side as the loudest sensor. */
static bool last_fix_matches(uint32_t start, const uint16_t *peak,
                             float *x, float *y)
{
  float radius = 0.0f;
  float lx;
  float ly;
  uint8_t loud = 0xFFU;
  uint16_t loud_peak = 0U;

  if (!last_fix_recent(start, x, y, &radius))
  {
    return false;
  }
  if (radius < 20.0f)
  {
    return true;
  }

  for (uint8_t ch = 0U; ch < HIT_CH; ch++)
  {
    if (peak[ch] > loud_peak)
    {
      loud_peak = peak[ch];
      loud = ch;
    }
  }
  if (loud == 0xFFU)
  {
    return true;
  }

  lx = g_tuning.sensor_x[loud];
  ly = g_tuning.sensor_y[loud];
  return ((*x * lx) + (*y * ly)) >= 0.0f;
}

/**
  * @brief  Two-onset fallback: hyperbola plus a radius prior.
  *
  * Uses the two perimeter arrivals when exactly two perimeter sensors crossed,
  * or the one perimeter arrival plus the centre sensor when only that pair is
  * available.  Radius order: half-wave (the hyperbola disambiguates the
  * near-centre branch), last clean fix, then the loudest sensor's ring.
  */
static bool two_onset_position(const bool *seen, const float *fine,
                               const uint16_t *peak, uint8_t n_perim,
                               bool centre_usable, uint16_t half_wave_q8,
                               uint32_t start, float *x_out, float *y_out)
{
  tdoa_point_t a;
  tdoa_point_t b;
  uint8_t a_ch = 0xFFU;
  uint8_t b_ch = 0xFFU;
  uint8_t loud_ch = 0xFFU;
  uint16_t loud_peak = 0U;
  float sx = 0.0f;
  float sy = 0.0f;
  float delta_mm;
  float radius = 0.0f;
  float prior_x = 0.0f;
  float prior_y = 0.0f;
  float prior_radius = 0.0f;
  bool have_prior = false;
  bool have_radius = false;

  if (n_perim == 2U)
  {
    for (uint8_t ch = 0U; ch < HIT_CH; ch++)
    {
      if (seen[ch])
      {
        if (a_ch == 0xFFU)
        {
          a_ch = ch;
        }
        else
        {
          b_ch = ch;
        }
      }
    }
  }
  else if ((n_perim == 1U) && centre_usable)
  {
    for (uint8_t ch = 0U; ch < HIT_CH; ch++)
    {
      if (seen[ch])
      {
        a_ch = ch;
        break;
      }
    }
    b_ch = HIT_CENTRE_CH;
  }

  if ((a_ch == 0xFFU) || (b_ch == 0xFFU))
  {
    return false;
  }

  for (uint8_t ch = 0U; ch < HIT_CH; ch++)
  {
    if (seen[ch] && (peak[ch] > loud_peak))
    {
      loud_peak = peak[ch];
      loud_ch = ch;
    }
  }
  if (loud_ch == 0xFFU)
  {
    loud_ch = a_ch;
  }
  sx = g_tuning.sensor_x[loud_ch];
  sy = g_tuning.sensor_y[loud_ch];

  have_prior = last_fix_recent(start, &prior_x, &prior_y, &prior_radius);
  if (have_prior && (prior_radius >= 20.0f)
      && (((prior_x * sx) + (prior_y * sy)) < 0.0f))
  {
    have_prior = false;   /* moved to the other half of the head */
  }

#if HALFWAVE_FUSION
  if (centre_usable && halfwave_fusion_enabled())
  {
    const halfwave_model_t *model = halfwave_model_for_bearing(sx, sy);

    if (halfwave_width_in_model(model, half_wave_q8))
    {
      const uint16_t half_mm = halfwave_lookup(model, half_wave_q8);

      if ((half_mm >= 1U) && (half_mm <= (uint16_t)HIT_HEAD_RADIUS_MM))
      {
        radius = (float)half_mm;
        have_radius = true;
      }
    }
  }
#endif

  if (!have_radius && have_prior && (prior_radius >= 1.0f))
  {
    radius = prior_radius;
    have_radius = true;
  }
  if (!have_radius)
  {
    radius = hypotf(sx, sy);
    have_radius = radius >= 1.0f;
  }
  if (!have_radius)
  {
    return false;
  }

  a.x_mm = g_tuning.sensor_x[a_ch];
  a.y_mm = g_tuning.sensor_y[a_ch];
  b.x_mm = g_tuning.sensor_x[b_ch];
  b.y_mm = g_tuning.sensor_y[b_ch];
  delta_mm = (fine[a_ch] - fine[b_ch]) * g_tuning.speed_mm_s
             / (float)BUF_FS_HZ;

  if (have_prior)
  {
    return two_onset_guess(&a, &b, delta_mm, radius,
                           prior_x, prior_y, x_out, y_out);
  }

  return two_onset_guess(&a, &b, delta_mm, radius,
                         sx, sy, x_out, y_out);
}

__attribute__((optimize("O2")))
void hit_window(const buf_window_t *w)
{
  hit_result_t result;
  tdoa_point_t points[TDOA_MAX_SENSORS];
  float        dist_mm[TDOA_MAX_SENSORS];
  tdoa_fix_t   fix = {0};
  float        fine[BUF_CH];
  bool         seen[BUF_CH];
  uint16_t     cur_max = 0U;       /* loudest baseline-relative peak          */
  uint8_t      n = 0U;
  uint8_t      n_perim = 0U;
  uint8_t      n_used = 0U;
  uint8_t      ref = 0U;
  float        earliest = 0.0f;
  bool         solved = false;
  bool         centre_usable = false;
  bool         edge_cut = false;
  bool         echo = false;
  bool         too_weak = false;

  memset(&result, 0, sizeof(result));
  memset(fine, 0, sizeof(fine));
  memset(seen, 0, sizeof(seen));

  result.start       = w->start;
  result.zone        = HIT_ZONE_NONE;
  result.clipped     = w->clipped;
  result.residual_mm = 0xFFFFU;

  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    /* Gain normalises the reported peak (telemetry and MIDI velocity) only.
       Onset detection below uses a fraction of each channel's own raw peak,
       so it stays gain-invariant. */
    uint32_t scaled = ((uint32_t)w->peak[ch]
                       * (uint32_t)g_tuning.peak_gain_q8[ch]) >> 8;

    result.peak[ch]  = (scaled > 2047U) ? 2047U : (uint16_t)scaled;
    result.onset[ch] = HIT_ONSET_NONE;

    if (w->peak_rel[ch] > cur_max)
    {
      cur_max = w->peak_rel[ch];
    }
  }

  /* Window-amplitude gate.  A latched window whose loudest channel never rose
     above min_peak (relative to the window's own pre-roll baseline) is a soft
     or incidental event, not a strike worth positioning or sounding.  This is
     separate from min_amp, the instantaneous trigger floor; the trigger can
     still latch on a sharp but weak edge.  Diagnostic captures are calibration
     data and always pass.  0 disables the gate. */
  if (!w->diagnostic && (g_tuning.min_peak != 0U)
      && (cur_max <= g_tuning.min_peak))
  {
    too_weak = true;
  }

  /* 1. Onsets.  The threshold is a fraction of the channel's own peak plus a
        noise floor, so a soft and a hard strike resolve the same phase. */
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    uint32_t noise = 0U;
    uint32_t threshold;
    uint16_t crossing;

    for (uint16_t i = 0U; i < HIT_ONSET_START; i++)
    {
      uint32_t d = (uint32_t)HIT_ABS((int32_t)w->data[ch][i] - w->base[ch]);
      if (d > noise)
      {
        noise = d;
      }
    }

    threshold = (uint32_t)w->peak_rel[ch] / 4U;
    if (((uint32_t)((float)noise * g_tuning.noise_sigma)) > threshold)
    {
      threshold = (uint32_t)((float)noise * g_tuning.noise_sigma);
    }
    if ((float)threshold < g_tuning.noise_floor_min)
    {
      threshold = (uint32_t)g_tuning.noise_floor_min;
    }

    crossing = first_crossing(w->data[ch], w->base[ch], threshold, &fine[ch]);
    if (crossing == HIT_ONSET_NONE)
    {
      continue;
    }

    seen[ch] = true;
    result.onset[ch] = crossing;

    fine[ch] -= g_tuning.onset_offset[ch];

    if (ch < HIT_CH)
    {
      if ((n == 0U) || (fine[ch] < earliest))
      {
        earliest = fine[ch];
      }
      n++;
    }
  }

  /* 2. Arrival offsets relative to the earliest perimeter arrival.  If no
        perimeter channel crossed, the earliest auxiliary arrival is the
        reference so the centre still has a meaningful zero. */
  if (n > 0U)
  {
    for (uint8_t ch = 0U; ch < BUF_CH; ch++)
    {
      if (seen[ch])
      {
        const float d = fine[ch] - earliest;
        result.tdoa[ch] = (int16_t)((d < 0.0f) ? (d - 0.5f) : (d + 0.5f));
      }
    }
  }
  else
  {
    float anchor = 0.0f;
    bool  have = false;

    for (uint8_t ch = 0U; ch < BUF_CH; ch++)
    {
      if (seen[ch] && (!have || (fine[ch] < anchor)))
      {
        anchor = fine[ch];
        have = true;
      }
    }
    if (have)
    {
      for (uint8_t ch = 0U; ch < BUF_CH; ch++)
      {
        if (seen[ch])
        {
          const float d = fine[ch] - anchor;
          result.tdoa[ch] = (int16_t)((d < 0.0f) ? (d - 0.5f) : (d + 0.5f));
        }
      }
    }
  }

  /* 3. Centre first half-wave, from the first lobe after the trigger.  Only
        measure it when the feature is enabled; the field stays 0 otherwise. */
#if HALFWAVE_FUSION
  if (halfwave_fusion_enabled())
  {
    result.half_wave_q8 = half_wave_q8(w->data[HIT_CENTRE_CH],
                                       w->base[HIT_CENTRE_CH],
                                       w->peak_rel[HIT_CENTRE_CH],
                                       (w->clipped & (1U << HIT_CENTRE_CH)) != 0U);
  }
#endif

  /* 4. Position fix.  The four perimeter channels are the primary set.  If
        that is underdetermined or fails, retry with the centre sensor as a
        fifth point; the centre is never allowed to disturb a clean perimeter
        fix. */
  n_perim = n;
  centre_usable = seen[HIT_CENTRE_CH]
                  && ((w->clipped & (1U << HIT_CENTRE_CH)) == 0U)
                  && ((g_tuning.detector_flags
                       & TUNING_FLAG_CENTRE_TDOA_OFF) == 0U);
  if (centre_usable && (n_perim > 0U)
      && ((fine[HIT_CENTRE_CH] - earliest) > HIT_CENTRE_MAX_LATE))
  {
    centre_usable = false;
  }

  solved = false;
  result.valid = false;

  if (n_perim >= 3U)
  {
    n_used = build_tdoa_set(seen, fine,
                            (uint8_t)((1U << HIT_CH) - 1U),
                            w->clipped, points, dist_mm, &ref);
    if (n_used >= 3U)
    {
      tdoa_config_t cfg;

      cfg.residual_gate_mm = g_tuning.residual_gate_mm;
      cfg.step_clamp_mm    = g_tuning.step_clamp_mm;
      cfg.iterations       = g_tuning.iterations;

      solved = tdoa_solve(points, n_used, ref, dist_mm, &cfg, &fix);
      if (solved)
      {
        result.iterations  = fix.iterations;
        result.residual_mm = (uint16_t)(fix.residual_mm + 0.5f);
      }
    }
  }

  if (!solved && centre_usable)
  {
    uint8_t cref = 0U;
    uint8_t cn;

    cn = build_tdoa_set(seen, fine,
                        (uint8_t)((1U << BUF_CH) - 1U),
                        w->clipped, points, dist_mm, &cref);
    if (cn >= 3U)
    {
      tdoa_fix_t cfix = {0};
      tdoa_config_t cfg;

      cfg.residual_gate_mm = g_tuning.residual_gate_mm;
      cfg.step_clamp_mm    = g_tuning.step_clamp_mm;
      cfg.iterations       = g_tuning.iterations;

      if (tdoa_solve(points, cn, cref, dist_mm, &cfg, &cfix)
          && (cfix.radius_mm <= HIT_HEAD_RADIUS_MM))
      {
        /* A centre-inclusive 3-point solve is exactly determined, so the
           residual cannot reject a bad centre onset.  Keep it only when it
           lands on the head; otherwise the two-onset hyperbola is safer. */
        fix = cfix;
        solved = true;
        result.iterations  = cfix.iterations;
        result.residual_mm = (uint16_t)(cfix.residual_mm + 0.5f);
      }
    }
  }

  /* An arrival at the end of the window was cut off: still solvable, but the
     fix is only a guess. */
  {
    const uint16_t limit = (g_tuning.onset_edge < BUF_WINDOW)
                           ? (uint16_t)(BUF_WINDOW - g_tuning.onset_edge)
                           : 0U;

    for (uint8_t ch = 0U; ch < BUF_CH; ch++)
    {
      if (seen[ch] && (result.onset[ch] > limit))
      {
        edge_cut = true;
        break;
      }
    }
  }

  /* Ring-down veto.  A window latched out of the previous strike's ringing tail
     is a continuation, not a new attack: the head never stops moving, so the
     pre-roll swings as far as the window itself.  Such a window still solves to
     a plausible point somewhere on the head (a head mode is coherent across the
     sensors, and with only three crossings the residual gate cannot reject it),
     which is why it shows up as a second event at an unrelated position.  Veto
     it before it reaches MIDI or the zone map; it still goes out on USB, flagged
     invalid, so the host can count what was dropped. */
  if (!w->diagnostic && s_prev_window.valid)
  {
    const int32_t since = (int32_t)(w->start - s_prev_window.start);

    /* Only windows that follow a recent accepted window can be a continuation,
       and never one that is clearly louder: an accent landing on a ringing head
       is a new, stronger attack. */
    if ((since >= 0) && (since <= (int32_t)HIT_ECHO_GUARD)
        && (((uint32_t)cur_max * HIT_ECHO_GROW_DEN)
            < ((uint32_t)s_prev_window.peak_max * HIT_ECHO_GROW_NUM)))
    {
      uint8_t voters = 0U;
      uint8_t loud = 0U;

      /* Majority vote over every captured channel.  It deliberately does not
         require a crossing: a smooth continuation carries a large pre-roll
         swing, which inflates its own onset threshold (noise * noise_sigma), so
         the worst duplicates cross on *no* channel and still get a position -
         the centre fallback.  A railed channel carries no ratio and a channel
         whose whole window is barely above the noise carries no evidence, so
         both stay neutral. */
      for (uint8_t ch = 0U; ch < BUF_CH; ch++)
      {
        if ((w->pre_p2p[ch] < HIT_ECHO_MIN_SWING)
            || ((result.clipped & (uint8_t)(1U << ch)) != 0U))
        {
          continue;
        }

        voters++;
        if (((uint32_t)w->pre_p2p[ch] * HIT_ECHO_SWING_DEN)
            > ((uint32_t)w->peak_rel[ch] * HIT_ECHO_SWING_NUM))
        {
          loud++;
        }
      }

      /* No voter means no evidence of a continuation: never veto on silence. */
      if ((voters >= 2U) && (((uint32_t)loud * 2U) > (uint32_t)voters))
      {
        echo = true;
      }
    }
  }

  /* Chained against every playing window, vetoed or not, so a tail that keeps
     latching stays one burst.  Diagnostic captures are not strikes and must not
     become the reference. */
  if (!w->diagnostic)
  {
    s_prev_window.start    = w->start;
    s_prev_window.peak_max = cur_max;
    s_prev_window.valid    = true;
  }

  /* Every real window gets a position.  A clean solve is used as is; a solve
     that missed the residual gate, an arrival cut off by the window edge, or a
     fix outside the head is repaired and flagged low confidence; fewer than
     three crossings fall back to a bearing+radius guess.  Only a ring-down
     window is refused, because it is not a strike, and a window below the
     min_peak amplitude gate is refused so a soft event never becomes a guess. */
  if (echo || too_weak)
  {
    result.valid    = false;
    result.low_conf = false;
    result.zone     = HIT_ZONE_NONE;
  }
  else
  {
    float gx = 0.0f;
    float gy = 0.0f;
    bool  low = true;
    bool  have = false;

    if (solved)
    {
      gx  = fix.x_mm;
      gy  = fix.y_mm;
      low = edge_cut;
      have = true;
    }
    else if ((n_perim >= 3U) && isfinite(fix.x_mm) && isfinite(fix.y_mm))
    {
      /* The solver returned its best attempt even though it missed the gate. */
      gx  = fix.x_mm;
      gy  = fix.y_mm;
      low = true;
      have = true;
    }
    else if (two_onset_position(seen, fine, result.peak, n_perim,
                                centre_usable, result.half_wave_q8,
                                w->start, &gx, &gy))
    {
      low = true;
      have = true;
    }
    else if (last_fix_matches(w->start, result.peak, &gx, &gy))
    {
      low = true;
      have = true;
    }

    if (!have)
    {
      guess_position(&result, &gx, &gy);
      low = true;
    }

    {
      float gr = sqrtf((gx * gx) + (gy * gy));

      if (!isfinite(gr))
      {
        gx = 0.0f;
        gy = 0.0f;
        gr = 0.0f;
        low = true;
      }
      if (gr > HIT_HEAD_RADIUS_MM)
      {
        /* Outside the head: clamp to the rim, which is the outermost zone. */
        const float scale = HIT_HEAD_RADIUS_MM / gr;

        gx *= scale;
        gy *= scale;
        gr  = HIT_HEAD_RADIUS_MM;
        low = true;
      }

      result.x_mm      = (int16_t)((gx < 0.0f) ? (gx - 0.5f) : (gx + 0.5f));
      result.y_mm      = (int16_t)((gy < 0.0f) ? (gy - 0.5f) : (gy + 0.5f));
      result.radius_mm = (uint16_t)(gr + 0.5f);
      result.valid     = true;
      result.low_conf  = low;
      /* Use the values actually reported, so the DH zone, the host band and
         any future MIDI layer using result.zone cannot disagree at a band
         boundary. */
      result.zone      = hit_zone_of((float)result.x_mm,
                                     (float)result.y_mm,
                                     (float)result.radius_mm);
    }
  }

#if HALFWAVE_FUSION
  /* TDOA is trusted inside HALFWAVE_TDOA_MIN_MM..HALFWAVE_TDOA_MAX_MM.  Only
     when the TDOA radius is outside that range does the centre half-wave act
     as a fallback.  The curve is chosen from the TDOA bearing; it is monotone
     only inside HALFWAVE_BAND_*, and the point moves along the same bearing so
     the reported x/y, radius and zone all agree.  If the half-wave is not
     usable, the TDOA radius stands. */
  if (result.valid && !w->diagnostic && halfwave_fusion_enabled()
      && (result.clipped & (1U << HIT_CENTRE_CH)) == 0U
      && ((result.radius_mm < HALFWAVE_TDOA_MIN_MM)
          || (result.radius_mm > HALFWAVE_TDOA_MAX_MM)))
  {
    const halfwave_model_t *model =
        halfwave_model_for_bearing((float)result.x_mm, (float)result.y_mm);

    if (halfwave_width_in_model(model, result.half_wave_q8))
    {
      uint16_t half_mm = halfwave_lookup(model, result.half_wave_q8);

      if (half_mm > (uint16_t)HIT_HEAD_RADIUS_MM)
      {
        half_mm = (uint16_t)HIT_HEAD_RADIUS_MM;
      }

      if ((half_mm >= HALFWAVE_BAND_MIN_MM)
          && (half_mm <= HALFWAVE_BAND_MAX_MM))
      {
        const float scale = (float)half_mm / (float)result.radius_mm;

        result.x_mm = (int16_t)((float)result.x_mm * scale
                                + ((result.x_mm < 0) ? -0.5f : 0.5f));
        result.y_mm = (int16_t)((float)result.y_mm * scale
                                + ((result.y_mm < 0) ? -0.5f : 0.5f));
        result.radius_mm = half_mm;
        result.zone = hit_zone_of((float)result.x_mm, (float)result.y_mm,
                                  (float)half_mm);
      }
    }
  }
#endif /* HALFWAVE_FUSION */

  if (!w->diagnostic)
  {
    apply_direction_scale(&result);
  }

  /* Remember the last clean solver fix for the short-window fallback.  Guesses
     never seed it, so a run of low-confidence hits cannot reinforce itself. */
  if (!echo && !w->diagnostic && result.valid && !result.low_conf)
  {
    s_last_clean.start     = w->start;
    s_last_clean.x_mm      = result.x_mm;
    s_last_clean.y_mm      = result.y_mm;
    s_last_clean.radius_mm = result.radius_mm;
    s_last_clean.zone      = result.zone;
    s_last_clean.valid     = true;
  }

  /* MIDI goes out before the telemetry: a note must never queue behind a CDC
     hit event, let alone a waveform tail.  Velocity is the mean of the
     unclipped perimeter peaks, scaled into the 0..2047 range the MIDI module
     maps to 1..127.  A strike on a sensor rails that channel (2-20x the
     others), so clipped channels are excluded and velocity follows the quiet
     ones.  Ring-down windows have no position and are silently dropped. */
  if (result.valid && !w->diagnostic && (result.zone != HIT_ZONE_NONE))
  {
    uint32_t sum = 0U;
    uint8_t  n = 0U;

    for (uint8_t ch = 0U; ch < HIT_CH; ch++)
    {
      if ((result.clipped & (1U << ch)) == 0U)
      {
        sum += result.peak[ch];
        n++;
      }
    }

    if (n != 0U)
    {
      uint32_t level = (sum / n) * HIT_VEL_SCALE;

      if (level > 2047U)
      {
        level = 2047U;
      }
      uint8_t note = 0U;
      uint8_t velocity = 0U;
      uint8_t channel = 1U;
      const uint32_t midi_start_us = latency_now_us();

      if (midi_hit(result.zone, (uint16_t)level, &note, &velocity, &channel))
      {
        const uint32_t note_us = latency_now_us();
        const uint32_t midi_us = note_us - midi_start_us;
        const uint32_t note_sample = buf_written();
        const uint32_t trigger_sample = w->start + BUF_PRE_ROLL;
        const uint8_t flags = result.low_conf
            ? USB_LATENCY_FLAG_LOW_CONF : 0U;

        if (s_trigger_us != 0U)
        {
          usb_stream_latency(w->start, trigger_sample, s_trigger_us,
                             note_us, note_us - s_trigger_us, note_sample,
                             midi_us, flags, note, velocity, result.zone,
                             channel, n_perim);
        }
      }
    }
  }

  usb_stream_submit(&result, w);
}







