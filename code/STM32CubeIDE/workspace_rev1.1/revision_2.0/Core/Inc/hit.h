/**
  ******************************************************************************
  * @file    hit.h
  * @brief   Hit detection, onset refinement and position fix.
  *
 * Both stages run from buf_poll() in the main loop:
 *
 *   hit_chunk()  scans every sample of a committed 128-sample chunk.  A
 *                per-channel slow baseline and noise estimate feed a slope +
 *                level test, so a one-sample piezo impulse is seen while a
 *                slow press or drift is not.  A trigger only requests a
 *                window; nothing is solved here.
 *
 *   hit_window() runs on a completed 10.24 ms window.  It finds each channel's
 *                first peak-relative crossing, turns the TDOA differences into
 *                path lengths, solves for the position, and measures the
 *                centre channel's first half-wave.  A window that follows a
 *                recent accepted one and whose pre-roll swings as far as the
 *                window itself is a continuation of the previous strike's
 *                ring-down; it is reported invalid instead of as a hit.  A real
 *                second stroke has a quiet run-up, so a flam still reports.  The
 *                auxiliary channel is not part of the primary perimeter TDOA
 *                set; it is used as a fifth point when that set is
 *                underdetermined, and its timing feeds the two-onset fallback.
 *
 * Onsets are peak-relative crossings, not fixed amplitude thresholds, so the
 * timing does not move with hit strength.  A diagnostic capture suppresses MIDI
 * and keeps the waveform tail; an ordinary hit stays compact.
  ******************************************************************************
  */
#ifndef HIT_H
#define HIT_H

#include <stdbool.h>
#include <stdint.h>

#include "buf.h"

/* Channels that take part in the position fix.  BUF_CH includes the auxiliary
   ADC1 input, which must be captured but must not bias the solve. */
#define HIT_CH          4U

/* The auxiliary input doubles as the centre sensor when one is fitted.  It is
   not part of the primary perimeter TDOA set, but it can be added as a fifth
   point when the perimeter is underdetermined, and its timing feeds the
   two-onset fallback.  Its waveform also gives a radial observable: the first
   half-wave shortens as the strike moves away from it. */
#define HIT_CENTRE_CH   HIT_CH

/* Per-channel telemetry covers every captured channel (TDOA + aux). */
typedef struct
{
  uint32_t start;              /* absolute index of window[0]                  */
  uint16_t onset[BUF_CH];      /* first crossing, samples into the window      */
  int16_t  tdoa[BUF_CH];       /* arrival offset vs the earliest TDOA channel  */
  uint16_t peak[BUF_CH];       /* window peak, from buf_window_t               */
  uint16_t residual_mm;        /* solver RMS residual, 0xFFFF if no fix        */
  int16_t  x_mm;               /* solver position, valid flag says whether     */
  int16_t  y_mm;
  uint16_t radius_mm;          /* distance from the array centre               */
  uint16_t half_wave_q8;       /* centre-sensor first half-wave, 1/8 samples;
                                  0 = not measured (clipped / no crossing)     */
  uint8_t  zone;               /* HIT_ZONE_*                                   */
  uint8_t  iterations;
  uint8_t  clipped;            /* bit ch set if buf_window_t says railed       */
  bool     valid;              /* position present (solved or guessed)         */
  bool     low_conf;           /* ... but not a clean fix (clamped/fallback)   */
} hit_result_t;

#define HIT_ONSET_NONE  0xFFFFU

/** Clear detector state.  Call once, after buf_init(). */
void hit_init(void);

/** Calibration-recording mode: detected hits latch a diagnostic window (debug
    waveform tail, MIDI suppressed).  Not persisted; OFF after a reboot. */
void hit_set_diag(bool on);

/** Peak-envelope trigger.  Interrupt context, must stay short. */
void hit_chunk(uint8_t ch, uint32_t abs_index, const uint16_t *samples);

/** Refine onsets, solve, emit.  Main loop only, never from an interrupt. */
void hit_window(const buf_window_t *w);

#endif /* HIT_H */
