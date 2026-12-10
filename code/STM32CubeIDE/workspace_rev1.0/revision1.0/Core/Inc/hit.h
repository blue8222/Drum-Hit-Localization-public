/**
  ******************************************************************************
  * @file    hit.h
  * @brief   Hit detection, onset refinement and position fix.
  *
  * Split across two contexts on purpose:
  *
  *   hit_chunk()  runs in the DMA interrupt, 3.1 kHz total.  It only tracks a
  *                peak envelope against a slow noise floor and calls
  *                buf_latch().  Nothing here may block or allocate.
  *
  *   hit_window() runs from buf_poll() in the main loop on a latched, complete
  *                10.24 ms window.  It refines each channel's onset, turns the
  *                differences into path lengths, solves for the position and
  *                hands the result to the USB transport.
  *
  * Onsets are first threshold crossings, not peaks: the calibration run showed
  * the nearest channel saturates on a normal strike, so amplitude carries no
  * usable position information.
  ******************************************************************************
  */
#ifndef HIT_H
#define HIT_H

#include <stdbool.h>
#include <stdint.h>

#include "buf.h"

/* Sensor count actually used for a fix.  buf.h owns the channel count. */
typedef struct
{
  uint32_t start;              /* absolute index of window[0]                  */
  uint16_t onset[BUF_CH];      /* first crossing, samples into the window      */
  int16_t  tdoa[BUF_CH];       /* arrival offset vs the earliest channel       */
  uint16_t peak[BUF_CH];       /* window peak, from buf_window_t               */
  uint16_t residual_mm;        /* solver RMS residual, 0xFFFF if no fix        */
  int16_t  x_mm;               /* solver position, valid flag says whether     */
  int16_t  y_mm;
  uint16_t radius_mm;          /* distance from the array centre               */
  uint8_t  zone;               /* HIT_ZONE_*                                   */
  uint8_t  iterations;
  uint8_t  clipped;            /* bit ch set if buf_window_t says railed       */
  bool     valid;              /* solver converged within the residual gate    */
} hit_result_t;

#define HIT_ONSET_NONE  0xFFFFU

/** Clear detector state.  Call once, after buf_init(). */
void hit_init(void);

/** Peak-envelope trigger.  Interrupt context, must stay short. */
void hit_chunk(uint8_t ch, uint32_t abs_index, const uint16_t *samples);

/** Refine onsets, solve, emit.  Main loop only, never from an interrupt. */
void hit_window(const buf_window_t *w);

#endif /* HIT_H */
