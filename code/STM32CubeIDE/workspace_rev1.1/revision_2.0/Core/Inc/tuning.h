/**
  ******************************************************************************
  * @file    tuning.h
  * @brief   Mutable runtime TDOA/detector tuning block.
  *
  * The firmware used to build its sensor geometry, detector thresholds and TDOA
  * solver settings from compile-time constants.  This module holds a single RAM
  * copy of those parameters that can be changed at run time over the USB CDC
  * OUT endpoint (see tuning_cmd.c), then read by hit.c on the next hit.
  *
  * Arrays are indexed by capture channel and are BUF_CH long, so the auxiliary
  * input (channel HIT_CH) can carry its own onset offset for telemetry.  Only
  * the first HIT_CH entries are geometry: the auxiliary channel never enters
  * the position fix, and its sensor_x/sensor_y stay at the origin.
  *
  * This is runtime TDOA/detector tuning only.  There is no geometry warp: the
  * solver output is reported as-is.
  *
  * RAM + flash persistence: tuning_init() loads a valid saved record, otherwise
  * the calibrated compile-time defaults.  The SAVE command persists the current
  * block to the reserved flash page; RESET restores defaults and erases it.
  ******************************************************************************
  */
#ifndef TUNING_H
#define TUNING_H

#include <stdbool.h>
#include <stdint.h>

#include "buf.h"
#include "hit.h"

#ifdef __cplusplus
extern "C" {
#endif

/* MIDI zone mapping modes (g_tuning.map). */
#define TUNING_MAP_RADIAL   0U
#define TUNING_MAP_LINEAR   1U
#define TUNING_MAP_SLICES   2U

/* detector_flags bits.  The valid bit distinguishes a record written before
   this byte existed (it was struct padding, normally 0) from a live value. */
#define TUNING_FLAG_HALFWAVE_OFF   (1U << 0)  /* disable half-wave fusion */
#define TUNING_FLAG_CENTRE_TDOA_OFF (1U << 1) /* disable centre TDOA fallback */
#define TUNING_FLAG_CUSTOM_RADII   (1U << 2)  /* radial_zone_mm10 is valid */
#define TUNING_FLAG_FLAGS_VALID    (1U << 7)  /* detector_flags is meaningful */
#define TUNING_FLAG_MASK           (TUNING_FLAG_HALFWAVE_OFF | \
                                    TUNING_FLAG_CENTRE_TDOA_OFF | \
                                    TUNING_FLAG_CUSTOM_RADII | \
                                    TUNING_FLAG_FLAGS_VALID)

/* Maximum number of radial zone boundaries (one fewer than the 32-zone max). */
#define TUNING_ZONE_RADII_MAX      32U

/* Eight compass sectors in the same order as halfwave_model.h:
   E, NE, N, NW, W, SW, S, SE. */
#define TUNING_DIRECTION_COUNT      8U
#define TUNING_DIR_SCALE_DEFAULT_Q8 256U   /* 1.0 */
#define TUNING_DIR_SCALE_MIN_Q8     64U    /* 0.25 */
#define TUNING_DIR_SCALE_MAX_Q8     1024U  /* 4.0 */

typedef struct
{
  float speed_mm_s;
  float sensor_x[BUF_CH];
  float sensor_y[BUF_CH];
  float onset_offset[BUF_CH];
  uint16_t peak_gain_q8[BUF_CH];  /* per-channel capture gain, Q8, 256 = unity */
  float residual_gate_mm;
  float step_clamp_mm;
  uint8_t iterations;
  uint8_t detector_flags;         /* TUNING_FLAG_*; fills former padding */
  uint16_t trig_margin;           /* codes/sample above 3x the slope noise */
  uint32_t holdoff_samples;
  float noise_sigma;
  float noise_floor_min;
  uint16_t onset_edge;
  float zone_width_mm;
  uint8_t zone_count;

  /* Zone mapping and MIDI settings.  map: 0 = radial, 1 = left-to-right.
     The new MIDI layer consumes note_base/midi_channel/midi_enable. */
  uint8_t map;
  uint8_t divisions;      /* zones across the active axis, 1..32             */
  uint8_t note_base;      /* MIDI note for zone 0                            */
  uint8_t midi_channel;   /* 1..16                                           */
  uint8_t midi_enable;    /* 0 = silent                                      */

  /* Minimum instantaneous |x - base| needed to latch a hit, in ADC codes.
     This is the registration gate, separate from noise_floor_min (the onset
     threshold floor).  It occupies the struct's former tail padding, so
     sizeof(tuning_t) and the flash record layout are unchanged. */
  uint16_t min_amp;

  /* Per-direction outward radial scale, Q8 (256 = unchanged), indexed in
     halfwave_model.h sector order (E, NE, N, NW, W, SW, S, SE).  Applied by
     hit.c after the half-wave fusion and before the zone/MIDI decision. */
  uint16_t direction_scale_q8[TUNING_DIRECTION_COUNT];

  /* Custom radial zone boundaries in 0.1 mm units.  Entry i is the outer edge
     of zone i; the last zone extends to HIT_HEAD_RADIUS_MM.  Only the first
     divisions-1 entries are used when TUNING_FLAG_CUSTOM_RADII is set. */
  uint16_t radial_zone_mm10[TUNING_ZONE_RADII_MAX];

  /* Minimum window amplitude, in ADC codes relative to the window's own
     pre-roll baseline (peak_rel).  A latched window that never rises above
     this is a soft or incidental event: it is reported as invalid (no
     position, no MIDI) instead of becoming a low-confidence guess.  Distinct
     from min_amp, which gates the instantaneous trigger.  0 disables the
     gate.  Appended last so an older saved record stays a valid prefix. */
  uint16_t min_peak;
} tuning_t;

extern volatile tuning_t g_tuning;

/** Load the calibrated compile-time defaults into g_tuning. */
void tuning_init(void);

/** Restore the calibrated defaults and erase the saved tuning record. */
void tuning_reset(void);

/** Persist the current g_tuning to the reserved flash page.
    Erases and reprograms bank 1 while the CPU fetches from it, so execution
    stalls for the erase duration (~20-40 ms) and any window captured in that
    time is dropped (buf_dropped / buf_adc_errors climb).  Issue SAVE when not
    striking; it costs nothing at rest. */
bool tuning_save(void);

/** Load a valid saved record over g_tuning; false when no valid record. */
bool tuning_load(void);

/** Erase the saved tuning record (g_tuning is left alone). */
bool tuning_erase_saved(void);

/* Persistence state for the tuning readback frame.  Both flags are cleared by
   tuning_defaults(), so they describe the block the host would read back. */

/** True when tuning_load() restored a saved record at boot (or since). */
bool tuning_record_loaded(void);

/** True when g_tuning differs from the last SAVE (or from the defaults). */
bool tuning_dirty(void);

/** Note that g_tuning was modified by a successful SET. */
void tuning_mark_dirty(void);

#ifdef __cplusplus
}
#endif

#endif /* TUNING_H */
