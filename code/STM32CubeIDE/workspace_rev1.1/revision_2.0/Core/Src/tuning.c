/**
  ******************************************************************************
  * @file    tuning.c
  * @brief   Runtime tuning block: calibrated defaults, flash persistence and
  *          reset.  See tuning.h.
  *
  * hit_geom.h keeps the calibration results in static const arrays, so every
  * translation unit that includes it gets a private copy.  This is the only
  * place that reads them after start-up; hit.c works from g_tuning instead.
  *
  * On the five-channel layout the auxiliary input (channel HIT_CH) has no
  * geometry: its sensor_x/sensor_y stay at the origin and only its onset offset
  * is carried, so tuning_cmd can still trim the aux telemetry.
  *
  * Persistence uses the last page of flash bank 1 (2 KB at 0x0803F800 on the
  * 512 KB G473CE).  The application image is far below it.  A record is valid
  * only when the magic, version, size and CRC all match; otherwise startup
  * falls back to the calibrated defaults.  A firmware mass erase also clears
  * the record, which is expected.
  *
  * The record version is bumped whenever tuning_t changes shape, because the
  * page outlives a reflash and an older record must not be reinterpreted.
  ******************************************************************************
  */

#include "main.h"
#include "tuning.h"
#include "hit.h"
#include "hit_geom.h"
#include "tdoa.h"

#include <stddef.h>
#include <string.h>

/* Detector defaults, formerly #define'd in hit.c. */
#define TUNING_TRIG_MARGIN_DEFAULT        6U
#define TUNING_HOLDOFF_SAMPLES_DEFAULT   (2U * BUF_WINDOW)   /* 20.48 ms: no ring-down retrigger */
#define TUNING_NOISE_SIGMA_DEFAULT       5.0f
#define TUNING_NOISE_FLOOR_MIN_DEFAULT   12.0f   /* counts, ~10 mV */
#define TUNING_MIN_AMP_DEFAULT           24U     /* codes, ~1% of full scale */
#define TUNING_MIN_PEAK_DEFAULT           0U     /* 0 = window amplitude gate off */
/* Centre sensor timing is not in the four-channel fit; 20 samples is the
   median of the half-wave grid pass and keeps the 3-point fallback within a
   couple of mm of the perimeter fix.  Override with SET OFFSET 4. */
#define TUNING_CENTRE_ONSET_OFFSET_DEFAULT 20.0f
#define TUNING_ONSET_EDGE_DEFAULT        24U

/* Last page of bank 1: 0x08000000 + 127 * 2 KB.  The code image is ~50 KB,
   so this page is safely outside the application. */
#define TUNING_FLASH_ADDR      0x0803F800UL
#define TUNING_FLASH_PAGE      127U
#define TUNING_FLASH_MAGIC     0x544E4731UL   /* 'TNG1' */
#define TUNING_FLASH_VERSION   9U             /* 9: window-amplitude gate (min_peak) */

typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t size;
  uint32_t checksum;
  uint8_t  payload[sizeof(tuning_t)];
} tuning_record_t;

#define TUNING_RECORD_SIZE ((sizeof(tuning_record_t) + 7U) & ~7U)
_Static_assert(TUNING_RECORD_SIZE <= FLASH_PAGE_SIZE,
               "tuning record must fit one flash page");

static uint8_t s_record[TUNING_RECORD_SIZE] __attribute__((aligned(8)));

volatile tuning_t g_tuning;

/* Persistence state reported in the tuning ('D','T') frame.  Not part of the
   saved record: it describes this boot, not the flash contents. */
static bool s_loaded;               /* a saved record was restored         */
static bool s_dirty;                /* g_tuning changed since the last SAVE */

/* --------------------------------------------------------------- helpers -- */

static uint32_t tuning_crc32(const uint8_t *data, uint32_t length)
{
  uint32_t crc = 0xFFFFFFFFU;

  for (uint32_t i = 0U; i < length; i++)
  {
    crc ^= data[i];
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
      crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
    }
  }

  return ~crc;
}

static void tuning_defaults(void)
{
  const tdoa_config_t cfg = TDOA_CONFIG_DEFAULT;

  g_tuning.speed_mm_s = HIT_SPEED_MM_PER_S;

  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    if (ch < HIT_CH)
    {
      g_tuning.sensor_x[ch]     = s_sensor[ch].x_mm;
      g_tuning.sensor_y[ch]     = s_sensor[ch].y_mm;
      g_tuning.onset_offset[ch] = s_onset_offset_samples[ch];
      g_tuning.peak_gain_q8[ch] = s_peak_gain_q8[ch];
    }
    else
    {
      /* Auxiliary input: captured and reported, and used as the centre
         sensor in the underdetermined TDOA fallback. */
      g_tuning.sensor_x[ch]     = 0.0f;
      g_tuning.sensor_y[ch]     = 0.0f;
      g_tuning.onset_offset[ch] = TUNING_CENTRE_ONSET_OFFSET_DEFAULT;
      g_tuning.peak_gain_q8[ch] = HIT_GAIN_DEFAULT_Q8;
    }
  }

  g_tuning.residual_gate_mm = cfg.residual_gate_mm;
  g_tuning.step_clamp_mm    = cfg.step_clamp_mm;
  g_tuning.iterations       = cfg.iterations;

  g_tuning.trig_margin     = TUNING_TRIG_MARGIN_DEFAULT;
  g_tuning.holdoff_samples = TUNING_HOLDOFF_SAMPLES_DEFAULT;
  g_tuning.detector_flags  = TUNING_FLAG_FLAGS_VALID;

  g_tuning.noise_sigma     = TUNING_NOISE_SIGMA_DEFAULT;
  g_tuning.noise_floor_min = TUNING_NOISE_FLOOR_MIN_DEFAULT;
  g_tuning.onset_edge      = TUNING_ONSET_EDGE_DEFAULT;
  g_tuning.min_amp         = TUNING_MIN_AMP_DEFAULT;
  g_tuning.min_peak        = TUNING_MIN_PEAK_DEFAULT;

  for (uint8_t dir = 0U; dir < TUNING_DIRECTION_COUNT; dir++)
  {
    g_tuning.direction_scale_q8[dir] = TUNING_DIR_SCALE_DEFAULT_Q8;
  }

  for (uint8_t i = 0U; i < TUNING_ZONE_RADII_MAX; i++)
  {
    g_tuning.radial_zone_mm10[i] = 0U;
  }

  g_tuning.zone_width_mm = HIT_ZONE_WIDTH_MM;
  g_tuning.zone_count    = (uint8_t)HIT_ZONE_COUNT;

  /* MIDI defaults: eight zones would be arbitrary, so start from the same
     count the radial zones use, GM kick as zone 0 on the GM drum channel.
     All of it is runtime changeable (SET MAP/DIV/NOTE/CHAN/MIDI). */
  g_tuning.map          = TUNING_MAP_RADIAL;
  g_tuning.divisions    = (uint8_t)HIT_ZONE_COUNT;
  g_tuning.note_base    = 36U;
  g_tuning.midi_channel = 10U;
  g_tuning.midi_enable  = 1U;

  /* Defaults are the canonical fallback, so there is nothing to save and no
     saved record is in force any more (RESET erased it). */
  s_loaded = false;
  s_dirty  = false;
}

/* A saved record is only trusted when the numbers inside it are plausible;
   the CRC covers bit rot, not a record written by a different build. */
static bool tuning_sane(const tuning_t *t)
{
  if ((t->speed_mm_s < 1000.0f) || (t->speed_mm_s > 150000.0f))
  {
    return false;
  }
  if ((t->iterations < 1U) || (t->iterations > 30U))
  {
    return false;
  }
  if (t->zone_count < 1U)
  {
    return false;
  }
  if ((t->zone_width_mm < 1.0f) || (t->zone_width_mm > 100.0f))
  {
    return false;
  }
  if (t->onset_edge > BUF_WINDOW)
  {
    return false;
  }
  if (t->min_peak > 4095U)
  {
    return false;
  }

  for (uint8_t dir = 0U; dir < TUNING_DIRECTION_COUNT; dir++)
  {
    if ((t->direction_scale_q8[dir] < TUNING_DIR_SCALE_MIN_Q8) ||
        (t->direction_scale_q8[dir] > TUNING_DIR_SCALE_MAX_Q8))
    {
      return false;
    }
  }

  if ((t->detector_flags & TUNING_FLAG_CUSTOM_RADII) != 0U)
  {
    const uint16_t head10 =
        (uint16_t)((HIT_HEAD_RADIUS_MM * 10.0f) + 0.5f);

    if (t->divisions < 2U)
    {
      return false;
    }
    for (uint8_t i = 0U; i < (uint8_t)(t->divisions - 1U); i++)
    {
      if ((t->radial_zone_mm10[i] == 0U) ||
          (t->radial_zone_mm10[i] > head10))
      {
        return false;
      }
      if ((i > 0U) && (t->radial_zone_mm10[i] <= t->radial_zone_mm10[i - 1U]))
      {
        return false;
      }
    }
  }

  /* MIDI mapping must be usable as configured: a zero division count would
     divide by zero in hit_zone_of(). */
  if ((t->map > TUNING_MAP_SLICES) ||
      (t->divisions < 1U) || (t->divisions > 32U) ||
      (t->note_base > 127U) ||
      (t->midi_channel < 1U) || (t->midi_channel > 16U) ||
      (t->midi_enable > 1U))
  {
    return false;
  }

  /* Channel skew is well under a millisecond; a larger offset means the record
     was written by a different setup, not that it is a calibration result.
     tuning_cmd.c enforces the same bound so a value it accepts can never make
     the whole saved record unusable on the next boot. */
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    if ((t->onset_offset[ch] < -100.0f) || (t->onset_offset[ch] > 100.0f))
    {
      return false;
    }
    /* Q8 capture gain: 0.25x .. 4.0x.  A zero or wild value would silence or
       saturate the detector for that channel. */
    if ((t->peak_gain_q8[ch] < HIT_GAIN_MIN_Q8) ||
        (t->peak_gain_q8[ch] > HIT_GAIN_MAX_Q8))
    {
      return false;
    }
    if ((t->sensor_x[ch] < -300.0f) || (t->sensor_x[ch] > 300.0f) ||
        (t->sensor_y[ch] < -300.0f) || (t->sensor_y[ch] > 300.0f))
    {
      return false;
    }
  }

  return true;
}

/* ------------------------------------------------------------ persistence -- */

bool tuning_erase_saved(void)
{
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t page_error = 0U;
  HAL_StatusTypeDef status;

  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.Banks     = FLASH_BANK_1;
  erase.Page      = TUNING_FLASH_PAGE;
  erase.NbPages   = 1U;

  status = HAL_FLASHEx_Erase(&erase, &page_error);
  HAL_FLASH_Lock();

  return status == HAL_OK;
}

bool tuning_save(void)
{
  tuning_t snapshot;
  tuning_record_t *record = (tuning_record_t *)s_record;
  uint32_t offset;

  memcpy(&snapshot, (const void *)&g_tuning, sizeof(snapshot));

  memset(s_record, 0, sizeof(s_record));
  record->magic    = TUNING_FLASH_MAGIC;
  record->version  = TUNING_FLASH_VERSION;
  record->size     = (uint16_t)sizeof(tuning_t);
  memcpy(record->payload, &snapshot, sizeof(snapshot));
  record->checksum = tuning_crc32(record->payload, sizeof(snapshot));

  if (!tuning_erase_saved())
  {
    return false;
  }

  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

  for (offset = 0U; offset < TUNING_RECORD_SIZE; offset += 8U)
  {
    uint64_t word;

    memcpy(&word, &s_record[offset], sizeof(word));
    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                          TUNING_FLASH_ADDR + offset, word) != HAL_OK)
    {
      HAL_FLASH_Lock();
      return false;
    }
  }

  HAL_FLASH_Lock();

  /* Read back the header as a cheap programming sanity check. */
  if (((const tuning_record_t *)TUNING_FLASH_ADDR)->magic == TUNING_FLASH_MAGIC)
  {
    /* RAM now matches flash: the readback frame can drop its dirty bit. */
    s_dirty = false;
    return true;
  }

  return false;
}

bool tuning_load(void)
{
  const tuning_record_t *record =
      (const tuning_record_t *)TUNING_FLASH_ADDR;
  tuning_t snapshot;
  uint16_t payload_size;
  uint16_t copy_size;
  bool legacy;

  if (record->magic != TUNING_FLASH_MAGIC)
  {
    return false;
  }

  if (record->version == TUNING_FLASH_VERSION)
  {
    if (record->size != (uint16_t)sizeof(tuning_t))
    {
      return false;
    }
    payload_size = (uint16_t)sizeof(tuning_t);
    copy_size    = payload_size;
    legacy       = false;
  }
  else if (record->version == (TUNING_FLASH_VERSION - 1U))
  {
    /* v8 saved before min_peak existed.  Its payload is a prefix of the new
       tuning_t; copy the common fields and default the appended gate.  The
       recorded size may include the old struct's tail padding, so the CRC is
       checked over the size the record actually carries. */
    if ((record->size < (uint16_t)offsetof(tuning_t, min_peak))
        || (record->size > (uint16_t)sizeof(tuning_t)))
    {
      return false;
    }
    payload_size = record->size;
    copy_size    = (uint16_t)offsetof(tuning_t, min_peak);
    legacy       = true;
  }
  else
  {
    return false;
  }

  if (record->checksum != tuning_crc32(record->payload, payload_size))
  {
    return false;
  }

  memset(&snapshot, 0, sizeof(snapshot));
  memcpy(&snapshot, record->payload, copy_size);
  if (legacy)
  {
    snapshot.min_peak = TUNING_MIN_PEAK_DEFAULT;
  }

  if (!tuning_sane(&snapshot))
  {
    return false;
  }

  /* min_amp was added in the struct's former tail padding, so records saved
     before it existed carry 0 there.  Treat that (and any out-of-range value)
     as the compile-time default instead of rejecting the whole record and
     losing the TDOA calibration. */
  if ((snapshot.min_amp < 1U) || (snapshot.min_amp > 4095U))
  {
    snapshot.min_amp = TUNING_MIN_AMP_DEFAULT;
  }

  /* detector_flags was also former padding.  A record without the valid bit
     predates the field, so default to half-wave enabled. */
  if ((snapshot.detector_flags & TUNING_FLAG_FLAGS_VALID) == 0U)
  {
    snapshot.detector_flags = TUNING_FLAG_FLAGS_VALID;
  }
  else
  {
    snapshot.detector_flags &= TUNING_FLAG_MASK;
  }

  /* Records written before the centre channel joined the fallback carry 0
     here.  That is not a real calibration, so use the fitted default. */
  if (snapshot.onset_offset[HIT_CENTRE_CH] == 0.0f)
  {
    snapshot.onset_offset[HIT_CENTRE_CH] =
        TUNING_CENTRE_ONSET_OFFSET_DEFAULT;
  }

  memcpy((void *)&g_tuning, &snapshot, sizeof(snapshot));

  /* A restored record is what the next SAVE would write again. */
  s_loaded = true;
  s_dirty  = false;
  return true;
}

/* ------------------------------------------------------------------ API ---- */

void tuning_init(void)
{
  tuning_defaults();
  (void)tuning_load();
}

void tuning_reset(void)
{
  tuning_defaults();
  (void)tuning_erase_saved();
}

bool tuning_record_loaded(void)
{
  return s_loaded;
}

bool tuning_dirty(void)
{
  return s_dirty;
}

void tuning_mark_dirty(void)
{
  s_dirty = true;
}
