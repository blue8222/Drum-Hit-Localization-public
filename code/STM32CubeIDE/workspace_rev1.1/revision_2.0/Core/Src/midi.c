/**
  ******************************************************************************
  * @file    midi.c
  * @brief   Zone -> note mapping and Note On/Off scheduling.  See midi.h.
  *
  * Note semantics are the ones the deleted stack established, so the host
  * contract (DP/DT, hit_view's NOTE/CHANNEL/MIDI controls) is unchanged:
  *
  *   note     = min(127, note_base + zone)
  *   channel  = 1..16 (status nibble is channel - 1)
  *   velocity = 1 + peak * 126 / 2047, never 0
  *   Note On is immediate; Note Off follows after MIDI_NOTE_MS from midi_poll.
  *
  * Eight voices.  A repeat of the same note is released first so the new
  * strike retriggers cleanly; when the table is full the voice that was about
  * to expire is stolen.
  ******************************************************************************
  */

#include "main.h"
#include "midi.h"
#include "tuning.h"

#include <stddef.h>

/* ------------------------------------------------------------- constants -- */

#define MIDI_CIN_NOTE_OFF    0x08U
#define MIDI_CIN_NOTE_ON     0x09U
#define MIDI_CABLE_0         0x00U

#define MIDI_STATUS_NOTE_OFF 0x80U
#define MIDI_STATUS_NOTE_ON  0x90U

#define MIDI_NOTE_MS         40U
#define MIDI_POLY            8U
#define MIDI_PEAK_FULL       2047U

/* Diagnostics: play a short note on channel 1 immediately after boot so the
   USB MIDI path can be checked without a working detector or an enabled
   tuning block.  Off in normal images; flip to 1 to build a test image. */
#ifndef MIDI_BOOT_TEST
#define MIDI_BOOT_TEST       0
#endif
#define MIDI_BOOT_INTERVAL   3000U
#define MIDI_BOOT_LEN_MS     200U
#define MIDI_BOOT_COUNT      0U   /* 0 = repeat until reset */

/* ---------------------------------------------------------------- state --- */

typedef struct
{
  uint32_t due;        /* HAL_GetTick() at which to send Note Off */
  uint8_t  note;
  uint8_t  channel;    /* 0..15, already offset                 */
  bool     active;
} midi_note_t;

static midi_note_t s_notes[MIDI_POLY];
static midi_send_fn s_send;

#if MIDI_BOOT_TEST
static bool     s_boot_on;
static uint8_t  s_boot_left;
static uint32_t s_boot_next;
static bool     s_boot_off;
static uint32_t s_boot_off_due;
#endif

/* -------------------------------------------------------------- helpers --- */

static bool send_event(uint8_t cin, uint8_t status, uint8_t data1,
                       uint8_t data2)
{
  uint8_t packet[4];

  if (s_send == NULL)
  {
    return false;
  }

  /* USB-MIDI 1.0 event packet byte 0: cable number in the high nibble, Code
     Index Number in the low nibble.  (cin << 4) puts the CIN in the cable
     field, which every host interprets as cable 9 / CIN 0 (zero-length) and
     silently drops. */
  packet[0] = (uint8_t)((MIDI_CABLE_0 << 4) | (cin & 0x0FU));
  packet[1] = status;
  packet[2] = data1;
  packet[3] = data2;

  return s_send(packet, 4U);
}

static uint8_t status_of(uint8_t base, uint8_t channel)
{
  return (uint8_t)(base | (channel & 0x0FU));
}

static uint8_t note_for_zone(uint8_t zone)
{
  const uint16_t note = (uint16_t)g_tuning.note_base + (uint16_t)zone;

  return (uint8_t)((note > 127U) ? 127U : note);
}

static void release(uint8_t slot)
{
  (void)send_event(MIDI_CIN_NOTE_OFF,
                   status_of(MIDI_STATUS_NOTE_OFF, s_notes[slot].channel),
                   s_notes[slot].note, 0U);
  s_notes[slot].active = false;
}

/* Release a slot already holding this note, and return a slot that is free
   to use (stealing the soonest-to-expire one if the table is full). */
static uint8_t take_slot(uint8_t note, uint8_t channel)
{
  uint8_t free_slot = MIDI_POLY;
  uint8_t oldest = 0U;

  for (uint8_t i = 0U; i < MIDI_POLY; i++)
  {
    if (!s_notes[i].active)
    {
      if (free_slot == MIDI_POLY)
      {
        free_slot = i;
      }
      continue;
    }

    if ((s_notes[i].note == note) && (s_notes[i].channel == channel))
    {
      release(i);
      if (free_slot == MIDI_POLY)
      {
        free_slot = i;
      }
      continue;
    }

    if ((int32_t)(s_notes[i].due - s_notes[oldest].due) < 0)
    {
      oldest = i;
    }
  }

  if (free_slot == MIDI_POLY)
  {
    /* Table full: cut the note that was about to end anyway. */
    release(oldest);
    free_slot = oldest;
  }

  return free_slot;
}

/* ----------------------------------------------------------------- API ---- */

void midi_init(midi_send_fn send)
{
  for (uint8_t i = 0U; i < MIDI_POLY; i++)
  {
    s_notes[i].due     = 0U;
    s_notes[i].note    = 0U;
    s_notes[i].channel = 0U;
    s_notes[i].active  = false;
  }

  s_send = send;

#if MIDI_BOOT_TEST
  s_boot_on      = true;
  s_boot_left    = MIDI_BOOT_COUNT;
  s_boot_next    = HAL_GetTick() + MIDI_BOOT_INTERVAL;
  s_boot_off     = false;
  s_boot_off_due = 0U;
#endif
}

bool midi_hit(uint8_t zone, uint16_t peak, uint8_t *note_out,
              uint8_t *velocity_out, uint8_t *channel_out)
{
  uint8_t  channel;
  uint8_t  channel_number;
  uint8_t  note;
  uint8_t  slot;
  uint32_t velocity;

  if ((g_tuning.midi_enable == 0U) || (s_send == NULL))
  {
    return false;
  }

  channel_number = g_tuning.midi_channel;
  if (channel_number < 1U)
  {
    channel_number = 1U;
  }
  if (channel_number > 16U)
  {
    channel_number = 16U;
  }
  channel = (uint8_t)(channel_number - 1U); /* status nibble is 0-based */

  if (peak > MIDI_PEAK_FULL)
  {
    peak = MIDI_PEAK_FULL;
  }
  velocity = 1U + (((uint32_t)peak * 126U) / MIDI_PEAK_FULL);
  if (velocity > 127U)
  {
    velocity = 127U;
  }

  note = note_for_zone(zone);
  slot = take_slot(note, channel);

  s_notes[slot].note     = note;
  s_notes[slot].channel  = channel;
  s_notes[slot].due      = HAL_GetTick() + MIDI_NOTE_MS;
  s_notes[slot].active   = true;

  if (note_out != NULL)
  {
    *note_out = note;
  }
  if (velocity_out != NULL)
  {
    *velocity_out = (uint8_t)velocity;
  }
  if (channel_out != NULL)
  {
    *channel_out = channel_number;
  }

  /* Note On goes out here, before the caller hands the same fix to telemetry,
     so the note is never queued behind a CDC backlog. */
  return send_event(MIDI_CIN_NOTE_ON,
                    status_of(MIDI_STATUS_NOTE_ON, channel),
                    s_notes[slot].note, (uint8_t)velocity);
}

void midi_poll(void)
{
  const uint32_t now = HAL_GetTick();

#if MIDI_BOOT_TEST
  /* Diagnostic note, independent of the tuning block and the detector. */
  if (s_boot_off && ((int32_t)(now - s_boot_off_due) >= 0))
  {
    (void)send_event(MIDI_CIN_NOTE_OFF, MIDI_STATUS_NOTE_OFF, 60U, 0U);
    s_boot_off = false;
  }

  if (s_boot_on && ((int32_t)(now - s_boot_next) >= 0))
  {
    (void)send_event(MIDI_CIN_NOTE_ON, MIDI_STATUS_NOTE_ON, 60U, 100U);
    s_boot_off     = true;
    s_boot_off_due = now + MIDI_BOOT_LEN_MS;
    s_boot_next    = now + MIDI_BOOT_INTERVAL;

    if (s_boot_left > 0U)
    {
      s_boot_left--;
      if (s_boot_left == 0U)
      {
        s_boot_on = false;
      }
    }
  }
#endif

  for (uint8_t i = 0U; i < MIDI_POLY; i++)
  {
    if (!s_notes[i].active)
    {
      continue;
    }

    if ((int32_t)(now - s_notes[i].due) >= 0)
    {
      release(i);
    }
  }
}

uint8_t midi_active(void)
{
  uint8_t count = 0U;

  for (uint8_t i = 0U; i < MIDI_POLY; i++)
  {
    if (s_notes[i].active)
    {
      count++;
    }
  }

  return count;
}
