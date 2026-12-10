/**
  ******************************************************************************
  * @file    tuning_cmd.c
  * @brief   ASCII command parser for the runtime tuning block. See tuning_cmd.h.
  *
  * Grammar (keywords are case sensitive, fields whitespace separated, lines end
  * with '\n'; '\r' is ignored):
  *
  *   SET SPEED <mm_s>
  *   SET SENSOR <ch> <x_mm> <y_mm>       ch < HIT_CH only
  *   SET OFFSET <ch> <samples>           every captured channel, aux included
  *   SET GAIN <ch> <factor>              0.25..4.0, stored Q8 (256 = unity)
  *   SET GATE <mm>
  *   SET CLAMP <mm>
  *   SET ITERS <n>
  *   SET TRIG <margin>
 *               trigger margin, in ADC codes per sample above 3x the measured
 *               slope noise (default 6).
  *   SET MINAMP <codes>                  1..4095, registration amplitude floor
 *               (default 24); distinct from SET FLOOR, the onset threshold.
 *   SET MINPEAK <codes>                 0..4095, minimum window amplitude over
 *               the pre-roll baseline; 0 disables (default).  A latched window
 *               below this is reported invalid (no position, no MIDI) instead
 *               of becoming a low-confidence guess.
  *   SET HALFWAVE ON|OFF                 enable/disable the centre half-wave
 *               fusion and fallback (TDOA fix is used unchanged when OFF)
  *   SET CENTRE ON|OFF                   allow the centre sensor as a TDOA
 *               fallback point (independent of HALFWAVE)
  *   SET HOLDOFF <samples>
  *   SET SIGMA <float>
  *   SET FLOOR <float>
  *   SET ONSET <edge>
  *   SET ZONE <width_mm> <count>
  *   SET MAP RADIAL|LINEAR
  *   SET DIV <1..32>
  *   SET NOTE <0..127>
  *   SET CHAN <1..16>
  *   SET MIDI ON|OFF
 *   GET TUNING  queue a 'D','T' readback frame with the live tuning block
 *   GET DETECTOR queue a 'D','X' readback frame with sigma/floor/trig/minamp/
 *               onset/holdoff
 *   GET PARAMS  queue a 'D','P' params frame now, bypassing the 1 Hz period
 *   CAPTURE     latch one complete window now and send a 'D','H' event with the
 *               debug tail; used by drum_monitor --snapshot.  Ignored when a
 *               window is already in flight, and emits no MIDI of its own.
 *   STREAM ON [decim]
 *               start the low-rate debug feed ('D','W' v2).  decim is
 *               50..255 (default 100 = 1 kS/s/ch).
 *   STREAM OFF  stop the live stream
 *   DIAG ON|OFF calibration-recording mode: every detected hit latches a
 *               diagnostic window, so its event carries the debug waveform
 *               tail and no MIDI is sent.  Not persisted; OFF after reboot.
 *   SAVE       persist g_tuning to the reserved flash page
 *   RESET      restore calibrated defaults and erase the saved record
  *
  * Out-of-range or malformed commands are ignored.  SET sends no
  * acknowledgement; the host confirms a value with GET TUNING, whose dirty flag
  * reports whether anything changed and whose payload is the live block.
  * strtof/strtol
  * are used instead of sscanf("%f") because the build links newlib-nano, whose
  * floating-point scanf support is not guaranteed.
  *
  * The auxiliary input has no geometry, so SET SENSOR rejects its channel while
  * SET OFFSET accepts it: an aux onset offset is still useful for telemetry.
  ******************************************************************************
  */

#include "tuning_cmd.h"
#include "usb_config.h"
#include "buf.h"
#include "hit.h"
#include "hit_geom.h"
#include "tuning.h"
#include "usb_cmd.h"
#include "usb_stream.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CMD_LINE_MAX 192U

static char     s_line[CMD_LINE_MAX];
static uint16_t s_len;
static bool     s_overflow;

/* --------------------------------------------------------------- parsing -- */

static bool in_range_f(float v, float lo, float hi)
{
  return (v >= lo) && (v <= hi);
}

static bool in_range_l(long v, long lo, long hi)
{
  return (v >= lo) && (v <= hi);
}

/* Next whitespace-separated token; false when the line is exhausted. */
static bool next_float(float *v)
{
  char *t = strtok(NULL, " \t");
  char *end;

  if (t == NULL)
  {
    return false;
  }

  float f = strtof(t, &end);
  if ((end == t) || (*end != '\0'))
  {
    return false;
  }

  *v = f;
  return true;
}

static bool next_long(long *v)
{
  char *t = strtok(NULL, " \t");
  char *end;

  if (t == NULL)
  {
    return false;
  }

  long l = strtol(t, &end, 10);
  if ((end == t) || (*end != '\0'))
  {
    return false;
  }

  *v = l;
  return true;
}

/* -------------------------------------------------------------- commands -- */

static void set_sensor(void)
{
  long  ch;
  float x;
  float y;

  if (next_long(&ch) && next_float(&x) && next_float(&y) &&
      in_range_l(ch, 0L, (long)(HIT_CH - 1U)) &&
      in_range_f(x, -300.0f, 300.0f) && in_range_f(y, -300.0f, 300.0f))
  {
    g_tuning.sensor_x[ch] = x;
    g_tuning.sensor_y[ch] = y;
  }
}

static void set_offset(void)
{
  long  ch;
  float samples;

  /* Bound must match tuning_sane(): a value outside it can be set in RAM but
     makes the whole saved record rejected on the next boot, silently losing
     every calibration. */
  if (next_long(&ch) && next_float(&samples) &&
      in_range_l(ch, 0L, (long)(BUF_CH - 1U)) &&
      in_range_f(samples, -100.0f, 100.0f))
  {
    g_tuning.onset_offset[ch] = samples;
  }
}

static void set_gain(void)
{
  long  ch;
  float factor;

  if (next_long(&ch) && next_float(&factor) &&
      in_range_l(ch, 0L, (long)(BUF_CH - 1U)) &&
      in_range_f(factor, 0.25f, 4.0f))
  {
    /* Q8 multiplier; the clamp mirrors the 64..1024 bound in tuning_sane(). */
    uint16_t q8 = (uint16_t)((factor * 256.0f) + 0.5f);

    if (q8 < 64U)
    {
      q8 = 64U;
    }
    if (q8 > 1024U)
    {
      q8 = 1024U;
    }
    g_tuning.peak_gain_q8[ch] = q8;
  }
}

/* Compass names in halfwave_model.h sector order:
   E, NE, N, NW, W, SW, S, SE. */
static int direction_index(const char *name)
{
  static const char *const names[TUNING_DIRECTION_COUNT] = {
    "E", "NE", "N", "NW", "W", "SW", "S", "SE"
  };

  for (uint8_t i = 0U; i < TUNING_DIRECTION_COUNT; i++)
  {
    if (strcmp(name, names[i]) == 0)
    {
      return (int)i;
    }
  }
  return -1;
}

static void handle_set(void)
{
  char *key = strtok(NULL, " \t");
  tuning_t before;
  float f;
  long  a;

  if (key == NULL)
  {
    return;
  }

  /* Every branch below assigns only after validating the value, so comparing
     the block afterwards tells us whether a SET was actually accepted.  That
     drives the dirty bit in the GET TUNING readback. */
  memcpy(&before, (const void *)&g_tuning, sizeof(before));

  if (strcmp(key, "SPEED") == 0)
  {
    if (next_float(&f) && in_range_f(f, 10000.0f, 150000.0f))
    {
      g_tuning.speed_mm_s = f;
    }
  }
  else if (strcmp(key, "SENSOR") == 0)
  {
    set_sensor();
  }
  else if (strcmp(key, "OFFSET") == 0)
  {
    set_offset();
  }
  else if (strcmp(key, "GAIN") == 0)
  {
    set_gain();
  }
  else if (strcmp(key, "DIRSCALE") == 0)
  {
    char *dir = strtok(NULL, " \t");
    float factor;

    if ((dir != NULL) && next_float(&factor) &&
        in_range_f(factor, 0.25f, 4.0f))
    {
      int index = direction_index(dir);

      if (index >= 0)
      {
        uint16_t q8 = (uint16_t)((factor * 256.0f) + 0.5f);

        if (q8 < TUNING_DIR_SCALE_MIN_Q8)
        {
          q8 = TUNING_DIR_SCALE_MIN_Q8;
        }
        if (q8 > TUNING_DIR_SCALE_MAX_Q8)
        {
          q8 = TUNING_DIR_SCALE_MAX_Q8;
        }
        g_tuning.direction_scale_q8[index] = q8;
      }
    }
  }
  else if (strcmp(key, "GATE") == 0)
  {
    if (next_float(&f) && in_range_f(f, 0.1f, 200.0f))
    {
      g_tuning.residual_gate_mm = f;
    }
  }
  else if (strcmp(key, "CLAMP") == 0)
  {
    if (next_float(&f) && in_range_f(f, 1.0f, 200.0f))
    {
      g_tuning.step_clamp_mm = f;
    }
  }
  else if (strcmp(key, "ITERS") == 0)
  {
    if (next_long(&a) && in_range_l(a, 1L, 30L))
    {
      g_tuning.iterations = (uint8_t)a;
    }
  }
  else if (strcmp(key, "TRIG") == 0)
  {
    if (next_long(&a) && in_range_l(a, 0L, 4095L))
    {
      /* The margin is codes per sample: the trigger tests the sample-to-sample
         step, so a slow drift or a low-frequency ring cannot inflate it. */
      g_tuning.trig_margin = (uint16_t)a;
    }
  }
  else if (strcmp(key, "MINAMP") == 0)
  {
    if (next_long(&a) && in_range_l(a, 1L, 4095L))
    {
      /* Minimum instantaneous |x - base| needed to register a hit.  This is
         the trigger amplitude floor; SET FLOOR is the separate onset-threshold
         minimum applied after a window is latched. */
      g_tuning.min_amp = (uint16_t)a;
    }
  }
  else if (strcmp(key, "MINPEAK") == 0)
  {
    if (next_long(&a) && in_range_l(a, 0L, 4095L))
    {
      /* Minimum window amplitude (peak_rel) required to emit a hit.  This is
         the post-latch gate that keeps soft windows from becoming guesses;
         0 disables it.  SET MINAMP remains the instantaneous trigger floor. */
      g_tuning.min_peak = (uint16_t)a;
    }
  }
  else if (strcmp(key, "HALFWAVE") == 0)
  {
    char *state = strtok(NULL, " \t");

    if (state != NULL)
    {
      if (strcmp(state, "ON") == 0)
      {
        g_tuning.detector_flags &=
            (uint8_t)~TUNING_FLAG_HALFWAVE_OFF;
      }
      else if (strcmp(state, "OFF") == 0)
      {
        g_tuning.detector_flags |= TUNING_FLAG_HALFWAVE_OFF;
      }
      g_tuning.detector_flags |= TUNING_FLAG_FLAGS_VALID;
    }
  }
  else if (strcmp(key, "CENTRE") == 0)
  {
    char *state = strtok(NULL, " \t");

    if (state != NULL)
    {
      if (strcmp(state, "ON") == 0)
      {
        g_tuning.detector_flags &=
            (uint8_t)~TUNING_FLAG_CENTRE_TDOA_OFF;
      }
      else if (strcmp(state, "OFF") == 0)
      {
        g_tuning.detector_flags |= TUNING_FLAG_CENTRE_TDOA_OFF;
      }
      g_tuning.detector_flags |= TUNING_FLAG_FLAGS_VALID;
    }
  }
  else if (strcmp(key, "HOLDOFF") == 0)
  {
    if (next_long(&a) && in_range_l(a, 0L, 100000L))
    {
      g_tuning.holdoff_samples = (uint32_t)a;
    }
  }
  else if (strcmp(key, "SIGMA") == 0)
  {
    if (next_float(&f) && in_range_f(f, 0.1f, 20.0f))
    {
      g_tuning.noise_sigma = f;
    }
  }
  else if (strcmp(key, "FLOOR") == 0)
  {
    if (next_float(&f) && in_range_f(f, 0.0f, 2048.0f))
    {
      g_tuning.noise_floor_min = f;
    }
  }
  else if (strcmp(key, "ONSET") == 0)
  {
    /* An arrival this close to the window end is treated as cut off. */
    if (next_long(&a) && in_range_l(a, 0L, 1023L))
    {
      g_tuning.onset_edge = (uint16_t)a;
    }
  }
  else if (strcmp(key, "ZRADII") == 0)
  {
    char *token = strtok(NULL, " \t,");

    if ((token == NULL) || (strcmp(token, "NONE") == 0)
        || (strcmp(token, "AUTO") == 0))
    {
      for (uint8_t i = 0U; i < TUNING_ZONE_RADII_MAX; i++)
      {
        g_tuning.radial_zone_mm10[i] = 0U;
      }
      g_tuning.detector_flags &= (uint8_t)~TUNING_FLAG_CUSTOM_RADII;
      g_tuning.detector_flags |= TUNING_FLAG_FLAGS_VALID;
    }
    else
    {
      float values[TUNING_ZONE_RADII_MAX];
      uint8_t count = 0U;
      bool ok = true;

      while ((token != NULL) && (count < TUNING_ZONE_RADII_MAX))
      {
        char *end = NULL;
        float value = strtof(token, &end);

        if ((end == token) || (*end != '\0') ||
            (value <= 0.0f) || (value > HIT_HEAD_RADIUS_MM) ||
            ((count > 0U) && (value <= values[count - 1U])))
        {
          ok = false;
          break;
        }
        values[count++] = value;
        token = strtok(NULL, " \t,");
      }

      /* divisions = number of boundaries + 1; 32 zones max => 31 boundaries */
      if (ok && (token == NULL) && (count >= 1U) && (count <= 31U))
      {
        for (uint8_t i = 0U; i < count; i++)
        {
          g_tuning.radial_zone_mm10[i] =
              (uint16_t)((values[i] * 10.0f) + 0.5f);
        }
        for (uint8_t i = count; i < TUNING_ZONE_RADII_MAX; i++)
        {
          g_tuning.radial_zone_mm10[i] = 0U;
        }
        g_tuning.divisions = (uint8_t)(count + 1U);
        g_tuning.detector_flags |= TUNING_FLAG_CUSTOM_RADII
                                   | TUNING_FLAG_FLAGS_VALID;
      }
    }
  }
  else if (strcmp(key, "ZONE") == 0)
  {
    if (next_float(&f) && next_long(&a) &&
        in_range_f(f, 1.0f, 100.0f) && in_range_l(a, 1L, 255L))
    {
      g_tuning.zone_width_mm = f;
      g_tuning.zone_count    = (uint8_t)a;
    }
  }
  else if (strcmp(key, "MAP") == 0)
  {
    char *mode = strtok(NULL, " \t");

    if (mode != NULL)
    {
      if (strcmp(mode, "RADIAL") == 0)
      {
        g_tuning.map = TUNING_MAP_RADIAL;
      }
      else if (strcmp(mode, "LINEAR") == 0)
      {
        g_tuning.map = TUNING_MAP_LINEAR;
      }
      else if (strcmp(mode, "SLICES") == 0)
      {
        g_tuning.map = TUNING_MAP_SLICES;
      }
    }
  }
  else if (strcmp(key, "DIV") == 0)
  {
    if (next_long(&a) && in_range_l(a, 1L, 32L))
    {
      g_tuning.divisions = (uint8_t)a;
      /* A new division count invalidates a hand-entered boundary list; the
         host sends SET ZRADII again when the user wants custom spacing. */
      g_tuning.detector_flags &= (uint8_t)~TUNING_FLAG_CUSTOM_RADII;
    }
  }
  else if (strcmp(key, "NOTE") == 0)
  {
    if (next_long(&a) && in_range_l(a, 0L, 127L))
    {
      g_tuning.note_base = (uint8_t)a;
    }
  }
  else if (strcmp(key, "CHAN") == 0)
  {
    if (next_long(&a) && in_range_l(a, 1L, 16L))
    {
      g_tuning.midi_channel = (uint8_t)a;
    }
  }
  else if (strcmp(key, "MIDI") == 0)
  {
    char *state = strtok(NULL, " \t");

    if (state != NULL)
    {
      if (strcmp(state, "ON") == 0)
      {
        g_tuning.midi_enable = 1U;
      }
      else if (strcmp(state, "OFF") == 0)
      {
        g_tuning.midi_enable = 0U;
      }
    }
  }
  else
  {
    /* Unknown key: ignore the line. */
  }

  if (memcmp(&before, (const void *)&g_tuning, sizeof(before)) != 0)
  {
    tuning_mark_dirty();
  }
}

static void handle_get(void)
{
  char *key = strtok(NULL, " \t");

  if (key == NULL)
  {
    return;
  }

  if (strcmp(key, "TUNING") == 0)
  {
    usb_stream_tuning();
  }
  else if (strcmp(key, "DETECTOR") == 0)
  {
    usb_stream_detector();
  }
  else if (strcmp(key, "DIRSCALE") == 0)
  {
    usb_stream_direction();
  }
  else if (strcmp(key, "ZRADII") == 0)
  {
    usb_stream_zone_radii();
  }
  else if (strcmp(key, "PARAMS") == 0)
  {
    /* hit_view sends this on connect; do not wait up to 1 s for the periodic
       frame before it can draw the zone bands. */
    usb_stream_params_now();
  }
  else
  {
    /* Unknown key: ignore, as SET does. */
  }
}

static void handle_line(char *line)
{
  char *cmd = strtok(line, " \t");

  if (cmd == NULL)
  {
    return;
  }

  if (strcmp(cmd, "RESET") == 0)
  {
    tuning_reset();
  }
  else if (strcmp(cmd, "SAVE") == 0)
  {
    (void)tuning_save();
  }
  else if (strcmp(cmd, "SET") == 0)
  {
    handle_set();
  }
  else if (strcmp(cmd, "GET") == 0)
  {
    handle_get();
  }
  else if (strcmp(cmd, "CAPTURE") == 0)
  {
    /* Diagnostic raw window for drum_monitor --snapshot.  The event keeps its
       waveform tail and suppresses MIDI; refused if a window is in flight. */
    (void)buf_latch(buf_written(), true);
  }
  else if (strcmp(cmd, "STREAM") == 0)
  {
    char *state = strtok(NULL, " \t");

    if (state == NULL)
    {
      return;
    }
    if (strcmp(state, "ON") == 0)
    {
      char *arg = strtok(NULL, " \t");
      long decim = 100L;

      if (arg != NULL)
      {
        decim = strtol(arg, NULL, 0);
      }
      if (in_range_l(decim, 50L, 255L))
      {
        usb_stream_wave_on((uint16_t)decim);
      }
    }
    else if (strcmp(state, "OFF") == 0)
    {
      usb_stream_wave_off();
    }
  }
  else if (strcmp(cmd, "DIAG") == 0)
  {
    /* Session mode for calibration recordings (host/fit_detector.py --record):
       every detected hit carries the debug waveform tail and MIDI is
       suppressed, so the host can fit the detector from real light-to-full
       strikes.  Not persisted, and cleared by a reboot. */
    char *state = strtok(NULL, " \t");

    if (state != NULL)
    {
      if (strcmp(state, "ON") == 0)
      {
        hit_set_diag(true);
      }
      else if (strcmp(state, "OFF") == 0)
      {
        hit_set_diag(false);
      }
    }
  }
  else
  {
    /* Unknown command: ignore. */
  }
}

/* ------------------------------------------------------------------ API ---- */

void tuning_cmd_poll(void)
{
  uint8_t b;

#if !USB_DEBUG_CDC
  (void)b;
  return;
#endif

  while (usb_cmd_pop(&b))
  {
    if (b == (uint8_t)'\r')
    {
      continue;
    }

    if (b == (uint8_t)'\n')
    {
      if (!s_overflow)
      {
        s_line[s_len] = '\0';
        handle_line(s_line);
      }
      s_len      = 0U;
      s_overflow = false;
      continue;
    }

    if (s_overflow)
    {
      continue;
    }

    if (s_len < (CMD_LINE_MAX - 1U))
    {
      s_line[s_len++] = (char)b;
    }
    else
    {
      /* Too long: discard the whole line and resynchronise on '\n'. */
      s_overflow = true;
      s_len      = 0U;
    }
  }
}

