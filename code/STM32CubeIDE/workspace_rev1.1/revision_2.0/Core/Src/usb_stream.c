/**
  ******************************************************************************
  * @file    usb_stream.c
  * @brief   Binary frame transport over USB CDC. See usb_stream.h.
  *
 * A hit event is a 54-byte fix record covering all five captured channels.
 * With USB_STREAM_DEBUG_WAVE enabled, the decimated window follows the event so
 * the host can draw all five channels; with it disabled the whole event fits in
 * a single 64-byte CDC packet.  Hit events have priority; a status frame is
 * sent when the line is idle, then the periodic params frame, then a requested
 * tuning readback.
 ******************************************************************************
 */

#include "main.h"
#include "buf.h"
#include "hit.h"
#include "hit_geom.h"
#include "tuning.h"
#include "usb_stream.h"
#include "usbd_cdc_if.h"
#include "usb_config.h"

#define USB_MAX_PACKET       64U     /* CDC FS bulk endpoint size          */

#if USB_STREAM_DEBUG_WAVE
#define USB_HIT_TAIL_LEN     (2U + (BUF_CH * (BUF_WINDOW / USB_STREAM_DECIM) * 2U))
#define USB_HIT_MAX          (USB_HIT_EVENT_LEN + USB_HIT_TAIL_LEN)
#else
#define USB_HIT_MAX          USB_HIT_EVENT_LEN
#endif

_Static_assert(USB_HIT_EVENT_LEN <= USB_MAX_PACKET,
               "hit event must fit in a single CDC packet");
_Static_assert(USB_STATUS_LEN <= USB_MAX_PACKET,
               "status frame must fit in a single CDC packet");
_Static_assert(USB_TUNING_LEN <= USB_MAX_PACKET,
               "tuning frame must fit in a single CDC packet");
_Static_assert(USB_DETECTOR_LEN <= USB_MAX_PACKET,
               "detector frame must fit in a single CDC packet");
_Static_assert(USB_DIRECTION_LEN <= USB_MAX_PACKET,
               "direction frame must fit in a single CDC packet");
_Static_assert(USB_LATENCY_LEN <= USB_MAX_PACKET,
               "latency frame must fit in a single CDC packet");
_Static_assert(BUF_CH == 5U, "hit event layout assumes five channels");
_Static_assert(HIT_CH == 4U, "tuning frame layout assumes four sensors");

extern USBD_HandleTypeDef hUsbDeviceFS;

#define USB_WAVE_MAX (USB_WAVE_HDR_LEN + BUF_CH * BUF_STREAM_MAX * 2U)

static uint8_t s_hit[USB_HIT_MAX] __attribute__((aligned(4)));
static uint8_t s_status[USB_STATUS_LEN] __attribute__((aligned(4)));
static uint8_t s_params[USB_PARAMS_LEN] __attribute__((aligned(4)));
static uint8_t s_tuning[USB_TUNING_LEN] __attribute__((aligned(4)));
static tuning_t s_tuning_snap;      /* captured by GET TUNING, not at dispatch */
static uint8_t s_detector[USB_DETECTOR_LEN] __attribute__((aligned(4)));
static tuning_t s_detector_snap;    /* captured by GET DETECTOR, not at dispatch */
static uint8_t s_direction[USB_DIRECTION_LEN] __attribute__((aligned(4)));
static tuning_t s_direction_snap;   /* captured by GET DIRSCALE, not at dispatch */
static uint8_t s_latency[USB_LATENCY_LEN] __attribute__((aligned(4)));
static uint8_t s_zone_radii[USB_ZONE_RADII_LEN] __attribute__((aligned(4)));
static tuning_t s_zone_radii_snap;  /* captured by GET ZRADII */
static uint32_t s_lat_start;
static uint32_t s_lat_trigger_sample;
static uint32_t s_lat_trigger_us;
static uint32_t s_lat_note_us;
static uint32_t s_latency_us;
static uint32_t s_lat_note_sample;
static uint32_t s_lat_midi_us;
static uint8_t  s_lat_flags;
static uint8_t  s_lat_note;
static uint8_t  s_lat_velocity;
static uint8_t  s_lat_zone;
static uint8_t  s_lat_channel;
static uint8_t  s_lat_perim_count;
static uint8_t s_wave[USB_WAVE_MAX] __attribute__((aligned(4)));
static uint16_t s_wave_samples[BUF_CH][BUF_STREAM_MAX];
static uint16_t s_hit_len;          /* 0 = no hit queued                    */
static uint16_t s_wave_len;
static bool     s_status_pend;
static bool     s_params_pend;
static bool     s_tuning_pend;
static bool     s_detector_pend;
static bool     s_direction_pend;
static bool     s_latency_pend;
static bool     s_zone_radii_pend;
static bool     s_wave_pend;
static bool     s_wave_on;
static uint16_t s_wave_decim = 100U;
static uint32_t s_wave_pos;
static uint32_t s_wave_seq;
static uint32_t s_wave_last;
static bool     s_params_force;     /* GET PARAMS: ignore the 1 Hz period   */
static uint32_t s_last_params;

static uint8_t *s_act;              /* frame currently on the wire          */
static uint16_t s_act_len;
static uint16_t s_off;
static bool     s_zlp_sent;         /* terminating ZLP already queued       */

static uint32_t s_seq;
static uint32_t s_sent;             /* hit events fully sent                */
static uint32_t s_drop;             /* hit events refused or aborted        */
static uint32_t s_last_status;

/* --------------------------------------------------------------- helpers -- */

static uint8_t *put16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)(v >> 8);
  return p + 2;
}

static uint8_t *put32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)(v & 0xFFU);
  p[1] = (uint8_t)((v >> 8) & 0xFFU);
  p[2] = (uint8_t)((v >> 16) & 0xFFU);
  p[3] = (uint8_t)(v >> 24);
  return p + 4;
}

/* Signed value scaled by ten and rounded to nearest.  The tuning block bounds
   the source (speed 150000, offset +-100, position +-300), so the result always
   fits the i16 wire field and no saturation is needed. */
static int16_t to_q10_i16(float v)
{
  const float bias = (v >= 0.0f) ? 0.5f : -0.5f;

  return (int16_t)((int32_t)((v * 10.0f) + bias));
}

/* pClassData is NULL until the host sets the configuration; CDC_Transmit_FS
   dereferences it without a check. */
static bool usb_ready(void)
{
  return (hUsbDeviceFS.pClassData != NULL) &&
         (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED);
}

static bool usb_tx_idle(void)
{
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

  return (hcdc == NULL) || (hcdc->TxState == 0U);
}

/* ---------------------------------------------------------------- API ----- */

void usb_stream_submit(const hit_result_t *hit, const buf_window_t *w)
{
#if !USB_DEBUG_CDC
  (void)hit;
  (void)w;
  return;
#endif

  uint8_t *p;
  uint8_t  flags = 0U;
  uint16_t len = (uint16_t)USB_HIT_EVENT_LEN;
  bool     with_wave = false;

  if (!usb_ready() || (s_hit_len != 0U) ||
      ((s_act_len != 0U) && (s_act == s_hit)))
  {
    s_drop++;
    return;
  }

  /* bit0..4 mirror the clipped channels, bit5 means no position at all (a
     ring-down echo or a window below the min_peak amplitude gate), bit7 flags
     a guessed position. */
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    if ((hit->clipped & (uint8_t)(1U << ch)) != 0U)
    {
      flags |= (uint8_t)(1U << ch);
    }
  }
  if (!hit->valid)
  {
    flags |= USB_HIT_FLAG_INVALID;
  }
  else if (hit->low_conf)
  {
    flags |= USB_HIT_FLAG_LOW_CONF;
  }
#if USB_STREAM_DEBUG_WAVE
  if ((w != NULL) && w->diagnostic)
  {
    flags |= USB_HIT_FLAG_WAVE;
    with_wave = true;
    len = (uint16_t)(USB_HIT_EVENT_LEN + USB_HIT_TAIL_LEN);
  }
#endif

  /* off 0 */
  s_hit[0] = 'D';
  s_hit[1] = 'H';
  s_hit[2] = (uint8_t)USB_STREAM_VERSION;
  s_hit[3] = flags;

  /* off 4: seq, off 8: start */
  p = put32(&s_hit[4], s_seq++);
  p = put32(p, hit->start);

  /* off 12: zone, off 13: iterations, off 14: residual_mm */
  *p++ = hit->zone;
  *p++ = hit->iterations;
  p = put16(p, hit->residual_mm);

  /* off 16/18/20: signed x, signed y, radius; off 22: centre half-wave */
  p = put16(p, (uint16_t)hit->x_mm);
  p = put16(p, (uint16_t)hit->y_mm);
  p = put16(p, hit->radius_mm);
  p = put16(p, hit->half_wave_q8);

  /* off 24: peak[5], off 34: onset[5], off 44: tdoa[5] (signed) */
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    p = put16(p, hit->peak[ch]);
  }
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    p = put16(p, hit->onset[ch]);
  }
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    p = put16(p, (uint16_t)hit->tdoa[ch]);
  }

#if USB_STREAM_DEBUG_WAVE
  /* Optional tail: decim (u16) then BUF_CH * (BUF_WINDOW / decim) u16 samples,
     channel major, decimated by taking every Nth sample.  Only a diagnostic
     capture carries it; an ordinary hit stays compact. */
  if (with_wave)
  {
    const uint16_t n = (uint16_t)(BUF_WINDOW / USB_STREAM_DECIM);

    p = put16(p, (uint16_t)USB_STREAM_DECIM);
    for (uint8_t ch = 0U; ch < BUF_CH; ch++)
    {
      for (uint16_t i = 0U; i < n; i++)
      {
        p = put16(p, w->data[ch][(uint16_t)(i * USB_STREAM_DECIM)]);
      }
    }
  }
#endif

  s_hit_len = len;
}

/* TUNING FRAME ('D','T'), 50 bytes.  See usb_stream.h for the field table. */
static void usb_stream_tuning_build(void)
{
  uint8_t flags = 0U;
  uint8_t *p;

  if (tuning_record_loaded())
  {
    flags |= USB_TUNING_FLAG_LOADED;
  }
  if (tuning_dirty())
  {
    flags |= USB_TUNING_FLAG_DIRTY;
  }

  s_tuning[0] = 'D';
  s_tuning[1] = 'T';
  s_tuning[2] = 1U;                   /* frame version */
  s_tuning[3] = flags;

  /* off 4: speed x10.  150000 mm/s * 10 = 1,500,000 fits the u32 field. */
  p = put32(&s_tuning[4],
            (uint32_t)((s_tuning_snap.speed_mm_s * 10.0f) + 0.5f));

  /* off 8: onset_offset[5] (samples x10), off 18: peak_gain_q8[5] */
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    p = put16(p, (uint16_t)to_q10_i16(s_tuning_snap.onset_offset[ch]));
  }
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    p = put16(p, s_tuning_snap.peak_gain_q8[ch]);
  }

  /* off 28/36: sensor_x[4], sensor_y[4] (mm x10).  Channel HIT_CH (aux) has no
     geometry, so the wire only carries the first HIT_CH channels. */
  for (uint8_t ch = 0U; ch < HIT_CH; ch++)
  {
    p = put16(p, (uint16_t)to_q10_i16(s_tuning_snap.sensor_x[ch]));
  }
  for (uint8_t ch = 0U; ch < HIT_CH; ch++)
  {
    p = put16(p, (uint16_t)to_q10_i16(s_tuning_snap.sensor_y[ch]));
  }

  /* off 44: MIDI mapping and the reserved tail */
  *p++ = s_tuning_snap.map;
  *p++ = s_tuning_snap.divisions;
  *p++ = s_tuning_snap.note_base;
  *p++ = s_tuning_snap.midi_channel;
  *p++ = s_tuning_snap.midi_enable;
  *p++ = 0U;                          /* reserved, off 49 */
}

/* DETECTOR FRAME ('D','X'), 24 bytes.  See usb_stream.h for the field table. */
static void usb_stream_detector_build(void)
{
  uint8_t flags = 0U;

  if (tuning_record_loaded())
  {
    flags |= USB_TUNING_FLAG_LOADED;
  }
  if (tuning_dirty())
  {
    flags |= USB_TUNING_FLAG_DIRTY;
  }
  if ((g_tuning.detector_flags & TUNING_FLAG_HALFWAVE_OFF) != 0U)
  {
    flags |= USB_DETECTOR_FLAG_HALFWAVE_OFF;
  }
  if ((g_tuning.detector_flags & TUNING_FLAG_CENTRE_TDOA_OFF) != 0U)
  {
    flags |= USB_DETECTOR_FLAG_CENTRE_OFF;
  }

  s_detector[0] = 'D';
  s_detector[1] = 'X';
  s_detector[2] = (uint8_t)USB_DETECTOR_VERSION;
  s_detector[3] = flags;
  put32(&s_detector[4],
        (uint32_t)((s_detector_snap.noise_sigma * 1000.0f) + 0.5f));
  put32(&s_detector[8],
        (uint32_t)((s_detector_snap.noise_floor_min * 100.0f) + 0.5f));
  put16(&s_detector[12], s_detector_snap.trig_margin);
  put16(&s_detector[14], s_detector_snap.onset_edge);
  put32(&s_detector[16], s_detector_snap.holdoff_samples);
  put16(&s_detector[20], s_detector_snap.min_amp);
  put16(&s_detector[22], s_detector_snap.min_peak);
}

/* DIRECTION FRAME ('D','Y'), 20 bytes.  See usb_stream.h. */
static void usb_stream_direction_build(void)
{
  uint8_t flags = 0U;
  uint8_t *p = &s_direction[4];

  if (tuning_record_loaded())
  {
    flags |= USB_TUNING_FLAG_LOADED;
  }
  if (tuning_dirty())
  {
    flags |= USB_TUNING_FLAG_DIRTY;
  }

  s_direction[0] = 'D';
  s_direction[1] = 'Y';
  s_direction[2] = 1U;                  /* frame version */
  s_direction[3] = flags;

  for (uint8_t dir = 0U; dir < TUNING_DIRECTION_COUNT; dir++)
  {
    p = put16(p, s_direction_snap.direction_scale_q8[dir]);
  }
}

/* LATENCY FRAME ('D','L'), 24 bytes.  See usb_stream.h. */
static void usb_stream_latency_build(void)
{
  uint8_t *p;

  s_latency[0] = 'D';
  s_latency[1] = 'L';
  s_latency[2] = 3U;                   /* frame version: 3 adds perim_count */
  s_latency[3] = s_lat_flags;

  p = put32(&s_latency[4], s_lat_start);
  p = put32(p, s_lat_trigger_sample);
  p = put32(p, s_lat_trigger_us);
  p = put32(p, s_lat_note_us);
  p = put32(p, s_latency_us);
  p = put32(p, s_lat_note_sample);
  p = put32(p, s_lat_midi_us);
  *p++ = s_lat_note;
  *p++ = s_lat_velocity;
  *p++ = s_lat_zone;
  *p++ = s_lat_channel;
  *p++ = s_lat_perim_count;
}

/* ZONE-RADII FRAME ('D','Z'), 72 bytes.  See usb_stream.h. */
static void usb_stream_zone_radii_build(void)
{
  uint8_t flags = 0U;
  uint8_t count = 0U;
  uint8_t *p = &s_zone_radii[8];

  if ((s_zone_radii_snap.detector_flags & TUNING_FLAG_CUSTOM_RADII) != 0U)
  {
    flags = USB_ZONE_RADII_VALID;
    count = (uint8_t)(s_zone_radii_snap.divisions - 1U);
  }

  s_zone_radii[0] = 'D';
  s_zone_radii[1] = 'Z';
  s_zone_radii[2] = 1U;                /* frame version */
  s_zone_radii[3] = flags;
  s_zone_radii[4] = s_zone_radii_snap.divisions;
  s_zone_radii[5] = count;
  s_zone_radii[6] = 0U;
  s_zone_radii[7] = 0U;

  for (uint8_t i = 0U; i < TUNING_ZONE_RADII_MAX; i++)
  {
    p = put16(p, s_zone_radii_snap.radial_zone_mm10[i]);
  }
}

void usb_stream_poll(void)
{
#if !USB_DEBUG_CDC
  return;
#endif

  uint16_t chunk;

  if (s_act_len == 0U)
  {
    if (s_hit_len != 0U)
    {
      s_act = s_hit;
      s_act_len = s_hit_len;
      s_hit_len = 0U;
    }
    else if (s_status_pend)
    {
      s_act = s_status;
      s_act_len = USB_STATUS_LEN;
      s_status_pend = false;
    }
    else if (s_params_pend)
    {
      s_act = s_params;
      s_act_len = USB_PARAMS_LEN;
      s_params_pend = false;
    }
    else if (s_wave_pend)
    {
      /* The debug feed sits below the 1 Hz health/params frames: those are
         small, and a fast feed must never starve their counters.  A hit still
         preempts everything. */
      s_act = s_wave;
      s_act_len = s_wave_len;
      s_wave_pend = false;
    }
    else if (s_tuning_pend)
    {
      /* Lowest priority of the four: only reached when no hit, status or
         params frame is pending.  Encodes the snapshot taken at request time,
         so SET lines drained after GET TUNING do not leak into the reply. */
      usb_stream_tuning_build();
      s_act = s_tuning;
      s_act_len = USB_TUNING_LEN;
      s_tuning_pend = false;
    }
    else if (s_detector_pend)
    {
      usb_stream_detector_build();
      s_act = s_detector;
      s_act_len = USB_DETECTOR_LEN;
      s_detector_pend = false;
    }
    else if (s_direction_pend)
    {
      usb_stream_direction_build();
      s_act = s_direction;
      s_act_len = USB_DIRECTION_LEN;
      s_direction_pend = false;
    }
    else if (s_latency_pend)
    {
      usb_stream_latency_build();
      s_act = s_latency;
      s_act_len = USB_LATENCY_LEN;
      s_latency_pend = false;
    }
    else if (s_zone_radii_pend)
    {
      usb_stream_zone_radii_build();
      s_act = s_zone_radii;
      s_act_len = USB_ZONE_RADII_LEN;
      s_zone_radii_pend = false;
    }
    else
    {
      return;
    }

    s_off = 0U;
    s_zlp_sent = false;
  }

  if (!usb_ready())
  {
    /* A lost status frame is not a lost hit; only events feed the counter. */
    if (s_act == s_hit)
    {
      s_drop++;
    }
    s_act_len = 0U;
    return;
  }

  /* Everything is queued: wait for the final packet to actually leave before
     releasing the buffer, otherwise the next frame can overwrite bytes that
     the USB core is still reading. */
  if (s_off >= s_act_len)
  {
    if (!usb_tx_idle())
    {
      return;
    }

    /* A transfer whose length is a whole number of max-size packets is only
       complete once a zero-length packet follows it.  No current frame is a
       multiple of 64, but the wave tail length depends on USB_STREAM_DECIM,
       so keep the rule here rather than relying on the current sizes. */
    if (!s_zlp_sent && ((s_act_len % USB_MAX_PACKET) == 0U))
    {
      if (CDC_Transmit_FS(s_act, 0U) == USBD_OK)
      {
        s_zlp_sent = true;
      }
      return;
    }

    s_act_len = 0U;
    if (s_act == s_hit)
    {
      s_sent++;
    }
    return;
  }

  chunk = (uint16_t)(s_act_len - s_off);
  if (chunk > USB_MAX_PACKET)
  {
    chunk = USB_MAX_PACKET;
  }

  if (CDC_Transmit_FS(&s_act[s_off], chunk) == USBD_OK)
  {
    s_off = (uint16_t)(s_off + chunk);
  }
}

void usb_stream_status(void)
{
#if !USB_DEBUG_CDC
  return;
#endif

  uint32_t now = HAL_GetTick();
  uint8_t *p;

  if ((s_last_status != 0U) && ((now - s_last_status) < 1000U))
  {
    return;
  }

  if (!usb_ready() || s_status_pend ||
      ((s_act_len != 0U) && (s_act == s_status)))
  {
    return;                 /* retry every loop until the line is free */
  }

  s_last_status = (now != 0U) ? now : 1U;

  s_status[0] = 'D';
  s_status[1] = 'S';
  s_status[2] = (uint8_t)USB_STREAM_VERSION;
  s_status[3] = 0U;

  p = put32(&s_status[4], buf_written());
  p = put32(p, buf_dropped());
  p = put32(p, buf_adc_errors());
  p = put32(p, buf_missed());
  p = put32(p, s_sent);
  p = put32(p, s_drop);

  s_status_pend = true;
}

void usb_stream_params(void)
{
#if !USB_DEBUG_CDC
  return;
#endif

  const uint32_t now = HAL_GetTick();
  uint8_t flags = 0U;
  uint8_t *p;

  /* GET PARAMS latches s_params_force until the frame is actually queued, so a
     strike in progress delays it instead of dropping it. */
  if (!s_params_force && (s_last_params != 0U) &&
      ((now - s_last_params) < 1000U))
  {
    return;
  }

  /* Lowest priority of the three frame types: never queue ahead of a hit. */
  if (!usb_ready())
  {
    return;
  }
  if (s_params_pend)
  {
    /* The queued frame carries the same snapshot, so it also satisfies a
       forced request; only the 1 Hz timer is left alone. */
    s_params_force = false;
    return;
  }
  if ((s_hit_len != 0U) || ((s_act_len != 0U) && (s_act != s_status)))
  {
    return;
  }

  s_params_force = false;
  s_last_params = (now != 0U) ? now : 1U;

  if (g_tuning.midi_enable != 0U)
  {
    flags |= 0x01U;
  }
  if (g_tuning.map == TUNING_MAP_LINEAR)
  {
    flags |= 0x02U;
  }
  else if (g_tuning.map == TUNING_MAP_SLICES)
  {
    flags |= 0x04U;
  }

  s_params[0] = 'D';
  s_params[1] = 'P';
  s_params[2] = 1U;                  /* frame version */
  s_params[3] = flags;
  s_params[4] = g_tuning.divisions;
  s_params[5] = g_tuning.note_base;
  s_params[6] = g_tuning.midi_channel;
  s_params[7] = 0U;

  p = put16(&s_params[8],
            (uint16_t)((HIT_HEAD_RADIUS_MM * 10.0f) + 0.5f));
  p = put16(p, (uint16_t)((g_tuning.zone_width_mm * 100.0f) + 0.5f));
  (void)p;                           /* bytes 12..15 are reserved */

  s_params_pend = true;
}

void usb_stream_params_now(void)
{
#if !USB_DEBUG_CDC
  return;
#endif

  s_params_force = true;
  usb_stream_params();
}

void usb_stream_tuning(void)
{
#if !USB_DEBUG_CDC
  return;
#endif

  /* Snapshot now, not at dispatch: a GET TUNING followed by SET lines in the
     same drained burst must still report the state at request time.  The frame
     is built later by usb_stream_poll(), when no hit, status or params frame is
     ahead of it.  Called from the main loop, so the copy and flag write need no
     interrupt masking (same as s_params_pend). */
  s_tuning_snap = g_tuning;
  s_tuning_pend = true;
}

void usb_stream_detector(void)
{
#if !USB_DEBUG_CDC
  return;
#endif

  /* Snapshot at request time, same reason as GET TUNING. */
  s_detector_snap = g_tuning;
  s_detector_pend = true;
}

void usb_stream_direction(void)
{
#if !USB_DEBUG_CDC
  return;
#endif

  /* Snapshot at request time, same reason as GET TUNING. */
  s_direction_snap = g_tuning;
  s_direction_pend = true;
}

void usb_stream_zone_radii(void)
{
#if !USB_DEBUG_CDC
  return;
#endif

  /* Snapshot at request time, same reason as GET TUNING. */
  s_zone_radii_snap = g_tuning;
  s_zone_radii_pend = true;
}

void usb_stream_latency(uint32_t start, uint32_t trigger_sample,
                        uint32_t trigger_us, uint32_t note_us,
                        uint32_t latency_us, uint32_t note_sample,
                        uint32_t midi_us, uint8_t flags, uint8_t note,
                        uint8_t velocity, uint8_t zone, uint8_t channel,
                        uint8_t perim_count)
{
#if !USB_DEBUG_CDC
  (void)start;
  (void)trigger_sample;
  (void)trigger_us;
  (void)note_us;
  (void)latency_us;
  (void)note_sample;
  (void)midi_us;
  (void)flags;
  (void)note;
  (void)velocity;
  (void)zone;
  (void)channel;
  (void)perim_count;
  return;
#endif

  /* One pending latency record is enough: a newer hit supersedes an older
     one that has not reached the wire yet.  The host logger only needs a
     continuous stream, not every stale sample. */
  s_lat_start          = start;
  s_lat_trigger_sample = trigger_sample;
  s_lat_trigger_us     = trigger_us;
  s_lat_note_us        = note_us;
  s_latency_us         = latency_us;
  s_lat_note_sample    = note_sample;
  s_lat_midi_us        = midi_us;
  s_lat_flags          = flags;
  s_lat_note           = note;
  s_lat_velocity       = velocity;
  s_lat_zone           = zone;
  s_lat_channel        = channel;
  s_lat_perim_count    = perim_count;
  s_latency_pend       = true;
}

void usb_stream_wave_on(uint16_t decim)
{
#if !USB_DEBUG_CDC
  (void)decim;
  return;
#endif

  /* Debug feed only: 50..255 keeps the DW v2 traffic at a few kB/s. */
  if (decim < 50U)
  {
    decim = 50U;
  }
  if (decim > 255U)
  {
    decim = 255U;
  }

  s_wave_decim = decim;
  s_wave_pos   = 0U;
  s_wave_seq   = 0U;
  s_wave_last  = 0U;
  s_wave_on    = true;
}

void usb_stream_wave_off(void)
{
#if !USB_DEBUG_CDC
  return;
#endif

  s_wave_on   = false;
  s_wave_pend = false;
}

void usb_stream_wave_poll(void)
{
#if !USB_DEBUG_CDC
  return;
#endif

  uint32_t now;
  uint32_t start;
  uint16_t n;
  uint8_t *p;

  if (!s_wave_on || !usb_ready())
  {
    return;
  }

  now = HAL_GetTick();
  if ((s_wave_last != 0U) && ((now - s_wave_last) < USB_WAVE_INTERVAL_MS))
  {
    return;
  }
  s_wave_last = (now != 0U) ? now : 1U;

  /* Never overwrite a chunk that is queued or on the wire; the next interval
     will pick up where this one left off (and the host sees a short gap). */
  if (s_wave_pend || ((s_act_len != 0U) && (s_act == s_wave)))
  {
    return;
  }

  n = buf_stream_chunk(s_wave_samples, BUF_STREAM_MAX, s_wave_decim, false,
                       &s_wave_pos, &start);
  if (n == 0U)
  {
    return;
  }

  s_wave[0] = 'D';
  s_wave[1] = 'W';
  s_wave[2] = (uint8_t)USB_WAVE_VERSION;
  s_wave[3] = 0U;
  p = put32(&s_wave[4], s_wave_seq++);
  p = put32(p, start);
  p = put16(p, n);
  p = put16(p, s_wave_decim);
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    for (uint16_t i = 0U; i < n; i++)
    {
      p = put16(p, s_wave_samples[ch][i]);
    }
  }

  s_wave_len  = (uint16_t)(p - s_wave);
  s_wave_pend = true;
}

uint32_t usb_stream_sent(void)
{
  return s_sent;
}

uint32_t usb_stream_dropped(void)
{
  return s_drop;
}

