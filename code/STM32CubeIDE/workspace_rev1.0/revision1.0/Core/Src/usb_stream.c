/**
  ******************************************************************************
  * @file    usb_stream.c
  * @brief   Binary frame transport over USB CDC. See usb_stream.h.
  *
 * A hit event is a fixed 48-byte record: the strike has already been located
 * on the target, so the core event carries the fix and fits in a single
 * 64-byte CDC packet (one CDC_Transmit_FS call) instead of the ~65 packets the
 * old 4 KB waveform frame needed.  With USB_STREAM_DEBUG_WAVE=1 the decimated
 * raw window is appended after the event (flag bit5 set): a u16 stride then
 * BUF_CH * (BUF_WINDOW / USB_STREAM_DECIM) u16 samples, channel major.  The
 * poll loop chunks multi-packet frames.  Hit events have priority; a status
 * frame is sent when the line is idle.
  ******************************************************************************
  */

#include "main.h"
#include "buf.h"
#include "usb_stream.h"
#include "usbd_cdc_if.h"

#define USB_MAX_PACKET       64U     /* CDC FS bulk endpoint size          */
#define USB_HIT_FLAG_INVALID 0x10U   /* bit4: solver result invalid        */
#define USB_HIT_FLAG_WAVE    0x20U   /* bit5: decimated waveform tail      */

_Static_assert(USB_HIT_EVENT_LEN <= USB_MAX_PACKET,
               "hit event must fit in a single CDC packet");
_Static_assert(USB_STATUS_LEN <= USB_MAX_PACKET,
               "status frame must fit in a single CDC packet");
_Static_assert(BUF_CH == 4U, "hit event layout assumes four channels");

/* Full event length, base event plus optional decimated window tail. */
#if USB_STREAM_DEBUG_WAVE
#define USB_HIT_MAX (USB_HIT_EVENT_LEN + 2U + \
                     (BUF_CH * (BUF_WINDOW / USB_STREAM_DECIM) * 2U))

_Static_assert((BUF_WINDOW % USB_STREAM_DECIM) == 0U,
               "decimation must divide the window");
_Static_assert(USB_HIT_MAX <= 0xFFFFU, "debug tail must fit a u16 length");
#else
#define USB_HIT_MAX USB_HIT_EVENT_LEN
#endif

extern USBD_HandleTypeDef hUsbDeviceFS;

static uint8_t s_hit[USB_HIT_MAX] __attribute__((aligned(4)));
static uint8_t s_status[USB_STATUS_LEN] __attribute__((aligned(4)));

static uint16_t s_hit_len;          /* 0 = no hit queued                    */
static bool     s_status_pend;

static uint8_t *s_act;              /* frame currently on the wire          */
static uint16_t s_act_len;
static uint16_t s_off;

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
  uint8_t *p;
  uint8_t  flags = 0U;
  uint16_t len = (uint16_t)USB_HIT_EVENT_LEN;
#if USB_STREAM_DEBUG_WAVE
  bool     tail = (w != NULL);
#else
  bool     tail = false;
  (void)w;
#endif

  if (!usb_ready() || (s_hit_len != 0U) ||
      ((s_act_len != 0U) && (s_act == s_hit)))
  {
    s_drop++;
    return;
  }

  /* bit0..3 mirror the clipped channels, bit4 says the fix is unusable,
     bit5 says the waveform tail is present. */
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
  if (tail)
  {
    flags |= USB_HIT_FLAG_WAVE;
  }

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

  /* off 16/18/20: signed x, signed y, radius; off 22: reserved */
  p = put16(p, (uint16_t)hit->x_mm);
  p = put16(p, (uint16_t)hit->y_mm);
  p = put16(p, hit->radius_mm);
  p = put16(p, 0U);

  /* off 24: peak[4], off 32: onset[4], off 40: tdoa[4] (signed) */
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    p = put16(p, hit->peak[ch]);
  }
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    p = put16(p, hit->onset[ch]);
  }
  /* off 40: tdoa[4] (signed) */
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    p = put16(p, (uint16_t)hit->tdoa[ch]);
  }

  /* off 48: optional debug tail - u16 decim then n = BUF_WINDOW / decim u16
     samples per channel, channel major, taking every USB_STREAM_DECIM-th
     sample. */
  if (tail)
  {
    uint16_t n = (uint16_t)(BUF_WINDOW / USB_STREAM_DECIM);

    p = put16(p, (uint16_t)USB_STREAM_DECIM);
    for (uint8_t ch = 0U; ch < BUF_CH; ch++)
    {
      for (uint16_t i = 0U; i < n; i++)
      {
        p = put16(p, w->data[ch][(uint32_t)i * USB_STREAM_DECIM]);
      }
    }

    len = (uint16_t)((uint32_t)USB_HIT_EVENT_LEN + 2U +
                     ((uint32_t)BUF_CH * n * 2U));
  }

  s_hit_len = len;
}

void usb_stream_poll(void)
{
  uint16_t chunk;

  if (s_act_len == 0U)
  {
    if (s_hit_len != 0U)
    {
      s_act = s_hit;
      s_act_len = s_hit_len;      /* base event plus any waveform tail */
      s_hit_len = 0U;
    }
    else if (s_status_pend)
    {
      s_act = s_status;
      s_act_len = USB_STATUS_LEN;
      s_status_pend = false;
    }
    else
    {
      return;
    }

    s_off = 0U;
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
     the USB core is still reading.  A bare 48-byte event needs one call; a
     debug event with the waveform tail is chunked below. */
  if (s_off >= s_act_len)
  {
    if (usb_tx_idle())
    {
      s_act_len = 0U;
      if (s_act == s_hit)
      {
        s_sent++;
      }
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

uint32_t usb_stream_sent(void)
{
  return s_sent;
}

uint32_t usb_stream_dropped(void)
{
  return s_drop;
}
