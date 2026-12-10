/**
  ******************************************************************************
  * @file    usbd_composite.c
  * @brief   CDC (telemetry) + USB-MIDI composite.  See usbd_composite.h.
  *
  * The CDC half is the stock USBD_CDC class, so the working telemetry and
  * command channel are untouched.  The MIDI half is USBD_MIDI, used both for
  * its class methods and for its descriptor body (USBD_MIDI_BuildFunction
  * with interface base 2), so the function descriptor is byte-identical to
  * the MIDI-only build apart from the interface numbers.
  *
  * Interface Association Descriptors group the two functions for Windows,
  * which binds a parent driver per function on a multi-interface device.
  ******************************************************************************
  */

#include "usbd_composite.h"
#include "usbd_midi.h"
#include "usbd_cdc.h"
#include "usbd_ctlreq.h"

#include <stddef.h>
#include <string.h>

/* --------------------------------------------------------------- defines -- */

#define MIDI_IN_NUM        (MIDI_EPIN_ADDR & 0x7FU)
#define MIDI_OUT_NUM       (MIDI_EPOUT_ADDR & 0x7FU)

/* IAD bFunctionSubClass for the MIDI function.  0x00 is the value the last
   tested build enumerated with under Windows' usbaudio path; 0x03 asks the
   Windows 11 24H2 MIDI service (usbmidi2.sys) to bind instead.  Both are
   worth a single flash if the port enumerates but stays silent. */
#ifndef MIDI_IAD_SUBCLASS
#define MIDI_IAD_SUBCLASS  0x00U
#endif

/* ---------------------------------------------------------------- state --- */

static uint8_t s_cfg[256];
static uint16_t s_cfg_len;
static bool s_cfg_ready;

extern USBD_HandleTypeDef hUsbDeviceFS;

/* --------------------------------------------------------- descriptors --- */

static uint8_t *copy(uint8_t *dst, const uint8_t *src, uint16_t length)
{
  memcpy(dst, src, length);
  return dst + length;
}

static void build_config(void)
{
  static const uint8_t iad_cdc[8] =
  {
    0x08, USB_DESC_TYPE_IAD, COMPOSITE_CDC_IF, 0x02, 0x02, 0x02, 0x01, 0x00
  };
  static const uint8_t iad_midi[8] =
  {
    0x08, USB_DESC_TYPE_IAD, COMPOSITE_MIDI_IF, 0x02, 0x01,
    MIDI_IAD_SUBCLASS, 0x00, 0x00
  };

  uint16_t cdc_len = 0U;
  const uint8_t *cdc = USBD_CDC.GetFSConfigDescriptor(&cdc_len);
  uint8_t *p = s_cfg;

  /* Configuration header; wTotalLength is patched once the size is known. */
  *p++ = 0x09;
  *p++ = USB_DESC_TYPE_CONFIGURATION;
  *p++ = 0x00;
  *p++ = 0x00;
  *p++ = COMPOSITE_NUM_IF;
  *p++ = 0x01;                      /* bConfigurationValue */
  *p++ = 0x00;                      /* iConfiguration */
  *p++ = 0xC0;                      /* self powered */
  *p++ = 0x32;                      /* 100 mA */

  p = copy(p, iad_cdc, sizeof(iad_cdc));

  /* The CDC class descriptor already carries absolute interface and endpoint
     numbers, so its body is copied verbatim after its own 9-byte header. */
  if (cdc_len > 9U)
  {
    p = copy(p, cdc + 9U, (uint16_t)(cdc_len - 9U));
  }

  p = copy(p, iad_midi, sizeof(iad_midi));
  p += USBD_MIDI_BuildFunction(p, COMPOSITE_MIDI_IF);

  s_cfg_len = (uint16_t)(p - s_cfg);
  s_cfg[2] = (uint8_t)(s_cfg_len & 0xFFU);
  s_cfg[3] = (uint8_t)(s_cfg_len >> 8);
}

static uint8_t *composite_cfg_desc(uint16_t *length)
{
  if (!s_cfg_ready)
  {
    build_config();
    s_cfg_ready = true;
  }

  *length = s_cfg_len;
  return s_cfg;
}

/* ------------------------------------------------------------ composite -- */

static uint8_t composite_init(USBD_HandleTypeDef *pdev, uint8_t cfgidx)
{
  if (USBD_CDC.Init(pdev, cfgidx) != (uint8_t)USBD_OK)
  {
    return (uint8_t)USBD_FAIL;
  }

  return USBD_MIDI.Init(pdev, cfgidx);
}

static uint8_t composite_deinit(USBD_HandleTypeDef *pdev, uint8_t cfgidx)
{
  (void)USBD_MIDI.DeInit(pdev, cfgidx);

  return USBD_CDC.DeInit(pdev, cfgidx);
}

static uint8_t composite_setup(USBD_HandleTypeDef *pdev,
                               USBD_SetupReqTypedef *req)
{
  const uint8_t recipient = (uint8_t)(req->bmRequest & USB_REQ_RECIPIENT_MASK);

  /* Dispatch by recipient and interface; wIndex alone is an endpoint address
     for endpoint requests, which would falsely route 0x83 to the MIDI class
     or a CDC endpoint to the MIDI handler. */
  if (recipient == USB_REQ_RECIPIENT_ENDPOINT)
  {
    const uint8_t ep = LOBYTE(req->wIndex);

    if ((ep == MIDI_EPIN_ADDR) || (ep == MIDI_EPOUT_ADDR))
    {
      return USBD_MIDI.Setup(pdev, req);
    }

    return USBD_CDC.Setup(pdev, req);
  }

  if (recipient == USB_REQ_RECIPIENT_INTERFACE)
  {
    const uint8_t itf = LOBYTE(req->wIndex);

    if ((itf == COMPOSITE_MIDI_IF) || (itf == (COMPOSITE_MIDI_IF + 1U)))
    {
      return USBD_MIDI.Setup(pdev, req);
    }
  }

  return USBD_CDC.Setup(pdev, req);
}

static uint8_t composite_data_in(USBD_HandleTypeDef *pdev, uint8_t epnum)
{
  if (epnum == MIDI_IN_NUM)
  {
    return USBD_MIDI.DataIn(pdev, epnum);
  }

  return USBD_CDC.DataIn(pdev, epnum);
}

static uint8_t composite_data_out(USBD_HandleTypeDef *pdev, uint8_t epnum)
{
  if (epnum == MIDI_OUT_NUM)
  {
    return USBD_MIDI.DataOut(pdev, epnum);
  }

  return USBD_CDC.DataOut(pdev, epnum);
}

/* ---------------------------------------------------------------- class -- */

USBD_ClassTypeDef USBD_COMPOSITE =
{
  composite_init,
  composite_deinit,
  composite_setup,
  NULL,                             /* EP0_TxSent              */
  NULL,                             /* EP0_RxReady             */
  composite_data_in,
  composite_data_out,
  NULL,                             /* SOF                     */
  NULL,                             /* IsoINIncomplete         */
  NULL,                             /* IsoOUTIncomplete        */
  NULL,                             /* GetHSConfigDescriptor   */
  composite_cfg_desc,
  NULL,                             /* GetOtherSpeedConfig     */
  NULL,                             /* GetDeviceQualifier      */
#if (USBD_SUPPORT_USER_STRING_DESC == 1U)
  NULL,                             /* GetUsrStrDescriptor     */
#endif
};
