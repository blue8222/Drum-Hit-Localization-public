/**
  ******************************************************************************
  * @file    usbd_composite.h
  * @brief   CDC (telemetry) + USB-MIDI composite for the development build.
  *
  *   interfaces 0,1  CDC  - telemetry and the runtime command channel
  *   interfaces 2,3  MIDI - the USBD_MIDI function
  *
  * Only built when USB_DEBUG_CDC = 1.  The operation build registers USBD_MIDI
  * on its own (interfaces 0,1) and has no CDC function at all.
  ******************************************************************************
  */
#ifndef USBD_COMPOSITE_H
#define USBD_COMPOSITE_H

#include "usbd_ioreq.h"

#ifdef __cplusplus
extern "C" {
#endif

#define COMPOSITE_CDC_IF     0U
#define COMPOSITE_MIDI_IF    2U
#define COMPOSITE_NUM_IF     4U

extern USBD_ClassTypeDef USBD_COMPOSITE;

#ifdef __cplusplus
}
#endif

#endif /* USBD_COMPOSITE_H */
