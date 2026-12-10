/**
  ******************************************************************************
  * @file    usb_cmd.h
  * @brief   Host -> device byte channel over the CDC OUT endpoint.
  *
  * CDC_Receive_FS() runs in the USB interrupt and pushes every received byte
  * into a 1024-byte single-producer/single-consumer ring.  The main loop drains
  * it through usb_cmd_pop().  Bytes are dropped when the ring is full; no
  * back-pressure is applied to the host.
  *
  * The consumer half lives next to the CDC glue in usbd_cdc_if.c, because the
  * ring is touched by the USB interrupt there.
  ******************************************************************************
  */
#ifndef USB_CMD_H
#define USB_CMD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  Pop one byte from the host->device ring.
  * @param  out  destination, written only when a byte is available
  * @retval true if a byte was returned
  */
bool usb_cmd_pop(uint8_t *out);

#ifdef __cplusplus
}
#endif

#endif /* USB_CMD_H */
