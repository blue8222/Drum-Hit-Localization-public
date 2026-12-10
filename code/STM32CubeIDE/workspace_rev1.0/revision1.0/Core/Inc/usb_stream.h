/**
  ******************************************************************************
  * @file    usb_stream.h
  * @brief   Binary frame transport from the capture buffer to the host over
  *          the USB CDC (virtual COM port).
  *
  * Two frame types, both little endian, both starting with a 2-byte magic and
  * a version byte so the host can resynchronise on a byte stream.
  *
  * HIT EVENT ('D','H') - version 2, 48 bytes plus an optional debug waveform
  * tail, one per latched window.  The strike has already been located on the
  * target, so the event carries the fix; the raw waveform is only appended when
  * USB_STREAM_DEBUG_WAVE is enabled (debug/calibration builds).  Without the
  * tail a 48-byte event fits in a single 64-byte CDC packet instead of the ~65
  * packets a 4 KB waveform needs.
  *
  *  off size  field
  *    0    2   'D','H'
  *    2    1   version (2)
  *    3    1   flags: bit0..3 channel clipped, bit4 solver result invalid,
  *                   bit5 waveform tail present (USB_HIT_FLAG_WAVE)
  *    4    4   seq, increments per submitted event
  *    8    4   start, absolute sample index of window[0]
  *   12    1   zone, 0..HIT_ZONE_COUNT-1, 0xFF = none
  *   13    1   solver iterations
  *   14    2   residual_mm, 0xFFFF = no fix
  *   16    2   x_mm, signed
  *   18    2   y_mm, signed
  *   20    2   radius_mm
  *   22    2   reserved (0)
  *   24    8   peak[4]   u16, window peak |x - mid|
  *   32    8   onset[4]  u16, first crossing in window, 0xFFFF = none
  *   40    8   tdoa[4]   i16, arrival offset vs earliest channel, samples
  *
  * Optional debug tail (build with USB_STREAM_DEBUG_WAVE=1; flag bit5 is set
  * whenever it is present).  Immediately after the 48-byte event:
  *   48    2   decim, u16 sample stride
  *   50  4*n*2  n = BUF_WINDOW / decim u16 samples per channel, channel major
  *              (all of ch0, then ch1, ...); sample i of channel ch is
  *              w->data[ch][i * decim]
  * Total event length = 50 + BUF_CH * n * 2.  When the switch is 0 the event is
  * exactly 48 bytes and bit5 is clear.
  *
  * STATUS FRAME ('D','S') - version 2, 28 bytes, one per second, health counters
  *    0    2   'D','S'
  *    2    1   version (2)
  *    3    1   reserved
  *    4    4   buf_written()
  *    8    4   buf_dropped()
  *   12    4   buf_adc_errors()
  *   16    4   buf_missed()
  *   20    4   events sent
  *   24    4   events dropped (USB busy or not enumerated)
  *
  * All entry points are non-blocking.  usb_stream_submit() must be called from
  * the main loop, never from an interrupt.
  ******************************************************************************
  */
#ifndef USB_STREAM_H
#define USB_STREAM_H

#include <stdint.h>

#include "buf.h"
#include "hit.h"

#ifdef __cplusplus
extern "C" {
#endif

#define USB_STREAM_VERSION    2U
#define USB_HIT_EVENT_LEN     48U
#define USB_STATUS_LEN        28U

/* 1 = append the decimated raw window after every event (debug/calibration
   builds).  Set to 0 to emit the bare 48-byte event; the tail dominates
   latency and USB bandwidth. */
#ifndef USB_STREAM_DEBUG_WAVE
#define USB_STREAM_DEBUG_WAVE 1
#endif

/* Sample stride for the optional tail; must divide BUF_WINDOW.
   DECIM=4 -> n=256 samples per channel, ~2 KB, still 40 us resolution. */
#ifndef USB_STREAM_DECIM
#define USB_STREAM_DECIM      4U
#endif

#if USB_STREAM_DEBUG_WAVE
_Static_assert((BUF_WINDOW % USB_STREAM_DECIM) == 0U,
               "decimation must divide the window");
#endif

/**
  * @brief  Queue a completed fix for transmission.  Drops it if one is in
  *         flight.
  * @param  hit  Derived fix fields, always required.
  * @param  w    Window whose samples feed the debug tail.  May be NULL, in
  *             which case no tail is emitted even when the switch is 1.
  */
void usb_stream_submit(const hit_result_t *hit, const buf_window_t *w);

/** Pump the transmission.  Call from the main loop as often as possible. */
void usb_stream_poll(void);

/** Queue a status frame if one is due (1 Hz).  Call from the main loop. */
void usb_stream_status(void);

/** Frames fully sent / dropped. */
uint32_t usb_stream_sent(void);
uint32_t usb_stream_dropped(void);

#ifdef __cplusplus
}
#endif

#endif /* USB_STREAM_H */
