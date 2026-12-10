/**
  ******************************************************************************
  * @file    usb_stream.h
  * @brief   Binary frame transport from the capture buffer to the host over
  *          the USB CDC (virtual COM port).
  *
 * Frame types, all little endian, all starting with a 2-byte magic and a
 * version byte so the host can resynchronise on a byte stream.
  *
  * HIT EVENT ('D','H') - version 3, fixed 54 bytes, one per latched window.
  * The strike has already been located on the target, so the event carries the
  * fix, not the waveform.  All five captured channels (four TDOA sensors plus
  * the ADC1 auxiliary input) are reported; only the first four feed the solve.
  *
  *  off size  field
  *    0    2   'D','H'
  *    2    1   version (3)
  *    3    1   flags: bit0..4 channel clipped, bit5 solver result invalid,
  *                  bit6 waveform tail present
  *    4    4   seq, increments per submitted event
  *    8    4   start, absolute sample index of window[0]
  *   12    1   zone, 0..HIT_ZONE_COUNT-1, 0xFF = none
  *   13    1   solver iterations
  *   14    2   residual_mm, 0xFFFF = no fix
  *   16    2   x_mm, signed
  *   18    2   y_mm, signed
  *   20    2   radius_mm
  *   22    2   half_wave_q8: centre-sensor first half-wave, 1/8 samples,
  *              0 = not measured (no centre onset, clipped, or no crossing).
  *              Shortens as the strike moves away from the centre sensor, so
  *              it is a velocity-independent radial observable.
  *   24   10   peak[5]   u16, window peak |x - mid|
  *   34   10   onset[5]  u16, first crossing in window, 0xFFFF = none
  *   44   10   tdoa[5]   i16, arrival offset vs earliest TDOA channel, samples
  *
  * Optional debug tail (build with USB_STREAM_DEBUG_WAVE=1): after the 54-byte
  * event, `decim` u16 then BUF_CH * (BUF_WINDOW / decim) u16 samples, channel
  * major.  Enabled by default for the 5-channel host monitor; it costs ~80 USB
  * packets per hit and dominates end-to-end latency.
  *
  * STATUS FRAME ('D','S') - version 3, 28 bytes, one per second, health counters
  *    0    2   'D','S'
  *    2    1   version (3)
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
  *
  * PARAMS FRAME ('D','P') - version 1, 16 bytes, one per second
  *    0    2   'D','P'
 *   2    1   version (2)
  *    3    1   flags: bit0 MIDI enabled, bit1 mapping LINEAR,
  *               bit2 mapping SLICES
  *    4    1   divisions (zone count)
  *    5    1   MIDI note base
  *    6    1   MIDI channel, 1..16
  *    7    1   reserved
  *    8    2   head radius, 0.1 mm units
  *   10    2   radial zone width, 0.01 mm units
 *   12    4   reserved
 *
 * TUNING FRAME ('D','T') - version 1, 50 bytes, one per GET TUNING request.
 * Readback of the live tuning block, so the host can confirm that every SET it
 * pushed was accepted instead of trusting a write-only command.
 *    0    2   'D','T'
 *    2    1   version (1)
 *    3    1   flags: bit0 a saved record was loaded this boot,
 *                  bit1 g_tuning modified since the last SAVE
 *    4    4   speed_mm_s * 10
 *    8   10   onset_offset[5]  i16, samples x10
 *   18   10   peak_gain_q8[5]  u16, raw Q8 (256 = unity)
 *   28    8   sensor_x[4]      i16, mm x10 (aux channel has no geometry)
 *   36    8   sensor_y[4]      i16, mm x10
 *   44    1   map
 *   45    1   divisions
 *   46    1   note_base
 *   47    1   midi_channel
 *   48    1   midi_enable
 *   49    1   reserved
 *
 * DETECTOR FRAME ('D','X') - version 2, 24 bytes, one per GET DETECTOR request.
 *   0    2   'D','X'
 *   2    1   version (2)
 *   3    1   flags: bit0 a saved record was loaded this boot,
 *                  bit1 g_tuning modified since the last SAVE,
 *                  bit2 half-wave fusion disabled (SET HALFWAVE OFF),
 *                  bit3 centre TDOA fallback disabled (SET CENTRE OFF)
 *   4    4   noise_sigma * 1000
 *   8    4   noise_floor_min * 100
 *  12    2   trig_margin, ADC codes/sample
 *  14    2   onset_edge, samples
 *  16    4   holdoff_samples
 *  20    2   min_amp, ADC codes (instantaneous trigger amplitude floor)
 *  22    2   min_peak, ADC codes (window-amplitude gate; 0 = disabled)
 *
 * DIRECTION FRAME ('D','Y') - version 1, 20 bytes, one per GET DIRSCALE request.
 *   0    2   'D','Y'
 *   2    1   version (1)
 *   3    1   flags: bit0 a saved record was loaded this boot,
 *                  bit1 g_tuning modified since the last SAVE
 *   4   16   direction_scale_q8[8], sector order E,NE,N,NW,W,SW,S,SE
 *
 * LATENCY FRAME ('D','L') - version 3, 37 bytes, one per sent MIDI Note On.
 * Timestamps come from the DWT cycle counter in microseconds.
 *   0    2   'D','L'
 *   2    1   version (3)
 *   3    1   flags: bit0 low-confidence fix, bit1 reserved
 *   4    4   start, absolute sample index of window[0]
 *   8    4   trigger_sample, absolute sample index of the first detection
 *  12    4   trigger_us
 *  16    4   note_us
 *  20    4   latency_us = note_us - trigger_us
 *  24    4   note_sample, committed sample index when the note was queued
 *  28    4   midi_us, time spent inside midi_hit()
 *  32    1   MIDI note
 *  33    1   MIDI velocity
 *  34    1   zone, 0..HIT_ZONE_COUNT-1
 *  35    1   MIDI channel, 1..16
 *  36    1   perimeter sensors that crossed (0..4)
 *
 * ZONE-RADII FRAME ('D','Z') - version 1, 72 bytes, one per GET ZRADII request.
 *   0    2   'D','Z'
 *   2    1   version (1)
 *   3    1   flags: bit0 custom radial boundaries active
 *   4    1   divisions
 *   5    1   boundary count (divisions - 1)
 *   6    2   reserved
 *   8   64   radial_zone_mm10[32], u16 in 0.1 mm units
 */
#ifndef USB_STREAM_H
#define USB_STREAM_H

#include <stdint.h>

#include "buf.h"
#include "hit.h"

#ifdef __cplusplus
extern "C" {
#endif

#define USB_STREAM_VERSION    3U
#define USB_HIT_EVENT_LEN     54U
#define USB_STATUS_LEN        28U
#define USB_PARAMS_LEN        16U
#define USB_TUNING_LEN        50U
#define USB_DETECTOR_LEN      24U
#define USB_DETECTOR_VERSION  2U
#define USB_DIRECTION_LEN     20U
#define USB_LATENCY_LEN       37U
#define USB_ZONE_RADII_LEN    72U

/* Live wave frame: 'D','W', version 2, 16-byte header, then BUF_CH * n u16.
   Same header layout as the legacy v1 wave frame, but v2 carries five channels
   and is peak-held so a short piezo impulse is not decimated away.  Host accumulates the chunks
   into a scrolling window (drum_monitor --live). */
#define USB_WAVE_VERSION      2U
#define USB_WAVE_HDR_LEN      16U
#define USB_WAVE_INTERVAL_MS  20U

/* v3 event flag bits. */
#define USB_HIT_FLAG_CLIPPED  0x1FU   /* bit0..4: channel clipped           */
#define USB_HIT_FLAG_INVALID  0x20U   /* bit5: no position (echo/too weak)  */
#define USB_HIT_FLAG_WAVE     0x40U   /* bit6: waveform tail follows        */
#define USB_HIT_FLAG_LOW_CONF 0x80U   /* bit7: position is a guess          */

/* v1 tuning frame flag bits. */
#define USB_TUNING_FLAG_LOADED 0x01U  /* bit0: saved record loaded at boot  */
#define USB_TUNING_FLAG_DIRTY  0x02U  /* bit1: changed since the last SAVE  */
#define USB_DETECTOR_FLAG_HALFWAVE_OFF 0x04U  /* bit2: half-wave fusion disabled */
#define USB_DETECTOR_FLAG_CENTRE_OFF   0x08U  /* bit3: centre TDOA fallback off */
#define USB_LATENCY_FLAG_LOW_CONF      0x01U  /* bit0: fix was a guess */
#define USB_ZONE_RADII_VALID           0x01U  /* bit0: custom radii active */

/* 1 = append the raw window after every event so the host can plot all five
   channels.  Set 0 for the compact 54-byte event (lower latency). */
#ifndef USB_STREAM_DEBUG_WAVE
#define USB_STREAM_DEBUG_WAVE 1
#endif

/* Samples per channel in the optional tail; must divide BUF_WINDOW. */
#ifndef USB_STREAM_DECIM
#define USB_STREAM_DECIM      2U
#endif

#if USB_STREAM_DEBUG_WAVE
_Static_assert((BUF_WINDOW % USB_STREAM_DECIM) == 0U,
               "decimation must divide the window");
#endif

/** Queue a completed fix for transmission.  Drops it if one is in flight.
    @p w supplies the optional waveform tail; it may be NULL when the tail is
    disabled. */
void usb_stream_submit(const hit_result_t *hit, const buf_window_t *w);

/** Pump the transmission.  Call from the main loop as often as possible. */
void usb_stream_poll(void);

/** Queue a status frame if one is due (1 Hz).  Call from the main loop. */
void usb_stream_status(void);

/** Queue a params frame if one is due (1 Hz).  Carries the live zone mapping
    so the host can draw the bands the device is actually using. */
void usb_stream_params(void);

/** Queue a params frame now, bypassing the 1 Hz period.  Used by GET PARAMS so
    the host does not have to wait for the next periodic frame. */
void usb_stream_params_now(void);

/** Queue a tuning readback frame ('D','T').  Sent once per request, after any
    pending hit, status and params frame. */
void usb_stream_tuning(void);

/** Queue a detector readback frame ('D','X').  Sent once per request, after any
    pending hit, status, params and tuning frame. */
void usb_stream_detector(void);

/** Queue a direction-scale readback frame ('D','Y').  Sent once per request,
    after the other periodic and readback frames. */
void usb_stream_direction(void);

/** Queue a latency frame ('D','L') for one MIDI Note On. */
void usb_stream_latency(uint32_t start, uint32_t trigger_sample,
                        uint32_t trigger_us, uint32_t note_us,
                        uint32_t latency_us, uint32_t note_sample,
                        uint32_t midi_us, uint8_t flags, uint8_t note,
                        uint8_t velocity, uint8_t zone, uint8_t channel,
                        uint8_t perim_count);

/** Queue a custom radial-boundary readback frame ('D','Z'). */
void usb_stream_zone_radii(void);

/** Start continuous decimated streaming (STREAM ON).  @p decim is clamped to
    4..256; 64 gives ~1.56 kS/s/ch, enough for a 3 s scrolling view at
    USB_WAVE_INTERVAL_MS. */
void usb_stream_wave_on(uint16_t decim);

/** Stop continuous streaming (STREAM OFF).  A frame already on the wire is
    allowed to finish. */
void usb_stream_wave_off(void);

/** Build and queue the next wave chunk when due.  Call from the main loop. */
void usb_stream_wave_poll(void);

/** Frames fully sent / dropped. */
uint32_t usb_stream_sent(void);
uint32_t usb_stream_dropped(void);

#ifdef __cplusplus
}
#endif

#endif /* USB_STREAM_H */



