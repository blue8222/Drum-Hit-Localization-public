/**
  ******************************************************************************
  * @file    buf.h
  * @brief   Low latency 5-channel ADC capture ring for drum hit localisation.
  *
  * STM32G473CETx, 5 ADC inputs (ADC2, ADC3, ADC4, ADC5, ADC1), one channel
  * each, all fired from the same TIM3_TRGO edge at 100 kS/s/ch. The buffer
  * owns the ADC/DMA/timebase and hands the algorithm (a) live 128-sample
  * chunks and (b) a completed 10.24 ms window snapshot.
  *
  *   f_s            100 kHz          (TIM3 update event, 16 MHz / 160)
  *   chunk          128 samples      -> 1.28 ms detection granularity
  *   ring           4096 samples     -> 40.96 ms, 40 KB per channel
  *   window         1024 samples     -> 10.24 ms, 10 KB snapshot
  *   pre-roll       512 samples      -> 5.12 ms behind the latch index
  *
  * Memory: 5 * 4096 * 2 (ring, DMA destination) + 5 * 1024 * 2 (snapshot)
  *       = 50 KB of 128 KB SRAM.
  *
  * Channel index 0..3 maps to ADC2, ADC3, ADC4, ADC5 (the four TDOA
  * sensors); channel 4 maps to ADC1 (auxiliary input, captured and reported
  * at the same rate but excluded from the position fix). All five arrays are
  * index aligned, so TDOA is an integer subtraction of sample indices - no
  * timestamps.
  *
 * The five DMA channels write the ring directly in circular mode.  The main
 * loop only publishes how far behind it is: s_written is the largest index
 * complete on every channel, so a slow consumer can lag by up to one full
 * ring (40.96 ms) without losing a sample.  buf_on_chunk() and buf_on_window()
 * are called from buf_poll() in the main loop.
  ******************************************************************************
  */
#ifndef BUF_H
#define BUF_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------ geometry --- */
#define BUF_CH             5U       /* ADC2,3,4,5 (TDOA) + ADC1 (aux)          */
#define BUF_FS_HZ          100000U  /* per-channel sample rate                 */

#define BUF_CHUNK          128U     /* detector scan granularity (1.28 ms)     */
#define BUF_RING           4096U    /* power of two, multiple of BUF_CHUNK      */
#define BUF_WINDOW         1024U    /* 10.24 ms handed to the algorithm        */
#define BUF_PRE_ROLL       512U     /* 5.12 ms before the latch index          */
/* Window statistics are computed once in window_fill(), where the full window
   is already scanned for peak/clip, and handed to hit.c in the snapshot. */
#define BUF_ONSET_BASELINE (BUF_PRE_ROLL / 2U)   /* 2.56 ms baseline        */
#define BUF_PRE_P2P_SPAN   (BUF_PRE_ROLL - 128U) /* pre-roll swing window   */

/* --------------------------------------------- 12-bit, right aligned, 1V65 --- */
#define BUF_MID            2048U
#define BUF_CLIP_HI        4092U    /* >= this counts as railed high           */
#define BUF_CLIP_LO        3U       /* <= this counts as railed low            */

/* ------------------------------------------------------------ window ------ */
typedef struct
{
  uint32_t start;                    /* absolute index of window sample 0      */
  uint16_t len;                      /* == BUF_WINDOW                          */
  uint8_t  clipped;                  /* bit ch set if ch railed (run >= 2)     */
  uint16_t clip_n[BUF_CH];           /* number of railed samples per ch        */
  uint16_t clip_first[BUF_CH];       /* index of first railed sample, 0xFFFF   */
  uint16_t peak[BUF_CH];             /* max |x - BUF_MID|, 0..2047             */
  int32_t  base[BUF_CH];             /* mean of the first BUF_ONSET_BASELINE   */
  uint16_t peak_rel[BUF_CH];         /* max |x - base| over the whole window   */
  uint16_t pre_p2p[BUF_CH];          /* raw swing over BUF_PRE_P2P_SPAN        */
  bool     diagnostic;               /* host CAPTURE, not a hit: keep waveform */
  uint16_t (*data)[BUF_WINDOW];      /* snapshot, read-only, [ch][sample]      */
} buf_window_t;

/* ------------------------------------------------------------ API --------- */

/** Configure TIM3, the five ADCs and their DMA, then start capturing. */
void buf_init(void);

/**
  * @brief  Service completed windows. Call from the main loop as often as
  *         possible; the ring keeps a finished window for ~30 ms before it is
  *         overwritten, which is the deadline this function has to meet.
  */
void buf_poll(void);

/**
  * @brief  Latch a window that starts BUF_PRE_ROLL samples before @p abs_sample.
  * @param  abs_sample  sample index reported by buf_on_chunk()
  * @param  diagnostic  true for a host-requested raw capture: the event keeps
  *                     its waveform tail and suppresses MIDI.  Hit latches
  *                     pass false.
  * @retval true if accepted, false if a window is already in flight or the
  *         index is outside the ring.
  */
bool buf_latch(uint32_t abs_sample, bool diagnostic);

/** Samples written per channel so far (monotonic, wraps after ~11.9 h). */
uint32_t buf_written(void);

/** Maximum samples per channel in one streaming chunk. */
#define BUF_STREAM_MAX 64U

/**
  * @brief  Copy the next decimated chunk for the live stream.
  * @param  out     [BUF_CH][BUF_STREAM_MAX] destination
  * @param  max_n   cap on samples per channel
  * @param  decim   full-rate samples per emitted sample (1..256)
  * @param  peak_hold  true: emit the largest |x-mid| in each bucket, so a
  *                 short piezo impulse cannot be decimated away; false: emit
  *                 the first sample of each bucket (plain decimation)
  * @param  pos     next absolute sample to send; 0 starts from "now"
  * @param  start   receives the absolute index of out[ch][0]
  * @retval samples per channel copied, 0 when no full decimation step is ready
  *
  * Reads the ring behind s_written, so it never emits a partially written
  * chunk.  If the consumer falls more than one ring behind, the old data is
  * skipped and `start` jumps; the host sees the gap in its time axis.
  */
uint16_t buf_stream_chunk(uint16_t out[][BUF_STREAM_MAX], uint16_t max_n,
                          uint16_t decim, bool peak_hold,
                          uint32_t *pos, uint32_t *start);

/** Acquisition restarts forced because a check-in was duplicated or a partial
    group never completed.  Counts events, not samples; each restart is a few
    milliseconds of lost capture. */
uint32_t buf_dropped(void);

/** ADC/DMA error callbacks seen. */
uint32_t buf_adc_errors(void);

/** Latches refused because a window was already in flight. */
uint32_t buf_missed(void);

/* --------------------------------------------------- algorithm callbacks -- */
/* Both are __weak in buf.c: define them in your application to override.     */

/** Fresh contiguous chunk of BUF_CHUNK samples; abs_index of sample 0. */
void buf_on_chunk(uint8_t ch, uint32_t abs_index, const uint16_t *samples);

/** A latched window is complete. Valid until the next call. */
void buf_on_window(const buf_window_t *window);

#ifdef __cplusplus
}
#endif

#endif /* BUF_H */

