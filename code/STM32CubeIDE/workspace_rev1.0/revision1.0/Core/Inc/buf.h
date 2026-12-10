/**
  ******************************************************************************
  * @file    buf.h
  * @brief   Low latency 4-channel ADC capture ring for drum hit localisation.
  *
  * STM32G473CETx, 4 ADCs (ADC1..ADC4), one channel each, all fired from the
  * same TIM3_TRGO edge at 100 kS/s/ch. The buffer owns the ADC/DMA/timebase
  * and hands the algorithm (a) live 128-sample chunks and (b) a completed
  * 10.24 ms window snapshot.
  *
  *   f_s            100 kHz          (TIM3 update event, 16 MHz / 160)
  *   chunk          128 samples      -> 1.28 ms detection granularity
  *   ring           4096 samples     -> 40.96 ms, 32 KB
  *   window         1024 samples     -> 10.24 ms, 8 KB snapshot
  *   pre-roll       512 samples      -> 5.12 ms behind the latch index
  *
  * Memory: 4 * 256 * 2 (DMA staging) + 4 * 4096 * 2 (ring)
  *       + 4 * 1024 * 2 (snapshot) = 42.0 KB of 128 KB SRAM.
  *
  * Channel index 0..3 maps to ADC1..ADC4. All four arrays are index aligned,
  * so TDOA is an integer subtraction of sample indices - no timestamps.
  *
 * Interrupt context: buf_on_chunk() is called from the DMA interrupt at
 * 3.1 kHz total and must stay short. buf_on_window() is called from buf_poll()
 * in the main loop, never from an interrupt.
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
#define BUF_CH             4U       /* ADC1..ADC4                              */
#define BUF_FS_HZ          100000U  /* per-channel sample rate                 */

#define BUF_CHUNK          128U     /* samples per ISR (1.28 ms)               */
#define BUF_STAGE          (2U * BUF_CHUNK) /* DMA block = 2 chunks             */
#define BUF_RING           4096U    /* power of two, multiple of BUF_CHUNK      */
#define BUF_WINDOW         1024U    /* 10.24 ms handed to the algorithm        */
#define BUF_PRE_ROLL       512U     /* 5.12 ms before the latch index          */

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
  uint16_t (*data)[BUF_WINDOW];      /* snapshot, read-only, [ch][sample]      */
} buf_window_t;

/* ------------------------------------------------------------ API --------- */

/** Configure TIM3, the four ADCs and their DMA, then start capturing. */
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
  * @retval true if accepted, false if a window is already in flight or the
  *         index is outside the ring.
  */
bool buf_latch(uint32_t abs_sample);

/** Samples written per channel so far (monotonic, wraps after ~11.9 h). */
uint32_t buf_written(void);

/** Groups dropped because a channel check-in was missed. */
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
