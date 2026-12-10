/**
  ******************************************************************************
  * @file    buf.c
  * @brief   Low latency 5-channel ADC capture ring. See buf.h for the design.
  ******************************************************************************
  */

#include "main.h"
#include "buf.h"

#include <string.h>

/* ---------------------------------------------------------------- handles -- */
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;
extern ADC_HandleTypeDef hadc4;
extern ADC_HandleTypeDef hadc5;
extern TIM_HandleTypeDef htim3;

/* Index 0..3 -> ADC2..ADC5 (TDOA sensors); index 4 -> ADC1 (aux input).
   The channel numbers must match CubeMX. */
static ADC_HandleTypeDef *const s_adc[BUF_CH] =
{
  &hadc2, &hadc3, &hadc4, &hadc5, &hadc1
};

static const uint32_t s_adc_channel[BUF_CH] =
{
  ADC_CHANNEL_3,   /* ADC2, PA6  */
  ADC_CHANNEL_1,   /* ADC3, PB1  */
  ADC_CHANNEL_3,   /* ADC4, PB12 */
  ADC_CHANNEL_1,   /* ADC5, PA8  */
  ADC_CHANNEL_2    /* ADC1, PA1  (centre/aux, not used by TDOA) */
};

/* ---------------------------------------------------------------- memory --- */
/* The five DMA channels write s_ring directly, in circular mode.  There is no
   staging buffer and no interrupt-side copy: the main loop only publishes how
   far the DMA has got. */
static uint16_t s_ring[BUF_CH][BUF_RING]     __attribute__((aligned(4)));
static uint16_t s_snap[BUF_CH][BUF_WINDOW]   __attribute__((aligned(4)));

/* ---------------------------------------------------------------- state ---- */
static volatile uint32_t s_written;      /* committed (safe to read) index      */
static uint32_t s_pos[BUF_CH];           /* DMA write offset, 0..BUF_RING-1     */
static uint32_t s_abs[BUF_CH];           /* absolute samples produced           */
static uint32_t s_scanned;               /* absolute index the detector reached */
static uint32_t s_last_written;          /* previous s_written, for the watchdog */
static uint32_t s_stall_tick;            /* HAL tick of the last advance        */
static volatile uint32_t s_dropped;      /* scanner fell out of the ring        */
static volatile uint32_t s_adc_errors;
static volatile uint32_t s_missed_win;   /* latches refused while busy          */

static volatile bool     s_win_busy;
static volatile bool     s_win_diag;
static volatile uint32_t s_win_start;
static volatile bool     s_win_pending;      /* finished, awaiting buf_poll()  */
static volatile uint32_t s_win_pend_start;
static volatile uint32_t s_latch_floor;      /* earliest sample a latch may use */
static buf_window_t      s_win;

/* A channel that stops advancing (ADC or DMA fault) freezes the commit index,
   because s_written is the minimum across all five.  Re-arm them after this
   long; the ring keeps 40 ms, so nothing is lost before the watchdog fires. */
#define BUF_STALL_MS 20U

_Static_assert((BUF_RING & (BUF_RING - 1U)) == 0U, "BUF_RING must be a power of two");
_Static_assert((BUF_RING % BUF_CHUNK) == 0U, "BUF_RING must be a multiple of BUF_CHUNK");
_Static_assert(BUF_WINDOW < BUF_RING, "window must fit inside the ring");

/* ---------------------------------------------------------------- helpers -- */

/* TIM3 is on APB1; the timer kernel clock doubles when the APB1 prescaler != 1. */
static uint32_t tim3_clk(void)
{
  uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
  uint32_t pclk  = HAL_RCC_GetPCLK1Freq();

  return ((ppre1 & 0x4U) != 0U) ? (pclk * 2U) : pclk;
}

static uint8_t channel_of(ADC_HandleTypeDef *hadc)
{
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    if (s_adc[ch] == hadc)
    {
      return ch;
    }
  }
  return 0xFFU;
}

static void adc_setup(uint8_t ch)
{
  ADC_ChannelConfTypeDef sConfig = {0};
  ADC_HandleTypeDef *hadc = s_adc[ch];

  /* HAL_ADC_Init() may be called again on an initialised handle to update
     parameters on the fly; MspInit (GPIO, clock, DMA link) is not repeated. */
  hadc->Init.ClockPrescaler      = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc->Init.Resolution          = ADC_RESOLUTION_12B;
  hadc->Init.DataAlign           = ADC_DATAALIGN_RIGHT;
  hadc->Init.ScanConvMode        = ADC_SCAN_DISABLE;
  hadc->Init.EOCSelection        = ADC_EOC_SINGLE_CONV;
  hadc->Init.LowPowerAutoWait    = DISABLE;
  hadc->Init.ContinuousConvMode  = DISABLE;
  hadc->Init.NbrOfConversion     = 1U;
  hadc->Init.DiscontinuousConvMode  = DISABLE;
  hadc->Init.ExternalTrigConv    = ADC_EXTERNALTRIG_T3_TRGO;
  hadc->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc->Init.DMAContinuousRequests = ENABLE;
  /* Overwrite mode, not preserved: no ADC interrupt is enabled in this project
     (the NVIC carries only the five DMA channels), so HAL_ADC_ErrorCallback()
     can never run to clear a latched overrun.  With ADC_OVR_DATA_PRESERVED the
     reference manual has the ADC discard every further conversion once OVR
     stays set - one dropped sample would silently kill that channel for good,
     and with the five-channel group that stops windows entirely.  Overwrite
     mode keeps converting; note_overrun() counts the event instead. */
  hadc->Init.Overrun             = ADC_OVR_DATA_OVERWRITTEN;
  hadc->Init.OversamplingMode    = DISABLE;

  if (HAL_ADC_Init(hadc) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel      = s_adc_channel[ch];
  sConfig.Rank         = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_12CYCLES_5;   /* 1.56 us @ 8 MHz ADC */
  sConfig.SingleDiff   = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset       = 0U;

  if (HAL_ADC_ConfigChannel(hadc, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_ADCEx_Calibration_Start(hadc, ADC_SINGLE_ENDED) != HAL_OK)
  {
    Error_Handler();
  }
}

/* ------------------------------------------------------------ window ------- */

__attribute__((optimize("O2")))
static void window_fill(uint32_t start)
{
  const uint32_t off = start & (BUF_RING - 1U);

  s_win.clipped = 0U;

  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    uint32_t head = BUF_RING - off;
    if (head > BUF_WINDOW)
    {
      head = BUF_WINDOW;
    }

    memcpy(&s_snap[ch][0], &s_ring[ch][off], head * sizeof(uint16_t));
    if (head < BUF_WINDOW)
    {
      memcpy(&s_snap[ch][head], &s_ring[ch][0],
             (BUF_WINDOW - head) * sizeof(uint16_t));
    }

    /* Clip and peak statistics over the snapshot, plus the baseline-relative
       peak and pre-roll swing that hit.c used to recompute in window_stats(). */
    uint32_t base_sum = 0U;
    uint16_t peak = 0U;
    uint16_t peak_rel = 0U;
    uint16_t pre_lo = 0xFFFFU;
    uint16_t pre_hi = 0U;
    uint16_t clip_n = 0U;
    uint16_t clip_first = 0xFFFFU;
    uint8_t  clipped = 0U;

    for (uint16_t i = 0U; i < BUF_ONSET_BASELINE; i++)
    {
      base_sum += s_snap[ch][i];
    }
    {
      const int32_t base = (int32_t)(base_sum / BUF_ONSET_BASELINE);

      for (uint16_t i = 0U; i < BUF_WINDOW; i++)
      {
        const uint16_t v = s_snap[ch][i];
        const uint16_t d = (v > BUF_MID) ? (uint16_t)(v - BUF_MID)
                                         : (uint16_t)(BUF_MID - v);
        const int32_t dv = (int32_t)v - base;
        const uint32_t db = (uint32_t)((dv < 0) ? -dv : dv);

        if (d > peak)
        {
          peak = d;
        }
        if (db > peak_rel)
        {
          peak_rel = (uint16_t)db;
        }
        if (i < BUF_PRE_P2P_SPAN)
        {
          if (v < pre_lo)
          {
            pre_lo = v;
          }
          if (v > pre_hi)
          {
            pre_hi = v;
          }
        }

        if ((v >= BUF_CLIP_HI) || (v <= BUF_CLIP_LO))
        {
          clip_n++;
          if (i > 0U)
          {
            const uint16_t prev = s_snap[ch][i - 1U];
            if ((prev >= BUF_CLIP_HI) || (prev <= BUF_CLIP_LO))
            {
              clipped = 1U;               /* run of >= 2 railed samples      */
              if (clip_first == 0xFFFFU)
              {
                clip_first = (uint16_t)(i - 1U);
              }
            }
          }
        }
      }

      s_win.base[ch] = base;
      s_win.peak_rel[ch] = peak_rel;
      s_win.pre_p2p[ch] = (pre_hi > pre_lo)
                              ? (uint16_t)(pre_hi - pre_lo) : 0U;
    }

    s_win.peak[ch]       = peak;
    s_win.clip_n[ch]     = clip_n;
    s_win.clip_first[ch] = clip_first;
    if (clipped != 0U)
    {
      s_win.clipped |= (uint8_t)(1U << ch);
    }
  }

  s_win.start      = start;
  s_win.len        = BUF_WINDOW;
  s_win.diagnostic = s_win_diag;
  s_win.data       = s_snap;

  buf_on_window(&s_win);
}

/* Interrupt context: mark the window finished and hand it to buf_poll(). */
__attribute__((optimize("O2")))
static void check_window(void)
{
  if (!s_win_busy)
  {
    return;
  }

  /* Completion lands on a chunk boundary; a slow scan can make the age larger
     than one window, which is fine as long as the head is still in the ring. */
  if ((int32_t)(s_written - s_win_start) >= (int32_t)BUF_WINDOW)
  {
    s_win_busy = false;

    if ((s_written - s_win_start) >= BUF_RING)
    {
      s_missed_win++;                       /* ring already overwrote the start */
    }
    else if (s_win_pending)
    {
      s_missed_win++;                       /* main loop is not draining */
    }
    else
    {
      s_win_pend_start = s_win_start;
      s_win_pending    = true;
    }
  }
}

/* ------------------------------------------------------------ chunk path --- */

/* Main-loop context: sample the five DMA write counters and publish the
   largest absolute index that is complete on every channel.  Nothing is
   copied here; the DMA already wrote the samples into s_ring. */
static void publish_written(void)
{
  uint32_t min_abs = 0xFFFFFFFFU;

  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    uint32_t pos = BUF_RING - __HAL_DMA_GET_COUNTER(s_adc[ch]->DMA_Handle);
    uint32_t abs;

    if (pos >= BUF_RING)
    {
      pos = 0U;                    /* CNDTR read raced the reload */
    }
    if (pos < s_pos[ch])
    {
      s_abs[ch] += BUF_RING;       /* wrapped: s_abs is now the ring base */
    }
    s_pos[ch] = pos;

    /* s_abs holds the absolute index of ring offset 0; the produced count is
       base + how far into the current pass the DMA has got. */
    abs = s_abs[ch] + pos;
    if (abs < min_abs)
    {
      min_abs = abs;
    }
  }

  min_abs &= ~(uint32_t)(BUF_CHUNK - 1U);      /* whole blocks only */

  if ((int32_t)(min_abs - s_written) > 0)
  {
    s_written = min_abs;
  }
}


/* ---------------------------------------------------------------- API ------ */

void buf_init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  s_written     = 0U;
  s_scanned     = 0U;
  s_last_written = 0U;
  s_dropped     = 0U;
  s_adc_errors  = 0U;
  s_missed_win  = 0U;
  s_win_busy    = false;
  s_win_start   = 0U;
  s_win_pending = false;
  s_stall_tick  = HAL_GetTick();
  /* The first samples after the ADC/DMA start are not settled; blank the
     detector for two windows so a step there cannot look like a strike. */
  s_latch_floor = 2U * BUF_WINDOW;

  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    s_pos[ch] = 0U;
    s_abs[ch] = 0U;
  }

  memset(s_ring, 0, sizeof(s_ring));
  memset(s_snap, 0, sizeof(s_snap));

  /* USB must preempt the ADC/DMA interrupt, otherwise the 3.9 kcallbacks/s
     from the five detectors starve enumeration and CDC traffic. */
  HAL_NVIC_SetPriority(USB_LP_IRQn, 0U, 0U);

  /* TIM3: one update event every sample period, exposed as TRGO so that all
     five ADCs convert on the same edge. 16 MHz / 160 = 100 kHz.  The divider
     must land exactly on BUF_FS_HZ: TDOA converts samples to distance with
     BUF_FS_HZ as the assumed rate, so a rounded divider would bias every fix. */
  {
    const uint32_t timer_clk = tim3_clk();
    const uint32_t ticks     = timer_clk / BUF_FS_HZ;

    if ((ticks == 0U) || (ticks > 65536U) || ((timer_clk % BUF_FS_HZ) != 0U))
    {
      Error_Handler();
    }

    /* ADC: synchronous mode, HCLK / 2 (ADC_CLOCK_SYNC_PCLK_DIV2), 12-bit
       conversion = 12.5 sampling + 12.5 conversion cycles.  Reject a clock
       tree where the ADC is over its 60 MHz limit or cannot finish a
       conversion inside one trigger period.  At 16 MHz HCLK this is 8 MHz. */
    {
      const uint32_t adc_clk = HAL_RCC_GetHCLKFreq() / 2U;

      if ((adc_clk > 60000000U) || ((adc_clk / 25U) < BUF_FS_HZ))
      {
        Error_Handler();
      }
    }

    htim3.Init.Prescaler         = 0U;
    htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim3.Init.Period            = ticks - 1U;
    htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
    {
      Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;

    if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
    {
      Error_Handler();
    }
  }

  /* Arm all five ADCs first, then let the trigger start them together. */
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    adc_setup(ch);

    if (HAL_ADC_Start_DMA(s_adc[ch], (uint32_t *)s_ring[ch], BUF_RING)
        != HAL_OK)
    {
      Error_Handler();
    }
  }

  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  /* Start the stall watchdog clock only now: ADC setup/calibration above can
     take tens of milliseconds, which must not look like a stalled stream. */
  s_stall_tick = HAL_GetTick();
}

bool buf_latch(uint32_t abs_sample, bool diagnostic)
{
  uint32_t primask = __get_PRIMASK();
  bool accepted = false;

  __disable_irq();

  if (!s_win_busy && !s_win_pending)
  {
    uint32_t start = (abs_sample > BUF_PRE_ROLL) ? (abs_sample - BUF_PRE_ROLL)
                                                 : 0U;
    int32_t age = (int32_t)(s_written - start);

    /* Reject a window whose head has already been overwritten, or an index
       that is still ahead of the write pointer (a detector running inside
       buf_on_chunk() sees samples not yet committed), and anything before the
       post-restart blanking floor.  The ring is 40.96 ms, so a trigger may be
       up to ~30 ms late and still be accepted. */
    if ((age < (int32_t)BUF_RING) && (age >= -(int32_t)BUF_CHUNK)
        && ((int32_t)(abs_sample - s_latch_floor) >= 0))
    {
      s_win_start = start;
      s_win_diag  = diagnostic;
      s_win_busy  = true;
      accepted    = true;
    }
  }
  else
  {
    s_missed_win++;
  }

  __set_PRIMASK(primask);
  return accepted;
}

uint32_t buf_written(void)
{
  return s_written;
}

__attribute__((optimize("O2")))
uint16_t buf_stream_chunk(uint16_t out[][BUF_STREAM_MAX], uint16_t max_n,
                          uint16_t decim, bool peak_hold,
                          uint32_t *pos, uint32_t *start)
{
  uint32_t p;
  uint32_t w;
  uint32_t avail;
  uint16_t n;
  uint32_t primask;

  if ((pos == NULL) || (start == NULL) || (decim == 0U) || (max_n == 0U))
  {
    return 0U;
  }

  w = s_written;
  p = *pos;

  if ((p == 0U) || ((int32_t)(w - p) < 0))
  {
    p = w;                 /* first call, or the host restarted */
  }

  avail = w - p;
  if (avail > BUF_RING)
  {
    p = w - BUF_RING;      /* consumer fell behind: skip the lost history */
    avail = BUF_RING;
  }

  n = (uint16_t)(avail / decim);
  if (n > max_n)
  {
    n = max_n;
  }
  if (n == 0U)
  {
    *pos = p;
    return 0U;
  }

  /* s_ring is written in BUF_CHUNK blocks by the DMA callbacks.  Only the
     region behind s_written is copied, and IRQs are masked for the short
     gather so a wrap cannot replace a sample mid-copy. */
  primask = __get_PRIMASK();
  __disable_irq();
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    uint32_t idx = p & (BUF_RING - 1U);

    for (uint16_t i = 0U; i < n; i++)
    {
      uint16_t best = s_ring[ch][idx];

      if (peak_hold)
      {
        uint16_t best_d = (best > BUF_MID) ? (uint16_t)(best - BUF_MID)
                                           : (uint16_t)(BUF_MID - best);

        for (uint16_t k = 1U; k < decim; k++)
        {
          uint16_t v;
          uint16_t d;

          idx = (idx + 1U) & (BUF_RING - 1U);
          v = s_ring[ch][idx];
          d = (v > BUF_MID) ? (uint16_t)(v - BUF_MID)
                            : (uint16_t)(BUF_MID - v);
          if (d > best_d)
          {
            best   = v;
            best_d = d;
          }
        }
      }
      else
      {
        idx = (idx + (decim - 1U)) & (BUF_RING - 1U);
      }

      out[ch][i] = best;
      idx = (idx + 1U) & (BUF_RING - 1U);
    }
  }
  __set_PRIMASK(primask);

  *start = p;
  *pos   = p + ((uint32_t)n * decim);
  return n;
}

uint32_t buf_dropped(void)
{
  return s_dropped;
}

uint32_t buf_adc_errors(void)
{
  return s_adc_errors;
}

uint32_t buf_missed(void)
{
  return s_missed_win;
}

/**
  * @brief  Re-arm all five ADCs on one common TIM3 edge.
  *
  * Used only when the per-channel streams are known to be out of step (a
  * duplicate check-in) or a check-in never arrives.  Stopping TIM3 first is
  * what makes the restart atomic: the ADCs are armed while no trigger runs, so
  * the first edge after TIM3 restarts starts all five together.  s_written is
  * deliberately left where it is - it stays monotonic for the host, and every
  * channel writes the next chunk at that same index.
  */
static void buf_restart(void)
{
  uint32_t primask = __get_PRIMASK();

  /* The whole sequence runs with interrupts masked: it is only a few tens of
     microseconds, and it keeps a DMA callback from taking the HAL lock or
     writing into the ring halfway through the re-arm. */
  __disable_irq();

  (void)HAL_TIM_Base_Stop(&htim3);

  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    (void)HAL_ADC_Stop_DMA(s_adc[ch]);
  }

  if (s_win_busy || s_win_pending)
  {
    s_missed_win++;                   /* a window in flight cannot be recovered */
  }
  s_win_busy    = false;
  s_win_pending = false;

  /* The DMA restarts at ring offset 0, so rebase the absolute index to the
     next ring boundary: everything below it is gone, and offset 0 now maps to
     the new base. */
  {
    const uint32_t base = (s_written + BUF_RING - 1U) &
                          ~(uint32_t)(BUF_RING - 1U);

    s_written = base;
    s_scanned = base;
    s_last_written = base;

    for (uint8_t ch = 0U; ch < BUF_CH; ch++)
    {
      s_pos[ch] = 0U;
      s_abs[ch] = base;
    }

    /* Blank the detector for two windows: the first samples after an ADC
       restart are not guaranteed to be settled, and a step there would look
       like a strike.  Latches older than this floor are refused. */
    s_latch_floor = base + (2U * BUF_WINDOW);
  }
  s_stall_tick = HAL_GetTick();

  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    if (HAL_ADC_Start_DMA(s_adc[ch], (uint32_t *)s_ring[ch], BUF_RING)
        != HAL_OK)
    {
      s_adc_errors++;
    }
  }

  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
  {
    s_adc_errors++;
  }

  s_stall_tick = HAL_GetTick();

  __set_PRIMASK(primask);
}

__attribute__((optimize("O2")))
void buf_poll(void)
{
  bool     pending;
  uint32_t start;
  uint32_t primask;
  uint32_t now = HAL_GetTick();

  primask = __get_PRIMASK();
  __disable_irq();
  publish_written();
  __set_PRIMASK(primask);

  /* A channel that stops advancing freezes s_written (it is the minimum across
     all five); re-arm the ADCs.  A loop that falls more than a ring behind
     loses that history, which is the only way a sample can be dropped. */
  if (s_written != s_last_written)
  {
    s_last_written = s_written;
    s_stall_tick = now;
  }
  else if ((now - s_stall_tick) >= BUF_STALL_MS)
  {
    buf_restart();
    return;
  }

  if ((int32_t)(s_written - s_scanned) > (int32_t)(BUF_RING - BUF_WINDOW))
  {
    s_dropped++;                     /* scanner fell out of the ring */
    s_scanned = s_written - BUF_WINDOW;
  }

  /* Scan every committed block, in order.  Nothing is copied: the DMA wrote
     the ring already, so a slow consumer only delays detection. */
  while ((int32_t)(s_written - s_scanned) >= (int32_t)BUF_CHUNK)
  {
    for (uint8_t ch = 0U; ch < BUF_CH; ch++)
    {
      buf_on_chunk(ch, s_scanned, &s_ring[ch][s_scanned & (BUF_RING - 1U)]);
    }
    s_scanned += BUF_CHUNK;
    check_window();
  }
  check_window();                    /* a window can finish without a new block */

  primask = __get_PRIMASK();
  __disable_irq();
  pending = s_win_pending;
  start   = s_win_pend_start;
  s_win_pending = false;
  __set_PRIMASK(primask);

  if (pending)
  {
    /* The ring still holds this window for at least 30 ms. */
    window_fill(start);
  }
}

/* ------------------------------------------------------------- callbacks --- */

/* No ADC IRQ is enabled, so the HAL error callback never runs and an overrun
   flag would otherwise be noticed by nobody.  Count it here instead: the DMA
   callbacks fire 3.9 k times a second, so a set OVR is spotted on the next
   chunk either way. */
static void note_overrun(ADC_HandleTypeDef *hadc)
{
  if (__HAL_ADC_GET_FLAG(hadc, ADC_FLAG_OVR) != 0U)
  {
    __HAL_ADC_CLEAR_FLAG(hadc, ADC_FLAG_OVR);
    s_adc_errors++;
  }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  uint8_t ch = channel_of(hadc);
  if (ch < BUF_CH)
  {
    note_overrun(hadc);
    /* No copy: the DMA is writing s_ring directly.  The counter wrap is
       detected from the DMA counter in buf_poll(). */
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  uint8_t ch = channel_of(hadc);
  if (ch < BUF_CH)
  {
    note_overrun(hadc);
  }
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
  s_adc_errors++;
  __HAL_ADC_CLEAR_FLAG(hadc, ADC_FLAG_OVR);
}

/* ------------------------------------------------------- weak algorithm ---- */

__weak void buf_on_chunk(uint8_t ch, uint32_t abs_index, const uint16_t *samples)
{
  (void)ch;
  (void)abs_index;
  (void)samples;
}

__weak void buf_on_window(const buf_window_t *window)
{
  (void)window;
}





