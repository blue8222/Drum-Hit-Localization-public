/**
  ******************************************************************************
  * @file    buf.c
  * @brief   Low latency 4-channel ADC capture ring. See buf.h for the design.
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
extern TIM_HandleTypeDef htim3;

/* Index 0..3 -> ADC1..ADC4. The channel numbers must match CubeMX. */
static ADC_HandleTypeDef *const s_adc[BUF_CH] =
{
  &hadc1, &hadc2, &hadc3, &hadc4
};

static const uint32_t s_adc_channel[BUF_CH] =
{
  ADC_CHANNEL_3,   /* ADC1 */
  ADC_CHANNEL_3,   /* ADC2 */
  ADC_CHANNEL_1,   /* ADC3 */
  ADC_CHANNEL_3    /* ADC4 */
};

/* ---------------------------------------------------------------- memory --- */
static uint16_t s_stage[BUF_CH][BUF_STAGE]   __attribute__((aligned(4)));
static uint16_t s_ring[BUF_CH][BUF_RING]     __attribute__((aligned(4)));
static uint16_t s_snap[BUF_CH][BUF_WINDOW]   __attribute__((aligned(4)));

/* ---------------------------------------------------------------- state ---- */
static volatile uint32_t s_written;      /* committed samples per channel       */
static volatile uint32_t s_mask;         /* channels checked in for this group  */
static volatile uint32_t s_dropped;      /* partial groups discarded            */
static volatile uint32_t s_adc_errors;
static volatile uint32_t s_missed_win;   /* latches refused while busy          */

static volatile bool     s_win_busy;
static volatile uint32_t s_win_start;
static volatile bool     s_win_pending;      /* finished, awaiting buf_poll()  */
static volatile uint32_t s_win_pend_start;
static buf_window_t      s_win;


_Static_assert((BUF_RING & (BUF_RING - 1U)) == 0U, "BUF_RING must be a power of two");
_Static_assert((BUF_RING % BUF_CHUNK) == 0U, "BUF_RING must be a multiple of BUF_CHUNK");
_Static_assert(BUF_STAGE == (2U * BUF_CHUNK), "BUF_STAGE must be two chunks");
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
  hadc->Init.Overrun             = ADC_OVR_DATA_PRESERVED;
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

    /* Clip and peak statistics over the snapshot. */
    uint16_t peak = 0U;
    uint16_t clip_n = 0U;
    uint16_t clip_first = 0xFFFFU;
    uint8_t  clipped = 0U;

    for (uint16_t i = 0U; i < BUF_WINDOW; i++)
    {
      uint16_t v = s_snap[ch][i];
      uint16_t d = (v > BUF_MID) ? (uint16_t)(v - BUF_MID)
                                 : (uint16_t)(BUF_MID - v);

      if (d > peak)
      {
        peak = d;
      }

      if ((v >= BUF_CLIP_HI) || (v <= BUF_CLIP_LO))
      {
        clip_n++;
        if (i > 0U)
        {
          uint16_t prev = s_snap[ch][i - 1U];
          if ((prev >= BUF_CLIP_HI) || (prev <= BUF_CLIP_LO))
          {
            clipped = 1U;                 /* run of >= 2 railed samples      */
            if (clip_first == 0xFFFFU)
            {
              clip_first = (uint16_t)(i - 1U);
            }
          }
        }
      }
    }

    s_win.peak[ch]       = peak;
    s_win.clip_n[ch]     = clip_n;
    s_win.clip_first[ch] = clip_first;
    if (clipped != 0U)
    {
      s_win.clipped |= (uint8_t)(1U << ch);
    }
  }

  s_win.start = start;
  s_win.len   = BUF_WINDOW;
  s_win.data  = s_snap;

  buf_on_window(&s_win);
}

/* Interrupt context: mark the window finished and hand it to buf_poll(). */
static void check_window(void)
{
  if (!s_win_busy)
  {
    return;
  }

  /* Completion lands on a chunk boundary, so age is WINDOW..WINDOW+CHUNK-1. */
  if ((int32_t)(s_written - s_win_start) >= (int32_t)BUF_WINDOW)
  {
    s_win_busy = false;

    if (s_win_pending)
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

static void chunk_store(uint8_t ch, const uint16_t *src)
{
  const uint32_t bit = 1UL << ch;

  /* The same channel reporting twice means a peer check-in was lost: drop the
     partial group rather than let the four arrays drift out of alignment. */
  if ((s_mask & bit) != 0U)
  {
    s_dropped++;
    s_mask = 0U;
    s_written += BUF_CHUNK;
  }

  const uint32_t w = s_written;

  /* BUF_RING is a multiple of BUF_CHUNK, so a chunk never wraps. */
  memcpy(&s_ring[ch][w & (BUF_RING - 1U)], src, BUF_CHUNK * sizeof(uint16_t));

  buf_on_chunk(ch, w, src);

  s_mask |= bit;
  if (s_mask == ((1UL << BUF_CH) - 1UL))
  {
    s_mask = 0U;
    s_written = w + BUF_CHUNK;
    check_window();
  }
}

/* ---------------------------------------------------------------- API ------ */

void buf_init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  s_written     = 0U;
  s_mask        = 0U;
  s_dropped     = 0U;
  s_adc_errors  = 0U;
  s_missed_win  = 0U;
  s_win_busy    = false;
  s_win_start   = 0U;
  s_win_pending = false;

  memset(s_stage, 0, sizeof(s_stage));
  memset(s_ring, 0, sizeof(s_ring));
  memset(s_snap, 0, sizeof(s_snap));

  /* USB must preempt the ADC/DMA interrupt, otherwise the 12.5 kcallbacks/s
     from the four detectors starve enumeration and CDC traffic. */
  HAL_NVIC_SetPriority(USB_LP_IRQn, 0U, 0U);

  /* TIM3: one update event every sample period, exposed as TRGO so that all
     four ADCs convert on the same edge. 16 MHz / 160 = 100 kHz. */
  {
    uint32_t ticks = tim3_clk() / BUF_FS_HZ;

    if ((ticks == 0U) || (ticks > 65536U))
    {
      Error_Handler();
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

  /* Arm all four ADCs first, then let the trigger start them together. */
  for (uint8_t ch = 0U; ch < BUF_CH; ch++)
  {
    adc_setup(ch);

    if (HAL_ADC_Start_DMA(s_adc[ch], (uint32_t *)s_stage[ch], BUF_STAGE) != HAL_OK)
    {
      Error_Handler();
    }
  }

  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
}

bool buf_latch(uint32_t abs_sample)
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
       buf_on_chunk() sees samples not yet committed). */
    if ((age <= (int32_t)BUF_WINDOW) && (age >= -(int32_t)BUF_CHUNK))
    {
      s_win_start = start;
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

void buf_poll(void)
{
  bool     pending;
  uint32_t start;
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  pending = s_win_pending;
  start   = s_win_pend_start;
  s_win_pending = false;
  __set_PRIMASK(primask);

  if (!pending)
  {
    return;
  }

  /* Out of the interrupt: the ring still holds this window for ~5 ms. */
  window_fill(start);
}

/* ------------------------------------------------------------- callbacks --- */

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  uint8_t ch = channel_of(hadc);
  if (ch < BUF_CH)
  {
    chunk_store(ch, &s_stage[ch][0]);
  }
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  uint8_t ch = channel_of(hadc);
  if (ch < BUF_CH)
  {
    chunk_store(ch, &s_stage[ch][BUF_CHUNK]);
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
