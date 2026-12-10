/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct { int32_t peak; int32_t mean; } result_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_N        1024
#define ADC_HALF     (ADC_N / 2)
#define BLOCK        ADC_HALF
#define RING_SIZE    4096
#define TX_FIFO_SIZE 4096

#define SEND_RAW     1
#define PKT_RAW      0x01
#define PKT_RESULT   0x02
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern USBD_HandleTypeDef hUsbDeviceFS;

volatile uint16_t adc_dma[ADC_N];

static uint16_t in_ring[RING_SIZE];
static volatile uint32_t in_head = 0, in_tail = 0;

static uint8_t  tx_fifo[TX_FIFO_SIZE];
static uint32_t tx_head = 0, tx_tail = 0;
static uint8_t  tx_buf[64];
static uint16_t block[BLOCK];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void in_push(const volatile uint16_t *src, uint32_t n)
{
  uint32_t h = in_head;
  for (uint32_t i = 0; i < n; i++) { in_ring[h & (RING_SIZE - 1)] = src[i]; h++; }
  in_head = h;
}

static uint32_t in_peek(uint16_t *dst, uint32_t max)
{
  uint32_t t = in_tail, avail = in_head - t;
  if (avail > max) avail = max;
  for (uint32_t i = 0; i < avail; i++) dst[i] = in_ring[(t + i) & (RING_SIZE - 1)];
  return avail;
}

static void in_commit(uint32_t n) { in_tail += n; }

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc) { in_push(&adc_dma[0], ADC_HALF); }
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)     { in_push(&adc_dma[ADC_HALF], ADC_HALF); }

static uint8_t cdc_tx_ready(void)
{
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
  return (hcdc && hcdc->TxState == 0) ? 1 : 0;
}

static void tx_push(const uint8_t *src, uint32_t n)
{
  for (uint32_t i = 0; i < n; i++) {
    if ((tx_head - tx_tail) >= TX_FIFO_SIZE) break;
    tx_fifo[tx_head & (TX_FIFO_SIZE - 1)] = src[i];
    tx_head++;
  }
}

static void tx_push_frame(uint8_t type, const void *data, uint16_t len)
{
  uint8_t hdr[4] = { 0xAA, type, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
  tx_push(hdr, 4);
  tx_push((const uint8_t *)data, len);
}

static void usb_drain(void)
{
  if (!cdc_tx_ready()) return;
  uint32_t avail = tx_head - tx_tail;
  if (!avail) return;
  uint32_t n = (avail > 64) ? 64 : avail;
  for (uint32_t i = 0; i < n; i++) tx_buf[i] = tx_fifo[(tx_tail + i) & (TX_FIFO_SIZE - 1)];
  if (CDC_Transmit_FS(tx_buf, (uint16_t)n) == USBD_OK) tx_tail += n;
}

static result_t algorithm(const uint16_t *b, uint32_t n)
{
  result_t r = {0};
  int32_t max = 0, sum = 0;
  for (uint32_t i = 0; i < n; i++) { if ((int32_t)b[i] > max) max = b[i]; sum += b[i]; }
  r.peak = max;
  r.mean = sum / (int32_t)n;
  return r;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_DMA_Init();
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_USB_Device_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma, ADC_N);
  HAL_TIM_Base_Start(&htim2);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1) {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (in_peek(block, BLOCK) == BLOCK)
    {
      result_t r = algorithm(block, BLOCK);

#if SEND_RAW
      tx_push_frame(PKT_RAW, block, (uint16_t)(BLOCK * 2));
#endif
      tx_push_frame(PKT_RESULT, &r, (uint16_t)sizeof(r));

      in_commit(BLOCK);
    }
    usb_drain();
	}
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 12;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV4;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {
	}
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
