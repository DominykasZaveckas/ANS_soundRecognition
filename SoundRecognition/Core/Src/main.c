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
#include "spi.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include <string.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
#define FRAME 512                       // 256 atskaitos kiekvienam kanalui
uint16_t adc_buf[FRAME * 2];            // DMA buferis: [IN0, IN1, IN0, IN1, ...]
volatile uint8_t half_ready = 0, full_ready = 0;
static uint8_t tx_pkt[2 + FRAME * 2];
extern USBD_HandleTypeDef hUsbDeviceFS;

#define POT_100K  256
#define POT_10K   26

static float   noise_floor = 5.0f;   // prisitaikantis triukšmo lygis (ADC vnt.)
static uint8_t speech = 0;
static uint8_t on_cnt = 0, off_cnt = 0;
volatile float dbg_rms = 0, dbg_thr = 0;   // žiūrėti Live Expressions
static uint32_t dbg_tick = 0;
static uint8_t  dbg_pkt[11];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void send_frame(const uint16_t *src);
static void pot_set(uint8_t ch, uint16_t val);
static void vad_process(const uint16_t *src);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_SPI1_Init();
  MX_TIM3_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  HAL_GPIO_WritePin(POT_CS_GPIO_Port, POT_CS_Pin, GPIO_PIN_SET);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buf, FRAME * 2);
  HAL_TIM_Base_Start(&htim3);
  HAL_GPIO_WritePin(POT_CS_GPIO_Port, POT_CS_Pin, GPIO_PIN_SET);
  HAL_Delay(10);
  pot_set(0, 256);   // pirmas kanalas -> 100k
  pot_set(1, 256);   // antras kanalas -> 100k
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  if (half_ready) { half_ready = 0; vad_process(&adc_buf[0]);     send_frame(&adc_buf[0]);     }
	  if (full_ready) { full_ready = 0; vad_process(&adc_buf[FRAME]); send_frame(&adc_buf[FRAME]); }

	  if (HAL_GetTick() - dbg_tick >= 100) {
	      dbg_tick = HAL_GetTick();
	      USBD_CDC_HandleTypeDef *hc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
	      if (hc != NULL && hc->TxState == 0) {
	          float r = dbg_rms, t = dbg_thr;
	          dbg_pkt[0] = 0xAA;
	          dbg_pkt[1] = 0x56;
	          memcpy(&dbg_pkt[2], &r, 4);
	          memcpy(&dbg_pkt[6], &t, 4);
	          dbg_pkt[10] = speech;
	          CDC_Transmit_FS(dbg_pkt, sizeof(dbg_pkt));
	      }
	  }
	      }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */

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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *h) { half_ready = 1; }
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *h)     { full_ready = 1; }

static void send_frame(const uint16_t *src)
{
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
    if (hcdc == NULL || hcdc->TxState != 0) return;   // USB užimtas arba neprijungtas, kadras praleidžiamas

    tx_pkt[0] = 0xAA;
    tx_pkt[1] = 0x55;
    memcpy(&tx_pkt[2], src, FRAME * 2);
    CDC_Transmit_FS(tx_pkt, sizeof(tx_pkt));
}
static void pot_set(uint8_t ch, uint16_t val)
{
    if (val > 256) val = 256;
    uint8_t tx[2];
    tx[0] = (uint8_t)((ch << 4) | ((val >> 8) & 0x03));   // adresas | komanda 00 (write) | D9:D8
    tx[1] = (uint8_t)(val & 0xFF);
    HAL_GPIO_WritePin(POT_CS_GPIO_Port, POT_CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi1, tx, 2, 10);
    HAL_GPIO_WritePin(POT_CS_GPIO_Port, POT_CS_Pin, GPIO_PIN_SET);
}
// src: FRAME atskaitų, perpintų [IN0, IN1, IN0, IN1, ...]
static void vad_process(const uint16_t *src)
{
    const int N = FRAME / 2;
    float s0 = 0, q0 = 0, s1 = 0, q1 = 0;
    for (int i = 0; i < N; i++) {
        float a = src[2 * i], b = src[2 * i + 1];
        s0 += a; q0 += a * a;
        s1 += b; q1 += b * b;
    }
    float v0 = q0 / N - (s0 / N) * (s0 / N);   // dispersija be nuolatinės dedamosios
    float v1 = q1 / N - (s1 / N) * (s1 / N);
    float rms = sqrtf(fmaxf(fmaxf(v0, v1), 0.0f)); // stipresnis iš dviejų mikrofonų

    float thr = noise_floor * 2.5f + 4.0f;
    dbg_rms = rms; dbg_thr = thr;

    // triukšmo lygio sekimas
    if (!speech && rms < thr) noise_floor += 0.02f  * (rms - noise_floor);
    else                      noise_floor += 0.001f * (rms - noise_floor);

    if (rms > thr) { if (on_cnt < 255)  on_cnt++;  off_cnt = 0; }
    else           { if (off_cnt < 255) off_cnt++; on_cnt  = 0; }

    if (!speech && on_cnt >= 3) {          // ~48 ms virš slenksčio
        speech = 1;
        pot_set(0, POT_10K);
        pot_set(1, POT_10K);
    } else if (speech && off_cnt >= 40) {  // ~640 ms tylos
        speech = 0;
        pot_set(0, POT_10K); // buvo 100k
        pot_set(1, POT_10K);
    }
}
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
  while (1)
  {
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
