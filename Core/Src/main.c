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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define WS2812_LED_COUNT        12U
#define WS2812_BITS_PER_LED     24U
#define WS2812_RESET_SLOTS      64U
#define WS2812_BUFFER_LEN       ((WS2812_LED_COUNT * WS2812_BITS_PER_LED) + WS2812_RESET_SLOTS)
#define WS2812_T0H_NS           350U
#define WS2812_T1H_NS           700U
#define WS2812_PERIOD_NS        1250U
#define WS2812_DMA_TIMEOUT_MS   20U
#define LED_UPDATE_MS           40U

#define ADC_RAW_MIN             80U
#define ADC_RAW_MAX             4015U
#define ADC_SAMPLE_COUNT        8U
#define NEXTION_UPDATE_MS       100U

#define RPM_MIN                 0U
#define RPM_MAX                 10000U
#define RPM_PER_LED             1000U
#define RPM_USED_LED_COUNT      10U
#define RPM_YELLOW_START        6000U
#define RPM_RED_START           8000U

#define RPM_LED_BRIGHTNESS      90U
#define RPM_REDZONE_BLINK_MS    80U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim1;
DMA_HandleTypeDef hdma_tim1_ch1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static uint16_t ws2812_pwm_buffer[WS2812_BUFFER_LEN];
static volatile uint8_t ws2812_dma_ready = 1;
static volatile uint32_t ws2812_dma_done_count = 0;
static volatile uint32_t ws2812_dma_start_fail_count = 0;
static uint16_t ws2812_pwm_0 = 0;
static uint16_t ws2812_pwm_1 = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */
static void WS2812_InitTimings(void);
static uint8_t PercentToByte(uint8_t percent);
static uint8_t WS2812_WaitUntilReady(uint32_t timeout_ms);
static uint16_t ADC_ReadRawAverage(void);
static uint16_t ADC_RawToRpm(uint16_t raw);
static void WS2812_ShowRpmIndicator(uint16_t rpm);
static void Nextion_SendTextCommand(const char *component, const char *text);
static void Nextion_SendNumberCommand(const char *component, uint16_t value);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void Nextion_SendTextCommand(const char *component, const char *text)
{
    char command[64];
    uint8_t end[3] = {0xFF, 0xFF, 0xFF};

    int len = snprintf(command, sizeof(command), "%s.txt=\"%s\"", component, text);

    if (len <= 0 || len >= sizeof(command))
    {
        return;
    }

    HAL_UART_Transmit(&huart1, (uint8_t *)command, len, 100);
    HAL_UART_Transmit(&huart1, end, 3, 100);
}

static void Nextion_SendNumberCommand(const char *component, uint16_t value)
{
    char value_str[16];

    snprintf(value_str, sizeof(value_str), "%u", value);
    Nextion_SendTextCommand(component, value_str);
}

#if 0
static uint16_t TriangleStep(uint16_t value, uint16_t max_value, uint16_t step, int8_t *dir)
{
    if (*dir > 0)
    {
        if (value + step >= max_value)
        {
            *dir = -1;
            return max_value;
        }

        return value + step;
    }
    else
    {
        if (value <= step)
        {
            *dir = 1;
            return 0;
        }

        return value - step;
    }
}

static uint16_t AccelerationRpmStep(uint16_t value)
{
    if (value + RPM_STEP_UP >= RPM_MAX)
    {
        return RPM_MAX;
    }

    return value + RPM_STEP_UP;
}
#endif

static void WS2812_InitTimings(void)
{
    uint32_t timer_period = htim1.Init.Period + 1U;

    ws2812_pwm_0 = (uint16_t)(((timer_period * WS2812_T0H_NS) + (WS2812_PERIOD_NS / 2U)) / WS2812_PERIOD_NS);
    ws2812_pwm_1 = (uint16_t)(((timer_period * WS2812_T1H_NS) + (WS2812_PERIOD_NS / 2U)) / WS2812_PERIOD_NS);
}

static uint8_t PercentToByte(uint8_t percent)
{
    if (percent > 100U)
    {
        percent = 100U;
    }

    return (uint8_t)(((uint32_t)255U * percent) / 100U);
}

static void WS2812_SetLedBits(uint32_t *index, uint8_t red, uint8_t green, uint8_t blue)
{
    uint8_t color[3] = {green, red, blue};

    for (uint32_t color_index = 0; color_index < 3U; color_index++)
    {
        for (int8_t bit = 7; bit >= 0; bit--)
        {
            ws2812_pwm_buffer[*index] = ((color[color_index] >> bit) & 0x01U) ? ws2812_pwm_1 : ws2812_pwm_0;
            (*index)++;
        }
    }
}

static uint8_t WS2812_WaitUntilReady(uint32_t timeout_ms)
{
    uint32_t start_tick = HAL_GetTick();

    while (!ws2812_dma_ready)
    {
        if ((HAL_GetTick() - start_tick) >= timeout_ms)
        {
            return 0;
        }
    }

    return 1;
}

static uint16_t ADC_ReadRawAverage(void)
{
    uint32_t sum = 0;

    for (uint8_t sample = 0; sample < ADC_SAMPLE_COUNT; sample++)
    {
        if (HAL_ADC_Start(&hadc1) != HAL_OK)
        {
            return 0;
        }

        if (HAL_ADC_PollForConversion(&hadc1, 5U) == HAL_OK)
        {
            sum += HAL_ADC_GetValue(&hadc1);
        }

        HAL_ADC_Stop(&hadc1);
    }

    return (uint16_t)(sum / ADC_SAMPLE_COUNT);
}

static uint16_t ADC_RawToRpm(uint16_t raw)
{
    if (raw <= ADC_RAW_MIN)
    {
        return RPM_MIN;
    }

    if (raw >= ADC_RAW_MAX)
    {
        return RPM_MAX;
    }

    return (uint16_t)((((uint32_t)(raw - ADC_RAW_MIN)) * RPM_MAX) / (ADC_RAW_MAX - ADC_RAW_MIN));
}

static void WS2812_ShowRpmIndicator(uint16_t rpm)
{
    uint32_t index = 0;
    uint8_t lit_count = (uint8_t)(rpm / RPM_PER_LED);
    uint8_t red = 0U;
    uint8_t green = PercentToByte(RPM_LED_BRIGHTNESS);
    uint8_t blue = 0U;
    uint8_t blink_on = 1U;

    if (lit_count > RPM_USED_LED_COUNT)
    {
        lit_count = RPM_USED_LED_COUNT;
    }

    if (rpm >= RPM_RED_START)
    {
        red = PercentToByte(RPM_LED_BRIGHTNESS);
        green = 0U;
        blink_on = (uint8_t)(((HAL_GetTick() / RPM_REDZONE_BLINK_MS) % 2U) == 0U);
    }
    else if (rpm >= RPM_YELLOW_START)
    {
        red = PercentToByte(RPM_LED_BRIGHTNESS);
        green = PercentToByte(RPM_LED_BRIGHTNESS);
    }

    for (uint8_t physical_led = 0U; physical_led < WS2812_LED_COUNT; physical_led++)
    {
        uint8_t logical_led = (uint8_t)((WS2812_LED_COUNT - 1U) - physical_led);
        uint8_t should_light = (logical_led < RPM_USED_LED_COUNT) && (logical_led < lit_count) && blink_on;

        if (should_light)
        {
            WS2812_SetLedBits(&index, red, green, blue);
        }
        else
        {
            WS2812_SetLedBits(&index, 0U, 0U, 0U);
        }
    }

    while (index < WS2812_BUFFER_LEN)
    {
        ws2812_pwm_buffer[index++] = 0;
    }

    if (!WS2812_WaitUntilReady(WS2812_DMA_TIMEOUT_MS))
    {
        ws2812_dma_start_fail_count++;
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
        return;
    }

    ws2812_dma_ready = 0;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COUNTER(&htim1, 0);
    if (HAL_TIM_PWM_Start_DMA(&htim1, TIM_CHANNEL_1, (uint32_t *)ws2812_pwm_buffer, WS2812_BUFFER_LEN) != HAL_OK)
    {
        ws2812_dma_ready = 1;
        ws2812_dma_start_fail_count++;
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
    }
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
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  MX_TIM1_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  uint16_t adc_raw = 0;
  uint16_t rpm = 0;
  uint32_t nextion_last_update = 0;

  WS2812_InitTimings();
  WS2812_ShowRpmIndicator(rpm);
  Nextion_SendNumberCommand("t_rpm", rpm);
  nextion_last_update = HAL_GetTick();
  HAL_Delay(LED_UPDATE_MS);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    adc_raw = ADC_ReadRawAverage();
    rpm = ADC_RawToRpm(adc_raw);
    WS2812_ShowRpmIndicator(rpm);

    if ((HAL_GetTick() - nextion_last_update) >= NEXTION_UPDATE_MS)
    {
        Nextion_SendNumberCommand("t_rpm", rpm);
        nextion_last_update = HAL_GetTick();
    }

    HAL_Delay(LED_UPDATE_MS);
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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_15;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 104;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, 0);
        ws2812_dma_done_count++;
        ws2812_dma_ready = 1;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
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
