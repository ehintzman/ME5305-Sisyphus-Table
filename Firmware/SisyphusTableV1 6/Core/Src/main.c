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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "pot.h"
#include "motion.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  ST_INIT = 0, ST_HOMING, ST_READY, ST_MANUAL, ST_PATTERN, ST_FAULT
} App_State_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define POT_SAMPLES         8
#define POT_RAW_MIN         30      /* raw at one end of the knob  - measure  */
#define POT_RAW_MAX         4065    /* raw at the other end        - measure  */
#define MANUAL_DEADBAND_MM  1.0f    /* ignore knob changes smaller than this  */
#define MANUAL_STEP_MM      2.0f    /* max move per loop -> knobs stay responsive */
#define MAN_FLIP_X          0       /* 1 = reverse that knob's direction      */
#define MAN_FLIP_Y          0
#define SPEED_SLOW_US       2500u   /* speed knob slow end (~10 mm/s)         */
#define SPEED_FAST_US       800u    /* speed knob fast end (~31 mm/s) - raise only after testing */
#define SPEED_FLIP          0
#define BTN_DEBOUNCE_MS     50u
#define PRINT_PERIOD_MS     500u

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

CORDIC_HandleTypeDef hcordic;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

volatile App_State_t     state     = ST_INIT;
volatile Motion_Status_t mst       = MOTION_OK;
volatile Pot_Status_t    pst;
volatile uint16_t        potx, poty;            /* averaged raw (Live Expressions) */
volatile uint32_t        speed_us  = DRAW_STEP_US;
volatile uint8_t         pot_debug = 0;         /* 1 = read-only debug, motors OFF */
volatile uint8_t         limx, limy, btn, mode;

static Pattern_Type_t current_pat  = PATTERN_SPIRAL;
static const char    *fault_reason = "";
static uint32_t       last_print   = 0;
static uint8_t        btn_stable   = GPIO_PIN_SET;
static uint8_t        btn_last_raw = GPIO_PIN_SET;
static uint32_t       btn_change_t = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_CORDIC_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//Added Dec 13
static void log_msg(const char *s)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 50);
}

static const char *state_name(App_State_t s)
{
  switch (s) {
    case ST_INIT:    return "INIT";
    case ST_HOMING:  return "HOMING";
    case ST_READY:   return "READY";
    case ST_MANUAL:  return "MANUAL";
    case ST_PATTERN: return "PATTERN";
    case ST_FAULT:   return "FAULT";
    default:         return "?";
  }
}

static void set_state(App_State_t s)
{
  char m[48];
  state = s;
  mst   = MOTION_OK;
  int n = snprintf(m, sizeof m, "-> %s\r\n", state_name(s));
  HAL_UART_Transmit(&huart2, (uint8_t *)m, (uint16_t)n, 20);
}

/* SW_MODE: LOW = Manual, HIGH = Pattern */
static bool pattern_selected(void)
{
  return HAL_GPIO_ReadPin(SW_MODE_GPIO_Port, SW_MODE_Pin) == GPIO_PIN_SET;
}

static bool pot_avg(Pot_Channel_t ch, uint16_t *out)
{
  uint32_t sum = 0;
  uint16_t raw;
  for (int i = 0; i < POT_SAMPLES; i++) {
    if (Pot_ReadRaw(ch, &raw) != POT_OK) return false;
    sum += raw;
  }
  *out = (uint16_t)(sum / POT_SAMPLES);
  return true;
}

static float pot_frac(uint16_t raw)
{
  float f = ((float)raw - POT_RAW_MIN) / (float)(POT_RAW_MAX - POT_RAW_MIN);
  if (f < 0.0f) f = 0.0f;
  if (f > 1.0f) f = 1.0f;
  return f;
}

/* Debounced: true once per press (pull-up, pressed = 0) */
static bool button_pressed(void)
{
  uint8_t  raw = (uint8_t)HAL_GPIO_ReadPin(BTN_PATTERN_GPIO_Port, BTN_PATTERN_Pin);
  uint32_t now = HAL_GetTick();
  if (raw != btn_last_raw) { btn_last_raw = raw; btn_change_t = now; }
  if ((now - btn_change_t) >= BTN_DEBOUNCE_MS && raw != btn_stable) {
    btn_stable = raw;
    return (btn_stable == GPIO_PIN_RESET);
  }
  return false;
}

static Pattern_Type_t next_pattern(Pattern_Type_t p)
{
  p = (Pattern_Type_t)((p + 1) % PATTERN_COUNT);
  if (p == PATTERN_NONE) p = PATTERN_SPIRAL;
  return p;
}

/* MANUAL: knob position = carriage position, approached in small chunks */
static void manual_step(void)
{
  uint16_t rx, ry;
  if (!pot_avg(POT_X, &rx) || !pot_avg(POT_Y, &ry)) { HAL_Delay(10); return; }
  potx = rx; poty = ry;

  /* Axes are swapped on this machine: POT_Y drives code-X, POT_X drives code-Y */
  float fx = pot_frac(ry);
  float fy = pot_frac(rx);
#if MAN_FLIP_X
  fx = 1.0f - fx;
#endif
#if MAN_FLIP_Y
  fy = 1.0f - fy;
#endif
  float tx = EDGE_MARGIN_MM + fx * (TRAVEL_X_MM - 2.0f * EDGE_MARGIN_MM);
  float ty = EDGE_MARGIN_MM + fy * (TRAVEL_Y_MM - 2.0f * EDGE_MARGIN_MM);

  float x, y;
  Motion_GetPos(&x, &y);
  float dx = tx - x, dy = ty - y;
  float d  = sqrtf(dx * dx + dy * dy);
  if (d < MANUAL_DEADBAND_MM) { HAL_Delay(10); return; }
  if (d > MANUAL_STEP_MM) { dx *= MANUAL_STEP_MM / d; dy *= MANUAL_STEP_MM / d; }
  mst = Motion_MoveTo(x + dx, y + dy, DRAW_STEP_US);
}

/* PATTERN: speed knob (POT_Y) -> step interval */
static uint32_t pattern_speed_us(void)
{
  uint16_t r;
  if (!pot_avg(POT_Y, &r)) return DRAW_STEP_US;
  poty = r;
  float f = pot_frac(r);               /* 0 = slow, 1 = fast */
#if SPEED_FLIP
  f = 1.0f - f;
#endif
  return (uint32_t)((float)SPEED_SLOW_US - f * (float)(SPEED_SLOW_US - SPEED_FAST_US));
}
// Dec 13^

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
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USB_Device_Init();
  MX_CORDIC_Init();
  /* USER CODE BEGIN 2 */

  pst = Pot_Init();
  Motion_Init();               /* motors start DISABLED (EN high) */
  Motion_CordicInit();
  Motion_SetAutoErase(false);  /* true = wipe spiral before each pattern (slow!) */
  log_msg("boot\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	    /* ---- DEBUG: read-only, motors OFF ---- */
	    if (pot_debug)
	    {
	      Motion_Enable(false);
	      uint16_t r;
	      if (pot_avg(POT_X, &r)) potx = r;
	      if (pot_avg(POT_Y, &r)) poty = r;
	      limx = HAL_GPIO_ReadPin(LIMIT_X_GPIO_Port, LIMIT_X_Pin);
	      limy = HAL_GPIO_ReadPin(LIMIT_Y_GPIO_Port, LIMIT_Y_Pin);
	      btn  = HAL_GPIO_ReadPin(BTN_PATTERN_GPIO_Port, BTN_PATTERN_Pin);
	      mode = HAL_GPIO_ReadPin(SW_MODE_GPIO_Port, SW_MODE_Pin);
	      state = ST_INIT;                  /* re-home when debug is turned off */
	      HAL_Delay(50);
	      continue;
	    }

	    /* ---- Application FSM ---- */
	    switch (state)
	    {
	      case ST_INIT:
	        Motion_Enable(false);
	        set_state(ST_HOMING);
	        break;

	      case ST_HOMING:
	        mst = Motion_Home();
	        if (mst == MOTION_OK) {
	          set_state(ST_READY);
	        } else {
	          fault_reason = "homing failed";
	          set_state(ST_FAULT);
	        }
	        break;

	      case ST_READY:
	        if (pattern_selected()) {
	          Motion_PatternStart(current_pat);
	          set_state(ST_PATTERN);
	        } else {
	          set_state(ST_MANUAL);
	        }
	        break;

	      case ST_MANUAL:
	        if (pattern_selected()) { set_state(ST_READY); break; }
	        manual_step();
	        break;

	      case ST_PATTERN:
	      {
	        if (!pattern_selected()) { set_state(ST_READY); break; }

	        if (button_pressed()) {
	          current_pat = next_pattern(current_pat);
	          Motion_PatternStart(current_pat);
	          log_msg("next pattern\r\n");
	        }

	        bool done = false;
	        speed_us = pattern_speed_us();
	        mst = Motion_PatternStep(speed_us, &done);
	        if (done) {                       /* finished -> go on to the next pattern */
	          current_pat = next_pattern(current_pat);
	          Motion_PatternStart(current_pat);
	        }
	        break;
	      }

	      case ST_FAULT:
	      default:
	        Motion_Enable(false);
	        HAL_Delay(100);                   /* stays here until power is cycled */
	        break;
	    }

	    /* Any failed move while drawing -> FAULT (e.g. limit switch hit) */
	    if ((state == ST_MANUAL || state == ST_PATTERN) && mst != MOTION_OK)
	    {
	      fault_reason = (mst == MOTION_ABORTED) ? "limit switch hit while drawing"
	                                             : "motion error";
	      set_state(ST_FAULT);
	    }

	    /* ---- Status print ---- */
	    if (HAL_GetTick() - last_print >= PRINT_PERIOD_MS)
	    {
	      last_print = HAL_GetTick();
	      limx = HAL_GPIO_ReadPin(LIMIT_X_GPIO_Port, LIMIT_X_Pin);
	      limy = HAL_GPIO_ReadPin(LIMIT_Y_GPIO_Port, LIMIT_Y_Pin);
	      btn  = HAL_GPIO_ReadPin(BTN_PATTERN_GPIO_Port, BTN_PATTERN_Pin);
	      mode = pattern_selected();

	      float px, py;
	      Motion_GetPos(&px, &py);
	      char msg[112];
	      int n = snprintf(msg, sizeof msg,
	                       "%s pat=%d pos=%d,%d pot=%u,%u spd=%luus lim=%u,%u %s\r\n",
	                       state_name(state), (int)current_pat, (int)px, (int)py,
	                       potx, poty, (unsigned long)speed_us, limx, limy,
	                       (state == ST_FAULT) ? fault_reason : "");
	      HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)n, 30);
	      HAL_GPIO_TogglePin(Heartbeat_GPIO_Port, Heartbeat_Pin);
	    }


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
  RCC_CRSInitTypeDef pInit = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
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

  /** Enable the SYSCFG APB clock
  */
  __HAL_RCC_CRS_CLK_ENABLE();

  /** Configures CRS
  */
  pInit.Prescaler = RCC_CRS_SYNC_DIV1;
  pInit.Source = RCC_CRS_SYNC_SOURCE_USB;
  pInit.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  pInit.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000,1000);
  pInit.ErrorLimitValue = 34;
  pInit.HSI48CalibrationValue = 32;

  HAL_RCCEx_CRSConfig(&pInit);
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

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief CORDIC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CORDIC_Init(void)
{

  /* USER CODE BEGIN CORDIC_Init 0 */

  /* USER CODE END CORDIC_Init 0 */

  /* USER CODE BEGIN CORDIC_Init 1 */

  /* USER CODE END CORDIC_Init 1 */
  hcordic.Instance = CORDIC;
  if (HAL_CORDIC_Init(&hcordic) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CORDIC_Init 2 */

  /* USER CODE END CORDIC_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 15;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 1999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 15;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 1999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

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
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_HalfDuplex_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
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
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, DIR_A_Pin|DIR_B_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(EN_GPIO_Port, EN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, Heartbeat_Pin|STEP_A_Pin|STEP_B_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : DIR_A_Pin DIR_B_Pin EN_Pin */
  GPIO_InitStruct.Pin = DIR_A_Pin|DIR_B_Pin|EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : SW_MODE_Pin */
  GPIO_InitStruct.Pin = SW_MODE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(SW_MODE_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : Heartbeat_Pin STEP_A_Pin STEP_B_Pin */
  GPIO_InitStruct.Pin = Heartbeat_Pin|STEP_A_Pin|STEP_B_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : BTN_PATTERN_Pin LIMIT_X_Pin */
  GPIO_InitStruct.Pin = BTN_PATTERN_Pin|LIMIT_X_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : LIMIT_Y_Pin */
  GPIO_InitStruct.Pin = LIMIT_Y_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(LIMIT_Y_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
