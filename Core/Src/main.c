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
#include <math.h>
#include <sys/_intsup.h>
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
TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

float dCurr = 0.0f;
float qCurr = 0.0f;

float aCurr = 0.0f;
float bCurr = 0.0f;

float uCurr = 0.0f;
float vCurr = 0.0f;
float wCurr = 0.0f;

float norCurr[3] = {0.0f, 0.0f, 0.0f};
int outDuty[3] = {0, 0, 0};

int nowDeg = 0;
float nowRad = 0.0f;
int increment = 1;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// モーター制御用のクラーク変換とパーク変換の関数を定義
float calcClarkeA(float uCurr, float vCurr, float wCurr) {
    float aCurr = 0.666667f * (uCurr - 0.5f * vCurr - 0.5f * wCurr);
    return aCurr;
}

// クラーク変換（β軸成分）
float calcClarkeB(float uCurr, float vCurr, float wCurr) {
    float bCurr = 0.666667f * 0.866025f * (vCurr - wCurr);
    return bCurr;
}

// パーク変換 (d軸成分)
float calcParkD(float aCurr, float bCurr, float rad) {
    float dCurr = cosf(rad) * aCurr + sinf(rad) * bCurr;
    return dCurr;
}

// パーク変換 (q軸成分)
float calcParkQ(float aCurr, float bCurr, float rad) {
    float qCurr = -sinf(rad) * aCurr + cosf(rad) * bCurr;
    return qCurr;
}

// 逆パーク変換 (α軸成分)
float calcInvParkA(float dCurr, float qCurr, float rad) {
    float aCurr = cosf(rad) * dCurr - sinf(rad) * qCurr;
    return aCurr;
}

// 逆パーク変換 (β軸成分)
float calcInvParkB(float dCurr, float qCurr, float rad) {
    float bCurr = sinf(rad) * dCurr + cosf(rad) * qCurr;
    return bCurr;
}

// 逆クラーク変換
float calcInvClarke(float alpha, float beta, int phase) {
    // phase → U:0, V:1, W:2
    float angle = (2.0f * (float)M_PI * (float)phase) / 3.0f;
    float hoge = alpha * cosf(angle) + beta * sinf(angle);
    return hoge;
}

// PWMデューティ比を計算する関数
int calcDuty(float norCurr, int limitDuty, int maxDuty) {
  float hoge = 0.5f * norCurr;
  int pwm = (int)(hoge * limitDuty + maxDuty / 2.0f);
  return pwm;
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
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  // 3相PWMの初期Dutyを設定
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 750); // W相
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 750); // V相
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 750); // U相

  // PWM出力開始
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  //　モーターに入力したい指令電流
  dCurr = 0.05f;  // d軸電流
  qCurr = 0.0f;  // q軸電流

  printf("init\n");
  printf("increment:%d\n", increment);
  printf("dCurr:%f\n", dCurr);
  printf("qCurr:%f\n", qCurr);

  //TIM1を初期化
  MX_TIM1_Init();
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);  //PA8 (D7)
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);  //PA9 (D8)
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);  //PA10 (D2)
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);  //PA11

  // モーターの電気角を0°にする
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, 1);  // LED ON

  aCurr = calcInvParkA(dCurr, qCurr, nowRad);  // 逆パーク変換でα軸電流を計算
  bCurr = calcInvParkB(dCurr, qCurr, nowRad);  // 逆パーク変換でβ軸電流を計算

  for(int i=0; i<3; i++){
    norCurr[i] = calcInvClarke(aCurr, bCurr, i);  // 逆クラーク変換で各相電流を計算
    outDuty[i] = calcDuty(norCurr[i], 90, 100);  // 各相の出力デューティ比を計算
  }

  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, outDuty[0]);  // PWMデューティ比を設定
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, outDuty[1]);  // PWMデューティ比を設定
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, outDuty[2]);  // PWMデューティ比を設定

  HAL_Delay(1000);

  while (1)
  {
/*
    このプログラムではモーター指令電流を決め打ちしている。
    実際は、センサーからの角度情報や速度情報をもとに、d軸電流とq軸電流を計算する必要がある。
    またq軸電流を指令値、d軸電流を0にするPI制御を実装する必要がある。
    */
    dCurr = 0.0f;
    qCurr = 0.05f;
    
    if(nowDeg >= 360){
      nowDeg = 0;
      HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, 1);  // LED ON
    }else if(nowDeg < 0){
      nowDeg = 360;
      HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, 1);  // LED ON
    }else{
      nowDeg += increment;  // 角度を増分
    }

    nowRad = (float)nowDeg * (float)M_PI / 180.0f;  // 現在の角度をラジアンに変換
    aCurr = calcInvParkA(dCurr, qCurr, nowRad);  // 逆パーク変換でα軸電流を計算
    bCurr = calcInvParkB(dCurr, qCurr, nowRad);  // 逆パーク変換でβ軸電流を計算

    for(int i=0; i<3; i++){
      norCurr[i] = calcInvClarke(aCurr, bCurr, i);  // 逆クラーク変換で各相電流を計算
      outDuty[i] = calcDuty(norCurr[i], 90, 100);  // 各相の出力デューティ比を計算
    }

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, outDuty[0]);  // PWMデューティ比を設定
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, outDuty[1]);  // PWMデューティ比を設定
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, outDuty[2]);  // PWMデューティ比を設定


    /*
    printf(">URawCurr:%f\n", norCurr[0]);
    printf(">VRawCurr:%f\n", norCurr[1]);
    printf(">WRawCurr:%f\n", norCurr[2]);

    printf(">UDuty:%d\n", outDuty[0]);
    printf(">VDuty:%d\n", outDuty[1]);
    printf(">WDuty:%d\n", outDuty[2]);
    */



    HAL_Delay(1);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV4;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL15;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_TIM1;
  PeriphClkInit.Tim1ClockSelection = RCC_TIM1CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = 1499;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 750;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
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
  huart2.Init.BaudRate = 38400;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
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
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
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
