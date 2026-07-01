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
#include "car_control.h"
#include "encoder.h"
#include "mpu9250.h"
#include <stdint.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  TURN_TEST_IDLE = 0,
  TURN_TEST_START_LEFT,
  TURN_TEST_LEFT_RUNNING,
  TURN_TEST_PAUSE_AFTER_LEFT,
  TURN_TEST_START_RIGHT,
  TURN_TEST_RIGHT_RUNNING,
  TURN_TEST_DONE
} TurnTest_State;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR_TEST_SPEED_PERCENT 50
#define MOTOR_TEST_RUN_TIME_MS   3000U
#define MOTOR_TEST_PAUSE_MS      200U
#define UART_TEST_PERIOD_MS      1000U
#define UART_TEST_RX_TIMEOUT_MS  1U
#define GYRO_Z_PRINT_PERIOD_MS 500U
#define GYRO_Z_CALIB_SAMPLE_COUNT 200U
#define GYRO_Z_CALIB_SAMPLE_DELAY_MS 10U
#define TURN_TEST_LEFT_DEG 90.0f
#define TURN_TEST_RIGHT_DEG -90.0f
#define TURN_TEST_PAUSE_MS 3000U
#define TURN_TEST_TIMEOUT_MS 10000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim8;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
static void MX_GPIO_Init(void);
static void MX_TIM8_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void SystemIsolation_Config(void);
/* USER CODE BEGIN PFP */
static void UartTest_SendString(UART_HandleTypeDef *huart, const char *text);
static void UartTest_PollEcho(UART_HandleTypeDef *huart, const char *name);
static void UartTest_SendInt32(UART_HandleTypeDef *huart, int32_t value);
static void UartTest_SendFloat2(UART_HandleTypeDef *huart, float value);
static void UartTest_SendHex8(UART_HandleTypeDef *huart, uint8_t value);
static void UartTest_SendHalStatus(UART_HandleTypeDef *huart, HAL_StatusTypeDef status);
static void UartTest_SendMpuProbeAddress(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c, uint8_t address);
static void UartTest_SendMpuProbe(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c);
static void UartTest_SendGyroZ(UART_HandleTypeDef *huart);
static void TurnTest_Run(TurnTest_State *state, uint32_t *stateStartTick);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void UartTest_SendString(UART_HandleTypeDef *huart, const char *text)
{
  uint16_t len = 0U;

  while (text[len] != '\0')
  {
    ++len;
  }

  if (len > 0U)
  {
    (void)HAL_UART_Transmit(huart, (uint8_t *)text, len, 100U);
  }
}

static void UartTest_PollEcho(UART_HandleTypeDef *huart, const char *name)
{
  uint8_t rxData = 0U;

  if (HAL_UART_Receive(huart, &rxData, 1U, UART_TEST_RX_TIMEOUT_MS) == HAL_OK)
  {
    UartTest_SendString(huart, "[");
    UartTest_SendString(huart, name);
    UartTest_SendString(huart, " RX] ");
    (void)HAL_UART_Transmit(huart, &rxData, 1U, 100U);
    UartTest_SendString(huart, "\r\n");
  }
}


static void UartTest_SendInt32(UART_HandleTypeDef *huart, int32_t value)
{
  char buffer[12];
  uint8_t index = 0U;
  uint32_t magnitude;
  char digits[10];
  uint8_t digit_count = 0U;

  if (value < 0)
  {
    buffer[index++] = '-';
    magnitude = (uint32_t)(-value);
  }
  else
  {
    magnitude = (uint32_t)value;
  }

  do
  {
    digits[digit_count++] = (char)('0' + (magnitude % 10U));
    magnitude /= 10U;
  } while (magnitude > 0U);

  while (digit_count > 0U)
  {
    buffer[index++] = digits[--digit_count];
  }

  buffer[index] = '\0';
  UartTest_SendString(huart, buffer);
}

static void UartTest_SendFloat2(UART_HandleTypeDef *huart, float value)
{
  int32_t value_x100;
  int32_t integer_part;
  int32_t fraction_part;

  if (value < 0.0f)
  {
    UartTest_SendString(huart, "-");
    value = -value;
  }

  value_x100 = (int32_t)(value * 100.0f);
  integer_part = value_x100 / 100;
  fraction_part = value_x100 % 100;

  UartTest_SendInt32(huart, integer_part);
  UartTest_SendString(huart, ".");
  if (fraction_part < 10)
  {
    UartTest_SendString(huart, "0");
  }
  UartTest_SendInt32(huart, fraction_part);
}
static void UartTest_SendHex8(UART_HandleTypeDef *huart, uint8_t value)
{
  static const char hex_digits[] = "0123456789ABCDEF";
  char buffer[5];

  buffer[0] = '0';
  buffer[1] = 'x';
  buffer[2] = hex_digits[(value >> 4U) & 0x0FU];
  buffer[3] = hex_digits[value & 0x0FU];
  buffer[4] = '\0';
  UartTest_SendString(huart, buffer);
}

static void UartTest_SendHalStatus(UART_HandleTypeDef *huart, HAL_StatusTypeDef status)
{
  switch (status)
  {
    case HAL_OK:
      UartTest_SendString(huart, "HAL_OK");
      break;

    case HAL_ERROR:
      UartTest_SendString(huart, "HAL_ERROR");
      break;

    case HAL_BUSY:
      UartTest_SendString(huart, "HAL_BUSY");
      break;

    case HAL_TIMEOUT:
      UartTest_SendString(huart, "HAL_TIMEOUT");
      break;

    default:
      UartTest_SendString(huart, "HAL_");
      UartTest_SendInt32(huart, (int32_t)status);
      break;
  }
}

static void UartTest_SendMpuProbeAddress(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c, uint8_t address)
{
  uint8_t who = 0U;
  HAL_StatusTypeDef status;

  UartTest_SendString(huart, "[MPU9250] probe ");
  UartTest_SendHex8(huart, address);
  UartTest_SendString(huart, ": ");

  if (MPU9250_IsDeviceReadyAt(hi2c, address) == 0U)
  {
    UartTest_SendString(huart, "no ACK\r\n");
    return;
  }

  UartTest_SendString(huart, "ACK, WHO_AM_I=");
  status = MPU9250_ReadWhoAmIAt(hi2c, address, &who);
  if (status == HAL_OK)
  {
    UartTest_SendHex8(huart, who);
  }
  else
  {
    UartTest_SendString(huart, "read failed, status=");
    UartTest_SendHalStatus(huart, status);
  }
  UartTest_SendString(huart, "\r\n");
}

static void UartTest_SendMpuProbe(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c)
{
  UartTest_SendMpuProbeAddress(huart, hi2c, 0x68U);
  UartTest_SendMpuProbeAddress(huart, hi2c, 0x69U);
  UartTest_SendString(huart, "[MPU9250] init stage=");
  UartTest_SendString(huart, MPU9250_GetLastStageName());
  UartTest_SendString(huart, ", status=");
  UartTest_SendHalStatus(huart, MPU9250_GetLastStatus());
  UartTest_SendString(huart, ", addr=");
  UartTest_SendHex8(huart, MPU9250_GetAddress7Bit());
  UartTest_SendString(huart, ", WHO_AM_I=");
  UartTest_SendHex8(huart, MPU9250_GetWhoAmI());
  UartTest_SendString(huart, "\r\n");
}
static void UartTest_SendGyroZ(UART_HandleTypeDef *huart)
{
  if (MPU9250_IsReady() == 0U)
  {
    UartTest_SendString(huart, "gyro_z: not ready\r\n");
    return;
  }

  UartTest_SendString(huart, "gyro_z = ");
  UartTest_SendFloat2(huart, MPU9250_GetGyroZDps());
  UartTest_SendString(huart, " dps\r\n");
}

static void TurnTest_Run(TurnTest_State *state, uint32_t *stateStartTick)
{
  if ((state == 0) || (stateStartTick == 0))
  {
    return;
  }

  switch (*state)
  {
    case TURN_TEST_START_LEFT:
      if (MPU9250_IsReady() == 0U)
      {
        CarControl_Stop(CAR_STOP_BRAKE);
        UartTest_SendString(&huart1, "[TURN] MPU not ready, angle test skipped\r\n");
        *state = TURN_TEST_DONE;
        break;
      }
      UartTest_SendString(&huart1, "[TURN] gyro left 90 start\r\n");
      CarControl_TurnAngle(TURN_TEST_LEFT_DEG);
      *stateStartTick = HAL_GetTick();
      *state = TURN_TEST_LEFT_RUNNING;
      break;

    case TURN_TEST_LEFT_RUNNING:
      if (CarControl_TurnIsDone() != 0U)
      {
        CarControl_Stop(CAR_STOP_BRAKE);
        UartTest_SendString(&huart1, "[TURN] left 90 done, yaw=");
        UartTest_SendFloat2(&huart1, MPU9250_GetYawDeg());
        UartTest_SendString(&huart1, " deg, stop 3s\r\n");
        *stateStartTick = HAL_GetTick();
        *state = TURN_TEST_PAUSE_AFTER_LEFT;
      }
      else if ((HAL_GetTick() - *stateStartTick) >= TURN_TEST_TIMEOUT_MS)
      {
        CarControl_Stop(CAR_STOP_BRAKE);
        UartTest_SendString(&huart1, "[TURN] left 90 timeout, stopped\r\n");
        *state = TURN_TEST_DONE;
      }
      break;

    case TURN_TEST_PAUSE_AFTER_LEFT:
      if ((HAL_GetTick() - *stateStartTick) >= TURN_TEST_PAUSE_MS)
      {
        *state = TURN_TEST_START_RIGHT;
      }
      break;

    case TURN_TEST_START_RIGHT:
      UartTest_SendString(&huart1, "[TURN] gyro right 90 start\r\n");
      CarControl_TurnAngle(TURN_TEST_RIGHT_DEG);
      *stateStartTick = HAL_GetTick();
      *state = TURN_TEST_RIGHT_RUNNING;
      break;

    case TURN_TEST_RIGHT_RUNNING:
      if (CarControl_TurnIsDone() != 0U)
      {
        CarControl_Stop(CAR_STOP_BRAKE);
        UartTest_SendString(&huart1, "[TURN] right 90 done, yaw=");
        UartTest_SendFloat2(&huart1, MPU9250_GetYawDeg());
        UartTest_SendString(&huart1, " deg, motors stopped\r\n");
        *state = TURN_TEST_DONE;
      }
      else if ((HAL_GetTick() - *stateStartTick) >= TURN_TEST_TIMEOUT_MS)
      {
        CarControl_Stop(CAR_STOP_BRAKE);
        UartTest_SendString(&huart1, "[TURN] right 90 timeout, stopped\r\n");
        *state = TURN_TEST_DONE;
      }
      break;

    case TURN_TEST_IDLE:
    case TURN_TEST_DONE:
    default:
      break;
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
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM8_Init();
  MX_I2C2_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  SystemIsolation_Config();
  /* USER CODE BEGIN 2 */
  TurnTest_State turnTestState = TURN_TEST_IDLE;
  uint32_t turnTestStateStartTick = 0U;

  UartTest_SendString(&huart1, "\r\n[USART1] uart test start, 115200 8N1\r\n");
  UartTest_SendString(&huart3, "\r\n[USART3] uart test start, 115200 8N1\r\n");

  if (CarControl_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }

  if (MPU9250_Init(&hi2c2) == HAL_OK)
  {
    UartTest_SendString(&huart1, "[MPU9250] ready, address=");
    UartTest_SendHex8(&huart1, MPU9250_GetAddress7Bit());
    UartTest_SendString(&huart1, ", WHO_AM_I=");
    UartTest_SendHex8(&huart1, MPU9250_GetWhoAmI());
    UartTest_SendString(&huart1, "\r\n");
    UartTest_SendString(&huart1, "[MPU9250] gyro_z calibration start, keep still\r\n");
    if (MPU9250_CalibrateGyroZ(GYRO_Z_CALIB_SAMPLE_COUNT, GYRO_Z_CALIB_SAMPLE_DELAY_MS) == HAL_OK)
    {
      UartTest_SendString(&huart1, "[MPU9250] gyro_z offset=");
      UartTest_SendFloat2(&huart1, MPU9250_GetGyroZOffsetDps());
      UartTest_SendString(&huart1, " dps\r\n");
    }
    else
    {
      UartTest_SendString(&huart1, "[MPU9250] gyro_z calibration failed\r\n");
    }
  }
  else
  {
    UartTest_SendString(&huart1, "[MPU9250] init failed, speed PID can still run\r\n");
    UartTest_SendMpuProbe(&huart1, &hi2c2);
  }

  CarControl_Stop(CAR_STOP_BRAKE);
  turnTestState = TURN_TEST_START_LEFT;
  UartTest_SendString(&huart1, "[CAR] gyro angle turn test armed\r\n");
  uint32_t uartTestLastTick = HAL_GetTick();
  uint32_t gyroZPrintLastTick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    CarControl_10msTask();
    TurnTest_Run(&turnTestState, &turnTestStateStartTick);
    UartTest_PollEcho(&huart1, "USART1");
    UartTest_PollEcho(&huart3, "USART3");

    if ((HAL_GetTick() - gyroZPrintLastTick) >= GYRO_Z_PRINT_PERIOD_MS)
    {
      gyroZPrintLastTick = HAL_GetTick();
      UartTest_SendGyroZ(&huart1);
    }

    if ((HAL_GetTick() - uartTestLastTick) >= UART_TEST_PERIOD_MS)
    {
      uartTestLastTick = HAL_GetTick();
      UartTest_SendString(&huart3, "[USART3] alive\r\n");
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_TIM;
  PeriphClkInitStruct.TIMPresSelection = RCC_TIMPRES_DIV1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x109035B7;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief RIF Initialization Function
  * @param None
  * @retval None
  */
  static void SystemIsolation_Config(void)
{

  /* USER CODE BEGIN RIF_Init 0 */

  /* USER CODE END RIF_Init 0 */

  /* set all required IPs as secure privileged */
  __HAL_RCC_RIFSC_CLK_ENABLE();

  /* RIF-Aware IPs Config */

  /* set up GPIO configuration */
  HAL_GPIO_ConfigPinAttributes(GPIOA,GPIO_PIN_0,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOA,GPIO_PIN_1,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOA,GPIO_PIN_8,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOA,GPIO_PIN_9,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOA,GPIO_PIN_10,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOA,GPIO_PIN_11,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOB,GPIO_PIN_13,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOC,GPIO_PIN_1,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOC,GPIO_PIN_10,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOC,GPIO_PIN_11,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOD,GPIO_PIN_4,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOD,GPIO_PIN_6,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOD,GPIO_PIN_14,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOE,GPIO_PIN_5,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOE,GPIO_PIN_6,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOF,GPIO_PIN_2,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOG,GPIO_PIN_8,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOG,GPIO_PIN_14,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOH,GPIO_PIN_7,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOQ,GPIO_PIN_1,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOQ,GPIO_PIN_3,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOQ,GPIO_PIN_4,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOQ,GPIO_PIN_5,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOQ,GPIO_PIN_6,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOQ,GPIO_PIN_7,GPIO_PIN_SEC|GPIO_PIN_NPRIV);

  /* USER CODE BEGIN RIF_Init 1 */

  /* USER CODE END RIF_Init 1 */
  /* USER CODE BEGIN RIF_Init 2 */

  /* USER CODE END RIF_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 19999;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim8, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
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
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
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
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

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
  if (HAL_UART_Init(&huart1) != HAL_OK)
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
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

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
  __HAL_RCC_GPIOQ_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOQ, DIN2_Pin|DIN1_Pin|CIN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CIN1_GPIO_Port, CIN1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : DIN2_Pin DIN1_Pin CIN2_Pin */
  GPIO_InitStruct.Pin = DIN2_Pin|DIN1_Pin|CIN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOQ, &GPIO_InitStruct);

  /*Configure GPIO pin : AIN1_Pin */
  GPIO_InitStruct.Pin = AIN1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(AIN1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : CIN1_Pin */
  GPIO_InitStruct.Pin = CIN1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CIN1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : STBY_Pin */
  GPIO_InitStruct.Pin = STBY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(STBY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BIN2_Pin */
  GPIO_InitStruct.Pin = BIN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BIN2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PF6 */
  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pin : AIN2_Pin */
  GPIO_InitStruct.Pin = AIN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(AIN2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : E3B_Pin E1B_Pin E4A_Pin E4B_Pin
                           E3A_Pin E1A_Pin */
  GPIO_InitStruct.Pin = E3B_Pin|E1B_Pin|E4A_Pin|E4B_Pin
                          |E3A_Pin|E1A_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : E2A_Pin E2B_Pin */
  GPIO_InitStruct.Pin = E2A_Pin|E2B_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : BIN1_Pin */
  GPIO_InitStruct.Pin = BIN1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BIN1_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(E1A_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(E1A_EXTI_IRQn);

  HAL_NVIC_SetPriority(E1B_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(E1B_EXTI_IRQn);

  HAL_NVIC_SetPriority(E2A_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(E2A_EXTI_IRQn);

  HAL_NVIC_SetPriority(E2B_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(E2B_EXTI_IRQn);

  HAL_NVIC_SetPriority(E3A_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(E3A_EXTI_IRQn);

  HAL_NVIC_SetPriority(E3B_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(E3B_EXTI_IRQn);

  HAL_NVIC_SetPriority(E4A_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(E4A_EXTI_IRQn);

  HAL_NVIC_SetPriority(E4B_EXTI_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(E4B_EXTI_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
  Encoder_EXTI_Callback(GPIO_Pin);
}

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
  Encoder_EXTI_Callback(GPIO_Pin);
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





