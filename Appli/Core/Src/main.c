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
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "camera_servo.h"
#include "car_action.h"
#include "car_control.h"
#include "debug_uart.h"
#include "encoder.h"
#include "mpu9250.h"
#include <stdint.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define GYRO_Z_CALIB_SAMPLE_COUNT 200U
#define GYRO_Z_CALIB_SAMPLE_DELAY_MS 10U
#define BT_PACKET_HEAD 0xAAU
#define BT_PACKET_BUFFER_SIZE 128U
#define BT_PACKET_TIMEOUT_MS 300U
#define BT_CMD_START 0x41U
#define BT_CMD_FORWARD 0x42U
#define BT_CMD_STOP 0x43U
#define BT_CMD_LEFT 0x44U
#define BT_CMD_RIGHT 0x45U
#define BT_CMD_SERVO_LEFT 0x46U
#define BT_CMD_SERVO_RIGHT 0x47U
#define BT_CMD_SERVO_CENTER 0x48U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint8_t bt_rx_byte = 0U;
static volatile uint8_t bt_rx_buffer[BT_PACKET_BUFFER_SIZE];
static volatile uint8_t bt_rx_state = 0U;
static volatile uint8_t bt_packet_len = 0U;
static volatile uint8_t bt_rx_index = 0U;
static volatile uint8_t bt_packet_ready = 0U;
static volatile uint8_t bt_packet_overflow = 0U;
static volatile uint8_t bt_packet_buf[BT_PACKET_BUFFER_SIZE];
static volatile uint8_t bt_packet_size = 0U;
static volatile uint32_t bt_last_rx_tick = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
static void SystemIsolation_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void App_BluetoothResetParser(void)
{
  bt_rx_state = 0U;
  bt_packet_len = 0U;
  bt_rx_index = 0U;
}

static void App_BluetoothStartReceive(void)
{
  if (HAL_UART_Receive_IT(&huart3, &bt_rx_byte, 1U) != HAL_OK)
  {
    DebugUart_SendString(&huart1, "[BT] USART3 receive IT start failed\r\n");
  }
}

static uint8_t App_BluetoothTextToCommand(uint8_t data)
{
  switch (data)
  {
    case 'F':
    case 'f':
    case 'A':
    case 'a':
    case 'B':
    case 'b':
      return BT_CMD_FORWARD;

    case 'S':
    case 's':
    case 'C':
    case 'c':
      return BT_CMD_STOP;

    case 'L':
    case 'l':
    case 'D':
    case 'd':
      return BT_CMD_LEFT;

    case 'R':
    case 'r':
    case 'E':
    case 'e':
      return BT_CMD_RIGHT;

    case 'I':
    case 'i':
      return BT_CMD_SERVO_LEFT;

    case 'O':
    case 'o':
      return BT_CMD_SERVO_RIGHT;

    case 'P':
    case 'p':
      return BT_CMD_SERVO_CENTER;

    default:
      return 0U;
  }
}

static void App_BluetoothQueueCommand(uint8_t cmd)
{
  bt_packet_buf[0] = BT_PACKET_HEAD;
  bt_packet_buf[1] = 4U;
  bt_packet_buf[2] = cmd;
  bt_packet_buf[3] = (uint8_t)(BT_PACKET_HEAD + 4U + cmd);
  bt_packet_size = 4U;
  bt_packet_ready = 1U;
}

static void App_BluetoothHandleByte(uint8_t data)
{
  uint8_t text_cmd;

  bt_last_rx_tick = HAL_GetTick();

  if ((bt_rx_state == 0U) && (data != BT_PACKET_HEAD))
  {
    if ((bt_packet_ready == 0U) && (bt_packet_overflow == 0U))
    {
      text_cmd = App_BluetoothTextToCommand(data);
      if (text_cmd != 0U)
      {
        App_BluetoothQueueCommand(text_cmd);
      }
    }
    return;
  }

  if ((bt_packet_ready != 0U) || (bt_packet_overflow != 0U))
  {
    return;
  }

  if ((bt_rx_state == 0U) && (data == BT_PACKET_HEAD))
  {
    bt_rx_buffer[0] = data;
    bt_rx_index = 1U;
    bt_rx_state = 1U;
    return;
  }

  if (bt_rx_state == 1U)
  {
    bt_packet_len = data;
    if ((bt_packet_len >= 4U) && (bt_packet_len <= BT_PACKET_BUFFER_SIZE))
    {
      bt_rx_buffer[1] = data;
      bt_rx_index = 2U;
      bt_rx_state = 2U;
    }
    else
    {
      App_BluetoothResetParser();
    }
    return;
  }

  if (bt_rx_state != 2U)
  {
    return;
  }

  if (bt_rx_index >= BT_PACKET_BUFFER_SIZE)
  {
    App_BluetoothResetParser();
    return;
  }

  bt_rx_buffer[bt_rx_index++] = data;

  if (bt_rx_index >= bt_packet_len)
  {
    uint8_t check = 0U;

    for (uint8_t i = 0U; i < (uint8_t)(bt_packet_len - 1U); ++i)
    {
      check = (uint8_t)(check + bt_rx_buffer[i]);
    }

    if (check == bt_rx_buffer[bt_packet_len - 1U])
    {
      for (uint8_t i = 0U; i < bt_packet_len; ++i)
      {
        bt_packet_buf[i] = bt_rx_buffer[i];
      }
      bt_packet_size = bt_packet_len;
      bt_packet_ready = 1U;
    }
    else
    {
      bt_packet_overflow = 1U;
    }
    App_BluetoothResetParser();
  }
}

static void App_BluetoothTask(void)
{
  uint8_t packet[BT_PACKET_BUFFER_SIZE];
  uint8_t packet_size;
  uint8_t cmd;

  if ((bt_rx_state != 0U) && ((HAL_GetTick() - bt_last_rx_tick) > BT_PACKET_TIMEOUT_MS))
  {
    __disable_irq();
    App_BluetoothResetParser();
    __enable_irq();
    DebugUart_SendString(&huart1, "[BT] packet timeout\r\n");
  }

  if (bt_packet_overflow != 0U)
  {
    __disable_irq();
    bt_packet_overflow = 0U;
    __enable_irq();
    DebugUart_SendString(&huart1, "[BT] checksum error\r\n");
  }

  if (bt_packet_ready == 0U)
  {
    return;
  }

  __disable_irq();
  packet_size = bt_packet_size;
  for (uint8_t i = 0U; i < packet_size; ++i)
  {
    packet[i] = bt_packet_buf[i];
  }
  bt_packet_ready = 0U;
  bt_packet_size = 0U;
  __enable_irq();

  if (packet_size < 4U)
  {
    return;
  }

  cmd = packet[2];
  switch (cmd)
  {
    case BT_CMD_START:
    case BT_CMD_FORWARD:
      DebugUart_SendString(&huart1, "[BT] forward\r\n");
      CarAction_StartStraight();
      break;

    case BT_CMD_STOP:
      DebugUart_SendString(&huart1, "[BT] stop\r\n");
      CarAction_Stop();
      break;

    case BT_CMD_LEFT:
      DebugUart_SendString(&huart1, "[BT] left\r\n");
      CarAction_TurnLeft90();
      break;

    case BT_CMD_RIGHT:
      DebugUart_SendString(&huart1, "[BT] right\r\n");
      CarAction_TurnRight90();
      break;

    case BT_CMD_SERVO_LEFT:
      DebugUart_SendString(&huart1, "[BT] servo left\r\n");
      CarAction_ServoLookLeft();
      break;

    case BT_CMD_SERVO_RIGHT:
      DebugUart_SendString(&huart1, "[BT] servo right\r\n");
      CarAction_ServoLookRight();
      break;

    case BT_CMD_SERVO_CENTER:
      DebugUart_SendString(&huart1, "[BT] servo center\r\n");
      CarAction_ServoCenter();
      break;

    default:
      DebugUart_SendString(&huart1, "[BT] unknown cmd 0x");
      DebugUart_SendHex8(&huart1, cmd);
      DebugUart_SendString(&huart1, "\r\n");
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
  MX_TIM9_Init();
  SystemIsolation_Config();
  /* USER CODE BEGIN 2 */

  DebugUart_SendString(&huart1, "\r\n[USART1] uart test start, 115200 8N1\r\n");
  DebugUart_SendString(&huart1, "[BT] USART3 bluetooth start, 9600 8N1\r\n");

  if (CarControl_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }

  if (CameraServo_Init(&htim9) != HAL_OK)
  {
    DebugUart_SendString(&huart1, "[SERVO] TIM9_CH1 PF7 PWM start failed\r\n");
    Error_Handler();
  }
  DebugUart_SendString(&huart1, "[SERVO] ready, TIM9_CH1 PF7\r\n");

  if (MPU9250_Init(&hi2c2) == HAL_OK)
  {
    DebugUart_SendString(&huart1, "[MPU9250] ready, address=");
    DebugUart_SendHex8(&huart1, MPU9250_GetAddress7Bit());
    DebugUart_SendString(&huart1, ", WHO_AM_I=");
    DebugUart_SendHex8(&huart1, MPU9250_GetWhoAmI());
    DebugUart_SendString(&huart1, "\r\n");
    DebugUart_SendString(&huart1, "[MPU9250] gyro_z calibration start, keep still\r\n");
    if (MPU9250_CalibrateGyroZ(GYRO_Z_CALIB_SAMPLE_COUNT, GYRO_Z_CALIB_SAMPLE_DELAY_MS) == HAL_OK)
    {
      DebugUart_SendString(&huart1, "[MPU9250] gyro_z offset=");
      DebugUart_SendFloat2(&huart1, MPU9250_GetGyroZOffsetDps());
      DebugUart_SendString(&huart1, " dps\r\n");
      MPU9250_ResetYaw();
      MPU9250_EnableYaw(1U);
    }
    else
    {
      DebugUart_SendString(&huart1, "[MPU9250] gyro_z calibration failed\r\n");
    }
  }
  else
  {
    DebugUart_SendString(&huart1, "[MPU9250] init failed, speed PID can still run\r\n");
    DebugUart_SendMpuProbe(&huart1, &hi2c2);
  }

  CarAction_Stop();
  App_BluetoothStartReceive();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    CarControl_10msTask();
    CameraServo_Task10ms();
    App_BluetoothTask();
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
  HAL_GPIO_ConfigPinAttributes(GPIOC,GPIO_PIN_6,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOC,GPIO_PIN_10,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOC,GPIO_PIN_11,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOC,GPIO_PIN_13,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOD,GPIO_PIN_1,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOD,GPIO_PIN_4,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOD,GPIO_PIN_6,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOD,GPIO_PIN_14,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOE,GPIO_PIN_5,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOE,GPIO_PIN_6,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOF,GPIO_PIN_2,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOF,GPIO_PIN_7,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOG,GPIO_PIN_8,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
  HAL_GPIO_ConfigPinAttributes(GPIOG,GPIO_PIN_11,GPIO_PIN_SEC|GPIO_PIN_NPRIV);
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

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
  Encoder_EXTI_Callback(GPIO_Pin);
}

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
  Encoder_EXTI_Callback(GPIO_Pin);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
  {
    App_BluetoothHandleByte(bt_rx_byte);
    (void)HAL_UART_Receive_IT(&huart3, &bt_rx_byte, 1U);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
  {
    App_BluetoothResetParser();
    (void)HAL_UART_Receive_IT(&huart3, &bt_rx_byte, 1U);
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
