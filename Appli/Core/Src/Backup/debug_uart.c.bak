#include "debug_uart.h"
#include "mpu9250.h"

void DebugUart_SendString(UART_HandleTypeDef *huart, const char *text)
{
#if DEBUG_UART_ENABLE
  uint16_t len = 0U;

  while (text[len] != '\0')
  {
    ++len;
  }

  if (len > 0U)
  {
    (void)HAL_UART_Transmit(huart, (uint8_t *)text, len, 100U);
  }
#else
  (void)huart;
  (void)text;
#endif
}

void DebugUart_PollEcho(UART_HandleTypeDef *huart, const char *name)
{
#if DEBUG_UART_ENABLE
  uint8_t rxData = 0U;

  if (HAL_UART_Receive(huart, &rxData, 1U, DEBUG_UART_RX_TIMEOUT_MS) == HAL_OK)
  {
    DebugUart_SendString(huart, "[");
    DebugUart_SendString(huart, name);
    DebugUart_SendString(huart, " RX] ");
    (void)HAL_UART_Transmit(huart, &rxData, 1U, 100U);
    DebugUart_SendString(huart, "\r\n");
  }
#else
  (void)huart;
  (void)name;
#endif
}

static uint8_t DebugUart_ReadByte(UART_HandleTypeDef *huart, uint8_t *rxData)
{
#if DEBUG_UART_ENABLE
  if ((huart == 0) || (rxData == 0))
  {
    return 0U;
  }

  return (HAL_UART_Receive(huart, rxData, 1U, DEBUG_UART_RX_TIMEOUT_MS) == HAL_OK) ? 1U : 0U;
#else
  (void)huart;
  (void)rxData;
  return 0U;
#endif
}

static uint32_t yaw_sample_last_tick = 0U;
static float yaw_capture_buffer[DEBUG_UART_YAW_CAPTURE_SAMPLE_COUNT];
static uint32_t yaw_capture_count = 0U;
static uint8_t yaw_capture_active = 0U;
static uint8_t yaw_capture_ready = 0U;

void DebugUart_SendInt32(UART_HandleTypeDef *huart, int32_t value)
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
  DebugUart_SendString(huart, buffer);
}

void DebugUart_SendFloat2(UART_HandleTypeDef *huart, float value)
{
  int32_t value_x100;
  int32_t integer_part;
  int32_t fraction_part;

  if (value < 0.0f)
  {
    DebugUart_SendString(huart, "-");
    value = -value;
  }

  value_x100 = (int32_t)(value * 100.0f);
  integer_part = value_x100 / 100;
  fraction_part = value_x100 % 100;

  DebugUart_SendInt32(huart, integer_part);
  DebugUart_SendString(huart, ".");
  if (fraction_part < 10)
  {
    DebugUart_SendString(huart, "0");
  }
  DebugUart_SendInt32(huart, fraction_part);
}

void DebugUart_SendHex8(UART_HandleTypeDef *huart, uint8_t value)
{
  static const char hex_digits[] = "0123456789ABCDEF";
  char buffer[5];

  buffer[0] = '0';
  buffer[1] = 'x';
  buffer[2] = hex_digits[(value >> 4U) & 0x0FU];
  buffer[3] = hex_digits[value & 0x0FU];
  buffer[4] = '\0';
  DebugUart_SendString(huart, buffer);
}

void DebugUart_SendHalStatus(UART_HandleTypeDef *huart, HAL_StatusTypeDef status)
{
  switch (status)
  {
    case HAL_OK:
      DebugUart_SendString(huart, "HAL_OK");
      break;

    case HAL_ERROR:
      DebugUart_SendString(huart, "HAL_ERROR");
      break;

    case HAL_BUSY:
      DebugUart_SendString(huart, "HAL_BUSY");
      break;

    case HAL_TIMEOUT:
      DebugUart_SendString(huart, "HAL_TIMEOUT");
      break;

    default:
      DebugUart_SendString(huart, "HAL_");
      DebugUart_SendInt32(huart, (int32_t)status);
      break;
  }
}

static void DebugUart_SendMpuProbeAddress(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c, uint8_t address)
{
  uint8_t who = 0U;
  HAL_StatusTypeDef status;

  DebugUart_SendString(huart, "[MPU9250] probe ");
  DebugUart_SendHex8(huart, address);
  DebugUart_SendString(huart, ": ");

  if (MPU9250_IsDeviceReadyAt(hi2c, address) == 0U)
  {
    DebugUart_SendString(huart, "no ACK\r\n");
    return;
  }

  DebugUart_SendString(huart, "ACK, WHO_AM_I=");
  status = MPU9250_ReadWhoAmIAt(hi2c, address, &who);
  if (status == HAL_OK)
  {
    DebugUart_SendHex8(huart, who);
  }
  else
  {
    DebugUart_SendString(huart, "read failed, status=");
    DebugUart_SendHalStatus(huart, status);
  }
  DebugUart_SendString(huart, "\r\n");
}

void DebugUart_SendMpuProbe(UART_HandleTypeDef *huart, I2C_HandleTypeDef *hi2c)
{
  DebugUart_SendMpuProbeAddress(huart, hi2c, 0x68U);
  DebugUart_SendMpuProbeAddress(huart, hi2c, 0x69U);
  DebugUart_SendString(huart, "[MPU9250] init stage=");
  DebugUart_SendString(huart, MPU9250_GetLastStageName());
  DebugUart_SendString(huart, ", status=");
  DebugUart_SendHalStatus(huart, MPU9250_GetLastStatus());
  DebugUart_SendString(huart, ", addr=");
  DebugUart_SendHex8(huart, MPU9250_GetAddress7Bit());
  DebugUart_SendString(huart, ", WHO_AM_I=");
  DebugUart_SendHex8(huart, MPU9250_GetWhoAmI());
  DebugUart_SendString(huart, "\r\n");
}

void DebugUart_SendGyroZ(UART_HandleTypeDef *huart)
{
  if (MPU9250_IsReady() == 0U)
  {
    DebugUart_SendString(huart, "gyro_z: not ready\r\n");
    return;
  }

  DebugUart_SendString(huart, "gyro_z = ");
  DebugUart_SendFloat2(huart, MPU9250_GetGyroZDps());
  DebugUart_SendString(huart, " dps, yaw = ");
  DebugUart_SendFloat2(huart, MPU9250_GetYawDeg());
  DebugUart_SendString(huart, " deg\r\n");
}

static void DebugUart_SendYawCapture(UART_HandleTypeDef *huart,
                                     const float *yaw_buffer,
                                     uint32_t sample_count)
{
  DebugUart_SendString(huart, "[YAW_5S] period_ms=");
  DebugUart_SendInt32(huart, (int32_t)DEBUG_UART_YAW_SAMPLE_PERIOD_MS);
  DebugUart_SendString(huart, ", samples=");
  DebugUart_SendInt32(huart, (int32_t)sample_count);
  DebugUart_SendString(huart, "\r\n");

  for (uint32_t i = 0U; i < sample_count; ++i)
  {
    DebugUart_SendString(huart, "yaw,");
    DebugUart_SendInt32(huart, (int32_t)(i * DEBUG_UART_YAW_SAMPLE_PERIOD_MS));
    DebugUart_SendString(huart, "ms,");
    DebugUart_SendFloat2(huart, yaw_buffer[i]);
    DebugUart_SendString(huart, "deg\r\n");
  }

  DebugUart_SendString(huart, "[YAW_5S] end\r\n");
}

void DebugUart_SendBufferedYaw(UART_HandleTypeDef *huart)
{
#if DEBUG_UART_ENABLE
  if (yaw_capture_active != 0U)
  {
    DebugUart_SendString(huart, "yaw: capture not finished\r\n");
    return;
  }

  if ((yaw_capture_ready == 0U) || (yaw_capture_count == 0U))
  {
    DebugUart_SendString(huart, "yaw: no buffered data\r\n");
    return;
  }

  DebugUart_SendYawCapture(huart,
                           yaw_capture_buffer,
                           yaw_capture_count);
#else
  (void)huart;
#endif
}

void DebugUart_StartYawCapture(UART_HandleTypeDef *huart)
{
#if DEBUG_UART_ENABLE
  yaw_sample_last_tick = HAL_GetTick();
  yaw_capture_count = 0U;
  yaw_capture_active = 1U;
  yaw_capture_ready = 0U;
  DebugUart_SendString(huart, "[YAW_5S] capture start\r\n");
#else
  (void)huart;
#endif
}

void DebugUart_Task(UART_HandleTypeDef *debug_uart, UART_HandleTypeDef *alive_uart)
{
#if DEBUG_UART_ENABLE
  static uint32_t alive_last_tick = 0U;
  uint32_t now = HAL_GetTick();
  uint8_t rxData = 0U;

  if ((yaw_capture_active != 0U) &&
      ((now - yaw_sample_last_tick) >= DEBUG_UART_YAW_SAMPLE_PERIOD_MS))
  {
    yaw_sample_last_tick = now;

    if (MPU9250_IsReady() != 0U)
    {
      yaw_capture_buffer[yaw_capture_count] = MPU9250_GetYawDeg();
      ++yaw_capture_count;

      if (yaw_capture_count >= DEBUG_UART_YAW_CAPTURE_SAMPLE_COUNT)
      {
        yaw_capture_active = 0U;
        yaw_capture_ready = 1U;
        DebugUart_SendString(debug_uart, "[YAW_5S] capture done\r\n");
      }
    }
    else
    {
      yaw_capture_active = 0U;
      yaw_capture_ready = 0U;
      yaw_capture_count = 0U;
      DebugUart_SendString(debug_uart, "[YAW_5S] capture failed, MPU not ready\r\n");
    }
  }

  if (DebugUart_ReadByte(debug_uart, &rxData) != 0U)
  {
    if ((rxData == (uint8_t)'Y') || (rxData == (uint8_t)'y'))
    {
      DebugUart_SendBufferedYaw(debug_uart);
    }
    else
    {
      DebugUart_SendString(debug_uart, "[USART1 RX] ");
      (void)HAL_UART_Transmit(debug_uart, &rxData, 1U, 100U);
      DebugUart_SendString(debug_uart, "\r\n");
    }
  }
  DebugUart_PollEcho(alive_uart, "USART3");

  if ((now - alive_last_tick) >= DEBUG_UART_ALIVE_PERIOD_MS)
  {
    alive_last_tick = now;
    DebugUart_SendString(alive_uart, "[USART3] alive\r\n");
  }
#else
  (void)debug_uart;
  (void)alive_uart;
#endif
}
