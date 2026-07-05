#include "mpu9250.h"

#define MPU9250_ADDR7_AD0_LOW  0x68U
#define MPU9250_ADDR7_AD0_HIGH 0x69U
#define MPU9250_ADDR_AD0_LOW  (MPU9250_ADDR7_AD0_LOW << 1U)
#define MPU9250_ADDR_AD0_HIGH (MPU9250_ADDR7_AD0_HIGH << 1U)

#define MPU9250_REG_WHO_AM_I     0x75U
#define MPU9250_REG_PWR_MGMT_1   0x6BU
#define MPU9250_REG_SMPLRT_DIV   0x19U
#define MPU9250_REG_CONFIG       0x1AU
#define MPU9250_REG_GYRO_CONFIG  0x1BU
#define MPU9250_REG_ACCEL_CONFIG 0x1CU
#define MPU9250_REG_GYRO_ZOUT_H  0x47U

#define MPU9250_GYRO_SCALE_250DPS 131.0f

#define MPU9250_STAGE_NONE          0U
#define MPU9250_STAGE_ADDR_0X68     1U
#define MPU9250_STAGE_ADDR_0X69     2U
#define MPU9250_STAGE_WHO_AM_I      3U
#define MPU9250_STAGE_WHO_VALUE     4U
#define MPU9250_STAGE_PWR_MGMT_1    5U
#define MPU9250_STAGE_SMPLRT_DIV    6U
#define MPU9250_STAGE_CONFIG        7U
#define MPU9250_STAGE_GYRO_CONFIG   8U
#define MPU9250_STAGE_ACCEL_CONFIG  9U
#define MPU9250_STAGE_READY         10U

typedef struct
{
  I2C_HandleTypeDef *hi2c;
  uint16_t address;
  uint8_t address7;
  uint8_t who_am_i;
  HAL_StatusTypeDef last_status;
  uint8_t last_stage;
  uint8_t ready;
  uint8_t yaw_enabled;
  uint8_t gyro_z_calibrated;
  uint32_t yaw_last_tick;
  float gyro_z_dps;
  float gyro_z_offset_dps;
  float yaw_deg;
} MPU9250_State;

static MPU9250_State mpu9250;

static void MPU9250_SetLast(uint8_t stage, HAL_StatusTypeDef status)
{
  mpu9250.last_stage = stage;
  mpu9250.last_status = status;
}

static uint8_t MPU9250_IsCompatibleWhoAmI(uint8_t who)
{
  return ((who == 0x68U) || (who == 0x70U) || (who == 0x71U) || (who == 0x73U)) ? 1U : 0U;
}

static float MPU9250_Normalize180(float angle)
{
  while (angle > 180.0f)
  {
    angle -= 360.0f;
  }

  while (angle < -180.0f)
  {
    angle += 360.0f;
  }

  return angle;
}

static HAL_StatusTypeDef MPU9250_ReadReg(uint8_t reg, uint8_t *data, uint16_t len)
{
  return HAL_I2C_Mem_Read(mpu9250.hi2c, mpu9250.address, reg, I2C_MEMADD_SIZE_8BIT,
                          data, len, 100U);
}

static HAL_StatusTypeDef MPU9250_WriteReg(uint8_t reg, uint8_t data)
{
  return HAL_I2C_Mem_Write(mpu9250.hi2c, mpu9250.address, reg, I2C_MEMADD_SIZE_8BIT,
                           &data, 1U, 100U);
}

static HAL_StatusTypeDef MPU9250_ReadGyroZRawDps(float *gyro_z_dps)
{
  uint8_t raw[2];
  int16_t gyro_z_raw;

  if ((gyro_z_dps == 0) || (mpu9250.ready == 0U))
  {
    return HAL_ERROR;
  }

  if (MPU9250_ReadReg(MPU9250_REG_GYRO_ZOUT_H, raw, 2U) != HAL_OK)
  {
    return HAL_ERROR;
  }

  gyro_z_raw = (int16_t)((uint16_t)raw[0] << 8U | raw[1]);
  *gyro_z_dps = (float)gyro_z_raw / MPU9250_GYRO_SCALE_250DPS;

  return HAL_OK;
}

uint8_t MPU9250_IsDeviceReadyAt(I2C_HandleTypeDef *hi2c, uint8_t address7)
{
  if (hi2c == 0)
  {
    return 0U;
  }

  return (HAL_I2C_IsDeviceReady(hi2c, ((uint16_t)address7 << 1U), 2U, 100U) == HAL_OK) ? 1U : 0U;
}

HAL_StatusTypeDef MPU9250_ReadWhoAmIAt(I2C_HandleTypeDef *hi2c, uint8_t address7, uint8_t *who)
{
  if ((hi2c == 0) || (who == 0))
  {
    return HAL_ERROR;
  }

  return HAL_I2C_Mem_Read(hi2c, ((uint16_t)address7 << 1U), MPU9250_REG_WHO_AM_I,
                          I2C_MEMADD_SIZE_8BIT, who, 1U, 100U);
}

HAL_StatusTypeDef MPU9250_Init(I2C_HandleTypeDef *hi2c)
{
  uint8_t who = 0U;
  HAL_StatusTypeDef status;

  if (hi2c == 0)
  {
    MPU9250_SetLast(MPU9250_STAGE_NONE, HAL_ERROR);
    return HAL_ERROR;
  }

  mpu9250.hi2c = hi2c;
  mpu9250.address = MPU9250_ADDR_AD0_LOW;
  mpu9250.address7 = MPU9250_ADDR7_AD0_LOW;
  mpu9250.who_am_i = 0U;
  mpu9250.last_status = HAL_OK;
  mpu9250.last_stage = MPU9250_STAGE_NONE;
  mpu9250.ready = 0U;
  mpu9250.yaw_enabled = 0U;
  mpu9250.gyro_z_calibrated = 0U;
  mpu9250.gyro_z_dps = 0.0f;
  mpu9250.gyro_z_offset_dps = 0.0f;
  mpu9250.yaw_deg = 0.0f;
  mpu9250.yaw_last_tick = HAL_GetTick();

  status = HAL_I2C_IsDeviceReady(hi2c, MPU9250_ADDR_AD0_LOW, 2U, 100U);
  if (status != HAL_OK)
  {
    MPU9250_SetLast(MPU9250_STAGE_ADDR_0X68, status);
    status = HAL_I2C_IsDeviceReady(hi2c, MPU9250_ADDR_AD0_HIGH, 2U, 100U);
    if (status != HAL_OK)
    {
      MPU9250_SetLast(MPU9250_STAGE_ADDR_0X69, status);
      return status;
    }
    mpu9250.address = MPU9250_ADDR_AD0_HIGH;
    mpu9250.address7 = MPU9250_ADDR7_AD0_HIGH;
  }

  status = MPU9250_ReadReg(MPU9250_REG_WHO_AM_I, &who, 1U);
  mpu9250.who_am_i = who;
  if (status != HAL_OK)
  {
    MPU9250_SetLast(MPU9250_STAGE_WHO_AM_I, status);
    return status;
  }

  if (MPU9250_IsCompatibleWhoAmI(who) == 0U)
  {
    MPU9250_SetLast(MPU9250_STAGE_WHO_VALUE, HAL_ERROR);
    return HAL_ERROR;
  }

  status = MPU9250_WriteReg(MPU9250_REG_PWR_MGMT_1, 0x00U);
  if (status != HAL_OK)
  {
    MPU9250_SetLast(MPU9250_STAGE_PWR_MGMT_1, status);
    return status;
  }
  HAL_Delay(10U);

  status = MPU9250_WriteReg(MPU9250_REG_SMPLRT_DIV, 0x09U);
  if (status != HAL_OK)
  {
    MPU9250_SetLast(MPU9250_STAGE_SMPLRT_DIV, status);
    return status;
  }

  status = MPU9250_WriteReg(MPU9250_REG_CONFIG, 0x03U);
  if (status != HAL_OK)
  {
    MPU9250_SetLast(MPU9250_STAGE_CONFIG, status);
    return status;
  }

  status = MPU9250_WriteReg(MPU9250_REG_GYRO_CONFIG, 0x00U);
  if (status != HAL_OK)
  {
    MPU9250_SetLast(MPU9250_STAGE_GYRO_CONFIG, status);
    return status;
  }

  status = MPU9250_WriteReg(MPU9250_REG_ACCEL_CONFIG, 0x00U);
  if (status != HAL_OK)
  {
    MPU9250_SetLast(MPU9250_STAGE_ACCEL_CONFIG, status);
    return status;
  }

  mpu9250.ready = 1U;
  MPU9250_SetLast(MPU9250_STAGE_READY, HAL_OK);
  return HAL_OK;
}

HAL_StatusTypeDef MPU9250_CalibrateGyroZ(uint16_t sample_count, uint16_t sample_delay_ms)
{
  float raw_gyro_z;
  float sum = 0.0f;

  if ((mpu9250.ready == 0U) || (sample_count == 0U))
  {
    return HAL_ERROR;
  }

  mpu9250.gyro_z_calibrated = 0U;
  mpu9250.gyro_z_offset_dps = 0.0f;

  for (uint16_t i = 0U; i < sample_count; ++i)
  {
    if (MPU9250_ReadGyroZRawDps(&raw_gyro_z) != HAL_OK)
    {
      return HAL_ERROR;
    }

    sum += raw_gyro_z;
    HAL_Delay(sample_delay_ms);
  }

  mpu9250.gyro_z_offset_dps = sum / (float)sample_count;
  mpu9250.gyro_z_calibrated = 1U;
  mpu9250.gyro_z_dps = 0.0f;
  MPU9250_ResetYaw();

  return HAL_OK;
}

HAL_StatusTypeDef MPU9250_ReadGyroZ(float *gyro_z_dps)
{
  float raw_gyro_z;

  if ((gyro_z_dps == 0) || (mpu9250.ready == 0U))
  {
    return HAL_ERROR;
  }

  if (MPU9250_ReadGyroZRawDps(&raw_gyro_z) != HAL_OK)
  {
    return HAL_ERROR;
  }

  mpu9250.gyro_z_dps = raw_gyro_z - mpu9250.gyro_z_offset_dps;
  *gyro_z_dps = mpu9250.gyro_z_dps;

  return HAL_OK;
}

void MPU9250_ResetYaw(void)
{
  mpu9250.yaw_deg = 0.0f;
  mpu9250.yaw_last_tick = HAL_GetTick();
}

void MPU9250_EnableYaw(uint8_t enabled)
{
  mpu9250.yaw_enabled = (enabled != 0U) ? 1U : 0U;
  mpu9250.yaw_last_tick = HAL_GetTick();
}

void MPU9250_Task10ms(void)
{
  float gyro_z;
  uint32_t now;
  float dt;

  if (mpu9250.ready == 0U)
  {
    return;
  }

  if (MPU9250_ReadGyroZ(&gyro_z) != HAL_OK)
  {
    return;
  }

  now = HAL_GetTick();
  if (mpu9250.yaw_enabled != 0U)
  {
    dt = (float)(now - mpu9250.yaw_last_tick) / 1000.0f;
    mpu9250.yaw_deg = MPU9250_Normalize180(mpu9250.yaw_deg + gyro_z * dt);
  }
  mpu9250.yaw_last_tick = now;
}

float MPU9250_GetGyroZDps(void)
{
  return mpu9250.gyro_z_dps;
}

float MPU9250_GetGyroZOffsetDps(void)
{
  return mpu9250.gyro_z_offset_dps;
}

uint8_t MPU9250_IsGyroZCalibrated(void)
{
  return mpu9250.gyro_z_calibrated;
}

float MPU9250_GetYawDeg(void)
{
  return mpu9250.yaw_deg;
}

uint8_t MPU9250_GetAddress7Bit(void)
{
  return mpu9250.address7;
}

uint8_t MPU9250_GetWhoAmI(void)
{
  return mpu9250.who_am_i;
}

HAL_StatusTypeDef MPU9250_GetLastStatus(void)
{
  return mpu9250.last_status;
}

const char *MPU9250_GetLastStageName(void)
{
  switch (mpu9250.last_stage)
  {
    case MPU9250_STAGE_ADDR_0X68:
      return "address 0x68";

    case MPU9250_STAGE_ADDR_0X69:
      return "address 0x69";

    case MPU9250_STAGE_WHO_AM_I:
      return "read WHO_AM_I";

    case MPU9250_STAGE_WHO_VALUE:
      return "WHO_AM_I value";

    case MPU9250_STAGE_PWR_MGMT_1:
      return "PWR_MGMT_1";

    case MPU9250_STAGE_SMPLRT_DIV:
      return "SMPLRT_DIV";

    case MPU9250_STAGE_CONFIG:
      return "CONFIG";

    case MPU9250_STAGE_GYRO_CONFIG:
      return "GYRO_CONFIG";

    case MPU9250_STAGE_ACCEL_CONFIG:
      return "ACCEL_CONFIG";

    case MPU9250_STAGE_READY:
      return "ready";

    case MPU9250_STAGE_NONE:
    default:
      return "none";
  }
}

uint8_t MPU9250_IsReady(void)
{
  return mpu9250.ready;
}