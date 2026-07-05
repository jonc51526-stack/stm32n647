#ifndef MPU9250_H
#define MPU9250_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

HAL_StatusTypeDef MPU9250_Init(I2C_HandleTypeDef *hi2c);
uint8_t MPU9250_IsDeviceReadyAt(I2C_HandleTypeDef *hi2c, uint8_t address7);
HAL_StatusTypeDef MPU9250_ReadWhoAmIAt(I2C_HandleTypeDef *hi2c, uint8_t address7, uint8_t *who);
HAL_StatusTypeDef MPU9250_ReadGyroZ(float *gyro_z_dps);
HAL_StatusTypeDef MPU9250_CalibrateGyroZ(uint16_t sample_count, uint16_t sample_delay_ms);
void MPU9250_ResetYaw(void);
void MPU9250_EnableYaw(uint8_t enabled);
void MPU9250_Task10ms(void);
float MPU9250_GetGyroZDps(void);
float MPU9250_GetGyroZOffsetDps(void);
uint8_t MPU9250_IsGyroZCalibrated(void);
float MPU9250_GetYawDeg(void);
uint8_t MPU9250_GetAddress7Bit(void);
uint8_t MPU9250_GetWhoAmI(void);
HAL_StatusTypeDef MPU9250_GetLastStatus(void);
const char *MPU9250_GetLastStageName(void);
uint8_t MPU9250_IsReady(void);

#ifdef __cplusplus
}
#endif

#endif

