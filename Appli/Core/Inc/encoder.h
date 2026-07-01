#ifndef ENCODER_H
#define ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

typedef enum
{
  ENCODER_1 = 0,
  ENCODER_2,
  ENCODER_3,
  ENCODER_4,
  ENCODER_COUNT
} Encoder_Id;

void Encoder_Init(void);
void Encoder_EXTI_Callback(uint16_t gpio_pin);
void Encoder_Update10ms(void);
int32_t Encoder_GetCount(Encoder_Id id);
int32_t Encoder_GetDelta(Encoder_Id id);
float Encoder_GetSpeedMmS(Encoder_Id id);
void Encoder_Reset(Encoder_Id id);
void Encoder_ResetAll(void);
void Encoder_SetDirection(Encoder_Id id, int8_t direction);

#ifdef __cplusplus
}
#endif

#endif
