#include "encoder.h"

#define ENCODER_COUNT_PER_REV  (1320.0f)
#define WHEEL_CIRCUMFERENCE_MM (204.203f)

typedef struct
{
  GPIO_TypeDef *a_port;
  uint16_t a_pin;
  GPIO_TypeDef *b_port;
  uint16_t b_pin;
} Encoder_Channel;

static const Encoder_Channel encoder_channels[ENCODER_COUNT] =
{
  { E1A_GPIO_Port, E1A_Pin, E1B_GPIO_Port, E1B_Pin },
  { E2A_GPIO_Port, E2A_Pin, E2B_GPIO_Port, E2B_Pin },
  { E3A_GPIO_Port, E3A_Pin, E3B_GPIO_Port, E3B_Pin },
  { E4A_GPIO_Port, E4A_Pin, E4B_GPIO_Port, E4B_Pin }
};

static volatile int32_t encoder_counts[ENCODER_COUNT];
static int32_t encoder_last_counts[ENCODER_COUNT];
static int32_t encoder_delta_counts[ENCODER_COUNT];
static float encoder_speed_mm_s[ENCODER_COUNT];
static uint8_t encoder_prev_state[ENCODER_COUNT];
static int8_t encoder_direction[ENCODER_COUNT] = { 1, 1, 1, 1 };

static uint8_t Encoder_IsValid(Encoder_Id id)
{
  return ((uint32_t)id < (uint32_t)ENCODER_COUNT);
}

static uint8_t Encoder_ReadState(Encoder_Id id)
{
  uint8_t a;
  uint8_t b;
  const Encoder_Channel *channel = &encoder_channels[id];

  a = (HAL_GPIO_ReadPin(channel->a_port, channel->a_pin) == GPIO_PIN_SET) ? 1U : 0U;
  b = (HAL_GPIO_ReadPin(channel->b_port, channel->b_pin) == GPIO_PIN_SET) ? 1U : 0U;

  return (uint8_t)((a << 1U) | b);
}

static int8_t Encoder_TransitionDelta(uint8_t prev, uint8_t now)
{
  static const int8_t table[16] =
  {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
  };

  return table[((prev & 0x03U) << 2U) | (now & 0x03U)];
}

void Encoder_Init(void)
{
  for (uint32_t i = 0U; i < (uint32_t)ENCODER_COUNT; ++i)
  {
    encoder_counts[i] = 0;
    encoder_last_counts[i] = 0;
    encoder_delta_counts[i] = 0;
    encoder_speed_mm_s[i] = 0.0f;
    encoder_prev_state[i] = Encoder_ReadState((Encoder_Id)i);
  }
}

void Encoder_EXTI_Callback(uint16_t gpio_pin)
{
  for (uint32_t i = 0U; i < (uint32_t)ENCODER_COUNT; ++i)
  {
    const Encoder_Channel *channel = &encoder_channels[i];

    if ((gpio_pin == channel->a_pin) || (gpio_pin == channel->b_pin))
    {
      uint8_t now_state = Encoder_ReadState((Encoder_Id)i);
      int8_t delta = Encoder_TransitionDelta(encoder_prev_state[i], now_state);
      encoder_counts[i] += (int32_t)delta * encoder_direction[i];
      encoder_prev_state[i] = now_state;
      break;
    }
  }
}

void Encoder_Update10ms(void)
{
  for (uint32_t i = 0U; i < (uint32_t)ENCODER_COUNT; ++i)
  {
    int32_t now_count = encoder_counts[i];
    int32_t delta = now_count - encoder_last_counts[i];

    encoder_last_counts[i] = now_count;
    encoder_delta_counts[i] = delta;
    encoder_speed_mm_s[i] = ((float)delta * 100.0f * WHEEL_CIRCUMFERENCE_MM) / ENCODER_COUNT_PER_REV;
  }
}

int32_t Encoder_GetCount(Encoder_Id id)
{
  if (!Encoder_IsValid(id))
  {
    return 0;
  }

  return encoder_counts[id];
}

int32_t Encoder_GetDelta(Encoder_Id id)
{
  if (!Encoder_IsValid(id))
  {
    return 0;
  }

  return encoder_delta_counts[id];
}

float Encoder_GetSpeedMmS(Encoder_Id id)
{
  if (!Encoder_IsValid(id))
  {
    return 0.0f;
  }

  return encoder_speed_mm_s[id];
}

void Encoder_Reset(Encoder_Id id)
{
  if (!Encoder_IsValid(id))
  {
    return;
  }

  encoder_counts[id] = 0;
  encoder_last_counts[id] = 0;
  encoder_delta_counts[id] = 0;
  encoder_speed_mm_s[id] = 0.0f;
  encoder_prev_state[id] = Encoder_ReadState(id);
}

void Encoder_ResetAll(void)
{
  for (uint32_t i = 0U; i < (uint32_t)ENCODER_COUNT; ++i)
  {
    Encoder_Reset((Encoder_Id)i);
  }
}

void Encoder_SetDirection(Encoder_Id id, int8_t direction)
{
  if (!Encoder_IsValid(id))
  {
    return;
  }

  encoder_direction[id] = (direction < 0) ? -1 : 1;
}
