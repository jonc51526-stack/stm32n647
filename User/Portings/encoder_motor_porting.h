#ifndef ENCODER_MOTOR_PORTING_H
#define ENCODER_MOTOR_PORTING_H

#include <stdint.h>

#define ENCODER_MOTOR_PORTING_COUNT 4U
#define ENCODER_MOTOR_PWM_MAX 1000
#define ENCODER_MOTOR_PWM_MIN (-1000)

typedef enum {
    ENCODER_MOTOR_DECAY_FAST = 0,
    ENCODER_MOTOR_DECAY_SLOW,
} EncoderMotorDecayMode_t;

void encoder_motor_porting_init(void);
int32_t encoder_motor_porting_read_count(uint8_t motor_id);
int16_t encoder_motor_porting_read_delta_count(uint8_t motor_id);
void encoder_motor_porting_set_pwm(uint8_t motor_id, int16_t pwm);
void encoder_motor_porting_set_mode(uint8_t motor_id, EncoderMotorDecayMode_t mode);
void encoder_motor_porting_coast(uint8_t motor_id);
void encoder_motor_porting_brake(uint8_t motor_id);
void encoder_motor_porting_set_decay_mode(uint8_t motor_id, EncoderMotorDecayMode_t mode);

#endif /* ENCODER_MOTOR_PORTING_H */
