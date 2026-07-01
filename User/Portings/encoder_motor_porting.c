#include "encoder_motor_porting.h"

#include "main.h"
#include "tim.h"

#include <stddef.h>
#include <stdio.h>

#include "log.h"


typedef struct {
    TIM_HandleTypeDef *encoder_tim;
    TIM_HandleTypeDef *pwm_tim_f;
    TIM_HandleTypeDef *pwm_tim_b;
    uint32_t pwm_channel_f;
    uint32_t pwm_channel_b;
    int8_t encoder_dir;
    int16_t last_count;
    EncoderMotorDecayMode_t decay_mode;
} EncoderMotorPorting_t;

/* Motor order follows the original ROS convention: 0=LF, 1=RF, 2=LR, 3=RR. */
static EncoderMotorPorting_t encoder_motor_ports[ENCODER_MOTOR_PORTING_COUNT] = {
    [0] = {&htim4, &htim9,  &htim9,  TIM_CHANNEL_1, TIM_CHANNEL_2,  1, 0, ENCODER_MOTOR_DECAY_FAST},
    [1] = {&htim2, &htim1,  &htim1,  TIM_CHANNEL_1, TIM_CHANNEL_2, -1, 0, ENCODER_MOTOR_DECAY_FAST},
    [2] = {&htim3, &htim11, &htim10, TIM_CHANNEL_1, TIM_CHANNEL_1,  1, 0, ENCODER_MOTOR_DECAY_FAST},
    [3] = {&htim5, &htim1,  &htim1,  TIM_CHANNEL_3, TIM_CHANNEL_4, -1, 0, ENCODER_MOTOR_DECAY_FAST},
};

#define ENCODER_MOTOR_COUNTER_PERIOD 10000


/**
 * @brief 限制PWM范围
 * @param pwm - 输入PWM值
 * @return - 限制后的PWM值
 */
static int16_t encoder_motor_porting_clamp_pwm(int16_t pwm)
{
    if (pwm > ENCODER_MOTOR_PWM_MAX) {
        return ENCODER_MOTOR_PWM_MAX;
    }
    if (pwm < ENCODER_MOTOR_PWM_MIN) {
        return ENCODER_MOTOR_PWM_MIN;
    }
    return pwm;
}

/**
 * @brief 获取编码电机端口
 * @param motor_id - 电机ID，范围为0-3
 * @return - 编码电机端口指针，如果motor_id超出范围则返回NULL
 */
static EncoderMotorPorting_t *encoder_motor_porting_get_motor_port(uint8_t motor_id)
{
    if (motor_id >= ENCODER_MOTOR_PORTING_COUNT) {
        return NULL;
    }

    return &encoder_motor_ports[motor_id];
}

/**
 * @brief  设置编码电机占空比（快衰减方式）
 * @param  port: 编码电机端口指针
 * @param  pwm: 占空比值，范围为 -1000 到 1000
 * @retval 无
 */
static void encoder_motor_porting_set_pwm_fast(const EncoderMotorPorting_t *port, int16_t pwm)
{
    if (pwm >= 0) {
        __HAL_TIM_SET_COMPARE(port->pwm_tim_f, port->pwm_channel_f, pwm);
        __HAL_TIM_SET_COMPARE(port->pwm_tim_b, port->pwm_channel_b, 0);
    } else {
        __HAL_TIM_SET_COMPARE(port->pwm_tim_f, port->pwm_channel_f, 0);
        __HAL_TIM_SET_COMPARE(port->pwm_tim_b, port->pwm_channel_b, -pwm);
    }
}

/**
 * @brief  设置编码电机占空比（慢衰减方式）
 * @param  port: 编码电机端口指针
 * @param  pwm: 占空比值，范围为 -1000 到 1000
 * @retval 无
 */
static void encoder_motor_porting_set_pwm_slow(const EncoderMotorPorting_t *port, int16_t pwm)
{
    if (pwm >= 0) {
        __HAL_TIM_SET_COMPARE(port->pwm_tim_f, port->pwm_channel_f, ENCODER_MOTOR_PWM_MAX);
        __HAL_TIM_SET_COMPARE(port->pwm_tim_b, port->pwm_channel_b, ENCODER_MOTOR_PWM_MAX - pwm);
    } else {
        __HAL_TIM_SET_COMPARE(port->pwm_tim_f, port->pwm_channel_f, ENCODER_MOTOR_PWM_MAX + pwm);
        __HAL_TIM_SET_COMPARE(port->pwm_tim_b, port->pwm_channel_b, ENCODER_MOTOR_PWM_MAX);
    }
}

/**
 * @brief  初始化编码电机端口
 * @retval 无
 */
void encoder_motor_porting_init(void)
{
    for (uint8_t i = 0; i < ENCODER_MOTOR_PORTING_COUNT; i++) {
        EncoderMotorPorting_t *port = &encoder_motor_ports[i];

        HAL_TIM_Encoder_Start_IT(port->encoder_tim, TIM_CHANNEL_ALL);
        __HAL_TIM_SET_COUNTER(port->encoder_tim, 0);

        HAL_TIM_PWM_Start(port->pwm_tim_f, port->pwm_channel_f);
        HAL_TIM_PWM_Start(port->pwm_tim_b, port->pwm_channel_b);

        __HAL_TIM_SET_COMPARE(port->pwm_tim_f, port->pwm_channel_f, 0);
        __HAL_TIM_SET_COMPARE(port->pwm_tim_b, port->pwm_channel_b, 0);
        port->last_count = 0;
    }

    LOG_INFO("encoder motor porting initialized");
    // printf("encoder motor porting init ok\r\n");
}

/**
 * @brief  读取编码电机计数值
 * @param  motor_id: 电机ID，范围为0-3
 * @retval 当前编码器计数值，考虑了编码器方向
 */
int32_t encoder_motor_porting_read_count(uint8_t motor_id)
{
    EncoderMotorPorting_t *port = encoder_motor_porting_get_motor_port(motor_id);
    if (port == NULL) {
        LOG_WARN("encoder motor read count invalid id=%u", motor_id);
        return 0;
    }

    return (int32_t)__HAL_TIM_GET_COUNTER(port->encoder_tim) * port->encoder_dir;
}

/**
 * @brief  读取编码电机增量计数值
 * @param  motor_id: 电机ID，范围为0-3
 * @retval 当前编码器增量计数值
 */
int16_t encoder_motor_porting_read_delta_count(uint8_t motor_id)
{
    EncoderMotorPorting_t *port = encoder_motor_porting_get_motor_port(motor_id);
    int16_t current_count;
    int32_t delta;

    if (port == NULL) {
        return 0;
    }

    current_count = (int16_t)((int32_t)__HAL_TIM_GET_COUNTER(port->encoder_tim) * port->encoder_dir);
    delta = (int32_t)current_count - (int32_t)port->last_count;

    if (delta > (ENCODER_MOTOR_COUNTER_PERIOD / 2)) {
        delta -= ENCODER_MOTOR_COUNTER_PERIOD;
    } else if (delta < -(ENCODER_MOTOR_COUNTER_PERIOD / 2)) {
        delta += ENCODER_MOTOR_COUNTER_PERIOD;
    }

    port->last_count = current_count;
    return (int16_t)delta;
}

/**
 * @brief  设置编码电机占空比
 * @param  motor_id: 电机ID，范围为0-3
 * @param  pwm: 占空比值，范围为 -1000 到 1000
 * @retval 无
 */
void encoder_motor_porting_set_pwm(uint8_t motor_id, int16_t pwm)
{
    EncoderMotorPorting_t *port = encoder_motor_porting_get_motor_port(motor_id);
    if (port == NULL) {
        return;
    }

    pwm = encoder_motor_porting_clamp_pwm(pwm);

    if (port->decay_mode == ENCODER_MOTOR_DECAY_SLOW) {
        encoder_motor_porting_set_pwm_slow(port, pwm);
    } else {
        encoder_motor_porting_set_pwm_fast(port, pwm);
    }
}

/**
 * @brief  设置编码电机模式
 * @param  motor_id: 电机ID，范围为0-3
 * @param  mode: 模式，取值范围ENCODER_MOTOR_DECAY_FAST和ENCODER_MOTOR_DECAY_SLOW
 * @retval 无
 */
void encoder_motor_porting_set_mode(uint8_t motor_id, EncoderMotorDecayMode_t mode)
{
    EncoderMotorPorting_t *port = encoder_motor_porting_get_motor_port(motor_id);
    if (port == NULL) {
        return;
    }

    port->decay_mode = mode;
}

/**
 * @brief  滑行停止指定电机
 * @param  motor_id: 电机ID，范围为0-3
 * @retval 无
 */
void encoder_motor_porting_coast(uint8_t motor_id)
{
    encoder_motor_porting_set_mode(motor_id, ENCODER_MOTOR_DECAY_FAST);
    encoder_motor_porting_set_pwm(motor_id, 0);
}

/**
 * @brief  急刹停止指定电机
 * @param  motor_id: 电机ID，范围为0-3
 * @retval 无
 */
void encoder_motor_porting_brake(uint8_t motor_id)
{
    encoder_motor_porting_set_mode(motor_id, ENCODER_MOTOR_DECAY_SLOW);
    encoder_motor_porting_set_pwm(motor_id, 0);
}


/**
 * @brief  设置编码电机衰减模式
 * @param  motor_id: 电机ID，范围为0-3
 * @param  mode: 衰减模式
 * @retval 无
 */
void encoder_motor_porting_set_decay_mode(uint8_t motor_id, EncoderMotorDecayMode_t mode)
{
    EncoderMotorPorting_t *port = encoder_motor_porting_get_motor_port(motor_id);
    if (port == NULL) {
        return;
    }

    port->decay_mode = mode;
}
