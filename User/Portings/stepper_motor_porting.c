#include "stepper_motor_porting.h"

#include "main.h"
#include "tim.h"

#include "log.h"

/**************步进电机底层硬件绑定参数**************/
// 步进电机定时器定义
#define MOTOR_42_TIM (&htim14)
#define MOTOR_42_CHANNEL TIM_CHANNEL_1

// 步进电机使能引脚定义
#define MOTOR_42_EN_PORT GPIOC
#define MOTOR_42_EN_PIN GPIO_PIN_2

// 步进电机方向引脚定义
#define MOTOR_42_DIR_PORT GPIOC
#define MOTOR_42_DIR_PIN GPIO_PIN_5

// 步进电机PWM参数定义
// ARR 固定为 5000-1，通过调节 PSC 改变频率（速度）
// PSC = 12-1 -> 1400Hz -> 420RPM (7 RPS)
// PSC = 84-1 -> 200Hz  -> 60RPM  (1 RPS)
#define MOTOR_42_PSC (84U - 1U)
#define MOTOR_42_ARR (5000U - 1U)
#define MOTOR_42_MAX_PWM MOTOR_42_ARR
#define MOTOR_42_MIN_PWM 0U
#define MOTOR_42_PWM_FREQUENCY (84000000U / ((MOTOR_42_PSC + 1U) * (MOTOR_42_ARR + 1U)))

// 步进电机GPIO电平定义
#define MOTOR_42_FORWARD_GPIO_STATE GPIO_PIN_SET
#define MOTOR_42_REVERSE_GPIO_STATE GPIO_PIN_RESET
#define MOTOR_42_ENABLE_GPIO_STATE GPIO_PIN_SET
#define MOTOR_42_DISABLE_GPIO_STATE GPIO_PIN_RESET


/**
 * @brief 设置步进电机方向引脚
 * @param direction 方向值，小于0为反向，大于等于0为正向
 * @retval 无
 */
void stepper_motor_porting_set_direction(int8_t direction)
{
    if (direction < 0) {
        HAL_GPIO_WritePin(MOTOR_42_DIR_PORT, MOTOR_42_DIR_PIN, MOTOR_42_REVERSE_GPIO_STATE);
    } else {
        HAL_GPIO_WritePin(MOTOR_42_DIR_PORT, MOTOR_42_DIR_PIN, MOTOR_42_FORWARD_GPIO_STATE);
    }
}

/**
 * @brief 使能步进电机驱动器
 * @param 无
 * @retval 无
 */
void stepper_motor_porting_enable(void)
{
    HAL_GPIO_WritePin(MOTOR_42_EN_PORT, MOTOR_42_EN_PIN, MOTOR_42_ENABLE_GPIO_STATE);
}

/**
 * @brief 关闭步进电机驱动器使能
 * @param 无
 * @retval 无
 */
void stepper_motor_porting_disable(void)
{
    HAL_GPIO_WritePin(MOTOR_42_EN_PORT, MOTOR_42_EN_PIN, MOTOR_42_DISABLE_GPIO_STATE);
}

/**
 * @brief 开始输出步进电机STEP脉冲
 * @param 无
 * @retval 无
 */
void stepper_motor_porting_start_pulse(void)
{
    __HAL_TIM_SET_COMPARE(MOTOR_42_TIM, MOTOR_42_CHANNEL, MOTOR_42_MAX_PWM);
    HAL_TIM_PWM_Start(MOTOR_42_TIM, MOTOR_42_CHANNEL);
}

/**
 * @brief 停止输出步进电机STEP脉冲
 * @param 无
 * @retval 无
 */
void stepper_motor_porting_stop_pulse(void)
{
    HAL_TIM_PWM_Stop(MOTOR_42_TIM, MOTOR_42_CHANNEL);
    __HAL_TIM_SET_COMPARE(MOTOR_42_TIM, MOTOR_42_CHANNEL, MOTOR_42_MIN_PWM);
}

/**
 * @brief 根据脉冲步数计算PWM输出持续时间
 * @param steps 需要输出的STEP脉冲数量
 * @retval PWM输出持续时间，单位ms
 */
uint32_t stepper_motor_porting_steps_to_delay_ms(uint32_t steps)
{
    return (steps * 1000U) / MOTOR_42_PWM_FREQUENCY;
}

/**
 * @brief 初始化步进电机底层硬件状态
 * @param 无
 * @retval 无
 */
void stepper_motor_porting_init(void)
{
    stepper_motor_porting_stop_pulse();

    HAL_GPIO_WritePin(MOTOR_42_DIR_PORT, MOTOR_42_DIR_PIN, MOTOR_42_FORWARD_GPIO_STATE);

    stepper_motor_porting_enable();

    LOG_INFO("stepper motor porting initialized");
}
