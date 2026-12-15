#include "zf_common_headfile.h"
#include "config.h"
#include "bsp_motor.h"

/* 单个电机输出：
 *   duty > 0 → 正转，duty < 0 → 反转，0 → 停
 *   PWM 管脚输出占空比（|duty|），DIR 管脚输出高/低电平决定方向
 */
static void motor_one(pwm_channel_enum pwm_pin, gpio_pin_enum dir_pin,
                      int duty, int dir_invert)
{
    /* 1. 限幅，保护驱动板 */
    if (duty >  10000) duty =  10000;
    if (duty < -10000) duty = -10000;

    /* 2. 根据正负决定方向电平
     *    正常：正转 DIR=1，反转 DIR=0
     *    dir_invert=1：反过来（电机装反了用） */
    if (duty >= 0) {
        gpio_set_level(dir_pin, dir_invert ? 0 : 1);
        pwm_set_duty(pwm_pin, (uint32)duty);
    } else {
        gpio_set_level(dir_pin, dir_invert ? 1 : 0);
        pwm_set_duty(pwm_pin, (uint32)(-duty));
    }
}

void bsp_motor_init(void)
{
    /* 方向脚先初始化为输出低电平 */
    gpio_init(MOTOR_L_DIR_PIN, GPO, 0, GPO_PUSH_PULL);
    gpio_init(MOTOR_R_DIR_PIN, GPO, 0, GPO_PUSH_PULL);

    /* 两路 PWM：E9 / E14（右轮 PWM 实测在 E14），同一频率 */
    pwm_init(MOTOR_L_PWM_PIN, MOTOR_PWM_FREQ, 0);
    pwm_init(MOTOR_R_PWM_PIN, MOTOR_PWM_FREQ, 0);

    bsp_motor_stop();
}

void bsp_motor_set(int left, int right)
{
    motor_one(MOTOR_L_PWM_PIN, MOTOR_L_DIR_PIN, left,  MOTOR_L_DIR_INVERT);
    motor_one(MOTOR_R_PWM_PIN, MOTOR_R_DIR_PIN, right, MOTOR_R_DIR_INVERT);
}

void bsp_motor_stop(void)
{
    pwm_set_duty(MOTOR_L_PWM_PIN, 0);
    pwm_set_duty(MOTOR_R_PWM_PIN, 0);
}
