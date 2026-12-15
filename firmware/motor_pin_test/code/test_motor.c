#include "zf_common_headfile.h"
#include "test_config.h"
#include "test_motor.h"

/* 单个电机输出：
 *   duty > 0  -> 正转，DIR 高电平
 *   duty < 0  -> 反转，DIR 低电平
 *   duty = 0  -> 占空比 0，电机停
 * dir_invert = 1 时方向电平取反（电机/驱动板方向相反时用）。 */
static void motor_one(pwm_channel_enum pwm_pin, gpio_pin_enum dir_pin,
                      int duty, int dir_invert)
{
    if (duty >  10000) duty =  10000;
    if (duty < -10000) duty = -10000;

    if (duty > 0)
    {
        gpio_set_level(dir_pin, dir_invert ? 0 : 1);
        pwm_set_duty(pwm_pin, (uint32)duty);
    }
    else if (duty < 0)
    {
        gpio_set_level(dir_pin, dir_invert ? 1 : 0);
        pwm_set_duty(pwm_pin, (uint32)(-duty));
    }
    else
    {
        /* 停：PWM=0 并且 DIR 也拉低。
         * 有的双输入 H 桥驱动板在 DIR=1、PWM=0 时并不是停，
         * 两个输入都低才是可靠关断。 */
        gpio_set_level(dir_pin, 0);
        pwm_set_duty(pwm_pin, 0);
    }
}

void test_motor_init(void)
{
    /* 方向脚先初始化为输出低电平 */
    gpio_init(TEST_MOTOR_L_DIR_PIN, GPO, 0, GPO_PUSH_PULL);
    gpio_init(TEST_MOTOR_R_DIR_PIN, GPO, 0, GPO_PUSH_PULL);

    /* 两路 PWM：E9 / E14（右轮接线对调后的实际 PWM 脚），同一频率 */
    pwm_init(TEST_MOTOR_L_PWM_PIN, TEST_MOTOR_PWM_FREQ, 0);
    pwm_init(TEST_MOTOR_R_PWM_PIN, TEST_MOTOR_PWM_FREQ, 0);

    test_motor_stop();
}

void test_motor_set(int left, int right)
{
    motor_one(TEST_MOTOR_L_PWM_PIN, TEST_MOTOR_L_DIR_PIN, left,  TEST_MOTOR_L_DIR_INVERT);
    motor_one(TEST_MOTOR_R_PWM_PIN, TEST_MOTOR_R_DIR_PIN, right, TEST_MOTOR_R_DIR_INVERT);
}

void test_motor_stop(void)
{
    pwm_set_duty(TEST_MOTOR_L_PWM_PIN, 0);
    pwm_set_duty(TEST_MOTOR_R_PWM_PIN, 0);
    gpio_set_level(TEST_MOTOR_L_DIR_PIN, 0);
    gpio_set_level(TEST_MOTOR_R_DIR_PIN, 0);
}
