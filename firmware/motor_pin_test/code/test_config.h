#ifndef TEST_CONFIG_H
#define TEST_CONFIG_H

/* ============================================================
 * test_config.h —— 马达引脚测试程序（独立小工程，不影响主程序）
 * ------------------------------------------------------------
 * 这里的引脚和主程序 code/config.h 是同一套，只是单独写了一份。
 * 测试时如果发现接线/方向不符，先改本文件重新编译验证，
 * 确认后再把同样的改动抄回 E04_pwm_demo/code/config.h。
 * ============================================================ */

/* 左电机：PWM = E9 (TIM1_CH1)，DIR = E11 */
#define TEST_MOTOR_L_PWM_PIN    TIM1_PWM_MAP3_CH1_E9
#define TEST_MOTOR_L_DIR_PIN    E11
#define TEST_MOTOR_L_DIR_INVERT 0

/* 右电机：实测接线对调过 —— PWM = E14 (TIM1_CH4)，DIR = E13
 * （原来按 PWM=E13、DIR=E14 写的，实测右马达方向和 PWM 两根线反了，已对调；
 *   右轮方向也是反的，所以 DIR_INVERT=1，逻辑正转时 DIR 输出低电平） */
#define TEST_MOTOR_R_PWM_PIN    TIM1_PWM_MAP3_CH4_E14
#define TEST_MOTOR_R_DIR_PIN    E13
#define TEST_MOTOR_R_DIR_INVERT 1

/* PWM 频率(Hz) */
#define TEST_MOTOR_PWM_FREQ     17000

/* 测试用占空比（0~10000）。上限故意限制到 5000，防止测试时车速过快。 */
#define TEST_SPEED_DEFAULT      2500
#define TEST_SPEED_MIN          1000
#define TEST_SPEED_MAX          5000
#define TEST_SPEED_STEP         500

/* 屏幕方向：竖屏(TFT180_PORTAIT) 或 横屏(TFT180_CROSSWISE) */
#define TEST_SCREEN_DIR         TFT180_PORTAIT

#endif /* TEST_CONFIG_H */
