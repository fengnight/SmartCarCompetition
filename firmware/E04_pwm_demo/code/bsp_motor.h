#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

/* 电机驱动：每个电机 1 路 PWM 调速 + 1 路 GPIO 换向
 * left / right 范围 -10000 ~ 10000（负=反转），0=停 */
void bsp_motor_init(void);
void bsp_motor_set(int left, int right);
void bsp_motor_stop(void);

#endif
