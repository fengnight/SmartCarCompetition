#ifndef TEST_MOTOR_H
#define TEST_MOTOR_H

/* 测试程序专用的电机驱动（和主程序 bsp_motor 逻辑一致，单独一份）。
 * left / right 范围 -10000 ~ 10000（负=反转），0=停。 */
void test_motor_init(void);
void test_motor_set(int left, int right);
void test_motor_stop(void);

#endif /* TEST_MOTOR_H */
