#ifndef APP_H
#define APP_H
#include "ring_ctrl.h"
ring_state_t app_ring_snapshot(void);

/* ============================================================
 * app.h —— 应用层接口
 * ============================================================ */

uint8 app_corner_report(void);
void app_init(void);
void app_camera_task(void);     /* 主循环：有图像就处理一帧 */
void app_tick(void);            /* 5ms 中断：控制 + 电机输出 */
void app_set_enable(int enable);

/* 给调试模块用的只读接口 */
uint32 app_get_ms(void);
uint32 app_get_frames(void);
float  app_get_steer(void);
float  app_get_speed(void);
int    app_get_duty_l(void);
int    app_get_duty_r(void);
uint32 app_get_vision_us(void);
int    app_get_cam_ok(void);
float  app_get_err_f(void);       /* 低通后的误差（控制真正用的值） */
float  app_get_wheel_l(void);     /* 左轮目标速度 0~1 */
float  app_get_wheel_r(void);     /* 右轮目标速度 0~1 */
uint32 app_get_frame_age_ms(void);/* 距离上一帧过了多久(ms) */
int    app_is_enabled(void);      /* 电机使能了吗：1=在跑/在测试 */
int    app_cam_ready(void);      /* 摄像头在出图吗：1=最近有新帧 */

#endif
