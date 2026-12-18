#ifndef APP_H
#define APP_H
#include "ring_ctrl.h"
fork_state_t app_fork_snapshot(void);
ring_state_t app_ring_snapshot(void);

/* ============================================================
 * app.h —— 应用层接口
 * ============================================================ */

void app_init(void);
void app_camera_task(void);     /* 主循环：有图像就处理一帧 */
void app_tick(void);            /* 5ms 中断：控制 + 电机输出 */
void app_set_enable(int enable);

/* 遥控（上位机图传里手动开车）：v 前进 -1~1，w 转向 -1~1（正=右转）。
 * 调用后自动切到 DBG_MANUAL 并给电机上电；APP_RC_TIMEOUT_MS 没新指令就停车。 */
void app_manual_set(float v, float w);

/* 运行事件：主循环里取走一条，上位机靠它做“发车自动录制 / 停车自动停录”。
 * app_tick 在 5ms 中断里不能 printf，所以只记一个字节，由 dbg_task 打印成
 * "@EVT GO" / "@EVT STOP LOST" 这样的文本行。 */
#define APP_EVT_NONE      0
#define APP_EVT_GO        1   /* 电机使能，开始跑 */
#define APP_EVT_STOP_USER 2   /* 手动停车（M 键 / 串口 0 / 断开） */
#define APP_EVT_STOP_LOST 3   /* 连续丢线自动锁停 */
#define APP_EVT_STOP_CAM  4   /* 摄像头断流自动锁停 */
uint8 app_evt_take(void);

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
