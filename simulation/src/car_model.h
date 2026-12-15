#ifndef CAR_MODEL_H
#define CAR_MODEL_H

/* ============================================================
 * car_model.h —— 双电机差速小车模型（只在电脑仿真里用）
 * ------------------------------------------------------------
 * 实车没有舵机：左右轮各一个电机。
 *   输入：左轮/右轮目标速度（0~1）
 *   输出：车的位置、车头方向、左右轮实际速度
 * 这样仿真和实车的控制输出完全一致（都是左右轮速度）。
 * ============================================================ */

#include "track.h"

typedef struct {
    float x, y;        /* 位置 (m) */
    float yaw;         /* 车头方向 (rad) */
    float vl, vr;      /* 左右轮实际线速度 (m/s)，正=前进 */
} car_state_t;

typedef struct {
    float track_width;     /* 左右轮间距 (m)，按你的车改 */
    float max_wheel_speed; /* 单轮最大线速度 (m/s) */
    float motor_tau;       /* 电机响应时间常数 (s) */
} car_params_t;

extern car_params_t g_car_params;

void car_init(car_state_t *c);

/* wheel_l / wheel_r：0~1 的目标速度（和 control_update 输出一致） */
void car_step(car_state_t *c, float wheel_l, float wheel_r, float dt);

typedef struct {
    float err_px;       /* 模拟视觉输出的横向误差 */
    int   valid;
    float lateral;      /* 真实横向偏差 (m) */
    float heading_err;  /* 车头与赛道夹角 (rad) */
} sim_vision_t;

sim_vision_t car_vision(const car_state_t *c, const track_t *t, int idx);

#endif /* CAR_MODEL_H */
