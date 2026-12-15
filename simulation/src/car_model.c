#include "car_model.h"
#include <math.h>

car_params_t g_car_params = {
    .track_width = 0.160f,      /* 轮距 16cm */
    .max_wheel_speed = 1.500f,  /* 单轮最大线速度 1.5 m/s */
    .motor_tau = 0.080f,        /* 电机响应延迟 */
};

/* “视觉”换算系数：1 米横向偏差 = 多少像素；1 弧度车头偏差 = 多少像素 */
#define K_ERR_PER_METER 1200.0f
#define K_ERR_PER_RAD   260.0f

void car_init(car_state_t *c)
{
    c->x = 0.0f;
    c->y = 0.0f;
    c->yaw = 0.0f;
    c->vl = 0.0f;
    c->vr = 0.0f;
}

static float clamp01(float v)
{
    if (v < 0.0f) return 0.0f;
    if (v > 1.0f) return 1.0f;
    return v;
}

void car_step(car_state_t *c, float wheel_l, float wheel_r, float dt)
{
    const car_params_t *p = &g_car_params;

    /* 1. 电机一阶延迟：轮子不会瞬间达到目标速度 */
    float kv = dt / (p->motor_tau + dt);
    float vl_target = clamp01(wheel_l) * p->max_wheel_speed;
    float vr_target = clamp01(wheel_r) * p->max_wheel_speed;
    c->vl += (vl_target - c->vl) * kv;
    c->vr += (vr_target - c->vr) * kv;

    /* 2. 差速运动学：
     *    平均速度决定前进，左右速度差决定转弯
     *    w = (v_right - v_left) / 轮距 */
    float v = 0.5f * (c->vl + c->vr);
    float w = (c->vr - c->vl) / p->track_width;
    c->yaw += w * dt;
    c->x += v * cosf(c->yaw) * dt;
    c->y += v * sinf(c->yaw) * dt;
}

sim_vision_t car_vision(const car_state_t *c, const track_t *t, int idx)
{
    sim_vision_t r;
    const track_point_t *pt = &t->pts[idx];

    /* 车相对中心线的有符号横向距离（左正） */
    float dx = c->x - pt->x;
    float dy = c->y - pt->y;
    float lateral = -sinf(pt->heading) * dx + cosf(pt->heading) * dy;

    /* 车头方向与赛道方向的夹角 */
    float he = c->yaw - pt->heading;
    while (he >  3.1415926f) he -= 6.2831853f;
    while (he < -3.1415926f) he += 6.2831853f;

    r.lateral = lateral;
    r.heading_err = he;
    r.err_px = lateral * K_ERR_PER_METER + he * K_ERR_PER_RAD;
    r.valid = 1;
    return r;
}
