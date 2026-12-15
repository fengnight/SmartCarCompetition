#include "control.h"
#include "common_var.h"
#include <math.h>

/* ============================================================
 * 默认参数（新手只动前面几个：steer_kp / steer_ki / steer_kd / base_speed / speed_turn）
 * ============================================================ */
control_params_t g_control_params = {
    .steer_kp      = 0.0200f,   /* 误差 50px → 转向 1.0（会饱和，属正常） */    .steer_ki      = 0.0000f,   /* 积分默认关：0 时和以前的纯 PD 完全一样 */
    .steer_kd      = 0.0012f,
    .err_lpf       = 0.60f,
    .err_limit     = 90.0f,
    .steer_max     = 0.85f,

    .lost_hold     = 0.70f,

    .diff_gain     = 0.85f,     /* 实车和仿真用同一个值 */

    .base_speed     = 0.62f,
    .speed_turn     = 0.38f,
    .speed_short    = 0.30f,
    .speed_err_gain = 0.25f,
    .min_speed      = 0.30f,
    .speed_slew     = 1.60f,
};

void control_init(control_state_t *st)
{
    st->err_f      = 0.0f;
    st->last_err   = 0.0f;    st->err_i      = 0.0f;
    st->steer_last = 0.0f;
    st->speed_last = 0.0f;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 主函数：每 5ms 调一次（dt 单位：秒） */
control_output_t control_update(control_state_t *st,
                                const control_params_t *p,
                                const control_input_t *in,
                                float dt)
{
    control_output_t out;
    if (dt <= 0.0f) dt = 0.005f;

    /* ================= 第 1 步：误差处理 ================= */
    /* 先限幅：一帧最多按 err_limit 像素算，避免偶尔看错就把方向打死 */
    float err = clampf(in->cam_err, -p->err_limit, p->err_limit);

    /* 一阶低通：err_f 慢慢跟向 err，画面抖动不会立刻传到轮子上。
     * err_lpf=1 表示完全不滤波；=0.6 表示每拍吸收 60% 的新值 */
    if (in->valid && !in->lost) {
        st->err_f += p->err_lpf * (err - st->err_f);
    }
    /* 丢线/无效时不更新 err_f，保留上一次的值 */

    /* ================= 第 2 步：PD 转向 ================= */
    /* P：误差越大，转得越多
     * D：误差变化越快，越要提前往回压，防止左右画龙 */
    float deriv = (st->err_f - st->last_err) / dt;
    st->last_err = st->err_f;

    /* I：把误差累加起来，专治直道上"总是偏一点点"的稳态偏差。
     * ki=0 时这一项完全不参与，和以前纯 PD 的行为一模一样。 */
    if (in->valid && !in->lost) {
        st->err_i += st->err_f * dt;
        if (p->steer_ki > 1e-7f) {
            /* 抗饱和：积分项单独也不能超过转向上限，否则回正会拖很久 */
            float i_max = p->steer_max / p->steer_ki;
            st->err_i = clampf(st->err_i, -i_max, i_max);
        } else {
            st->err_i = 0.0f;
        }
    } else {
        st->err_i *= 0.99f;      /* 丢线/无效帧不累加，慢慢泄放 */
    }

    float steer = p->steer_ki * st->err_i
                + p->steer_kp * st->err_f
                + p->steer_kd * deriv;
    steer = clampf(steer, -p->steer_max, p->steer_max);

    /* 丢线：不要立刻回正（会甩出去），而是保留上一步转向的一部分；
     * 无效帧同理，慢慢衰减 */
    if (in->lost) {
        steer = st->steer_last * p->lost_hold;
    } else if (!in->valid) {
        steer = st->steer_last * 0.92f;
    }
    st->steer_last = steer;

    /* ================= 第 3 步：速度决策 ================= */
    float speed;
    switch (in->lane_status) {
        case LANE_LEFT_TURN:
        case LANE_RIGHT_TURN:
        case LANE_Z_CURVE:
        case LANE_CIRCLE:
            speed = p->speed_turn;      /* 弯道慢 */
            break;
        case LANE_SHORT:
        case LANE_LOST:
        case LANE_UNKNOWN:
            speed = p->speed_short;     /* 看不清时更慢 */
            break;
        default:
            speed = p->base_speed;      /* 直道最快 */
            break;
    }

    /* 误差越大越慢（入弯前提前减速） */
    speed -= p->speed_err_gain * (fabsf(st->err_f) / 100.0f);
    speed = clampf(speed, p->min_speed, p->base_speed);

    /* 速度变化率限制：不允许一拍之内从 0 跳到满，保护齿轮 */
    float max_delta = p->speed_slew * dt;
    speed = clampf(speed, st->speed_last - max_delta, st->speed_last + max_delta);
    st->speed_last = speed;

    /* ================= 第 4 步：差速混控（代替舵机） ================= */
    /* steer>0 表示要右转：左轮加速、右轮减速。
     * diff_gain 决定差多少：0.85 表示 steer=1 时，左右轮目标速度差 85%。 */
    float d = steer * p->diff_gain;
    float l = speed * (1.0f + d);
    float r = speed * (1.0f - d);

    /* 两轮都不能超过 100%：超了就一起按比例缩小（保持左右比例） */
    float mx = (l > r) ? l : r;
    if (mx > 1.0f) {
        l /= mx;
        r /= mx;
    }
    if (l < 0.0f) l = 0.0f;
    if (r < 0.0f) r = 0.0f;

    out.wheel_l = l;
    out.wheel_r = r;
    out.steer   = steer;
    out.speed   = speed;
    return out;
}
