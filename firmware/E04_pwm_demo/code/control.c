#include "control.h"
#include "common_var.h"
#include <math.h>

/* ============================================================
 * 默认参数（新手只动前面几个：steer_kp / steer_kd / base_speed / speed_turn）
 * ------------------------------------------------------------
 * ★ 这一版是实车调出来的起点，关键改动：
 *     steer_kd 从 0.0012 降到 0.0004 —— 因为微分现在按“帧”算（px/s），
 *     旧值配上每 5ms 的差分，线位置跳 6 像素就单独打满舵，车必然乱甩。
 * ============================================================ */
control_params_t g_control_params = {
    .steer_kp      = 0.0100f,   /* 误差 85px → 转向 0.85（正好用满，不提前饱和） */
    .steer_ki      = 0.0000f,   /* 积分默认关；直道上总是固定偏一边再开 */
    .steer_kd      = 0.0004f,   /* 阻尼：误差 800px/s 时贡献 0.32（d_limit 封顶） */
    .err_lpf       = 0.5500f,   /* 每帧吸收 55%，约 3 帧(60ms)跟上新误差 */
    .err_limit     = 80.0f,     /* 视觉离群值（实测有 ±400）先夹住 */
    .steer_max     = 0.85f,
    .err_dead      = 2.0f,      /* 直道上 ±2px 以内不转向，压住小幅抖 */
    .d_limit       = 800.0f,    /* 微分项封顶：kd*d_limit = 0.32 */

    .lost_hold     = 0.9700f,   /* 丢线每帧只衰减 3%：0.6 秒后还有一半，弯里继续往里转 */

    .diff_gain     = 0.85f,     /* 实车和仿真用同一个值 */

    .base_speed     = 0.5500f,
    .speed_turn     = 0.3600f,
    .speed_short    = 0.3000f,
    .speed_err_gain = 0.3000f,  /* 偏差大就更慢：|err|=100px 时减 0.30 */
    .min_speed      = 0.2800f,
    .speed_slew     = 2.0000f,
};

void control_init(control_state_t *st)
{
    st->previous_phase = R_IDLE;
    st->applied = st->transition_start = 0;
    st->err_f      = 0.0f;
    st->last_err   = 0.0f;
    st->deriv      = 0.0f;
    st->err_i      = 0.0f;
    st->steer_cmd  = 0.0f;
    st->steer_last = 0.0f;
    st->frame_dt   = 0.0f;
    st->hold_cnt   = 0;
    st->speed_last = 0.0f;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* 主函数：每 5ms 调一次（dt 单位：秒）
 *
 * 每 5ms 都会算一遍速度差速，但“转向量”只在视觉出新帧时更新
 * （in->updated == 1），两帧之间保持上一帧的转向量。
 * 这样控制周期和视觉帧率就不再打架。 */
control_output_t control_update(control_state_t *st,
                                const control_params_t *p,
                                const control_input_t *in,
                                float dt)
{
    control_output_t out;
    if (dt <= 0.0f) dt = 0.005f;

    if (in->phase != st->previous_phase) {
        st->transition_start = st->applied;
        st->previous_phase = in->phase;
        if (in->phase == R_TURN_IN || in->phase == R_EXIT) {
            st->err_f = st->last_err = in->valid ? in->cam_err : 0;
            st->err_i = 0;
        }
    }

    /* 累计距离上一帧过了多久，给微分换算 px/s 用 */
    st->frame_dt += dt;
    if (st->frame_dt > 0.2f) st->frame_dt = 0.2f;   /* 掉帧太久，别让微分爆掉 */

    /* ================= 第 1 步：新的一帧到了才更新转向 ================= */
    if (in->updated) {
        float dtf = st->frame_dt;
        if (dtf < 0.005f) dtf = 0.005f;
        st->frame_dt = 0.0f;

        /* 丢线、无效帧、路段判不出来（LANE_UNKNOWN），都当成“这一帧看不见线”。
         * 注意 LANE_UNKNOWN 很关键：视觉在跟丢目标点时会把 cam_err 每帧乘 0.6
         * 往 0 衰减，如果照单全收，车就会在弯里自己回正 —— 直角弯冲出去就是这么来的。 */
        int blind = in->lost || (!in->valid) || (in->lane_status == LANE_UNKNOWN && in->phase != R_LOOP && in->phase != R_TURN_IN);

        if (!blind) {
            /* 先限幅：一帧最多按 err_limit 像素算，避免偶尔看错就把方向打死 */
            float err = clampf(in->cam_err, -p->err_limit, p->err_limit);

            /* 一阶低通（按帧）：err_lpf=0.55 表示每帧吸收 55% 的新值 */
            st->err_f += p->err_lpf * (err - st->err_f);

            /* 微分按“实测帧间隔”算，单位 px/s，再限幅，
             * 这样它反映的是“线在快速跑掉”，而不是图像噪声 */
            float d = (st->err_f - st->last_err) / dtf;
            st->deriv    = clampf(d, -p->d_limit, p->d_limit);
            st->last_err = st->err_f;
            int recovering = in->phase == R_LOOP && st->hold_cnt > 0;
            st->hold_cnt = 0;

            /* 死区只削 P 项，微分照旧用来阻尼（不然过零点会来回点头） */
            float ep = (fabsf(st->err_f) < p->err_dead) ? 0.0f : st->err_f;

            float u = p->steer_ki * st->err_i
                    + p->steer_kp * ep
                    + p->steer_kd * st->deriv;
            if (recovering) u = 0.5f * (st->applied + u);
            st->steer_cmd = clampf(u, -p->steer_max, p->steer_max);
        } else {
            st->hold_cnt++;
            st->deriv = 0.0f;

            /* 看不见线：保留上一次的转向，每帧只衰减一点点。
             * lost_hold=0.97 → 0.6 秒后还剩一半，弯里能继续往里转；
             * 丢超过约 0.8 秒（40 帧）就认为真丢了，加快回正，避免原地转圈。 */
            float decay = p->lost_hold;
            if (in->phase == R_LOOP && st->hold_cnt <= 2) decay = 1;
            if (st->hold_cnt > 40) decay = 0.85f;
            st->steer_cmd = clampf(st->steer_last * decay,
                                   -p->steer_max, p->steer_max);

            /* 误差也跟着慢慢泄放，出弯重新看到线时不会猛跳一下 */
            st->err_f   *= 0.90f;
            st->last_err = st->err_f;
        }

        st->steer_last = st->steer_cmd;
    }

    /* ================= 第 2 步：积分（每 5ms 一拍，默认关） ================= */
    if (in->valid && !in->lost && in->phase != R_TURN_IN) {
        if (p->steer_ki > 1e-7f) {
            st->err_i += st->err_f * dt;
            /* 抗饱和：积分项单独也不能超过转向上限，否则回正会拖很久 */
            float i_max = p->steer_max / p->steer_ki;
            st->err_i = clampf(st->err_i, -i_max, i_max);
        } else {
            st->err_i = 0.0f;
        }
    } else {
        st->err_i *= 0.995f;      /* 丢线/无效帧不累加，慢慢泄放 */
    }

    /* ================= 第 3 步：速度决策 ================= */
    float speed;
    if (in->lost || !in->valid || in->lane_status == LANE_UNKNOWN) {
        speed = p->speed_short;     /* 看不见线：慢一点，给自己留反应时间 */
    } else {
        switch (in->lane_status) {
            case LANE_LEFT_TURN:
            case LANE_RIGHT_TURN:
            case LANE_Z_CURVE:
            case LANE_CIRCLE:
                speed = p->speed_turn;  /* 弯道慢 */
                break;
            case LANE_SHORT:
            case LANE_LOST:
                speed = p->speed_short;
                break;
            default:
                speed = p->base_speed;  /* 直道最快 */
                break;
        }
    }

    /* 误差越大越慢（入弯前提前减速） */
    speed -= p->speed_err_gain * (fabsf(st->err_f) / 100.0f);
    speed = clampf(speed, fminf(p->min_speed, p->base_speed), p->base_speed);

    /* 速度变化率限制：不允许一拍之内从 0 跳到满，保护齿轮 */
    float max_delta = p->speed_slew * dt;
    speed = clampf(speed, st->speed_last - max_delta, st->speed_last + max_delta);
    if (in->ring_cap > 0 && speed > in->ring_cap) speed = in->ring_cap;
    st->speed_last = speed;

    /* ================= 第 4 步：差速混控（代替舵机） ================= */
    /* steer>0 表示要右转：左轮加速、右轮减速。
     * diff_gain 决定差多少：0.85 表示 steer=1 时，左右轮目标速度差 85%。 */
    float steer = st->steer_cmd;
    if (in->phase == R_TURN_IN) {
        float correction = in->valid ? clampf(steer, -ring_params.assist, ring_params.assist) : 0;
        steer = clampf(in->circle_bias + correction, -p->steer_max, p->steer_max);
        ring_log_assist(steer - clampf(in->circle_bias, -p->steer_max, p->steer_max));
    } else if (in->phase == R_LOOP || in->phase == R_EXIT) {
        steer = st->transition_start + in->blend * (steer - st->transition_start);
    }
    st->applied = steer;
    if (in->phase == R_LOOP) st->steer_last = steer;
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

void ring_apply(control_input_t *in, const ring_state_t *s, const ring_frame_t *f)
{
    in->phase = s->phase;
    in->circle_bias = in->ring_cap = 0;
    in->blend = 1;
    if (s->blocked && s->age < (uint32_t)ring_params.cool_ms)
        in->ring_cap = ring_params.speed * 0.75f;
    if (s->phase < R_CONFIRM || s->phase > R_EXIT) return;
    in->ring_cap = ring_params.speed;
    if (s->polygon) {
        /* Keep normal line control and its loss handling throughout. */
        in->phase = R_IDLE;
        if (s->target_x > 0 && in->valid && !in->lost) {
            in->cam_err = (float)(s->target_x - 94);
            in->lane_status = LANE_SHORT;
        }
        return;
    }
    if (s->phase == R_EXIT) {
        in->blend = clampf(s->age / (float)RING_EXIT_MS, 0, 1);
    } else if (s->phase == R_TURN_IN || s->phase == R_LOOP) {
        in->valid = in->valid && !in->lost && f->tracked && s->edge_ok;
        if (s->phase == R_TURN_IN) {
            in->circle_bias = s->side * ring_params.steer;
            if (f->straight) in->valid = 0;
        } else {
            in->blend = clampf(s->age / 100.0f, 0, 1);
            if (s->loss > 2) in->ring_cap *= 0.75f;
        }
        if (in->valid) in->cam_err = s->error;
    }
}

/* Shared by firmware and image replay. An active ring owns the full manoeuvre. */
void elements_tick(ring_state_t *r, fork_state_t *y, uint32_t now, int run,
                   int fresh, const ring_frame_t *f)
{
    int polygon = ring_params.en && (r->polygon ||
        (fresh && f->tracked && f->fork.hex_entry && !r->blocked &&
         r->phase <= R_CONFIRM && y->phase == F_IDLE));
    int guard = fork_tick(y, now, run, fresh, polygon || r->phase >= R_TURN_IN,
                          f->evidence || r->phase == R_CONFIRM, &f->fork);
    ring_tick(r, now, run && !guard, fresh, f);
}

void fork_apply(control_input_t *in, const fork_state_t *s, const fork_frame_t *f)
{
    if (s->phase == F_IDLE) return;
    int x = fork_target(s, f);
    if (x >= 0 && in->valid && !in->lost) {
        in->cam_err = (float)(x - 94);
        in->lane_status = LANE_SHORT;
    }
    if (s->phase != F_BRANCH || f->merge)
        in->ring_cap = fork_params.speed;
}
