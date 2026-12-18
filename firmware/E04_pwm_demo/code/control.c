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
        int blind = in->lost || (!in->valid) || (in->lane_status == LANE_UNKNOWN);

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
            st->hold_cnt = 0;

            /* 死区只削 P 项，微分照旧用来阻尼（不然过零点会来回点头） */
            float ep = (fabsf(st->err_f) < p->err_dead) ? 0.0f : st->err_f;

            float u = p->steer_ki * st->err_i
                    + p->steer_kp * ep
                    + p->steer_kd * st->deriv;
            st->steer_cmd = clampf(u, -p->steer_max, p->steer_max);
        } else {
            st->hold_cnt++;
            st->deriv = 0.0f;

            /* 看不见线：保留上一次的转向，每帧只衰减一点点。
             * lost_hold=0.97 → 0.6 秒后还剩一半，弯里能继续往里转；
             * 丢超过约 0.8 秒（40 帧）就认为真丢了，加快回正，避免原地转圈。 */
            float decay = p->lost_hold;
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
    if (in->valid && !in->lost) {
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
    if (in->lost || (!in->valid) || (in->lane_status == LANE_UNKNOWN)) {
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
    /* 环岛打角为主，但保留 20% 的 PD 修正：
     * 纯开环对车体左右不对称（电机/轮胎/重心）太敏感，左右环需要
     * 的转角不一样时会直接冲出赛道；全交给 PD 又会被丢线抢走方向。 */
    if (in->circle_bias != 0.0f) {
        steer = clampf(0.8f * in->circle_bias + 0.2f * st->steer_cmd,
                       -p->steer_max, p->steer_max);
    }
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
    in->circle_bias = in->ring_cap = 0;
    /* 确认阶段就开始限速：打角是按 rspeed 附近的车速标定的，
     * 等到 R_TURN_IN 才减速，高速冲进来同样的时序会多走一截。 */
    if (s->phase < R_CONFIRM || s->phase > R_EXIT) return;
    in->ring_cap = ring_params.speed;
    if (s->phase < R_TURN_IN) return;          /* 确认阶段只限速，不打角 */

    /* 入环打角先给出去，再看这一帧有没有线：打角是定时开环的，
     * 丢一两帧线不应该让它停掉，否则 PD 会抢方向。 */
    if (s->phase == R_TURN_IN) in->circle_bias = s->side * ring_params.steer;

    /* 出环这一段以前完全撒手，车头还带着绕环的趋势，等于直着冲出去。
     * 现在给一脚方向修正，大小/方向都能在屏上用 rexitk 调。 */
    if (s->phase == R_EXIT) in->circle_bias = s->side * ring_params.steer * ring_params.exit_k;

    /* 环内贴的是内边线：优先用近处那一行，远端行在大转角时经常是空的 */
    int x = s->side < 0 ? f->near_left : f->near_right;
    if (x < 0) x = s->side < 0 ? f->left : f->right;

    if (s->phase == R_LOOP) {
        /* v7 顶点补角：环内前 apex_ms 毫秒额外补一脚同向方向。
         * 六边形的第一个顶点来得早、线又正好断在那里，光靠 PD + 丢线兜底
         * 经常晚半拍；apex_ms=0 时这段完全不生效（老行为）。 */
        if (ring_params.apex_ms > 0 && s->loop_age < (uint32_t)ring_params.apex_ms)
            in->circle_bias = s->side * ring_params.steer * ring_params.apex_k;

        if (in->valid && f->tracked && x >= 0 && !f->straight) {
            in->cam_err = (float)(x - 94 - s->side * ring_params.offset_px);
        } else if (ring_params.loop_mode) {
            /* v11 环内纯视觉：线断了**不给固定开环角**，而是把这一帧标成
             * "看不见"，让 control_update 走它的丢线保持（保持上一次转角，
             * 按 lost_hold 慢慢衰减）。这样环内是"连续 + 有反馈"的转弯，
             * 而不是每断一次线就换成同一个固定角度（六边形顶点靠它过不去）。 */
            in->valid = 0;
        } else {
            /* 老办法：看不见内边线就给一脚固定开环角
             * （六边形顶点压线时线一定会断，0.45 太小掰不过 60°，所以有 0.9） */
            in->circle_bias = s->side * ring_params.steer * ring_params.loop_k;
        }
    }

    if (!in->valid || !f->tracked) return;     /* 环内贴内边线才必须线有效 */
    in->lane_status = LANE_CIRCLE;
}
