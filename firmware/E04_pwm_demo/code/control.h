#ifndef CONTROL_H
#define CONTROL_H
#include "ring_ctrl.h"

/* ============================================================
 * control.h —— 控制算法（仿真和实车共用这一份）
 * ------------------------------------------------------------
 * 输入：视觉算出来的横向误差 cam_err（单位：像素）
 * 输出：左右轮的目标速度 wheel_l / wheel_r（0~1）
 *
 * 整条链路：
 *   cam_err → 限幅/滤波 → PD 转向 → 差速混控 → 左右轮速度
 *
 * 实车没有舵机，所以“转向”不是一个角度，而是左右轮的速度差。
 * 仿真里的车模也是按左右轮速度走的，两边行为一致。
 *
 * ★ v2 结构改动（2026-12 实车调参）：★
 *   以前 err_lpf / 微分 / 丢线保持 都是每 5ms 算一次，但视觉 20ms 才更新
 *   一帧，结果：
 *     · 线位置两帧之间只要跳 6 像素，微分项就单独打满舵；
 *     · 丢线保持 0.7 每 5ms 乘一次 → 60ms 就回正，直角弯直接冲出去。
 *   现在这三件都改成「按帧」处理（靠 in->updated 判断有没有新帧）：
 *     · 滤波：每来一帧吸收 err_lpf 比例；
 *     · 微分：用实测帧间隔换算成 px/s，并限幅 d_limit；
 *     · 丢线：每帧只乘一次 lost_hold（0.97 ≈ 0.6 秒后才衰减一半），
 *             弯里能继续往里转，而不是立刻回正。
 * ============================================================ */

typedef struct {
    /* ---------- 转向 PD ---------- */
    float steer_kp;       /* 比例：误差每 1 像素给多少转向（建议 0.006~0.015） */
    float steer_ki;       /* 积分：消除“总是偏一点”的稳态误差（默认 0，偏得固定再开） */
    float steer_kd;       /* 微分：误差变化越快越往回压（按帧算，建议 0.0002~0.0008） */
    float err_lpf;        /* 误差低通 0~1（按帧）：0.3 很平滑 / 0.9 几乎不滤 */
    float err_limit;      /* 误差限幅（像素），防止一帧看错就猛打方向 */
    float steer_max;      /* 转向量上限 0~1 */
    float err_dead;       /* 死区（像素）：|误差|小于它就不转向，压住直道上的小幅抖 */
    float d_limit;        /* 微分量限幅（像素/秒）：给微分项本身封顶 */

    /* ---------- 丢线保护 ---------- */
    float lost_hold;      /* 丢线时每帧保留上一次转向的比例（0.94~0.99） */

    /* ---------- 差速混控 ---------- */
    float diff_gain;      /* 差速强度：steer=1 时左右轮速度差（0.6~1.0） */

    /* ---------- 速度 ---------- */
    float base_speed;     /* 最高速度 0~1（同时是直道速度） */
    float speed_turn;     /* 弯道目标速度 */
    float speed_short;    /* 短线/未知/丢线路段速度 */
    float speed_err_gain; /* 误差越大越慢：|err|=100px 时降多少 */
    float min_speed;      /* 最低速度 */
    float speed_slew;     /* 速度变化率限制（每秒），保护电机和齿轮 */
} control_params_t;

/* 运行状态：调用者申请一个变量，初始化后每 5ms 传进来 */
typedef struct {
    float err_f;          /* 滤波后的误差（每帧更新一次） */
    float last_err;       /* 上一帧的滤波误差，用来算微分 */
    float deriv;          /* 微分项（像素/秒），已限幅 */
    float err_i;          /* 误差积分累计（已经抗饱和处理） */
    float steer_cmd;      /* 本帧算出来的转向量，两帧之间保持 */
    float applied, transition_start;
    ring_phase_t previous_phase;
    float steer_last;     /* 上一拍转向量，丢线时用它保持 */
    float frame_dt;       /* 距离上一帧过了多久，用来把微分换算成 px/s */
    int   hold_cnt;       /* 连续丢了几帧（丢太久要放弃保持，不能一直原地转圈） */
    float speed_last;     /* 上一拍速度，用来限制变化率 */
} control_state_t;

/* 视觉给控制器的输入 */
typedef struct {
    float cam_err;        /* 横向误差（像素，正=目标偏右） */
    int   lane_status;    /* 路段分类（见 common_var.h 的 LANE_xxx） */
    int   valid;          /* 本帧误差能不能用：1 能用 / 0 不能用 */
    int   lost;           /* 是否持续丢线 */
    float ring_cap;
    ring_phase_t phase;
    float blend;
    float circle_bias; /* signed normalized steering */
    int   updated;        /* ★ 视觉是不是刚出了新的一帧（滤波/微分/丢线只在此时算） */
} control_input_t;

/* 控制器输出 */
typedef struct {
    float wheel_l;        /* 左轮速度 0~1 */
    float wheel_r;        /* 右轮速度 0~1 */
    float steer;          /* 转向量 -1~1（只用于调试/记录） */
    float speed;          /* 目标速度 0~1（只用于调试/记录） */
} control_output_t;

extern control_params_t g_control_params;
void elements_tick(ring_state_t *r, fork_state_t *y, uint32_t now, int run,
                   int fresh, const ring_frame_t *f);
void fork_apply(control_input_t *in, const fork_state_t *s, const fork_frame_t *f);
void ring_apply(control_input_t *in, const ring_state_t *s, const ring_frame_t *f);

void control_init(control_state_t *st);
control_output_t control_update(control_state_t *st,
                                const control_params_t *p,
                                const control_input_t *in,
                                float dt);

#endif /* CONTROL_H */
