#ifndef CONTROL_H
#define CONTROL_H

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
 * ============================================================ */

typedef struct {
    /* ---------- 转向 PD ---------- */
    float steer_kp;       /* 比例：误差每 1 像素，给多少转向量（建议 0.010~0.030） */    float steer_ki;       /* 积分：消除直道上"总是偏一点"的稳态误差（默认 0，先试 0.0002） */
    float steer_kd;       /* 微分：误差变化太快时往回拉，抑制画龙（0.0005~0.002） */
    float err_lpf;        /* 误差低通 0~1，越大越相信新值（0.3 平滑 / 1.0 不滤波） */
    float err_limit;      /* 误差限幅（像素），防止一帧看错就猛打方向 */
    float steer_max;      /* 转向量上限 0~1 */

    /* ---------- 丢线保护 ---------- */
    float lost_hold;      /* 丢线时保留上一次转向的比例（0.3~0.9） */

    /* ---------- 差速混控 ---------- */
    float diff_gain;      /* 差速强度：steer=1 时左右轮速度差（0.6~1.0） */

    /* ---------- 速度 ---------- */
    float base_speed;     /* 最高速度 0~1（同时是直道速度） */
    float speed_turn;     /* 弯道目标速度 */
    float speed_short;    /* 短线/未知路段速度 */
    float speed_err_gain; /* 误差越大越慢：|err|=100px 时降多少 */
    float min_speed;      /* 最低速度 */
    float speed_slew;     /* 速度变化率限制（每秒），保护电机和齿轮 */
} control_params_t;

/* 运行状态：调用者申请一个变量，初始化后每 5ms 传进来 */
typedef struct {
    float err_f;          /* 滤波后的误差 */
    float last_err;       /* 上一拍误差，用来算微分 */    float err_i;          /* 误差积分累计（已经抗饱和处理） */
    float steer_last;     /* 上一拍转向量，丢线时用它保持 */
    float speed_last;     /* 上一拍速度，用来限制变化率 */
} control_state_t;

/* 视觉给控制器的输入 */
typedef struct {
    float cam_err;        /* 横向误差（像素，正=目标偏右） */
    int   lane_status;    /* 路段分类（见 common_var.h 的 LANE_xxx） */
    int   valid;          /* 本帧误差能不能用：1 能用 / 0 不能用 */
    int   lost;           /* 是否持续丢线 */
} control_input_t;

/* 控制器输出 */
typedef struct {
    float wheel_l;        /* 左轮速度 0~1 */
    float wheel_r;        /* 右轮速度 0~1 */
    float steer;          /* 转向量 -1~1（只用于调试/记录） */
    float speed;          /* 目标速度 0~1（只用于调试/记录） */
} control_output_t;

extern control_params_t g_control_params;

void control_init(control_state_t *st);
control_output_t control_update(control_state_t *st,
                                const control_params_t *p,
                                const control_input_t *in,
                                float dt);

#endif /* CONTROL_H */
