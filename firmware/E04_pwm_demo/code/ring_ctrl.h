#ifndef RING_CTRL_H
#define RING_CTRL_H
#include <stdint.h>
#include "fork_ctrl.h"
typedef enum { R_IDLE, R_CONFIRM, R_TURN_IN, R_LOOP, R_EXIT, R_COOLDOWN } ring_phase_t;
typedef enum {
    R_REASON_NONE, R_REASON_DISABLED, R_REASON_NOT_RUNNING, R_REASON_NO_TRACK,
    R_REASON_OPPOSITE, R_REASON_EVIDENCE_GAP, R_REASON_NO_FRAME,
    R_REASON_NO_INNER_EDGE, R_REASON_TOTAL_TIMEOUT, R_REASON_NO_EXIT,
    /* v9：进了环内却几乎一直靠"丢线兜底"在开环打角 —— 说明根本没进环，
     * 是别的道上误识别出来的假环（实车 18s 那次：环内 55 帧里 54 帧在兜底）。 */
    R_REASON_NOT_RING
} ring_reason_t;
typedef struct {
    int en, turn_ms, cool_ms, offset_px, entry_n, turn_min_ms;
    int exit_n, exit_min_ms, exit_row;
    float steer, speed, assist;
} ring_params_t;

typedef struct {
    int sum[3], count[3], open, continuous, last;
} ring_edge_t;
typedef struct {
    fork_frame_t fork;
    int evidence, tracked, straight, center_end_row;
    ring_edge_t edge[2]; /* left, right */
    int width_ok, far_rows;
    /* 入口判定的失败门位（bit0~bit7），没有串口时由屏幕显示。
     * 0 = 这一帧所有门都过了（发布候选）。 */
    int dbg;
    /* ---- v7 诊断 ---- */
    /* 这一帧是"连续第几次 8 道门全过"（0 = 这一帧没过）。
     * 判断 rentryn 该设多少、以及是不是单帧毛刺误触发，全靠它。 */
    int gate_pass;
    /* 这一帧的横向误差（>0 = 中线往右偏）和路段分类：日志里回看用 */
    float cam_err;
    int lane;
} ring_frame_t;
/* 入口候选保持帧数：一次认出后继续当作候选，约 140ms @42fps。
 * 缓解"只闪一帧、下一帧就没了"的问题。 */
#define RING_HOLD_FRAMES 10

/* ============================================================
 * 环岛检测日志（屏幕"环岛"那一层用）
 * ------------------------------------------------------------
 * 一趟里可能过好几个环岛，所以按"每次检测"单独记一条，环形缓冲保留最近
 * RING_LOG_N 条。没有串口时，这是唯一能回看"刚才那一次走到哪一相、卡在
 * 哪道门、打角到底打了多久"的地方。
 * 记一条的时机：相位回到 IDLE 时。同一个环岛口反复确认失败会合并成一条
 * （靠 RING_LOG_GAP_MS 判定是不是同一个地方），否则 8 个格子一下就被刷满。
 * ============================================================ */
#define RING_LOG_N 8

typedef struct {
    int8_t   side;       /* -1 = 左环 / +1 = 右环 */
    uint8_t  max_phase;  /* 这次检测到达过的最高相位（1..5，5 = 走完整段） */
    uint8_t  reason;     /* 结束/失败原因码（ring_reason_t） */
    uint8_t  conf_fail;  /* 这次检测里确认阶段失败了几次 */
    uint8_t  gates;      /* 这次检测期间没过的门位（按位或，定义见 R_GATE_xxx） */
    uint8_t  hits;       /* 打角/环内最大命中数 */
    uint16_t ev_frames;  /* 候选帧数（含锁存帧，对应老屏的 E） */
    uint16_t t_conf;     /* 第一次候选 → 确认完成（进 TURN_IN）ms，0 = 没进 */
    uint16_t t_turn;     /* TURN_IN 实际时长 ms（这个才是"打角打了多久"） */
    uint16_t t_loop;     /* LOOP 实际时长 ms */
    uint16_t t_exit;     /* EXIT 实际时长 ms */
    uint16_t t_total;    /* 整次检测的时长 ms */

    /* ---- v7 诊断（专门用来抓"误触发"和"环内第一个顶点"） ---- */
    uint8_t  pass_max;   /* 这次检测里"连续过门帧数"的最大值（P） */
    uint8_t  lane;       /* 触发那一帧的路段分类 LANE_xxx（LS）：误触发最有用 */
    uint16_t t_start;    /* 从起跑算起第几 ms 认到的：用来对上是哪一个环岛 */
    uint16_t fallback;   /* 环内走"丢线兜底"的帧数（B）：第一个顶点转不过去时这里会很大 */
    uint16_t err_max;    /* 环内跟内边线的最大偏差 px（EM） */
    uint16_t frames, longest, assist_milli;
    uint8_t exit_mask, exit_hits;
} ring_event_t;

extern ring_event_t ring_log[RING_LOG_N];
extern int ring_log_n;       /* 已记录条数（≤ RING_LOG_N，最新的在最后） */
extern int ring_log_total;   /* 本趟一共检测到多少次（含被挤掉的） */
/* 起跑时清空（app_set_enable 里调用），now 用来把各条记录的时间换算成
 * "从起跑算起第几 ms"，这样多个环岛能按出现顺序对上位置。 */
void ring_log_reset(uint32_t now);

/* ---------------- 入口"近似命中"统计（v9） ----------------
 * 症状：某个环岛**连候选都没出**，屏幕环岛层里自然一条记录都没有，什么也看不到。
 * 所以每帧单独记一笔：只要"看出单侧弧(bit6 过) + 主线延续(bit7 过)"，却还有
 * 1~2 道门没过，就算一次近似命中，并记下是哪几道门挡的。
 * 屏幕汇总页的 NM 行就是它：先看挡路最多的是哪一位，再去调对应的参数。 */
extern uint16_t ring_nm_total;      /* 近似命中帧数 */
extern uint16_t ring_nm_bit[8];     /* 各门"当凶手"的次数，下标 = bit 号 */
void ring_note_gates(int dbg);      /* camera.c 每帧调，传这一帧的原始门位 */

#define RING_FAR_ROW 60
#define RING_ERR_MAX 6.0f
#define RING_EXIT_MS 200u
void ring_sample(ring_frame_t *f, int distance, int left, int right);
void ring_log_assist(float correction);

/* 入口门位：bit0..bit7 分别对应下面 8 道判定，1 = 这道门没过。
 * 没有串口时用屏幕显示，用来判断到底卡在哪一道。 */
#define R_GATE_DISABLED 0x01   /* ring_en = 0，环岛功能关了 */
#define R_GATE_CROSS    0x02   /* 被判成十字 */
#define R_GATE_FEW      0x04   /* 中线点不足 3 个 */
#define R_GATE_ZCURVE   0x08   /* 被判成 Z 弯 */
#define R_GATE_FAR      0x10   /* 中线没顶到远端（center_end_row >= 45） */
#define R_GATE_ERR      0x20   /* 车没摆正（|avr_err| >= 6） */
#define R_GATE_ARC      0x40   /* 左右射线没看出单侧弧 */
#define R_GATE_STEM     0x80   /* 看出弧了，但主线不往前延续 */

typedef struct {
    ring_phase_t phase;
    int side, hits, blocked;
    int polygon, target_x;
    int miss;                 /* R_CONFIRM 里连续丢帧数：丢 1 帧容忍，丢 2 帧才撤销 */
    int edge_ok, loss;
    float error;
    uint32_t age, last_good;
    ring_reason_t reason;
    /* ---- M0 诊断：失败原因不再被下一次确认冲掉 ----
     * 以前 reason 只在失败那个 5ms tick 里存在，屏幕 24ms 才采一次，基本采不到，
     * 于是屏幕上永远 RS0。last_reason 是"进过 CONFIRM 之后就没被清掉"的那份。 */
    ring_reason_t last_reason; /* 本趟最后一次失败/撤销原因（sticky） */
    uint16_t conf_fail;       /* 本趟确认阶段失败累计 */
    uint16_t turn_seen;       /* 上一次 TURN_IN 实际打了多少 ms（原来只能靠猜） */
    uint16_t loop_seen;       /* 上一次 LOOP 实际待了多少 ms */
    uint8_t  pass_max;        /* 本趟见到过的"连续过门帧数"最大值（P） */
    uint16_t loop_frames, loop_fb; /* v13 @RING ST */
    uint32_t started, since, last_frame, faults;
} ring_state_t;
extern ring_params_t ring_params;
extern ring_frame_t ring_frame;
extern volatile int ring_mode;
/* 相位是否非空闲：camera.c 用它决定要不要记入口门位（避免普通直道的
 * 失败把 8 位全点亮，那样屏幕上的 G 就没法读了）。 */
extern volatile int ring_active;
void ring_tick(ring_state_t *s, uint32_t now, int enabled, int fresh, const ring_frame_t *f);
#endif
