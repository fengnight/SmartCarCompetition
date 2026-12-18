#ifndef RING_CTRL_H
#define RING_CTRL_H
#include <stdint.h>
typedef enum { R_IDLE, R_CONFIRM, R_TURN_IN, R_LOOP, R_EXIT, R_COOLDOWN } ring_phase_t;
typedef enum {
    R_REASON_NONE, R_REASON_DISABLED, R_REASON_NOT_RUNNING, R_REASON_NO_TRACK,
    R_REASON_OPPOSITE, R_REASON_EVIDENCE_GAP, R_REASON_NO_FRAME,
    R_REASON_NO_INNER_EDGE, R_REASON_TOTAL_TIMEOUT, R_REASON_NO_EXIT
} ring_reason_t;
typedef struct {
    int en, conf_ms, turn_ms, loop_ms, exit_ms, cool_ms, max_ms, offset_px;
    float steer, speed;
    /* 环内丢内边线时的兜底转角系数：circle_bias = side × steer × loop_k。
     * 六边形顶点压线时线一定会断，这个值决定"顶点补的那一脚"有多大。 */
    float loop_k;
} ring_params_t;
typedef struct {
    int evidence, tracked, left, right, straight;
    int corner_row;
    float corner;
    /* 近处那一行（车头前面）的左右边线，-1 = 没搜到。
     * 打角/环内贴线用它们：远端行在大转角时经常是空的。 */
    int near_left, near_right;
    /* 入口判定的失败门位（bit0~bit7），没有串口时由屏幕显示。
     * 0 = 这一帧所有门都过了（发布候选）。 */
    int dbg;
} ring_frame_t;
/* 入口候选保持帧数：一次认出后继续当作候选，约 140ms @42fps。
 * 缓解"只闪一帧、下一帧就没了"的问题。 */
#define RING_HOLD_FRAMES 10

/* 入口门：中线必须顶到多远的行才算"主线继续向前"。
 * 原来是 45，实车上入口分叉处中线经常断在 50~60 行，导致候选几乎出不来。 */
#define RING_FAR_ROW 60

/* 环内丢内边线时的兜底转角系数：circle_bias = side × rsteer × 这个系数。
 * 六边形顶点压线时线一定会断，0.45 掰不过 60°，提到 0.9。 */
#define RING_LOOP_FALLBACK_K 0.9f

/* 打角最短时间：到点前不允许"几何收尾"提前进入环内，
 * 防止刚起步就偶然看到内边线、结果转角不够冲出去。 */
#define RING_TURN_MIN_MS 150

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
    int miss;                 /* R_CONFIRM 里连续丢帧数：丢 1 帧容忍，丢 2 帧才撤销 */
    int seen;                 /* 这一相里有没有见过线（打角收尾判定用） */
    ring_reason_t reason;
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
