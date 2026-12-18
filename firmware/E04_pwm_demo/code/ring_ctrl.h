#ifndef RING_CTRL_H
#define RING_CTRL_H
#include <stdint.h>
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
    int en, conf_ms, turn_ms, loop_ms, exit_ms, cool_ms, max_ms, offset_px;
    float steer, speed;
    /* 环内丢内边线时的兜底转角系数：circle_bias = side × steer × loop_k。
     * 六边形顶点压线时线一定会断，这个值决定"顶点补的那一脚"有多大。 */
    float loop_k;
    /* 出环方向修正系数（可正可负，负 = 与绕环方向相反，往外掰）：
     * circle_bias = side × steer × exit_k。0 = 撒手不管（老行为）。 */
    float exit_k;

    /* ---- v7：入口抗误触发 / 环内第一个顶点 ---- */
    /* 需要连续几帧"8 道门全过"才发布候选。1 = 老行为（单帧就算）。
     * 别的道上误触发环岛，基本都是某一帧几何凑巧全过；要求 2~3 帧连续
     * 能把这种单帧毛刺直接滤掉。真环岛入口的几何会持续多少帧，看屏幕
     * 环岛层的 P（连续过门帧数）就知道了。 */
    int   entry_n;
    /* 环内前 apex_ms 毫秒额外补一脚同向方向（bias = side × steer × apex_k）。
     * 0 = 关。第一个顶点"转不过去"时先动它，不动全局 kp/diff。 */
    int   apex_ms;
    float apex_k;

    /* ---- v8：打角收手判据（治"打角永远只有 150ms、一点都不转"）---- */
    /* 最短打角时间(ms)。原来写死 150，实车每次都是 150 就收手。 */
    int   turn_min_ms;
    /* 收手门槛(px)：打角方向必须把主线甩到另一侧、且 cam_err 越过这个量才算
     * "车头真的转过去了"。左环要 cam_err > +done_px，右环 < -done_px。
     * 0 = 只要越界过 0 就算（最松）。 */
    float done_px;

    /* ---- v9：入口门可调 + 假环判定 ---- */
    /* 入口门 bit5：|avr_err| 超过它就判"车没摆正"。原来是写死的 6，
     * 实车上环岛入口几乎每帧都亮这一位 → 候选出不来。 */
    float err_max;
    /* 入口门 bit4：center_end_row 大于等于它就判"中线没顶到远端"。
     * 原来写死 RING_FAR_ROW=60；数值越大越宽松（允许中线更早断）。 */
    int   far_row;
    /* 假环判定：进环内 rnotring_ms 之后开始统计，若"丢线兜底帧"占比 >=
     * rnotring_pct %，就判"根本没进环"（R_REASON_NOT_RING）直接撤销。
     * 0 = 关掉这条判定。 */
    int   notring_pct;
    int   notring_ms;

    /* ---- v10：出环判定改成视觉（不再靠"到 loop_ms 就出环"）----
     * 视觉条件：内边线在远端消失 **且** 主线重新顶到远端（环内中线是短的，
     * 出环后路重新打开）；顶点丢线时中线也短，所以顶点不会误判。
     *   exit_vision: 1 = 视觉判据（推荐）  0 = 老的时间/远端消失判据
     *   exit_n     : 上面条件要连续满足几帧
     *   exit_min_ms: 进环内之后多久才允许用视觉判据（防刚进环就误判）
     *   exit_row   : "主线重新顶到远端"的行号门槛（center_end_row <= 它）
     */
    int   exit_vision;
    int   exit_n;
    int   exit_min_ms;
    int   exit_row;

    /* ---- v11：环内方向盘怎么来 ----
     * 1 = 纯视觉（推荐）：看得见内边线 → 用内边线误差走 PD；
     *     看不见 → 把这一帧标成"看不见"，让 control 保持上一次转角并
     *     按 lost_hold 衰减（连续、有反馈）。
     * 0 = 老办法：看不见就打一脚固定开环角 side×rsteer×rloopk。
     *     固定角对付不了六边形顶点那种"变半径"，实车一直卡在这里。 */
    int   loop_mode;
    /* v12：纯视觉模式下断线时的"最小同向偏置"百分比(0~100)。
     * control 的丢线保持会按 lost_hold 一路衰减到 0；实车 X=2640 那次就是
     * 断线太久被拉直、冲出去了。留一个底：断线时至少还压着
     * side×rsteer×rloopk×blind_floor% 的同向偏置。
     * 0 = 完全交给"保持上一次转角"（衰减到 0 也不补）。 */
    int   blind_floor;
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

/* 入口门：中线必须顶到多远的行才算"主线继续向前"。
 * 原来是 45，实车上入口分叉处中线经常断在 50~60 行，导致候选几乎出不来。
 * 现在运行期用 ring_params.far_row（屏幕参数 rfar），这里只当默认值。 */
#define RING_FAR_ROW 60
/* 入口门 bit5 的默认值（运行期用 ring_params.err_max，屏幕参数 rerr） */
#define RING_ERR_MAX 6.0f

/* 环内丢内边线时的兜底转角系数：circle_bias = side × rsteer × 这个系数。
 * 六边形顶点压线时线一定会断，0.45 掰不过 60°，提到 0.9。 */
#define RING_LOOP_FALLBACK_K 0.9f

/* 出环默认方向修正：负号 = 与绕环方向相反（往出口那边掰） */
#define RING_EXIT_K (-0.6f)

/* 打角最短时间（默认值；运行期用 ring_params.turn_min_ms，屏幕上叫 rtmin）：
 * 到点前不允许"几何收尾"提前进入环内，
 * 防止刚起步就偶然看到内边线、结果转角不够冲出去。
 * 原来写死 150，实车上每次都卡在 150 就收手 → 车头只偏十几度，进不去。 */
#define RING_TURN_MIN_MS 250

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
    /* ---- M0 诊断：失败原因不再被下一次确认冲掉 ----
     * 以前 reason 只在失败那个 5ms tick 里存在，屏幕 24ms 才采一次，基本采不到，
     * 于是屏幕上永远 RS0。last_reason 是"进过 CONFIRM 之后就没被清掉"的那份。 */
    ring_reason_t last_reason; /* 本趟最后一次失败/撤销原因（sticky） */
    uint16_t conf_fail;       /* 本趟确认阶段失败累计 */
    uint16_t turn_seen;       /* 上一次 TURN_IN 实际打了多少 ms（原来只能靠猜） */
    uint16_t loop_seen;       /* 上一次 LOOP 实际待了多少 ms */
    uint8_t  pass_max;        /* 本趟见到过的"连续过门帧数"最大值（P） */
    uint16_t loop_age;        /* 环内已经待了多久（ring_apply 补角用） */
    uint16_t loop_frames;     /* 环内已统计的帧数（分母） */
    uint16_t loop_fb;         /* 其中走"丢线兜底"的帧数（分子，假环判定用） */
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
