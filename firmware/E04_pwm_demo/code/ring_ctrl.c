#include "ring_ctrl.h"
#include <string.h>

ring_params_t ring_params = {
    .en = 1, .conf_ms = 100, .turn_ms = 400, .loop_ms = 1100,
    .exit_ms = 300, .cool_ms = 800, .max_ms = 7000, .offset_px = 6,
    .steer = 0.75f, .speed = 0.32f,
    .loop_k = RING_LOOP_FALLBACK_K, .exit_k = RING_EXIT_K,
    /* v7 默认值 = 老行为：单帧就能当候选、环内不额外补角。
     * 先在屏幕上把数据看出来，再决定要不要动这两个。 */
    .entry_n = 1, .apex_ms = 0, .apex_k = 0.0f,
    /* v8：打角收手判据（默认即新行为，因为它治的正是实车那个 150ms 卡死） */
    .turn_min_ms = RING_TURN_MIN_MS, .done_px = 45.0f,
    /* v9：入口门可调（默认值 = 老行为，看 NM 行再决定放宽哪一位）+ 假环判定 */
    .err_max = RING_ERR_MAX, .far_row = RING_FAR_ROW,
    .notring_pct = 75, .notring_ms = 600,
    /* v10：出环改成视觉判据（内边线远端消失 + 主线重新顶到远端） */
    .exit_vision = 1, .exit_n = 4, .exit_min_ms = 1100, .exit_row = 45,
    /* v11：环内纯视觉（线断了靠"保持上一次转角"，不再给固定开环角）
     * v12：断线时再留一个 60% 的最低同向偏置，别让 hold 衰减到 0 被拉直 */
    .loop_mode = 1, .blind_floor = 60,
};
ring_frame_t ring_frame;
volatile int ring_mode;
volatile int ring_active;

/* ============================================================
 * 环岛检测日志（屏幕"环岛"层）
 * ------------------------------------------------------------
 * ev_* 是"正在累计、还没落盘"的那一条；一次检测结束（回 IDLE）才写进
 * ring_log[]。同一个环岛口反复确认失败只算一条（GAP 之内的重试合并），
 * 这样一趟跑几个环岛就能留下几条，不会被确认失败刷屏。
 * ============================================================ */
#define RING_LOG_GAP_MS 1500u   /* 超过这么久没有新尝试，就算另一次检测 */

ring_event_t ring_log[RING_LOG_N];
int ring_log_n;
int ring_log_total;

/* 入口近似命中统计（v9）：见 ring_ctrl.h 的说明 */
uint16_t ring_nm_total;
uint16_t ring_nm_bit[8];

void ring_note_gates(int dbg)
{
    int i, n = 0;

    dbg &= 0xFF;
    if (!dbg) return;
    /* 单侧弧没看出来(bit6) 或主线没延续(bit7)：这根本不像环岛，不算近似命中，
     * 否则直道上每帧都会记一笔（直道本来就看不出弧）。 */
    if (dbg & (R_GATE_ARC | R_GATE_STEM)) return;
    for (i = 0; i < 8; i++) if (dbg & (1 << i)) ++n;
    if (n > 2) return;                 /* 差 3 道以上就不叫"差一点"了 */

    if (ring_nm_total < 0xFFFFu) ++ring_nm_total;
    for (i = 0; i < 8; i++)
        if ((dbg & (1 << i)) && ring_nm_bit[i] < 0xFFFFu) ++ring_nm_bit[i];
}

static ring_event_t ev;         /* 正在累计的一次检测 */
static int      ev_on;          /* 1 = 正在累计 */
static int      ev_live;        /* 1 = 已经过了 TURN_IN（这种一定单独记一条） */
static uint32_t ev_t0;          /* 第一次候选的时刻 */
static uint32_t ev_tend;        /* 上一次尝试结束的时刻 */
static uint32_t ring_run_t0;    /* 本趟起跑时刻：t_start 相对它算，多个环岛能排顺序 */

static uint16_t ms_clamp(uint32_t v)
{
    return (uint16_t)(v > 0xFFFFu ? 0xFFFFu : v);
}

static void ev_clear(void)
{
    memset(&ev, 0, sizeof(ev));
    ev_t0 = ev_tend = 0;
    ev_on = 0;
    ev_live = 0;
}

void ring_log_reset(uint32_t now)
{
    int i;

    ring_log_n = 0;
    ring_log_total = 0;
    ring_run_t0 = now;
    ring_nm_total = 0;
    for (i = 0; i < 8; i++) ring_nm_bit[i] = 0;
    ev_clear();
}

/* 把正在累计的这次检测写进日志（满了挤掉最旧的一条） */
static void ev_close(uint32_t now)
{
    int i;

    if (!ev_on) return;

    ev.t_total = ms_clamp(now - ev_t0);
    if (ring_log_n >= RING_LOG_N) {
        for (i = 1; i < RING_LOG_N; i++) ring_log[i - 1] = ring_log[i];
        --ring_log_n;
    }
    ring_log[ring_log_n++] = ev;
    ++ring_log_total;
    ev_clear();
}

/* 新一次尝试开始。距上次结束太久 → 先把上一条结掉（不同环岛口算两条） */
static void ev_begin(uint32_t now, int side, int lane)
{
    if (ev_on && !ev_live && (now - ev_tend) > RING_LOG_GAP_MS) ev_close(ev_tend);
    if (!ev_on) {
        ev_clear();
        ev_on   = 1;
        ev_t0   = now;
        ev_tend = now;
        ev.ev_frames = 1;       /* 触发这一帧本身也算一帧候选 */
        /* 误触发最需要这一条：触发那一刻车在什么路段（LANE_xxx） */
        ev.lane = (uint8_t)(lane < 0 ? 0 : lane > 255 ? 255 : lane);
        ev.t_start = ms_clamp(now - ring_run_t0);
    }
    ev.side = (int8_t)(side < 0 ? -1 : side > 0 ? 1 : 0);
}

static void enter(ring_state_t *s, ring_phase_t phase, uint32_t now)
{
    uint32_t dur = now - s->since;

    /* M0：记下"上一相实际待了多久"。屏幕上的 T/X/Y 就是这三个数：
     * 老代码里 T 一直是 150~200 —— 这就是"打角打不动"的直接证据。 */
    if (s->phase == R_TURN_IN && dur <= 0xFFFFu) s->turn_seen = (uint16_t)dur;
    if (s->phase == R_LOOP    && dur <= 0xFFFFu) s->loop_seen = (uint16_t)dur;

    if (ev_on) {
        if (s->phase == R_TURN_IN) ev.t_turn = ms_clamp(dur);
        if (s->phase == R_LOOP)    ev.t_loop = ms_clamp(dur);
        if (s->phase == R_EXIT)    ev.t_exit = ms_clamp(dur);
        if ((int)phase > (int)ev.max_phase) ev.max_phase = (uint8_t)phase;
    }

    s->phase = phase;
    s->since = now;
    s->hits = 0;
    s->miss = 0;
    s->seen = 0;
    if (phase == R_LOOP) {          /* 进环内：假环判定的计数从头开始 */
        s->loop_frames = 0;
        s->loop_fb = 0;
    }
    ring_active = (phase != R_IDLE) ? 1 : 0;
    ring_mode = phase == R_LOOP ? s->side : 0;
    if (phase == R_IDLE) s->side = 0;
}

static void abort_ring(ring_state_t *s, uint32_t now, ring_reason_t reason)
{
    ++s->faults;
    s->reason = reason;
    s->last_reason = reason;    /* M0：撤销原因也留下来给屏幕看 */
    s->blocked = 1;             /* require clear evidence before rearming */
    enter(s, R_IDLE, now);
    if (ev_on) {                /* 撤销就是这次检测的结局，单独记一条 */
        ev.reason = (uint8_t)reason;
        ev_tend = now;
        ev_close(now);
    }
}

void ring_tick(ring_state_t *s, uint32_t now, int enabled, int fresh, const ring_frame_t *f)
{
    const ring_params_t *p = &ring_params;
    uint32_t elapsed = now - s->since;
    int side = f->tracked ? f->evidence : 0;
    /* 环内/出环判定用远端那一行：内边线在远端消失才算到出口。
     * （v8 起打角相不再看"近处有没有边线"，只认 cam_err 有没有被甩过去） */
    int far_edge = s->side < 0 ? f->left : f->right;
    if (!enabled || !p->en) {
        if (ev_on) {            /* 跑着跑着被停车：把这一条也记下来 */
            ev_tend = now;
            ev_close(now);
        }
        if (!p->en) s->reason = R_REASON_DISABLED;
        else if (s->reason == R_REASON_NONE) s->reason = R_REASON_NOT_RUNNING;
        enter(s, R_IDLE, now);
        s->blocked = 0;
        return;
    }
    if (s->phase != R_IDLE && now - s->started >= (uint32_t)p->max_ms) {
        abort_ring(s, now, R_REASON_TOTAL_TIMEOUT);
        return;
    }
    if (s->phase == R_CONFIRM && now - s->last_frame >= 150u) {
        s->reason = R_REASON_NO_FRAME;
        s->last_reason = R_REASON_NO_FRAME;
        if (ev_on) {
            ev.reason = (uint8_t)R_REASON_NO_FRAME;
            ev_tend = now;
        }
        enter(s, R_IDLE, now);
        return;
    }
    if (s->phase >= R_TURN_IN && s->phase <= R_EXIT && now - s->last_frame >= 150u) {
        abort_ring(s, now, R_REASON_NO_FRAME);
        return;
    }
    if (fresh) s->last_frame = now;

    /* 这一次检测的统计：候选帧数 / 出现过的失败门位 / 连续过门帧数 */
    if (ev_on && fresh) {
        if (side && ev.ev_frames < 0xFFFFu) ++ev.ev_frames;
        if (f->dbg) ev.gates |= (uint8_t)f->dbg;
        if (f->gate_pass > (int)ev.pass_max) ev.pass_max = (uint8_t)f->gate_pass;
    }
    /* 本趟见过的最长"连续过门"帧数：判断 rentryn 能设多大而不误伤真环岛 */
    if (fresh && f->gate_pass > (int)s->pass_max) s->pass_max = (uint8_t)f->gate_pass;

    /* 环内第一个顶点的诊断：贴住内边线的帧 vs 走"丢线兜底"的帧。
     * 顶点转不过去时，B（兜底帧数）会明显变大，EM（最大偏差）也会拉高。
     * 这两个计数同时也是 v9 假环判定的输入（state 里的 loop_frames/loop_fb）。 */
    if (fresh && s->phase == R_LOOP) {
        int x = s->side < 0 ? f->near_left : f->near_right;
        int on_line;

        if (x < 0) x = s->side < 0 ? f->left : f->right;
        on_line = (f->tracked && x >= 0 && !f->straight);
        if (s->loop_frames < 0xFFFFu) ++s->loop_frames;
        if (!on_line) {
            if (s->loop_fb < 0xFFFFu) ++s->loop_fb;
            if (ev_on && ev.fallback < 0xFFFFu) ++ev.fallback;
        } else if (ev_on) {
            int e = x - 94 - s->side * ring_params.offset_px;
            if (e < 0) e = -e;
            if ((unsigned)e > ev.err_max) ev.err_max = (uint16_t)e;
        }
    }

    /* ring_apply 的顶点补角要知道"环内待了多久" */
    s->loop_age = (s->phase == R_LOOP) ? ms_clamp(now - s->since) : 0;

    /* 只到确认就失败的检测：车停在原地不再出候选，也得落一条（否则屏幕上什么都看不到） */
    if (ev_on && !ev_live && s->phase == R_IDLE && (now - ev_tend) > RING_LOG_GAP_MS) {
        ev_close(ev_tend);
    }

    switch (s->phase) {
    case R_IDLE:
        if (!fresh) break;
        if (s->blocked) {
            if (!side && f->tracked && elapsed >= (uint32_t)p->cool_ms) s->blocked = 0;
        } else if (side) {
            ev_begin(now, side, f->lane);
            s->side = side;
            s->started = now;
            enter(s, R_CONFIRM, now);
            s->hits = 1;
            s->reason = R_REASON_NONE;
        }
        break;
    case R_CONFIRM:
        if (!fresh) break;
        if (side == s->side) {
            s->miss = 0;
            ++s->hits;
            if (elapsed >= (uint32_t)p->conf_ms) {
                if (ev_on) {
                    ev_live  = 1;      /* 这次真的打角了，必须单独记一条 */
                    ev.t_conf = ms_clamp(now - ev_t0);
                }
                enter(s, R_TURN_IN, now);
            }
        } else if (s->miss < 2) {
            /* 允许丢 1 帧再确认：入口处车头一晃、光斑一闪、阈值临界都会让
             * 候选闪断一帧。以前一掉帧就整段作废（reason=5 证据中断），
             * 实车上几乎永远凑不够连续帧，所以进不了环。
             * 计时不补贴：since 保持原值，确认时间照常累计。 */
            ++s->miss;
        } else {
            ring_reason_t why = !f->tracked ? R_REASON_NO_TRACK :
                                side ? R_REASON_OPPOSITE : R_REASON_EVIDENCE_GAP;
            s->reason = why;
            s->last_reason = why;      /* M0：不再被下一次确认入口清成 NONE */
            ++s->conf_fail;
            if (ev_on) {
                ++ev.conf_fail;
                ev.reason = (uint8_t)why;
                ev_tend = now;
            }
            enter(s, R_IDLE, now);
        }
        break;
    case R_TURN_IN:
        if (fresh) {
            if (f->tracked) s->seen = 1;   /* 这一相里到底有没有看见过线 */
            /* v8：收手看"打角有没有把主线甩到另一侧"，不再看"近处有没有边线"。
             * 老判据 (edge>=0 && !straight) 在环岛入口恒成立（near_left/right 本来
             * 就是外线、straight 在入口也不成立），于是打角永远卡在最短时间 150ms，
             * 车头只偏十几度就"收手"，然后被 PD 拉直开过去 —— 实车 277/278 帧
             * 的 T=150 就是这么来的。
             * 左环打左角时主线在画面里往右跑(cam_err 变正)，右环相反。 */
            int done = 0;
            if (f->tracked) {
                done = (s->side < 0) ? (f->cam_err >  ring_params.done_px)
                                     : (f->cam_err < -ring_params.done_px);
            }
            if (done) ++s->hits;
            else s->hits = 0;
        }
        /* 连续 2 帧"已经转过去"且到了最短时间 → 提前进环；
         * 否则最多打到 rturn —— 这时不能再靠"近处有边线"提前收手。 */
        if (s->hits >= 2 && elapsed >= (uint32_t)p->turn_min_ms) {
            enter(s, R_LOOP, now);
        } else if (elapsed >= (uint32_t)p->turn_ms) {
            /* 到了上限：这一相里见过线也认，别因为末尾丢两帧就判失败
             * （reason 7 撤销后 PD 立刻抢方向，车就来回甩）。 */
            if (s->seen) enter(s, R_LOOP, now);
            else abort_ring(s, now, R_REASON_NO_INNER_EDGE);
        }
        break;
    case R_LOOP:
        /* v9 假环判定：环内几乎一直在走"丢线兜底"（开环硬掰），说明根本
         * 没进环 —— 实车 18s 那次误识别，环内 55 帧里 54 帧都在兜底。
         * 真环岛会稳定看到内边线（那趟 49 帧里 23 帧兜底 ≈ 47%）。
         * 只在进环内 notring_ms 之后才判，避免第一个顶点丢线被误杀。 */
        if (p->notring_pct > 0 && s->loop_frames >= 8 &&
            elapsed >= (uint32_t)p->notring_ms &&
            (uint32_t)s->loop_fb * 100u >=
                (uint32_t)p->notring_pct * (uint32_t)s->loop_frames) {
            abort_ring(s, now, R_REASON_NOT_RING);
            break;
        }
        if (elapsed >= (uint32_t)p->loop_ms + 1500u) {
            /* v10：视觉出环一直没认出来，不要硬撤 —— 记下原因（屏幕 RS9）、
             * 照常走 EXIT/COOLDOWN 收场，别让 PD 在环中间突然接手。 */
            s->reason = R_REASON_NO_EXIT;
            s->last_reason = R_REASON_NO_EXIT;
            if (ev_on) ev.reason = (uint8_t)R_REASON_NO_EXIT;
            enter(s, R_EXIT, now);
        } else if (fresh && elapsed >= (uint32_t)(p->exit_vision ? p->exit_min_ms : p->loop_ms)) {
            int out;
            if (p->exit_vision) {
                /* v10 视觉出环：内边线在远端消失，**同时**主线重新顶到远端。
                 * 老判据只看"内边线消失"，而六边形顶点压线时远端那一行本来就空，
                 * 于是每次都变成"到了 rloop 就出环"（实车 X 恒等于 rloop+80）。
                 * 环内中线是短的（center_end_row 大），出环后路重新打开才变小，
                 * 所以"中线长 + 内边线没了"才是真的出去了。
                 * straight 作为兜底，但只允许在过了老 floor(loop_ms) 之后用，
                 * 免得刚进环内、路线偶尔被判成长直道时提前出环。 */
                out = (f->tracked && far_edge < 0 && f->corner_row <= p->exit_row) ||
                      (f->straight && elapsed >= (uint32_t)p->loop_ms);
            } else {
                /* 老的（v9 及以前）：到 loop_ms 之后等"内边线消失/直道"3 帧 */
                out = (f->tracked && (far_edge < 0 || f->straight));
            }
            if (out) ++s->hits;
            else s->hits = 0;
            if (s->hits >= (p->exit_vision ? p->exit_n : 3))
                enter(s, R_EXIT, now);
        }
        break;
    case R_EXIT:
        if (elapsed >= (uint32_t)p->exit_ms) enter(s, R_COOLDOWN, now);
        break;
    case R_COOLDOWN:
        if (elapsed >= (uint32_t)p->cool_ms) {
            enter(s, R_IDLE, now);
            if (ev_on) {            /* 一整段走完：落一条"完整环岛"记录 */
                ev_tend = now;
                ev_close(now);
            }
        }
        break;
    }

    if (ev_on && s->hits > (int)ev.hits) {
        ev.hits = (uint8_t)(s->hits > 255 ? 255 : s->hits);
    }
}
