#include "ring_ctrl.h"
#include <string.h>

ring_params_t ring_params = {
    .en = 1, .turn_ms = 450, .turn_min_ms = 200, .entry_n = 2,
    .cool_ms = 800, .offset_px = 6, .steer = 0.75f, .speed = 0.32f,
    .assist = 0.15f, .exit_n = 4, .exit_min_ms = 1100, .exit_row = 45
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
    s->age = 0;
    s->loss = 0;
    if (phase == R_LOOP) {
        s->last_good = now;
        s->loop_frames = s->loop_fb = 0;
    }
    if (phase == R_IDLE) {
        s->polygon = s->target_x = 0;
        s->error = 0;
        s->edge_ok = 0;
    }
    ring_active = (phase != R_IDLE) ? 1 : 0;
    ring_mode = phase == R_LOOP && !s->polygon ? s->side : 0;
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

/* Three 12-pixel bands at 4-pixel row spacing. Never count extrapolated rows. */
void ring_sample(ring_frame_t *f, int distance, int left, int right)
{
    int band, i;
    if (distance <= 0 || distance > 36) return;
    band = (distance - 1) / 12;
    if (band == 2) ++f->far_rows;
    if (band < 2 && right >= 0 && left >= 0 &&
        right - left >= 3 && right - left <= 25) ++f->width_ok;
    for (i = 0; i < 2; ++i) {
        ring_edge_t *e = &f->edge[i];
        int x = i ? right : left;
        if (x >= 0) {
            e->sum[band] += x;
            ++e->count[band];
        }
        if (band == 2) {
            if (x < 0) ++e->open;
            else if (f->far_rows == 1 || (e->last >= 0 &&
                     x - e->last <= 8 && e->last - x <= 8)) ++e->continuous;
            e->last = x;
        }
    }
}

static void measure_inner(ring_state_t *s, const ring_frame_t *f)
{
    const ring_edge_t *e = &f->edge[s->side > 0];
    static const int weight[] = {5, 3, 2};
    int i, total = 0, bands = 0;
    float sum = 0;
    for (i = 0; i < 3; ++i) {
        if (!e->count[i]) continue;
        sum += weight[i] * (float)e->sum[i] / e->count[i];
        total += weight[i];
        ++bands;
    }
    s->edge_ok = f->tracked && bands >= 2 && e->count[0] > 0;
    s->error = s->edge_ok ? sum / total - 94 - s->side * ring_params.offset_px : 0;
}

static int exit_features(const ring_frame_t *f, int side)
{
    const ring_edge_t *inner = &f->edge[side > 0];
    const ring_edge_t *outer = &f->edge[side < 0];
    int mask = 0;
    if (f->far_rows == 3 && inner->open >= 2) mask |= 1;
    if (f->tracked && f->center_end_row <= ring_params.exit_row) mask |= 2;
    if (outer->continuous == 3) mask |= 4;
    if (f->width_ok >= 4) mask |= 8;
    if (f->tracked == 2 && f->cam_err >= -16 && f->cam_err <= 16) mask |= 16;
    return mask;
}

void ring_log_assist(float correction)
{
    int v = (int)((correction < 0 ? -correction : correction) * 1000 + 0.5f);
    if (ev_on && v > ev.assist_milli) ev.assist_milli = (uint16_t)v;
}

/* Only junctions override the normal line target. A stable single stripe
 * separates entry from exit so a lingering vertex cannot end the lap. */
/* Near a displaced junction even the left arm may be right of image
 * centre. Give the selected arm a minimum lead based on separation. */
static int branch_target(const fork_frame_t *v, int side)
{
    int separation = side * (v->branch_x - v->road_x);
    if (separation <= 0) return 0;
    int lead = separation / 2;
    if (lead > 18) lead = 18;
    return side * (v->branch_x - 94) < lead ? 94 + side * lead : v->branch_x;
}

static void polygon_tick(ring_state_t *s, uint32_t now, const fork_frame_t *v)
{
    const ring_params_t *p = &ring_params;
    s->target_x = 0;
    switch (s->phase) {
    case R_CONFIRM:
        if (v->hex_entry != s->side) {
            s->reason = R_REASON_EVIDENCE_GAP;
            ev.reason = (uint8_t)s->reason;
            ev_tend = now;
            enter(s, R_IDLE, now);
        } else if (++s->hits >= p->entry_n) {
            ev_live = 1;
            ev.reason = R_REASON_NONE;
            ev.t_conf = ms_clamp(now - ev_t0);
            enter(s, R_TURN_IN, now);
            s->target_x = branch_target(v, s->side);
        }
        break;
    case R_TURN_IN:
        s->target_x = branch_target(v, s->side);
        s->hits = v->clear ? s->hits+1 : 0;
        if (s->hits >= 3) enter(s, R_LOOP, now);
        else if (s->age >= (uint32_t)p->turn_ms)
            abort_ring(s, now, R_REASON_NO_TRACK);
        break;
    case R_LOOP:
        ++s->loop_frames;
        ev.frames = s->loop_frames;
        if (s->age >= (uint32_t)p->exit_min_ms && v->hex_exit == s->side) {
            s->target_x = v->road_x;
            ++s->hits;
            ev.exit_hits = (uint8_t)s->hits;
            if (s->hits >= p->exit_n) enter(s, R_EXIT, now);
        } else s->hits = 0;
        break;
    case R_EXIT:
        s->target_x = v->hex_exit == -s->side ? 0 : v->road_x;
        s->hits = v->clear ? s->hits+1 : 0;
        if (s->hits >= 3) enter(s, R_COOLDOWN, now);
        else if (s->age >= 600u) abort_ring(s, now, R_REASON_NO_TRACK);
        break;
    default: break;
    }
}

void ring_tick(ring_state_t *s, uint32_t now, int enabled, int fresh, const ring_frame_t *f)
{
    const ring_params_t *p = &ring_params;
    uint32_t elapsed = now - s->since;
    int polygon = f->tracked ? f->fork.hex_entry : 0;
    int side = polygon ? polygon : (f->tracked ? f->evidence : 0);
    s->age = elapsed;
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
    if (s->phase != R_IDLE && s->phase != R_COOLDOWN && now - s->started >= 7000u) {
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

    if (fresh && polygon && !s->polygon && !s->blocked && s->phase <= R_CONFIRM) {
        ev_begin(now, polygon, f->lane);
        s->polygon = 1;
        s->side = polygon;
        s->started = now;
        s->reason = R_REASON_NONE;
        enter(s, R_CONFIRM, now);
    }
    if (s->polygon && s->phase != R_COOLDOWN) {
        if (fresh) {
            if (!f->tracked) abort_ring(s, now, R_REASON_NO_TRACK);
            else polygon_tick(s, now, &f->fork);
        }
        return;
    }

    if (fresh && (s->phase == R_TURN_IN || s->phase == R_LOOP))
        measure_inner(s, f);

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
            if (elapsed >= 100u) {
                if (ev_on) {
                    ev.reason = R_REASON_NONE;
                    ev_live  = 1;      /* 这次真的打角了，必须单独记一条 */
                    ev.t_conf = ms_clamp(now - ev_t0);
                }
                enter(s, R_TURN_IN, now);
                measure_inner(s, f);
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
            /* A line straight ahead can still be the original approach. */
            const ring_edge_t *inner = &f->edge[s->side > 0];
            int aligned = s->edge_ok && !f->straight && inner->count[0] >= 2 &&
                          inner->count[1] >= 2 &&
                          s->side * s->error >= -4 && s->side * s->error <= 55;
            s->hits = aligned ? s->hits + 1 : 0;
        }
        if (fresh && s->hits >= 3 && elapsed >= (uint32_t)p->turn_min_ms)
            enter(s, R_LOOP, now);
        else if (elapsed >= (uint32_t)p->turn_ms)
            abort_ring(s, now, R_REASON_NO_INNER_EDGE);
        break;
    case R_LOOP:
        if (fresh) {
            int mask = exit_features(f, s->side);
            int candidate = elapsed >= (uint32_t)p->exit_min_ms &&
                            (mask & 19) == 19 && (mask & 12);
            s->hits = candidate ? s->hits + 1 : 0;
            ++s->loop_frames;
            if (!s->edge_ok) ++s->loop_fb;
            if (s->edge_ok) {
                s->last_good = now;
                s->loss = 0;
            } else ++s->loss;
            if (ev_on) {
                int error = (int)(s->error < 0 ? -s->error : s->error);
                ev.frames = s->loop_frames;
                ev.fallback = s->loop_fb;
                if (error > ev.err_max) ev.err_max = (uint16_t)error;
                if (s->loss > ev.longest) ev.longest = (uint16_t)s->loss;
                ev.exit_mask = (uint8_t)mask;
                if (s->hits > ev.exit_hits) ev.exit_hits = (uint8_t)s->hits;
            }
            if (s->hits >= p->exit_n) {
                enter(s, R_EXIT, now);
                break;
            }
        }
        if (now - s->last_good >= 400u && !s->hits)
            abort_ring(s, now, R_REASON_NOT_RING);
        else if (now - s->started >= 5500u)
            abort_ring(s, now, R_REASON_NO_EXIT);
        break;
    case R_EXIT:
        if (elapsed >= RING_EXIT_MS && fresh && f->tracked)
            enter(s, R_COOLDOWN, now);
        else if (elapsed >= 600u)
            abort_ring(s, now, R_REASON_NO_TRACK);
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
