#include "ring_ctrl.h"

ring_params_t ring_params = {1,100,400,1100,300,800,7000,6,0.75f,0.32f,RING_LOOP_FALLBACK_K};
ring_frame_t ring_frame;
volatile int ring_mode;
volatile int ring_active;

static void enter(ring_state_t *s, ring_phase_t phase, uint32_t now)
{
    s->phase = phase;
    s->since = now;
    s->hits = 0;
    s->miss = 0;
    s->seen = 0;
    ring_active = (phase != R_IDLE) ? 1 : 0;
    ring_mode = phase == R_LOOP ? s->side : 0;
    if (phase == R_IDLE) s->side = 0;
}

static void abort_ring(ring_state_t *s, uint32_t now, ring_reason_t reason)
{
    ++s->faults;
    s->reason = reason;
    s->blocked = 1; /* require clear evidence before rearming */
    enter(s, R_IDLE, now);
}

void ring_tick(ring_state_t *s, uint32_t now, int enabled, int fresh, const ring_frame_t *f)
{
    const ring_params_t *p = &ring_params;
    uint32_t elapsed = now - s->since;
    int side = f->tracked ? f->evidence : 0;
    /* 入环完成判定用近处边线：打角时远端那一行经常是空的（转得越大越空）。
     * 环内/出环判定仍用远端：内边线在远端消失才算到出口。 */
    int far_edge = s->side < 0 ? f->left : f->right;
    int edge = s->side < 0 ? f->near_left : f->near_right;
    if (edge < 0) edge = far_edge;
    if (!enabled || !p->en) {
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
        enter(s, R_IDLE, now);
        return;
    }
    if (s->phase >= R_TURN_IN && s->phase <= R_EXIT && now - s->last_frame >= 150u) {
        abort_ring(s, now, R_REASON_NO_FRAME);
        return;
    }
    if (fresh) s->last_frame = now;
    switch (s->phase) {
    case R_IDLE:
        if (!fresh) break;
        if (s->blocked) {
            if (!side && f->tracked && elapsed >= (uint32_t)p->cool_ms) s->blocked = 0;
        } else if (side) {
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
            if (elapsed >= (uint32_t)p->conf_ms)
                enter(s, R_TURN_IN, now);
        } else if (s->miss < 2) {
            /* 允许丢 1 帧再确认：入口处车头一晃、光斑一闪、阈值临界都会让
             * 候选闪断一帧。以前一掉帧就整段作废（reason=5 证据中断），
             * 实车上几乎永远凑不够连续帧，所以进不了环。
             * 计时不补贴：since 保持原值，确认时间照常累计。 */
            ++s->miss;
        } else {
            s->reason = !f->tracked ? R_REASON_NO_TRACK :
                        side ? R_REASON_OPPOSITE : R_REASON_EVIDENCE_GAP;
            enter(s, R_IDLE, now);
        }
        break;
    case R_TURN_IN:
        if (fresh) {
            if (f->tracked) s->seen = 1;   /* 这一相里到底有没有看见过线 */
            if (f->tracked && edge >= 0 && !f->straight) ++s->hits;
            else s->hits = 0;
        }
        /* 几何收尾：连续 2 帧接住内边线就提前进环，turn_ms 只当上限。
         * 左右两个入口需要的打角时长本来就不一样，固定时长只能顾一边。
         * 最短时间 RING_TURN_MIN_MS 防止刚起步偶然看到内边线就收手。 */
        if (s->hits >= 2 && elapsed >= RING_TURN_MIN_MS) {
            enter(s, R_LOOP, now);
        } else if (elapsed >= (uint32_t)p->turn_ms) {
            /* 到了上限：这一相里见过线也认，别因为末尾丢两帧就判失败
             * （reason 7 撤销后 PD 立刻抢方向，车就来回甩）。 */
            if (s->hits >= 2 || s->seen) enter(s, R_LOOP, now);
            else abort_ring(s, now, R_REASON_NO_INNER_EDGE);
        }
        break;
    case R_LOOP:
        if (elapsed >= (uint32_t)p->loop_ms + 1500u) {
            abort_ring(s, now, R_REASON_NO_EXIT);
        } else if (fresh && elapsed >= (uint32_t)p->loop_ms) {
            if (f->tracked && (far_edge < 0 || f->straight)) ++s->hits;
            else s->hits = 0;
            if (s->hits >= 3) enter(s, R_EXIT, now);
        }
        break;
    case R_EXIT:
        if (elapsed >= (uint32_t)p->exit_ms) enter(s, R_COOLDOWN, now);
        break;
    case R_COOLDOWN:
        if (elapsed >= (uint32_t)p->cool_ms) enter(s, R_IDLE, now);
        break;
    }
}
