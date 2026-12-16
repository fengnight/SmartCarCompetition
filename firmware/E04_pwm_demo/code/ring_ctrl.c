#include "ring_ctrl.h"

ring_params_t ring_params = {1,100,400,1100,300,800,7000,6,0.75f,0.32f};
ring_frame_t ring_frame;
volatile int ring_mode;

static void enter(ring_state_t *s, ring_phase_t phase, uint32_t now)
{
    s->phase = phase;
    s->since = now;
    s->hits = 0;
    s->strong_hits = 0;
    ring_mode = phase == R_TURN_IN || phase == R_LOOP ? s->side : 0;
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
    int edge = s->side < 0 ? f->left : f->right;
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
            s->strong_hits = !!f->strong_evidence;
            s->last_evidence = now;
            s->reason = R_REASON_NONE;
        }
        break;
    case R_CONFIRM:
        if (fresh && (!f->tracked || (side && side != s->side))) {
            s->reason = f->tracked ? R_REASON_OPPOSITE : R_REASON_NO_TRACK;
            enter(s, R_IDLE, now);
        } else if (now - s->last_evidence > 85u ||
                   elapsed > (uint32_t)p->conf_ms + 150u) {
            s->reason = R_REASON_EVIDENCE_GAP;
            enter(s, R_IDLE, now);
        } else if (fresh && side == s->side) {
            s->last_evidence = now;
            ++s->hits;
            if (f->strong_evidence) ++s->strong_hits;
            if ((s->hits >= 3 && elapsed >= (uint32_t)p->conf_ms) ||
                (f->strong_evidence && s->strong_hits >= 2 && elapsed >= 20u))
                enter(s, R_TURN_IN, now);
        }
        break;
    case R_TURN_IN:
        if (fresh) {
            if (f->tracked && edge >= 0 && !f->straight) ++s->hits;
            else s->hits = 0;
        }
        if (fresh && elapsed >= (uint32_t)p->turn_ms / 2u && s->hits >= 3)
            enter(s, R_LOOP, now);
        else if (elapsed >= (uint32_t)p->turn_ms)
            abort_ring(s, now, R_REASON_NO_INNER_EDGE);
        break;
    case R_LOOP:
        if (elapsed >= (uint32_t)p->loop_ms + 1500u) {
            abort_ring(s, now, R_REASON_NO_EXIT);
        } else if (fresh && elapsed >= (uint32_t)p->loop_ms) {
            if (f->tracked && (edge < 0 || f->straight)) ++s->hits;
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
