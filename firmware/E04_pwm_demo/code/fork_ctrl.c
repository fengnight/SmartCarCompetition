#include "fork_ctrl.h"

fork_params_t fork_params = {1, -1, 3, 600, 6000, 0.25f};
volatile int fork_guard;

void fork_reset(fork_state_t *s)
{
    *s = (fork_state_t){0};
    fork_guard = 0;
}

static void change(fork_state_t *s, fork_phase_t phase, uint32_t now)
{
    if (phase == F_SELECT) {
        ++s->confirm_count;
        s->last_target = -1;
        s->select_ms = s->branch_ms = 0;
    }
    if (phase == F_BRANCH) s->select_ms = now - s->since;
    if (phase == F_MERGE) {
        if (s->exit_only) ++s->unpaired;
        else {
            ++s->merges;
            s->branch_ms = now - s->since;
        }
    }
    s->phase = phase;
    s->since = now;
    s->hits = s->clear = 0;
}

static void recover(fork_state_t *s, uint32_t now)
{
    ++s->faults;
    change(s, F_COOLDOWN, now);
}

int fork_tick(fork_state_t *s, uint32_t now, int run, int fresh,
              int ring_busy, int evidence, const fork_frame_t *f)
{
    if (!fork_params.enabled || ring_busy || !run) {
        change(s, F_IDLE, now); /* manual pauses preserve completed passes */
        fork_guard = 0;
        return 0;
    }
    if (s->phase >= F_CONFIRM && s->phase <= F_MERGE &&
        (now - s->started >= (uint32_t)fork_params.max_ms ||
         now - s->last_frame >= 150u)) recover(s, now);
    if (fresh && now - s->last_frame >= 150u) s->hits = s->clear = 0;
    if (fresh) {
        s->last_frame = now;
        switch (s->phase) {
        case F_IDLE:
            /* Rejoining in manual mode or a missed entry must not count a pass.
             * Two converging frames can cancel ring confirmation before turn-in. */
            if (!f->entry) {
                s->hits = f->merge && evidence ? s->hits+1 : 0;
                if (s->hits >= 2) {
                    s->side = 0;
                    s->started = now;
                    s->exit_only = 1;
                    change(s, F_MERGE, now);
                }
                break;
            }
            s->exit_only = 0;
            s->started = now;
            s->side = (fork_params.first < 0 ? -1 : 1) * ((s->passes & 1) ? -1 : 1);
            s->block_start = s->blocks;
            change(s, F_CONFIRM, now);
            s->hits = 1;
            if (fork_params.entry_n <= 1) change(s, F_SELECT, now);
            break;
        case F_CONFIRM:
            if (!f->entry) change(s, F_IDLE, now);
            else if (++s->hits >= fork_params.entry_n) change(s, F_SELECT, now);
            break;
        case F_SELECT:
            s->hits = f->paired ? 0 : s->hits + 1;
            s->clear = f->clear ? s->clear + 1 : 0;
            if (s->clear >= 3) change(s, F_BRANCH, now);
            break;
        case F_BRANCH:
            s->hits = f->merge ? s->hits + 1 : 0;
            if (s->hits >= 2) change(s, F_MERGE, now);
            break;
        case F_MERGE:
            s->clear = f->clear ? s->clear + 1 : 0;
            if (s->clear >= 5) {
                if (!s->exit_only) {
                    unsigned i = s->passes % 2;
                    s->recent[i].side = s->side;
                    s->recent[i].select_ms = s->select_ms;
                    s->recent[i].branch_ms = s->branch_ms;
                    s->recent[i].blocks = s->blocks - s->block_start;
                    ++s->passes;
                }
                change(s, F_COOLDOWN, now);
            }
            break;
        case F_COOLDOWN:
            s->clear = f->clear ? s->clear + 1 : 0;
            if (s->clear >= 5 && now - s->since >= (uint32_t)fork_params.cool_ms)
                change(s, F_IDLE, now);
            break;
        }
    }
    if (fresh && s->phase == F_SELECT && f->paired)
        s->last_target = f->target[s->side > 0];
    fork_guard = s->phase != F_IDLE;
    if (fork_guard && fresh && (evidence || f->suppressed)) ++s->blocks;
    return fork_guard;
}

int fork_target(const fork_state_t *s, const fork_frame_t *f)
{
    if (s->phase == F_SELECT && f->paired) return f->target[s->side > 0];
    if (s->phase == F_SELECT && !f->clear && s->hits <= 2) return s->last_target;
    if ((s->phase == F_BRANCH || s->phase == F_MERGE) && f->merge)
        return f->common;
    return -1;
}
