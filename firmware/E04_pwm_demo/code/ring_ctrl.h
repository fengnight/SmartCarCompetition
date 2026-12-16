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
} ring_params_t;
typedef struct {
    int evidence, tracked, left, right, straight;
    int corner_row;
    float corner;
    int strong_evidence;
} ring_frame_t;
typedef struct {
    ring_phase_t phase;
    int side, hits, blocked, strong_hits;
    ring_reason_t reason;
    uint32_t started, since, last_frame, last_evidence, faults;
} ring_state_t;
extern ring_params_t ring_params;
extern ring_frame_t ring_frame;
extern volatile int ring_mode;
void ring_tick(ring_state_t *s, uint32_t now, int enabled, int fresh, const ring_frame_t *f);
#endif
