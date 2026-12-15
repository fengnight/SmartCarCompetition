#ifndef CORNER_H
#define CORNER_H
#include "control.h"
typedef enum { CORNER_OFF, CORNER_APPROACH, CORNER_TURN, CORNER_CLEAR } corner_phase_t;
typedef struct {
    corner_phase_t phase;
    int side, hits;
    float demand;
    uint32_t since, last;
} corner_state_t;
typedef struct { int enabled, limit_ms; float speed, steer; } corner_params_t;
extern corner_params_t corner_params;
float corner_detect(const int *cx, const int *ty, int bottom, int top,
                    int nl, int nr, int lx, int rx);
void corner_tick(corner_state_t *c, uint32_t now, int enabled,
                 const ring_frame_t *f, control_input_t *in);
#endif
