#include "corner.h"
#include "common_var.h"
#include <stdlib.h>

corner_params_t corner_params = {1, 420, 0.30f, 0.68f};

/* IPM 188x120. Estimate the incoming tangent over 16-24 px and the
 * outgoing tangent to the farthest measured point on the dominant arm.
 * Output signed bearing in radians, right positive, zero means no corner. */
float corner_detect(const int *cx, const int *ty, int bottom, int top,
                    int nl, int nr, int lx, int rx)
{
    if (top < 38 || bottom >= 120 || bottom - top < 16 ||
        (nl >= 5 && nr >= 5) || abs(nl-nr) < 6) return 0;
    int side = nl > nr ? -1 : 1;
    int x = side < 0 ? lx : rx;
    int y = top + (bottom-top >= 24 ? 24 : 16);
    if (x < 0 || x >= 188 || ty[x] < 0 || cx[top] < 0 || cx[top] >= 188 || cx[y] < 0) return 0;
    int ax = cx[top]-cx[y], ay = top-y;
    int bx = x-cx[top], by = ty[x]-top;
    if (side*bx < 24 || abs(by)*2 > abs(bx) || abs(ax)*2 > -ay) return 0;
    /* |cos(angle)| <= sin(20 degrees). Reject sweeping bends. */
    float dot = (float)(ax*bx + ay*by);
    if (dot*dot > 0.117f*(ax*ax+ay*ay)*(bx*bx+by*by)) return 0;
    int hits = 0;
    for (int i=x; side*(i-cx[top])>0; i-=side*4) {
        if (ty[i]>=0 && abs((ty[i]-top)*bx - (i-cx[top])*by) <= 6*abs(bx)) ++hits;
    }
    if (hits < 6 || side*(x-94) < 8) return 0;
    return atan2f((float)(x-94), (float)(119-ty[x]));
}

void corner_tick(corner_state_t *c, uint32_t now, int enabled,
                 const ring_frame_t *f, control_input_t *in)
{
    if (!enabled || !corner_params.enabled || !in->valid || !f->tracked ||
        f->evidence || in->lane_status == LANE_CROSS || in->lane_status == LANE_Z_CURVE) {
        *c = (corner_state_t){0};
        return;
    }
    int side = (f->corner > 0) - (f->corner < 0);
    uint32_t age = now - c->since;
    if (c->phase == CORNER_CLEAR) {
        /* A following opposite corner must still confirm on two new frames. */
        if (in->updated && side && side != c->side) *c = (corner_state_t){0};
        else {
            if (in->updated && !side && age >= 250) *c = (corner_state_t){0};
            return;
        }
    }
    if (c->phase == CORNER_TURN) {
        if (in->updated) c->hits = f->straight ? c->hits+1 : 0;
        if (age >= (uint32_t)corner_params.limit_ms || c->hits >= 2 || (side && side != c->side)) {
            c->phase = CORNER_CLEAR;
            c->since = now;
            return;
        }
    } else if (in->updated) {
        if (!side) { *c = (corner_state_t){0}; return; }
        if (c->side != side || now-c->last > 100) {
            c->since = now;
            c->hits = 0;
            c->side = side;
            c->phase = CORNER_APPROACH;
        }
        c->last = now;
        ++c->hits;
        if (now-c->since >= 600) {
            c->phase = CORNER_CLEAR;
            c->since = now;
            return;
        }
        if (c->hits >= 2 && f->corner_row >= 58) {
            c->phase = CORNER_TURN;
            c->hits = 0;
            c->since = now;
            c->demand = side * corner_params.steer * fminf(1.0f, 0.55f + fabsf(f->corner)*0.55f);
        }
    }
    if (c->phase == CORNER_TURN || (c->phase == CORNER_APPROACH && c->hits >= 2))
        in->ring_cap = corner_params.speed;
    if (c->phase == CORNER_TURN) in->circle_bias = c->demand;
}
