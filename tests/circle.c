#include <assert.h>
#include "control.h"
#include "common_var.h"
#include "ring_vision.h"

static void exercise(int side, uint32_t start)
{
    ring_state_t s = {0};
    ring_frame_t frame = {side,2,70,118,0};
    control_state_t st;
    control_init(&st);
    for (unsigned ms=0; ms<=2800; ms+=5) {
        int fresh = ms%20 == 0;
        if (ms >= 1600) frame.left = frame.right = -1;
        ring_tick(&s, start+ms, 1, fresh, &frame);
        control_input_t in = {0};
        in.updated = fresh;
        in.valid = 1;
        in.lane_status = LANE_LONG_STRAIGHT;
        ring_apply(&in,&s,&frame);
        control_output_t out = control_update(&st,&g_control_params,&in,.005f);
        if (ms < 100) assert(s.phase==R_CONFIRM && !in.circle_bias);
        else if (ms < 500) {
            assert(s.phase==R_TURN_IN && side*(out.wheel_l-out.wheel_r)>0);
            assert(out.speed<=ring_params.speed);
        } else if (ms < 1600) {
            assert(s.phase==R_LOOP && side*in.cam_err==18 && !in.circle_bias);
        } else if (ms==1640) assert(s.phase==R_EXIT && !ring_mode);
        if (ms==1940) assert(s.phase==R_COOLDOWN);
        if (ms==2740) assert(s.phase==R_IDLE && !s.faults);
        if (ms==2000) frame.evidence=0;
    }
}
static void test_entrance_geometry(void)
{
    int center[120];
    for (int y = 0; y < 120; ++y) center[y] = -1;
    const int arm[5] = {-1, 64, 70, 76, 82};
    for (int y = 96; y >= 36; y -= 4) center[y] = 94;
    int stem = ring_stem_continues(center, 36, 96, 4, 94, arm);
    assert(stem);
    assert(ring_entrance_side(-1, stem, 0) == -1);
    assert(ring_entrance_side(1, stem, 0) == 1);
    assert(ring_entrance_side(1, stem, 1) == 0);

    /* An elbow can expose arc-like samples but ends the forward stem. */
    assert(!ring_stem_continues(center, 60, 96, 4, 94, arm));
    center[52] = 60;
    center[48] = -1;
    assert(!ring_stem_continues(center, 44, 96, 4, 94, arm));
    assert(ring_entrance_side(-1, 0, 0) == 0);
}

int main(void)
{
    test_entrance_geometry();
    assert(ring_vision_side(2, 3, 0, 1) == 1);
    assert(ring_vision_side(3, 2, 1, 0) == -1);
    assert(ring_vision_side(4, 3, 1, 1) == 0);
    ring_state_t interrupted = {0};
    ring_frame_t candidate = {.evidence = -1, .tracked = 2};
    ring_tick(&interrupted, 0, 1, 1, &candidate);
    ring_tick(&interrupted, 25, 1, 1, &candidate);
    assert(interrupted.phase == R_CONFIRM);
    candidate.evidence = 0;
    ring_tick(&interrupted, 50, 1, 1, &candidate);
    assert(interrupted.phase == R_IDLE &&
           interrupted.reason == R_REASON_EVIDENCE_GAP);
    exercise(-1,0);
    exercise(1,UINT32_MAX-200);
    ring_state_t s={0};
    ring_frame_t f={-1,2,70,118,1};
    for (int i=0;i<600;i++) ring_tick(&s,20*i,1,1,&f);
    assert(s.phase==R_IDLE && s.blocked && s.faults==1 && !ring_mode);
    ring_tick(&s,12000,0,0,&f);
    ring_tick(&s,12020,1,1,&f);
    ring_tick(&s,12120,1,0,&f);
    assert(s.phase==R_CONFIRM);
    f.evidence=1;
    ring_tick(&s,12125,1,1,&f);
    assert(s.phase==R_IDLE);
    ring_tick(&s,12200,1,1,&f);
    ring_tick(&s,12300,1,1,&f);
    ring_tick(&s,12450,1,0,&f);
    assert(s.phase==R_IDLE && s.faults==2);
    ring_tick(&s,12500,0,0,&f);
    f.straight=0;
    for (int i=0;i<=400;i++) ring_tick(&s,13000+i*20,1,1,&f);
    assert(s.phase==R_IDLE && !ring_mode && s.faults==3);
    ring_params.en=0;
    for (int i=0;i<10;i++) ring_tick(&s,22000+i*20,1,1,&f);
    assert(s.phase==R_IDLE);
    ring_params.en=1;
    ring_tick(&s,23000,1,1,&f);
    ring_tick(&s,30000,1,1,&f);
    assert(s.phase==R_IDLE && s.faults==4);
    return 0;
}
