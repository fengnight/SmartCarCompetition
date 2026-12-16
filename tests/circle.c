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
        if (ms >= 1400) frame.left = frame.right = -1;
        ring_tick(&s, start+ms, 1, fresh, &frame);
        control_input_t in = {0};
        in.updated = fresh;
        in.valid = 1;
        in.lane_status = LANE_LONG_STRAIGHT;
        ring_apply(&in,&s,&frame);
        control_output_t out = control_update(&st,&g_control_params,&in,.005f);
        if (ms < 100) assert(s.phase==R_CONFIRM && !in.circle_bias);
        else if (ms < 300) {
            assert(s.phase==R_TURN_IN && side*(out.wheel_l-out.wheel_r)>0);
            assert(out.speed<=ring_params.speed);
        } else if (ms < 1400) {
            assert(s.phase==R_LOOP && side*in.cam_err==18 && !in.circle_bias);
        } else if (ms==1440) assert(s.phase==R_EXIT && !ring_mode);
        if (ms==1740) assert(s.phase==R_COOLDOWN);
        if (ms==2540) assert(s.phase==R_IDLE && !s.faults);
        if (ms==2000) frame.evidence=0;
    }
}
static void test_inner_wheel(int side)
{
    control_state_t state;
    control_init(&state);
    control_params_t params = g_control_params;
    params.diff_gain = 1.5f;
    control_input_t in = {0};
    in.valid = 1;
    state.steer_cmd = side * params.steer_max;
    in.lane_status = side < 0 ? LANE_LEFT_TURN : LANE_RIGHT_TURN;
    control_output_t out = control_update(&state, &params, &in, 0.005f);
    float inner = side < 0 ? out.wheel_l : out.wheel_r;
    float outer = side < 0 ? out.wheel_r : out.wheel_l;
    assert(inner > 0.0f && inner < outer);
    assert(inner >= 0.299f * out.speed);

    state.err_f = side * 55.0f;
    out = control_update(&state, &params, &in, 0.005f);
    inner = side < 0 ? out.wheel_l : out.wheel_r;
    assert(inner >= 0.099f * out.speed && inner <= 0.101f * out.speed);
    state.err_f = -side * 55.0f;
    out = control_update(&state, &params, &in, 0.005f);
    inner = side < 0 ? out.wheel_l : out.wheel_r;
    assert(inner >= 0.299f * out.speed);

    in.circle_bias = side * params.steer_max;
    out = control_update(&state, &params, &in, 0.005f);
    assert((side < 0 ? out.wheel_l : out.wheel_r) == 0.0f);
    in.lane_status = LANE_CIRCLE;
    out = control_update(&state, &params, &in, 0.005f);
    assert((side < 0 ? out.wheel_l : out.wheel_r) == 0.0f);
}

static void test_fast_confirmation(int side)
{
    ring_state_t state = {0};
    ring_frame_t frame = {.evidence = side, .tracked = 2, .strong_evidence = 1};
    control_input_t in = {.valid = 1};
    ring_tick(&state, 0, 1, 1, &frame);
    ring_apply(&in, &state, &frame);
    assert(state.phase == R_CONFIRM && in.ring_cap == ring_params.speed && !in.circle_bias);
    ring_tick(&state, 25, 1, 0, &frame);
    assert(state.phase == R_CONFIRM);
    ring_tick(&state, 45, 1, 1, &frame);
    assert(state.phase == R_TURN_IN && state.side == side);

    ring_tick(&state, 50, 0, 0, &frame);
    ring_tick(&state, 60, 1, 1, &frame);
    frame.evidence = -side;
    ring_tick(&state, 85, 1, 1, &frame);
    assert(state.phase == R_IDLE && state.reason == R_REASON_OPPOSITE);
}

int main(void)
{
    test_fast_confirmation(-1);
    test_fast_confirmation(1);
    test_inner_wheel(-1);
    test_inner_wheel(1);
    assert(ring_vision_side(2, 3, 0, 1, 0) == 1);
    assert(ring_vision_side(3, 2, 1, 0, 0) == -1);
    assert(ring_vision_side(4, 3, 1, 0, 0) == 0);
    assert(ring_vision_side(1, 4, 0, 1, 1) == 1);
    assert(ring_vision_side(1, 3, 0, 1, 1) == 0);
    assert(ring_vision_side(1, 4, 0, 0, 1) == 0);
    exercise(-1,0);
    exercise(1,UINT32_MAX-200);
    ring_state_t s={0};
    ring_frame_t f={-1,2,70,118,1};
    ring_state_t intermittent={0};
    ring_tick(&intermittent,0,1,1,&f);
    f.evidence=0;
    ring_tick(&intermittent,20,1,1,&f);
    assert(intermittent.phase==R_CONFIRM);
    f.evidence=-1;
    ring_tick(&intermittent,60,1,1,&f);
    ring_tick(&intermittent,100,1,1,&f);
    assert(intermittent.phase==R_TURN_IN);
    ring_tick(&intermittent,105,0,0,&f);
    ring_tick(&intermittent,120,1,1,&f);
    f.evidence=0;
    ring_tick(&intermittent,140,1,1,&f);
    ring_tick(&intermittent,160,1,1,&f);
    assert(intermittent.phase==R_CONFIRM);
    ring_tick(&intermittent,210,1,0,&f);
    assert(intermittent.phase==R_IDLE && intermittent.reason==R_REASON_EVIDENCE_GAP);
    f.evidence=-1;
    for (int i=0;i<600;i++) ring_tick(&s,20*i,1,1,&f);
    assert(s.phase==R_IDLE && s.blocked && s.faults==1 && !ring_mode);
    ring_tick(&s,12000,0,0,&f);
    ring_tick(&s,12055,1,1,&f);
    ring_tick(&s,12120,1,0,&f);
    assert(s.phase==R_CONFIRM);
    f.evidence=1;
    ring_tick(&s,12125,1,1,&f);
    assert(s.phase==R_IDLE);
    ring_tick(&s,12200,1,1,&f);
    ring_tick(&s,12250,1,1,&f);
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
