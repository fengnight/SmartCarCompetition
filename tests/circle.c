#include <assert.h>
#include "control.h"
#include "common_var.h"
#include "ring_vision.h"

static ring_frame_t sample(int side, int opening)
{
    ring_frame_t f = {.tracked=2, .evidence=side, .center_end_row=35};
    for (int d=4; d<=36; d+=4) {
        int x = 94 + side * 15;
        int gap = opening && d > 24;
        ring_sample(&f,d,gap && side<0 ? -1 : x-6,gap && side>0 ? -1 : x+6);
    }
    return f;
}

static void exercise(int side, uint32_t start)
{
    ring_state_t s = {0};
    control_state_t st;
    control_init(&st);
    ring_log_reset(start);
    float prev = 0;
    for (unsigned ms=0; ms<=2800; ms+=5) {
        ring_frame_t f = sample(side, ms>=1300);
        if (ms>100) f.evidence=0;
        if (ms<1500) f.center_end_row=65; /* vertex */
        if (ms==1540) f.cam_err=30; /* break streak */
        if (ms==600 || ms==620) f.tracked=0;
        ring_tick(&s,start+ms,1,ms%20==0,&f);
        control_input_t in = {.valid=f.tracked!=0,.updated=ms%20==0,.lane_status=LANE_LONG_STRAIGHT};
        ring_apply(&in,&s,&f);
        control_output_t out=control_update(&st,&g_control_params,&in,.005f);
        if (ms<100) assert(s.phase==R_CONFIRM);
        else if (ms<300) {
            assert(s.phase==R_TURN_IN && side*out.steer>0.75f && side*out.steer<=0.851f);
            assert(side*(out.wheel_l-out.wheel_r)>0);
        } else if (ms<1620) {
            assert(s.phase==R_LOOP && !in.circle_bias);
            if (ms==600 || ms==620) assert(out.steer==prev);
        } else if (ms<1820) assert(s.phase==R_EXIT);
        else if (ms<2620) assert(s.phase==R_COOLDOWN);
        else assert(s.phase==R_IDLE);
        if (ms==300 || ms==1620) assert(out.steer==prev);
        if (ms<1820) assert(out.speed<=ring_params.speed+1e-5f);
        prev=out.steer;
    }
    assert(ring_log_n==1 && ring_log[0].exit_hits==4 && ring_log[0].longest==2);
    assert(ring_log[0].assist_milli>0 && ring_log[0].t_turn==200);
}

static void guards(void)
{
    ring_frame_t f=sample(-1,0);
    ring_state_t s={0};
    ring_params.en=0;
    ring_tick(&s,0,1,1,&f);
    assert(s.phase==R_IDLE && s.reason==R_REASON_DISABLED);
    ring_params.en=1;
    ring_tick(&s,10,1,1,&f);
    ring_tick(&s,7010,1,1,&f);
    assert(s.reason==R_REASON_TOTAL_TIMEOUT);
    ring_tick(&s,7810,1,1,&f);
    assert(s.blocked);
    f.evidence=0;
    ring_tick(&s,7830,1,1,&f);
    assert(!s.blocked);
    s=(ring_state_t){0};
    f=sample(-1,0);
    for (int i=0;i<=100;i+=20) ring_tick(&s,i,1,1,&f);
    f=(ring_frame_t){.tracked=2};
    ring_sample(&f,4,68,80);
    ring_sample(&f,16,84,96);
    ring_tick(&s,120,1,1,&f);
    assert(s.edge_ok && s.error==-14 && !s.hits);
    f=(ring_frame_t){0};
    ring_tick(&s,140,1,1,&f);
    control_state_t st;
    control_init(&st);
    control_input_t in={.updated=1};
    ring_apply(&in,&s,&f);
    assert(control_update(&st,&g_control_params,&in,.005f).steer==-ring_params.steer);
    ring_tick(&s,290,1,0,&f);
    assert(s.reason==R_REASON_NO_FRAME);
}

static void faults(void)
{
    ring_state_t s = {0};
    ring_frame_t f = {.tracked=2,.evidence=-1};
    for (int i=0;i<=550;i+=10) ring_tick(&s,i,1,1,&f);
    assert(s.blocked && s.reason==R_REASON_NO_INNER_EDGE);
    s=(ring_state_t){0};
    f=sample(-1,0);
    for (int i=0;i<=300;i+=20) ring_tick(&s,i,1,1,&f);
    assert(s.phase==R_LOOP);
    f.tracked=0;
    for (int i=320;i<=700;i+=20) ring_tick(&s,i,1,1,&f);
    assert(s.blocked && s.reason==R_REASON_NOT_RING);
    s=(ring_state_t){0};
    f=sample(1,0);
    for (int i=0;i<=5500;i+=20) ring_tick(&s,i,1,1,&f);
    assert(s.blocked && s.reason==R_REASON_NO_EXIT);
    s=(ring_state_t){0};
    ring_tick(&s,0,1,1,&f);
    ring_tick(&s,150,1,0,&f);
    assert(s.phase==R_IDLE && s.reason==R_REASON_NO_FRAME);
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
    /* 允许丢 2 帧（入口处车头一晃、阈值临界就会闪断），第 3 帧还丢才撤销 */
    candidate.evidence = 0;
    ring_tick(&interrupted, 50, 1, 1, &candidate);
    assert(interrupted.phase == R_CONFIRM && interrupted.miss == 1);
    ring_tick(&interrupted, 75, 1, 1, &candidate);
    assert(interrupted.phase == R_CONFIRM && interrupted.miss == 2);
    ring_tick(&interrupted, 100, 1, 1, &candidate);
    assert(interrupted.phase == R_IDLE &&
           interrupted.reason == R_REASON_EVIDENCE_GAP);
    /* M0：确认阶段的失败也要留下来（否则屏幕上永远是 RS0） */
    assert(interrupted.last_reason == R_REASON_EVIDENCE_GAP &&
           interrupted.conf_fail == 1);
    exercise(-1,0);
    exercise(1,UINT32_MAX-200);
    faults();
    guards();
    /* v9：入口"近似命中"统计（给"某个环岛连候选都没有"用） */
    {
        ring_log_reset(0);
        ring_note_gates(0);                                  /* 全过：不算 */
        ring_note_gates(R_GATE_ARC);                         /* 没看出弧：不算 */
        ring_note_gates(R_GATE_ARC | R_GATE_FAR);            /* 弧没看出来：不算 */
        ring_note_gates(R_GATE_FAR);                         /* 差一道：算，bit4 */
        ring_note_gates(R_GATE_ERR | R_GATE_FEW);            /* 差两道：算，bit5+bit2 */
        ring_note_gates(R_GATE_FAR|R_GATE_ERR|R_GATE_FEW);   /* 差三道：不算 */
        assert(ring_nm_total==2);
        assert(ring_nm_bit[4]==1 && ring_nm_bit[5]==1 && ring_nm_bit[2]==1);
        assert(ring_nm_bit[0]==0 && ring_nm_bit[1]==0 && ring_nm_bit[6]==0);
        ring_log_reset(0);                                   /* 清回干净状态 */
        assert(ring_nm_total==0 && ring_nm_bit[4]==0);
    }
    return 0;
}
