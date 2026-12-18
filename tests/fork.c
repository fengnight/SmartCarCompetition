#include <assert.h>
#include <stdio.h>
#include "control.h"
#include "common_var.h"

/* Approximate white stripe extents from the two 94x60 screenshots mapped to
 * 188x120. These test geometry, not exposure, camera calibration or timing. */
static const int entry[20][4]={
 {95,106},{97,108},{97,108},{99,116},{99,118},{93,106,113,126},
 {89,102,121,134},{85,100,125,144},{83,96,131,148},{79,92,139,156},
 {75,90,143,166},{73,86,151,170},{67,84,161,182},{63,80,167,187},
 {59,78,175,187},{55,74,181,187}};
static const int exit_rows[20][4]={
 {97,106},{97,108},{97,108},{101,112},{101,112,165,182},{103,114,153,180},
 {105,116,145,170},{107,118,133,158},{109,152},{111,140},{109,132},
 {109,124},{103,122},{101,120},{97,118},{95,114}};
static const int (*image)[4];
static int mirror;
enum { BINARY_LEFT=1, BINARY_RIGHT=2 };
static int AT_X(int x,int y)
{
    const int *line=image[(116-y)/6];
    if (mirror) x=188-x;
    for (int i=0; i<4; ++i)
        if (x==line[i]) return ((i&1)^mirror) ? BINARY_RIGHT : BINARY_LEFT;
    return 0;
}
#define FORK_CAMERA
#include "fork_vision.h"

static ring_state_t ring;
static fork_state_t state;
static uint32_t tick=0xffffff80u;
static void step(fork_frame_t f,int evidence)
{
    ring_frame_t r={.fork=f,.tracked=2,.evidence=evidence};
    tick+=20;
    elements_tick(&ring,&state,tick,1,1,&r);
    if (state.phase!=F_IDLE) assert(ring.phase==R_IDLE);
}
/* Approximate stripe centres from 94x60 IPM screenshots 339,366,444,455.
 * These are geometry fixtures, not raw sensor frames. */
static const fork_row_t captures[4][POLYGON_ROWS]={
    {{97,143},{98,140},{98,136},{99,133},{99,130},{101,127},{101,123},{102,120},{110,-1},{109,-1},{108,-1},{106,-1},{106,-1},{108,-1},{113,-1},{114,-1},{117,-1},{119,-1},{110,132},{110,136}},
    {{101,127},{101,125},{101,122},{103,118},{110,-1},{109,-1},{108,-1},{110,-1},{113,-1},{116,-1},{120,-1},{113,133},{114,138},{115,144},{116,150},{117,158},{118,161},{120,166},{120,174},{121,177}},
    {{72,104},{75,105},{83,106},{88,107},{93,107},{104,-1},{106,-1},{111,-1},{112,-1},{112,-1},{110,-1},{110,-1},{110,-1},{99,121},{96,123},{94,125},{91,126},{87,127},{85,129},{84,131}},
    {{60,103},{65,104},{70,105},{75,106},{81,107},{86,107},{92,110},{103,-1},{104,-1},{109,-1},{114,-1},{115,-1},{114,-1},{115,-1},{114,-1},{113,-1},{114,-1},{102,126},{100,126},{99,127}}
};
static void capture_test(void)
{
    for(int n=0;n<4;++n) {
        int side=n<2 ? 1 : -1;
        fork_frame_t f=fork_geometry(captures[n],captures[n][0].left);
        fprintf(stderr,"IPM %d side %d branch %d road %d\n",n,f.hex_entry,f.branch_x,f.road_x);
        assert(f.hex_entry==side && (f.branch_x-f.road_x)*side>0);
        step(f,0);
        step(f,0);
        assert(ring.phase==R_TURN_IN && ring.side==side);
        control_input_t in={.valid=1};
        ring_apply(&in,&ring,&(ring_frame_t){0});
        assert(in.cam_err*side>0 && in.circle_bias==0);
        for(int i=0;i<60;++i) step((fork_frame_t){.clear=1},0);
        assert(ring.phase==R_LOOP);
        fork_frame_t leave={.hex_exit=-side,.road_x=94+side*15};
        for(int i=0;i<5;++i) step(leave,0);
        assert(ring.phase==R_LOOP && !ring.target_x);
        leave.hex_exit=side;
        for(int i=0;i<4;++i) step(leave,0);
        assert(ring.phase==R_EXIT && ring.target_x==leave.road_x);
        elements_tick(&ring,&state,tick,0,1,&(ring_frame_t){0});
        assert(ring.phase==R_IDLE);
    }
    puts("Four IPM geometry cases passed");
}
static void polygon_test(void)
{
    fork_row_t rows[POLYGON_ROWS];
    for (int i=0;i<POLYGON_ROWS;++i)
        rows[i]=(fork_row_t){94,i==5 ? -1 : 94+7*fork_abs(i-5)+6};
    fork_frame_t enter=fork_geometry(rows,94), line={.clear=1};
    assert(enter.hex_entry && !enter.hex_exit && enter.branch_x>110);
    for (int i=0;i<5;++i) rows[i].right=-1;
    assert(!fork_geometry(rows,94).hex_entry);
    for (int i=6;i<POLYGON_ROWS;++i) rows[i].left+=3*(i-5);
    fork_frame_t leave=fork_geometry(rows,94);
    assert(!leave.hex_entry && leave.hex_exit && leave.road_x<leave.branch_x);
    for (int enabled=0;enabled<=1;++enabled) {
        fork_params.enabled=enabled;
        step(enter,0);
        assert(ring.phase==R_CONFIRM);
        step(enter,0);
        assert(ring.phase==R_TURN_IN && ring.polygon);
        control_input_t in={.valid=1};
        ring_apply(&in,&ring,&(ring_frame_t){0});
        assert(in.phase==R_IDLE && in.circle_bias==0 && in.cam_err>0);
        for(int i=0;i<5;++i) step(enter,0);
        for(int i=0;i<3;++i) step(line,0);
        assert(ring.phase==R_LOOP && !ring_mode);
        for(int i=0;i<5;++i) step(leave,0);
        assert(ring.phase==R_LOOP && !ring.target_x);
        for(int i=0;i<55;++i) step(line,0);
        for(int i=0;i<4;++i) step(leave,0);
        assert(ring.phase==R_EXIT && ring.target_x==leave.road_x);
        for(int i=0;i<3;++i) step(line,0);
        assert(ring.phase==R_COOLDOWN);
        for(int i=0;i<41;++i) step(line,0);
        assert(ring.phase==R_IDLE && !ring.polygon);
    }
    step(enter,0);
    step(line,0);
    assert(ring.phase==R_IDLE && !ring.polygon);
    for(int lost=0;lost<2;++lost) {
        step(enter,0);
        step(enter,0);
        assert(ring.phase==R_TURN_IN);
        tick+=lost ? 20 : 151;
        elements_tick(&ring,&state,tick,1,lost,&(ring_frame_t){0});
        assert(ring.phase==R_IDLE && ring.blocked && !ring.target_x);
        assert(ring.reason==(lost ? R_REASON_NO_TRACK : R_REASON_NO_FRAME));
        for(int i=0;i<41;++i) step(line,0);
    }
    puts("Polygon entry, normal tracking, exit and cooldown passed");
}
int main(void)
{
    capture_test();
    polygon_test();
    tick=0xffffff80u;
    fork_frame_t line={.clear=1};
    fork_row_t straight[POLYGON_ROWS];
    for(int i=0;i<POLYGON_ROWS;++i) straight[i]=(fork_row_t){94,-1};
    assert(fork_geometry(straight,94).clear);
    for(int i=5;i<POLYGON_ROWS;++i) straight[i].right=108+5*(i-5);
    assert(!fork_geometry(straight,94).entry); /* straight stem plus one spur */
    for (int pass=0; pass<2; ++pass) {
        mirror=pass;
        image=entry;
        fork_frame_t e=fork_scan(pass?88:100);
        image=exit_rows;
        fork_frame_t m=fork_scan(94);
        assert(e.entry && !e.merge && m.merge && !m.entry);
        assert(!e.hex_entry && !m.hex_entry);
        for (int i=0;i<3;++i) step(e,1);
        assert(state.phase==F_SELECT && state.side==(pass?1:-1));
        control_input_t in={.valid=1};
        fork_apply(&in,&state,&e);
        assert(in.cam_err*state.side>0 && in.ring_cap==fork_params.speed);
        for (int i=0;i<3;++i) step(line,0);
        assert(state.phase==F_BRANCH);
        for (int i=0;i<10;++i) step(m,-1);
        assert(state.phase==F_MERGE && state.passes==pass);
        fork_apply(&in,&state,&m);
        assert(in.cam_err==m.common-94);
        for (int i=0;i<5;++i) step(line,0);
        assert(state.phase==F_COOLDOWN && state.passes==pass+1);
        for(int i=0;i<30;++i) step(line,0);
        assert(state.phase==F_IDLE);
        assert(!fork_tick(&state,tick,0,0,0,0,&line) && state.passes==pass+1);
    }
    assert(state.blocks>0 && state.merges==2);
    assert(state.recent[0].side==-1 && state.recent[1].side==1);
    assert(state.recent[1].blocks>0);
    fork_frame_t m=fork_scan(94);
    for(int i=0;i<10;++i) step(m,0);
    assert(state.phase==F_IDLE && !state.unpaired);
    step(m,1);
    assert(ring.phase==R_CONFIRM);
    step(m,1);
    assert(state.phase==F_MERGE && state.exit_only);
    for(int i=0;i<35;++i) step(line,0);
    assert(state.passes==2 && state.unpaired==1);
    fork_reset(&state);
    fork_params.first=1;
    image=entry;
    fork_frame_t e=fork_scan(88);
    for(int i=0;i<3;++i) step(e,0);
    assert(state.side==1 && !state.passes);
    tick+=160;
    step(line,0);
    assert(state.phase==F_COOLDOWN && state.faults==1 && !state.passes);
    fork_reset(&state);
    for (int i=0; i<=301; ++i) step(e,0);
    assert(state.phase==F_COOLDOWN && !state.passes && state.faults==1);
    fork_reset(&state);
    fork_params.enabled=0;
    for(int i=0;i<6;++i) step(e,-1);
    assert(ring.phase==R_TURN_IN);
    fork_params.enabled=1;
    step(e,-1);
    assert(state.phase==F_IDLE && ring.phase==R_TURN_IN);
    puts("Y entry, alternating routes, merge protection, timeout and ring priority passed");
    return 0;
}
