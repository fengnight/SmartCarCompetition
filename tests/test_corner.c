#include <assert.h>
#include "corner.h"
#include "common_var.h"

static void check(int side)
{
    int cx[120], ty[188];
    for (int i=0;i<120;i++) cx[i]=94;
    for (int i=0;i<188;i++) ty[i]=-1;
    for (int i=4;i<=44;i+=4) ty[94+side*i]=70;
    int l=side<0?11:0, r=11-l;
    float a=corner_detect(cx,ty,110,70,l,r,50,138);
    assert(side*a>0);
    assert(!corner_detect(cx,ty,110,70,11,11,50,138));
    ty[94+side*44]=40;
    assert(!corner_detect(cx,ty,110,70,l,r,50,138));
    ring_frame_t f={0};
    f.tracked=2; f.corner=a; f.corner_row=70;
    control_input_t in={0};
    in.valid=in.updated=1;
    corner_state_t c={0};
    corner_tick(&c,0,1,&f,&in);
    assert(!in.circle_bias);
    in.updated=0;
    corner_tick(&c,5,1,&f,&in);
    assert(!in.circle_bias);
    in.updated=1;
    corner_tick(&c,20,1,&f,&in);
    control_state_t st;
    control_init(&st);
    control_output_t out=control_update(&st,&g_control_params,&in,.005f);
    assert(side*(out.wheel_l-out.wheel_r)>0 && in.ring_cap==corner_params.speed);
    corner_state_t active=c;
    in.circle_bias=in.ring_cap=0;
    corner_tick(&c,440,1,&f,&in);
    assert(c.phase==CORNER_CLEAR && !in.circle_bias);
    for(int i=1;i<600;i++) corner_tick(&c,440+i*20,1,&f,&in);
    assert(!in.circle_bias);
    f.corner=-a;
    corner_tick(&c,13000,1,&f,&in);
    assert(c.phase==CORNER_APPROACH && !in.circle_bias);
    corner_tick(&c,13020,1,&f,&in);
    assert(c.phase==CORNER_TURN && side*in.circle_bias<0);
    c=active;
    f.straight=1; f.corner=0;
    corner_tick(&c,40,1,&f,&in);
    in.circle_bias=0;
    corner_tick(&c,60,1,&f,&in);
    assert(!in.circle_bias && c.phase==CORNER_CLEAR);
    c=active;
    f.evidence=side;
    corner_tick(&c,40,1,&f,&in);
    assert(c.phase==CORNER_OFF);
    c=active;
    f.evidence=0; in.valid=0;
    corner_tick(&c,40,1,&f,&in);
    assert(c.phase==CORNER_OFF);
}
int main(void) { check(-1); check(1); return 0; }
