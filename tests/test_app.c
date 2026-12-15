#include <assert.h>
#include <string.h>
#define CAMERA_H
#include "zf_common_headfile.h"
#include "common_var.h"
#include "../firmware/E04_pwm_demo/code/app.c"
static dbg_mode_t mode=DBG_RUN;
static int left_pwm,right_pwm;
void bsp_motor_init(void) {}
void bsp_motor_stop(void) { left_pwm=right_pwm=0; }
void bsp_motor_set(int l,int r) { left_pwm=l; right_pwm=r; }
void key_SN74_init(void) {}
void key_tick(void) {}
uint8 bsp_camera_init(void) { return 0; }
int bsp_camera_frame_ready(void) { return 1; }
void bsp_camera_clear_flag(void) {}
void vision_init(void) {}
int vision_process(void) { timer7.CNT=10; return 1; }
void dbg_init(void) {}
void dbg_on_frame(void) {}
dbg_mode_t dbg_mode(void) { return mode; }
static void frame(int lost) {
 m7_0_data.cam_err=0; m7_0_data.lane_status=lost?LANE_LOST:LANE_LONG_STRAIGHT;
 m7_0_data.lost_lane_flag=lost; app_camera_task();
}
int main(int argc,char **argv) {
 assert(argc==2); app_init();
 if(!strcmp(argv[1],"lost")) {
  app_set_enable(1);
  for(int i=0;i<300;i++) { frame(1); app_tick(); }
  assert(left_pwm==0 && right_pwm==0);
 } else if(!strcmp(argv[1],"startup")) {
  for(int i=0;i<300;i++) { frame(0); app_tick(); }
  app_set_enable(1); app_tick(); assert(left_pwm<=81 && right_pwm<=81);
 } else if(!strcmp(argv[1],"rollover")) {
  timer7.CNT=65530; frame(0); assert(app_get_vision_us()==16);
 } else if(!strcmp(argv[1],"camera")) {
  app_set_enable(1); frame(0); for(int i=0;i<110;i++) app_tick();
  assert(left_pwm==0 && right_pwm==0);
 } else if(!strcmp(argv[1],"restart")) {
  app_set_enable(1); for(int i=0;i<300;i++) { frame(0); app_tick(); }
  app_set_enable(0); app_set_enable(1); frame(0); app_tick();
  assert(left_pwm<=81 && right_pwm<=81);
 } else if(!strcmp(argv[1],"latch")) {
  app_set_enable(1); frame(0); for(int i=0;i<110;i++) app_tick();
  for(int i=0;i<100;i++) { frame(0); app_tick(); }
  assert(!app_is_enabled() && left_pwm==0 && right_pwm==0);
 } else if(!strcmp(argv[1],"motor")) {
  mode=DBG_TEST_LEFT; app_set_enable(1);
  for(int i=0;i<300;i++) app_tick();
  assert(left_pwm==2500 && right_pwm==0);
  mode=DBG_TEST_RIGHT; app_tick(); assert(left_pwm==0 && right_pwm==2500);
  mode=DBG_TEST_BOTH; app_tick(); assert(left_pwm==2500 && right_pwm==2500);
  app_set_enable(0); app_tick(); assert(left_pwm==0 && right_pwm==0);
 } else return 2;
 puts("PASS"); return 0;
}
