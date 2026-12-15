#define main app_test_main
#include "test_app.c"
#undef main
#define MT9V03X_W 188
#define MT9V03X_H 120
static uint8 mt9v03x_image[120][188];
static int l_edge_x[120],r_edge_x[120],center_x[120],start_y;
static struct { int x,y; } tgt_point[3];
static uint8 ipm_pixel(int y,int x) { (void)y; (void)x; return 32; }
static void debug_send_buffer(const uint8 *b,uint16 n) { (void)b; (void)n; }
int dbg_get_fps(void) { return 50; }
#ifndef BT_SOURCE
#define BT_SOURCE "../firmware/E04_pwm_demo/code/bt_link.c"
#endif
#include BT_SOURCE
int main(int argc,char **argv) {
 assert(argc==2); app_init(); bt_link_init();
 if(!strcmp(argv[1],"source")) {
  mt9v03x_image[0][0]=240; assert(bt_img_sample(0,0)==32);
  bt_link_command('s'); assert(bt_img_sample(0,0)==240);
 } else if(!strcmp(argv[1],"overflow")) {
  s_src=0; s_half=0;
  for(int y=0;y<120;y++) for(int x=0;x<188;x++) mt9v03x_image[y][x]=(x%2)*240;
  bt_build_view(); assert(!s_img_active && s_dropped==1);
 } else if(!strcmp(argv[1],"half")) {
  s_src=0; s_half=1;
  for(int y=0;y<120;y++) for(int x=0;x<188;x++) mt9v03x_image[y][x]=((x/2)%2)*240;
  bt_build_view(); assert(s_img_active && s_img_len==5640);
 } else if(!strcmp(argv[1],"overlay")) {
  l_edge_x[0]=12; bt_build_view(); l_edge_x[0]=99;
  s_on=1; s_head_sent=1; s_img_next=s_img_chunk_total;
  bt_link_task(); assert(s_tx[5]==12);
 } else return 2;
 puts("PASS"); return 0;
}
