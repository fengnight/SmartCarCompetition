#include "zf_common_headfile.h"
#include "bsp_camera.h"

uint8 bsp_camera_init(void)
{
    return mt9v03x_init();
}

int bsp_camera_frame_ready(void)
{
    return mt9v03x_finish_flag ? 1 : 0;
}

void bsp_camera_clear_flag(void)
{
    mt9v03x_finish_flag = 0;
}
