#ifndef BSP_CAMERA_H
#define BSP_CAMERA_H

/* 摄像头：逐飞 MT9V03X DVP 驱动封装 */
uint8 bsp_camera_init(void);   /* 返回 0 表示成功 */
int   bsp_camera_frame_ready(void);
void  bsp_camera_clear_flag(void);

#endif
