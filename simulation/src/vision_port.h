#ifndef VISION_PORT_H
#define VISION_PORT_H

/* 视觉模块对外的三个小接口（仿真和实车各自实现一份） */
void vision_init(void);          /* 开机初始化一次 */
int  vision_process(void);       /* 处理一帧，返回 cam_err_updated */

#endif /* VISION_PORT_H */
