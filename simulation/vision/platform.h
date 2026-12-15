#ifndef PLATFORM_H
#define PLATFORM_H

/* ============================================================
 * platform.h  —— 仿真(PC)平台的“硬件替身”
 * 作用：告诉视觉算法“图像有多大、图像数组在哪”。
 * 实车(CH32V307)上，这两件事由逐飞库的
 *   zf_device_mt9v03x_dvp.h 提供；
 * 电脑上没有摄像头，就用固定大小的内存数组代替。
 * ============================================================ */

#include <stdint.h>
#include <string.h>
#include <math.h>
#include <limits.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdio.h>

/* MT9V03X 总钻风灰度摄像头分辨率：宽188 高120 */
#ifndef MT9V03X_W
#define MT9V03X_W 188
#endif
#ifndef MT9V03X_H
#define MT9V03X_H 120
#endif

/* 一帧灰度图像，定义在 sim_port.c 里 */
extern uint8_t mt9v03x_image[MT9V03X_H][MT9V03X_W];


/* 兼容逐飞库的类型别名（实车上由 zf_common_typedef.h 提供） */
typedef uint8_t  uint8;
typedef int8_t   int8;
typedef uint16_t uint16;
typedef int16_t  int16;
typedef uint32_t uint32;
typedef int32_t  int32;

#endif /* PLATFORM_H */
