#include "camera.h"

/* 视觉算法可调参数（原工程在 flash.c 中定义，这里给出同样的初值）。
 * 调参改这里即可，仿真和实车各一份、数值保持一致。 */
int   ratio_thres       = 160;   /* 差比和阈值，越大越不敏感 */
int   black_thres       = 100;   /* 黑点判定阈值 */
int   track_far_1       = 55;    /* 第一预瞄行 */
int   track_far_2       = 70;    /* 第二预瞄行 */
int   circle_center_delay = 10;  /* 环岛中心延时 */
int   n_break_area      = 1;     /* 断路区域个数（仿真用不到） */
float track_ratio       = 0.2f;  /* 双预瞄点权重 */
