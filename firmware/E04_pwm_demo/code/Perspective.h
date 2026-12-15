#ifndef PERSPECTIVE_H_
#define PERSPECTIVE_H_

/* Perspective.h —— 逆透视（斜视图 -> 俯视图）
 * 原始工程用 uint8_t* PerImg_ip[120][188]（32位机上 90KB），
 * CH32V307 只有 64KB RAM，放不下。
 * 这里改成统一取点函数 ipm_pixel(row,col)：
 *   仿真：默认精确指针表，也可切到 LUT 模式验证实车行为；
 *   实车：查表+线性插值（Flash 约15KB，RAM 0）。 */

#include <stdint.h>
#include "platform.h"

#define USED_ROW    MT9V03X_H
#define USED_COL    MT9V03X_W
#define RESULT_ROW  MT9V03X_H
#define RESULT_COL  MT9V03X_W

void ImagePerspective_Init(void);
uint8_t ipm_pixel(int row, int col);
#define IPM_PIXEL(row, col) ipm_pixel((row), (col))
void ipm_set_exact(int exact);

#endif /* PERSPECTIVE_H_ */
