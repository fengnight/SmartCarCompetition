#include "Perspective.h"
#include "ipm_lut.h"

/* ============================================================
 * Perspective.c（实车 CH32V307 版）
 * ------------------------------------------------------------
 * 逆透视映射已经离线算好，存成 ipm_lut.h 里的采样表：
 *   - 表的每个元素是 (原图行, 原图列)，每 3 列采一个点；
 *   - 取点时在两个采样点之间做整数线性插值；
 *   - 精度约 1 像素（仿真里已用 63 张实图对比验证：
 *     与精确逆透视平均差 0.78 像素）。
 * 占用：Flash 约 15KB，RAM 0 字节（const 数据在 Flash）。
 * ============================================================ */

void ImagePerspective_Init(void)
{
    /* 表是编译期常量，不需要运行时初始化。
     * 保留这个函数是为了和仿真/原工程接口一致。 */
}

uint8_t ipm_pixel(int row, int col)
{
    if (row < 0 || row >= RESULT_ROW || col < 0 || col >= RESULT_COL) return 0;

    int b = col / IPM_LUT_STEP;
    int f = col % IPM_LUT_STEP;
    const uint8_t *p0 = ipm_lut[row][b];
    const uint8_t *p1 = ipm_lut[row][b + 1];

    /* 255 表示该目标点不在摄像头画面内，按黑色处理 */
    if (p0[0] == 255 || p1[0] == 255) return 0;

    int sr = ((int)p0[0] * (IPM_LUT_STEP - f) + (int)p1[0] * f) / IPM_LUT_STEP;
    int sc = ((int)p0[1] * (IPM_LUT_STEP - f) + (int)p1[1] * f) / IPM_LUT_STEP;
    return mt9v03x_image[sr][sc];
}
