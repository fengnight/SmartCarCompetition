#include "Perspective.h"
#include "ipm_lut.h"
#include <math.h>

/* Perspective.c（电脑仿真版）：相机标定 + 畸变 + 单应性矩阵，全部保留原值。
 * 精确模式：建 PerImg_ip 指针表（与原始算法逐像素一致）；
 * LUT 模式：用实车同款采样表，用来提前验证实车行为。 */

static uint8_t *PerImg_ip[RESULT_ROW][RESULT_COL];
static uint8_t BlackColor = 0;
static int g_use_exact = 1;
void ipm_set_exact(int exact) { g_use_exact = exact ? 1 : 0; }

static double cameraMatrix[3][3] = {
    {148.404692, 0.000000, 96.738556},
    {0.000000, 151.874202, 50.592531},
    {0.000000, 0.000000, 1.000000}
};
static double distCoeffs[5] = { -1.101773, 1.298787, -0.006304, 0.004262, -0.684578 };
static int move_xy[2] = { 0, -9 };

static double change_un_Mat[3][3] = {
    {0.333333, -0.380787, 34.597222},
    {0.000000, 0.121528, 8.958333},
    {0.000000, -0.004051, 0.701389}
};

static void find_xy(int x, int y, int local[2])
{
    double fx = cameraMatrix[0][0], fy = cameraMatrix[1][1];
    double ux = cameraMatrix[0][2], uy = cameraMatrix[1][2];
    double k1 = distCoeffs[0], k2 = distCoeffs[1], k3 = distCoeffs[4];
    double p1 = distCoeffs[2], p2 = distCoeffs[3];

    double xCorrected = (x - ux) / fx;
    double yCorrected = (y - uy) / fy;
    double r2 = xCorrected * xCorrected + yCorrected * yCorrected;
    double deltaRa = 1. + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
    double deltaTx = 2. * p1 * xCorrected * yCorrected + p2 * (r2 + 2. * xCorrected * xCorrected);
    double deltaTy = p1 * (r2 + 2. * yCorrected * yCorrected) + 2. * p2 * xCorrected * yCorrected;
    double xDistortion = xCorrected * deltaRa + deltaTx;
    double yDistortion = yCorrected * deltaRa + deltaTy;
    xDistortion = xDistortion * fx + ux;
    yDistortion = yDistortion * fy + uy;

    if (yDistortion >= 0 && yDistortion < USED_ROW && xDistortion >= 0 && xDistortion < USED_COL) {
        local[0] = (int)yDistortion;
        local[1] = (int)xDistortion;
    } else {
        local[0] = -1;
        local[1] = -1;
    }
}

static void find_xy1(int x, int y, int local[2])
{
    double d = change_un_Mat[2][0] * x + change_un_Mat[2][1] * y + change_un_Mat[2][2];
    int local_x = (int)((change_un_Mat[0][0] * x + change_un_Mat[0][1] * y + change_un_Mat[0][2]) / d);
    int local_y = (int)((change_un_Mat[1][0] * x + change_un_Mat[1][1] * y + change_un_Mat[1][2]) / d);
    if (local_x >= 0 && local_y >= 0 && local_x < RESULT_COL && local_y < RESULT_ROW) {
        local[0] = local_y;
        local[1] = local_x;
    } else {
        local[0] = -1;
        local[1] = -1;
    }
}

void ImagePerspective_Init(void)
{
    for (int i = 0; i < RESULT_ROW; i++) {
        for (int j = 0; j < RESULT_COL; j++) {
            int local_xy[2] = { -1, -1 };
            find_xy1(j, i, local_xy);
            if (local_xy[0] != -1) {
                int local_xy1[2] = { -1, -1 };
                find_xy(local_xy[1] - move_xy[0], local_xy[0] - move_xy[1], local_xy1);
                PerImg_ip[i][j] = (local_xy1[0] != -1)
                    ? &mt9v03x_image[local_xy1[0]][local_xy1[1]] : &BlackColor;
            } else {
                PerImg_ip[i][j] = &BlackColor;
            }
        }
    }
}

static uint8_t lut_pixel(int row, int col)
{
    int b = col / IPM_LUT_STEP;
    int f = col % IPM_LUT_STEP;
    const uint8_t *p0 = ipm_lut[row][b];
    const uint8_t *p1 = ipm_lut[row][b + 1];
    if (p0[0] == 255 || p1[0] == 255) return 0;
    int sr = ((int)p0[0] * (IPM_LUT_STEP - f) + (int)p1[0] * f) / IPM_LUT_STEP;
    int sc = ((int)p0[1] * (IPM_LUT_STEP - f) + (int)p1[1] * f) / IPM_LUT_STEP;
    return mt9v03x_image[sr][sc];
}

uint8_t ipm_pixel(int row, int col)
{
    if (row < 0 || row >= RESULT_ROW || col < 0 || col >= RESULT_COL) return 0;
    if (g_use_exact) return *PerImg_ip[row][col];
    return lut_pixel(row, col);
}
