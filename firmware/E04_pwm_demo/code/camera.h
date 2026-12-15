#ifndef CAMERA_H
#define CAMERA_H

/* camera.h —— 视觉算法总头（仿真 / 实车 通用）
 * 相对 4bb7 原版只改“指向硬件”的部分：
 *   main_0.h -> platform.h；SCUT_IMAGE_W/H -> MT9V03X_W/H；
 *   逆透视指针表 -> IPM_PIXEL(row,col)；去掉 binary_image 大数组。
 * 算法阈值、搜线、误差计算全部未动。 */

#include "platform.h"
#include <stdbool.h>
#include <limits.h>
#include "common_var.h"
#include "Perspective.h"

#define LINE_MAX_LEN (180)
#define SOBEL_THRES 30
#define TRACK_FAR_1 track_far_1
#define TRACK_FAR_2 track_far_2
#define VERTICAL_DY 4
#define HORIZONTAL_DX 4

#define SEARCH_START_Y (MT9V03X_H-4)
#define LOST_CNT_MAX_Y 7
#define LOST_CNT_MAX_X 7
#define RATIO_X_THRES ratio_thres
#define RATIO_Y_THRES ratio_thres
#define BLACK_THRES (RATIO_X_THRES * black_thres)

/* 可调参数：仿真在 params.c / 实车在 code/params.c */
extern int   ratio_thres;
extern int   black_thres;
extern int   track_far_1;
extern int   track_far_2;
extern int   circle_center_delay;
extern int   n_break_area;
extern float track_ratio;

#define HALF_SEARCH_WIDTH 15
#define ERR_BETWEEN_LINE 10
#define LANE_MAX_WIDTH 25
#define LANE_MIN_WIDTH 3
#define DIAG_THRES 2
#define CIRCLE_SEARCH_START_Y (1)
#define CIRCLE_SEARCH_STOP_Y (MT9V03X_H-10)

typedef enum {
    BINARY_NONE = 0, BINARY_LEFT = 1, BINARY_RIGHT = 2,
    BINARY_TOP = 3, BINARY_BOTTOM = 4, BINARY_BORDER = 5, BINARY_SEARCHED = 6
} Binary_Type;

typedef enum {
    SERACH_INTENSION_NORMOL = 0,
    SERACH_INTENSION_LEFT = -4,
    SERACH_INTENSION_RIGHT = 4
} Search_intension_t;

extern Search_intension_t circle_search_intension;

struct point { int x; int y; };
struct point create_point(int x, int y);

struct Line { struct point line[LINE_MAX_LEN]; int len; };
extern struct Line center_line;
extern float center_exact_lenth;
extern float exact_len_1, exact_len_2;
extern int tracked_point;

extern int l_edge_x[MT9V03X_H], r_edge_x[MT9V03X_H], center_x[MT9V03X_H];
extern int center_x_cnt, center_x_all_err;
extern int turn_top_y[MT9V03X_W], turn_bottom_y[MT9V03X_W], turn_y[MT9V03X_W];
extern int center_end_row, turn_left_start_col, turn_right_start_col, turn_left_end_col, turn_right_end_col;
extern int l_center_len, r_center_len;
extern int lost_lane_flag;
extern int start_y;
extern struct point tgt_point[3];
extern CircleType_t possible_circle_type;

void image_process(void);
void binary_clear(void);

#endif /* CAMERA_H */
