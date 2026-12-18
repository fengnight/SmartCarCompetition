#include "camera.h"
#include "ring_vision.h"
#include "corner.h"
#include "ring_ctrl.h"

/* 视觉算法是纯计算，优化等级对帧率影响很大。
 * 逐飞工程默认 -O0，这里单独把这个文件开到 -O2（GCC 支持）。
 * MSVC 下该 pragma 会被忽略（有 __GNUC__ 保护）。 */
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O2")
#endif


// 构造函数
struct point create_point(int x, int y) {
    struct point p;
    p.x = x;
    p.y = y;
    return p;
}


//函数声明

//图片声明


/*
* @brief 大津法二值化
*/

/*
 * @brief 动态确定蓝色的阈值
 * @note 主要为了防止搜线搜到黑色。原理：直方图中，应该有少量黑色，大量蓝色，少量白色，取直方图最大点以下的一定是黑色
*/

/*
 * @brief 全图索贝尔
 *
 */

/*
* @brief 全图差比和法二值化
*/

/*
* @brief 索贝尔判断是不是边缘
* @param row 行坐标
* @param col 列坐标
* @return 255表示是边缘，1表示不是边缘
*/
/*
* @brief 索贝尔只保留水平方向算子
* @param row 行坐标
* @param col 列坐标
* @param threshold 边缘检测阈值(20)
* @return BINARY_XXX
*/
/*
* @brief 索贝尔只保留垂直方向算子
* @param row 行坐标
* @param col 列坐标
* @param threshold 边缘检测阈值(20)
* @return BINARY_XXX
*/


/*
* @brief 差比和判断是不是边缘
* @param i 行坐标
* @param j 列坐标
* @return 255表示是边缘，1表示不是边缘
*/
uint8_t ratio_judge(uint8_t i, uint8_t j)
{
    // 差比和边缘检测参数
    int k = 0;//1024;       // 分母调节参数
    int threshold = 150; // 边缘检测阈值
    int gx = 0, gy = 0;
    {
        int denominator = IPM_PIXEL(i, j - 1) + IPM_PIXEL(i, j + 1) + k;
        if (denominator == 0) gx = 0x7f7f7f7f; // 防止除零
        else gx = ((IPM_PIXEL(i, j + 1) - IPM_PIXEL(i, j - 1)) << 10) / denominator;
    }
    {
        int denominator = IPM_PIXEL(i + 1, j) + IPM_PIXEL(i - 1, j) + k;
        if (denominator == 0) gy = 0x7f7f7f7f; // 防止除零
        else gy = ((IPM_PIXEL(i + 1, j) - IPM_PIXEL(i - 1, j)) << 10) / denominator;
    }
    int edge_strength = abs(gx) + abs(gy);
    return (edge_strength >= threshold) ? 255 : 1;
}

/*
* @brief 水平方向差比和判断是不是边缘
* @param i 行坐标
* @param j 列坐标
* @param threshold 边缘检测阈值(75)
* @return BINARY_XXX
* @note 内部调用
*/
static inline uint8_t ratio_x_judge(uint8_t i, uint8_t j)
{
    register const int left_pixel = IPM_PIXEL(i, j - 2), right_pixel = IPM_PIXEL(i, j + 2);
    const int numerator = (left_pixel - right_pixel) << 10;
    const int tmp = RATIO_X_THRES * (left_pixel + right_pixel);
    if (tmp < BLACK_THRES) return BINARY_SEARCHED;
    if (numerator > tmp) return BINARY_RIGHT;
    if (numerator < -tmp) return BINARY_LEFT;
    return BINARY_SEARCHED;
}
/*
* @brief 垂直方向差比和判断是不是边缘
* @param i 行坐标
* @param j 列坐标
* @param threshold 边缘检测阈值(75)
* @note 内部调用
*/
static inline uint8_t ratio_y_judge(uint8_t i, uint8_t j)
{
    register const int up_pixel = IPM_PIXEL(i - 2, j), down_pixel = IPM_PIXEL(i + 2, j);
    const int numerator = (up_pixel - down_pixel) << 10;
    const int tmp = RATIO_Y_THRES * (down_pixel + up_pixel);
    if (tmp < BLACK_THRES) return BINARY_SEARCHED;
    if (numerator > tmp) return BINARY_BOTTOM;
    if (numerator < -tmp) return BINARY_TOP;
    return BINARY_SEARCHED;
}


void binary_clear(void)
{
    memset(l_edge_x, -1, sizeof(l_edge_x));
    memset(r_edge_x, -1, sizeof(r_edge_x));
    memset(center_x, -1, sizeof(center_x));
    memset(turn_y, -1, sizeof(turn_y));
    memset(turn_top_y, -1, sizeof(turn_top_y));
    memset(turn_bottom_y, -1, sizeof(turn_bottom_y));
    turn_left_end_col = -1, turn_right_end_col = -1;
    center_end_row = MT9V03X_H;
}

/*
* @brief 获取某点数据
* @param img 图像
* @param x 目标点x坐标
* @param y 目标点y坐标
* @return 254:边界返回，255：sobel边缘，1：无边缘
*/
uint8_t AT(int x, int y)
{
    if (y < 1 || y > MT9V03X_H - 3 || x < 1 || x > MT9V03X_W - 2)//越界判断
    {
        return 254;//上下边界返回，不搜了//左右边界方便起见嫁过来了
    }
    //if (y > BORDER_K1 * x + BORDER_B1 || y > BORDER_K2 * x + BORDER_B2)
    {
        //return 254;
    }
    return ratio_judge(y, x);/*sobel_judge(y, x);*///输入本来就是y,x
}
/*
* @brief 获取某点X方向数据
* @param img 图像
* @param x 目标点x坐标
* @param y 目标点y坐标
* @return BINARY_LEFT:左边界，BINARY_RIGHT:右边界，BINARY_NONE:无边界,BINARY_BORDER:边缘
*/
static inline uint8_t AT_X(int x, int y)
{
    if (y < 2 || y > MT9V03X_H - 4 || x < 2 || x > MT9V03X_W - 3)//越界判断
    {
        return BINARY_BORDER;
    }
    //if (IPM_PIXEL(y, x) == 0) { return BINARY_BORDER; }
    /*if (y > BORDER_K1 * x + BORDER_B1 || y > BORDER_K2 * x + BORDER_B2)
    {
        return BINARY_BORDER;
    }*/
    //return sobel_x_judge(y, x, SOBEL_THRES);
    return ratio_x_judge(y, x);
}
/*
* @brief 获取某点Y方向数据
* @param img 图像
* @param x 目标点x坐标
* @param y 目标点y坐标
* @return BINARY_TOP:上边界，BINARY_BOTTOM:下边界，BINARY_NONE:无边界,BINARY_BORDER:边缘
*/
static inline uint8_t AT_Y(int x, int y)
{
    if (y < 2 || y > MT9V03X_H - 4 || x < 2 || x > MT9V03X_W - 3)//越界判断
    {
        return BINARY_BORDER;
    }
    //if (IPM_PIXEL(y, x) == 0) { return BINARY_BORDER; }
    /*if (y > BORDER_K1 * x + BORDER_B1 || y > BORDER_K2 * x + BORDER_B2)
    {
        return BINARY_BORDER;
    }*/
    //return sobel_y_judge(y, x, SOBEL_THRES);
    return ratio_y_judge(y, x);
}

/*
* @brief 处理水平方向数据
*
*/
static inline void get_horizontal_data(uint8_t row, int* lx, int* rx, int last_l, int last_r, int last_center, const int half_width)
{
    if (last_l == -1 && last_r == -1) return;
    // 边界条件处理（使用位运算消除分支）
    last_l = (last_l == -1) ? (last_r - 4) : last_l;
    last_r = (last_r == -1) ? (last_l + 4) : last_r;

    //const int target = last_center; // 寄存器存储
    int l_err = INT_MAX, r_err = INT_MAX;
    int best_lx = *lx, best_rx = *rx;
    int start = fast_max(last_l - half_width, 0), end = fast_min(last_r + half_width, MT9V03X_W);
    uint8_t val = 0;
    int abs_diff, diff, cond;//临时变量纪录偏差
    for (register int i = start; i < end; i++)
    {
        val = AT_X(i, row);
        if (val == BINARY_LEFT)
        {
            diff = i - last_center;
            abs_diff = (diff ^ (diff >> 31)) - (diff >> 31); // 无分支绝对值//fast_abs_int(i - target);
            cond = abs_diff < l_err;
            l_err = cond ? abs_diff : l_err;
            best_lx = cond ? i : best_lx;
        }
        else if (val == BINARY_RIGHT)
        {
            diff = i - last_center;
            abs_diff = (diff ^ (diff >> 31)) - (diff >> 31); // 无分支绝对值//fast_abs_int(i - target);
            cond = abs_diff < r_err;
            r_err = cond ? abs_diff : r_err;
            best_rx = cond ? i : best_rx;
        }
    }
    *lx = best_lx; *rx = best_rx;
}

/*
* @brief 处理垂直方向数据
*/
static inline void get_vertical_data(uint8_t col, int* ty, int* by, int last_t, int last_b, int last_mid, const int up_half_width, const int down_half_width)
{
    (void)last_mid; /* Reserved by the shared search interface. */
    if (last_t == -1 && last_b == -1) return;

    // 边界条件处理（无分支优化）
    last_t = (last_t == -1) ? (last_b - 4) : last_t;
    last_b = (last_b == -1) ? (last_t + 4) : last_b;

    //const int target = last_mid; // 寄存器存储
    int t_err = INT_MAX, b_err = INT_MAX;
    int best_ty = *ty, best_by = *by;
    int start = fast_max(last_t - up_half_width, 0), end = fast_min(last_b + down_half_width, MT9V03X_H);
    uint8_t val = 0;
    int abs_diff, diff, cond; // 临时变量存储中间结果

    for (register int i = start; i < end; i++)
    {
        val = AT_Y(col, i);
        if (val == BINARY_TOP)
        {
            diff = i - last_t;
            abs_diff = (diff ^ (diff >> 31)) - (diff >> 31); // 无分支绝对值
            cond = abs_diff < t_err;
            t_err = cond ? abs_diff : t_err;
            best_ty = cond ? i : best_ty;
        }
        else if (val == BINARY_BOTTOM)
        {
            diff = i - last_b;
            abs_diff = (diff ^ (diff >> 31)) - (diff >> 31); // 无分支绝对值
            cond = abs_diff < b_err;
            b_err = cond ? abs_diff : b_err;
            best_by = cond ? i : best_by;
        }
    }
    *ty = best_ty; *by = best_by;
}


/*
 * @brief 寻找起始点函数,负责寻找起始点（初步计划按照CCD思路）
 * @param y 起始点的y坐标
 * @param *lx 左边线起始点
 * @param *rx 右边线起始点
 * @param *last_start_x 上一次的起始点
 * @param left_x 左边边界
 * @param right_x 右边边界
 * @return 0:寻找失败，1:成功
 * @note 无
*/
uint8_t get_start_point(uint8_t y, int* lx, int* rx, int* last_start_x, uint8_t left_x, uint8_t right_x)
{
    int tmpl = -1024, tmpr = -1024;//临时变量,记录当前的lx和rx
    int min_error = 0x7f7f7f7f;//记录当前最接近的lx和rx的角度
    bool is_white_line = false;//当前是否是白线
    register uint8_t i;

    //int left, right, now;

    *lx = -1, * rx = -1;//防止没搜到

    for (i = left_x; i < right_x; i++)
    {
        uint8_t now_pixel = AT_X(i, y);
        if (now_pixel == BINARY_BORDER) { continue; }
        //left = IPM_PIXEL(y, i - 1);
        //right = IPM_PIXEL(y, i + 1);
        //now = IPM_PIXEL(y, i);
        if (is_white_line == false)//在黑
        {
            if (now_pixel == BINARY_LEFT)
            {
                tmpl = i;
                is_white_line = true;
                //i += LANE_MIN_WIDTH;//防止噪点干扰//还是会有噪点
                i++;
            }
        }
        else
        {
            if (i - tmpl > LANE_MAX_WIDTH)//太远了，可能是噪声
            {
                is_white_line = false;
                i = tmpl + 1;//回退
                continue;
            }
            if (now_pixel == BINARY_RIGHT)
            {
                tmpr = i;
                is_white_line = false;
                if (i - tmpl < LANE_MIN_WIDTH)
                {
                    continue;
                }
                //更新
                if (fast_abs(((tmpl + tmpr) >> 1) - *last_start_x) < min_error)
                {
                    min_error = fast_abs(((tmpl + tmpr) >> 1) - *last_start_x);
                    *lx = tmpl;
                    *rx = tmpr;
                }
            }
        }
    }
    if (*lx == -1 || *rx == -1)//没搜到线（可能是起点在白线上）
    {
        //*last_start_x = MT9V03X_W / 2;//归中
        *lx = *rx = -1;
#ifdef MAO_LOG_ENABLE
        mao_log("start point not found y=%d\n", y);
#endif
        return 0;
    }
    //更新倾向点
    *last_start_x = (*lx + *rx) >> 1;

    *lx = *last_start_x;//从中间开始，从越变点开始容易丢失
    *rx = *last_start_x + 1;
    //向左寻找搜线起始点
    uint8_t now_pixel = AT_X(*lx, y);;
    while (now_pixel != BINARY_LEFT && now_pixel != BINARY_BORDER) { *lx -= 1; now_pixel = AT_X(*lx, y); }//找到左边界
    //向右寻找搜线起始点
    now_pixel = AT_X(*rx, y);
    while (now_pixel != BINARY_RIGHT && now_pixel != BINARY_BORDER) { *rx += 1; now_pixel = AT_X(*rx, y); }//找到右边界

#ifdef MAO_LOG_ENABLE
    mao_log("found start point:%d %d, y=%d\n", *lx, *rx, y);
#endif
    return 1;
}


/*
* @brief 计算中心线,要求左右边线差距不大
* @note 因为左右边线差距很小，所以根据左右边线数组，直接通过均值来计算中心线
* todo:移除goleft和goright参数
*/
void get_center_line(uint8_t start_y, uint8_t dy, uint8_t* go_left, uint8_t* go_right)
{
    center_x_cnt = 0;
    center_x_all_err = 0;

    int _min_x = INT_MAX, _max_x = 0;
    int _cnt_go_left = 0, _cnt_go_right = 0;
    //lost_cnt巡线用,lost_cnt_stop判断是否该结束(专门卡断断续续的点);
    int lost_cnt = 0, tmp = 0, lost_cnt_stop = 0;
    center_end_row = start_y;
    int last_dx = 0, last_x = 0;
    if (l_edge_x[start_y] == -1 && r_edge_x[start_y] == -1)
    {
        return;
    }
    else
    {
        center_x[start_y] = (l_edge_x[start_y] + r_edge_x[start_y]) >> 1;
    }
    for (register int i = start_y - dy; i > 0; i -= dy)
    {
        const int last_ptr = i + dy * (lost_cnt + 1);//局部变量优化
        const int last_l = l_edge_x[last_ptr], last_r = r_edge_x[last_ptr], last_center = center_x[last_ptr];
        get_horizontal_data(i, &l_edge_x[i], &r_edge_x[i]
            , last_l, last_r
            , last_center + circle_search_intension//加入巡线引导
            , HALF_SEARCH_WIDTH + fast_abs(circle_search_intension) * 2);
        /* Record actual detections before center-line extrapolation. */
        if (start_y - i <= TRACK_FAR_1) {
            /* 近处那一行单独记一份：入环打角时远端经常是空的，
             * 入环完成判定和环内贴线都用近处这条。 */
            if (ring_frame.near_left < 0 && l_edge_x[i] >= 0)
                ring_frame.near_left = l_edge_x[i];
            if (ring_frame.near_right < 0 && r_edge_x[i] >= 0)
                ring_frame.near_right = r_edge_x[i];
            ring_frame.left = l_edge_x[i];
            ring_frame.right = r_edge_x[i];
        }
        if (l_edge_x[i] != -1 && r_edge_x[i] != -1)
        {
            tmp = (l_edge_x[i] + r_edge_x[i]) >> 1;//中点
            last_x = last_center + last_dx;//获取期望位置
            //if (abs(tmp - last_x) > ERR_BETWEEN_LINE * (lost_cnt + 1));//好像不会出现这种情况
            if (l_edge_x[i] > r_edge_x[i] || r_edge_x[i] - l_edge_x[i] < LANE_MIN_WIDTH)
            {//相较于上一行差距太大或者左右颠倒或者过小
                l_edge_x[i] = last_l;
                r_edge_x[i] = last_r;
                lost_cnt++;//增加丢失计数，但不计入中线
                lost_cnt_stop++;
                if (lost_cnt_stop > LOST_CNT_MAX_Y)
                {
#ifdef MAO_LOG_ENABLE
                    mao_log("center_stop:lost\n");
#endif // MAO_LOG_ENABLE
                    break;
                }
            }
            else if (r_edge_x[i] - l_edge_x[i] > LANE_MAX_WIDTH)//左右差距太大//跟踪接近的一边边线
            {
                if (fast_abs(last_x - l_edge_x[i]) > fast_abs(last_x - r_edge_x[i])
                    && fast_abs(last_x - l_edge_x[i]) < 10)//防止偏差太大
                {//左边线更接近中心线
                    center_x[i] = l_edge_x[i];//这里不需要更新min和max,既然是继承，那一定不会更新
                    center_x_cnt++;
                    lost_cnt_stop--;//防止断断续续一直连零碎的点
                    if (lost_cnt_stop < 0) lost_cnt_stop = 0;
                    lost_cnt = 0;
                }
                else if (fast_abs(last_x - r_edge_x[i]) < 10)
                {//右边线更接近中心线
                    center_x[i] = r_edge_x[i];
                    center_x_cnt++;
                    lost_cnt_stop--;//防止断断续续一直连零碎的点
                    if (lost_cnt_stop < 0) lost_cnt_stop = 0;
                    lost_cnt = 0;
                }
                else {//按照丢线处理
                    l_edge_x[i] = last_l;
                    r_edge_x[i] = last_r;
                    lost_cnt++;//增加丢失计数，但不计入中线
                    lost_cnt_stop++;
                    if (lost_cnt_stop > LOST_CNT_MAX_Y)
                    {
#ifdef MAO_LOG_ENABLE
                        mao_log("center_stop:big diff\n");
#endif // MAO_LOG_ENABLE
                        break;
                    }
                }
            }
            else//正常情况
            {
                lost_cnt_stop--;//防止断断续续一直连零碎的点
                if (lost_cnt_stop < 0) lost_cnt_stop = 0;
                lost_cnt = 0;

                center_end_row = i;
                center_x[i] = tmp;
                center_x_cnt++;
                if (last_center != -1)
                {
                    last_dx = center_x[i] - last_center;//计算期望偏移量
                    center_x_all_err += last_dx;//更新偏移量总和
                    //判断是否斜线
                    (last_dx < -DIAG_THRES) ? _cnt_go_left++ :
                        ((last_dx > DIAG_THRES) ? _cnt_go_right++ : 0);
                    //更新min和max
                    if (center_x[i] < _min_x) {
                        _min_x = center_x[i];
                    }
                    if (center_x[i] > _max_x) {
                        _max_x = center_x[i];
                    }
                }
                else
                {
                    last_dx = 0;
                }
            }
        }
        else {
            lost_cnt++;//增加丢失计数，但不计入中线
            lost_cnt_stop++;
            if (lost_cnt_stop > LOST_CNT_MAX_Y)
            {
#ifdef MAO_LOG_ENABLE
                mao_log("center_stop:3\n");
#endif // MAO_LOG_ENABLE
                break;
            }
        }
    }
#ifdef MAO_LOG_ENABLE
    mao_log("cnt_go_left:%d cnt_go_right:%d\n", cnt_go_left, cnt_go_right);
#endif
    //mao_log("min_x:%d max_x:%d\n", _min_x, _max_x);
    *go_left = _cnt_go_left; *go_right = _cnt_go_right;
    return;
}
/*
* @brief 计算左转的线
* @param start_x 起始点x坐标
* @param start_y 起始点y坐标
* @param dx 搜索步长
* @param search_mode 搜线范围选项，-1向上，0上下，1向下
* @return 左转线长度
* @note 函数中会根据start_y来决定是否返回左转或右转
*/
uint8_t get_left_turn_line(int start_x, int start_y, uint8_t dx, int search_mode)
{
    int ans = 0;//左转线长度(个数)(只算了正常情况，todo:改这里（检查）)
    //lost_cnt巡线用,lost_cnt_stop判断是否该结束;
    int lost_cnt = 0, tmp = 0, lost_cnt_stop = 0;
    turn_left_end_col = start_x;
    int last_dy = 0, last_y = 0;

    int _up_search, _down_search;
    if (search_mode < 0) { _up_search = HALF_SEARCH_WIDTH; _down_search = 0/*LANE_MIN_WIDTH * 2*/; }//向上
    else if (search_mode > 0) { _up_search = 0/*LANE_MIN_WIDTH * 2*/; _down_search = HALF_SEARCH_WIDTH; }//向下
    else { _up_search = HALF_SEARCH_WIDTH; _down_search = HALF_SEARCH_WIDTH; }//上下

    turn_top_y[start_x] = fast_max(0, start_y - 2 * LANE_MIN_WIDTH);
    turn_bottom_y[start_x] = start_y;
    turn_y[start_x] = (turn_bottom_y[start_x] + turn_top_y[start_x]) / 2;

    int _line_searched = 0;//是否搜索到水平线，用来

    for (int i = start_x - dx; i > 0; i -= dx)//向左边搜
    {
        const int last_ptr = i + dx * (lost_cnt + 1);//局部变量优化
        const int last_top = turn_top_y[last_ptr], last_bottom = turn_bottom_y[last_ptr], last_center = turn_y[last_ptr];
        if (_line_searched < 4) {
            get_vertical_data(i, &turn_top_y[i], &turn_bottom_y[i]
                , last_top, last_bottom
                , last_center
                , _up_search * 3, _down_search);
        }
        else {
            get_vertical_data(i, &turn_top_y[i], &turn_bottom_y[i]
                , last_top, last_bottom
                , last_center
                , _up_search, _down_search);
        }
        if (turn_top_y[i] != -1 && turn_bottom_y[i] != -1)
        {
            _line_searched++;
            tmp = (turn_top_y[i] + turn_bottom_y[i]) >> 1;
            last_y = last_center + last_dy;//获取期望位置
            //abs(tmp - last_y) > ERR_BETWEEN_LINE * (lost_cnt + 1) ||
            if (turn_top_y[i] > turn_bottom_y[i] || turn_bottom_y[i] - turn_top_y[i] < LANE_MIN_WIDTH)
            {//相较于上一行差距太大或者上下颠倒
                turn_top_y[i] = last_top;
                turn_bottom_y[i] = last_bottom;
                lost_cnt++;//增加丢失计数，但不计入中线
                lost_cnt_stop++;
                if (lost_cnt_stop > LOST_CNT_MAX_X)
                {
                    break;
                }
            }
            else if (turn_bottom_y[i] - turn_top_y[i] > LANE_MAX_WIDTH)//上下差距太大//跟踪接近的一边边线
            {
                if (fast_abs(last_y - turn_top_y[i]) > fast_abs(last_y - turn_bottom_y[i])
                    && fast_abs(last_y - turn_top_y[i]) < 10)//防止偏差太大
                {//上边线更接近中线
                    turn_y[i] = turn_top_y[i];
                }
                else if (fast_abs(last_y - turn_bottom_y[i]) < 10)
                {//下边线更接近中线
                    turn_y[i] = turn_bottom_y[i];
                }
                else//按照丢线处理
                {
                    turn_top_y[i] = last_top;
                    turn_bottom_y[i] = last_bottom;
                    lost_cnt++;//增加丢失计数，但不计入中线
                    lost_cnt_stop++;
                    if (lost_cnt_stop > LOST_CNT_MAX_X)
                    {
                        break;
                    }
                }
            }
            else//正常情况
            {
                lost_cnt_stop--;//防止断断续续一直连零碎的点
                if (lost_cnt_stop < 0) lost_cnt_stop = 0;
                lost_cnt = 0;
                if (ans == 0) { turn_left_start_col = i; }
                ans++;//记录左转线长度
                turn_left_end_col = i;
                turn_y[i] = tmp;
                if (last_center != -1)
                {
                    last_dy = turn_y[i] - last_center;//计算期望偏移量
                }
                else
                {
                    last_dy = 0;
                }
            }
        }
        else {
            lost_cnt++;//增加丢失计数，但不计入中线
            lost_cnt_stop++;
            if (lost_cnt_stop > LOST_CNT_MAX_X)
            {
                break;
            }
        }
    }
    return ans;
}

/*
* @brief 计算右转的线
* @param start_x 起始点x坐标
* @param start_y 起始点y坐标
* @param dx 搜索步长
* @param search_mode 搜线范围选项，-1向上，0上下，1向下
* @return 右转线长度
* @note 函数中会根据start_y来决定是否返回右转
*/
uint8_t get_right_turn_line(int start_x, int start_y, uint8_t dx, int search_mode)
{
    int ans = 0;//右转线长度(个数)(只算了正常情况，todo:改这里（检查）)
    //lost_cnt巡线用,lost_cnt_stop判断是否该结束;
    int lost_cnt = 0, tmp = 0, lost_cnt_stop = 0;
    turn_right_end_col = start_x;
    int last_dy = 0, last_y = 0;

    int _up_search, _down_search;
    if (search_mode < 0) { _up_search = HALF_SEARCH_WIDTH; _down_search = 0/*LANE_MIN_WIDTH * 2*/; }//向上
    else if (search_mode > 0) { _up_search = 0/*LANE_MIN_WIDTH * 2*/; _down_search = HALF_SEARCH_WIDTH; }//向下
    else { _up_search = HALF_SEARCH_WIDTH; _down_search = HALF_SEARCH_WIDTH; }//上下

    turn_top_y[start_x] = fast_max(0, start_y - 2 * LANE_MIN_WIDTH);
    turn_bottom_y[start_x] = start_y;
    turn_y[start_x] = (turn_bottom_y[start_x] + turn_top_y[start_x]) / 2;

    int _line_searched = 0;

    for (int i = start_x + dx; i < MT9V03X_W; i += dx)//向右边搜
    {
        const int last_ptr = i - dx * (lost_cnt + 1);//局部变量优化
        const int last_top = turn_top_y[last_ptr], last_bottom = turn_bottom_y[last_ptr], last_center = turn_y[last_ptr];
        if (_line_searched < 4) {
            get_vertical_data(i, &turn_top_y[i], &turn_bottom_y[i]
                , last_top, last_bottom
                , last_center
                , _up_search * 3, _down_search);
        }
        else {
            get_vertical_data(i, &turn_top_y[i], &turn_bottom_y[i]
                , last_top, last_bottom
                , last_center
                , _up_search, _down_search);
        }
        if (turn_top_y[i] != -1 && turn_bottom_y[i] != -1)
        {
            _line_searched++;
            tmp = (turn_top_y[i] + turn_bottom_y[i]) >> 1;
            last_y = last_center + last_dy;//获取期望位置
            //abs(tmp - last_y) > ERR_BETWEEN_LINE* (lost_cnt + 1) ||
            if (turn_top_y[i] > turn_bottom_y[i] || turn_bottom_y[i] - turn_top_y[i] < LANE_MIN_WIDTH)
            {//相较于上一行差距太大或者上下颠倒
                turn_top_y[i] = last_top;
                turn_bottom_y[i] = last_bottom;
                lost_cnt++;//增加丢失计数，但不计入中线
                lost_cnt_stop++;
                if (lost_cnt_stop > LOST_CNT_MAX_X)
                {
                    break;
                }
            }
            else if (turn_bottom_y[i] - turn_top_y[i] > LANE_MAX_WIDTH)//上下差距太大//跟踪接近的一边边线
            {
                if (fast_abs(last_y - turn_top_y[i]) > fast_abs(last_y - turn_bottom_y[i])
                    && fast_abs(last_y - turn_top_y[i]) < 10)//防止偏差太大
                {//上边线更接近中线
                    turn_y[i] = turn_top_y[i];
                }
                else if (fast_abs(last_y - turn_bottom_y[i]) < 10)
                {//下边线更接近中线
                    turn_y[i] = turn_bottom_y[i];
                }
                else//按照丢线处理
                {
                    turn_top_y[i] = last_top;
                    turn_bottom_y[i] = last_bottom;
                    lost_cnt++;//增加丢失计数，但不计入中线
                    lost_cnt_stop++;
                    if (lost_cnt_stop > LOST_CNT_MAX_X)
                    {
                        break;
                    }
                }
            }
            else//正常情况
            {
                lost_cnt_stop--;//防止断断续续一直连零碎的点
                if (lost_cnt_stop < 0) lost_cnt_stop = 0;
                lost_cnt = 0;

                if (ans == 0) { turn_right_start_col = i; }
                ans++;//记录右转线长度
                turn_right_end_col = i;
                turn_y[i] = tmp;
                if (last_center != -1)
                {
                    last_dy = turn_y[i] - last_center;//计算期望偏移量
                }
                else
                {
                    last_dy = 0;
                }
            }
        }
        else {
            lost_cnt++;//增加丢失计数，但不计入中线
            lost_cnt_stop++;
            if (lost_cnt_stop > LOST_CNT_MAX_X)
            {
                break;
            }
        }
    }
    return ans;
}
/*
* @brief 重整短线
* @return 重整后的点坐标，根据比例重整
* @note 内部调用
* @note 停用
*/
/* ★【移植适配】原写作 plain `inline`。
 *   C11 里 plain `inline` 只提供【内联定义】，不产生可供外部链接的符号 ——
 *   于是同一文件里调用它没问题，一旦实现在别的编译单元就 undefined symbol。
 *   IAR 把 inline 当成 GNU inline 处理（会生成外部定义），所以车上能编过。
 *   这两个函数只在本文件内被调用，改成 `static inline` 即可：
 *   既拿到外部可链接的定义，语义与原来逐字一致。 */
static inline struct point _resample_short_line(const int tgt_len, float* exact_length, const int min_point_num)
{
    if (center_line.len > min_point_num)//最少也要有点吧
    {
        float ratio = (float)tgt_len / *exact_length;
        center_line.line[center_line.len].x
            = (int)((center_line.line[center_line.len - 1].x - MT9V03X_W / 2) * ratio) + MT9V03X_W / 2; // NOLINT(bugprone-integer-division): center column is intentionally an integer pixel.
        //注意之前的操作会让len指向空位，这里把拟合值丢给len对应位置
        center_line.line[center_line.len].y = center_line.line[center_line.len - 1].y;
        // 【短线】中线长度不足，外推最后一点后记录短线状态。
        m7_0_data.lane_status = LANE_SHORT;

        *exact_length = tgt_len;//warning:验证这里（本身双重矫正会迫使车回正，不知道能不能修复）
        return center_line.line[center_line.len];
    }
    return create_point(-1, -1);
}
/*
* @brief 短线都不够就会调用这个函数
*/
/* ★【移植适配】同上：plain inline → static inline，理由见 _resample_short_line。 */
static inline struct point _respample_point(struct point p, const int tgt_len, float* exact_length)
{
    p.x = MT9V03X_W / 2 + (int)(tgt_len / (*exact_length) * (p.x - MT9V03X_W / 2)); // NOLINT(bugprone-integer-division): center column is intentionally an integer pixel.
    *exact_length = tgt_len;
    return p;
}

struct Line center_line;
float center_exact_lenth;
float exact_len_1, exact_len_2;
int tracked_point = 0;
/*
* @brief 根据搜线结果获得纯跟踪用的中心线
* @return 
* @note 自带中心线清零
*/
int get_full_line(int tgt_len1, int tgt_len2, struct point* p1, struct point* p2, float* exact_len_1, float* exact_len_2,  int left_len, int right_len, int start_y)
{
    int ptr = start_y, lost_cnt = 0;
    center_line.len = 0;
    center_exact_lenth = 0;

    int now_target_len = tgt_len1;

    while (ptr > center_end_row)
    {
        if (center_x[ptr] != -1)
        {
            center_line.line[center_line.len].x = center_x[ptr];
            center_line.line[center_line.len].y = ptr;
            lost_cnt = 0;
        }
        else {
            lost_cnt++;
            center_line.line[center_line.len].x = center_x[fast_min(ptr + (lost_cnt * VERTICAL_DY), MT9V03X_H - 1)];
            center_line.line[center_line.len].y = ptr;
        }
        if (center_exact_lenth >= now_target_len)//够了
        {
            // 【长直道】纵向跟踪分支成立时，将尚未分类的路段标为长直道。
            if (m7_0_data.lane_status == LANE_UNKNOWN) m7_0_data.lane_status = LANE_LONG_STRAIGHT;
            if (now_target_len == tgt_len1) {
                *p1 = center_line.line[center_line.len];
                now_target_len = tgt_len2;
                *exact_len_1 = center_exact_lenth;
            }
            else {
                *p2 = center_line.line[center_line.len];
                *exact_len_2 = center_exact_lenth;
                return 2;
            }
        }
        if (center_line.len > 0)
        {
            center_exact_lenth += fast_sqrt(pow2(center_line.line[center_line.len].x - center_line.line[center_line.len - 1].x) + pow2(center_line.line[center_line.len].y - center_line.line[center_line.len - 1].y));
        }
        else//第一个点
        {
            center_exact_lenth = SEARCH_START_Y - center_line.line[center_line.len].y;
        }
        center_line.len++;
        ptr -= VERTICAL_DY;
    }

    //到这说明中线不够，考虑水平的线
    if (left_len > 15 && right_len > 15 && fast_abs(m7_0_data.cam_err) < 10)//十字
    {
        // 【十字】左右横向搜线长度均超过 15，且相机误差绝对值小于 10。
        if (m7_0_data.lane_status == LANE_UNKNOWN) m7_0_data.lane_status = LANE_CROSS;

        if (now_target_len == tgt_len1) //一个点都没有
        { 
            *p1 = *p2 = create_point(MT9V03X_W / 2, -2);
            *exact_len_1 = *exact_len_2 = -1;
            return 0; 
        }
        else { //第一个点有，第二个点没
            *p2 = create_point(MT9V03X_W / 2, -2);
            *exact_len_2 = -1;
            return 1; 
        }
    }

    else if (left_len > right_len + 3)//左转线
    {
        ptr = turn_left_start_col;
        while (ptr > turn_left_end_col)
        {
            center_line.line[center_line.len].x = ptr;
            center_line.line[center_line.len].y = turn_y[ptr];
            if (center_exact_lenth >= now_target_len)//够了
            {
                if (turn_y[ptr] != -1)//有可能横着的线会有断掉的，就多找找，等到有值了再返回，反正肯定是有的
                {
                    // 【左弯】左侧横向搜线满足本分支条件时，记录左弯。
                    if (m7_0_data.lane_status == LANE_UNKNOWN) m7_0_data.lane_status = LANE_LEFT_TURN;

                    if (now_target_len == tgt_len1)
                    {
                        *p1 = center_line.line[center_line.len];
                        *exact_len_1 = center_exact_lenth;
                        now_target_len = tgt_len2;
                    }
                    else
                    {
                        *p2 = center_line.line[center_line.len];
                        *exact_len_2 = center_exact_lenth;
                        return 2;
                    }
                    //return center_line.line[center_line.len];

                }
            }
            if (center_line.len > 0)
            {
                int x = center_line.line[center_line.len].x, y = center_line.line[center_line.len].y;
                int last_x = center_line.line[center_line.len - 1].x, last_y = center_line.line[center_line.len - 1].y;
                if (y == -1 || last_y == -1)
                {
                    center_exact_lenth += fast_abs(x - last_x);
                }
                else
                {
                    center_exact_lenth += fast_sqrt(pow2(x - last_x) + pow2(y - last_y));
                }
            }
            else//第一个点
            {
                center_exact_lenth = SEARCH_START_Y - center_line.line[center_line.len].y;
            }
            center_line.len++;
            ptr -= HORIZONTAL_DX;
        }
        //左边搜到头了
        struct point res = _resample_short_line(now_target_len, &center_exact_lenth, 4);
        if (res.x != -1 && res.y != -1)
        {
            if (now_target_len == tgt_len1)
            {
                *p1 = res;
                *p2 = create_point(MT9V03X_W / 2, -2);
                *exact_len_1 = center_exact_lenth;
                *exact_len_2 = -1;
                return 1;
            }
            else
            {
                *p2 = res;
                *exact_len_2 = center_exact_lenth;
                return 2;
            }
        }
        if (center_exact_lenth < now_target_len)//转弯线+中线不够，中线还不够长（5），很糟糕了
        {
            //左右转的情况是一定有线的，单点采样不会有问题
            res = _respample_point(center_line.line[center_line.len], now_target_len, &center_exact_lenth);
            if(now_target_len == tgt_len1)
            {
                *p1 = res;
                *p2 = create_point(MT9V03X_W / 2, -2);
                *exact_len_1 = center_exact_lenth;
                *exact_len_2 = -1;
                return 1;
            }
            else
            {
                *p2 = res;
                *exact_len_2 = center_exact_lenth;
                return 1;
            }
        }
        return 0;//todo:为什么会有这行
        //return center_line.line[center_line.len];
        //return create_point(-2, -2);
    }
    else if (right_len > left_len + 3)//右转线
    {
        ptr = turn_right_start_col;
        while (ptr < turn_right_end_col)
        {
            center_line.line[center_line.len].x = ptr;
            center_line.line[center_line.len].y = turn_y[ptr];
            if (center_exact_lenth >= now_target_len)//够了
            {
                if (turn_y[ptr] != -1)//有可能横着的线会有断掉的，就多找找，等到有值了再返回，反正肯定是有的
                {
                    // 【右弯】右侧横向搜线满足本分支条件时，记录右弯。
                    if (m7_0_data.lane_status == LANE_UNKNOWN) m7_0_data.lane_status = LANE_RIGHT_TURN;
                    if (now_target_len == tgt_len1)
                    {
                        *p1 = center_line.line[center_line.len];
                        *exact_len_1 = center_exact_lenth;
                        now_target_len = tgt_len2;
                    }
                    else
                    {
                        *p2 = center_line.line[center_line.len];
                        *exact_len_2 = center_exact_lenth;
                        return 2;
                    }
                    //return center_line.line[center_line.len];
                }
            }
            if (center_line.len > 0)
            {
                int x = center_line.line[center_line.len].x, y = center_line.line[center_line.len].y;
                int last_x = center_line.line[center_line.len - 1].x, last_y = center_line.line[center_line.len - 1].y;
                if (y == -1 || last_y == -1)
                {
                    center_exact_lenth += fast_abs(x - last_x);
                }
                else
                {
                    center_exact_lenth += fast_sqrt(pow2(x - last_x) + pow2(y - last_y));
                }
            }

            else//第一个点
            {
                center_exact_lenth = SEARCH_START_Y - center_line.line[center_line.len].y;
            }
            center_line.len++;
            ptr += HORIZONTAL_DX;
        }
        //右边搜到头了
        struct point res = _resample_short_line(now_target_len, &center_exact_lenth, 4);
        if (res.x != -1 && res.y != -1)
        {
            if (now_target_len == tgt_len1)
            {
                *p1 = res;
                *p2 = create_point(MT9V03X_W / 2, -2);
                *exact_len_1 = center_exact_lenth;
                *exact_len_2 = -1;
                return 1;
            }
            else
            {
                *p2 = res;
                *exact_len_2 = center_exact_lenth;
                return 2;
            }
        }
        if (center_line.len * VERTICAL_DY < now_target_len)//转弯线+中线不够，中线还不够长（5），很糟糕了
        {
            //左右转的情况是一定有线的，单点采样不会有问题
            res = _respample_point(center_line.line[center_line.len], now_target_len, &center_exact_lenth);
            if (now_target_len == tgt_len1)
            {
                *p1 = res;
                *p2 = create_point(MT9V03X_W / 2, -2);
                *exact_len_1 = center_exact_lenth;
                *exact_len_2 = -1;
                return 1;
            }
            else
            {
                *p2 = res;
                *exact_len_2 = center_exact_lenth;
                return 1;//第一个算，第二个可信度太低了不算
            }
        }
        return 0;
        //return center_line.line[center_line.len];
        //return create_point(-3, -3);
    }
    else//不相上下
    {
        struct point res = _resample_short_line(now_target_len, &center_exact_lenth, 4);
        if (res.x != -1 && res.y != -1)
        {
            if (now_target_len == tgt_len1)
            {
                *p1 = res;
                *p2 = create_point(MT9V03X_W / 2, -2);
                *exact_len_1 = center_exact_lenth;
                *exact_len_2 = -1;
                return 1;
            }
            else
            {
                *p2 = res;
                *exact_len_2 = center_exact_lenth;
                return 2;
            }
        }
        else
        {
            if (center_exact_lenth < 4)//完全没点了
            {
                *p1 = *p2 = create_point(MT9V03X_W / 2, -2);
                *exact_len_1 = *exact_len_2 = 0;
                return 0;
            }
            res = _respample_point(center_line.line[center_line.len], now_target_len, &center_exact_lenth);
            if (now_target_len == tgt_len1)
            {   
                *p1 = res;
                *p2 = create_point(MT9V03X_W / 2, -2);
                *exact_len_1 = center_exact_lenth;
                *exact_len_2 = -1;
                return 1;
            }
            else
            {
                *p2 = res;
                *exact_len_2 = center_exact_lenth;
                return 1;//第一个算，第二个可信度太低了不算
            }
        }
    }
    //return -1;
}
/*
* @brief 沿着某个方向搜索直到遇到白线
* @param x 搜索起始x坐标
* @param dx 搜索步长
* @param start_y 搜索起始y坐标
* @param end_y 搜索终止y坐标
* @return 白线的y坐标，-1表示没找到
* @note 环岛处理内部调用
*/
static inline int _circle_y_search(const int x, const float dx, int start_y, int end_y)
{
    register int now_y, now_x;
    int tmp_y;
    bool is_white = 0;
    for (now_y = start_y; now_y > end_y; now_y -= 1)
    {
        now_x = (int)(x + dx * (now_y - start_y));
        if (now_x < 0 || now_x >= MT9V03X_W) return -1;
        int tmp = AT_Y(now_x, now_y);
        if (is_white == 0)
        {
            if (tmp == BINARY_TOP)//先到上边沿，说明是黑线？
            {
                return -1;
            }
            if (tmp == BINARY_BOTTOM)
            {
                is_white = 1;
                tmp_y = now_y;
                continue;
            }
        }
        else
        {
            if (tmp == BINARY_TOP)
            {
                if (tmp_y - now_y < LANE_MIN_WIDTH)
                {
                    is_white = 0;
                    continue;
                }
                else {
                    return tmp_y;
                }
            }
            if (tmp_y - now_y > LANE_MAX_WIDTH)
            {
                is_white = 0;
                continue;
            }
        }
    }
    return -1;
}
int check_group(int group[5]) {
    int asc[5] = { 0 };  // 升序序列长度
    int desc[5] = { 0 }; // 降序序列长度
    for (int i = 0; i < 5; i++) {
        if (group[i] == -1) {
            asc[i] = desc[i] = 0;
            continue;
        }
        asc[i] = desc[i] = 1; // 初始长度为1（自身）
        // 检查所有前驱元素
        for (int j = 0; j < i; j++) {
            if (group[j] == -1) continue;
            int pos_diff = i - j;
            int val_diff = group[i] - group[j];//往下走Y值增大，升序时val_diff>0
            // 检查升序条件
            if (val_diff > 0) {
                if (val_diff >= pos_diff * 2 && val_diff < 25 * (i - j))
                {
                    if (asc[j] + 1 > asc[i]) {
                        asc[i] = asc[j] + 1;
                        if (asc[i] >= 3) return 1; // 找到升序序列
                    }
                }
            }
            // 检查降序条件
            else if (val_diff < 0) {
                if (val_diff <= -pos_diff * 2 && val_diff > -25 * (i - j)) {
                    if (desc[j] + 1 > desc[i]) {
                        desc[i] = desc[j] + 1;
                        if (desc[i] >= 3) return -1; // 找到降序序列
                    }
                }
            }
        }
        // 直接检查当前元素是否已满足条件
        //if (asc[i] >= 3) return 1;
        //if (desc[i] >= 3) return -1;
    }
    // 最终检查所有可能的序列长度
    for (int i = 0; i < 5; i++) {
        if (asc[i] >= 3) return 1;
        if (desc[i] >= 3) return -1;
    }
    return 0; // 未找到符合条件的序列
}


int r_searched[5] = { -1,-1,-1,-1,-1 }, l_searched[5] = { -1,-1,-1,-1,-1 };
/*
* @brief 环岛处理函数
* @param start_x 起始x坐标
* @param dx 搜线偏移量（建议0）
* @return CircleType_t 0:没找到，1:左转，2:右转
*/
CircleType_t circle_process(int start_x)
{
    r_searched[0] = r_searched[1] = r_searched[2] = r_searched[3] = r_searched[4] = -1;
    l_searched[0] = l_searched[1] = l_searched[2] = l_searched[3] = l_searched[4] = -1;
    int r_valid = 0, l_valid = 0;
    const int dx = 5;
    for (int i = 0; i < 5; i++)
    {
        r_searched[i] = _circle_y_search(start_x + 10 + dx * i, 0, MT9V03X_H - 4, center_end_row + 20);
        l_searched[i] = _circle_y_search(start_x - 10 - dx * i, 0, MT9V03X_H - 4, center_end_row + 20);
        if (r_searched[i] > 0) r_valid++;
        if (l_searched[i] > 0) l_valid++;
    }

    int left_curve = check_group(l_searched);
    int right_curve = check_group(r_searched);
    int side = ring_vision_side(l_valid, r_valid, left_curve, right_curve);
    return side < 0 ? CIRCLE_TYPE_LEFT : side > 0 ? CIRCLE_TYPE_RIGHT : CIRCLE_TYPE_NONE;
}

int circle_prosses_second(int start_x, CircleType_t circle_type)
{
    (void)start_x; /* Reserved by the existing caller interface. */
    r_searched[0] = r_searched[1] = r_searched[2] = r_searched[3] = r_searched[4] = -1;
    l_searched[0] = l_searched[1] = l_searched[2] = l_searched[3] = l_searched[4] = -1;
    int l_valid = 0, r_valid = 0;
    //const int dx = 5;
    if (circle_type == CIRCLE_TYPE_LEFT)
    {
        for (int i = 0; i < 5; i++)
        {
            //l_searched[i] = _circle_y_search(start_x - 10 - dx * i, 0, MT9V03X_H - 4, center_end_row + 20);
            if (l_searched[i] > 0) l_valid++;
        }
        if (l_valid > 1 && check_group(l_searched) == -1)
        {
            return 1;
        }
    }
    else if (circle_type == CIRCLE_TYPE_RIGHT)
    {
        for (int i = 0; i < 5; i++)
        {
            //r_searched[i] = _circle_y_search(start_x + 10 + dx * i, 0, MT9V03X_H - 4, center_end_row + 20);
            if (r_searched[i] > 0) r_valid++;
        }
        if (r_valid > 1 && check_group(r_searched) == -1)
        {
            return 1;
        }
    }
    return 0;
}

int lost_lane_flag = 0;
/*
 * @brief 检查丢线
 * @param mode 1:丢线，0:复位
 * @return 1:丢线，0:正常
 * @note 无
*/
// 【丢线】路段未知或无预瞄点时增加计数，超过阈值才置丢线标记。
int check_lost_lane(int n_point)
{
    static int break_cool_down_cnt = 0;
    if (m7_0_data.RUN_MODE == RUN_MODE_AUTO) break_cool_down_cnt--;
    if (break_cool_down_cnt < 0) { break_cool_down_cnt = 0; }

    if (n_point == 0 || (m7_0_data.lane_status == LANE_UNKNOWN && !ring_mode))
    {
        lost_lane_flag += 2;
        if (lost_lane_flag > 100) { lost_lane_flag = 100; }
        if (lost_lane_flag > 50)
        {
            m7_0_data.lost_lane_flag = 1;
            if (m7_0_data.RUN_MODE == RUN_MODE_AUTO
                && break_cool_down_cnt == 0 && n_break_area != 0)
            {
                break_cool_down_cnt = 300;//冷却1.5s
                m7_0_data.cmd_reset_break = CMD_SET;
                // 【断路反馈】持续丢线且满足自动模式、区域启用等条件时，发出断路处理命令。
                m7_0_data.cmd_run_break = CMD_SET;
            }
            else if (m7_0_data.RUN_MODE != RUN_MODE_NAVIGATE)
            {
                m7_0_data.RUN_MODE = RUN_MODE_STOP;
            }
        }
        else {
            m7_0_data.lost_lane_flag = 0;
        }
        return 1;
    }
    else {
        m7_0_data.lost_lane_flag = 0;
        lost_lane_flag--;
        if (lost_lane_flag < 0) { lost_lane_flag = 0; }
    }

    if (m7_0_data.RUN_MODE == RUN_MODE_NAVIGATE)//不是第一个点
    {
        if (m7_1_data.now_break_point == 0)
        {
            lost_lane_flag = 30;
        }
        else
        {
            if (lost_lane_flag == 0)
            {
                m7_0_data.cmd_exit_break = CMD_SET;
            }
            else if (lost_lane_flag > 50)
            {
                lost_lane_flag = 30;
            }
        }
    }

    return 0;
}


//int now_err = 0;//负数说明偏左，正数说明偏右
struct point tgt_point[3];

int l_edge_x[MT9V03X_H], r_edge_x[MT9V03X_H], center_x[MT9V03X_H];//记录每行的线的左右边
int center_x_cnt = 0, center_x_all_err = 0;
int turn_top_y[MT9V03X_W], turn_bottom_y[MT9V03X_W], turn_y[MT9V03X_W];//记录每列上下
int center_end_row = MT9V03X_H, turn_left_start_col = -1, turn_right_start_col = -1, turn_left_end_col = -1, turn_right_end_col = -1;//中心线截至的行
int l_center_len = 0, r_center_len = 0;

int start_y;//搜线的起始点

CircleType_t possible_circle_type = CIRCLE_TYPE_NONE;
CircleType_t tmp_circle_type = CIRCLE_TYPE_NONE;
Search_intension_t circle_search_intension = SERACH_INTENSION_NORMOL;
/*
 * @brief 图像处理函数,负责处理的逻辑
 */
// 【每帧入口】从图像搜线、分类并计算预瞄误差，结果写入共享数据 m7_0_data。
/* Lane-class hysteresis. get_full_line() only needs one frame's search branch to
 * flip for lane_status to change a whole step (vertical -> LONG_STRAIGHT, short-line
 * extrapolation -> SHORT, horizontal search -> LEFT/RIGHT_TURN). One noisy frame was
 * enough to report a corner on a straight, and control then moved speed a whole step.
 * Publish a class only after it repeats LANE_HOLD_FRAMES consecutive frames.
 * LANE_UNKNOWN is published immediately: control uses it as "no line this frame",
 * and delaying it would let the decaying cam_err pass as a valid error. */
#define LANE_HOLD_FRAMES 3

static LaneStatus_t lane_stabilize(LaneStatus_t raw)
{
    static LaneStatus_t s_held = LANE_UNKNOWN;  /* class currently published */
    static LaneStatus_t s_cand = LANE_UNKNOWN;  /* class being counted */
    static uint8_t      s_cnt  = 0;             /* consecutive frames of s_cand */

    if (raw == s_held) {          /* unchanged: drop the candidate */
        s_cand = raw;
        s_cnt  = 0;
        return s_held;
    }
    if (raw == LANE_UNKNOWN) {    /* lost / undecidable: take effect at once */
        s_held = s_cand = raw;
        s_cnt  = 0;
        return raw;
    }
    /* Coming back from "no line": accept at once, otherwise every single lost
     * frame would stretch the blind window by up to 2 extra frames. */
    if (s_held == LANE_UNKNOWN) {
        s_held = s_cand = raw;
        s_cnt  = 0;
        return raw;
    }
    if (raw == s_cand) {
        if (++s_cnt >= LANE_HOLD_FRAMES) {  /* enough consecutive frames: accept */
            s_held = raw;
            s_cnt  = 0;
        }
    } else {                      /* new candidate: restart the count */
        s_cand = raw;
        s_cnt  = 1;
    }
    return s_held;
}

void image_process()
{
    binary_clear();
    ////sobel();
    /////diff_sum_ratio();
    m7_0_data.lane_status = LANE_UNKNOWN;
    circle_search_intension = SERACH_INTENSION_NORMOL;

    static int last_start_x = MT9V03X_W / 2;
    start_y = SEARCH_START_Y;
    int left_search = 1, right_search = 1;

    int mode = ring_mode;
    ring_frame = (ring_frame_t){0};
    ring_frame.left = ring_frame.right = -1;
    ring_frame.near_left = ring_frame.near_right = -1;
    if (mode) {
        left_search = mode < 0;
        right_search = mode > 0;
        circle_search_intension = mode < 0 ? SERACH_INTENSION_LEFT : SERACH_INTENSION_RIGHT;
    }

    //1.获取起始点
    int _start_point_searched_flag = 0;
    {
        while (start_y > MT9V03X_H - 9 * VERTICAL_DY)
        {
            if (!get_start_point(start_y, &l_edge_x[start_y], &r_edge_x[start_y], &last_start_x, _CONSTRAIN(last_start_x - 30, 40, 148), _CONSTRAIN(last_start_x + 30, 40, 148)))
            {//没找到
                start_y -= VERTICAL_DY;
                continue;
            }
            else { _start_point_searched_flag = 1; break; }
        }
    }
    if (_start_point_searched_flag == 0)
    {
        start_y = SEARCH_START_Y;
        while (start_y > MT9V03X_H - 8 * VERTICAL_DY)
        {
            if (!get_start_point(start_y, &l_edge_x[start_y], &r_edge_x[start_y], &last_start_x, 40, 148))
            {//没找到
                start_y -= VERTICAL_DY;
                continue;
            }
            else { _start_point_searched_flag = 1; break; }
        }
    }


    //7.获取中心线
    uint8_t _go_left = 0, _go_right = 0;
    get_center_line(start_y, VERTICAL_DY, &_go_left, &_go_right);
    // 【Z 弯】纵向搜线中左右转向计数都大于 3 时记录 Z 弯。
    if (_go_left > 3 && _go_right > 3){m7_0_data.lane_status = LANE_Z_CURVE;}
    float avr_err = center_x_cnt ? (float)center_x_all_err / center_x_cnt : 0.0f;//>0说明中线往右偏，<0说明中线往左偏

    //？.获取水平边界（如果有）
    if (center_end_row == start_y)//没搜到线
    {
        l_center_len = get_left_turn_line(MT9V03X_W / 2, 110, HORIZONTAL_DX, 0);
        r_center_len = get_right_turn_line(MT9V03X_W / 2, 110, HORIZONTAL_DX, 0);
    }
    else if (center_end_row > 10)
    {
        int l_mode, r_mode;
        if (avr_err > 1.5 && center_x_cnt > 3) { l_mode = -1; r_mode = 0; }//右偏
        else if (avr_err < -1.5 && center_x_cnt > 3) { l_mode = 0; r_mode = -1; }//左偏
        else { l_mode = r_mode = 0; }//正常
        if (left_search)
            //出环岛时如果想靠左边搜，那就应该搜右边线
        {
            l_center_len = get_left_turn_line(center_x[center_end_row], center_end_row, HORIZONTAL_DX, l_mode);
        }
        else {
            l_center_len = 0;
        }
        if (right_search)
        {
            r_center_len = get_right_turn_line(center_x[center_end_row], center_end_row, HORIZONTAL_DX, r_mode);
        }
        else{
            r_center_len = 0;
        }
    }
    else if (center_x_cnt > 0)
    {
        l_center_len = get_left_turn_line(center_x[center_end_row], center_end_row, HORIZONTAL_DX, 0);
        r_center_len = get_right_turn_line(center_x[center_end_row], center_end_row, HORIZONTAL_DX, 0);
    }
    else {
        l_center_len = get_left_turn_line(last_start_x, center_end_row, HORIZONTAL_DX, 0);
        r_center_len = get_right_turn_line(last_start_x, center_end_row, HORIZONTAL_DX, 0);
    }

    //9.获取目标点
    tracked_point = get_full_line(TRACK_FAR_1, TRACK_FAR_2, &tgt_point[0], &tgt_point[1], &exact_len_1, &exact_len_2, l_center_len, r_center_len, start_y);
    
    
    //预瞄点跟踪&&丢线检测 && 处理
    {
        float ratio1, ratio2;
        if(exact_len_1 != 0)
        {
            ratio1 = TRACK_FAR_1 / exact_len_1;
            // 【误差反馈】用第一预瞄点相对图像中心列的偏移计算 cam_err1。
            m7_0_data.cam_err1 = ratio1 * (tgt_point[0].x - MT9V03X_W / 2); // NOLINT(bugprone-integer-division): center column is intentionally an integer pixel.
        }
        if(exact_len_2 != 0)
        {
            ratio2 = TRACK_FAR_2 / exact_len_2;
            // 【误差反馈】用第二预瞄点相对图像中心列的偏移计算 cam_err2。
            m7_0_data.cam_err2 = ratio2 * (tgt_point[1].x - MT9V03X_W / 2); // NOLINT(bugprone-integer-division): center column is intentionally an integer pixel.
        }
        //预瞄点跟踪
        if (tracked_point == 2)
        {
            // 【最终误差】双预瞄点有效时按 track_ratio 加权合成 cam_err。
            m7_0_data.cam_err = m7_0_data.cam_err1 * (1 - track_ratio) + m7_0_data.cam_err2 * track_ratio;
        }
        else if (tracked_point == 1)
        {//等效跟踪点
            float EQUAL_FAR = (TRACK_FAR_1 * (1 - track_ratio) + TRACK_FAR_2 * track_ratio);
            m7_0_data.cam_err = m7_0_data.cam_err1 * EQUAL_FAR / TRACK_FAR_1;
        }
        else
        {
            m7_0_data.cam_err *= 0.6;//衰减
        }
    }

    // 【输出更新】检查跟踪状态，随后置 cam_err_updated 通知读取方。
    //丢线处理
    (void)check_lost_lane(tracked_point);
    ring_frame.tracked = tracked_point;
    ring_frame.corner_row = center_end_row;
    /* v7：日志回看用。cam_err 用来判断"第一个顶点时车被甩出去多远"，
     * lane 用来判断"误触发的那一刻车在什么路段"。 */
    ring_frame.cam_err = m7_0_data.cam_err;
    ring_frame.lane = (int)m7_0_data.lane_status;
    /* Resolve track elements using this frame before lane hysteresis.
     * 改动 1：dbg 逐位记录这一帧是哪道门没过（停车后显示在屏上）。
     * 改动 2：一次认出就保持 RING_HOLD_FRAMES 帧，别让单帧闪断把确认打断。 */
    {
        static int s_hold = 0;
        static int s_side = 0;
        /* v7：连续"8 道门全过"的帧数。别的道上误触发环岛几乎都是单帧毛刺，
         * 要求连续 rentryn 帧（屏幕参数，默认 1 = 老行为）就能滤掉。 */
        static int s_pass = 0;
        static int s_pass_side = 0;
        int need_n = ring_params.entry_n < 1 ? 1 : ring_params.entry_n;
        int dbg = 0;

        if (tracked_point && !mode) {
            const int crossing = m7_0_data.lane_status == LANE_CROSS ||
                                 (l_center_len > 15 && r_center_len > 15);

            if (!ring_params.en) dbg |= R_GATE_DISABLED;
            if (crossing) dbg |= R_GATE_CROSS;
            if (center_x_cnt < 3) dbg |= R_GATE_FEW;
            if (m7_0_data.lane_status == LANE_Z_CURVE) dbg |= R_GATE_ZCURVE;
            if (center_end_row >= ring_params.far_row) dbg |= R_GATE_FAR;
            if (fabsf(avr_err) >= ring_params.err_max) dbg |= R_GATE_ERR;

            if (!dbg) {
                CircleType_t type = circle_process(last_start_x);
                int side = type == CIRCLE_TYPE_LEFT ? -1 : type == CIRCLE_TYPE_RIGHT ? 1 : 0;
                if (!side) {
                    dbg |= R_GATE_ARC;
                    s_pass = 0;
                } else {
                    int stem = ring_stem_continues(center_x, center_end_row, start_y,
                        VERTICAL_DY, last_start_x, side < 0 ? l_searched : r_searched);
                    if (!stem) {
                        dbg |= R_GATE_STEM;
                        s_pass = 0;
                    } else {
                        /* 同一侧连续过门就累加；换边或断一次就重来 */
                        if (side == s_pass_side) {
                            if (s_pass < 250) ++s_pass;
                        } else {
                            s_pass_side = side;
                            s_pass = 1;
                        }
                        /* 连续够 rentryn 帧才发布候选（=1 时就是老行为） */
                        if (s_pass >= need_n) {
                            s_side = side;
                            s_hold = RING_HOLD_FRAMES;
                        }
                    }
                }
            } else {
                s_pass = 0;       /* 这一帧有门没过：连续计数归零 */
                s_pass_side = 0;
            }
            /* v9：近似命中统计 —— 单侧弧和主线延续都过了、只差 1~2 道门，
             * 这种帧不会产生候选，但正是"某个环岛连候选都没有"的原因。
             * 注意用**原始 dbg**，不能等下面那句按 ring_active 过滤后的值。 */
            if (!ring_active) ring_note_gates(dbg);
        } else {
            /* 丢线 / 环内单边搜线时不保持旧候选 */
            s_hold = 0;
            s_pass = 0;
            s_pass_side = 0;
        }

        if (s_hold > 0) {
            ring_frame.evidence = s_side;
            --s_hold;
        }
        /* 连续过门帧数（P）：rentryn 该设几、是不是单帧毛刺，看它 */
        ring_frame.gate_pass = s_pass;
        /* 只有和环岛相关的帧才记门位：相位非空闲、或这一帧有候选、
         * 或这一帧所有门都过了。普通直道上的零碎失败不再累计，
         * 否则屏幕上的 G 永远是 1111…，读不出东西。 */
        ring_frame.dbg = (ring_active || s_hold > 0 || dbg == 0) ? dbg : 0;
    }
    if (corner_params.enabled && tracked_point && !mode && !ring_frame.evidence)
        ring_frame.corner = corner_detect(center_x, turn_y, start_y, center_end_row,
            l_center_len, r_center_len, turn_left_end_col, turn_right_end_col);
    ring_frame.straight = tracked_point == 2 && center_end_row < 45 &&
        m7_0_data.lane_status == LANE_LONG_STRAIGHT && fabsf(m7_0_data.cam_err) <= 10;
    /* Keep exit evidence frame-local. Stabilize only the ordinary lane classification. */
    m7_0_data.lane_status = lane_stabilize(m7_0_data.lane_status);
    m7_0_data.cam_err_updated = 1;
}
