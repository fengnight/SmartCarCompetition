#include "camera.h"
#include "vision_port.h"

/* ============================================================
 * vision_port.c（实车版）
 * 摄像头图像 mt9v03x_image 由逐飞 DVP 驱动直接填，不需要拷贝。
 * ============================================================ */

void vision_init(void)
{
    binary_clear();
    ImagePerspective_Init();

    m7_0_data.lane_status    = LANE_UNKNOWN;
    m7_0_data.circle_status  = CIRCLE_NONE;
    m7_0_data.circle_type    = CIRCLE_TYPE_NONE;
    m7_0_data.lost_lane_flag = 0;
    m7_0_data.cam_err = m7_0_data.cam_err1 = m7_0_data.cam_err2 = 0.0f;
    m7_0_data.RUN_MODE = RUN_MODE_AUTO;

    center_line.len = 0;
    center_end_row  = MT9V03X_H;
    tracked_point   = 0;
    circle_search_intension = SERACH_INTENSION_NORMOL;

    for (int i = 0; i < MT9V03X_H; i++) {
        l_edge_x[i] = -1;
        r_edge_x[i] = -1;
        center_x[i] = -1;
    }
}

int vision_process(void)
{
    m7_0_data.cam_err_updated = 0;
    image_process();
    return m7_0_data.cam_err_updated;
}
