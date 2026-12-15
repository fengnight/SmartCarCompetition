#include "camera.h"
#include "vision_port.h"
#include <string.h>

/* mt9v03x_image：一帧灰度图。实车上由逐飞 DVP 驱动填，
 * 仿真里由 frame_loader 从 data/frames/*.bin 读进来。 */
uint8_t mt9v03x_image[MT9V03X_H][MT9V03X_W];

void vision_init(void)
{
    binary_clear();               /* 清边线/中线缓存 */
    ImagePerspective_Init();      /* 建立逆透视映射 */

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
    memset(l_edge_x,  -1, sizeof(l_edge_x));
    memset(r_edge_x,  -1, sizeof(r_edge_x));
    memset(center_x,  -1, sizeof(center_x));
}

int vision_process(void)
{
    m7_0_data.cam_err_updated = 0;
    image_process();
    return m7_0_data.cam_err_updated;
}
