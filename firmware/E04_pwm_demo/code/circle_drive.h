#ifndef CIRCLE_DRIVE_H
#define CIRCLE_DRIVE_H
#include "common_var.h"

/* One call per processed image. Negative steering is left.
 * Initial calibration only: require a bend before accepting a straight exit. */
typedef struct { int bend, straight; } circle_progress_t;

static inline float circle_step(circle_progress_t *p, int tracked, int end_row)
{
    const int side = m7_0_data.circle_type == CIRCLE_TYPE_LEFT ? -1 : 1;
    const int usable = tracked > 0 && !m7_0_data.lost_lane_flag;
    const int lane = m7_0_data.lane_status;
    if (m7_0_data.circle_status == CIRCLE_TURN_IN) {
        if (m7_0_data.cmd_go_circle == CMD_SET) {
            p->bend = p->straight = 0;
            m7_0_data.cmd_go_circle = CMD_WAITING;
        }
        int turning = lane == (side < 0 ? LANE_LEFT_TURN : LANE_RIGHT_TURN)
                   || side * m7_0_data.cam_err >= 8.0f;
        p->bend = usable && turning ? p->bend + 1 : 0;
        if (p->bend >= 4) m7_0_data.cmd_go_circle = CMD_EXECUTING;
        return usable ? side * 0.22f : 0.0f;
    }
    if (m7_0_data.circle_status == CIRCLE_OUT &&
        m7_0_data.cmd_go_circle == CMD_EXECUTING) {
        /* Follow the outer edge selected by image_process. */
        int exit_seen = usable && tracked == 2 && end_row < 31 &&
                        lane == LANE_LONG_STRAIGHT && fabsf(m7_0_data.cam_err) <= 10.0f;
        p->straight = exit_seen ? p->straight + 1 : 0;
        if (p->straight >= 3) m7_0_data.cmd_go_circle = CMD_NONE;
        if (p->straight || !usable) return 0.0f;
        return side * 0.08f;
    }
    return 0.0f;
}
#endif
