#include <assert.h>
#include "circle_drive.h"
#include "control.h"

int main(void) {
    for (int side=-1; side<=1; side+=2) {
        circle_progress_t progress = {0};
        control_state_t state;
        control_init(&state);
        control_input_t in = {0};
        in.updated = in.valid = 1;
        in.lane_status = LANE_CIRCLE;
        m7_0_data.circle_type = side<0 ? CIRCLE_TYPE_LEFT : CIRCLE_TYPE_RIGHT;
        m7_0_data.circle_status = CIRCLE_TURN_IN;
        m7_0_data.cmd_go_circle = CMD_SET;
        m7_0_data.lane_status = LANE_LONG_STRAIGHT;
        m7_0_data.cam_err = 0;
        in.circle_bias = circle_step(&progress,2,20);
        control_output_t out = control_update(&state,&g_control_params,&in,0.02f);
        assert(side*(out.wheel_l-out.wheel_r)>0);
        assert(m7_0_data.cmd_go_circle==CMD_WAITING);
        m7_0_data.cam_err = side*12;
        for(int i=0;i<4;i++) circle_step(&progress,2,20);
        assert(m7_0_data.cmd_go_circle==CMD_EXECUTING);
        m7_0_data.circle_status = CIRCLE_OUT;
        assert(side*circle_step(&progress,2,20)>0);
        m7_0_data.cam_err = 0;
        circle_step(&progress,2,20);
        circle_step(&progress,1,20);
        for(int i=0;i<2;i++) circle_step(&progress,2,20);
        assert(m7_0_data.cmd_go_circle==CMD_EXECUTING);
        assert(circle_step(&progress,2,20)==0);
        assert(m7_0_data.cmd_go_circle==CMD_NONE);
    }
    return 0;
}
