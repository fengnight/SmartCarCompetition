#ifndef COMMON_VAR_H_
#define COMMON_VAR_H_

/* ==========================================================================
 *  common_var.h —— 全局量 / 枚举 / 多核共享结构（SCUT-71 移植版）
 *  --------------------------------------------------------------------------
 *  相对 4bb7 原版只改了三处，全部与"车上有什么"有关：
 *    1) #include "zf_common_headfile.h"（逐飞全家桶）→ 标准库三件套。
 *       算法只用到 uint8_t/uint16_t/int16_t，全部来自 <stdint.h>。
 *    2) 文件末尾的 normalize_angle 宏用了 GCC 语句表达式（({ ... })），
 *       那是 GNU 扩展不是标准 C。改写成等价的 static inline 函数 ——
 *       数值语义完全一致（先归一到 [0,360)，再减 180，得到 (-180,180]）。
 *       ★ 该函数属于姿态/导航代码，不在视觉算法路径上，
 *         但既然原文件里有就一并正确移植，不留编不过的尾巴。
 *    3) 末尾补上 m7_0_data / m7_1_data 的 extern 声明。
 *
 *  ★ 结构体字段、枚举值、宏常量：全部逐字未动。
 * ========================================================================== */

#include <math.h>
#include <string.h>
#include <stdint.h>


#define FLOAT_MAX 3.402823466e+38F
struct PID_struct
{
    float error;
    float last_error;
    float last2_error;
    int integral;//增量式不用
    float kp;
    float ki;
    float kd;
};
struct moto_struct
{
    int encoder;//编码器相关
    int PWM;//控制
    //速度调节相关
    float target_encoder;
    struct PID_struct pid;
};
// 定义姿态结构体，包含x坐标、y坐标和偏航角
struct Pose {
    float x;
    float y;
    float yaw; // 偏航角（弧度）
};

extern char LaneStatusName[15][15];
extern char CircleStatusName[10][15];
//道路状态枚举
typedef enum {
    LANE_LONG_STRAIGHT = 0,//长直道
    LANE_SHORT = 1,//短线
    LANE_LEFT_TURN = 2,//转弯
    LANE_RIGHT_TURN = 3,//转弯
    LANE_Z_CURVE = 4,//Z弯（留在这万一以后要用呢）
    LANE_CROSS = 5,//十字（可能需要多状态？）
    LANE_CIRCLE = 6,//环岛
    LANE_ZEBRA = 7,//斑马线
    // 编号 8 保留，避免改变后续状态值。
    LANE_END_LANE = 9,//断路
    LANE_LOST = 10,//丢线
    LANE_UNKNOWN = 11//未知
}LaneStatus_t;
//环岛状态标志位
typedef enum {
    CIRCLE_NONE = 0,
    CIRCLE_SUSPECTED = 1,
    CIRCLE_WAIT_MID = 2,
    CIRCLE_TURN_IN = 3,
    CIRCLE_OUT = 4,
    CIRCLE_COOLDOWN = 5
}CircleStatus_t;

typedef enum
{
    CIRCLE_TYPE_NONE,
    CIRCLE_TYPE_LEFT,
    CIRCLE_TYPE_RIGHT
} CircleType_t;
//extern CircleType_t circle_type;

//指令相关枚举量声明
typedef enum
{
    CMD_NONE = 0,     // 指令未下发/执行完毕
    CMD_SET = 1,      // 指令下发
    CMD_WAITING = 2,  // 等待执行
    CMD_EXECUTING = 3, // 正在执行
    CMD_AFTER = 4     // 执行完毕(一些指令需要更多状态)
} Command_t;

typedef enum
{
    RUN_MODE_STOP = 0,
    RUN_MODE_AUTO = 1,
    RUN_MODE_RATIO = 2,//差速转圈圈
    RUN_MODE_DEGREE = 3,//打角模式
    RUN_MODE_NAVIGATE = 4//惯性导航模式
} Run_mode_t;


/*struct mahony_struct {
    float q0, q1, q2, q3;   // quaternion of sensor frame relative to auxiliary frame
    float integralFBx, integralFBy, integralFBz; // integral error terms scaled by Ki
};
extern struct mahony_struct IMU_1, IMU_2;*/

struct IMU_struct
{
    volatile float acc_x, acc_y, acc_z;
    volatile float gyro_x, gyro_y, gyro_z;
    volatile float pitch, roll, yaw;

    volatile float icm42688_temp;
};

//多核信息同步
#define M7_0_DATA_SIZE 200
struct m7_0_data_struct {
    volatile LaneStatus_t lane_status;
    volatile CircleStatus_t circle_status;
    volatile Command_t cmd_get_offset, cmd_imu_reset, cmd_go_circle;//Command_t
    volatile Run_mode_t RUN_MODE;
    volatile CircleType_t circle_type;
    volatile int cam_err_updated, lost_lane_flag, turn_degree;
    volatile int UART_BUSY;
    volatile int IMU_UPLOAD;
    volatile float cam_err,cam_err1,cam_err2;//>0表示跟踪点在右边向右转
    volatile Command_t cmd_turn_angle;
    volatile Command_t cmd_run_break, cmd_reset_break, cmd_record_break, cmd_save_break, cmd_swich_down_break,cmd_swich_up_break, cmd_exit_break;
    volatile int key_mean;
    volatile int LOCATION_UPLOAD;
    volatile int force_stop_flag;
};
struct m7_1_data_struct {
    volatile float acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z, pitch, roll, yaw, now_X, now_Y, icm42688_temp;
    volatile struct Pose current_pose;
    volatile float turn_angle;
    volatile int16_t L_speed, R_speed;
    volatile float gx_offset, gy_offset, gz_offset;
    volatile int moto_err;
    volatile float required_rotation;
    volatile float nav_required_rotation;

    volatile int run_time;

    volatile float nav_angle;
    volatile int nav_angle_updated;//=0表示未更新,1表示已更新,2已经处理完成
    volatile int now_break_index, now_break_point;
    volatile struct Pose break_area[6][3]; // 断路区域
    volatile float L_mile, R_mile;
};


/* ★【移植适配】多核共享结构实例。
 *   原工程（common_var.c）用
 *       #pragma location = 0x28001000
 *       __no_init struct m7_0_data_struct m7_0_data;
 *   把这两个结构钉在固定物理地址上（Cyt4BB7 双核共享 SRAM）。
 *   PC 仿真下既没有该地址，IAR 的 __no_init / #pragma location 也不是
 *   标准 C，所以 common_var.c 里改成普通定义。
 *   —— 只去掉「放哪儿」，结构体字段与用法完全没变，算法不受影响。 */
extern struct m7_0_data_struct m7_0_data;
extern struct m7_1_data_struct m7_1_data;


float fast_sqrt(float x);

/* ★【移植适配 2】GNU 语句表达式 → 标准 C 函数
 *   原写法（GCC/Clang 扩展，非标准 C）：
 *       #define normalize_angle(x) ({ float _a = (x); ... _a - 180.0f; })
 *   改写为等价函数，数值语义一致。 */
static inline float normalize_angle(float x)
{
    float a = (float)fmodf(x + 180.0f, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a - 180.0f;
}

#define _CONSTRAIN(x, a, b) ((x) < (a)? (a) : ((x) > (b)? (b) : (x)))
#define pow2(x) ((x)*(x))
/*static inline float SqrtAprox(float number) {//low in fat
    unsigned long i;
    float y;
    y = number;
    i = *(long*)&y;
    i = 0x5f375a86 - (i >> 1);
    y = *(float*)&i;
    return number * y;
}*/
#define fast_min(a,b) ((a)<(b)?(a):(b))
#define fast_max(a,b) ((a)>(b)?(a):(b))
#define fast_abs(x) ((x)>0?(x):-(x))


#endif /* COMMON_VAR_H_ */