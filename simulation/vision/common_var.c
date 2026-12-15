#include "common_var.h"

/* ★【移植适配】原工程把这两个结构用 IAR 专有的语法钉在固定物理地址
 *   （Cyt4BB7 双核共享 SRAM 0x28001000）：
 *       #pragma location = 0x28001000
 *       __no_init struct m7_0_data_struct m7_0_data;
 *   __no_init 与 #pragma location 都是 IAR 扩展，既不是标准 C，
 *   PC 上也没有那块 SRAM 可钉。这里改成普通定义 ——
 *   结构体字段、类型、用法全部不变，只是「放哪儿」不再由编译器指定，
 *   交给链接器。算法行为完全不受影响。 */
struct m7_0_data_struct m7_0_data;
struct m7_1_data_struct m7_1_data;


float _fast_r_sqrt(float x) {
    float x2 = x * 0.5f;
    int32_t i;
    memcpy(&i, &x, sizeof(float));   // 将浮点位模式转为整数
    i = 0x5f3759df - (i >> 1);       // 魔法数初始猜测
    memcpy(&x, &i, sizeof(float));   // 转回浮点
    x = x * (1.5f - x2 * x * x);     // 一次牛顿迭代
    return x;
}

float fast_sqrt(float x) {
    return x * _fast_r_sqrt(x); // 平方根 = x * (1/√x)
}

char LaneStatusName[15][15] = {
        "LONG_STRAI",
        "SHORT     ",
        "LEFT_TURN ",
        "RIGHT_TURN",
        "Z_CURVE   ",
        "CROSS     ",
        "CIRCLE    ",
        "ZEBRA     ",
        "RESERVED_8",
        "END_LANE  ",
        "LOST      ",
        "UNKNOWN   "
};

char CircleStatusName[10][15] = {
        "CIRCLE_NONE  ",
        "SUSPECTED    ",
        "WAIT_TO_MID  ",
        "TURN_IN      ",
        "CIRCLE_OUT   ",
        "CIRCLE_CD    "
};

//CircleType_t circle_type = CIRCLE_TYPE_NONE;
