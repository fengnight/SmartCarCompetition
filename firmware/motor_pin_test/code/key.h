/*==============================================================================
 * [AI] 本文件中的注释由 AI 添加/补充。
 * [AI] 原作者自己写的注释已全部原样保留，没有改动。
 * [AI] 凡以 [AI] 开头的注释均为 AI 添加，方便与你的注释区分。
 *============================================================================*/
#ifndef __KEY_H
#define __KEY_H

#include "zf_common_headfile.h"     // [AI] 逐飞库总头，提供 gpio_* 接口

// [AI] 三根并转串芯片(SN74HC165)的读取引脚，对应板上的拨杆/按键矩阵。
// [AI] 注释写的是"编码器输出引脚"，实际用途是读按键——以代码为准。
//编码器输出引脚
#define KEY_A0_PIN     D8
#define KEY_A1_PIN     B12
#define KEY_A2_PIN     B14

// [AI] 按键模块对外接口：
// [AI]   key_tick        - 1ms 中断里调用，负责去抖 + 锁存"刚刚按下"的键
// [AI]   key_SN74_init   - 配置三根引脚为上拉输入
// [AI]   key_GetNum      - 主循环轮询，取走键值（读后自动清零，不重复返回）
// [AI]   key_SN74_scan   - 直接读一次三路电平并打包成 3bit 编码
void key_tick();
void key_SN74_init(void);
uint8_t key_GetNum(void);
uint8_t key_SN74_scan(void);

// [AI] 此处 extern 的是 LED 的延时变量，按键模块并不使用它。
// [AI] 推测是早期把 LED 调节功能放在本模块时的遗留，当前由 model.c 使用。
extern uint16_t Led_Delay;

//返回键值定义
// [AI] 键值不是随便编的，而是 key_SN74_scan() 三路信号的二进制组合：
// [AI]   编码 = (!a2)<<2 | (!a1)<<1 | (!a0)
// [AI] 所以 0 表示三路都没按下（无键），1~7 分别对应 7 个不同的按键。
// [AI] 一旦按下就是唯一值，无需查表，直接用 switch 分发。
#define KEY_NONE 0
#define KEY_R    1
#define KEY_D    3
#define KEY_B    4
#define KEY_L    5
#define KEY_U    2
#define KEY_M    6
#define KEY_A    7


#endif
