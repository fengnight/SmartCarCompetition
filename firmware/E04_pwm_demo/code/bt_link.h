#ifndef BT_LINK_H
#define BT_LINK_H

/* ============================================================
 * bt_link.h —— 蓝牙无线调试链路（二进制帧）
 * ------------------------------------------------------------
 * 一根蓝牙透传模块接在调试串口 UART3（TX=B10 / RX=B11）上，
 * 车上按固定周期往外发三种帧：
 *   1) 遥测帧 TELEM  ：所有关键数值（误差/转向/速度/占空比/耗时…）
 *   2) 图像帧 IMG    ：降采样后的灰度图（47x30 或 94x60）
 *   3) 边线帧 EDGE   ：左/右边线 + 中线（每行一个像素坐标）
 * 电脑端 tools/bt_monitor.py 收下来实时显示。
 *
 * 设计原则（很重要）：
 *   · 不阻塞主循环：数据先进环形缓冲，每次只发一小段，摄像头照样采图。
 *   · 不改视觉算法：只读取 mt9v03x_image / l_edge_x / r_edge_x / center_x。
 *   · 文本 printf 和二进制帧可以共存：帧头 0xA5 0x5A 不会出现在 ASCII 里。
 * ============================================================ */

#include "zf_common_typedef.h"

void   bt_link_baud_init(void);         /* 按 config.h 改串口波特率（main 里调用） */
void   bt_link_init(void);              /* 上电初始化（dbg_init 里调用） */
void   bt_link_task(void);              /* 主循环调用：发数据（不阻塞） */
int    bt_link_command(uint8 ch);       /* 处理 b/v/g 命令，返回 1=已处理 */
void   bt_link_flush(void);             /* 把缓冲里剩下的字节发完 */
void   bt_link_off(void);               /* 强制关闭（比如开了逐飞助手示波器） */

int    bt_link_is_on(void);             /* 二进制链路是否开着 */
uint32 bt_link_dropped(void);           /* 因为缓冲满而丢掉的帧数 */

#endif /* BT_LINK_H */
