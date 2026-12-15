#ifndef SCREEN_H
#define SCREEN_H

/* ============================================================
 * screen.h —— 车上 TFT180（1.8寸，SPI）的薄封装
 * ------------------------------------------------------------
 * 显示函数用逐飞库现成的 tft180_show_string()，这里只做两件事：
 *   1. 按"行"画，一行 = 16 像素（8x16 字体）；
 *   2. 短文本用空格补满整行，数字位数变少时不会留下旧字符。
 * 列/行数由 config.h 的 SCREEN_DIR 决定：
 *   横屏 160x128 → 20 列 x 8 行；竖屏 128x160 → 16 列 x 10 行。
 * 没装屏（SCREEN_ENABLE=0）时全部是空操作。
 * ============================================================ */

#include "zf_common_headfile.h"
#include "config.h"

void    screen_init(void);
void    screen_line(uint16 row, const char *text);   /* row 超范围自动忽略 */
uint16  screen_cols(void);                          /* 横 20 / 竖 16，没装屏 0 */
uint16  screen_rows(void);                          /* 横 8  / 竖 10，没装屏 0 */
int     screen_ok(void);

#endif /* SCREEN_H */