#include "screen.h"

#if SCREEN_ENABLE

/* 分辨率跟着方向变（见 zf_device_tft180.c 的 tft180_set_dir）：
 *   横屏 160x128 → 20 列 x 8 行
 *   竖屏 128x160 → 16 列 x 10 行
 * 注意：TFT180_CROSSWISE / TFT180_PORTAIT 是**枚举**不是宏，
 * 所以这里用运行时判断，不能写 #if（写了会被当成 0）。
 */
#define SC_COLS_MAX     20                      /* 两种方向里最宽的那个 */

static int    s_ok   = 0;
static uint16 s_cols = SC_COLS_MAX;
static uint16 s_rows = 8;
static char   s_buf[SC_COLS_MAX + 1];

void screen_init(void)
{
    uint8 land = (uint8)((SCREEN_DIR == TFT180_CROSSWISE) ||
                         (SCREEN_DIR == TFT180_CROSSWISE_180));

    /* 方向必须在 init 之前设置：init 里会用它算显示区域、写扫描方向 */
    tft180_set_dir(SCREEN_DIR);
    tft180_init();
    tft180_set_font(TFT180_8X16_FONT);
    tft180_set_color(RGB565_WHITE, RGB565_BLACK);
    tft180_full(RGB565_BLACK);

    s_cols = land ? 20 : 16;
    s_rows = land ? 8  : 10;
    s_ok   = 1;
}

void screen_line(uint16 row, const char *text)
{
    uint16 i, n;

    if (!s_ok || row >= s_rows) return;

    /* 先补满空格，数字变短时不会留下旧字符 */
    for (i = 0; i < s_cols; i++) s_buf[i] = ' ';
    s_buf[s_cols] = '\0';

    n = (uint16)strlen(text);
    if (n > s_cols) n = s_cols;                 /* 超长截断，绝不越界 */
    for (i = 0; i < n; i++) s_buf[i] = text[i];

    tft180_show_string(0, (uint16)(row * 16), s_buf);
}

uint16 screen_cols(void) { return s_ok ? s_cols : 0; }
uint16 screen_rows(void) { return s_ok ? s_rows : 0; }
int    screen_ok(void)   { return s_ok; }

#else

void   screen_init(void)                      { }
void   screen_line(uint16 row, const char *t) { (void)row; (void)t; }
uint16 screen_cols(void)                      { return 0; }
uint16 screen_rows(void)                      { return 0; }
int    screen_ok(void)                        { return 0; }

#endif