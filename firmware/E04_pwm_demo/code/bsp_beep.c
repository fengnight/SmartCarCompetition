#include "zf_common_headfile.h"
#include "config.h"
#include "bsp_beep.h"

/* 还剩多少毫秒要响；0 = 静音。只在 5ms 控制中断里加减，不需要临界区。 */
static volatile int s_left_ms = 0;

static void beep_level(int on)
{
#if BEEP_ENABLE
    gpio_set_level(BEEP_PIN, on ? (BEEP_ACTIVE_HIGH ? 1 : 0)
                               : (BEEP_ACTIVE_HIGH ? 0 : 1));
#else
    (void)on;
#endif
}

void bsp_beep_init(void)
{
#if BEEP_ENABLE
    /* 先输出“不响”电平再配成推挽输出，避免上电瞬间叫一声 */
    gpio_init(BEEP_PIN, GPO, BEEP_ACTIVE_HIGH ? 0 : 1, GPO_PUSH_PULL);
    s_left_ms = 0;
#else
    /* 没装蜂鸣器：整个模块空操作 */
#endif
}

void bsp_beep_start(int ms)
{
#if BEEP_ENABLE
    if (ms <= 0) return;
    s_left_ms = ms;
    beep_level(1);
#else
    (void)ms;
#endif
}

void bsp_beep_tick(void)
{
#if BEEP_ENABLE
    if (s_left_ms <= 0) return;
    s_left_ms -= CONTROL_PERIOD_MS;
    if (s_left_ms <= 0) {
        s_left_ms = 0;
        beep_level(0);
    }
#endif
}
