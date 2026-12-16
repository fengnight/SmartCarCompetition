#include "zf_common_headfile.h"
#include "config.h"
#include "bsp_beep.h"

/* 还剩多少毫秒要响；0 = 静音。只在 5ms 控制中断里加减，不需要临界区。 */
static volatile int s_left_ms = 0;

/* ---------------- 底层：开/关 ---------------- */
static void beep_out(int on)
{
#if BEEP_ENABLE
#if BEEP_USE_PWM
    /* 方波：50% 占空比最响（有源/无源蜂鸣器都能响）。
     * 逐飞库里 PWM_DUTY_MAX = 10000，所以一半是 5000。 */
    pwm_set_duty(BEEP_PWM_PIN, on ? (PWM_DUTY_MAX / 2) : 0);
#else
    /* 老写法：有源蜂鸣器给电平就响 */
    gpio_set_level(BEEP_GPIO_PIN, on ? (BEEP_ACTIVE_HIGH ? 1 : 0)
                                    : (BEEP_ACTIVE_HIGH ? 0 : 1));
#endif
#else
    (void)on;
#endif
}

void bsp_beep_init(void)
{
#if BEEP_ENABLE
#if BEEP_USE_PWM
    /* 先按 0% 占空比初始化：上电瞬间不会“啪”一声 */
    pwm_init(BEEP_PWM_PIN, BEEP_FREQ, 0);
#else
    /* 先输出“不响”电平再配成推挽输出，避免上电瞬间叫一声 */
    gpio_init(BEEP_GPIO_PIN, GPO, BEEP_ACTIVE_HIGH ? 0 : 1, GPO_PUSH_PULL);
#endif
    s_left_ms = 0;

#if (BEEP_BOOT_MS > 0)
    /* 上电自检：“嘀—嘀”两声。听不到就说明蜂鸣器/接线/驱动方式不对，
     * 不用等环岛进环就能发现问题。这里还没开控制中断，可以阻塞。 */
    beep_out(1);            system_delay_ms(BEEP_BOOT_MS);
    beep_out(0);            system_delay_ms(BEEP_BOOT_MS);
    beep_out(1);            system_delay_ms(BEEP_BOOT_MS);
    beep_out(0);
#endif
#else
    /* 没装蜂鸣器：整个模块空操作 */
#endif
}

void bsp_beep_start(int ms)
{
#if BEEP_ENABLE
    if (ms <= 0) return;
    s_left_ms = ms;
    beep_out(1);
#else
    (void)ms;
#endif
}

void bsp_beep_stop(void)
{
#if BEEP_ENABLE
    s_left_ms = 0;
    beep_out(0);
#endif
}

void bsp_beep_tick(void)
{
#if BEEP_ENABLE
    if (s_left_ms <= 0) return;
    s_left_ms -= CONTROL_PERIOD_MS;
    if (s_left_ms <= 0) {
        s_left_ms = 0;
        beep_out(0);
    }
#endif
}

int bsp_beep_is_on(void)
{
#if BEEP_ENABLE
    return s_left_ms > 0 ? 1 : 0;
#else
    return 0;
#endif
}
