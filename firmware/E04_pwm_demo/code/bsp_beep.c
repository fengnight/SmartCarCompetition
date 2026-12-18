#include "zf_common_headfile.h"
#include "config.h"
#include "bsp_beep.h"

/* 还剩多少毫秒要响；0 = 静音。只在 5ms 控制中断里加减，不需要临界区。 */
static volatile int s_left_ms = 0;

/* 软件方波的当前电平（只在 BEEP_SOFT_TONE 模式下用） */
#if BEEP_ENABLE && BEEP_SOFT_TONE && (BEEP_USE_PWM == 0)
static volatile uint8 s_level = 0;

/* 静态输出：on=1 交给方波节拍去翻；on=0 立刻拉到"不响"电平 */
static void beep_level(int on)
{
    uint8 lv = on ? s_level : 0;
    if (!BEEP_ACTIVE_HIGH) lv = (uint8)(lv ? 0 : 1);
    gpio_set_level(BEEP_GPIO_PIN, lv);
}

/* 上电自检用：阻塞式方波（这时还没开定时器中断，可以拖时间） */
static void beep_block_tone(int ms)
{
    int i;
    for (i = 0; i < ms; i++) {      /* 每 1ms 翻一次 → 约 500Hz */
        s_level ^= 1;
        gpio_set_level(BEEP_GPIO_PIN,
                       BEEP_ACTIVE_HIGH ? s_level : (uint8)(s_level ? 0 : 1));
        system_delay_us(1000);
    }
    s_level = 0;
    gpio_set_level(BEEP_GPIO_PIN, BEEP_ACTIVE_HIGH ? 0 : 1);
}
#endif

/* ---------------- 底层：开/关 ---------------- */
static void beep_out(int on)
{
#if !BEEP_ENABLE
    (void)on;
#elif BEEP_USE_PWM
    /* 方波：50% 占空比最响（有源/无源蜂鸣器都能响）。
     * 逐飞库里 PWM_DUTY_MAX = 10000，所以一半是 5000。
     * 注意：这条路要求引脚真的能出 PWM —— A8 不行，见 config.h 的说明。 */
    pwm_set_duty(BEEP_PWM_PIN, on ? (PWM_DUTY_MAX / 2) : 0);
#elif BEEP_SOFT_TONE
    /* 软方波：这里只管开/关，波形由 bsp_beep_tone_tick() 每 1ms 翻一次 */
    beep_level(on);
#else
    /* 有源蜂鸣器：给电平就响 */
    gpio_set_level(BEEP_GPIO_PIN, on ? (BEEP_ACTIVE_HIGH ? 1 : 0)
                                    : (BEEP_ACTIVE_HIGH ? 0 : 1));
#endif
}

void bsp_beep_init(void)
{
#if BEEP_ENABLE
#if BEEP_USE_PWM
    /* 先按 0% 占空比初始化：上电瞬间不会"啪"一声 */
    pwm_init(BEEP_PWM_PIN, BEEP_FREQ, 0);
#else
    /* 先输出"不响"电平再配成推挽输出，避免上电瞬间叫一声 */
    gpio_init(BEEP_GPIO_PIN, GPO, BEEP_ACTIVE_HIGH ? 0 : 1, GPO_PUSH_PULL);
#endif
    s_left_ms = 0;

#if (BEEP_BOOT_MS > 0)
    /* 上电自检："嘀—嘀"两声。听不到就说明蜂鸣器/接线/驱动方式不对，
     * 不用等环岛进环就能发现问题。这里还没开控制中断，可以阻塞。 */
#if BEEP_SOFT_TONE && (BEEP_USE_PWM == 0)
    beep_block_tone(BEEP_BOOT_MS);          /* 无源：必须给方波 */
    system_delay_ms(BEEP_BOOT_MS);
    beep_block_tone(BEEP_BOOT_MS);
#else
    beep_out(1);            system_delay_ms(BEEP_BOOT_MS);
    beep_out(0);            system_delay_ms(BEEP_BOOT_MS);
    beep_out(1);            system_delay_ms(BEEP_BOOT_MS);
    beep_out(0);
#endif
#endif
#else
    /* 没装蜂鸣器：整个模块空操作 */
#endif

#if BEEP_ENABLE && BEEP_SOFT_TONE && (BEEP_USE_PWM == 0)
    /* 软件方波的时基：半周期进一次中断翻电平。
     * 500000 / Hz = 半周期(us)，2.7kHz → 185us。
     * 为什么不用"5ms 里连调 5 次"：那 5 次是背靠背的，实际频率几十 kHz，
     * 蜂鸣器不动；上电自检用的是真延时，所以"上电能响、跑起来不响"。 */
    pit_us_init(BEEP_TONE_PIT, (uint32)(500000u / BEEP_FREQ));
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

/* 1ms 节拍里调（app_tick 里那段拆成 5 次 key_tick() 的循环）。
 * 注意：这里**不能**用来产生方波 —— 那 5 次是背靠背执行的，翻转间隔等于
 * key_tick() 的执行时间（几十 us），频率跑到几十 kHz，蜂鸣器不响。
 * 真正的方波时基是 BEEP_TONE_PIT（见 bsp_beep_pit）。 */
void bsp_beep_tone_tick(void)
{
}

/* 软件方波：由 BEEP_TONE_PIT 的定时器中断按半个周期调用一次 */
void bsp_beep_pit(void)
{
#if BEEP_ENABLE && BEEP_SOFT_TONE && (BEEP_USE_PWM == 0)
    if (s_left_ms <= 0) return;
    s_level ^= 1;
    gpio_set_level(BEEP_GPIO_PIN,
                   BEEP_ACTIVE_HIGH ? s_level : (uint8)(s_level ? 0 : 1));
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
