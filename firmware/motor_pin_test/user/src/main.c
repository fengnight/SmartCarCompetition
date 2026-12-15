/* ============================================================
 * main.c —— 马达引脚 / 正反转 独立测试程序
 * ------------------------------------------------------------
 * 和主程序完全独立：不初始化摄像头、不跑视觉、不启动控制中断。
 * 只用：逐飞库(TFT180 显示、PWM/GPIO、延时、串口) + 你的 key.c/key.h。
 *
 * 按键（key.c 是松手触发，按一下松手即可）：
 *   M      运行 / 停止
 *   U / D  选择测试对象：左轮 / 右轮 / 两轮（循环）
 *   L      反转（DIR 低电平）      R  正转（DIR 高电平）
 *   A      减速                   B  加速
 *
 * 上电默认 STOP，必须按 M 才会输出，防止一上电车就冲出去。
 * 每次按键都会在调试串口(UART3, 115200)打印当前状态和引脚。
 * ============================================================ */

#include "zf_common_headfile.h"
#include "test_config.h"
#include "test_motor.h"
#include "key.h"

#define SEL_LEFT    0
#define SEL_RIGHT   1
#define SEL_BOTH    2

static uint8  s_sel    = SEL_LEFT;   /* 当前选中的轮子 */
static uint8  s_run    = 0;          /* 0=停 1=运行 */
static int8   s_dir_l  = 1;          /* +1=正转 -1=反转 */
static int8   s_dir_r  = 1;
static int    s_speed  = TEST_SPEED_DEFAULT;   /* 占空比幅值 */
static uint16 s_cols   = 16;         /* 屏幕一行能显示的字符数 */
static uint16 s_rows   = 10;
static char   s_tmp[32];             /* snprintf 临时缓存 */
static char   s_row[21];             /* 补空格后的整行文本 */

/* ---------------- 屏幕（直接用逐飞库 TFT180 函数） ---------------- */
static void screen_init_local(void)
{
    uint8 land = (TEST_SCREEN_DIR == TFT180_CROSSWISE) ||
                 (TEST_SCREEN_DIR == TFT180_CROSSWISE_180);

    tft180_set_dir(TEST_SCREEN_DIR);      /* 方向要在 init 之前设置 */
    tft180_init();
    tft180_set_font(TFT180_8X16_FONT);
    tft180_set_color(RGB565_WHITE, RGB565_BLACK);
    tft180_full(RGB565_BLACK);

    s_cols = land ? 20 : 16;
    s_rows = land ? 8  : 10;
}

/* 按行显示：先补满空格再显示，数字变短不会留下旧字符 */
static void screen_show_line(uint16 row, const char *text)
{
    uint16 i, n;

    if (row >= s_rows) return;

    for (i = 0; i < s_cols; i++) s_row[i] = ' ';
    s_row[s_cols] = '\0';

    n = (uint16)strlen(text);
    if (n > s_cols) n = s_cols;
    for (i = 0; i < n; i++) s_row[i] = text[i];

    tft180_show_string(0, (uint16)(row * 16), s_row);
}

/* ---------------- 状态与显示 ---------------- */
static const char *sel_name(uint8 sel)
{
    if (sel == SEL_RIGHT) return "RIGHT";
    if (sel == SEL_BOTH)  return "BOTH";
    return "LEFT";
}

static const char *dir_name(int8 dir)
{
    return (dir > 0) ? "FWD" : "REV";
}

static void motor_apply(void)
{
    int l = 0;
    int r = 0;

    if (s_run)
    {
        if (s_sel == SEL_LEFT  || s_sel == SEL_BOTH) l = s_dir_l * s_speed;
        if (s_sel == SEL_RIGHT || s_sel == SEL_BOTH) r = s_dir_r * s_speed;
    }
    test_motor_set(l, r);
}

static void screen_refresh(void)
{
    int l = 0, r = 0;

    if (s_run)
    {
        if (s_sel == SEL_LEFT  || s_sel == SEL_BOTH) l = s_speed;
        if (s_sel == SEL_RIGHT || s_sel == SEL_BOTH) r = s_speed;
    }

    screen_show_line(0, "MOTOR TEST V2");

    snprintf(s_tmp, sizeof(s_tmp), "SEL %-6s %s", sel_name(s_sel), s_run ? "RUN" : "STOP");
    screen_show_line(1, s_tmp);

    snprintf(s_tmp, sizeof(s_tmp), "L:%s R:%s", dir_name(s_dir_l), dir_name(s_dir_r));
    screen_show_line(2, s_tmp);

    snprintf(s_tmp, sizeof(s_tmp), "SPD %d (%d%%)", s_speed, s_speed / 100);
    screen_show_line(3, s_tmp);

    snprintf(s_tmp, sizeof(s_tmp), "OUT L:%d%% R:%d%%", l / 100, r / 100);
    screen_show_line(4, s_tmp);

    if (s_sel == SEL_LEFT)
        screen_show_line(5, "PIN E9/E11");
    else if (s_sel == SEL_RIGHT)
        screen_show_line(5, "PIN E14/E13");
    else
        screen_show_line(5, "PIN E9+E14");

    screen_show_line(6, "M:GO/STOP");
    screen_show_line(7, "U/D:SEL L/R:DIR");
    screen_show_line(8, "A/B:SPEED");

    snprintf(s_tmp, sizeof(s_tmp), "DIRPIN L%d R%d",
             gpio_get_level(TEST_MOTOR_L_DIR_PIN),
             gpio_get_level(TEST_MOTOR_R_DIR_PIN));
    screen_show_line(9, s_tmp);
}

static void log_state(void)
{
    int l = 0, r = 0;

    if (s_run)
    {
        if (s_sel == SEL_LEFT  || s_sel == SEL_BOTH) l = s_dir_l * s_speed;
        if (s_sel == SEL_RIGHT || s_sel == SEL_BOTH) r = s_dir_r * s_speed;
    }

    printf("[TEST] sel=%s run=%s L=%s R=%s spd=%d outL=%d outR=%d\r\n",
           sel_name(s_sel), s_run ? "RUN" : "STOP",
           dir_name(s_dir_l), dir_name(s_dir_r), s_speed, l, r);
}

/* ---------------- 按键处理 ---------------- */
static void test_apply_changes(void)
{
    motor_apply();
    screen_refresh();
    log_state();
}

static void test_key(uint8_t k)
{
    switch (k)
    {
    case KEY_M:                       /* 运行 / 停止 */
        s_run = s_run ? 0 : 1;
        test_apply_changes();
        break;

    case KEY_U:                       /* 上一个测试对象 */
        s_sel = (s_sel == SEL_LEFT) ? SEL_BOTH : (uint8)(s_sel - 1);
        test_apply_changes();
        break;

    case KEY_D:                       /* 下一个测试对象 */
        s_sel = (s_sel == SEL_BOTH) ? SEL_LEFT : (uint8)(s_sel + 1);
        test_apply_changes();
        break;

    case KEY_L:                       /* 反转 */
        if (s_sel == SEL_BOTH)      { s_dir_l = -1; s_dir_r = -1; }
        else if (s_sel == SEL_LEFT)   s_dir_l = -1;
        else                          s_dir_r = -1;
        test_apply_changes();
        break;

    case KEY_R:                       /* 正转 */
        if (s_sel == SEL_BOTH)      { s_dir_l = 1; s_dir_r = 1; }
        else if (s_sel == SEL_LEFT)   s_dir_l = 1;
        else                          s_dir_r = 1;
        test_apply_changes();
        break;

    case KEY_A:                       /* 减速 */
        s_speed -= TEST_SPEED_STEP;
        if (s_speed < TEST_SPEED_MIN) s_speed = TEST_SPEED_MIN;
        test_apply_changes();
        break;

    case KEY_B:                       /* 加速 */
        s_speed += TEST_SPEED_STEP;
        if (s_speed > TEST_SPEED_MAX) s_speed = TEST_SPEED_MAX;
        test_apply_changes();
        break;

    default:
        break;
    }
}

int main(void)
{
    clock_init(SYSTEM_CLOCK_120M);

    /* 安全第一步：先把电机引脚初始化并停住，再做串口/屏幕初始化。
     * 逐飞 TFT180 初始化里有约 250ms 延时；如果先初始化屏幕，
     * 这段时间 E9/E14/E11/E13 还是悬空输入，有的驱动板会把
     * 悬空 PWM 当成高电平，导致上电瞬间轮子全速转。 */
    test_motor_init();                /* 方向脚先输出低，PWM 配置为 0 */
    test_motor_stop();                /* 再确保 PWM=0、DIR=0 */

    debug_init();                     /* 调试串口 UART3: B10/B11, 115200 */

    printf("\r\n===== MOTOR PIN TEST V2 =====\r\n");
    printf("LEFT : PWM=E9  DIR=E11  INVERT=%d\r\n", TEST_MOTOR_L_DIR_INVERT);
    printf("RIGHT: PWM=E14 DIR=E13  INVERT=%d\r\n", TEST_MOTOR_R_DIR_INVERT);
    printf("Keys: M=GO/STOP  U/D=select  L/R=REV/FWD  A/B=speed\r\n");

    screen_init_local();
    key_SN74_init();                  /* 7 键按键板：D8/B12/B14 */
    test_motor_stop();

    pit_ms_init(TIM6_PIT, 1);         /* 1ms 中断里调用 key_tick()，见 isr.c */

    s_sel   = SEL_LEFT;
    s_run   = 0;
    s_dir_l = 1;
    s_dir_r = 1;
    s_speed = TEST_SPEED_DEFAULT;

    screen_refresh();
    printf("READY. motors stopped. Press M to run.\r\n");

    while (1)
    {
        uint8_t k = key_GetNum();     /* 松手后返回一次键值，读后清零 */
        if (k) test_key(k);
    }
}
