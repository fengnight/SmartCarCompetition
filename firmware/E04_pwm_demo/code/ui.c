#include "ui.h"
#include "config.h"
#include "app.h"
#include "dbg.h"
#include "key.h"
#include "screen.h"
#include "control.h"
#include "common_var.h"

/* ============================================================
 * ui.c —— 开局启停 + 现场调参
 * ------------------------------------------------------------
 * 屏幕：TFT180 8x16 字体，一行 16 像素高。
 *   横屏 160x128 → 20 列 x 8 行
 *   竖屏 128x160 → 16 列 x 10 行
 * 所以**每行文本都按 16 个字符写**（竖屏最窄也一样放得下），
 * 多出来的列横屏时留白，不会越界。
 *
 *   row0 状态/帧率/摄像头   row1 误差/转向
 *   row2 速度/左右占空比    row3 按键提示
 *   row4~ 参数表（跟着光标滚，屏高多少就用多少行）
 *
 * 按键（松手触发）：M 启停  U/D 选参数  L/R 小步  A/B 大步
 * ============================================================ */
#define N_PARAM     (sizeof(s_par) / sizeof(s_par[0]))

typedef struct {
    const char *name;       /* 屏幕上叫啥 */
    float      *val;        /* 改的是哪个参数 */
    float       lo, hi;     /* L/R 与 A/B 的步长 */
    float       min, max;   /* 上下限 */
    uint8       dot;        /* 显示几位小数 */
} ui_par_t;

static ui_par_t s_par[] = {
    { "KP", &g_control_params.steer_kp,    0.0010f, 0.0050f, 0.0f, 0.1000f, 4 },
    { "KI", &g_control_params.steer_ki,    0.0002f, 0.0010f, 0.0f, 0.0200f, 4 },
    { "KD", &g_control_params.steer_kd,    0.0001f, 0.0005f, 0.0f, 0.0100f, 4 },
    { "T",  &g_control_params.base_speed,  0.0500f, 0.1000f, 0.1f, 1.0000f, 2 },
    { "DF", &g_control_params.diff_gain,   0.0500f, 0.2000f, 0.1f, 1.5000f, 2 },
    { "SM", &g_control_params.steer_max,   0.0500f, 0.2000f, 0.2f, 1.0000f, 2 },
};

static uint8  s_sel;              /* 选中的参数 */
static uint8  s_dirty = 1;        /* 1 = 参数区要重画 */
static uint32 s_tlast;            /* 上次刷状态行 */
static uint32 s_start_at;         /* 非 0 = 正在倒计时 */
static char   s_txt[20];

static void ui_adjust(float d)
{
    ui_par_t *p = &s_par[s_sel];
    float v = *p->val + d;

    if (v < p->min) v = p->min;
    if (v > p->max) v = p->max;
    if (v == *p->val) return;

    *p->val = v;
    s_dirty = 1;
    printf("[UI] %s = %.*f\r\n", p->name, (int)p->dot, (double)v);
}

static void ui_stop(void)
{
    s_start_at = 0;
    dbg_set_mode(DBG_STOP);        /* 里面会 app_set_enable(0) + 停电机 */
    printf("[UI] STOP\r\n");
    s_dirty = 1;
}

static void ui_start_req(void)
{
    if (!app_cam_ready()) {        /* 摄像头没图就别启动，安全第一 */
        printf("[UI] camera not ready\r\n");
        return;
    }
    s_start_at = app_get_ms() + UI_START_DELAY_MS;
    s_dirty = 1;
}

static void ui_key(uint8_t k)
{
    switch (k) {
    case KEY_M:
        if (s_start_at)            s_start_at = 0;      /* 倒计时中：取消 */
        else if (app_is_enabled()) ui_stop();
        else                       ui_start_req();
        break;
    case KEY_U: s_sel = (uint8)((s_sel + N_PARAM - 1) % N_PARAM); s_dirty = 1; break;
    case KEY_D: s_sel = (uint8)((s_sel + 1) % N_PARAM);           s_dirty = 1; break;
    case KEY_L: ui_adjust(-s_par[s_sel].lo); break;
    case KEY_R: ui_adjust(+s_par[s_sel].lo); break;
    case KEY_A: ui_adjust(-s_par[s_sel].hi); break;
    case KEY_B: ui_adjust(+s_par[s_sel].hi); break;
    default: break;
    }
}

/* 前三行状态 + 一行提示：每行都控制在 16 个字符以内 */
static void ui_status(void)
{
    uint32 now = app_get_ms();

    if (s_start_at) {
        uint32 left = (s_start_at > now) ? (s_start_at - now) : 0;
        snprintf(s_txt, sizeof(s_txt), "START %lu.%lus",
                 (unsigned long)(left / 1000), (unsigned long)((left % 1000) / 100));
    } else {
        snprintf(s_txt, sizeof(s_txt), "%-4s%2dfps C:%s",
                 app_is_enabled() ? "RUN" : "STOP", dbg_get_fps(),
                 app_cam_ready() ? "OK" : "--");
    }
    screen_line(0, s_txt);

    /* E +12.3 S+0.25 = 14 字符 */
    snprintf(s_txt, sizeof(s_txt), "E%+6.1f S%+5.2f",
             (double)m7_0_data.cam_err, (double)app_get_steer());
    screen_line(1, s_txt);

    /* V0.62 62/62 = 12 字符：占空比换算成百分比，省得数字太长 */
    snprintf(s_txt, sizeof(s_txt), "V%4.2f %2d/%2d",
             (double)app_get_speed(), app_get_duty_l() / 100, app_get_duty_r() / 100);
    screen_line(2, s_txt);

    screen_line(3, "M:GO UD LR AB");
}

/* 参数区：屏高减 4 行，光标走出去就跟着滚 */
static void ui_params(void)
{
    uint16 i, first = 0;
    uint16 vis = (uint16)(screen_rows() - 4);

    if (vis > N_PARAM) vis = (uint16)N_PARAM;
    if (s_sel >= vis) first = (uint16)(s_sel - vis + 1);

    for (i = 0; i < vis; i++) {
        uint16 idx = (uint16)(first + i);
        ui_par_t *p = &s_par[idx];

        /* >KP 0.0200 = 10 字符 */
        snprintf(s_txt, sizeof(s_txt), "%c%-2s %.*f",
                 (idx == s_sel) ? '>' : ' ', p->name, (int)p->dot, (double)*p->val);
        screen_line((uint16)(4 + i), s_txt);
    }
}

void ui_task(void)
{
    uint32 now;
    uint8_t k = key_GetNum();       /* 取走即清零 */

    if (k) ui_key(k);

    now = app_get_ms();

    /* 倒计时到点 → 真正启动 */
    if (s_start_at && (int32)(now - s_start_at) >= 0) {
        s_start_at = 0;
        if (app_cam_ready()) {
            dbg_set_mode(DBG_RUN);
            printf("[UI] GO\r\n");
        } else {
            printf("[UI] abort: no camera\r\n");
        }
        s_dirty = 1;
    }

    if (!screen_ok()) { s_dirty = 0; return; }

    if (s_dirty || (uint32)(now - s_tlast) >= UI_REFRESH_MS) {
        ui_status();
        s_tlast = now;
    }
    if (s_dirty) {
        s_dirty = 0;
        ui_params();
    }
}

void ui_init(void)
{
    screen_init();
    printf("[UI] M=GO/STOP  U/D=select  L/R=step  A/B=big step\r\n");
}