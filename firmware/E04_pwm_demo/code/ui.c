#include "ui.h"
#include "config.h"
#include "app.h"
#include "dbg.h"
#include "key.h"
#include "screen.h"
#include "control.h"
#include "common_var.h"
#include "param_store.h"
#include "ring_ctrl.h"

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
/* 参数表统一放在 param_store.c：屏幕、蓝牙、Flash 用的是同一份。
 * 所以屏幕上调的、上位机调的、存进 Flash 的都是同一组值；
 * 加一个可调参数只要去 param_store.c 的表里加一行，这里自动就能调到。 */
#define N_PARAM     (param_store_count())

static uint8  s_sel;              /* 选中的参数 */
static uint8  s_dirty = 1;        /* 1 = 参数区要重画 */
static uint32 s_tlast;            /* 上次刷状态行 */
static uint32 s_start_at;         /* 非 0 = 正在倒计时 */
static char   s_txt[20];

/* ---------------- 环岛调试（没有串口时，屏幕就是唯一的眼睛） ----------------
 * 每趟按 M 起跑时清零，跑完停车后 row3 显示：
 *   E04R2L G00110010
 *   E04 = 这趟一共多少帧认出环岛候选（正常应该有几十）
 *   R2  = 环岛状态机相位（0 空闲 1 确认中 2 入环打角 3 环内 4 出环 5 冷却）
 *   L/R = 入环方向
 *   G   = 8 道判定的失败情况，1 = 这道没过，从左到右是 bit7..bit0
 *         （bit 定义见 ring_ctrl.h 的 R_GATE_xxx） */
static int    s_ring_ev;          /* 候选帧计数（含没在 RUN 时的） */
static int    s_ring_ev_run;      /* 其中在 RUN 状态下的帧数 */
static int    s_ring_dbg;         /* 出现过的失败门位（按位或） */
static int    s_ring_phase;       /* 最近一次非空闲相位 */
static int    s_ring_side;        /* 最近一次入环方向 */
static int    s_ring_run_prev;    /* 上一轮是否在跑，用于检测起跑沿 */
static int    s_ring_reason;      /* 最近一次撤销/失败的原因码 */
static int    s_ring_reason_seen; /* 上一次看到的原因码，用来捕获变化 */
static int    s_ring_hits;        /* 最近一次打角/环内的命中数 */
static int    s_ring_miss;        /* 最近一次确认阶段的丢帧数 */
static uint32 s_ring_faults;      /* 已看到的撤销次数，用于捕获新原因 */
static uint32 s_ring_frames;      /* 上一次统计到的视觉帧号 */

static void ui_ring_track(void)
{
    uint32 fc = app_get_frames();
    int running;
    ring_state_t rs;

    if (fc == s_ring_frames) return;      /* 没有新图，不重复计数 */
    s_ring_frames = fc;

    running = app_is_enabled();
    if (running && !s_ring_run_prev) {    /* 新的一趟，清零 */
        s_ring_ev = 0;
        s_ring_dbg = 0;
        s_ring_phase = 0;
        s_ring_side = 0;
        s_ring_reason = 0;
        s_ring_reason_seen = R_REASON_NOT_RUNNING;
        s_ring_ev_run = 0;
        s_ring_hits = 0;
        s_ring_miss = 0;
    }
    s_ring_run_prev = running;

    if (ring_frame.evidence) ++s_ring_ev;
    s_ring_dbg |= ring_frame.dbg;

    rs = app_ring_snapshot();
    if (rs.phase != R_IDLE) {
        s_ring_phase = (int)rs.phase;
        s_ring_side = rs.side;
    }
    if (rs.phase >= R_TURN_IN && rs.phase <= R_EXIT) {
        s_ring_hits = rs.hits;
        s_ring_miss = rs.miss;
    }
    if (rs.faults != s_ring_faults) {     /* 新的撤销：记下原因码 */
        s_ring_faults = rs.faults;
        s_ring_reason = (int)rs.reason;
    }
    /* 确认阶段失败（证据中断/断帧）不走 abort_ring，faults 不增加，
     * 所以要单独盯着 reason 的变化，否则屏幕上永远显示 RS0。 */
    if (rs.reason != s_ring_reason_seen) {
        s_ring_reason_seen = (int)rs.reason;
        if (rs.reason != R_REASON_NONE && rs.reason != R_REASON_NOT_RUNNING)
            s_ring_reason = (int)rs.reason;
    }
    if (running && ring_frame.evidence) ++s_ring_ev_run;
}

static void ui_adjust(float d)
{
    const param_desc_t *p = param_store_at(s_sel);
    int r;

    if (!p) return;
    r = param_store_set(s_sel, param_store_value(s_sel) + d);
    if (r <= 0) return;                 /* 0 = 已经在上下限，没变化 */

    s_dirty = 1;
    printf("[UI] %s = %.*f\r\n",
           p->name, (int)p->dot, (double)param_store_value(s_sel));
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
    case KEY_L: ui_adjust(-param_store_at(s_sel)->step_lo); break;
    case KEY_R: ui_adjust(+param_store_at(s_sel)->step_lo); break;
    case KEY_A: ui_adjust(-param_store_at(s_sel)->step_hi); break;
    case KEY_B: ui_adjust(+param_store_at(s_sel)->step_hi); break;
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

    /* row3：默认是按键提示（末尾 * = 有改动还没存进 Flash）；
     * 这趟只要出现过环岛候选或进过环岛相位，就改显示环岛调试信息，
     * 一直保留到下次按 M 起跑。 */
    if (s_ring_ev || s_ring_phase) {
        int d = s_ring_dbg;
        /* 两页轮换，每 2 秒换一次，停车看两页就够：
         *   页A E04R2L G00110010 = 候选帧 / 相位 / 方向 / 门位
         *   页B RS7 F3 H1 M1     = 撤销原因 / 撤销次数 / 命中 / 丢帧 */
        if ((now / 2000u) & 1u) {
            snprintf(s_txt, sizeof(s_txt), "RS%d F%u H%d W%d",
                     s_ring_reason, (unsigned)(s_ring_faults > 99u ? 99u : s_ring_faults),
                     s_ring_hits > 9 ? 9 : s_ring_hits,
                     s_ring_ev_run > 99 ? 99 : s_ring_ev_run);
        } else {
            /* E04R2L G00110010 = 16 字符，竖屏刚好一屏宽 */
            snprintf(s_txt, sizeof(s_txt), "E%02dR%d%s G%d%d%d%d%d%d%d%d",
                     s_ring_ev > 99 ? 99 : s_ring_ev, s_ring_phase,
                     s_ring_side < 0 ? "L" : s_ring_side > 0 ? "R" : "-",
                     (d >> 7) & 1, (d >> 6) & 1, (d >> 5) & 1, (d >> 4) & 1,
                     (d >> 3) & 1, (d >> 2) & 1, (d >> 1) & 1, d & 1);
        }
        screen_line(3, s_txt);
    } else {
        screen_line(3, param_store_dirty() ? "M GO UDLR AB  *" : "M GO UDLR AB   ");
    }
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
        const param_desc_t *p = param_store_at(idx);

        /* >kp 0.0200 = 10 字符 */
        if (!p) break;
        snprintf(s_txt, sizeof(s_txt), "%c%-2s %.*f",
                 (idx == s_sel) ? '>' : ' ', p->name, (int)p->dot,
                 (double)param_store_value(idx));
        screen_line((uint16)(4 + i), s_txt);
    }
}

void ui_task(void)
{
    uint32 now;
    uint8_t k = key_GetNum();       /* 取走即清零 */

    if (k) ui_key(k);

    now = app_get_ms();

    ui_ring_track();               /* 每张新图统计一次环岛候选/门位 */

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