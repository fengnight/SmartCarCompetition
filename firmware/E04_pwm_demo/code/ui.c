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
 * row3（第四行）是"环岛记录"的入口：光标用 U 一直往上走会停在这一行，
 * 这时按 R 进下一层，看本趟每次环岛检测的明细；在那一层按 L 退回。
 *   主层 row3：>RING 3 ev  R>      （3 = 本趟检测到几次）
 *   环岛层页0（汇总）：EV3 F0 / E10 W10 / C7 H0 / T15 X11 / PH5L RS0 / G位图
 *   环岛层页1..n（每次一条）：EV1/3 L P5 / PH5 RS0 C7 / T312 X1180 Y300 /
 *                            LS2 D100 TS6210 / E10 H2 B37 / EM62 TT2712 / G位图
 *   E = 候选帧数（10 = 锁存一次，只认出 1 帧）
 *   W = 其中在 RUN 状态下的帧数（E 有值但 W=0 → 那是停车后才认的）
 *   PH= 这一次到达的最高相位（1 确认 2 打角 3 环内 4 出环 5 冷却）
 *   RS= 结束/失败原因（见 ring_ctrl.h 的 ring_reason_t）
 *   C = 确认阶段失败次数；T/X/Y = 打角/环内/出环 实际时长(ms)；TT = 整次时长
 *   P = 连续"8 道门全过"的最长帧数 —— 用来定 rentryn（抗误触发）：
 *       P 只有 1、车又误触发 → 就是单帧毛刺；P 有 5~20 → 真入口一直很稳，
 *       rentryn 设 2~3 基本不会误伤真环岛
 *   LS= 触发那一帧的路段分类（LANE_xxx）；几次误触发的 LS 都一样就说明该加门
 *   D = 候选→确认用时 ms；TS = 从起跑算起第几 ms（多环岛按它对位置）
 *   B = 环内走"丢线兜底"的帧数；EM = 环内跟内边线最大偏差 px
 *       → 第一个顶点转不过去时，B 和 EM 会同时变大
 *   G = 8 道入口判定的失败情况，1 = 这道没过，从左到右 bit7..bit0
 * M0 的关键一条：T 会告诉你打角到底打了多久。老代码里它一直是 150~200ms。 */
static int    s_ring_ev;          /* 候选帧计数（含没在 RUN 时的） */
static int    s_ring_ev_run;      /* 其中在 RUN 状态下的帧数 */
static int    s_ring_dbg;         /* 出现过的失败门位（按位或） */
static int    s_ring_phase;       /* 最近一次非空闲相位 */
static int    s_ring_side;        /* 最近一次入环方向 */
static int    s_ring_run_prev;    /* 上一轮是否在跑，用于检测起跑沿 */
static int    s_ring_reason;      /* 最近一次撤销/失败的原因码 */
static int    s_ring_hits;        /* 最近一次打角/环内的命中数 */
static int    s_ring_miss;        /* 最近一次确认阶段的丢帧数 */
static uint32 s_ring_faults;      /* 已看到的撤销次数，用于捕获新原因 */
static uint32 s_ring_frames;      /* 上一次统计到的视觉帧号 */
static int    s_ring_conf;        /* M0：本趟确认阶段失败累计 */
static int    s_ring_turn;        /* M0：上一次打角实际时长 ms */
static int    s_ring_loop;        /* M0：上一次环内实际时长 ms */
static int    s_ring_pass;        /* v7：本趟"连续过门帧数"的最大值（P） */

/* ---------------- 屏幕分层 ----------------
 * 主层：row0~2 状态、row3 环岛入口/按键提示、row4~ 参数表
 * 环岛层：整屏都画环岛信息，L 退回主层，U/D（或 R）翻页 */
enum { UI_L_MAIN = 0, UI_L_RING = 1 };
static uint8  s_layer;
static int    s_menu;             /* 1 = 光标停在第四行（环岛记录入口） */
static int    s_rpage;            /* 环岛层当前页：0 = 汇总，1..n = 第几条日志 */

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
        s_ring_ev_run = 0;
        s_ring_hits = 0;
        s_ring_miss = 0;
        s_ring_conf = 0;
        s_ring_turn = 0;
        s_ring_loop = 0;
        s_ring_pass = 0;
        s_rpage = 0;                      /* 日志已在 app_set_enable 里清空 */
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
    if (rs.faults != s_ring_faults) s_ring_faults = rs.faults;
    /* M0：改用 last_reason。原来的 reason 只在失败那个 5ms tick 里存在，
     * 下一拍重新进 CONFIRM 就被清成 NONE，屏幕 24ms 才采一次，基本采不到
     * → 以前屏幕上永远 RS0，看着像"没失败"。 */
    if (rs.last_reason != R_REASON_NONE) s_ring_reason = (int)rs.last_reason;
    s_ring_conf = rs.conf_fail;
    s_ring_turn = rs.turn_seen;
    s_ring_loop = rs.loop_seen;
    s_ring_pass = rs.pass_max;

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

/* ---------------- 长按连发（选参数 + 调参都用） ----------------
 * 按键库是"松手触发"，点一下给一次事件；可参数较多、rexms 这种范围又大，
 * 一下一下点太累。所以另外用 key_SN74_scan() 直接看"现在按着哪个键"：
 *   · 按着 U/D         → 连续换参数（到头回绕），一口气滑到表尾
 *   · 按着 L/R/A/B     → 连续调值，间隔 UI_REPEAT_MS，且步长 1×→2×→4×→8× 自动放大
 *   只有按超过 UI_REPEAT_DELAY_MS 才算长按；快速点一下还是原来的一步，手感不变。
 * 松手时按键库还会补一个事件，用 s_rep_suppress 吃掉，避免多走一步。 */
static uint8_t  s_rep_key;      /* 正在连发的键（0 = 没有） */
static uint32_t s_rep_next;     /* 下一次重复的时刻 */
static int      s_rep_cnt;      /* 已经重复过几次（调值用来放大步长） */
static uint8_t  s_rep_suppress; /* 这次连发结束后要吃掉"松手"事件 */

static void ui_repeat_tick(uint32_t now)
{
    uint8_t k = (uint8_t)key_SN74_scan();
    const param_desc_t *p;
    float step, mult, d;

    if (k != KEY_L && k != KEY_R && k != KEY_A && k != KEY_B &&
        k != KEY_U && k != KEY_D) {
        s_rep_key = 0;
        return;
    }
    if (k != s_rep_key) {                 /* 刚按下：先等一小会，别抢单次点击 */
        s_rep_key  = k;
        s_rep_next = now + UI_REPEAT_DELAY_MS;
        s_rep_cnt  = 0;
        return;
    }
    if ((int32_t)(now - s_rep_next) < 0) return;
    s_rep_next = now + UI_REPEAT_MS;

    /* ---- U/D：连续换参数（到头回绕，52 个参数也不用点 50 下）---- */
    if (k == KEY_U || k == KEY_D) {
        s_menu = 0;                       /* 从"环岛入口行"直接落回参数表 */
        s_sel = (uint8_t)((k == KEY_U) ? ((s_sel + N_PARAM - 1) % N_PARAM)
                                      : ((s_sel + 1) % N_PARAM));
        s_rep_suppress = k;
        s_dirty = 1;
        return;
    }

    /* ---- L/R/A/B：连续调值，越按越大步 ---- */
    p = param_store_at(s_sel);
    if (!p) return;
    step = (k == KEY_A || k == KEY_B) ? p->step_hi : p->step_lo;
    ++s_rep_cnt;
    mult = (s_rep_cnt >= 12) ? 8.0f : (s_rep_cnt >= 8) ? 4.0f :
           (s_rep_cnt >= 4)  ? 2.0f : 1.0f;
    d = step * mult;
    ui_adjust((k == KEY_L || k == KEY_A) ? -d : d);
    s_rep_suppress = k;                   /* 松手那次别再调整一遍 */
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
    /* M 在任何层都有效：随时能停车/发车，安全第一 */
    if (k == KEY_M) {
        if (s_start_at)            s_start_at = 0;      /* 倒计时中：取消 */
        else if (app_is_enabled()) ui_stop();
        else                       ui_start_req();
        return;
    }

    /* 长按连发已经把这步调过了：把按键库"松手"那次事件吃掉，别多走一步 */
    if (s_layer == UI_L_MAIN && s_rep_suppress && s_rep_suppress == k) {
        s_rep_suppress = 0;
        return;
    }

    /* ---------- 环岛层：L 退回，U/D（或 R）翻页 ---------- */
    if (s_layer == UI_L_RING) {        int pages = ring_log_n + 1;
        if (pages < 1) pages = 1;
        switch (k) {
        case KEY_L: s_layer = UI_L_MAIN; break;
        case KEY_U: s_rpage = (s_rpage + pages - 1) % pages; break;
        case KEY_D:
        case KEY_R: s_rpage = (s_rpage + 1) % pages; break;
        default: break;
        }
        s_dirty = 1;
        return;
    }

    /* ---------- 主层 ---------- */
    switch (k) {
    case KEY_U:
        if (s_menu) break;                        /* 已经在菜单行：不动 */
        else if (s_sel == 0) s_menu = 1;           /* 从第一个参数再往上 → 环岛入口 */
        else --s_sel;
        break;
    case KEY_D:
        if (s_menu) s_menu = 0;                    /* 从菜单行回到第一个参数 */
        else s_sel = (uint8)((s_sel + 1) % N_PARAM);
        break;
    case KEY_R:
        if (s_menu) { s_layer = UI_L_RING; s_rpage = 0; }   /* 进环岛层 */
        else ui_adjust(+param_store_at(s_sel)->step_lo);
        break;
    case KEY_L:
        if (!s_menu) ui_adjust(-param_store_at(s_sel)->step_lo);
        break;
    case KEY_A:
        if (!s_menu) ui_adjust(-param_store_at(s_sel)->step_hi);
        break;
    case KEY_B:
        if (!s_menu) ui_adjust(+param_store_at(s_sel)->step_hi);
        break;
    default: break;
    }
    s_dirty = 1;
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

    /* row3（第四行）：环岛记录的入口 + 按键提示。
     * 光标用 U 一直往上走会停在这一行（前面出现 '>'），这时按 R 进环岛层，
     * 里面能看到本趟每一次环岛检测的明细；在那一层按 L 退回。
     * 没选中时右边显示本趟检测到几次环岛（EV0 = 一次都没认到）。 */
    if (s_menu) {
        int tot = ring_log_total > 99 ? 99 : ring_log_total;
        snprintf(s_txt, sizeof(s_txt), ">RING %d ev R>", tot);
        screen_line(3, s_txt);
    } else if (param_store_dirty()) {
        screen_line(3, "M GO UDLR AB  *");
    } else {
        int tot = ring_log_total > 99 ? 99 : ring_log_total;
        snprintf(s_txt, sizeof(s_txt), "M GO UDLR  EV%d", tot);
        screen_line(3, s_txt);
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

        /* >kp 0.0200 = 10 字符。光标停在第四行时，参数行不再显示 '>' */
        if (!p) break;
        snprintf(s_txt, sizeof(s_txt), "%c%-2s %.*f",
                 (!s_menu && idx == s_sel) ? '>' : ' ', p->name, (int)p->dot,
                 (double)param_store_value(idx));
        screen_line((uint16)(4 + i), s_txt);
    }
}

/* ============================================================
 * 环岛层：整屏显示环岛信息
 * ------------------------------------------------------------
 * 页 0 = 本趟汇总（老的页A+页B 都在这里）
 * 页 1..n = 每次检测一条，新的在最后（ring_log 里就是这个顺序）
 * 每行 ≤16 字符（竖屏 128 宽刚好），多出来的行用空格刷掉。
 * ============================================================ */
static void ui_ring_draw(void)
{
    uint16 rows = screen_rows();
    uint16 r = 0;
    int n = ring_log_n;

    if (s_rpage < 0 || s_rpage > n) s_rpage = 0;

    if (s_rpage == 0) {
        /* ---------- 汇总页 ---------- */
        int d = s_ring_dbg;
        int tot = ring_log_total > 99 ? 99 : ring_log_total;

        screen_line(r++, "RING SUM");
        snprintf(s_txt, sizeof(s_txt), "EV%d F%u", tot,
                 (unsigned)(s_ring_faults > 99u ? 99u : s_ring_faults));
        screen_line(r++, s_txt);
        /* E = 候选帧（全部） W = 其中在 RUN 下的：E有值W=0 → 停车后才认的 */
        snprintf(s_txt, sizeof(s_txt), "E%d W%d",
                 s_ring_ev > 99 ? 99 : s_ring_ev,
                 s_ring_ev_run > 99 ? 99 : s_ring_ev_run);
        screen_line(r++, s_txt);
        /* C = 确认失败次数 H = 命中 P = 连续过门帧数最大值（rentryn 参考） */
        snprintf(s_txt, sizeof(s_txt), "C%d H%d P%d",
                 s_ring_conf > 99 ? 99 : s_ring_conf,
                 s_ring_hits > 9 ? 9 : s_ring_hits,
                 s_ring_pass > 99 ? 99 : s_ring_pass);
        screen_line(r++, s_txt);
        fork_state_t y = app_fork_snapshot();
        if (y.phase || y.passes)
            snprintf(s_txt, sizeof(s_txt), "Y%d%s N%u", y.phase,
                     y.side < 0 ? "L" : y.side > 0 ? "R" : "-", (unsigned)y.passes);
        else snprintf(s_txt, sizeof(s_txt), "T%d X%d",
                 s_ring_turn / 10, s_ring_loop / 10);
        screen_line(r++, s_txt);
        /* PH = 最近一次非空闲相位 + 方向；RS = 最近一次失败原因 */
        snprintf(s_txt, sizeof(s_txt), "PH%d%s RS%d", s_ring_phase,
                 s_ring_side < 0 ? "L" : s_ring_side > 0 ? "R" : "-",
                 s_ring_reason);
        screen_line(r++, s_txt);
        snprintf(s_txt, sizeof(s_txt), "G%d%d%d%d%d%d%d%d",
                 (d >> 7) & 1, (d >> 6) & 1, (d >> 5) & 1, (d >> 4) & 1,
                 (d >> 3) & 1, (d >> 2) & 1, (d >> 1) & 1, d & 1);
        screen_line(r++, s_txt);
        /* NM：近似命中（单侧弧+主线都过了、只差 1~2 道门的帧）。
         * 后面三个数字是挡路最多的门（bit 号，跟 G 的顺序对应）：
         *   NM312 450 → 312 次差一点，最多卡在 bit4，其次 bit5、bit0
         * 某个环岛"连候选都没出"时，先看这一行核对入口门位。 */
        {
            uint16_t n1 = 0, n2 = 0, n3 = 0;
            int b1 = 0, b2 = 0, b3 = 0, i;
            for (i = 0; i < 8; i++) {
                uint16_t v = ring_nm_bit[i];
                if (v > n1) { n3=n2; b3=b2; n2=n1; b2=b1; n1=v; b1=i; }
                else if (v > n2) { n3=n2; b3=b2; n2=v; b2=i; }
                else if (v > n3) { n3=v; b3=i; }
            }
            snprintf(s_txt, sizeof(s_txt), "NM%d %d%d%d",
                     ring_nm_total > 9999u ? 9999 : ring_nm_total, b1, b2, b3);
            screen_line(r++, s_txt);
        }
    } else {
        /* ---------- 第 s_rpage 条检测记录 ---------- */
        const ring_event_t *e = &ring_log[s_rpage - 1];
        int d = e->gates;

        /* EV 序号/总数 + 方向 + P 连续过门帧数（误触发看这里） */
        snprintf(s_txt, sizeof(s_txt), "EV%d/%d %s P%d", s_rpage, n,
                 e->side < 0 ? "L" : e->side > 0 ? "R" : "-",
                 (int)e->pass_max);
        screen_line(r++, s_txt);
        /* PH = 最高相位 RS = 结束原因 C = 确认失败次数 */
        snprintf(s_txt, sizeof(s_txt), "PH%d RS%d C%d",
                 (int)e->max_phase, (int)e->reason, (int)e->conf_fail);
        screen_line(r++, s_txt);
        /* T/X/Y = 打角/环内/出环 实际时长(ms)，0 = 没走到那一相 */
        snprintf(s_txt, sizeof(s_txt), "T%d X%d Y%d",
                 (int)e->t_turn, (int)e->t_loop, (int)e->t_exit);
        screen_line(r++, s_txt);
        /* LS = 触发那一帧的路段分类（LANE_xxx） D = 候选→确认 ms
         * TS = 从起跑算起第几 ms（多个环岛按它排顺序对位置） */
        snprintf(s_txt, sizeof(s_txt), "LS%d D%d TS%d",
                 (int)e->lane, (int)e->t_conf, (int)e->t_start);
        screen_line(r++, s_txt);
        /* E = 候选帧 H = 命中 B = 环内"丢线兜底"帧数（第一个顶点看这里） */
        snprintf(s_txt, sizeof(s_txt), "E%d H%d B%d",
                 (int)e->ev_frames, (int)e->hits, (int)e->fallback);
        screen_line(r++, s_txt);
        /* EM = 环内跟内边线的最大偏差 px  TT = 整次时长 ms */
        snprintf(s_txt, sizeof(s_txt), "EM%d TT%d",
                 (int)e->err_max, (int)e->t_total);
        screen_line(r++, s_txt);
        snprintf(s_txt, sizeof(s_txt), "G%d%d%d%d%d%d%d%d",
                 (d >> 7) & 1, (d >> 6) & 1, (d >> 5) & 1, (d >> 4) & 1,
                 (d >> 3) & 1, (d >> 2) & 1, (d >> 1) & 1, d & 1);
        screen_line(r++, s_txt);
        snprintf(s_txt, sizeof(s_txt), "L back R>");
        screen_line(r++, s_txt);
    }

    for (; r < rows; r++) screen_line(r, "");
}

void ui_task(void)
{
    uint32 now;
    uint8_t k = key_GetNum();       /* 取走即清零 */

    if (k) ui_key(k);

    now = app_get_ms();

    /* 主层、光标不在环岛入口行时：允许长按连发调参 */
    if (s_layer == UI_L_MAIN && !s_menu) ui_repeat_tick(now);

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

    if (s_layer == UI_L_RING) {
        /* 环岛层独占整屏：定时刷新（时长/计数在跑动中会变），L 退出时再整屏重画 */
        if (s_dirty || (uint32)(now - s_tlast) >= UI_REFRESH_MS) {
            s_dirty = 0;
            s_tlast = now;
            ui_ring_draw();
        }
        return;
    }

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
    printf("[UI] M=GO/STOP  U/D=select  L/R=step  A/B=big step  "
           "U->RING log, R=enter, L=back\r\n");
}