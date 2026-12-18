#include "zf_common_headfile.h"
#include "config.h"
#include "dbg.h"
#include "app.h"
#include "camera.h"
#include "control.h"
#include "bt_link.h"
#include "param_store.h"

static volatile dbg_mode_t s_mode = DBG_RUN;
static int      s_csv_on = 1;
static int      s_osc_on = 0;
static int      s_img_request = 0;

static uint32   s_last_csv_ms = 0;
static uint32   s_last_osc_ms = 0;
static uint32   s_last_fps_ms = 0;
static uint32   s_fps_frames = 0;
static int      s_fps = 0;

/* 统计量（命令 c 清零） */
static uint32   s_stat_frames = 0;
static uint32   s_stat_lost = 0;
static uint32   s_stat_sat = 0;
static float    s_stat_err_max = 0.0f;

static void dbg_help(void)
{
    printf("\r\n");
    printf("===== VisionTrack debug console =====\r\n");
    printf(" 0 stop   1 vision-only   2 left wheel   3 right wheel\r\n");
    printf(" 4 both wheels   5 RUN (closed loop)    i send image\r\n");
    printf(" o oscilloscope   p params/stat   c clear stat   h help\r\n");
    printf("---- wireless (bluetooth) ----\r\n");
    printf(" b telemetry   v image   g size(94x60/188x120)   s src(IPM/RAW)\r\n");
    printf("---- online tuning (must end with Enter) ----\r\n");
    printf(" ? list all   P<name>=<val> set   S save   L load   R reset\r\n");
    printf("   e.g.  Pkp=0.021   Pvbase=0.55   P#3=0.0008\r\n");
    printf("   changed params are saved to Flash once before the next start\r\n");
    printf("---- RC drive (must end with Enter) ----\r\n");
    printf(" D<fwd>,<turn>  ints -100..100   D100,0 fwd   D-60,20 back+right\r\n");
    printf(" y ring diag dump (also automatic on stop)\r\n");
    printf("--------------------------------------\r\n");
}

/* ============================================================
 * 环岛诊断一次性回传（停车自动 + 命令 'y' 手动）
 * ------------------------------------------------------------
 * 屏幕环岛层里的那些数（G/P/NM/T/X/B/EM 和每次检测一条记录）原来只有
 * 车上屏幕能看，录像复盘时完全看不到，只能靠"没有记录"猜。
 * 这里在停车那一刻把它们打成一段纯文本（@RING … 行），上位机收下来
 * 直接写进录像文件夹的 ring_diag.txt。
 *
 * 只用 printf 追加文本，不动二进制遥测/图像协议（帧头 A5 5A 不会出现在
 * ASCII 里，两者可以共存）。调用点放在 @EVT STOP 之前，上位机才能在
 * 录制收尾之前把文件落进当次文件夹。
 * ============================================================ */
void dbg_ring_dump(void)
{
    ring_state_t rs = app_ring_snapshot();
    int i, n;
    char gs[9];

    printf("@RING BEGIN ev=%d\r\n", ring_log_total);
    fork_state_t y = app_fork_snapshot();
    printf("@RING FORK pass=%u side=%d enter=%u merge=%u solo=%u block=%u fail=%u select_ms=%u branch_ms=%u\r\n",
           (unsigned)y.passes, y.side, y.confirm_count, y.merges, y.unpaired,
           (unsigned)y.blocks, (unsigned)y.faults, (unsigned)y.select_ms,
           (unsigned)y.branch_ms);

    for (uint32_t k = y.passes > 2 ? y.passes-2 : 0; k < y.passes; ++k) {
        unsigned j = k % 2;
        printf("@RING FORK_EV n=%u side=%d select_ms=%u branch_ms=%u block=%u\r\n",
               (unsigned)(k+1), y.recent[j].side, (unsigned)y.recent[j].select_ms,
               (unsigned)y.recent[j].branch_ms, (unsigned)y.recent[j].blocks);
    }

    /* 1) 入口近似命中（屏幕 NM 行）：total = 只差 1~2 道门的帧数，
     *    b0~b7 = 各道门当“凶手”的次数（直道上没有弧，不计）。 */
    printf("@RING NM total=%u", (unsigned)ring_nm_total);
    for (i = 0; i < 8; i++) printf(" b%d=%u", i, (unsigned)ring_nm_bit[i]);
    printf("\r\n");

    /* 2) 状态机 sticky 量：屏幕页 B 的 RS/F/H + 每次那条的 T/X/B。 */
    printf("@RING ST reason=%d conf_fail=%u pmax=%u blocked=%d faults=%lu"
           " turn=%u loop=%u lf=%u lfb=%u\r\n",
           (int)rs.last_reason, (unsigned)rs.conf_fail, (unsigned)rs.pass_max,
           rs.blocked ? 1 : 0, (unsigned long)rs.faults,
           (unsigned)rs.turn_seen, (unsigned)rs.loop_seen,
           (unsigned)rs.loop_frames, (unsigned)rs.loop_fb);

    /* 3) 每次检测一条（新的在后），字段与屏幕环岛层一一对应。
     *    g 同时给数字和 8 位门位字符串，读文件的人不用心算。 */
    for (n = 0; n < ring_log_n; n++) {
        const ring_event_t *e = &ring_log[n];
        for (i = 0; i < 8; i++)
            gs[i] = (e->gates & (1u << (7 - i))) ? '1' : '0';
        gs[8] = '\0';
        printf("@RING EV n=%d side=%d ph=%u rs=%u c=%u g=%u[%s] h=%u"
               " e=%u d=%u t=%u x=%u y=%u tt=%u p=%u ls=%u ts=%u b=%u em=%u nf=%u gap=%u assist=%u xm=%u xn=%u\r\n",
               n + 1, (int)e->side, (unsigned)e->max_phase, (unsigned)e->reason,
               (unsigned)e->conf_fail, (unsigned)e->gates, gs, (unsigned)e->hits,
               (unsigned)e->ev_frames, (unsigned)e->t_conf, (unsigned)e->t_turn,
               (unsigned)e->t_loop, (unsigned)e->t_exit, (unsigned)e->t_total,
               (unsigned)e->pass_max, (unsigned)e->lane, (unsigned)e->t_start,
               (unsigned)e->fallback, (unsigned)e->err_max,
               (unsigned)e->frames, (unsigned)e->longest, (unsigned)e->assist_milli,
               (unsigned)e->exit_mask, (unsigned)e->exit_hits);
    }
    printf("@RING END\r\n");
}

void dbg_init(void)
{
#if DEBUG_USE_ASSISTANT
    seekfree_assistant_interface_init(SEEKFREE_ASSISTANT_DEBUG_UART);
#endif
    printf("\r\n[DBG] console ready (send 0/1/2/3/4/5/i/o/p/c/h/y)\r\n");
    dbg_help();
    bt_link_init();
}

dbg_mode_t dbg_mode(void)
{
    return s_mode;
}

/* dbg_set_mode：把「切模式」和「电机使能」绑在一起，
 * 串口命令和屏幕按键都走这里，两处状态就不会打架。
 *   STOP / VISION   → 断电机
 *   TEST_* / RUN    → 打开使能（真正转不转由 app_tick 里的分支决定）
 */
void dbg_set_mode(dbg_mode_t m)
{
    s_mode = m;

    if ((m == DBG_STOP) || (m == DBG_VISION)) {
        app_set_enable(0);
    } else {
        /* 发车前把在线调的参数落盘：整趟只擦写这一次。
         * 必须排在 app_set_enable(1) 前面 —— 擦一页几十毫秒，
         * 等电机使能了再写会拖住 5ms 控制中断。 */
        if (m == DBG_RUN && !app_is_enabled()) (void)param_store_flush();
        app_set_enable(1);
    }
}

int dbg_get_fps(void)
{
    return s_fps;
}

void dbg_on_frame(void)
{
    s_stat_frames++;

    float a = m7_0_data.cam_err;
    if (a < 0.0f) a = -a;
    if (a > s_stat_err_max) s_stat_err_max = a;

    if (m7_0_data.lost_lane_flag) s_stat_lost++;
    if (app_get_steer() > 0.84f || app_get_steer() < -0.84f) s_stat_sat++;
}

static void dbg_send_image(void)
{
#if DEBUG_USE_ASSISTANT
    static uint8_t bl[MT9V03X_H], br[MT9V03X_H], bc[MT9V03X_H];
    int i;

    if (s_mode == DBG_RUN) {
        printf("[DBG] image refused while RUN, press 0 or 1 first\r\n");
        return;
    }

    for (i = 0; i < MT9V03X_H; i++) {
        int v;
        v = l_edge_x[i]; bl[i] = (v < 0 || v > 254) ? 255 : (uint8_t)v;
        v = r_edge_x[i]; br[i] = (v < 0 || v > 254) ? 255 : (uint8_t)v;
        v = center_x[i]; bc[i] = (v < 0 || v > 254) ? 255 : (uint8_t)v;
    }

    seekfree_assistant_camera_information_config(SEEKFREE_ASSISTANT_MT9V03X,
        (void *)mt9v03x_image, MT9V03X_W, MT9V03X_H);
    seekfree_assistant_camera_boundary_config(X_BOUNDARY, MT9V03X_H,
        bl, br, bc, NULL, NULL, NULL);
    seekfree_assistant_camera_send();
    printf("[DBG] image + edges sent\r\n");
#else
    printf("[DBG] assistant disabled at compile time\r\n");
#endif
}

/* ---------------- 遥控命令行（上位机图传里手动开车） ----------------
 * D<前进>,<转向>，回车结束，两个数都是 -100~100 的整数：
 *   D100,0     全速前进
 *   D-60,20    六成速度倒车 + 稍微右转
 *   D0,-100    原地左转
 * 用整数解析是为了不链接浮点 scanf（nano 库要额外配）。解析后交给
 * app_manual_set()，它会切到 DBG_MANUAL 并给电机上电；固件里还有
 * APP_RC_TIMEOUT_MS 断链保护，上位机不发了车会自己停下来。 */
static char  s_drv[20];
static uint8 s_drv_n;

static int dbg_parse_int(const char **pp, int *out)
{
    const char *p = *pp;
    int neg = 0, v = 0, n = 0;

    while (*p == ' ') p++;
    if (*p == '+' || *p == '-') { neg = (*p == '-'); p++; }
    while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); p++; n++; }
    if (!n) return 0;
    *out = neg ? -v : v;
    *pp  = p;
    return 1;
}

static void dbg_drive_apply(void)
{
    const char *p = s_drv;
    int v, w;

    if (*p == 'D' || *p == 'd') p++;
    if (!dbg_parse_int(&p, &v)) return;
    while (*p == ',' || *p == ' ' || *p == '\t') p++;
    if (!dbg_parse_int(&p, &w)) w = 0;

    if (v >  100) v =  100;
    if (v < -100) v = -100;
    if (w >  100) w =  100;
    if (w < -100) w = -100;

    bt_link_flush();                    /* 别让文本插进二进制帧中间 */
    app_manual_set((float)v / 100.0f, (float)w / 100.0f);
}

/* 返回 1 = 这个字节属于遥控命令行（已经吃掉） */
static int dbg_drive_feed(uint8 ch)
{
    if (ch == '\r' || ch == '\n') {
        if (!s_drv_n) return 0;
        s_drv[s_drv_n] = '\0';
        s_drv_n = 0;
        dbg_drive_apply();
        return 1;
    }
    if (!s_drv_n) {
        if (ch != 'D' && ch != 'd') return 0;   /* 不是遥控命令，交给别人 */
        s_drv[0] = (char)ch;
        s_drv_n  = 1;
        return 1;
    }
    if (s_drv_n < (uint8)(sizeof(s_drv) - 1)) s_drv[s_drv_n++] = (char)ch;
    return 1;
}

static void dbg_command(uint8 ch)
{
    /* 遥控命令行优先：D 开头、回车结尾；被它吃掉的字节不再往下走 */
    if (dbg_drive_feed(ch)) return;
    /* 调参命令行（? / P / S / L / R 开头，以回车结尾）优先；
     * 这个字节被命令行吃掉就直接返回，不影响下面那些单字符命令。 */
    if (param_store_line_feed(ch)) return;

    /* 先把手里的二进制帧发完，保证文本不会插进帧中间导致 CRC 失败 */
    bt_link_flush();

    switch (ch) {
        case '0': dbg_set_mode(DBG_STOP);       printf("[DBG] STOP\r\n"); break;
        case '1': dbg_set_mode(DBG_VISION);     printf("[DBG] VISION-ONLY\r\n"); break;
        case '2': dbg_set_mode(DBG_TEST_LEFT);  printf("[DBG] LEFT wheel test\r\n"); break;
        case '3': dbg_set_mode(DBG_TEST_RIGHT); printf("[DBG] RIGHT wheel test\r\n"); break;
        case '4': dbg_set_mode(DBG_TEST_BOTH);  printf("[DBG] BOTH wheels test\r\n"); break;
        case '5': dbg_set_mode(DBG_RUN);        printf("[DBG] RUN closed loop\r\n"); break;
        case 'i': s_img_request = 1;  bt_link_off();  break;
        case 'o':
            s_osc_on = !s_osc_on;
            s_csv_on = !s_osc_on;           /* 二进制和文本不能同时发 */
            if (s_osc_on) bt_link_off();    /* 逐飞助手和本机二进制帧冲突，先关无线 */
            printf("[DBG] oscilloscope %s\r\n", s_osc_on ? "ON" : "OFF");
            break;
        case 'c':
            s_stat_frames = 0; s_stat_lost = 0; s_stat_sat = 0; s_stat_err_max = 0.0f;
            printf("[DBG] statistics cleared\r\n");
            break;
        case 'p':
            printf("\r\n[PARAM] kp=%.4f kd=%.4f diff=%.2f speed=%.2f turn=%.2f min=%.2f max_steer=%.2f\r\n",
                   g_control_params.steer_kp, g_control_params.steer_kd, g_control_params.diff_gain,
                   g_control_params.base_speed, g_control_params.speed_turn,
                   g_control_params.min_speed, g_control_params.steer_max);
            printf("[STAT] frames=%lu fps=%d lost=%lu sat=%lu max|err|=%.1f mode=%d\r\n",
                   (unsigned long)s_stat_frames, s_fps,
                   (unsigned long)s_stat_lost, (unsigned long)s_stat_sat,
                   s_stat_err_max, (int)s_mode);
            break;
        case 'h': dbg_help(); break;
        case 'y': dbg_ring_dump(); break;       /* 手动回传环岛诊断（停车时也会自动发） */
        default:
            (void)bt_link_command(ch);      /* b / v / g / x 由无线模块处理 */
            break;
    }
}

void dbg_task(void)
{
    uint8 buf[32];
    uint32 n, i;
    uint32 t = app_get_ms();

    /* 0. 先把上一拍没发完的无线帧发一点点，别堵住后续 */
    bt_link_task();

    /* 0.5 运行事件：发车/停车（含丢线锁停）打一行文本，上位机据此自动录制 */
    {
        uint8 ev = app_evt_take();
        if (ev) {
            bt_link_flush();
            /* 停车：先把这一趟的环岛诊断打出去（上位机写进录像文件夹），
             * 再发 @EVT STOP。顺序不能反 —— 上位机收到 STOP 就结束录制，
             * 之后到达的 @RING 只能进日志、进不了当次文件夹。 */
            if (ev != APP_EVT_GO) dbg_ring_dump();
            switch (ev) {
            case APP_EVT_GO:         printf("@EVT GO\r\n");        break;
            case APP_EVT_STOP_USER:  printf("@EVT STOP USER\r\n"); break;
            case APP_EVT_STOP_LOST:  printf("@EVT STOP LOST\r\n"); break;
            case APP_EVT_STOP_CAM:   printf("@EVT STOP CAM\r\n");  break;
            default: break;
            }
        }
    }

    /* 1. 处理串口命令 */
    n = debug_read_ring_buffer(buf, sizeof(buf));
    for (i = 0; i < n; i++) dbg_command(buf[i]);

    /* 2. 每秒算一次帧率 */
    if (t - s_last_fps_ms >= 1000) {
        s_fps = (int)(app_get_frames() - s_fps_frames);
        s_fps_frames = app_get_frames();
        s_last_fps_ms = t;
    }

    /* 3. 图像请求 */
    if (s_img_request) {
        s_img_request = 0;
        dbg_send_image();
    }

    /* 4. 逐飞助手虚拟示波器（4 通道） */
    if (s_osc_on && (t - s_last_osc_ms >= 20)) {
        s_last_osc_ms = t;
#if DEBUG_USE_ASSISTANT
        seekfree_assistant_oscilloscope_data.channel_num = 4;
        seekfree_assistant_oscilloscope_data.data[0] = m7_0_data.cam_err;
        seekfree_assistant_oscilloscope_data.data[1] = app_get_steer() * 100.0f;
        seekfree_assistant_oscilloscope_data.data[2] = app_get_speed() * 100.0f;
        seekfree_assistant_oscilloscope_data.data[3] = (float)s_fps;
        seekfree_assistant_oscilloscope_send(&seekfree_assistant_oscilloscope_data);
#endif
    }

    /* 5. CSV 遥测（给电脑端 tools/debug_kit.py 用）
     *    注意：无线二进制链路开着时停发 CSV —— 文本插进帧中间会让那一帧 CRC 失败。
     *    数值并没有丢：二进制遥测帧里的字段比 CSV 还多。 */
    if (s_csv_on && !bt_link_is_on() && (t - s_last_csv_ms >= DEBUG_CSV_PERIOD_MS)) {
        s_last_csv_ms = t;
        printf("CSV,%lu,%d,%.2f,%.2f,%.2f,%d,%d,%d,%.3f,%.3f,%d,%d,%lu,%d\r\n",
               (unsigned long)t, s_fps,
               m7_0_data.cam_err, m7_0_data.cam_err1, m7_0_data.cam_err2,
               (int)m7_0_data.lane_status, (int)m7_0_data.lost_lane_flag,
               (app_get_cam_ok() && app_get_frames() > 0) ? 1 : 0,
               app_get_steer(), app_get_speed(),
               app_get_duty_l(), app_get_duty_r(),
               (unsigned long)app_get_vision_us(), (int)s_mode);
    }
}
