#include "ring_ctrl.h"
#include "corner.h"
#include "zf_common_headfile.h"
#include "config.h"
#include "app.h"
#include "control.h"
#include "camera.h"
#include "bt_link.h"
#include "param_store.h"
#include <string.h>
#include <stddef.h>

/* ============================================================
 * 1. 参数表（加参数只改这里）
 * ------------------------------------------------------------
 * 每行：名字、变量地址、是不是 int、编译默认值、下限、上限、小步、大步、小数位
 * 表里的 def 只是给人看的；上电时 param_store_init() 会用变量当时的真实值覆盖它，
 * 所以改 control.c / params.c 的默认值后，这里的注释不用同步也不会出错。
 * ============================================================ */
static const param_desc_t s_desc[] = {
    /* ---------- 转向 PD ---------- */
    /* 步长：step_lo = KEY_L/KEY_R 细调，step_hi = KEY_A/KEY_B 粗调（约 10 倍）。
     * 细调一律按“能在屏上看见最后一位变化”来给：kp 一按 0.0001。 */
    { "kp",     &g_control_params.steer_kp,       0, 0.0100f, 0.0000f,   0.1000f, 0.0001f,  0.0010f, 4 },
    { "ki",     &g_control_params.steer_ki,       0, 0.0000f, 0.0000f,   0.0200f, 0.00005f, 0.0005f, 5 },
    { "kd",     &g_control_params.steer_kd,       0, 0.0004f, 0.0000f,   0.0100f, 0.00005f, 0.0005f, 5 },
    { "lpf",    &g_control_params.err_lpf,        0, 0.5500f, 0.0500f,   1.0000f, 0.0100f,  0.0500f, 2 },
    { "elim",   &g_control_params.err_limit,      0, 80.00f,  10.00f,   200.00f,  1.0000f,  10.000f, 0 },
    { "smax",   &g_control_params.steer_max,      0, 0.8500f, 0.2000f,   1.0000f, 0.0100f,  0.1000f, 2 },
    { "dead",   &g_control_params.err_dead,       0, 2.0000f, 0.0000f,   20.000f, 0.1000f,  1.0000f, 1 },
    { "dlim",   &g_control_params.d_limit,        0, 800.00f, 50.00f,   5000.00f, 5.0000f,  50.000f, 0 },
    /* ---------- 丢线 / 差速 ---------- */
    { "hold",   &g_control_params.lost_hold,      0, 0.9700f, 0.5000f,   1.0000f, 0.0010f,  0.0100f, 3 },
    { "diff",   &g_control_params.diff_gain,      0, 0.8500f, 0.1000f,   1.5000f, 0.0100f,  0.1000f, 2 },
    /* ---------- 速度 ---------- */
    { "vbase",  &g_control_params.base_speed,     0, 0.5500f, 0.1000f,   1.0000f, 0.0100f,  0.0500f, 2 },
    { "vturn",  &g_control_params.speed_turn,     0, 0.3600f, 0.1000f,   1.0000f, 0.0100f,  0.0500f, 2 },
    { "vshort", &g_control_params.speed_short,    0, 0.3000f, 0.1000f,   1.0000f, 0.0100f,  0.0500f, 2 },
    { "vega",   &g_control_params.speed_err_gain, 0, 0.3000f, 0.0000f,   1.0000f, 0.0100f,  0.0500f, 2 },
    { "vmin",   &g_control_params.min_speed,      0, 0.2800f, 0.0000f,   1.0000f, 0.0100f,  0.0500f, 2 },
    { "slew",   &g_control_params.speed_slew,     0, 2.0000f, 0.2000f,   5.0000f, 0.0500f,  0.2000f, 2 },
    /* ---------- 视觉（原 params.c） ---------- */
    { "ratio",  &ratio_thres,          1, 160.00f, 20.00f,  250.00f,  1.0000f, 10.000f, 0 },
    { "black",  &black_thres,          1, 100.00f, 20.00f,  250.00f,  1.0000f, 10.000f, 0 },
    { "far1",   &track_far_1,          1, 55.00f,  0.000f,  119.00f,  1.0000f, 2.0000f, 0 },
    { "far2",   &track_far_2,          1, 70.00f,  0.000f,  119.00f,  1.0000f, 2.0000f, 0 },
    { "cdelay", &circle_center_delay,  1, 10.00f,  0.000f,  100.00f,  1.0000f, 5.0000f, 0 },
    { "nbreak", &n_break_area,         1, 1.000f,  0.000f,  4.000f,   1.0000f, 1.0000f, 0 },
    { "tratio", &track_ratio,          0, 0.2000f, 0.0000f, 1.0000f,  0.0100f, 0.1000f, 2 },
    { "ring_en", &ring_params.en, 1, 1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 0 },
    { "rconf", &ring_params.conf_ms, 1, 100.0f, 40.0f, 300.0f, 5.0f, 20.0f, 0 },
    { "rturn", &ring_params.turn_ms, 1, 400.0f, 250.0f, 700.0f, 10.0f, 50.0f, 0 },
    { "rloop", &ring_params.loop_ms, 1, 1100.0f, 600.0f, 2500.0f, 20.0f, 100.0f, 0 },
    { "rexit", &ring_params.exit_ms, 1, 300.0f, 150.0f, 600.0f, 10.0f, 50.0f, 0 },
    { "rcool", &ring_params.cool_ms, 1, 800.0f, 300.0f, 2000.0f, 20.0f, 100.0f, 0 },
    { "rmax", &ring_params.max_ms, 1, 7000.0f, 4000.0f, 7000.0f, 100.0f, 500.0f, 0 },
    { "roff", &ring_params.offset_px, 1, 12.0f, 0.0f, 20.0f, 1.0f, 2.0f, 0 },
    { "rsteer", &ring_params.steer, 0, 0.75f, 0.3f, 0.85f, 0.01f, 0.05f, 2 },
    { "rspeed", &ring_params.speed, 0, 0.32f, 0.10f, 0.45f, 0.01f, 0.05f, 2 },
    { "corn_en", &corner_params.enabled, 1, 1, 0, 1, 1, 1, 0 },
    { "corn_ms", &corner_params.limit_ms, 1, 420, 100, 650, 10, 50, 0 },
    { "corn_v", &corner_params.speed, 0, 0.30f, 0.15f, 0.45f, 0.01f, 0.05f, 2 },
    { "corn_k", &corner_params.steer, 0, 0.68f, 0.2f, 0.85f, 0.01f, 0.05f, 2 },
    /* 追加在表尾：老记录按索引读，新增项取默认值，不会打乱已存参数 */
    { "rloopk", &ring_params.loop_k, 0, 0.90f, 0.00f, 1.50f, 0.05f, 0.10f, 2 },
    { "rexitk", &ring_params.exit_k, 0, -0.60f, -1.50f, 1.50f, 0.05f, 0.10f, 2 },
    /* v7：入口抗误触发 + 环内第一个顶点。默认值 = 老行为，先看数据再动。 */
    { "rentryn", &ring_params.entry_n, 1, 1.0f, 1.0f, 5.0f, 1.0f, 1.0f, 0 },
    { "rapexms", &ring_params.apex_ms, 1, 0.0f, 0.0f, 1500.0f, 50.0f, 200.0f, 0 },
    { "rapexk", &ring_params.apex_k, 0, 0.00f, 0.00f, 1.50f, 0.05f, 0.20f, 2 },
    /* v8：打角收手判据。rtmin 抬到 250，rdone 要求"主线被甩过去 45px" */
    { "rtmin", &ring_params.turn_min_ms, 1, 250.0f, 150.0f, 600.0f, 10.0f, 50.0f, 0 },
    { "rdone", &ring_params.done_px, 0, 45.0f, 0.0f, 90.0f, 1.0f, 5.0f, 1 },
    /* v9：入口门可调（看屏幕 NM 行再放宽）+ 假环判定 */
    { "rerr", &ring_params.err_max, 0, 6.0f, 0.0f, 20.0f, 0.5f, 2.0f, 1 },
    { "rfar", &ring_params.far_row, 1, 60.0f, 45.0f, 90.0f, 1.0f, 5.0f, 0 },
    { "rnring", &ring_params.notring_pct, 1, 75.0f, 0.0f, 100.0f, 5.0f, 10.0f, 0 },
    { "rnrms", &ring_params.notring_ms, 1, 600.0f, 200.0f, 1500.0f, 50.0f, 200.0f, 0 },
    /* v10：出环改成视觉判据 */
    { "rexv", &ring_params.exit_vision, 1, 1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 0 },
    { "rexn", &ring_params.exit_n, 1, 4.0f, 3.0f, 10.0f, 1.0f, 2.0f, 0 },
    { "rexms", &ring_params.exit_min_ms, 1, 500.0f, 200.0f, 2000.0f, 50.0f, 200.0f, 0 },
    { "rexrow", &ring_params.exit_row, 1, 45.0f, 20.0f, 70.0f, 1.0f, 5.0f, 0 },
    /* v11：环内方向盘怎么来（1 = 纯视觉保持每次转角，0 = 老的开环兜底角） */
    { "rloopm", &ring_params.loop_mode, 1, 1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 0 },
};

#define PS_N    ((int)(sizeof(s_desc) / sizeof(s_desc[0])))

/* ============================================================
 * 2. Flash 记录
 * ------------------------------------------------------------
 * 放在 256KB Flash 的最后一页（4KB）。CH32V30x 的 FLASH_ErasePage 是按 4KB 页擦的，
 * 所以整页擦掉再写；一页够放 40 个 float，将来加参数也不用换地址。
 * ============================================================ */
#define PS_PAGE_ADDR    (0x08000000u + 0x3F000u)    /* 最后一页：0x0803F000 */
#define PS_MAGIC        0x50535431u                 /* 'P','S','T','1' */
#define PS_VERSION      11u
#define PS_MAX          64
typedef char check_capacity[(PS_N <= PS_MAX) ? 1 : -1];


typedef struct {
    uint32 magic;
    uint16 version;
    uint16 count;
    float  val[PS_MAX];
    uint16 crc;                 /* 覆盖本结构体 prc 之前的全部字节 */
    uint16 tail;                /* 固定标记，防止半截数据被当成合法记录 */
} ps_record_t;

/* ============================================================
 * 3. 内部状态
 * ============================================================ */
static float  s_def[PS_N];      /* 编译默认值快照 */
static uint8  s_dirty;          /* 1 = 有改动没存 */
static uint32 s_dirty_ms;       /* 最后一次改动的时间 */
static uint8  s_warned;         /* “跑的时候不写 Flash”只提示一次 */
static uint8  s_loaded;         /* 上电时 Flash 里有没有合法记录 */

#define PS_LINE_MAX     48
static char   s_line[PS_LINE_MAX];
static uint8  s_line_n;
static uint32 s_line_ms;

/* ============================================================
 * 4. 小工具
 * ============================================================ */
static float ps_get(int i)
{
    if (s_desc[i].is_int) return (float)(*(int *)s_desc[i].addr);
    return *(float *)s_desc[i].addr;
}

static void ps_put(int i, float v)
{
    const param_desc_t *d = &s_desc[i];
    if (v < d->min) v = d->min;
    if (v > d->max) v = d->max;
    if (d->is_int) {
        *(int *)d->addr = (int)(v + 0.5f);
    } else {
        *(float *)d->addr = v;
    }
}

/* CRC16-CCITT（初值 0xFFFF，多项式 0x1021），和上位机那份一致 */
static uint16 ps_crc16(const uint8 *p, uint32 n)
{
    uint16 crc = 0xFFFFu;
    uint32 i;
    int    b;
    for (i = 0; i < n; i++) {
        crc ^= (uint16)((uint16)p[i] << 8);
        for (b = 0; b < 8; b++) {
            if (crc & 0x8000u) crc = (uint16)((crc << 1) ^ 0x1021u);
            else               crc = (uint16)(crc << 1);
        }
    }
    return crc;
}

/* 自己解析小数，不依赖 strtof（nano 库的浮点扫描要额外链接） */
static int ps_parse_float(const char *s, float *out)
{
    int    neg = 0, digits = 0;
    double v = 0.0, scale = 1.0;

    while (*s == ' ' || *s == '\t') s++;
    if (*s == '-') { neg = 1; s++; }
    else if (*s == '+') s++;

    while (*s >= '0' && *s <= '9') { v = v * 10.0 + (double)(*s - '0'); digits++; s++; }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9') {
            scale *= 0.1;
            v += (double)(*s - '0') * scale;
            digits++;
            s++;
        }
    }
    if (!digits) return 0;
    *out = (float)(neg ? -v : v);
    return 1;
}

static int ps_parse_int(const char *s, int *out)
{
    int v = 0, digits = 0;
    while (*s == ' ') s++;
    while (*s >= '0' && *s <= '9') { v = v * 10 + (*s - '0'); digits++; s++; }
    if (!digits) return 0;
    *out = v;
    return 1;
}

int param_store_name_to_index(const char *name)
{
    int i;
    for (i = 0; i < PS_N; i++) {
        if (strcmp(name, s_desc[i].name) == 0) return i;
    }
    return -1;
}

/* ============================================================
 * 5. Flash 读写
 * ============================================================ */
int param_store_save(void)
{
    ps_record_t rec;
    const ps_record_t *back;
    int  i, ok;

    memset(&rec, 0, sizeof(rec));
    rec.magic   = PS_MAGIC;
    rec.version = PS_VERSION;
    rec.count   = (uint16)PS_N;
    for (i = 0; i < PS_N; i++) rec.val[i] = ps_get(i);
    rec.crc  = ps_crc16((const uint8 *)&rec, (uint32)offsetof(ps_record_t, crc));
    rec.tail = 0xA55Au;

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);

    ok = (FLASH_ErasePage(PS_PAGE_ADDR) == FLASH_COMPLETE);
    if (ok) {
        const uint16 *h = (const uint16 *)&rec;
        uint32 n = (uint32)(sizeof(rec) / 2u);
        for (i = 0; i < (int)n; i++) {
            if (FLASH_ProgramHalfWord(PS_PAGE_ADDR + (uint32)i * 2u, h[i]) != FLASH_COMPLETE) {
                ok = 0;
                break;
            }
        }
    }
    FLASH_Lock();

    /* 回读校验：Flash 写坏了要能发现，不能默默当作存好了 */
    back = (const ps_record_t *)PS_PAGE_ADDR;
    if (ok) {
        ok = (back->magic == PS_MAGIC) &&
             (back->tail == 0xA55Au) &&
             (memcmp(back, &rec, sizeof(rec)) == 0);
    }

    if (ok) {
        s_dirty = 0;
        s_loaded = 1;
    }
    return ok ? 0 : -1;
}

/* 发车前落盘：只在这一刻写 Flash。
 * 没有改动就什么都不做（不擦不写），车在跑的时候也拒绝写。
 * 返回 0 = 已保存或本来就不用存；-1 = 车在跑，跳过；-2 = 写失败。 */
int param_store_flush(void)
{
    if (!s_dirty) return 0;

    if (app_is_enabled()) {          /* 擦一页几十毫秒，绝不能拖住 5ms 控制中断 */
        bt_link_flush();
        printf("[PS] flush skipped: car is running\r\n");
        return -1;
    }

    if (param_store_save() == 0) {
        bt_link_flush();
        /* 保留 @AUTOSAVE 这个前缀：上位机 bt_monitor.py 靠它清“未保存”状态 */
        printf("@AUTOSAVE ok %d\r\n", PS_N);
        printf("[PS] saved before start (%lu ms after last edit)\r\n",
               (unsigned long)(app_get_ms() - s_dirty_ms));
        return 0;
    }
    bt_link_flush();
    printf("@AUTOSAVE fail\r\n");
    printf("[PS] save FAILED\r\n");
    return -2;
}

int param_store_load(void)
{
    const ps_record_t *p = (const ps_record_t *)PS_PAGE_ADDR;
    uint16 crc;
    int i;

    if (p->magic != PS_MAGIC)   return -1;   /* 从没存过 */
    if (p->version == 2u) {
        typedef struct {
            uint32 magic;
            uint16 version, count;
            float val[24];
            uint16 crc, tail;
        } old_record_t;
        const old_record_t *old = (const old_record_t *)PS_PAGE_ADDR;
        if (old->count != PS_N - 28 || old->count > 24) return -3;
        if (old->tail != 0xA55Au) return -4;
        if (old->crc != ps_crc16((const uint8 *)old, offsetof(old_record_t, crc))) return -5;
        for (i = 0; i < old->count; ++i) ps_put(i, old->val[i]);
        for (; i < PS_N; ++i) ps_put(i, s_def[i]);
        s_dirty = 0;
        s_loaded = 1;
        return 0;
    }
    if (p->version < 3u || p->version > PS_VERSION) return -2;   /* 认不出的记录 */
    {
        /* 每个版本比当前少几个参数：v3 少 20（v4 加 4、v5 加 rloopk、v6 加 rexitk、
         * v7 加 rentryn/rapexms/rapexk、v8 加 rtmin/rdone、
         * v9 加 rerr/rfar/rnring/rnrms、v10 加 rexv/rexn/rexms/rexrow、v11 加 rloopm），
         * v4 少 16，v5 少 15，v6 少 14，v7 少 11，v8 少 9，v9 少 5，v10 少 1，v11 = 当前。
         * 只读已有的前 count 个，缺的取编译默认值，
         * 这样烧新固件不会把车上已经调好的参数冲掉。 */
        static const int miss[12] = { 0, 0, 0, 20, 16, 15, 14, 11, 9, 5, 1, 0 };
        int expect = PS_N - miss[p->version];
        if ((int)p->count != expect || p->count > PS_MAX) return -3;
    }
    if (p->tail != 0xA55Au)     return -4;

    crc = ps_crc16((const uint8 *)p, (uint32)offsetof(ps_record_t, crc));
    if (crc != p->crc)          return -5;   /* 坏了 */

    for (i = 0; i < p->count; i++) ps_put(i, p->val[i]);
    for (; i < PS_N; i++) ps_put(i, s_def[i]);

    s_dirty  = 0;
    s_loaded = 1;
    return 0;
}

void param_store_defaults(void)
{
    int i;
    for (i = 0; i < PS_N; i++) ps_put(i, s_def[i]);
    s_dirty = 1;
    s_dirty_ms = app_get_ms();
}

/* ============================================================
 * 6. 对外接口
 * ============================================================ */
int   param_store_count(void) { return PS_N; }

const param_desc_t *param_store_at(int i)
{
    if (i < 0 || i >= PS_N) return (const param_desc_t *)0;
    return &s_desc[i];
}

float param_store_value(int i)
{
    if (i < 0 || i >= PS_N) return 0.0f;
    return ps_get(i);
}

int param_store_set(int i, float v)
{
    if (i < 0 || i >= PS_N) return -1;

    if (s_desc[i].is_int) {
        /* int 参数按整数比较，避免 0.4 之类的抖动反复触发保存 */
        int nv;
        if (v < s_desc[i].min) v = s_desc[i].min;
        if (v > s_desc[i].max) v = s_desc[i].max;
        nv = (int)(v + 0.5f);
        if (*(int *)s_desc[i].addr == nv) return 0;
        *(int *)s_desc[i].addr = nv;
    } else {
        if (v < s_desc[i].min) v = s_desc[i].min;
        if (v > s_desc[i].max) v = s_desc[i].max;
        if (*(float *)s_desc[i].addr == v) return 0;
        *(float *)s_desc[i].addr = v;
    }

    s_dirty    = 1;
    s_dirty_ms = app_get_ms();
    s_warned   = 0;
    return 1;
}

int param_store_dirty(void) { return s_dirty ? 1 : 0; }

void param_store_init(void)
{
    int i, r;

    for (i = 0; i < PS_N; i++) s_def[i] = ps_get(i);

    s_dirty    = 0;
    s_dirty_ms = app_get_ms();
    s_warned   = 0;
    s_loaded   = 0;

    r = param_store_load();
    if (r == 0) {
        printf("[PS] %d params loaded from flash (auto-saved last time)\r\n", PS_N);
    } else if (r == -1) {
        printf("[PS] no saved params, using compiled defaults\r\n");
    } else {
        printf("[PS] saved params invalid (%d), using compiled defaults\r\n", r);
    }
}

void param_store_task(void)
{
    param_store_line_idle();

    /* 这里不再定时写 Flash（以前停 1.5 秒就擦一页，擦写太频繁）。
     * 参数改动只在 RAM 里生效，屏幕上的 * 一直亮着；真正落盘由
     * param_store_flush() 在发车前做一次（dbg_set_mode 里、使能电机之前）。
     * 想立刻存也可以发 S。 */
}

/* ============================================================
 * 7. 蓝牙命令行
 * ============================================================ */
static void ps_print_v(float v, uint8 dot)
{
    printf("%.*f", (int)dot, (double)v);
}

void param_store_dump(void)
{
    int i;
    for (i = 0; i < PS_N; i++) {
        const param_desc_t *d = &s_desc[i];
        printf("@P %d %s ", i, d->name);
        ps_print_v(ps_get(i), d->dot);   printf(" ");
        ps_print_v(d->min, d->dot);      printf(" ");
        ps_print_v(d->max, d->dot);      printf(" ");
        ps_print_v(s_def[i], d->dot);    printf(" %d\r\n", (int)d->dot);
    }
    printf("@PEND %d %d %d\r\n", PS_N, s_dirty ? 1 : 0, s_loaded ? 1 : 0);
}

static void ps_do_set(const char *arg)
{
    char  name[PS_LINE_MAX];
    const char *eq;
    const char *p;
    float v;
    int   idx, n;

    eq = strchr(arg, '=');
    if (!eq) {
        bt_link_flush();
        printf("@ERR noeq\r\n");
        return;
    }

    n = (int)(eq - arg);
    while (n > 0 && arg[n - 1] == ' ') n--;
    p = arg;
    while (n > 0 && *p == ' ') { p++; n--; }
    if (n <= 0 || n >= PS_LINE_MAX) {
        bt_link_flush();
        printf("@ERR bad\r\n");
        return;
    }
    memcpy(name, p, (size_t)n);
    name[n] = 0;

    if (name[0] == '#') {
        if (!ps_parse_int(&name[1], &idx)) idx = -1;
    } else {
        idx = param_store_name_to_index(name);
    }

    if (idx < 0 || idx >= PS_N) {
        bt_link_flush();
        printf("@ERR unknown %s\r\n", name);
        return;
    }

    bt_link_flush();
    if (!ps_parse_float(eq + 1, &v)) {
        printf("@ERR badnum %s\r\n", name);
        return;
    }

    (void)param_store_set(idx, v);

    printf("@OK %s ", s_desc[idx].name);
    ps_print_v(param_store_value(idx), s_desc[idx].dot);
    printf("\r\n");
}

void param_store_line_idle(void)
{
    if (s_line_n && (uint32)(app_get_ms() - s_line_ms) > 400u) {
        s_line_n = 0;       /* 半截命令（比如手敲串口助手没发回车）超时丢掉 */
    }
}

int param_store_line_feed(uint8 ch)
{
    /* 只有这 5 个字母开头才算调参命令行，其它单字符命令（0~5/b/v/g/s...）不受影响 */
    if (s_line_n == 0) {
        if (ch != '?' && ch != 'P' && ch != 'S' && ch != 'L' && ch != 'R') return 0;
        s_line[0] = (char)ch;
        s_line_n  = 1;
        s_line_ms = app_get_ms();
        return 1;
    }

    s_line_ms = app_get_ms();

    if (ch == '\n' || ch == '\r') {
        s_line[s_line_n] = 0;
        s_line_n = 0;
        param_store_command(s_line);
        return 1;
    }

    if (ch >= 32 && ch < 127 && s_line_n < (PS_LINE_MAX - 1)) {
        s_line[s_line_n++] = (char)ch;
    }
    return 1;
}

void param_store_command(const char *s)
{
    int r;

    bt_link_flush();

    switch (s[0]) {
    case '?':
        param_store_dump();
        break;

    case 'P':
        ps_do_set(&s[1]);
        break;

    case 'S':
        r = param_store_save();
        if (r == 0) printf("@SAVE ok %d\r\n", PS_N);
        else        printf("@SAVE fail\r\n");
        break;

    case 'L':
        r = param_store_load();
        if (r == 0) printf("@LOAD ok %d\r\n", PS_N);
        else        printf("@LOAD none %d\r\n", r);
        param_store_dump();
        break;

    case 'R':
        param_store_defaults();
        (void)param_store_save();       /* 默认值也写回 Flash，下次上电还是默认值 */
        printf("@DEF ok\r\n");
        param_store_dump();
        break;

    default:
        break;
    }
}
