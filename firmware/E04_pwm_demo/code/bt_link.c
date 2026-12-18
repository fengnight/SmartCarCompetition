/* ============================================================
 * bt_link.c —— 蓝牙无线调试链路（CH32V307 版）
 * ------------------------------------------------------------
 * 串口：调试串口 UART3（TX=B10，RX=B11）
 * 连接：蓝牙透传模块（SPP 经典蓝牙，电脑上是一个 COM 口）
 *
 * 发三类帧（小端）：
 *   1) TELEM  56 B  所有数值（误差/转向/速度/左右轮占空比/帧龄…）
 *   2) IMG    图像   逆透视（算法实际用的图）或原始图，4bit + 行程编码
 *   3) EDGE   360 B  左/右边线 + 中线（每行一个坐标，IPM 列）
 *   4) VISION 14 B   视觉跟踪点 tgt_point[3] + start_y + 环岛类型
 *
 * 帧格式：
 *   A5 5A | TYPE | LEN_L LEN_H | BODY | CRC8(poly 0x07, init 0x00)
 *
 * 帧类型：
 *   0x01 TELEM
 *   0x02 IMG_HEAD : [w][h][bits][enc][src][u16 chunk_total][u32 fid]
 *   0x03 IMG_DATA : [u16 idx][数据...]
 *   0x04 EDGE     : 360 字节（l/r/center 各 120，255=无效）
 *   0x05 VISION   : [i16 tgt.x/y ×3][start_y][circle_type]
 *
 * 图像编码（enc=1）：每字节 = 灰度高4位<<4 | (重复次数-1)，重复 1~16。
 *   实测在 63 张实图上：94x60 约 1.4 KB、188x120 约 4.0 KB。
 *
 * 电脑端解析：tools/bt_monitor.py
 * ============================================================ */

#include <string.h>
#include "zf_common_headfile.h"
#include "config.h"
#include "bt_link.h"
#include "app.h"
#include "camera.h"
#include "dbg.h"

#define BT_SOF0             0xA5
#define BT_SOF1             0x5A

#define BT_T_TELEM          0x01
#define BT_T_IMG_HEAD       0x02
#define BT_T_IMG_DATA       0x03
#define BT_T_EDGE           0x04
#define BT_T_VISION         0x05

#define BT_HDR_LEN          5           /* A5 5A TYPE LEN_L LEN_H */
#define BT_TX_SIZE          1024        /* 发送环形缓冲（字节） */
#define BT_IMG_BUF          8192        /* 编码后的图像缓冲（够 188x120 典型 4KB） */

#define BT_TELEM_LEN        70
#define BT_EDGE_LEN         (MT9V03X_H * 3)
#define BT_VISION_LEN       14

static uint8  s_tx[BT_TX_SIZE];
static uint16 s_tx_head = 0;
static uint16 s_tx_tail = 0;
static uint16 s_tx_cnt  = 0;

static uint32 s_dropped = 0;

static int    s_on = 0;                 /* 二进制链路总开关（默认关） */
static int    s_view_on = 0;            /* 图像开关 */
static int    s_half = BT_IMG_HALF;     /* 1=94x60  0=188x120 */
static int    s_src  = BT_IMG_SRC_IPM;  /* 1=逆透视(算法看到的)  0=原始摄像头 */

static uint32 s_last_telem_ms = 0;
static uint32 s_last_view_ms  = 0;
static uint32 s_img_start_ms  = 0;
static uint32 s_fid = 0;

/* 图像流状态机 */
static uint8  s_img[BT_IMG_BUF];
static uint16 s_img_len = 0;
static uint16 s_img_chunk_total = 0;
static uint16 s_img_next = 0;
static int    s_img_active = 0;
static int    s_head_sent = 0;
static int    s_img_w = 0;
static int    s_img_h = 0;
static int    s_img_step = 1;           /* 采样步长 */

/* ------------------------------------------------------------------ */
/* 小工具                                                              */
/* ------------------------------------------------------------------ */
static uint8 bt_crc8(const uint8 *p, uint16 n)
{
    uint8 crc = 0x00;
    uint16 i;
    uint8  b;
    for (i = 0; i < n; i++) {
        crc ^= p[i];
        for (b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8)((crc << 1) ^ 0x07) : (uint8)(crc << 1);
        }
    }
    return crc;
}

static uint16 put_u8(uint8 *b, uint16 o, uint8 v)  { b[o] = v; return (uint16)(o + 1); }
static uint16 put_u16(uint8 *b, uint16 o, uint16 v){ b[o] = (uint8)(v & 0xFF); b[o + 1] = (uint8)(v >> 8); return (uint16)(o + 2); }
static uint16 put_u32(uint8 *b, uint16 o, uint32 v)
{
    b[o] = (uint8)(v & 0xFF); b[o + 1] = (uint8)((v >> 8) & 0xFF);
    b[o + 2] = (uint8)((v >> 16) & 0xFF); b[o + 3] = (uint8)((v >> 24) & 0xFF);
    return (uint16)(o + 4);
}
static uint16 put_f32(uint8 *b, uint16 o, float f)
{
    memcpy(&b[o], &f, 4);
    return (uint16)(o + 4);
}

static void tx_push(const uint8 *p, uint16 n)
{
    uint16 i;
    for (i = 0; i < n; i++) {
        s_tx[s_tx_head] = p[i];
        s_tx_head = (uint16)((s_tx_head + 1) % BT_TX_SIZE);
    }
    s_tx_cnt = (uint16)(s_tx_cnt + n);
}

static uint16 tx_free(void)
{
    return (uint16)(BT_TX_SIZE - s_tx_cnt);
}

/* 组一帧：帧头 + 帧体 + CRC 一次性进缓冲 */
static int bt_enqueue(uint8 type, const uint8 *body, uint16 len)
{
    uint8  hdr[BT_HDR_LEN];
    uint8  crc;
    uint8  c;
    uint16 i;
    uint8  b;

    if ((uint32)tx_free() < (uint32)(BT_HDR_LEN + len + 1)) return 0;

    hdr[0] = BT_SOF0;
    hdr[1] = BT_SOF1;
    hdr[2] = type;
    hdr[3] = (uint8)(len & 0xFF);
    hdr[4] = (uint8)(len >> 8);

    crc = bt_crc8(&hdr[2], 3);
    for (i = 0; i < len; i++) {
        c = body[i];
        crc ^= c;
        for (b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8)((crc << 1) ^ 0x07) : (uint8)(crc << 1);
        }
    }

    tx_push(hdr, BT_HDR_LEN);
    if (len) tx_push(body, len);
    tx_push(&crc, 1);
    return 1;
}

/* 每次把最多 BT_TX_PUMP_BYTES 字节塞给串口 */
static void bt_pump(void)
{
    uint16 n;
    if (s_tx_cnt == 0) return;

    n = s_tx_cnt;
    if (n > BT_TX_PUMP_BYTES) n = BT_TX_PUMP_BYTES;
    if ((uint32)s_tx_tail + n > BT_TX_SIZE) n = (uint16)(BT_TX_SIZE - s_tx_tail);

    debug_send_buffer(&s_tx[s_tx_tail], n);

    s_tx_tail = (uint16)((s_tx_tail + n) % BT_TX_SIZE);
    s_tx_cnt  = (uint16)(s_tx_cnt - n);
}

void bt_link_flush(void)
{
    uint32 guard = 0;
    while (s_tx_cnt && guard++ < 20000u) bt_pump();
}

/* ------------------------------------------------------------------ */
/* 遥测帧                                                              */
/* ------------------------------------------------------------------ */
static uint16 bt_build_telem(uint8 *b)
{
    uint32 t     = app_get_ms();
    uint32 age   = app_get_frame_age_ms();
    int    valid = (app_get_cam_ok() && app_get_frames() > 0 && age < CAMERA_TIMEOUT_MS) ? 1 : 0;
    uint16 o = 0;

    o = put_u32(b, o, t);                       /* 0  t_ms        */
    o = put_u32(b, o, app_get_frames());        /* 4  frames      */
    o = put_u16(b, o, (uint16)dbg_get_fps());   /* 8  fps         */
    o = put_u16(b, o, (uint16)app_get_vision_us());/* 10 vis_us    */
    o = put_f32(b, o, m7_0_data.cam_err);       /* 12 err         */
    o = put_f32(b, o, m7_0_data.cam_err1);      /* 16 err1        */
    o = put_f32(b, o, m7_0_data.cam_err2);      /* 20 err2        */
    o = put_f32(b, o, app_get_err_f());         /* 24 err_f 滤波后*/
    o = put_f32(b, o, app_get_steer());         /* 28 steer       */
    o = put_f32(b, o, app_get_speed());         /* 32 speed       */
    o = put_f32(b, o, app_get_wheel_l());       /* 36 wheel_l     */
    o = put_f32(b, o, app_get_wheel_r());       /* 40 wheel_r     */
    o = put_u16(b, o, (uint16)(int16)app_get_duty_l()); /* 44 duty_l */
    o = put_u16(b, o, (uint16)(int16)app_get_duty_r()); /* 46 duty_r */
    o = put_u8(b, o, (uint8)dbg_mode());        /* 48 mode        */
    o = put_u8(b, o, (uint8)m7_0_data.lane_status);   /* 49 lane  */
    o = put_u8(b, o, (uint8)(m7_0_data.lost_lane_flag != 0)); /* 50 lost */
    o = put_u8(b, o, (uint8)valid);             /* 51 valid       */
    o = put_u8(b, o, (uint8)app_get_cam_ok());  /* 52 cam_ok      */
    o = put_u8(b, o, (uint8)m7_0_data.circle_status); /* 53 circle */
    o = put_u8(b, o, (uint8)((age > 2550u) ? 255u : (age / 10u))); /* 54 age/10ms */
    fork_state_t y = app_fork_snapshot();
    /* byte 55: marker, completed passes (saturate 7), left, phase */
    o = put_u8(b, o, (uint8)(128 | ((y.passes > 7 ? 7 : y.passes) << 4) |
                             (y.side < 0 ? 8 : 0) | (y.exit_only && y.phase == F_MERGE ? 6 :
                             y.exit_only && y.phase == F_COOLDOWN ? 7 : y.phase)));
    ring_state_t rs = app_ring_snapshot();
    o = put_u8(b, o, (uint8)rs.phase);
    o = put_u8(b, o, (uint8)rs.side);
    o = put_u8(b, o, (uint8)(rs.phase == R_TURN_IN || rs.phase == R_LOOP ? rs.side : 0));
    o = put_u8(b, o, (uint8)(fork_guard ? 0 : ring_frame.evidence));
    o = put_u32(b, o, rs.phase == R_IDLE ? 0 : app_get_ms() - rs.since);
    o = put_u32(b, o, rs.faults);
    o = put_u8(b, o, (uint8)rs.reason);
    o = put_u8(b, o, (uint8)(rs.hits > 255 ? 255 : rs.hits));

    return o;
}

/* ------------------------------------------------------------------ */
/* 图像：取点 → 4bit 量化 → 行程编码                                    */
/* ------------------------------------------------------------------ */
static uint8 bt_img_sample(int x, int y)
{
#if BT_IMG_SRC_IPM
    return ipm_pixel(y, x);                 /* 逆透视：算法真正采样到的像素 */
#else
    return mt9v03x_image[y][x];             /* 原始摄像头 */
#endif
}

/* (x,y) 是输出坐标；半分辨率时取 2x2 最暗值，细线不会漏 */
static uint8 bt_img_pixel(int x, int y)
{
    int sx = x * s_img_step;
    int sy = y * s_img_step;
    uint8 m, v;

    m = bt_img_sample(sx, sy);
    if (s_img_step == 1) return m;

    v = bt_img_sample(sx + 1, sy);     if (v < m) m = v;
    v = bt_img_sample(sx, sy + 1);     if (v < m) m = v;
    v = bt_img_sample(sx + 1, sy + 1); if (v < m) m = v;
    return m;
}

static void bt_build_view(void)
{
    int w, h, x, y, n = 0;
    int run = 0, q = -1;
    uint8 *out = s_img;

    s_img_step = s_half ? 2 : 1;
    w = MT9V03X_W / s_img_step;
    h = MT9V03X_H / s_img_step;

    for (y = 0; y < h; y++) {
        for (x = 0; x < w; x++) {
            int qq = bt_img_pixel(x, y) >> 4;      /* 4bit 量化 */
            if (qq == q && run < 16) {
                run++;
            } else {
                if (q >= 0) {
                    if (n >= BT_IMG_BUF) goto done;
                    out[n++] = (uint8)((q << 4) | (run - 1));
                }
                q = qq;
                run = 1;
            }
        }
    }
    if (q >= 0 && n < BT_IMG_BUF) out[n++] = (uint8)((q << 4) | (run - 1));

done:
    s_img_start_ms = app_get_ms();
    s_img_w = w;
    s_img_h = h;
    s_img_len = (uint16)n;
    s_img_chunk_total = (uint16)((s_img_len + BT_CHUNK_MAX - 1) / BT_CHUNK_MAX);
    s_img_next = 0;
    s_head_sent = 0;
    s_img_active = 1;
}

static int bt_send_view_head(void)
{
    uint8 body[11];
    uint16 o = 0;
    o = put_u8(body, o, (uint8)s_img_w);
    o = put_u8(body, o, (uint8)s_img_h);
    o = put_u8(body, o, 4);                        /* bits */
    o = put_u8(body, o, 1);                        /* enc = nibble RLE */
    o = put_u8(body, o, (uint8)(s_src ? 1 : 0));   /* src = IPM / RAW */
    o = put_u16(body, o, s_img_chunk_total);
    o = put_u32(body, o, s_fid);
    return bt_enqueue(BT_T_IMG_HEAD, body, o);
}

static int bt_send_view_chunk(void)
{
    uint8  body[2 + BT_CHUNK_MAX];
    uint16 off = (uint16)(s_img_next * BT_CHUNK_MAX);
    uint16 n   = (uint16)(s_img_len - off);
    uint16 o;

    if (n > BT_CHUNK_MAX) n = BT_CHUNK_MAX;
    o = put_u16(body, 0, s_img_next);
    memcpy(&body[o], &s_img[off], n);

    if (!bt_enqueue(BT_T_IMG_DATA, body, (uint16)(o + n))) return 0;
    s_img_next++;
    return 1;
}

/* 360 字节帧体放静态区，不占 2KB 的栈 */
static uint8 s_edge_body[BT_EDGE_LEN];

static int bt_send_edges(void)
{
    uint8 *body = s_edge_body;
    uint16 o = 0;
    int    i;

    for (i = 0; i < MT9V03X_H; i++) {
        uint8 v = (l_edge_x[i] < 0 || l_edge_x[i] > 254) ? 255u : (uint8)l_edge_x[i];
        o = put_u8(body, o, v);
    }
    for (i = 0; i < MT9V03X_H; i++) {
        uint8 v = (r_edge_x[i] < 0 || r_edge_x[i] > 254) ? 255u : (uint8)r_edge_x[i];
        o = put_u8(body, o, v);
    }
    for (i = 0; i < MT9V03X_H; i++) {
        uint8 v = (center_x[i] < 0 || center_x[i] > 254) ? 255u : (uint8)center_x[i];
        o = put_u8(body, o, v);
    }
    return bt_enqueue(BT_T_EDGE, body, o);
}

static int bt_send_vision(void)
{
    uint8 body[BT_VISION_LEN];
    uint16 o = 0;
    int i;
    for (i = 0; i < 3; i++) {
        o = put_u16(body, o, (uint16)(int16)tgt_point[i].x);
        o = put_u16(body, o, (uint16)(int16)tgt_point[i].y);
    }
    o = put_u8(body, o, (uint8)((start_y < 0 || start_y > 255) ? 255 : start_y));
    o = put_u8(body, o, (uint8)m7_0_data.circle_type);
    return bt_enqueue(BT_T_VISION, body, o);
}

/* ------------------------------------------------------------------ */
/* 对外接口                                                            */
/* ------------------------------------------------------------------ */
void bt_link_baud_init(void)
{
#if (BT_UART_BAUD != 115200)
    /* 库默认 115200；这里按 config.h 覆盖（蓝牙模块也要设成同一值） */
    uart_init(DEBUG_UART_INDEX, BT_UART_BAUD, DEBUG_UART_TX_PIN, DEBUG_UART_RX_PIN);
    uart_rx_interrupt(DEBUG_UART_INDEX, 1);
#endif
}

void bt_link_off(void)
{
    s_on = 0;
    s_view_on = 0;
    s_img_active = 0;
}

int bt_link_is_on(void)
{
    return s_on;
}

uint32 bt_link_dropped(void)
{
    return s_dropped;
}

void bt_link_init(void)
{
    s_tx_head = s_tx_tail = s_tx_cnt = 0;
    s_on = 0;
    s_view_on = 0;
    s_half = BT_IMG_HALF;
    s_src  = BT_IMG_SRC_IPM;
    s_fid = 0;
    s_img_active = 0;
    s_last_telem_ms = app_get_ms();
    s_last_view_ms  = app_get_ms();

    printf("[BT] wireless link ready (b=telemetry v=image g=size s=source; B/V=force on)\r\n");
}

int bt_link_command(uint8 ch)
{
    switch (ch) {
        case 'b':
            s_on = !s_on;
            if (s_on) {
                s_last_telem_ms = app_get_ms();
                s_last_view_ms  = app_get_ms();
            }
            bt_link_flush();
            printf("[BT] binary link %s (telem %d ms, image %s)\r\n",
                   s_on ? "ON" : "OFF", BT_TELEM_PERIOD_MS, s_view_on ? "ON" : "OFF");
            return 1;

        case 'v':
            s_view_on = !s_view_on;
            bt_link_flush();
            printf("[BT] image %s : %s %dx%d 4bit\r\n", s_view_on ? "ON" : "OFF",
                   s_src ? "IPM" : "RAW",
                   (s_half ? MT9V03X_W / 2 : MT9V03X_W),
                   (s_half ? MT9V03X_H / 2 : MT9V03X_H));
            if (s_view_on) s_last_view_ms = app_get_ms();
            return 1;

        case 'g':
            s_half = !s_half;
            bt_link_flush();
            printf("[BT] image size = %s %dx%d\r\n", s_half ? "half" : "full",
                   (s_half ? MT9V03X_W / 2 : MT9V03X_W),
                   (s_half ? MT9V03X_H / 2 : MT9V03X_H));
            return 1;

        case 's':
            s_src = !s_src;
            bt_link_flush();
            printf("[BT] image source = %s\r\n", s_src ? "IPM (bird view)" : "RAW (camera)");
            return 1;

        case 'x':
            bt_link_off();
            return 1;

        /* 大写 = 幂等强制开（上位机连上就能直接发，不用管原来开关状态） */
        case 'B':
            /* 幂等重启：清空发送缓冲和半截图像状态 */
            s_tx_head = s_tx_tail = s_tx_cnt = 0;
            s_img_active = 0;
            s_on = 1;
            s_last_telem_ms = app_get_ms();
            s_last_view_ms  = app_get_ms();
            printf("[BT] link ON (forced)\r\n");
            return 1;

        case 'V':
            /* 幂等重启：清空发送缓冲和半截图像状态，然后重新开始 */
            s_tx_head = s_tx_tail = s_tx_cnt = 0;
            s_img_active = 0;
            s_view_on = 1;
            s_last_view_ms = app_get_ms();
            printf("[BT] image ON (forced) %s %dx%d 4bit\r\n",
                   s_src ? "IPM" : "RAW",
                   (s_half ? MT9V03X_W / 2 : MT9V03X_W),
                   (s_half ? MT9V03X_H / 2 : MT9V03X_H));
            return 1;

        case 'X':
            bt_link_off();
            s_tx_head = s_tx_tail = s_tx_cnt = 0;
            printf("[BT] link OFF\r\n");
            return 1;

        default:
            return 0;
    }
}

void bt_link_task(void)
{
    uint32 t = app_get_ms();

    /* 1. 先往外发一小段，保证不卡住主循环 */
    bt_pump();

    if (!s_on) return;

    /* 2. 遥测帧（很小）：夹在图像分片之间发，数值一直在刷新 */
    if ((uint32)(t - s_last_telem_ms) >= BT_TELEM_PERIOD_MS) {
        uint8 body[BT_TELEM_LEN];
        bt_build_telem(body);
        if (bt_enqueue(BT_T_TELEM, body, BT_TELEM_LEN)) {
            s_last_telem_ms = t;
        } else {
            s_dropped++;
        }
    }

    /* 2.5 保险：一帧图超过 3 秒还没发完，说明链路/缓冲出问题了。
     *     直接放弃这一帧，下一拍重新采，避免永久卡在"发了一半"。 */
    if (s_img_active && (uint32)(t - s_img_start_ms) > 3000u) {
        s_img_active = 0;
        s_dropped++;
        s_last_view_ms = t;
    }

    /* 3. 图像流：一次只塞一个分片 */
    if (s_img_active) {
        if (!s_head_sent) {
            if (!bt_send_view_head()) return;
            s_head_sent = 1;
        }
        if (s_img_next < s_img_chunk_total) {
            if (!bt_send_view_chunk()) return;
            return;
        }
        /* 图像 + 边线 + 视觉结果，三个发完这一帧才算结束 */
        if (bt_send_edges()) {
            (void)bt_send_vision();
            s_img_active = 0;
            s_fid++;
            s_last_view_ms = t;
        }
        return;
    }

    /* 4. 到点采一张新图 */
    if (s_view_on && (uint32)(t - s_last_view_ms) >= BT_IMG_PERIOD_MS) {
        bt_build_view();
    }
}
