#include "zf_common_headfile.h"
#include "config.h"
#include "app.h"
#include "camera.h"
#include "control.h"
#include "vision_port.h"
#include "bsp_motor.h"
#include "bsp_camera.h"
#include "dbg.h"
#include "key.h"
#include "param_store.h"
#include "bsp_beep.h"

#include "corner.h"
static corner_state_t corner;
static volatile uint8 corner_report;
uint8 app_corner_report(void) { return corner_report; }
static ring_state_t ring;
static volatile ring_frame_t published;
static volatile control_input_t sample;
static volatile int reset_control;
static uint32 consumed, lost_ms;
ring_state_t app_ring_snapshot(void)
{
    uint32 mask = interrupt_global_disable();
    ring_state_t copy = ring;
    interrupt_global_enable(mask);
    return copy;
}

static control_state_t  s_ctrl;
static volatile control_output_t s_out;   /* 控制输出：左右轮目标速度 */

static volatile uint32 s_ms = 0;
static volatile uint32 s_last_frame_ms = 0;
static volatile uint32 s_frame_count = 0;
static volatile int    s_enabled = 0;
static volatile int    s_cam_ok = 1;

static volatile int    s_duty_l = 0;
static volatile int    s_duty_r = 0;
static volatile uint32 s_vision_us = 0;

/* TIM7 用作 1MHz 自由计数器，只用来测量视觉耗时，不参与控制 */
static void app_timer7_init(void)
{
    TIM_TimeBaseInitTypeDef tim;
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);
    TIM_TimeBaseStructInit(&tim);
    tim.TIM_Prescaler     = (system_clock / 1000000) - 1;
    tim.TIM_Period        = 0xFFFF;          /* TIM7 是 16 位，最大约 65ms */
    tim.TIM_CounterMode   = TIM_CounterMode_Up;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM7, &tim);
    TIM_Cmd(TIM7, ENABLE);
}

/* 下面这些是给调试模块读的接口 */
uint32 app_get_ms(void)        { return s_ms; }
uint32 app_get_frames(void)    { return s_frame_count; }
float  app_get_steer(void)     { return s_out.steer; }
float  app_get_speed(void)     { return s_out.speed; }
int    app_get_duty_l(void)    { return s_duty_l; }
int    app_get_duty_r(void)    { return s_duty_r; }
uint32 app_get_vision_us(void) { return s_vision_us; }
int    app_get_cam_ok(void)    { return s_cam_ok; }
float  app_get_err_f(void)     { return s_ctrl.err_f; }
float  app_get_wheel_l(void)   { return s_out.wheel_l; }
float  app_get_wheel_r(void)   { return s_out.wheel_r; }
uint32 app_get_frame_age_ms(void) { return s_ms - s_last_frame_ms; }
int    app_is_enabled(void)    { return s_enabled ? 1 : 0; }

/* 摄像头是不是在正常出图：有帧，而且最新一帧没超时 */
int    app_cam_ready(void)
{
    if (s_frame_count == 0) return 0;
    return ((s_ms - s_last_frame_ms) < CAMERA_TIMEOUT_MS) ? 1 : 0;
}

void app_init(void)
{
    app_timer7_init();

    bsp_motor_init();                    /* E9/E14 PWM + E11/E13 方向（右轮取反） */
    bsp_beep_init();                     /* 蜂鸣器：进/出环岛时响一下（非阻塞） */
    key_SN74_init();                     /* 7 键按键板：D8/B12/B14 上拉输入 */

    uint8 cam_ret = bsp_camera_init();
    if (cam_ret != 0) {
        printf("[WARN] camera init failed, ret=%d\r\n", cam_ret);
    } else {
        printf("[OK] camera init done\r\n");
    }

    vision_init();                       /* 视觉初始化（不要动视觉） */
    control_init(&s_ctrl);
    param_store_init();                  /* 从 Flash 读回上次调好的参数（在视觉/控制初始化之后） */

    s_ms = 0;
    s_last_frame_ms = 0;
    s_frame_count = 0;
    s_enabled = 0;
    s_out.steer = s_out.speed = 0.0f;
    s_out.wheel_l = s_out.wheel_r = 0.0f;
    s_duty_l = s_duty_r = 0;

    bsp_motor_stop();
    dbg_init();
}

/* ---------------- 遥控（上位机图传里手动开车） ----------------
 * v = 前进(-1~1)，w = 转向(-1~1，正 = 右转)。
 * 收到指令就自动切到 DBG_MANUAL 并给电机上电；超过 APP_RC_TIMEOUT_MS
 * 没有新指令就当断链，目标清零（车停下），避免遥控器一掉线车一直跑。 */
static float  s_rc_v;
static float  s_rc_w;
static uint32 s_rc_ms;

/* 运行事件：只留一条，主循环取走；中断里只写这一个字节。 */
static volatile uint8 s_evt;

uint8 app_evt_take(void)
{
    uint8 e = s_evt;
    s_evt = APP_EVT_NONE;
    return e;
}

void app_manual_set(float v, float w)
{
    if (v >  1.0f) v =  1.0f;
    if (v < -1.0f) v = -1.0f;
    if (w >  1.0f) w =  1.0f;
    if (w < -1.0f) w = -1.0f;
    s_rc_v  = v;
    s_rc_w  = w;
    s_rc_ms = s_ms;
    if (dbg_mode() != DBG_MANUAL) dbg_set_mode(DBG_MANUAL);
}

void app_set_enable(int enable)
{
    if (s_enabled != !!enable) {
        reset_control = 1;
        s_evt = enable ? APP_EVT_GO : APP_EVT_STOP_USER;
    }
    /* 新的一趟：环岛状态机和"环岛检测日志"一起清零。
     * 日志清在这里而不是屏幕里，没装屏时也一致；停车后日志保留，方便抄屏幕。 */
    if (enable && !s_enabled) {
        ring = (ring_state_t){0};
        ring_log_reset(s_ms);     /* 同时记下起跑时刻：日志里 TS 就是相对它 */
    }
    s_enabled = enable ? 1 : 0;
    if (!s_enabled) {
        bsp_motor_stop();
        s_duty_l = s_duty_r = 0;
    }
}

/* 主循环：摄像头采完一帧就处理一帧 */
void app_camera_task(void)
{
    if (bsp_camera_frame_ready()) {
        bsp_camera_clear_flag();

        uint32 t0 = TIM7->CNT;
        vision_process();                /* 视觉算法（不要动） */
        s_vision_us = (uint16)(TIM7->CNT - t0);    /* 这一帧花了多少微秒 */

        uint32 mask = interrupt_global_disable();
        published = ring_frame;
        sample.cam_err = m7_0_data.cam_err;
        sample.lane_status = m7_0_data.lane_status;
        sample.lost = m7_0_data.lost_lane_flag != 0;
        s_last_frame_ms = s_ms;
        s_frame_count++;
        interrupt_global_enable(mask);
        dbg_on_frame();
    }
}

/* 5ms 中断：控制 + 电机输出 */
void app_tick(void)
{
    /* 按键模块是按 1ms 写的，这里把 5ms 节拍拆成 5 次调用，
     * 让它保持原来的 20ms 采样/去抖节奏，手感不变。
     * 同一个 1ms 节拍顺便给蜂鸣器翻方波（无源蜂鸣器只认方波，
     * A8 出不了硬件 PWM，见 config.h）。 */
    {
        int i;
        for (i = 0; i < CONTROL_PERIOD_MS; i++) {
            key_tick();
            bsp_beep_tone_tick();
        }
    }
    s_ms += CONTROL_PERIOD_MS;
    bsp_beep_tick();                     /* 到点关断，任何分支都会执行，不会被下面的 return 跳过 */
    uint32 age = s_ms - s_last_frame_ms;

    /* 1. 把视觉结果打包给控制器 */
    control_input_t in = sample;
    ring_frame_t frame = published;
    in.updated = consumed != s_frame_count;
    consumed = s_frame_count;
    s_cam_ok = s_frame_count && age < CAMERA_TIMEOUT_MS;
    in.valid = s_cam_ok && !in.lost;
    /* Missing a preview point limits motion immediately. Only the vision
     * classifier's confirmed loss can start a track-loss stop. */
    const int recovering_line = s_cam_ok && (in.lost || !frame.tracked);
    int run = s_enabled && dbg_mode() == DBG_RUN;
    if (reset_control || !run) {
        control_init(&s_ctrl);
        s_out = (control_output_t){0};
        lost_ms = 0;
        corner = (corner_state_t){0};
        ring_tick(&ring, s_ms, 0, 0, &frame);
        reset_control = 0;
    }
    if (run) {
        if (!s_cam_ok || !in.lost)
            lost_ms = 0;
        else
            lost_ms += CONTROL_PERIOD_MS;
        if (lost_ms >= TRACK_LOST_STOP_MS || age >= CAMERA_LOST_STOP_MS) {
            /* 告诉上位机是丢线停的还是摄像头断流停的，录制那边要写进事件 */
            s_evt = age >= CAMERA_LOST_STOP_MS ? APP_EVT_STOP_CAM : APP_EVT_STOP_LOST;
            s_enabled = run = 0;
            reset_control = 1;
            s_out = (control_output_t){0};
        }
    }
    corner_report = 0;
    if (!s_cam_ok) corner = (corner_state_t){0};
    if (!in.valid) frame.tracked = 0;
    if (!frame.tracked) in.valid = 0;
    {
        ring_phase_t before = ring.phase;
        /* DBG_RUN is the operator-selected autonomous mode. The legacy
         * visual navigation mode can remain STOP after reacquiring a line. */
        ring_tick(&ring, s_ms, run, in.updated, &frame);
        /* 只在相位真正跳变时响：进环 = 进入 TURN_IN，出环 = 进入 EXIT。
         * 用"前后对比"而不是"当前相位等于"，否则整个入环期间每 5ms 都要重触发。 */
        if (ring.phase != before) {
            if (ring.phase == R_TURN_IN)     bsp_beep_start(BEEP_MS);
            else if (ring.phase == R_EXIT)   bsp_beep_start(BEEP_EXIT_MS);
        }
    }
    m7_0_data.circle_type = ring.side < 0 ? CIRCLE_TYPE_LEFT :
                          ring.side > 0 ? CIRCLE_TYPE_RIGHT : CIRCLE_TYPE_NONE;
    m7_0_data.turn_degree = ring.phase == R_TURN_IN ? ring.side * 30 : 0;
    static const CircleStatus_t legacy[] = {CIRCLE_NONE, CIRCLE_SUSPECTED,
        CIRCLE_TURN_IN, CIRCLE_WAIT_MID, CIRCLE_OUT, CIRCLE_COOLDOWN};
    m7_0_data.circle_status = legacy[ring.phase];

    /* 3. 没使能就停 */
    if (!s_enabled) {
        bsp_motor_stop();
        s_duty_l = s_duty_r = 0;
        return;
    }

    /* 4. 调试模式：单独测左轮/右轮/双轮（用来查接线和方向） */
    switch (dbg_mode()) {
        case DBG_TEST_LEFT:
            s_duty_l = 2500; s_duty_r = 0;
            bsp_motor_set(s_duty_l, s_duty_r);
            return;
        case DBG_TEST_RIGHT:
            s_duty_l = 0; s_duty_r = 2500;
            bsp_motor_set(s_duty_l, s_duty_r);
            return;
        case DBG_TEST_BOTH:
            s_duty_l = s_duty_r = 2500;
            bsp_motor_set(s_duty_l, s_duty_r);
            return;
        case DBG_RUN:
        case DBG_MANUAL:
            break;
        default:
            bsp_motor_stop();
            s_duty_l = s_duty_r = 0;
            return;
    }

    if (!s_cam_ok) {
        bsp_motor_stop();
        s_duty_l = s_duty_r = 0;
        control_init(&s_ctrl);
        s_out = (control_output_t){0};
        return;
    }

    /* 5. 遥控：不跑视觉闭环，直接把前进/转向差速给两轮。
     *    l = v + w, r = v - w，两轮各自可以正反转，所以能前进、后退、
     *    原地转（v=0, w=±1）和边走边转（v、w 同时非 0）。
     *    断链超过 APP_RC_TIMEOUT_MS 就把目标清零，车停在原地。 */
    if (dbg_mode() == DBG_MANUAL) {
        float v = s_rc_v, w = s_rc_w;
        float l, r, al, ar, mx;
        if ((uint32)(s_ms - s_rc_ms) > APP_RC_TIMEOUT_MS) { v = 0.0f; w = 0.0f; }
        l = v + w;
        r = v - w;
        al = (l < 0.0f) ? -l : l;
        ar = (r < 0.0f) ? -r : r;
        mx = (al > ar) ? al : ar;
        if (mx > 1.0f) { l /= mx; r /= mx; }   /* 超 100% 就等比缩，保持左右比例 */
        s_duty_l = (int)(l * 10000.0f);
        s_duty_r = (int)(r * 10000.0f);
        bsp_motor_set(s_duty_l, s_duty_r);
        s_out = (control_output_t){0};
        s_out.wheel_l = l;
        s_out.wheel_r = r;
        return;
    }
    ring_apply(&in, &ring, &frame);
    corner_tick(&corner, s_ms, run && ring.phase == R_IDLE, &frame, &in);
    if (recovering_line && (in.ring_cap <= 0.0f || in.ring_cap > TRACK_RECOVERY_CAP))
        in.ring_cap = TRACK_RECOVERY_CAP;
    corner_report = (uint8)(corner.phase | (corner.side < 0 ? 4 : 0));
    s_out = control_update(&s_ctrl, &g_control_params, &in, CONTROL_PERIOD_MS / 1000.0f);

    /* 6. 左右轮速度 0~1 → PWM 0~10000，交给电机驱动 */
    s_duty_l = (int)(s_out.wheel_l * 10000.0f);
    s_duty_r = (int)(s_out.wheel_r * 10000.0f);
    bsp_motor_set(s_duty_l, s_duty_r);
}
