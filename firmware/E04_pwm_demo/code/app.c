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

static control_state_t  s_ctrl;
static volatile control_output_t s_out;   /* 控制输出：左右轮目标速度 */

static volatile uint32 s_ms = 0;
static volatile uint32 s_last_frame_ms = 0;
static volatile uint32 s_frame_count = 0;
static volatile int    s_enabled = 0;
static volatile int    s_cam_ok = 1;
static uint32 s_lost_ms = 0;
static volatile int s_reset_requested = 1;
static volatile control_input_t s_vision_input;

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
    key_SN74_init();                     /* 7 键按键板：D8/B12/B14 上拉输入 */

    uint8 cam_ret = bsp_camera_init();
    if (cam_ret != 0) {
        printf("[WARN] camera init failed, ret=%d\r\n", cam_ret);
    } else {
        printf("[OK] camera init done\r\n");
    }

    vision_init();                       /* 视觉初始化（不要动视觉） */
    control_init(&s_ctrl);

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

void app_set_enable(int enable)
{
    uint32 mask = interrupt_global_disable();
    s_reset_requested = 1;
    s_enabled = enable ? 1 : 0;
    if (!s_enabled) {
        bsp_motor_stop();
        s_duty_l = s_duty_r = 0;
    }
    interrupt_global_enable(mask);
}

/* 主循环：摄像头采完一帧就处理一帧 */
void app_camera_task(void)
{
    if (bsp_camera_frame_ready()) {
        bsp_camera_clear_flag();

        uint32 t0 = TIM7->CNT;
        vision_process();                /* 视觉算法（不要动） */
        s_vision_us = (uint16)(TIM7->CNT - t0);    /* 这一帧花了多少微秒 */

        /* Publish a complete frame result; ISR never reads half-updated vision globals. */
        uint32 mask = interrupt_global_disable();
        s_vision_input.cam_err = m7_0_data.cam_err;
        s_vision_input.lane_status = (int)m7_0_data.lane_status;
        s_vision_input.lost = (m7_0_data.lost_lane_flag != 0);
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
     * 让它保持原来的 20ms 采样/去抖节奏，手感不变。 */
    {
        int i;
        for (i = 0; i < CONTROL_PERIOD_MS; i++) {
            key_tick();
        }
    }
    s_ms += CONTROL_PERIOD_MS;
    uint32 age = s_ms - s_last_frame_ms;

    /* 1. 把视觉结果打包给控制器 */
    control_input_t in;
    in = s_vision_input;
    in.valid = (s_frame_count > 0) && (age < CAMERA_TIMEOUT_MS) && (!in.lost);
    s_cam_ok = (s_frame_count > 0 && age < CAMERA_TIMEOUT_MS);
    if (s_reset_requested || !s_enabled || dbg_mode() != DBG_RUN) {
        control_init(&s_ctrl);
        s_out.steer = s_out.speed = s_out.wheel_l = s_out.wheel_r = 0.0f;
        s_lost_ms = 0;
        s_reset_requested = 0;
    }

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
            break;
        default:
            bsp_motor_stop();
            s_duty_l = s_duty_r = 0;
            return;
    }

    /* 5. 闭环模式：摄像头长时间没图就停车（安全保护） */
    if (in.lost) {
        if (s_lost_ms < LANE_LOST_STOP_MS) s_lost_ms += CONTROL_PERIOD_MS;
    } else s_lost_ms = 0;
    if (s_frame_count == 0 || age >= CAMERA_LOST_STOP_MS || s_lost_ms >= LANE_LOST_STOP_MS) {
        /* Latch stop: a fresh image alone must not restart the car. */
        s_enabled = 0;
        s_reset_requested = 1;
        control_init(&s_ctrl);
        s_out.steer = s_out.speed = s_out.wheel_l = s_out.wheel_r = 0.0f;
        bsp_motor_stop();
        s_duty_l = s_duty_r = 0;
        s_cam_ok = (s_frame_count > 0 && age < CAMERA_TIMEOUT_MS);
        return;
    }
    s_out = control_update(&s_ctrl, &g_control_params, &in, CONTROL_PERIOD_MS / 1000.0f);

    /* 6. 左右轮速度 0~1 → PWM 0~10000，交给电机驱动 */
    s_duty_l = (int)(s_out.wheel_l * 10000.0f);
    s_duty_r = (int)(s_out.wheel_r * 10000.0f);
    bsp_motor_set(s_duty_l, s_duty_r);
}
