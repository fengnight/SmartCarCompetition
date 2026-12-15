/* ============================================================
 * main.c —— CH32V307 视觉循迹小车（双电机差速版，无舵机）
 * ------------------------------------------------------------
 * 上电流程：
 *   时钟/串口 → app_init（电机/摄像头/视觉/调试台）→ ui_init（屏幕/按键）
 *   → 启动 5ms 控制中断 → 等开局
 *
 * 开局（config.h 的 START_BY_KEY）：
 *   1 = 车停在原地，屏幕显示 READY，按一下 M 键才开始跑（比赛开局用这个）
 *   0 = 老样子，延时 START_DELAY_MS 后自己跑
 * ============================================================ */

#include "zf_common_headfile.h"
#include "config.h"
#include "app.h"
#include "dbg.h"
#include "bsp_motor.h"
#include "bt_link.h"
#include "param_store.h"
#include "ui.h"

int main(void)
{
    clock_init(SYSTEM_CLOCK_120M);
    debug_init();
    bt_link_baud_init();                 /* 按 config.h 的 BT_UART_BAUD 覆盖波特率 */

    printf("\r\n========================================\r\n");
    printf(" VisionTrack  CH32V307  differential car\r\n");
    printf(" control period: %d ms\r\n", CONTROL_PERIOD_MS);
    printf("========================================\r\n");

    app_init();
    ui_init();                           /* 屏幕 + 按键：开局控制和在线调参 */
    pit_ms_init(TIM6_PIT, CONTROL_PERIOD_MS);

#if HW_TEST_MODE
    {
        int k;
        for (k = 0; k < 3; k++) {
            printf("HW TEST L wheel\r\n");
            bsp_motor_set(2500, 0);   system_delay_ms(1500);
            bsp_motor_stop();         system_delay_ms(500);

            printf("HW TEST R wheel\r\n");
            bsp_motor_set(0, 2500);   system_delay_ms(1500);
            bsp_motor_stop();         system_delay_ms(500);

            printf("HW TEST both\r\n");
            bsp_motor_set(2500, 2500);system_delay_ms(1500);
            bsp_motor_stop();         system_delay_ms(1000);
        }
    }
#endif

#if START_BY_KEY
    /* 开局控制：不自动跑。按 M（或串口发 5）才启动，启动前有倒计时。 */
    printf("READY. press M on the keypad to start (or send 5)\r\n");
#else
    printf("start in %d ms, please put the car down ...\r\n", START_DELAY_MS);
    system_delay_ms(START_DELAY_MS);
    dbg_set_mode(DBG_RUN);
    printf("GO!\r\n");
#endif

    while (1)
    {
        app_camera_task();
        dbg_task();
        ui_task();
        param_store_task();              /* 调完参数自动存 Flash（车停着才写） */
    }
}