/* ============================================================
 * isr.c —— 中断服务函数
 * ============================================================ */

#include "zf_common_headfile.h"
#include "config.h"
#include "app.h"
#include "bsp_beep.h"

void mt9v03x_dvp_handler(void);

void NMI_Handler(void)       __attribute__((interrupt()));
void HardFault_Handler(void) __attribute__((interrupt()));
void DVP_IRQHandler(void)    __attribute__((interrupt()));
void UART5_IRQHandler(void)  __attribute__((interrupt()));
void USART3_IRQHandler(void) __attribute__((interrupt()));
void TIM6_IRQHandler(void)   __attribute__((interrupt()));
void TIM2_IRQHandler(void)   __attribute__((interrupt()));

void NMI_Handler(void)
{
    while (1) { }
}

void HardFault_Handler(void)
{
    while (1) { }
}

/* 摄像头：一帧采完，置标志，主循环处理 */
void DVP_IRQHandler(void)
{
    if (DVP->IFR & RB_DVP_IF_FRM_DONE)
    {
        mt9v03x_dvp_handler();
        DVP->IFR &= ~RB_DVP_IF_FRM_DONE;
    }
}

/* 摄像头配置串口 */
void UART5_IRQHandler(void)
{
    if (USART_GetITStatus(UART5, USART_IT_RXNE) != RESET)
    {
        camera_uart_handler();
        USART_ClearITPendingBit(UART5, USART_IT_RXNE);
    }
}

/* 调试串口：收到的字节放进 debug 环形缓冲，供 dbg_task 解析命令/逐飞助手 */
void USART3_IRQHandler(void)
{
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        debug_interrupr_handler();
        USART_ClearITPendingBit(USART3, USART_IT_RXNE);
    }
}

/* 5ms 控制中断 */
void TIM6_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET)
    {
        app_tick();
        TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    }
}

/* 蜂鸣器软方波的时基（config.h 的 BEEP_TONE_PIT，默认 TIM2）。
 * A8 没有可用的硬件 PWM（唯一映射 TIM1_CH1 和右电机同通道），
 * 所以用这个定时器每半个周期（2.7kHz → 185us）进一次中断翻电平。
 * 不响的时候函数体第一句就返回，代价只有一次中断进出。 */
void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
    {
        bsp_beep_pit();
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    }
}
