/* ============================================================
 * isr.c —— 独立马达测试程序的中断
 * ------------------------------------------------------------
 * key.c 的 key_tick() 按 1ms 调用设计，所以这里用 TIM6 PIT 1ms；
 * 调试串口打开了接收中断，DEBUG_UART_USE_INTERRUPT=1，
 * 所以保留 USART3_IRQHandler 调用库里的 debug_interrupr_handler()。
 * ============================================================ */

#include "zf_common_headfile.h"
#include "key.h"

void NMI_Handler(void)       __attribute__((interrupt()));
void HardFault_Handler(void) __attribute__((interrupt()));
void USART3_IRQHandler(void) __attribute__((interrupt()));
void TIM6_IRQHandler(void)   __attribute__((interrupt()));

void NMI_Handler(void)
{
    while (1) { }
}

void HardFault_Handler(void)
{
    while (1) { }
}

/* 调试串口接收（本测试程序不解析串口命令，只保留库的接收缓冲） */
void USART3_IRQHandler(void)
{
    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
    {
        debug_interrupr_handler();
        USART_ClearITPendingBit(USART3, USART_IT_RXNE);
    }
}

/* 1ms：按键扫描/去抖/锁存 */
void TIM6_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET)
    {
        key_tick();
        TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    }
}
