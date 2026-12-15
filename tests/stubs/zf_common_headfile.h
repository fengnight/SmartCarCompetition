#ifndef TEST_HW_H
#define TEST_HW_H
#include <stdint.h>
#include <stdio.h>
typedef uint8_t uint8; typedef uint16_t uint16; typedef uint32_t uint32;
typedef int16_t int16;
typedef struct { uint32 TIM_Prescaler,TIM_Period,TIM_CounterMode,TIM_ClockDivision; } TIM_TimeBaseInitTypeDef;
typedef struct { uint32 CNT; } TestTimer;
static TestTimer timer7;
#define TIM7 (&timer7)
#define system_clock 120000000
#define RCC_APB1Periph_TIM7 0
#define ENABLE 1
#define TIM_CounterMode_Up 0
#define TIM_CKD_DIV1 0
#define RCC_APB1PeriphClockCmd(a,b) ((void)0)
#define TIM_TimeBaseStructInit(a) ((void)0)
#define TIM_TimeBaseInit(a,b) ((void)0)
#define TIM_Cmd(a,b) ((void)0)
static uint32 interrupt_global_disable(void) { return 1; }
static void interrupt_global_enable(uint32 x) { (void)x; }
#endif
