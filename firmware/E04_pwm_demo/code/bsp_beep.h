#ifndef BSP_BEEP_H
#define BSP_BEEP_H

/* ============================================================
 * bsp_beep.h —— 蜂鸣器（环岛进 / 出提示音 + 上电自检）
 * ------------------------------------------------------------
 * 【引脚】实车接在 A8（以前写的 C13 是错的）。
 * 【为什么不是 PWM】A8 在逐飞库里只能映射到 TIM1_CH1，而右电机的 E9 也是
 *   TIM1_CH1（整重映射）。两者不可能同时用：A8 走 pwm_init 不但自己不响
 *   （CH1 已经被重映射到 E9），还会把 TIM1 的频率改掉、把 50% 占空比灌给右轮。
 *   所以 A8 一律当普通 GPIO。
 *
 * 【无源蜂鸣器怎么响】无源蜂鸣器只认方波，GPIO 拉高拉低才有声。
 *   BEEP_SOFT_TONE=1：借一个空闲定时器（BEEP_TONE_PIT，默认 TIM2）当半个周期
 *   的时基，在它的中断里翻一次 A8 的电平 → 2.7kHz 方波。
 *   ⚠ 不能拿 app_tick 里那段"把 5ms 拆成 5 次 key_tick()"的循环当 1ms 节拍：
 *   那 5 次是背靠背执行的，实际翻转间隔 = key_tick() 的执行时间（几十 us），
 *   频率跑到几十 kHz，蜂鸣器不动 —— 表现就是"上电自检能响、进/出环不响"。
 *   BEEP_SOFT_TONE=0：纯电平，给有源蜂鸣器用。
 *
 * **非阻塞**：bsp_beep_start(ms) 只是记下时长并开始出声，
 * 由 app_tick() 每 5ms 调一次 bsp_beep_tick() 倒计时关断，
 * 所以响的那 80ms 里控制中断照常跑，不会因为"delay"把车打飞。
 *
 * 接线/极性：只改 config.h 的 BEEP_GPIO_PIN / BEEP_ACTIVE_HIGH。
 * 自检：上电会"嘀—嘀"两声；跑起来以后串口发 t（或点图传的『蜂鸣器测试』）
 *       再响 200ms，用来确认蜂鸣器和接线是好的。
 * ============================================================ */

void bsp_beep_init(void);          /* 上电初始化 + 自检音（同时起方波时基定时器） */
void bsp_beep_start(int ms);       /* 响 ms 毫秒（<=0 忽略；正在响就重新计时） */
void bsp_beep_tick(void);          /* 5ms 中断里调：倒计时到点关断 */
void bsp_beep_pit(void);           /* BEEP_TONE_PIT 中断里调：软方波翻电平 */
void bsp_beep_tone_tick(void);     /* 兼容空函数（旧的 1ms 假节拍，已停用） */
void bsp_beep_stop(void);          /* 立刻停 */
int  bsp_beep_is_on(void);         /* 1 = 正在响（调试用） */

#endif /* BSP_BEEP_H */
