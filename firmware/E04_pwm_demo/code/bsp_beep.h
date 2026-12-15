#ifndef BSP_BEEP_H
#define BSP_BEEP_H

/* ============================================================
 * bsp_beep.h —— 蜂鸣器（环岛进 / 出提示音）
 * ------------------------------------------------------------
 * 有源蜂鸣器：给电平就响，不需要方波。
 * **非阻塞**：bsp_beep_start(ms) 只是把电平拉起来并记下时长，
 * 由 app_tick() 每 5ms 调一次 bsp_beep_tick() 倒计时关断，
 * 所以响的那 80ms 里控制中断照常跑，不会因为“delay”把舵打飞。
 *
 * 接线：默认 C13（本工程没占用；逐飞库里只有 DL1A/DL1B 用 C13，本车没装）。
 * 换线/换极性只改 config.h 的 BEEP_PIN / BEEP_ACTIVE_HIGH。
 *
 * 无源蜂鸣器（只给电平只会“哒”一声）需要 PWM 方波，
 * 那种情况把 BEEP_ENABLE 改 0，另用 PWM 通道驱动。
 * ============================================================ */

void bsp_beep_init(void);
void bsp_beep_start(int ms);
void bsp_beep_tick(void);

#endif /* BSP_BEEP_H */
