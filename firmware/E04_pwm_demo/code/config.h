#ifndef CONFIG_H
#define CONFIG_H

/* ============================================================
 * config.h —— 引脚和硬件配置（换线只改这一个文件）
 * ------------------------------------------------------------
 * 完整引脚表见 docs/07_引脚表.md
 * 每个宏后面的注释就是它的作用，改完重新编译即可。
 * ============================================================ */

/* ---------------- 电机驱动（重点） ----------------
 * 你的驱动板逻辑：每个电机 1 路 PWM 调速 + 1 路 GPIO 高低电平换向。
 *   左电机：PWM = E9    DIR = E11
 *   右电机：PWM = E14   DIR = E13   （实测右轮 PWM/DIR 两根线对调，已改正）
 *
 * 方向约定：左轮 DIR 输出高电平 = 正转（前进）。
 * 右轮实测方向相反，所以右轮 MOTOR_R_DIR_INVERT = 1：
 *   · 右轮逻辑正转（duty>0）时 DIR 输出低电平，逻辑反转时输出高电平。
 *   · 某个轮子前进时反而后退 → 把对应的 DIR_INVERT 翻转（0<->1）。
 *   · 命令 2 动的是右轮 → 把左右两组的 PWM/DIR 宏对调
 */
#define MOTOR_R_PWM_PIN     TIM1_PWM_MAP3_CH1_E9
#define MOTOR_R_DIR_PIN     E11
#define MOTOR_R_DIR_INVERT  1

#define MOTOR_L_PWM_PIN     TIM1_PWM_MAP3_CH4_E14
#define MOTOR_L_DIR_PIN     E13
#define MOTOR_L_DIR_INVERT  0

#define MOTOR_PWM_FREQ      17000       /* PWM 频率(Hz)，10k~20k 都可以 */

/* ---------------- 调试串口（UART3，固定） ----------------
 * 115200，MCU 的 TX=B10、RX=B11。
 * 这两个引脚定义在 libraries/zf_common/zf_common_debug.h，
 * 一般不用改；要改就改那里的 DEBUG_UART_TX_PIN / DEBUG_UART_RX_PIN。
 */

/* ---------------- 摄像头（固定在逐飞库） ----------------
 * DVP：D0~D7 = A9 A10 C8 C9 C11 B6 B8 B9，PCLK=A6，VSYNC=A5，HERF=A4
 * 配置串口 UART5：TX=C12，RX=D2
 * 定义在 libraries/zf_device/zf_device_mt9v03x_dvp.h，
 * 要改就改那里的 MT9V03X_xxx_PIN 宏。
 */

/* ---------------- 控制周期与安全 ---------------- */
#define CONTROL_PERIOD_MS    5      /* 控制中断周期(ms) */
#define APP_RC_TIMEOUT_MS    400    /* 遥控：多久没收到新指令就自动停车（断链保护） */
#define CAMERA_TIMEOUT_MS    150    /* 多久没新图就认为摄像头超时 */
#define CAMERA_LOST_STOP_MS  500    /* 超时多久直接停车 */
#define TRACK_LOST_STOP_MS   650    /* 视觉持续确认丢线后锁停 */
#define TRACK_RECOVERY_CAP   0.16f  /* 短暂丢线的归一化速度上限 */
#define START_DELAY_MS       3000   /* 上电延时启动（安全） */

/* ---------------- 调试 ---------------- */
#define DEBUG_CSV_PERIOD_MS  100    /* 串口 CSV 遥测周期(ms) */
#define DEBUG_USE_ASSISTANT  1      /* 编译逐飞助手支持（用 o/i 命令开关） */
#define HW_TEST_MODE         0      /* 1=上电自检（左轮/右轮/双轮循环） */

/* ---------------- 无线调试（蓝牙透传，见 docs/10_无线调试方案.md） ----------------
 * 只决定“往电脑发什么”，不影响控制。蓝牙模块的波特率必须和下面一致。
 */
#define BT_UART_BAUD         115200 /* 无线/调试串口波特率：460800 传图更快 */
#define BT_TELEM_PERIOD_MS   100    /* 数值帧周期(ms)，50~200 都行 */
#define BT_IMG_PERIOD_MS     250    /* 图像周期(ms)：115200 用 300，460800 用 150 */
#define BT_IMG_HALF          1      /* 1=94x60（默认，115200 够用） 0=188x120 */
#define BT_IMG_SRC_IPM       1      /* 1=逆透视(算法看到的图)  0=原始摄像头 */
#define BT_CHUNK_MAX         96     /* 单个图像分片字节数（<=96 最稳） */
#define BT_TX_PUMP_BYTES     64     /* 每次主循环最多发多少字节（越大越占CPU） */

/* ---------------- 在线调参 & 发车前保存（见 docs/11_在线调参与自动保存.md） ----------------
 * 改参数只写 RAM，屏幕底部留一个 * 标记表示"还没存进 Flash"。
 * 真正落盘只在发车前做一次：按 M 起跑（倒计时到点、使能电机之前）把整套参数
 * 写进 Flash 最后一页（0x0803F000），一整趟只擦写一次，不伤 Flash。
 * 跑的过程中绝不写 Flash —— 擦一页要几十毫秒，会把 5ms 控制中断拖住。
 * 蓝牙 S 命令可以随时手动存，R 命令恢复默认值（这两个会立刻写）。
 */

/* ---------------- 按键板（7 键） ----------------
 * code/key.h、code/key.c 直接沿用 E04 那份完成版，
 * 三个引脚宏在 code/key.h 里：KEY_A0_PIN=D8  KEY_A1_PIN=B12  KEY_A2_PIN=B14。
 * 这三个脚在本车里空着，和摄像头、电机、串口都不冲突；换线改 key.h 即可。
 */

/* ---------------- 开局方式 ----------------
 * START_BY_KEY=1：上电后车不动，屏幕显示 READY，按 M 键才走（比赛开局用）。
 * START_BY_KEY=0：老样子，上电等 START_DELAY_MS 自己跑起来。
 */
#define START_BY_KEY        1

/* ---------------- 车上屏幕：逐飞 TFT180（1.8寸，SPI） ----------------
 * 引脚在库里，不改这里：libraries/zf_device/zf_device_tft180.h
 *   SCL=B13  SDA=B15  RES=B7  DC=D7  CS=D4  BL=D0 —— 硬件 SPI2，和本车不冲突。
 *
 * 方向（重要：库里的分辨率是按方向换的，屏竖着装就用 PORTAIT）
 *   TFT180_PORTAIT   = 128 宽 x 160 高 → 16 列 x 10 行  （本车默认：竖屏）
 *   TFT180_CROSSWISE = 160 宽 x 128 高 → 20 列 x 8 行   （屏横着装时改这个）
 * 方向宏只在 screen_init() 里、tft180_init() 之前设置才生效。
 * 没装屏就把 SCREEN_ENABLE 改 0（屏相关代码全变空操作，只留串口）。
 */
#define SCREEN_ENABLE       1
#define SCREEN_DIR          TFT180_PORTAIT

/* ---------------- 蜂鸣器（环岛进 / 出提示音 + 上电自检） ----------------
 * 【引脚】实车接在 A8（以前这里写的是 C13）。
 *
 * 【为什么 A8 不能用 PWM】
 *   A8 在逐飞库里唯一能当 PWM 的映射是 TIM1_PWM_MAP0_CH1_A8，
 *   而右电机是 TIM1_PWM_MAP3_CH1_E9 —— **同一个 TIM1、同一个 CH1**，
 *   而且 bsp_motor_init() 里 pwm_init 会执行 GPIO_FullRemap_TIM1：
 *     · 整重映射开着的时候 CH1 物理上只到 E9，A8 根本拿不到波形（不响）；
 *     · pwm_init 还会重写 TIM1 的 PSC/ARR，把电机频率改成 BEEP_FREQ，
 *       并且右轮会被灌进 50% 占空比（车会自己跑）。
 *   所以 A8 一律当普通 GPIO 用，见下面 BEEP_SOFT_TONE。
 *
 * 【两种驱动方式】
 *   · 无源蜂鸣器（2.7k 那种，只认方波）：BEEP_SOFT_TONE = 1
 *     软件方波：借一个空闲定时器当"半个周期的时基"，在它的中断里翻电平。
 *     **不要**再用"5ms 里连调 5 次"当 1ms 节拍 —— 那 5 次是背靠背执行的，
 *     实际翻转间隔等于 key_tick() 的执行时间（几十 us → 几十 kHz），蜂鸣器
 *     根本不动。症状就是：上电自检（真 1ms 延时）能响，跑起来进/出环不响。
 *   · 有源蜂鸣器（给电平就响）：BEEP_SOFT_TONE = 0，纯电平；
 *     低电平响就把 BEEP_ACTIVE_HIGH 改 0。
 *   · 没装蜂鸣器：BEEP_ENABLE = 0，整个模块变空操作。
 *
 * 时长靠听长短分辨：80ms（短）= 进环，180ms（长）= 出环。
 * 自检：上电"嘀—嘀"两声；串口发 t 再响 200ms，用来单独验证蜂鸣器。
 */
#define BEEP_ENABLE         1
#define BEEP_USE_PWM        0                       /* A8 不能走 PWM，见上面说明 */
#define BEEP_SOFT_TONE      1                       /* 1=GPIO 软件方波(无源) 0=纯电平(有源) */
#define BEEP_GPIO_PIN       A8                      /* 实车蜂鸣器接在 A8 */
#define BEEP_PWM_PIN        TIM8_PWM_MAP1_CH4_C13   /* 仅在换到别的 PWM 口时才用得到 */
#define BEEP_FREQ           2700                    /* 方波频率(Hz)：无源蜂鸣器谐振点 */
#define BEEP_TONE_PIT       TIM2_PIT                /* 软方波的时基定时器（TIM2 本车空着） */
#define BEEP_ACTIVE_HIGH    1                       /* 1=高电平响；模块低电平响就改 0 */
#define BEEP_BOOT_MS        70      /* 上电自检：响几声、每声多久(ms)；0=不自检 */
#define BEEP_MS             80      /* 进环：响多久(ms) */
#define BEEP_EXIT_MS        180     /* 出环：响多久(ms)，比进环长一点好分辨 */

#define UI_REFRESH_MS       200     /* 状态行刷新周期(ms)，越小越流畅也越占CPU */
#define UI_START_DELAY_MS   1000    /* 按启动后倒计时多久才真正给电(ms) */

/* ---------------- 屏幕调参：长按连发 ----------------
 * 一直按着 L/R/A/B：先等 UI_REPEAT_DELAY_MS 确认是"长按"，之后每
 * UI_REPEAT_MS 自动走一步，而且越按步长越大（1× → 2× → 4× → 8×）。
 * 目的：rloop(600~2500)、rmax 这种参数不用再点上百下。
 * 快速点一下不受影响（等不到 delay 就松手 → 还是原来的一步）。
 */
#define UI_REPEAT_DELAY_MS  400
#define UI_REPEAT_MS        70

#endif /* CONFIG_H */
