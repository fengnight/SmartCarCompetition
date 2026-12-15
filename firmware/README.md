# firmware —— 实车工程（CH32V307 + 逐飞库）

## 这是什么

一个**完整可编译**的 MounRiver 工程，基于逐飞 SeekFree CH32V307 开源库，
加了视觉循迹的全部代码：

- 摄像头：MT9V03X 总钻风（DVP，188×120）
- 视觉：4BB7 视觉算法移植版（算法逻辑未改，逆透视改成查表以省内存）
- 控制：PD 转向 + 速度决策 + 丢线保护（与仿真同一份代码）
- 执行器：双电机（左 PWM=E9 / DIR=E11，右 PWM=E14 / DIR=E13；右轮方向取反），**差速转向（无舵机）**

## 目录

```
firmware/
├── E04_pwm_demo/
│   ├── mrs/               MounRiver 工程文件（从这里导入）
│   ├── code/              全部应用代码
│   │   ├── config.h       引脚/方向/安全参数（改线只看这里）
│   │   ├── dbg.c          调试控制台（串口命令/CSV/逐飞助手）
│   │   ├── control.c/h    转向与速度控制（要调参看这里）
│   │   ├── params.c       视觉阈值
│   │   ├── camera.c/h     视觉算法主体（4BB7 移植）
│   │   ├── Perspective.c/h 逆透视（实车查表版）
│   │   ├── ipm_lut.h      离线生成的逆透视表（Flash 15KB）
│   │   ├── common_var.c/h 全局结构与路段枚举
│   │   ├── vision_port.c  视觉初始化/每帧接口
│   │   ├── app.c/h        主循环 + 5ms 控制中断
│   │   ├── bsp_motor.c    电机驱动：左 E9/E11、右 E14/E13（PWM/DIR）
│   │   └── bsp_camera.c   摄像头初始化
│   └── user/
│       ├── src/main.c     程序入口
│       └── src/isr.c      中断（DVP/UART5/USART3/TIM6）
└── libraries/             逐飞 CH32V307 开源库（不要改）
```

## 和原始 4BB7 工程的差异

| 项目 | 4BB7 原版 | 本工程（CH32V307） |
|---|---|---|
| 芯片 | Infineon CYT4BB7（双核 M7） | CH32V307VCT6（RISC-V 120MHz） |
| 图像 | 188×120 灰度 | 同 |
| 逆透视 | 90KB 指针表 | 15KB 查表 + 插值（精度约 1 像素） |
| binary_image 大数组 | 22.5KB | 删除（算法只用它当临时变量） |
| 双核共享结构 | 固定地址 + __no_init | 普通全局变量 |
| 视觉算法 | — | **同一份代码，逻辑未改** |

## 引脚（新驱动板：PWM 调速 + DIR 换向）

| 功能 | 引脚 |
|---|---|
| 摄像头 DVP | PA9 PA10 PC8 PC9 PC11 PB6 PB8 PB9 |
| PCLK/VSYNC/HERF | PA6 / PA5 / PA4 |
| 摄像头串口 UART5 | C12(TX) / D2(RX) |
| 左电机 PWM / DIR | E9 / E11 |
| 右电机 PWM / DIR | E14 / E13（方向取反，DIR_INVERT=1） |
| 舵机 | **无（差速驱动）** |
| 调试串口 UART3 | B10(TX) / B11(RX) |

> 右轮实测 PWM/DIR 两根线对调过（PWM=E14、DIR=E13），且方向也是反的，
> `config.h` 已设 `MOTOR_R_DIR_INVERT=1`（逻辑正转时右轮 DIR 输出低电平）。

改引脚：电机看 `code/config.h`；摄像头/调试串口在 `libraries` 对应头文件。完整引脚表见 `docs/07_引脚表.md`。

## 编译烧录

见 `docs/05_烧录与调试.md`。

## 注意

- 本工程已用 MounRiver Studio 2 自带的 RISC-V GCC 8.2.0 实际编译通过
  （0 warning / 0 error，FLASH 105,432 B，RAM 41,896 B），
  编译产物在 `build_output/`：
  - `E04_pwm_demo.hex` —— 可直接烧录
  - `E04_pwm_demo.elf` / `.map` —— 带符号和内存分布，调试用
- 如果你自己编译时报错，先按 `docs/05_烧录与调试.md` 的“常见编译错误”排查。
- 首次上车务必先 `HW_TEST_MODE=1` 做硬件自检。
