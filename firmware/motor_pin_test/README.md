# 马达引脚 / 正反转 独立测试程序

这个小工程专门用来检查**两个电机的 PWM/DIR 引脚接得对不对、正反转能不能调**。
它完全独立，只用逐飞库 + 你原来的 `key.c/key.h`（原样复制，没有改动），
**不初始化摄像头、不跑视觉、不启动主控制中断**，也没有改动主程序
`E04_pwm_demo` 里的任何文件。

## 1. 用了哪些引脚

在 [code/test_config.h](code/test_config.h) 里：

| 电机 | PWM | DIR | 方向取反 |
|---|---|---|---|
| 左轮 | E9 (TIM1_CH1) | E11 | `TEST_MOTOR_L_DIR_INVERT` = 0 |
| 右轮 | **E14 (TIM1_CH4)** | **E13** | `TEST_MOTOR_R_DIR_INVERT` = 1 |

> 右轮实测：PWM/DIR 两根线和最初假设反了（现在 PWM=E14、DIR=E13），
> 而且方向也是反的，所以 `TEST_MOTOR_R_DIR_INVERT = 1`（逻辑正转时右轮 DIR 输出低电平）。
> 主程序 `E04_pwm_demo/code/config.h` 已同步为同样的引脚和取反设置。

- PWM 频率 17 kHz，占空比范围 0~10000；测试最高限速 5000（50%）。
- 屏幕：逐飞库 TFT180，引脚固定 B13/B15/B7/D7/D4/D0；默认竖屏 `TFT180_PORTAIT`。
- 按键：你原版 key.c 的 7 键（D8/B12/B14，**松手触发**）。
- 调试串口：UART3，115200，TX=B10，RX=B11。

## 2. 按键怎么用（按一下松手才会响应）

| 按键 | 作用 |
|---|---|
| **M** | 运行 / 停止（上电默认停止，必须按 M 才输出） |
| **U / D** | 选择测试对象：左轮 → 右轮 → 两轮 循环 |
| **L** | 反转（被选中的轮子） |
| **R** | 正转（被选中的轮子） |
| **A** | 减速（每次 -500，最低 1000） |
| **B** | 加速（每次 +500，最高 5000） |

屏幕每行含义（竖屏 16 字符 x 10 行）：

- `SEL LEFT  RUN`：当前选左轮、正在运行
- `L:FWD R:FWD`：左右轮当前方向设置
- `SPD 2500 (25%)`：当前速度档 / 占空比
- `OUT L:25% R:0%`：实际输出占空比
- `PIN E9/E11` / `PIN E14/E13`：当前选中对象的 PWM/DIR 引脚（两轮时显示 `E9+E14`）
- `DIRPIN L1 R1`：DIR 引脚当前实际电平（方便用表量/对照）
- `M:GO/STOP` / `U/D:SEL L/R:DIR` / `A/B:SPEED`：按键提示

每次按键，调试串口也会打印一行 `[TEST] ...` 当前状态。

## 3. 编译 & 烧录

### 方式 A：在 MounRiver Studio 里打开（推荐）

工程目录：`firmware/motor_pin_test/mrs`，工程名 `motor_pin_test`。

1. 打开 MounRiver Studio 2。
2. 导入已有工程（Import → Existing Projects），选 `firmware/motor_pin_test/mrs`；
   也可以直接双击打开 `firmware/motor_pin_test/mrs/motor_pin_test.wvproj`。
3. 选 `obj` 配置，点锤子图标编译。
4. 产物在 `firmware/motor_pin_test/mrs/obj/`：
   - `motor_pin_test.hex` —— 烧录用
   - `motor_pin_test.elf` / `.map` / `.lst`
5. 点 MRS 的下载按钮烧录（WCH-Link），或者用 WCHISPTool 载入上面的 hex，芯片选 **CH32V307**。

> 工程里的 `code`、`user_c` 和 `libraries` 都是相对路径链接，
> 移动 `motor_pin_test` 时要连同 `firmware/libraries` 一起保留相对位置。
> 改完引脚/方向代码，在 MRS 里重新编译即可更新 obj 下的 hex。

### 方式 B：命令行编译（不用开 MRS）

在 `VisionTrack` 根目录执行：

    py tools/build_motor_test.py

生成：

    firmware/motor_pin_test/build/motor_pin_test.hex

两种方式生成的 hex 都可以用 WCHISPTool 烧录（芯片选 **CH32V307**）。

## 4. 建议的测试步骤（先把车轮架空！）

> **V2 安全改动**：程序一进入 main 就先初始化电机（PWM=0、DIR=0），然后才做串口和屏幕初始化；
> 停止时 PWM 和 DIR 都拉低。屏幕第一行显示 `MOTOR TEST V2` 表示烧的是新固件。

1. 车轮离地、电池供电正常，上电后屏幕显示 `SEL LEFT  STOP`，两个轮子都不转。
2. 按 **M**：应该只有**左轮**按 `L:FWD` 正转，屏幕 `RUN`、`OUT L:25% R:0%`。
3. 按 **L**：左轮立刻反转（屏幕 `L:REV`，`DIRPIN` 的 L 位变成 0）；按 **R** 再正转。
4. 按 **D** 切到右轮（`SEL RIGHT`）：左轮停、右轮按正转；按 **L / R** 测右轮正反转。
5. 按 **D** 切到两轮（`SEL BOTH`）：两轮同时转，`L/R` 同时改两轮方向。
6. 按 **A / B** 改变速度，确认两轮都能调速；按 **M** 停止。

### 结果怎么判断 / 怎么改

- **某个命令下轮子不转**：先查该路 PWM（E9/E14）、DIR（E11/E13）接线和驱动板供电；
  再对照屏幕 `PIN` 行和 `DIRPIN` 行。
- **命令正转，轮子却反转**：把 [code/test_config.h](code/test_config.h) 里对应轮的
  `TEST_MOTOR_?_DIR_INVERT` 翻转（0↔1），重新编译烧录再看；同步把主程序
  `E04_pwm_demo/code/config.h` 的 `MOTOR_?_DIR_INVERT` 改成同样值。
- **命令左轮，动的却是右轮**：把 [code/test_config.h](code/test_config.h) 里左右两组的
  PWM/DIR 宏对调，重新编译验证；确认后同样改回主程序 `config.h`。
- 当前实测正确值：**左轮 `DIR_INVERT=0`、右轮 `DIR_INVERT=1`**（左轮 DIR 高=前进；右轮取反，DIR 低=前进）。

> 注意：这个程序只是用来测引脚和方向，不是最终行车程序。每次改完引脚/方向，
> 记得把结论同步到主程序 `config.h`，再编译主程序。

## 5. 文件清单

| 文件 | 说明 |
|---|---|
| `code/test_config.h` | 引脚、方向取反、速度上限、屏幕方向 —— 测试只看这个文件 |
| `code/test_motor.c/.h` | 测试专用电机驱动（PWM + DIR，逻辑同主程序 bsp_motor） |
| `code/key.c/.h` | **直接从 E04_pwm_demo 原样复制**，未修改 |
| `user/src/main.c` | 屏幕显示 + 按键逻辑 + 测试状态机 |
| `user/src/isr.c` | TIM6 1ms 调 key_tick()；USART3 调试串口中断 |
| `mrs/` | **MRS 工程文件**（.project/.cproject/.wvproj/.launch/.template），在 MRS 里打开这个目录或 `motor_pin_test.wvproj` |
| `../../tools/build_motor_test.py` | 独立编译脚本（只编本工程 + libraries） |

## 6. 如果上电后右轮还是一直全速转

先把电池断开，车轮架空，再按下面顺序排查：

1. **确认烧的是 V2 固件**：屏幕第一行必须是 `MOTOR TEST V2`。不是的话重新烧
   `mrs/obj/motor_pin_test.hex`（MRS 编译）或 `build/motor_pin_test.hex`（命令行编译）。
2. **量 E14（右 PWM）和 E13（右 DIR）对 GND 的电压**：屏幕显示 `SEL LEFT  STOP` 时，
   两个脚都应该是 0V 左右。
   - 如果 E14/E13 不是 0V：检查这两个脚是否被其他外设/接线占用，或者程序是否真的在运行
     （看屏幕和串口输出了吗）。
   - 如果 E14/E13 都是 0V、但右轮仍然一直转：问题在驱动板或电机接线，不在这个测试程序。
     请对照驱动板丝印/说明书确认它到底是 `PWM+DIR` 还是两路 `IN1/IN2` 接口；
     有些双输入 H 桥在 `DIR=1、PWM=0` 时不是“停”，而是全速反/正转。
3. **接电瞬间只转约 0.2~0.5 秒然后停**：这是上电时驱动板输入悬空造成的瞬时现象，
   V2 已把电机初始化提前到最前面；如果还明显，可以请人确认后在驱动板 PWM/DIR 输入
   对 GND 加 10k~100k 下拉电阻（不要自己随便加，先确认驱动板电路）。
4. **按 M 后动的是右轮而不是左轮**：说明左右电机线/驱动通道和引脚宏对不上，
   按第 4 节的方法交换 `test_config.h` 里左右两组的 PWM/DIR 宏。
5. 如果以上都确认过还是不对，把**驱动板型号/丝印、电机接线照片、屏幕显示和串口输出**发出来，
   才能判断是引脚表还是驱动逻辑的问题。

