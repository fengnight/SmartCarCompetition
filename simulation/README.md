# simulation —— 电脑仿真工程

## 快速开始

双击 `run_sim.bat`。或者：

```
sim.exe --mode all
```

## 目录

| 路径 | 说明 |
|---|---|
| `src/main.c` | 仿真主程序（track / vision 两种模式、命令行参数） |
| `src/control.c` | **和实车完全同一份**控制算法（输出左右轮速度 wheel_l/wheel_r） |
| `src/car_model.c` | 双电机差速运动模型：输入左右轮速度（0~1），输出位置/航向（仅仿真用） |
| `src/track.c` | 模拟赛道几何（仅仿真用） |
| `src/vision_port.c` | 仿真版视觉接口（负责准备图像） |
| `src/frame_loader.c` | 读取 .bin 图像帧 |
| `src/params.c` | 视觉阈值参数（与实车 code/params.c 一致） |
| `vision/camera.c` | 视觉算法主体（与实车 code/camera.c 完全一致） |
| `vision/Perspective.c` | 仿真版逆透视（精确指针表 + 可选 LUT） |
| `vision/ipm_lut.h` | 实车同款逆透视查表（由 tools/gen_ipm_lut.py 生成） |
| `vision/common_var.c/h` | 全局变量、共享结构、路段枚举 |
| `data/frames/*.bin` | 63 张测试图（188×120 灰度原始数据） |
| `data/png/*.png` | 同样的图，PNG 格式，方便直接看 |
| `build.bat` | 用 MSVC 重新编译（需要 VS2022） |
| `run_sim.bat` | 一键运行 |

## 重要：两份 control.c 必须一致

`simulation/src/control.c` 和 `firmware/E04_pwm_demo/code/control.c`
是同一份代码。调完参数记得两边同步（或者只改实车那份，再复制到仿真）。

差速强度在 `g_control_params.diff_gain`，仿真可临时用 `--diff 0.85` 覆盖。
