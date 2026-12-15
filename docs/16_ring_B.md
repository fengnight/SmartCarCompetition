# 方案 B 环岛控制交接

基于 13efabb。固件入口在 firmware/E04_pwm_demo/code。请使用本分支重新生成的 firmware/build_output/E04_pwm_demo.hex。旧 ELF、map 和 simulation/sim.exe 属于历史构建，调试前请重新编译。

## 数据流

camera.c 在 center_end_row < 45、平均误差绝对值 < 6 且有中心线时运行原 circle_process。视觉只给出方向证据、实际边线、跟踪点数和直道标志。app.c 在短临界区发布整帧快照。ring_ctrl.c 在 5 ms 中断计时，只有新帧能累计证据。旧 cmd_go_circle 不再驱动相位。control.c 的 ring_apply 修改控制输入，视觉原始误差仍可用于对照。turn_degree 仅为兼容标记，没有测量真实角度。

|相位|默认行为|
|---|---|
|0 待机|仅 AUTO 且使能 RUN 时接受证据|
|1 确认|至少两张同向新帧，首尾跨度至少 100 ms，中间反向或无证据取消|
|2 入环|400 ms 内按方向覆盖转向，默认幅值 0.75，受 steer_max 限制。结束前须连续两帧有对应边线且非直道，否则撤销|
|3 环内|左环取左边线加 6 px，右环取右边线减 6 px，交给原 PD。最少 1100 ms 后连续三张可跟踪帧内边线消失或直道成立则出环。额外等待最多 1500 ms|
|4 出环|恢复双侧搜线，限速保持 300 ms|
|5 冷却|普通循迹 800 ms 后重新允许识别|

入环至出环期间速度指令上限 0.32，非轮速反馈。环内有跟踪点时允许 UNKNOWN，零跟踪点仍计入丢线。连续无跟踪点或 lost 达 300 ms 禁用电机，图像超过 150 ms 未更新时输出归零，达到 500 ms 后锁存停机。环岛超时撤销专用控制并回到普通循迹，需冷却后看见无环岛证据的有效图像才能重新触发。总看门狗从确认开始，含冷却，默认上限 7000 ms。时间依赖 TIM6 中断正常运行。

## 参数和图传

Flash 记录版本 **v4**（`PS_VERSION=4`，容量 40 项）：能读校验通过的 **v2 / v3** 记录，缺的参数用编译默认值补上；
写回 v4 之后，旧固件（v2/v3 参数表）不认识，回退前请先把参数导出。ring_en 默认 1，设 0 可禁用环岛。rconf、rturn、rloop、rexit、rcool、rmax 单位 ms，roff 单位 px，rsteer 为入环转向幅值，rspeed 为速度上限。旧 cdelay 保留用于兼容存档，不再参与确认。rmax 最多 7000，设置时须给各阶段留足时间。

TELEM 保留原 56 字节前缀，增加 12 字节小端 BbbbII，依次为 ring_state、ring_side、ring_mode、ring_evid、ring_ms、ring_fault。左 -1，右 +1。ring_ms 是本相位耗时。上位机兼容旧帧。以 ring_state 为准，旧 circle 字段只用于兼容。

## 构建与验证（本分支实测）

| 项目 | 结果 |
|---|---|
| 固件编译 | 99 个源文件，**0 warning / 0 error**，FLASH 130,236 B（49.7%）、RAM 42,432 B（65.8%） |
| 烧录文件 | `firmware/build_output/E04_pwm_demo.hex`（本分支重新生成） |
| `tests/circle.cmd` | 通过：环岛状态机（左右方向、计时回绕、持续误触发、反向证据、断帧、缺出口、总超时、禁用）+ 直角弯单测 + 63 帧 LUT 回放 |
| 63 帧回放 | 处理 63 帧（失败 0），平均 \|cam_err\| 34.33 px，CSV 含 `corner_angle_rad` / `corner_phase` |

## 验证边界

运行 tests/circle.cmd 和 python tools/bt_monitor.py --selftest。可用 VCVARS 指定 vcvars64.bat。合成状态机测试覆盖左右方向、计时回绕、持续误触发、反向证据、断帧、缺出口、总超时与禁用。63 帧 LUT 回放只验证既有图片可处理，不代表环岛实测。未验证真实 Flash 迁移、蓝牙和实车。先架空确认停机，再低速检查左、右环各 10 次和直道 20 趟，记录误触发、超时和内圈边线位置。未重写圆拟合检测器，单行内边线与直道判断仍可能误判。
