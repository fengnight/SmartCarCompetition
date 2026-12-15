# 15 `feat/szh-circle-exit` 分支评估与最终方案

> 评估对象：GitHub `fengnight/SmartCarCompetition` 分支 `feat/szh-circle-exit`（commit `13efabbf`，2026-12-15 15:40，比 `szh`(`93b8bc6`) 领先 1 个提交，未合并）
> 对照文档：`docs/14_环岛代码评估与方案.md`
> 验证方式：拉取该 commit 源码 → MSVC 编译分支自带单测 → 另写探针复现状态机（本机 VS2022，`C:\visual studio\community`）
> 结论：**分支把"环岛检测→打角"的线接通了，能编译、单测能过；但没有任何超时/看门狗，实测误触发会永久锁死在 TURN_IN 并以 ±0.22 常打角，比不改更危险。检测门限一行未动，实车大概率仍然不触发。**

---

## 0. 结论（先看这个）

| 问题 | 回答 |
|---|---|
| 能编译吗 | 能。固件侧只需新增 `circle_drive.h`（头文件），无构建脚本改动 |
| 单测能过吗 | 能，`tests/circle.c` 在 MSVC 下 0 错、断言全过（`TEST_EXIT=0`）；但只覆盖理想路径 |
| 实车能用吗 | **不能**。① 检测门限未改，与 docs/14 实测"LUT 路径 0 帧触发"一致；② 误触发后状态机没有出口（实测 600 帧 = 12.6s 不退出） |
| 能不能直接合 | 不建议。合了会把"原本无害的误触发"升级成"永久常打角 + 降速" |
| 最大价值 | 最好的**接线骨架**：`circle_bias` 注入、`LANE_CIRCLE` 生效、`turn_degree` 不可达 bug 修复，可在方案 B/C 复用 |

---

## 1. 分支到底改了什么

单个提交，净代码约 80 行（另加重编译的 .hex）：

| 文件 | 改动 | 作用 |
|---|---|---|
| `firmware/.../circle_drive.h` | 新增 37 行 | `circle_step()`：每帧推进环岛相位，输出前馈转向量 |
| `firmware/.../camera.c` | +21 / -9 | 接入 `circle_step`、加 `circle_drive_enabled()` 门控、修 `turn_degree`、强制 `LANE_CIRCLE` |
| `firmware/.../app.c` | +4 | 把 `circle_feedforward` 灌进 `in.circle_bias`；提供 `circle_drive_enabled()` |
| `firmware/.../control.c/.h` | 各 +1 | `if (lane_status == LANE_CIRCLE) u += circle_bias;` |
| `simulation/**` | 镜像改动 | 仿真同步 |
| `tests/circle.c` + `circle.cmd` | 新增 53 行 | 单测 + 一键编译脚本 |

### 1.1 新的状态推进方式（关键）

原五值握手（`CMD_SET/WAITING/EXECUTING/NONE`）被 `circle_step()` 重新驱动：

```text
检测确认(未改) → WAIT_MID(未改, 等弧线消失 11 帧)
  └─ TURN_IN + CMD_SET
       └─ 下一帧 circle_step: SET→WAITING, 输出 ±0.22 前馈
            └─ 连续 4 帧"弯道证据"(lane=左/右转 或 side*cam_err>=8) → EXECUTING
                 └─ camera.c 下一帧: TURN_IN→CIRCLE_OUT
                      └─ 连续 3 帧(tracked==2 && end_row<31 && LONG_STRAIGHT && |cam_err|<=10) → CMD_NONE
                           └─ camera.c: OUT→COOLDOWN(200 帧) → NONE
```

### 1.2 顺带修掉的真 bug

- `turn_degree` 原先用 `possible_circle_type`（提交帧恒为 NONE，分支不可达）→ 改用 `m7_0_data.circle_type`，方向现在能锁存（但 `turn_degree` 仍无人读，仅遥测意义）。
- `circle_drive_enabled()==0` 时每帧复位 `cmd/status/type`，等价于未使能就清状态，缓解"上一轮误触发带到下一轮"。
- `LANE_CIRCLE` 第一次真正被赋值 → `control.c` 的 `speed_turn` 死分支变活。
- `check_lost_lane()` 的无意义 if/else 合并为一句。

---

## 2. 与 docs/14 的逐项对照

| docs/14 条目 | 分支状态 | 说明 |
|---|---|---|
| P0-1 握手死锁 | 换了一种死法 | 五值握手被重新驱动，但 TURN_IN 只有 "EXECUTING→OUT" 一个出口，无看门狗 |
| P0-2 `turn_degree` 不可达 | 已修 | 改用 `circle_type` |
| P0-3 `LANE_CIRCLE` 从未赋值 | 已修 | 三相位内 `tracked>0` 时强制置位 |
| P0-4 单帧即确认 | 未动 | SUSPECTED 里比较的还是上一帧冻结的 `possible_circle_type`，仍是 1 帧确认、2 帧否决 |
| P1-1 触发门限绑死旧车 | 未动 | `center_end_row<31 && |avr_err|<2` 原样保留 |
| P1-2 检测器脆弱 | 未动 | `circle_process` 一字未改 |
| P1-3 环内搜线覆盖不可达 | 部分复活 | TURN_IN+WAITING 的单侧搜线现在会执行（约 4 帧），OUT 出口搜线也会执行；但"跟内圈走"仍没有，`cam_err` 定义没改 |
| P1-4 帧数当时间 | 未动 | 冷却仍 200 帧（47.5fps ≈ 4.2s，注释写 2s） |
| P2 状态不复位 | 部分修 | 靠"未使能就复位"绕开，没有 ARM 显式复位 |
| P2 环内丢线未抑制 | 未动 | `usable` 依赖粘滞的 `lost_lane_flag`，一旦置位就等不到弯道证据 |
| P2 遥测缺口 | 未动 | 仍只报 `circle_status` 一个字节 |
| §5.1 划界（视觉只做传感器） | 相反 | 状态推进仍在视觉层（`circle_drive.h`），控制层只加一个偏置 |
| §5.3 控制侧 `ring_ctrl.c` + 看门狗 | 缺失 | 无 `ring_max_ms`、无相位超时、无 `ring_fault` |
| §5.4 十个新参数 | 缺失 | 全硬编码（0.22 / 0.08 / 4 帧 / 3 帧 / 200 帧） |
| §5.5 检测重写（圆拟合） | 未做 | 仍是五列 LIS 判据 |

**一句话**：分支约等于 docs/14 的 B 方案只做了"接口"一小块，且把状态机放在文档明确反对的位置（视觉侧），同时丢掉了"任何相位 7s 必回 IDLE"。

---

## 3. 实测证据

### 3.1 编译 + 自带单测

`tests/circle.c` 用分支 `control.c` + `common_var.c` 编译，0 错、断言全过。
注意：`tests/circle.cmd` 把 VCVARS 硬编码成 `Visual Studio\18\Community`，本机实际是 `C:\visual studio\community`（VS2022），照原样双击会找不到编译器。

### 3.2 死锁探针（分支自带测试没覆盖）

```text
case1 frame   0 cmd=2 bias=-0.22      // 直道误触发后进入 TURN_IN
case1 frame 599 cmd=2 bias=-0.22
case1 after 600 frames: status=3 cmd=2  (CMD_EXECUTING=3, CMD_NONE=0)
case2 lost for 600 frames: cmd=2 bias=0.00
case3 after 4 frames with err: cmd=3 bias=-0.22
case4 out frame1 bias=0.00 cmd=3
```

- **case1**：直道上 `lane=LONG_STRAIGHT`、`cam_err=0` 时 `turning` 永远为假，`bend` 到不了 4，`cmd` 永远停在 `CMD_WAITING`，而 `circle_step` **每帧都返回 -0.22**。600 帧 = 12.6 秒常打角，且 camera.c 一直把 `lane_status` 强制成 `LANE_CIRCLE`（降速）。这正是 docs/14 要消灭的"永久卡死"，现在还带上了转向。
- **case2**：环内丢线（`lost_lane_flag` 粘滞）时输出 0，`cmd` 同样永远不推进。
- **case3/4**：只有"很快出现强弯道证据"或"出环即长直道"两个理想路径能走通。

### 3.3 出环的隐含条件

`circle_step()` 判出口要求同一帧同时满足 `tracked==2 && end_row<31 && lane==LANE_LONG_STRAIGHT && |cam_err|<=10`。环岛出口通常靠近弯道/十字，LONG_STRAIGHT 不一定出现 → 会一直停在 `CIRCLE_OUT` 输出 ±0.08，同样需要看门狗兜底。

---

## 4. 四个最终方案

> 工作量按 1 人、已有 docs/12 的 lost 修复为前提估算。

### 方案 A｜止血合并（2-3 小时，"能用但不指望它进环"）

只合并分支 + 三处安全补丁，目标是**把"永久打角"变成"最多绕一小段"**：

1. `circle_drive.h`：`circle_progress_t` 加 `uint32_t t0_ms`；进入 TURN_IN/OUT 时记录 `app_get_ms()`，超过 `RING_MAX_MS`（7000）→ `cmd=CMD_NONE` 并 `return 0`。
2. `camera.c:1552` 的 TURN_IN 分支补 `else if (cmd_go_circle == CMD_NONE) circle_status = CIRCLE_NONE;`（**当前没有任何出口**）。
3. `control.c`：`circle_bias` 仅当 `cmd_go_circle == CMD_EXECUTING` 时叠加，避免"等着也是常打角"。

- 结果：误触发最坏 = 降速直行 7s 后自恢复；检测仍大概率无效。
- 适用：距比赛 < 1.5 天，只想消除分支引入的新风险。
- 验收：探针 case1 在 7000ms 内回到 `CIRCLE_NONE` 且 bias 归零。

### 方案 B｜分支骨架 + 控制侧状态机（1.5-2 天）★推荐

= docs/14 的 B 方案，用分支的接口行做底：

1. 保留分支的 `circle_bias` / `LANE_CIRCLE` / `control.c` 注入（这部分是对的）。
2. **状态推进搬到控制侧**（`ring_ctrl.c`，5ms）：`R_IDLE/CONFIRM/TURN_IN/LOOP/EXIT/COOLDOWN`，全部 `app_get_ms()` 计时，每相位 + 总看门狗 7s。
3. 视觉只发布证据：把 `circle_process()` 的返回值 + `circle_type` 冻结成 `ring_evid/ring_side`，删掉 SUSPECTED/WAIT_MID/TURN_IN 的推进逻辑。
4. 确认窗口：连续同向 >= 100ms 才 CONFIRM；门限放宽到 `center_end_row<45`、`|avr_err|<6`，且要求连续 2 帧。
5. `ring_mode != NONE` 时：强制 `LANE_CIRCLE`、清 `lost_lane_flag`、单侧搜线（复用 `camera.c:1373-1402`，门限换成 `ring_mode`）。
6. 参数表加 `ring_en/ring_*_ms/ring_steer/ring_speed/ring_offset_px`；遥测加 `ring_state/ring_side/ring_fault`。
7. 删掉五值握手（`cmd_go_circle` 只留兼容）。

- 验收：台架 + 空地各 10 次左/右环；直道 20 趟 0 误触发；任何序列 7s 内回 IDLE。
- 风险：检测器仍可能漏；需实车标 `ring_turn_ms/ring_loop_ms/ring_steer`。

### 方案 C｜B + 检测器重写（3-4 天）

= docs/14 的 C 方案：单侧缺失行段 + 内圈边缘圆拟合（Kasa）+ 残差/半径门限；先采 raw（左右各 10 次 + 直道 500 帧）再动阈值。

- 验收：直道误报 <= 1/500 帧；环岛开口 150ms 内确认 >= 9/10；方向 100% 正确。
- 适用：距比赛 >= 3 天且环岛是主要扣分项。

### 方案 D｜放弃环岛（0.5 小时）

不合并分支，关掉环岛（`circle_drive_enabled()` 恒 0 或 `ring_en=0`），把时间投给 lost/十字。

- 代价：每圈 -30s，但绝不因半成品把车带出界。

### 方案对比

| 方案 | 工作量 | 误触发后果 | 真能进环吗 | 建议 |
|---|---|---|---|---|
| 原样合并 | 5 分钟 | **永久 ±0.22 打角 + 降速** | 基本不能 | 禁止 |
| A 止血合并 | 2-3 h | 7s 自恢复 | 基本不能 | 时间极紧时 |
| **B 分支+控制侧** | **1.5-2 d** | 可控（看门狗+冷却） | 有机会 | ★ 推荐 |
| C 检测重写 | 3-4 d | 低 | 可重复 | 时间够就上 |
| D 放弃 | 0.5 h | 无 | 否 | 兜底 |

---

## 5. 建议

1. **不要直接把 `feat/szh-circle-exit` 合进 szh/main**：它把"无害的误触发"升级成"常打角"，这是本次评估最重要的发现。
2. 3 天内要比赛：走**方案 B**。分支里的 `circle_bias`、`LANE_CIRCLE`、`turn_degree` 修复直接保留，其余按 docs/14 §5.3-5.5 补。
3. 只有 1 天：走**方案 A**，先补"无出口"，再考虑放宽门限（`center_end_row<45` + 连续 2 帧），宁可误触发被看门狗兜住。
4. 无论哪个方案，先修 docs/12 的 `lost_lane_flag` 粘滞——分支的 `usable` 直接依赖它。

---

## 附录：评估命令

```bash
# 分支源码（本机 git schannel 取凭证失败，改用 raw 抓取）
https://raw.githubusercontent.com/fengnight/SmartCarCompetition/13efabbf/<path>
# 分支单测
cl /nologo /utf-8 /I. tests/circle.c firmware/E04_pwm_demo/code/control.c firmware/E04_pwm_demo/code/common_var.c
# 死锁探针：直接驱动 circle_step()，输出见 §3.2
```
