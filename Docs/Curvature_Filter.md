# 曲率滤波与偏航率内环（控制端）

更新：2026-11-29。适用：`release/0.0.0` 之后的控制端改动，契约
**SYNC-CONTRACT v1.1**（PKG-CURV-FILTER-v1.1）。图像端实现见对端文档。

本文只描述控制端实际代码；图像端内部整定（窗口、锚点、置信度、EMA）
不在本文范围。

## 1. 数据流

每 5 ms 一拍，`Track_Step()` 内部依次执行：

```text
κ_pp（TYPE=1 的 curvature 或 CRV 估计）
  → 硬限幅 ±15 /m                      κ_target
  → 变化率限幅 RATE·dt                 κ_shaped
  → 按档位选 τ 的一阶低通              κ_cmd
  → ω_ref = v·κ_cmd
  → ω_cmd = ω_ref + Kp·e + Ki·∫e       e = ω_ref − ω_gyro
  → drive(v, ω_cmd) → 左右轮 rpm
```

- 滤波在赛段判定之后、任何 `drive()` 之前推进；GAP / BYPASS / RED 期间
  照常运行，回到 TRACK 时状态连续。
- 首帧直通：`have_curve` 第一次置位时 `κ_shaped = κ_cmd = κ_pp`，避免从 0
  爬升造成发车甩头。
- 丢帧时保持最后目标，低通继续朝目标收敛，不会突然回零。

## 2. 默认参数

参数保存在 `MenuState.curve`，发车时由 `Track_SetCurveParams()` 拷进
`TrackState.curve`。默认值三处共用：`Track_Fsm.h`、菜单初始化、Flash
解码回退（`Track_CurveDefaults()` 为头文件 `static inline`）。

| 参数 | 默认 | 单位 | 菜单步进（单按/连发） |
|---|---|---|---|
| 直道 τ | 80 | ms | 5 / 20 |
| 中弯 τ | 40 | ms | 5 / 20 |
| 急弯 τ | 20 | ms | 5 / 20 |
| κ1（中弯阈值） | 0.50 | 1/m | 0.05 / 0.20 |
| κ2（急弯阈值） | 1.50 | 1/m | 0.05 / 0.20 |
| 变化率 | 30.0 | 1/(m·s) | 5.0 / 10.0 |
| 曲率限幅 | 15.0 | 1/m | 0.1 / 0.5 |
| 总角速度限幅 | 8.0 | rad/s | 0.1 / 0.5 |

- 曲率硬限幅：菜单可调 1.00..25.00 /m；关掉滤波时它仍然生效。
- 总角速度限幅：菜单可调 1.00..25.00 rad/s；关掉偏航率环时它仍然生效。
- 档位迟滞：普通 0.05 /m；`CurvatureEstimated`（单边补线）时 2× = 0.10 /m。
- 判档输入：`TrackCurvatureValid`（bit5）置位时用 `κ_track`，否则用
  `κ_shaped`；**不读 `κ_cmd`**，避免“档位 → τ → κ_cmd → 档位”的代数环。
- `κ_track` 只在 TYPE=1 v2 的 bit5 置位时使用；新帧未置位立即回退。

`30.0 /m/s` 是按验收指标选的：0→2 /m 阶跃 100 ms 到 92%，单帧 15 /m
尖峰（保持 40 ms）的 `κ_cmd` 峰值约 0.58 /m。

## 3. 偏航率内环

初值按 IMC 估算：K≈1、τ≈30 ms、延迟 L≈5 ms、λ=40 ms →

| 项目 | 值 |
|---|---|
| `TRACK_YAW_KP` | 0.7 |
| `TRACK_YAW_KI` | 22.0 1/s |
| 修正量限幅 | ±3 rad/s |
| 总指令限幅 | ±8 rad/s（菜单 `角速度限幅` 可调，旁路时也生效） |
| 低速旁路 | v < 0.2 m/s |

- 陀螺无效或低速：`ω_cmd = ω_ref`，积分清零。
- 抗饱和：修正量饱和且误差同向推动时冻结积分。
- 只改差速：平均速度仍由 `drive(v, …)` 的 `v` 决定。

**注意：以上只是台架初值。** 提示词 C5 要求的开环辨识和实车整定
（符号/量纲、K/τ/L 辨识、阶跃验收、工况矩阵）尚未在实车完成，烧录前
必须按 C5 的 11 步复核并回写常数。

## 曲率失效兜底

- 正常巡线段连续 200 ms 没有实测有效曲率（丢帧、曲率无效、只有单边估计）后，
  `last_curve` 按 20 /(m·s) 向 0 衰减，同时速度乘 0.90。GAP/BYPASS 段不衰减。
- 首帧没有参考值，仍按原行为直接采纳；起步防甩头还需要软起步/首帧确认。
- 参数集中在 `Track_Fsm.h`：`TRACK_CURVE_LOST_DECAY_MS` / `_INV_M_S` /
  `_SPEED_FACTOR`。

## 4. 协议改动

### 4.1 TYPE=1（Pi → F407）

帧长仍 32 B、载荷仍 16 B、CRC 覆盖不变；`version=2`：

| 偏移 | 字段 | 说明 |
|---|---|---|
| 0 | validMask | v2 允许 0..63；bit5 = `TrackCurvatureValid` |
| 14 | trackCurvature | i16，0.001/m，左/CCW 正；v1 此处必须为 0 |

- 控制端同时接受 v1 和 v2：v1 只允许 bit0..4，偏移 14 必须为 0；
- v2 的 `trackCurvature` 必须在 ±20000 内；bit5 未置位时观测里按 0 处理；
- `CurvatureEstimated` 仍要求同时置 `CurvatureValid`。

### 4.2 STATUS（F407 → Pi）

`version=2`，整帧 38 B、载荷 28 B，新增：

| 偏移 | 字段 | 说明 |
|---|---|---|
| 34 | speed_mmps | i16 BE，车体实测线速度，mm/s，前进为正 |
| 36 | CRC16 | 覆盖偏移 2..35 |

`speed_mmps` 由左右轮**滤波后实测 rpm** 平均换算，不用菜单目标速度：

```text
v_mps = 0.5·(speed[0] + speed[1]) · (2πR / 60)
speed_mmps = round(v_mps · 1000)
```

周期仍 100 ms；状态/会话/flags 变化可提前发送，最小间隔 20 ms。

## 5. Flash 记录 v3

`CarParams` 含 `TrackCurveParams`（8×uint16）和两个开关，记录版本 3、`count=10`：

```text
w[0]  magic 0x50494431
w[1]  version = 3
w[2]  sequence
w[3]  count = 10
w[4..9]  左右轮 Kp/Ki/Kd
w[10] tau0 | tau1<<16
w[11] tau2 | kappa1<<16
w[12] kappa2 | rate<<16
w[13] flags | curveLimit<<8 | omegaLimit<<16
w[14] CRC32（覆盖 w[0..13]）
w[15] commit 0x434F4D54
```

`w[13]` 的打包：

- bit0 = 曲率滤波开关，bit1 = 偏航率外环开关，bit2..7 保留 0；
- byte1/byte2 = 曲率限幅、角速度限幅，单位 0.1（15.0 /m → 150，8.0 rad/s → 80）；
- byte3 保留 0。

兼容与一致性：

- 解码同时接受 v1（`count=6`）、v2（`count=9`）和 v3；v1/v2 缺失的开关和
  限幅回退默认值（开关=开、15 /m、8 rad/s）；
- `valid()` / `CarParams_Equal()` 覆盖限幅和两个开关；
- 保存路径 `poll_params()` 用 `menu.curve` 与 `menu.curve_enable` 覆盖
  `CarParams_Capture()`；偏航率开关从 `Car_Core` 抓取；
- 上电加载后若参数应用成功，`menu.curve` 与 `menu.curve_enable` 恢复，
  `CarParams_Apply()` 同时恢复偏航率开关并置 `yaw_configured=1`；
- 偏航率 Kp/Ki 仍不落 Flash，上电恢复为编译默认值；本上电已在线整定过
  增益时保留 RAM 值。

## 6. 菜单

顶层菜单为 比赛控制 / 传感器监控 / 闭环 / 曲率滤波。“曲率滤波”10 项：滤波开关 /
直道时间常数 / 中弯时间常数 / 急弯时间常数 / 中弯阈值 κ1 / 急弯阈值 κ2 /
曲率变化率 / 曲率限幅 / 角速度限幅 / 保存参数到Flash。
“闭环”下为左轮速度环 / 右轮速度环 / 偏航率外环三个子页。

- 滤波开关：关闭时直接使用硬限幅后的 `last_curve`，变化率和三档低通都不生效；
  默认开启，发车时拷进 `TrackState.curve_enable`；开关状态随保存页写入
  Flash，重启自动恢复；
- 曲率限幅 / 角速度限幅：0.1 步进，范围 1.00..25.00；发车时由
  `Track_SetCurveParams()` 拷进 `TrackState.curve`，同时参与滤波和旁路路径；
- 编辑沿用 PID 页：UP/DOWN 改候选值，OK 生效，BACK 放弃；只在停车时可改
  （与 PID 一致，运行中应用会被拒绝）；
- 闭环页增益步进：Kp 单按 0.10、长按 0.50；Ki/Kd 单按 0.01、长按 0.10；
- κ1 的上限受 κ2 约束、κ2 的下限受 κ1 约束，非法组合按 OK 给出“参数非法”；
- 保存页与 PID 共用 `MENU_SAVE_PARAMS`，一次写入速度环 PID + 曲率参数 +
  两个限幅 + 滤波/偏航率开关；
- 偏航率 Kp/Ki 仍只写 RAM，重启回编译默认；开关随保存页持久化；
- 列表区固定 7 行（行 1–7）；组内项超过 7 个时按选中项滚动，
  曲率页第 8/9/10 项（曲率限幅/角速度限幅/保存）因此仍可见；
- 首页布局：第 1–4 行顶层组，第 5 行闭环提示，第 6 行
  “摄像头 + 香橙派”合并显示，第 7 行蓝牙。

## 7. 遥测

新增 A7 诊断帧，生产 2 Hz（100 × 5 ms），25 B。蓝牙 9600 下
A5+A6+A7≈890 B/s，留有余量；台架调参时把蓝牙改到 115200，
并把 `TELEMETRY_DIAG_TICKS` 临时改成 2（100 Hz）：

```text
A7 | κ_target | κ_shaped | κ_cmd | κ_track | κ_pp
   | gear:u8 | ω_ref | ω_gyro | ω_cmd | v_mmps | speed_mmps | L | XOR
```

κ 与 ω 为 int16、放大 1000；v/speed_mmps 为 mm/s。`L` 是图像端预瞄距离，
控制端不可见，固定 0 占位。原有 A5（100 Hz）/A6（20 Hz）帧不变。

### 7.1 蓝牙命令 9：在线整定

负载 7 B：

```text
[0] 子命令：0=写 Kp/Ki/使能；1=开关 A8 数据流；2=偏航率台架
[1] 子命令 0：bit0=使能；子命令 1：1=开、0=关；子命令 2：1=进台架、0=退出
[2..3] 子命令 0：Kp ×100；子命令 2：速度 rpm（u16 BE，0..900）
[4..5] 子命令 0：Ki ×100；子命令 2：曲率（i16 BE，0.001/m，±15000）
[6] 保留 0
```

- 命令 9 是 `CAR_MOTION_RACE` 期间**唯一允许**的蓝牙命令；只改偏航率增益和
  遥测流，不写轮速目标，仍受全部运动保护约束。
- 增益范围：Kp 0..20、Ki 0..500；越界返回 result=2。
- `yaw_configured=0` 时巡线使用 `Track_Fsm.h` 的编译默认值；命令 9 写入后，
  `Platform_Main` 每拍把 `Car_Core.yaw_*` 拷进 `TrackState`，行驶中立即生效。

### 7.2 A8 偏航率调参帧

数据流开启时，A8 以 **66.7 Hz**（3 × 5 ms）独占遥测，A5/A6/A7 暂停；
9 B × 66.7 ≈ 600 B/s，9600 蓝牙可承受：

```text
A8 | ω_ref i16 | ω_gyro i16 | ω_cmd i16 | status:u8 | XOR
```

单位 mrad/s。status 位：bit0 环启用、bit1 陀螺有效、bit2 指令饱和、
bit3 修正饱和、bit4 比赛、bit5 RUN、bit6 正常巡线段、bit7 有故障记录。

数据流有 **3 s 租约**，网页约 1 Hz 续租；网页异常退出或断链后租约到期，
固件自动恢复 A5/A6/A7，避免轮速遥测被永久压制。若把蓝牙改到 115200，
可把 `TELEMETRY_YAW_TICKS` 从 3 改为 2，得到 100 Hz（900 B/s）。

### 7.3 网页调试台

`Tools/car_console.html` 右侧新增「偏航率外环调试」卡片：

- Kp/Ki 数字框 + 滑块、启用/旁路、“写入偏航率增益”、“开环辨识（Kp=Ki=0）”；
- “偏航率数据流 66 Hz”开关；开启后轮速/位置显示冻结，方向键与使能被禁用；
- 实时曲线 ω_ref（蓝）/ ω_gyro（绿）/ ω_cmd（橙）、5 s 平均 |e|、状态位；
- “导出偏航率 CSV”输出 `time_s,omega_ref,omega_gyro,omega_cmd,error,status`；
- **台架曲率注入**：速度 0..400 rpm + 曲率 ±15 /m 两个滑块，启用后 20 Hz
  下发命令 9 子命令 2。固件用 `Track_BenchStep` 把滑块 κ 直接当作
  `κ_cmd`，经同一套 `yaw_rate_tick` + `drive()` 闭环，`ω_ref = v·κ`。
  只允许手动 RUN，比赛模式拒绝；首次进入要求双轮 <10 rpm；1 s 租约，
  网页断链后自动停车。台架期间方向键/ARM 被禁用，A8 提供三条曲线反馈。

## 8. 验证状态

主机测试（clang `-Wall -Wextra -Werror`）已通过：

- `test_car_race`：首帧直通、0→2 阶跃、15 /m 单帧尖峰、丢帧保持、
  档位迟滞（含单边补线 2×）、偏航率环符号/限幅/抗饱和/失效回退/低速旁路，
  以及原有两圈、断路、绕障、红障、完赛回归；
- `test_car_vision`：TYPE=1 v1/v2 解析、bit5、STATUS v2 黄金向量
  （含 speed_mmps 正负值）；
- `test_car_menu`：5 组环形导航、曲率页编辑/取消/应用/保存入口、首页新布局；
- `test_car_params`：v2 往返、v1 兼容、掉电截断与扇区轮换；
- `test_car_core`：命令 9 增益/使能/数据流、RACE 期间只放行命令 9、越界拒绝；
- `test_car_console.cjs`：命令 9 黄金帧、A8 解析与面板更新、A7 跳过不破坏
  A5、越界增益不发送。

未完成：

- 实车烧录与赛道验收（含 C5 的 11 步整定）；
- 未执行 UV4 整工程构建（本机没有 UV4.exe）；已用 AC5 `armcc --c99`
  逐文件编译全部改动模块和 `Drv_Lcd.c`，无错误、无警告，并用 host clang
  跑完所有主机测试；
- 图像端切 v2 的联调（按契约由图像端后切）。
