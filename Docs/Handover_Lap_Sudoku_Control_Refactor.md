# 交接文档：斑马线计圈、数独第二圈、控制结构整理

> 本文件用于分阶段施工。每个阶段只允许做一个语义变更；行为不变的重构与行为变更的功能必须分开提交。
> 行号可能随代码漂移，施工时以符号名搜索为准。

---

## 0. 执行原则（先读）

1. **不破坏原功能**：每个阶段保留旧路径或开关；没有验收通过前，不删除旧逻辑。
2. **一次只改一个语义**：不要把“协议升级、计圈、数独、控制重构、调参”混在一个提交里。
3. **行为不变的重构**（S13、S14）只搬代码/改名，不改数学；用同一份回放数据对比 `v_cmd / omega_cmd / turn_pwm`。
4. **行为变更的功能**（S4、S5、S8 等）必须先用物理量验收，再关掉旧路径。
5. **不确定就问**：第 9 节列出的开放问题，不要自行猜测。
6. **控制安全优先**：任何阶段都不能让视觉消息直接启动电机、写 PWM、绕过停车/故障逻辑。

---

## 1. 代码地图与现状

### 1.1 控制端（STM32 / `CODE/`）

| 文件 | 关键符号 | 作用 |
|---|---|---|
| `Platform_Main.c` | `Car_PIT_Handler`、`track_tick`、`vision_status_tick`、`copy_tiles`、`finish_tick`、`poll_menu` | 5 ms 控制节拍、视觉解析入口、STATUS 发送、数独收尾 |
| `Track_Fsm.c/h` | `Track_Step`、`gyro_turn_pwm`、`make_drive`、`Track_Start`、`Track_SetNavParams` | 赛段状态机、导航/速度规划、陀螺角速度环 |
| `Task_Fsm.c` | `Car_TickDt`、`sync_avg_pid`、`Car_RaceDirect`、`Car_SetPid` | 平均速度 PI、差速混控、PID 设置 |
| `Pid.c/h` | `Car_PidInc_*` | 速度环 PI + 前馈 |
| `Menu_Task.c/h` | `MENU_LEFT_PID`、`MENU_RIGHT_PID`、`NAV_ITEM_*`、`s_menu_nodes`、`s_nav_specs` | 菜单、左右轮 PID、导航参数 |
| `Pid_Storage.c/h` | `CarParams.gain[2][3]`、保存/加载 | Flash 参数兼容 |
| `Proto_Vision.c/h` | `CarVision_Feed`、`accept`、`CarVision_GetObservation`、`CarVision_GetTile` | 图像帧解析、道路观测、数独块 |
| `Proto_VisionStatus.c/h` | `VisionStatus_Encode`、`VISION_STATUS_FLAG_*` | F407→Pi STATUS 编码 |
| `Sudoku.c` | `Sudoku_SolveDetailed` | 4 块 3×3 拼 6×6 求解 |
| `Test s/` | `test_car_vision.c`、`test_car_sudoku.c`、`test_car_menu.c` | 控制端回归 |

### 1.2 图像端（`vision_inspection/vision/`）

| 文件 | 关键符号 | 作用 |
|---|---|---|
| `main.cpp` | 主循环、`sendTrack`、`sendTile`、`sendCameraStatus`、`tileReader` | 取帧、握手、发 TYPE=1/2/3、数独识别 |
| `vision_link.hpp` | `kVersion`、`Element`、`ValidMask`、`encodeTrack`、`encodeTile`、`decodeStatus` | 协议编码/解码 |
| `vision_serial.hpp` | `Handshake`、`SerialSender`、`maySendBusiness` | 自动握手、串口读写 |
| `img_handle.hpp` | `img_handle`、`mapCurvature`、障碍/斑马线/环岛逻辑 | 视觉主链 |
| `curvature_observation.hpp` | `mapCurvature` | 曲率有效位/单边估计 |
| `zebra_detector.hpp` | `detectFrame`、`Stabilizer` | 斑马线检测/确认 |
| `obstacle_detector.hpp` | `detect`、`Stabilizer` | 三色障碍检测/稳定 |
| `sudoku_reader.hpp`、`sudoku.hpp` | `TileReader`、`detectTags`、`locateTile` | Tag 定位、网格、数字识别、确认 |
| `ring_geometry.hpp`、`ring_state.hpp` | `detectRingIsland`、`buildIslandAwareRingGuide`、`RingStateMachine` | 环岛几何/状态机 |
| `track_config.hpp` | `kLookahead`、`kMetersPerPixel`、`kWheelBaseMeters`、`kRoadHalfWidth` | 标定常量 |

### 1.3 当前关键事实与坑（施工前必须知道）

1. **图像端不计算、也不发送横向/航向误差**：`vision_link.hpp` 定义了 `LateralValid/HeadingValid`，但全工程没有任何地方置位；`lateralMm/headingMrad` 从未赋值。控制端的位姿融合和 Stanley 分支因此不可达；纯 Stanley 若被菜单打开，会以 `omega=0` 直行。
2. **图像端固定 `kVersion=1`，从未发送 bit5 赛道曲率**：控制端 `VISION_TRACK_CURVATURE_VALID` 与 `ff_gain` 分支不可达。
3. **斑马线当前发送 `element=7`（FinishCandidate），不是 9**；控制端把 7/9 都当斑马线。新方案控制端不再接收斑马线候选。
4. **TYPE=2 目前受 200 ms 时效限制**：`Proto_Vision.c` 的 `accept()` 在进入 TYPE=2 分支前统一检查 `age > VIS_MAX_AGE_MS`；文档却说数独块不受 200 ms 限制。周期重发必须先修这个问题。
5. **`TileReader` 的 `reported` 机制决定同一格值只发一次**，且没有在新会话时 `reset()`；会话重绑后已锁存块不会重发。
6. **`obstacle_task` 的 event/ack 机未接线上**：`main.cpp` 从未填 `obstacleTaskInputProvided / lap / obstacleAck`，终端打印 `task=NOT_CONNECTED`。当前是 F407 自主决策，不需要它。
7. **视觉启动告警“不开曲率不能发车”已过时**：`Menu_Task.h` 的 `MENU_LAUNCH_REQUIRE_ROAD` 默认 0；发车只要求握手 BOUND，不要求曲率。
8. **控制环是解耦并行结构**：横向路径/航向外环 → 陀螺角速度内环 → `turn_pwm`；纵向平均速度 PI → `pwm_base`；混控 `output = pwm_base ± turn`。串行不是环岛内切的主要解法。
9. **环岛内切的代码级嫌疑**：`calculateRingInPursuit` 的 `curvature = max(pursuit, arc)`、`extraLookahead` 只加大曲率、RUNNING 可能回退到内侧边线、`kRoadHalfWidth` 固定 96 px、环内 lookahead 上限 145 px。
10. **帧率下降不是单点 bug**：主循环串行，相机线程只保留最新帧；数独 ArUco 最多 3 趟、4 块矫正/网格/36 格，色块 `fastConfirm` 会强制连续帧检测，诊断/存图/TCP 也占主循环。

---

## 2. 不可破坏的约束（Must Not Break）

### 2.1 控制安全
- 5 ms PIT 节拍、`dt` 越界故障、超速/堵转/方向保护、停车/故障时零输出。
- 视觉消息只能提供观测/事件，不能启动电机、写 PWM、绕过 `CAR_STOP`。
- HELLO 只允许在 `STOP` 且 `!finish_pending` 时绑定。
- 保留 `TRACK_SEGMENT_FAULT` 的现有触发条件，不因新功能放松。

### 2.2 协议
- Pi→F407：`A5 5A` 帧头、大端、CRC16-CCITT-FALSE（0x1021/0xFFFF，覆盖 VERSION 到 PAYLOAD 末尾）。
- F407→Pi：`5A A5` 帧头、大端、同样 CRC。
- `SEQ` 语义：Pi→F407 为业务共享序号；F407→Pi 为 STATUS 自身序号。不能混用。
- TYPE=1 的 200 ms 时效保留；TYPE=2 的数独块按第 5 节单独处理。
- 未知 TYPE/长度错误不能让旧固件进入不可恢复状态；新 TYPE 必须两端同步升级或用版本协商灰度。

### 2.3 Flash / 菜单
- `CarParams` 字段布局、Flash 版本、保存/加载必须兼容；不能因为菜单合并导致旧参数错位。
- 菜单索引/节点数量改动要单独测试，防止保存参数写到错轮。

### 2.4 测试
- 每个阶段至少跑：协议单测、控制端 host 测试、视觉离线回放（如可用）、金标准回放对比。
- 行为不变阶段必须给出 `v_cmd / omega_cmd / turn_pwm` 的 before/after 对比。

---

## 3. 目标行为

### 3.1 圈数语义（车起步在斑马线后方）

```
起步（斑马线后）
  ├─ 第 1 次车体完全越过斑马线 -> LAP1_START，lap=1
  ├─ 跑完第 1 圈
  ├─ 第 2 次完全越过 -> LAP2_START，lap=2，lap2_start_m=当前里程
  ├─ 红障/数独从 lap>=2 开始使能
  ├─ 跑完第 2 圈
  ├─ 第 3 次完全越过 + 距 lap2_start_m >= 0.9*TRACK_LAP_M -> FINISH_CANDIDATE
  └─ F407 里程确认 -> FINISHED；识别不到则里程兜底
```

### 3.2 斑马线
- 图像端只做“完全超过”计圈，发 `LAP_EVENT`。
- **控制端不再接收斑马线候选，不因斑马线减速/停车**；斑马线只影响圈数/终点。
- “完全超过”= 车尾越过斑马线远边：`s - s_last >= d_far + d_rear + margin`。

### 3.3 红障/数独
- 红障、数独只在 `lap>=2` 使能；第一圈不上报红障、不跑数独。
- 控制端保留 `lap>=2` 红障判断做双保险。

### 3.4 数独
- 第二圈才识别、发送 TYPE=2。
- 已确认块周期重发，直到 F407 `tile_mask` 确认或达到上限。
- 数独 Tag 可见时发区域距离信号；F407 在 `lap>=2` 时提前降速，不刹停。

### 3.5 控制结构整理
- 菜单左右轮 PID 合并为一套。
- 复合导航只保留 Stanley 转向律；速度规划、元素限速、赛段 FSM、执行器外提。
- “航向锁”改名为“航向角外环（角速度环外环）”，并与 Stanley 内部的 `k_psi` 区分。

---

## 4. 协议

### 4.1 图像端 → F407

#### 公共帧头（14 字节）

| 偏移 | 字段 | 意义 |
|---|---|---|
| 0..1 | `A5 5A` | 方向帧头 |
| 2 | `VERSION` | 1（当前）；加 bit5 后用 2 |
| 3 | `TYPE` | 0/1/2/3/4/5 |
| 4..5 | `LEN` | 负载长度（大端） |
| 6..7 | `SEQ` | 业务共享序号；TYPE=1/2/4/5 共用；HELLO/STATUS=0 |
| 8..11 | `SESSION` | 本轮视觉会话，非零 |
| 12..13 | `AGE_MS` | 采集到发送的处理年龄，0..200 |
| 14.. | `PAYLOAD` | 各类型负载 |
| 末尾 2B | `CRC16` | 覆盖 VERSION 到 PAYLOAD 末尾 |

#### TYPE=0 HELLO
- `LEN=0, SEQ=0, AGE=0`。
- 只在 F407 `STOP + ALLOW_HELLO + !FINISH_PENDING` 且未绑定时发；每 300 ms 重试。

#### TYPE=1 TRACK（LEN=16）
| 负载偏移 | 字段 | 意义 |
|---|---|---|
| 0..1 | `valid_mask` | bit0 横向、bit1 航向、bit2 曲率、bit3 距离、bit4 单边估计、bit5 赛道曲率（v2） |
| 2..3 | `confidence` | 0..1000 |
| 4..5 | `lateral_mm` | 横向，左正 |
| 6..7 | `heading_mrad` | 航向，逆时针正 |
| 8..9 | `curvature_milli` | 0.001/m，左正 |
| 10 | `element` | 见 4.4 |
| 11 | `tag_id` | 0..7 或 255 |
| 12..13 | `distance_mm` | 元素距离，仅 bit3 有效 |
| 14..15 | `reserved` / `track_curvature_milli` | v1 必须 0；v2 为赛道曲率 |

发送：已绑定后每个处理帧都发；`valid_mask=0` 也发；年龄 >200 ms 不发。

#### TYPE=2 SUDOKU_TILE（LEN=10）
| 负载偏移 | 字段 | 意义 |
|---|---|---|
| 0 | `tile_index` | 0=左上、1=右上、2=左下、3=右下 |
| 1..9 | `cells[9]` | 行排列，0 空白，1..6 数字 |

发送：`lap>=2`、新确认、周期重发；详见 S6/S7。

#### TYPE=3 CAMERA_STATUS（LEN=1）
- 1=近 1 秒有画面，0=相机打开/读帧失败。
- 每 250 ms 发。

#### TYPE=4 LAP_EVENT（新增，LEN=6）
| 偏移 | 字段 | 意义 |
|---|---|---|
| 0 | `event` | 1=LAP1_START，2=LAP2_START，3=FINISH_CANDIDATE |
| 1 | `lap` | 1 / 2 / 2 |
| 2..3 | `crossing_id` | 物理过线序号 1/2/3，用于 3 帧重发去重 |
| 4..5 | `far_dist_mm` | 最后一次可靠远边距离（物理量） |

发送：车体完全超过时连续 3 帧同 `crossing_id`；`SEQ` 正常递增。

#### TYPE=5 SUDOKU_ZONE（新增，LEN=6）
| 偏移 | 字段 | 意义 |
|---|---|---|
| 0 | `tag_id` | 0..7 或 255 |
| 1 | `flags` | bit0 可见、bit1 第二圈使能、bit2 已确认 |
| 2..3 | `distance_mm` | Tag 前向距离 |
| 4..5 | `confidence` | 0..1000，启发式分数 |

发送：`lap>=2` 且任意 Tag 可见时，每帧或每 100 ms 发；Tag 消失停止。
替代：不新增 TYPE=5 时，用 TYPE=1 `element=8 + tag_id + distance_mm`。

### 4.2 F407 → 图像端 STATUS

#### v2 当前（38 字节）
| 偏移 | 字段 | 意义 |
|---|---|---|
| 0..1 | `5A A5` | 方向帧头 |
| 2 | `VERSION=2` | |
| 3 | `TYPE=0x01` | |
| 4..5 | `LEN=28` | 负载长度 |
| 6..7 | `SEQ` | 每次发送递增 |
| 8 | `state` | 0 STOP、1 RUN、2 FAULT |
| 9 | `fault` | 故障码 |
| 10 | `flags` | 见 4.3 |
| 11 | `reject` | 0..8 |
| 12..15 | `bound_session` | |
| 16..19 | `accepted` | |
| 20..23 | `rejected` | |
| 24..27 | `bad` | |
| 28..29 | `obs_age_ms` | 0xFFFF=无观测 |
| 30..33 | `uptime_ms` | |
| 34..35 | `speed_mmps` | 实测车体速度 |
| 36..37 | `CRC16` | 覆盖 2..35 |

发送：100 ms 周期；state/flags/session 变化立即发；两次发送最小间隔 20 ms。

#### v3 追加（46 字节）
| 偏移 | 字段 | 意义 |
|---|---|---|
| 36 | `lap` | 当前圈：0/1/2/3 |
| 37 | `tile_mask` | bit0..3 已收数独块 |
| 38..41 | `odom_mm` | 编码器累计前进距离 |
| 42..43 | `event_ack` | 最近接受的 `crossing_id` |
| 44..45 | `CRC16` | 覆盖 2..43 |

`LEN=36`，`VERSION=3`；图像端 `decodeStatus` 同时接受 v1(36B)/v2(38B)/v3(46B)。

### 4.3 标志的物理意义（必须遵守）

#### STATUS flags
| 标志 | 物理意义 | 置位条件 | 不能代表 |
|---|---|---|---|
| `ALLOW_HELLO` | 车静止且收尾结束，允许绑定新视觉会话 | `STOP && !finish_pending` | 不是“视觉可随便发数据” |
| `SESSION_VALID` | 已绑定某个视觉会话 | HELLO 绑定成功 | 不是“链路在线/相机正常” |
| `FINISH_PENDING` | 车已完赛停稳，进入数独收尾 | `Track_Phase=FINISHED` | 不是“看到斑马线” |
| `UART_FAULT` | UART4 接收 FIFO/溢出/错误 | FIFO 溢出或 UART 错误 | 不是“香橙派没连上/相机坏” |
| `OBS_FRESH` | 200 ms 内有新鲜 TYPE=1 | `GetObservation` 成功 | 不是“识别到元素/道路” |
| `AUTONOMOUS` | 比赛自主控制中 | `CAR_MOTION_RACE` | 不是“视觉已启用” |
| `LINK_ALIVE` | 1.5 s 内有任意 CRC 正确帧 | 任意合法帧 | 不是“相机在出图” |

#### TYPE=1 valid_mask
| 位 | 物理意义 | 不能代表 |
|---|---|---|
| bit0 | 横向误差是实测/几何换算的物理距离 | 不是“有帧” |
| bit1 | 航向误差是实测/几何换算的物理夹角 | 不是“曲率有效” |
| bit2 | 曲率是双边实测/标定换算 | 不是“有预瞄点” |
| bit3 | 距离是逆透视/几何换算的物理距离 | 不是“元素存在” |
| bit4 | 曲率来自单边补线估计 | 不是“实测曲率” |
| bit5 | 赛道局部曲率（不是预瞄纯跟踪曲率） | 不是 bit2 的替代 |

#### v3 字段
| 字段 | 物理意义 | 不能代表 |
|---|---|---|
| `lap` | 由物理完全过线事件确定的当前圈 | 不是计时/里程估算 |
| `odom_mm` | 编码器累计前进距离 | 不是 GPS/路径弧长 |
| `tile_mask` | 对应象限数独块已收到并校验 | 不是“图像看到该块” |
| `event_ack` | F407 已接受该 `crossing_id` | 不是“车已过线” |

### 4.4 element 码
| 码 | 物理意义 | 发送条件 | 不能代表 |
|---|---|---|---|
| 0 | 本帧无元素/事件 | 默认 | 不是“视觉离线” |
| 1 | 物理环岛 | 环岛可信（当前不发） | — |
| 2 | 物理十字 | 十字可信（当前不发） | — |
| 3 | 物理断路/蓝底中断 | 近场蓝底、白路不足 | 不是“丢线” |
| 4 | 物理绿色路障 | 稳定、在赛道内 | 不是“绿灯” |
| 5 | 物理黄色路障 | 稳定、在赛道内 | 不是“黄灯” |
| 6 | 物理红色路障 | 稳定、在赛道内、`lap>=2` | 不是“红灯” |
| 7 | 斑马线可见 | 多帧确认 | **不是“车体完全超过”**；新方案不再发送 |
| 8 | 数独 Tag/板可见 | 任一 Tag0..7 可见 | 不是“数独块已确认” |
| 9 | 车体完全越过斑马线 | 远边+车尾+里程满足 | **不是“斑马线可见”**；仅最小兼容方案 |

**禁止多义**：7≠过线事件；`tag_id`≠圈数；`FINISH_PENDING`≠斑马线；`OBS_FRESH`≠道路；`SESSION_VALID`≠链路；`LINK_ALIVE`≠相机；`tile_mask`≠可见；`odom_mm`≠路径弧长。

---

## 5. 分阶段实施

> 每个阶段单独分支/提交；验收通过后再进入下一阶段。S10/S11 可与主链并行；S12~S15 是结构整理，建议在主链稳定后做。

### S0 基线仪表（不改逻辑）
- **目标**：采集基线。
- **改动**：只加日志/CSV：`lap`、`speed_mmps`、`odom`、斑马线 near/far、`selectedSide`、`ringState`、`arc/pursuit`、`sudoku_ms`、`tile_mask`。
- **禁止**：任何控制/视觉行为变化。
- **验收**：行为与现在一致；能复现一圈数据。
- **回退**：关日志。

### S1 协议骨架（双向兼容）
- **目标**：先让两端能解析新字段，但不改变行为。
- **改动**：定义 TYPE=4/5；STATUS v3 字段；图像端 `decodeStatus` 接受 v1/v2/v3；默认仍发 v2。
- **验收**：v2 链路不受影响；v3 解码单测通过；`reject` 不增加。
- **回退**：切回 v2。

### S2 图像端接收轮速、圈数、里程
- **目标**：图像端拿到 F407 的 `speed_mmps/lap/odom_mm`。
- **改动**：保存并显示/记录，不参与门控。
- **验收**：图像端显示与 F407 一致。
- **回退**：只读，无行为影响。

### S3 斑马线“完全超过”状态机（仅图像端，dry-run）
- **目标**：先验证计圈几何，不发送、不影响控制。
- **改动**：
  - 增加斑马线远边距离、车尾距离、带宽标定；
  - 用 `odom_mm` 或速度积分判断 `s - s_last >= d_far + d_rear + margin`；
  - 状态机输出 `LAP1_START / LAP2_START / FINISH_CANDIDATE`，先打印/CSV。
- **禁止**：不发 TYPE=4；不改控制端。
- **验收**：用卷尺量车尾到斑马线远边，事件误差 ≤5 cm；第一次=第1圈开始、第二次=第2圈开始；同一斑马线不重复；起跑线偏移可配。
- **回退**：纯 dry-run。

### S4 LAP_EVENT 上线 + 控制端接圈 + 删除斑马线候选/减速/停车
- **目标**：斑马线只影响圈数，不影响速度。
- **改动**：
  - 图像端发 TYPE=4，3 帧同 `crossing_id`；
  - F407 解析，设置 `lap=1/lap=2`、`lap2_start_m`；
  - **删除/禁用控制端 `element=7/9` 的斑马线候选、减速、停车逻辑**；
  - 保留里程 `TRACK_LAP_M` 兜底。
- **禁止**：不要在控制端保留“斑马线候选触发动作”；不要把 FINISH_CANDIDATE 直接当 FINISHED。
- **验收**：
  - 第 1 次过线 lap=1，第 2 次 lap=2；
  - 斑马线不再改变目标速度、不再停车；
  - 事件丢失时里程兜底能跑完；
  - 不重复计圈。
- **回退**：开关切回旧斑马线处理；停发 TYPE=4。

### S5 红障/数独第二圈门控
- **目标**：第一圈不触发红障/数独。
- **改动**：
  - 图像端只有 `lap>=2` 才上报 Red、才跑数独/发 TYPE=2；
  - 控制端保留 `lap>=2` 红障判断。
- **验收**：第一圈红障不上报、数独不识别；第二圈正常使能；第一圈 CPU 明显下降。
- **回退**：门控开关关闭。

### S6 数独时效与锁存修正
- **目标**：让“锁存块”真正能重发。
- **改动**：
  - TYPE=2 不再受 200 ms 时效限制（`VIS_TILE_MAX_AGE_MS` 或免检）；
  - 新会话 HELLO 绑定时调用 `TileReader::reset()`，清空锁存/重发状态。
- **验收**：锁存块 200 ms 后仍能被 F407 接受；会话重绑后不会因 `reported=true` 不再发送。
- **回退**：恢复旧时效；只影响数独。

### S7 数独周期重发 + tile_mask 停止
- **目标**：丢帧可补，4/4 块齐全。
- **改动**：
  - 已确认块每 500 ms 重发，直到 STATUS `tile_mask` 确认或达到最大次数；
  - `SEQ` 正常递增；
  - F407 覆盖同块，不产生副作用。
- **验收**：人为丢一帧后能补回；4 块齐全率提高；收到全部块后停止重发。
- **回退**：关闭重发。

### S8 数独区域预降速
- **目标**：F407 在数独区提前降速，不刹停。
- **改动**：
  - 图像端在 Tag 可见时发 TYPE=5 或 element=8 + 距离；
  - F407 在 `lap>=2` 收到后进入 `sudoku_active`：限速 0.25~0.35 m/s、减速 3~5 m/s²、保持 0.8~1.2 m/3~6 s；
  - 与 GAP/BYPASS/RED 冲突时，赛段优先。
- **验收**：降速起点误差 ≤15 cm；通过后恢复；不因数独停车。
- **回退**：关闭区域信号，仅保留 TYPE=2。

### S9 第二圈终点判定
- **目标**：按“识别 + 里程”结束第二圈。
- **改动**：
  - 第 3 次完全过线 `FINISH_CANDIDATE` + `distance-lap2_start_m >= 0.9*TRACK_LAP_M` → FINISHED；
  - 识别不到时 `>= TRACK_LAP_M + margin` 里程兜底。
- **验收**：不提前、不漏终点；`finish_pending` 正常锁停并进入数独收尾。
- **回退**：纯里程终点。

### S10 帧率分环节与降载（可与主链并行）
- **目标**：数独/色块出现时帧率可控。
- **改动**：
  - 按 `processing_ms / sudoku_ms / capture_ms` 分环节记录；
  - 第一圈不跑数独；
  - 逐项验证 `--sudoku-every`、ArUco 救援条件、`--obstacle-every`、关闭 `--output/--show`。
- **验收**：第一圈帧率恢复基线；第二圈 `obs_age` 不长期 >200 ms。
- **回退**：逐项开关恢复。

### S11 环岛内切（独立支线，按小步调）
1. **S11a 仪表**：记录 RUNNING 的 `selectedSide`、`arc`、`pursuit`、`lookahead`、`omega_cmd/omega_ref`。
2. **S11b 限制 arc 前馈**：`curvature = max(pursuit, arc)` → 有限补足/一致性加权；`kArcExtraMax` 约 0.3~0.5 1/m。
3. **S11c 缩小环内 `extraLookahead`**：IN/RUNNING 的 20/25/40/45 降到 0~15。
4. **S11d 优先外桥/圆岛中线**：RUNNING 少回退内侧边线；标定环道 `halfWidth` 或实测车道宽。
5. **S11e 环内独立预瞄**：`L_ring = clamp(0.35~0.5 * R_center_px, 90, 130)`。
6. **S11f 限速/估计保持**：加 `v_grip = sqrt(ay_max/|κ|)` 或环岛限速；限制 `ringEstimated` 保持时间。
- **验收**：环内横向误差减小、不擦岛；若变外线，回调一档。
- **禁止**：不要用串行环修内切；并行解耦保持不变。

### S12 菜单左右轮 PID 合并
- **目标**：一套轮速 PID，左右共用。
- **改动**：
  - 菜单：左/右轮两组 → “轮速环（左右统一）”一组（Kp/Ki/Kd/保存）；
  - 按 OK 同时写两轮，或新增 `Car_SetPidBoth`；
  - `sync_avg_pid` 自动同步；
  - Flash 保留 `gain[2][3]` 布局，保存相同值；加载旧参数若左右不同，取平均/保留左轮并提示；
  - 更新菜单索引、`group_from_item`、`is_pid_group`。
- **验收**：两轮实际增益相同；平均环增益正确；Flash 保存/加载正确；手动模式两轮同增益。
- **风险**：原来用左右不同 PID 补偿电机差异的会被抹掉；上线前记录旧增益。
- **回退**：保留旧菜单枚举/参数加载路径，开关恢复。

### S13 复合导航分层重构（行为不变）
- **目标**：复合导航只负责转向律，速度/元素/执行器外提。
- **留在复合导航**：横向项、航向项、合成角误差、曲率前馈、`omega_cmd`、Stanley 参数。
- **移到外面**：
  - `v_grip / v_omega / err_slow / speed_ramp` → `SpeedPlanner`；
  - 斑马线/数独/红障/黄障限速 → `SpeedPlanner` 外部输入；
  - GAP/BYPASS/RED/FINISHED → 编排层；
  - `make_drive`、陀螺角速度内环、混控 → `Actuator`；
  - 位姿融合 → 上游观测层；
  - 遥测/曲率丢失 fallback → 编排层。
- **禁止**：同一提交不只搬代码不改数学；不要在重构里调参。
- **验收**：同一份回放数据，重构前后 `v_cmd/omega_cmd/turn_pwm` 浮点误差内一致；复合导航代码中搜不到 `VISION_ELEMENT_*`、`zebra_active`、`red_approach`、`speed_ramp`。
- **回退**：保留旧函数/开关。

### S14 航向角外环命名（行为不变）
- **确认**：当前“航向锁”是角速度环的外环：输入航向角误差，输出附加期望角速度；内环是 `gyro_turn_pwm` 陀螺角速度环。
- **改名建议**：
  - `TRACK_HEADING_LOCK_ENABLE` → `TRACK_YAW_ANGLE_OUTER_ENABLE`；
  - `heading_kp_x100` → `yaw_angle_outer_kp_x100`（保持 Flash 字段顺序）；
  - `heading_err` → `yaw_angle_outer_err`；
  - 菜单“回退航向锁 Kp” → “航向角外环 Kp（角速度环外环）”；
  - `k_psi` 标注为“Stanley 合成增益（复合导航内部）”。
- **禁止**：只改名/注释，不改数学；结构体字段若改名，保留 Flash 偏移兼容。
- **验收**：金标准回放行为一致；菜单/排错卡/注释能看出外环/内环关系。
- **回退**：保留旧名字别名。

### S15 横向/航向姿态 + 赛道曲率 + Stanley（最后）
- **目标**：补全 Stanley 输入和可对比的 Stanley 路径。
- **改动**：
  - 图像端从选中中线计算 `e_y/e_ψ`，发 bit0/bit1；
  - 发 bit5 赛道曲率，TYPE=1 升 v2；
  - 控制端 Stanley 分支灰度开启，保留纯跟踪 fallback；
  - 菜单/编译开关可回退。
- **禁止**：bit0/bit1 没上线前，不要打开纯 Stanley（会直行）。
- **验收**：横向/航向与卷尺/角度实测一致；Stanley 与纯跟踪对比横向误差、内切量、圈速；无回归再默认开启。
- **回退**：切回纯跟踪。

---

## 6. 关键算法与数值

### 6.1 车体完全超过
```
d_far  = 最后一次可靠测到的斑马线远边距离（mm）
d_rear = 车辆参考点到车尾最外沿（mm，现场标定）
margin = 50~100 mm
s      = odom_mm（优先）或 speed_mmps 积分
当 s_now - s_last_seen >= d_far + d_rear + margin => 完全超过
```
- 远边不可测时：`d_far = nearDistanceMm + kZebraBandDepthMm`。
- 第 2 次/第 3 次事件需满足距上次圈起点 `>= 0.9*TRACK_LAP_M`，过滤其它斑马线。
- 起跑线偏移用 `start_line_offset_m` 兜底。

### 6.2 数独
- 区域信号：Tag 可见 → 距离 → F407 限速 0.25~0.35 m/s，保持 0.8~1.2 m 或 3~6 s。
- 块：连续 2 帧一致才确认；TYPE=2 重发 500 ms；`tile_mask` 全 1 停止。
- 数独格值：0 空白，1..6 数字；未知格整块不发。

### 6.3 环岛内切
- 先修目标：限制 `max(pursuit, arc)`、缩小 `extraLookahead`、优先外桥/实测车道宽、环内独立预瞄。
- 再修执行：`v_grip`/环岛限速、限制 `ringEstimated` 保持。
- 不要用串行环修内切；并行解耦不变。

### 6.4 控制环
```
横向：路径/航向外环 -> omega_ref -> 陀螺角速度内环 -> turn_pwm
纵向：平均速度 PI -> pwm_base
混控：output[0]=pwm_base-turn, output[1]=pwm_base+turn
```
- 航向角外环 = `heading_err` → `omega_target += kp*err`，是角速度环的外环，不是 Stanley 内部项。
- Stanley `k_psi` 是复合导航内部的合成增益，不要和航向外环的 `yaw_angle_outer_kp` 混用。

---

## 7. 测试与验收矩阵

| 类别 | 内容 | 通过标准 |
|---|---|---|
| 协议单测 | Pi→F407 编解码、F407→Pi v1/v2/v3、CRC、SEQ/会话 | 黄金向量通过；v2 兼容 |
| 计圈单测 | 合成里程/速度/斑马线序列 | 事件距离误差 ≤5 cm；不重复；起跑线偏移正确 |
| 数独单测 | 确认、锁存、重发、会话重置、`tile_mask` | 丢帧可补；4/4；会话切换清空 |
| 控制金标准 | S13/S14 前后 `v_cmd/omega_cmd/turn_pwm` | 浮点误差内一致 |
| 菜单/Flash | 合并后保存/加载、菜单索引 | 不越界；两轮同增益；旧参数可读 |
| HIL | Pi+F407 实车 | 第1圈无红障/数独；第2圈使能；斑马线不减速/停车；数独区降速 |
| 环岛回放 | 环岛录像/实车 | 横向误差减小、不擦岛；`selectedSide/arc/pursuit` 可解释 |
| 帧率 | `processing_ms/sudoku_ms/capture_ms` | 第一圈恢复基线；第二圈 `obs_age` 不长期 >200 ms |

---

## 8. 灰度与回退

1. 每个新功能用编译宏或运行时开关包住；默认保持旧行为。
2. TYPE=4/5 与 STATUS v3 用版本协商：旧 F407 只走 element=9/8 兼容路径（如需要）。
3. 行为变更阶段先 dry-run，再上线；上线后保留旧路径至少一个阶段。
4. 每个阶段单独分支/提交，提交信息写清“阶段编号 + 行为是否变化”。
5. 回退顺序与上线相反；协议升级回退时注意旧固件不能解析新 TYPE，必须两端一起回退。

---

## 9. 开放问题（施工前必须确认）

1. 第 2 圈结束是否一定会有第 3 次过线？终点斑马线是否与起跑线同一处？
2. 起步时斑马线是否在相机可见范围内？`start_line_offset_m` 实测值。
3. 车尾参考距离 `d_rear`、斑马线带宽 `kZebraBandDepthMm` 实测值。
4. 是否接受新增 TYPE=4/5 + STATUS v3，还是先用 element=9/8 最小方案？
5. 数独块是否允许修改 TYPE=2 的 200 ms 时效？
6. 左右轮 PID 合并后，是否接受手动模式两轮同增益？若电机差异大，是否需要保留隐藏的机械/软件微调？
7. 环道实际半宽 `halfWidth`、圆岛半径标定值；是否允许环内使用独立 `L_ring`。
8. 是否要保留“显式横向回中线”（bit0/bit1 + Stanley 横向项）作为后续目标，还是继续纯跟踪隐式回线。

---

## 10. 施工检查清单（每个阶段）

- [ ] 先读本阶段涉及的文件和现有测试，不假设行号。
- [ ] 本阶段只改一个语义；行为不变/行为变更标注清楚。
- [ ] 保留旧路径/开关；默认行为不变。
- [ ] 跑协议单测、控制 host 测试、视觉离线回放。
- [ ] 行为不变阶段给出 before/after 金标准对比。
- [ ] 行为变更阶段给出物理验收数据（卷尺/里程/帧率/横向误差）。
- [ ] 更新文档/注释；协议字段写清物理意义。
- [ ] 提交信息包含阶段编号、验收结果、回退方法。
- [ ] 不确定的开放问题先停下询问，不自行猜测。
