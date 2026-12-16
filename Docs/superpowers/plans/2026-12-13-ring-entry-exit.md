# 智能车左右环岛稳定进出实施计划

> 交接给执行 AI。按复选框顺序推进，每步保留复现实验和结果。支持 Superpowers 的执行端可用 `superpowers:executing-plans`。本文件是待实施方案，尚未跑过下述环岛验收。

**目标**　在指定车速范围内，左右环均能封住近端开口，在远端开口转入，绕内岛沿正确方向一周，从指定出口接回主路。短时缺线保留轨迹，证据过期后受控停车。

**架构**　复用现有五阶段状态机和双边补线。F407 提供带时间的实测运动，香橙派用它移动历史边线和判断进度。先用闭环仿真优化少量参数，失败原因仍集中在视觉漏检时才训练关键点模型。

**技术栈**　Orange Pi Zero 3、OpenCV/C++17、STM32F407/C99、Keil、Python PVC 仿真。车是差速驱动，12 V 只说明电压等级。

**需求依据**　本文第 1、4、6 节给出轨迹和验收约定，可脱离聊天使用。现有接口见 `Docs/Vision_Interface.md` 和 `Docs/Vision_Race_Startup.md`，冲突时先用收发两端源码和黄金帧核实。

**第一轮交付**　先完成第 1 节对照组，再分别做两组单因素试验。A 组通过离线接口注入按板端模型生成的航向增量，保留原出口筛选。B 组维持原航向估算，仅在已锁定且切向对齐的出口放行近零曲率。用同一批种子比较基线、A、B、A+B。输出首个失败帧及每项修复的收益，再决定串口升级和各项优化的优先级。不要第一轮同时改协议、识别、控制器和 PID。

## 执行边界

- 本机仓库 `D:\smart_car`，核对时分支 `feat/ring-no-cut-step2`，HEAD `5a10b46`。**以接手时的本地工作区为基线**。已有未提交的断路、十字、环岛、MPC 和底盘修改。记录 `git status --short --branch`、`git diff HEAD`、涉及文件哈希及编译参数。不要重置、清理、覆盖已有修改或仅从 HEAD 构建对照组。
- 先做离线验证。保留两圈菜单参数、急停、通信超时、断路、十字、避障、斑马线和数独行为。不要靠增大 PID、全局减速、放宽所有曲率上限或永久保持上一帧转向通过验收。不代用户刷板、启动车辆或推送仓库。
- 视觉内部曲率右正，环岛侧别左 −1、右 +1。F407 航向、角速度、串口曲率左正。曲率只在 `mapCurvature` 转一次符号。鸟瞰半路宽 96 px，比例 0.45/192 m/px。所有新增阈值都是首轮候选值，需按实车数据验收。

## 五个优先排查项

| 已核实的代码行为 | 可能的后果 | 验证任务 |
|---|---|---|
| `Track_Step` 在陀螺有效时按 85% 陀螺和 15% 轮差融合航向。STATUS v4 未回传航向，视觉有速度时可按上次指令推角 | 车头没转够，视觉却提前认为到了出口 | 2、3 |
| `ring_state.hpp` 的 `rememberedMouth` 被忽略，`IN` 中实测但不满足弯道条件会清零，纯缺测容许一帧 | 入口闪烁，丢掉刚确认的开口 | 4 |
| `img_handle.hpp` 中部分强制出环分支要求 `stateFrames >= 10`，另有 6 帧解锁和按帧冷却 | 18 FPS 下 10 帧约 556 ms，60 FPS 下约 167 ms | 4 |
| 出口实测桥要求同向曲率至少 0.10，虚拟桥要求至少 0.05，单位均为 1/m | 车头已对正时好路径也可能被拒绝，再次向环内打转 | 4 |
| `RingExitMemory` 最多 2 帧且不超 100 ms，虚拟出环轨为 400 ms / 0.45 m。底盘环岛标志保持 220 ms，部分丢线超时宏为 0 | 状态、路径和实际执行命令可能在不同时间失效 | 3、5 |

以上是风险假设。必须通过失败录像、状态迁移与实际命令的同一条时间轴定位首次偏差。

## 1　先把“通过环岛”变成可复现的闭环测试

**新增** `Tools/ring_lab/{run.py,judge.py,adapter.cpp,controller.c,cases.json}`、`Tests/test_ring_judge.py`。仿真依赖目录通过 `--lab` 指定，当前位于 `build/pvc-check/vision_track_lab`。若换电脑缺失，从用户提供的 `PVC视觉仿真.zip` 读取。不要依赖旧的临时目录或用压缩包里的示例算法代替本项目。

- [ ] 先写 `test_skip_wrong_exit_and_second_lap_fail`、`test_mirrored_valid_route_passes`。让直走、走近口、反向、绕两圈、碰内圆、停在出口前的虚拟位姿序列全部失败，正确左右镜像各通过一次。用 `python3 -m unittest discover -s Tests -p 'test_ring_judge.py'` 验证。
- [ ] 在 `judge.py` 实现 `score(poses, footprint, gates, road_mask) -> dict`。沿目标方向依次穿过接近线、远端入口、环内三个有向截面、正确出口、下游复归线。后者沿下游道路量 0.5 m，允许出口紧接弯道。记录绕岛有向角、进入次数、最小轮廓净距和复归航向误差。按车身实测外廓和轮迹检查越界，车宽未知时明确标注假设，不把轮距当车宽。门线位置叠图核验。不能只靠算法报告 END 或累计航向达标判成功。
- [ ] 用 `track_scenarios.py` 的 `ring_left/ring_right` 做镜像单测。再从 `maps/h21_imported.json` 单独截取上下两环，保留入口前和出口后相邻弯道。参考 `h21_completion.py` 的坐标换算，按实际方向设置评分截面。H21 无唯一真值中线。地图、门线、车辆真值只供渲染和评分，禁止输入控制算法。
- [ ] 真实调用 `img_handle` → TYPE=1 编解码 → `Track_Step` → 车体运动 → 新相机帧，底盘每 5 ms 一拍，独立模拟曝光、处理、通信和执行延迟。首版可用 `vehicle_dynamics.py` 的等效角速度模型跑通。正式验证补充差速模型，按轮距和左右轮速算实转角，用实测拟合响应滞后、限幅和打滑。仅用理想角速度的结果不得称为 PID 或实车验证。
- [ ] 按现场 640×480、HSV、`--single-edge-trusted --single-edge-arc-extend --publish-curvature --vehicle-point 315 510 --lookahead 130 --ring-lookahead 95` 和默认 MPC 起步。记录 STATUS 实际覆盖的两圈预瞄、环岛转速与控制模式。用已知直道校验相机投影和本项目逆透视表是否匹配。渲染图的蓝色背景、车宽尺度和左右方向不对时先修正仿真相机。缺帧时跳过视觉调用并继续底盘时钟，不能传空 Mat，当前空图会调用 `resetVisionState()`。全蓝有效帧则走真实识别流程。
- [ ] 每个用例调用 `resetVisionState()`、重置底盘和缓存，检查静态变量是否残留。给 `ProcessOptions` 增加可注入的单调图像时间，替换环岛逻辑中直接取墙钟的位置。仿真按帧时间推进，禁止用离线处理耗时模拟丢线。旧算法和新算法用相同时间源，保存基线二进制和配置。
- [ ] 首轮每侧跑 27 组，速度取 0.8、1.2、1.6 m/s，横偏取 −0.04、0、+0.04 m，偏航取 −10°、0、+10°，全组合，18 FPS、45 ms 延迟。每组再注入入口、环内、出口各一次单帧缺测，分开统计。45 ms 为测试假设。重复同一随机种子，迁移序列、输出帧和评分应一致。

**约定新命令**　以下入口由执行者创建。输出目录每次新建，保存 `summary.json`、`cases.csv`、失败原图和带补线回放。

```bash
python3 Tools/ring_lab/run.py --lab build/pvc-check/vision_track_lab --suite smoke --seed 1213 --out build/ring/baseline
```

## 2　打通底盘真实转角与视觉时间轴

**修改** `CODE/Proto_VisionStatus.{h,c}`、`CODE/Platform_Main.c`、`CODE/Drv_Uart.{h,c}`、`vision_inspection/vision/{vision_link.hpp,vision_serial.hpp,main.cpp}`、`Docs/Vision_Interface.md`。

- [ ] 在 `Tests/test_car_vision.c` 和 `vision_inspection/tests/test_vision_link.cpp` 先写相同的 v5 黄金向量，覆盖负航向、正角速度、无效传感器和 CRC 错误。原 v4 50 字节向量逐字节保留。C 测试已直接包含 `Proto_VisionStatus.c`，不要重复链接。
- [ ] 新增 `VisionStatus_EncodeV5` 和 C++ `decodeStatus` v5 分支，旧 `VisionStatus_Encode` 保持 v4。STATUS 版本 5，类型 0x01，大端，载荷 52 B，整帧 62 B。偏移 6..47 与 v4 一致。仅改 F407 → Pi 的 STATUS，保留 Pi → F407 的 TYPE=1 布局与握手。

| 字节 | 类型及字段 | 来源和语义 |
|---|---|---|
| 48..51 | i32 yaw_mrad | `track.yaw` ×1000，连续累计，不对 2π 取模 |
| 52..53 | i16 gyro_mrad_s | `Gyro_RateRad()` ×1000，独立检查 `Gyro_Fresh()` |
| 54 | u8 motion_flags | bit0 航向有效，bit1 陀螺新鲜，bit2 里程有效，bit3 转向 PWM 饱和，其余清零 |
| 55 | u8 motion_epoch | 每次里程或航向基准重置时递增，独立于清零的 TrackState 存放 |
| 56..57 | i16 omega_ref_mrad_s | `track.omega_ref` ×1000，诊断用 |
| 58..59 | i16 speed_cmd_mmps | 当前下发目标速度 ×1000，诊断用 |
| 60..61 | u16 CRC | 沿用 CCITT-FALSE，覆盖 2..59 |

- [ ] 字段写入前验证有限性和范围，失效清有效位。航向、里程、采样时刻使用同一控制拍快照。无陀螺时轮差航向可用但记录降级。同步更新 UART 缓冲区及精确长度检查、串口按版本分帧、`F407Status` 和协议说明。v5 比赛期间先试 20 ms 周期，沿用非阻塞发送，统计忙丢包及控制周期。保留编译开关回退 v4，先升级 Pi 解析器再启用 v5。旧 Pi 不认识 v5。
- [ ] 在 `test_serial_pty.cpp` 和 `test_handshake.cpp` 验证 v1～v5、分包粘包、重复、乱序、序号回绕、设备重启和会话变化。每次 `readStatus` 回调都记录一条样本，不只保存最后一帧。过期或跨会话样本不能刷新运动时间。

**交付检查**　同一条日志能同时画出目标角速度、实测角速度、累计航向、里程、PWM 饱和与图像到达时间。缺失传感器不能填成“实测为零”。

## 3　按车辆实际走过的距离和角度移动补线

**新增** `vision_inspection/vision/ring_motion.hpp`、`vision_inspection/tests/test_ring_motion.cpp`。**修改** `vision_inspection/vision/{build.sh,main.cpp,img_handle.hpp,virtual_edge.hpp,ring_state.hpp}`，扩充 `test_virtual_edge.cpp`。以下视觉文件名均相对 `vision_inspection/vision`，测试相对 `vision_inspection/tests`。

- [ ] 先写 `test_motion_time_and_sign`。输入两次累计航向 1500、1300 mrad，里程 1000、1100 mm，期望前进 0.10 m、右转 +0.20 rad，右环进度增加 11.46°，左环进度减少 11.46°。重复同一图像时间，进度不得再增加。静止时有转角可旋转，无位移不平移。注入过期、重启、离群增量，禁止瞬间跳转到 OUT。
- [ ] 实现 `RingMotionBuffer::push(const F407Status&, int64_t rxUs)` 和 `delta(int64_t prevImageUs, int64_t imageUs) -> RingMotionDelta`。返回 `dsM, dYawRightRad, ageMs, source, valid`。缓存最近 1 s。解开 uptime 回绕，用单调接收时间与板端 uptime 的差值下沿估计时钟偏移，扣除可测传输时间。相机到达时刻与曝光时刻分开记录，未知的相机延迟需实测。不得直接相减两台设备的绝对时间。
- [ ] 对齐每帧的两个端点，优先插值累计里程和连续航向。首轮限制外推 40 ms，超过 100 ms 无新样本标记过期。无有效插值时明确记录降级来源，禁止重复积分或把命令当实测。跨 session、epoch 或重启立即清缓存。中断后重新锚定，不补算已用过的增量。v4 仅保留明确标记的兼容模式。
- [ ] 将 `dYawRightRad = -(yawNow - yawPrev)` 同时给状态机和虚拟轨迹。状态机以 `side * dYawRightRad` 累加有符号进度，每个图像时间只调用一次推进。原 `IN` 有延后更新分支，注意避免重复。单独传新鲜的 `gyroRateRadSec` 和有效位，已有实测增量时不再叠加角速度积分。若控制周期或帧间隔过长，先检查失效时间，再分段变换，不能把长间隔截成 80 ms 续命。
- [ ] 为 `VirtualTrack` 增加环岛专用实测增量入口，旧十字和避障调用保持原行为。把上一帧真正选中的左右边界、中心线、入口/出口锚点、岛心一起变换。用车前为 x、车右为 y 的米制坐标，转角 θ 右正，平移 `t = ds·(sinθ/θ, (1−cosθ)/θ)`，静态点更新为 `p_new = R(−θ)·(p_old−t)`，θ 近零时取极限。然后转回鸟瞰坐标。测试前进、原地转向、圆弧、镜像和连续两步。
- [ ] 用真实边线重新校正，拒绝与内岛或明确蓝色禁行区域冲突的轨迹。图像缺失和有效图像明确显示不可通行分开处理。预测结果不能重置最后实测时刻、距离或置信度。环岛推算禁止使用未知速度时默认的 0.55 m/s。

**建议初始记忆预算**　时间和路程任一耗尽即停止该类推算。预算从最后一次几何实测计算，更换路径来源不能重新计时。

| 模式 | 时间上限 | 距离上限 | 行为 |
|---|---:|---:|---|
| IN / RUNNING 缺一边，仍有可行白路 | 250 ms | 0.35 m | 移动两条历史边线，用一致的可见边修正 |
| OUT 缺出口角点，仍有出口走廊支持 | 400 ms | 0.45 m | 保留已选出口，禁止回到入环线 |
| 任意阶段完全无视觉证据 | 160 ms | 0.20 m | 仅在短时运动可靠且原轨迹有余量时减速保持，否则退出推算 |

**验收**　在 18 FPS、1.6 m/s 下，每帧约 8.9 cm。连续三帧全盲约 26.7 cm，已超预算，应触发降级停车保护。把这种工况记为未通过，同时独立记录保护是否正确，不能把停住算成功。

## 4　让五个阶段各自负责一种路线

**修改** `ring_state.hpp`、`ring_geometry.hpp`、`img_handle.hpp`、`debug_draw.hpp`。**测试** `test_ring_state.cpp`、`test_frontend.cpp`、`test_cross_fill.cpp`、`test_curvature.cpp`。复用现有几何函数，先处理多份计时和路径选择互相覆盖的问题。

- [ ] 先加镜像序列测试。输入用 `强证据 / 缺测 / 明确反证` 三类区分。覆盖 `强、缺、强`、`强、反、强`、入口未打开但内圆可见、同一帧重复、出口一闪、出环接反弯，以及正常十字、U 弯、S 弯。记录修改前首次失败帧。
- [ ] 每帧先生成候选左右边界，再由唯一的状态机选定路线，最后计算曲率并发布。建议统一返回 `RingRoute{side, phase, left, right, center, source, measured, ageMs, travelM, rejectReason}`。两边均按近到远的弧长配对，检查切向、法向宽度、点序、边线交叉和车身扫掠净距。由两边对应点求中心线。用于显示的线与送进 PP/MPC 的线必须来自同一份结果。

| 阶段 | 右环具体行为，左环将左右互换 | 转移条件 |
|---|---|---|
| NONE → BEGIN | 找左长直、右外张角和路宽扩张，结合内岛或远端开口。十字双拐点、等宽急弯排除。记录侧别、近角、远角、直道轴 | 强组合证据一帧锁定。弱证据只预备，不转向 |
| BEGIN | 保留左直边，用右近端断点连到内圆靠主路的切点，封住右侧近口。切点不清时沿左边法向偏一条路宽短接。检查 `sealRingMouth`、`buildForcedRingMouthSeal` 和 `islandGuide` 的优先级 | 远端入口已可达、内墙不再封闭、候选不穿岛，且到达转入位置时当帧切 IN。提前降速与开始转弯分开 |
| IN | 左侧外边从主路切线平滑接到远端开口外角，右侧沿内岛可见弧。复用 `buildIcarSpurroadEntryBridge`、`buildForcedRingEntryBridge`，缺边时用历史和标定路宽补齐。转入后锁侧 | 远端拐点已越过、实测转角同向、内弧或外墙弯道成立。首轮用 160 ms 内两次有效实测，夹一帧缺测不清零。强反证撤销该候选。仅估计不推进 |
| RUNNING | 用右内弧与左外弧联合约束，单边要与历史岛心、半径、切向一致。禁止因某帧左边更长就跳回直行 | 进度进入出口窗口且识别到向外展开的出口和可行下游走廊，强证据当帧锁定 OUT。只有角度或丢外边都不能单独触发 |
| OUT | 内圆切点接下游右边，外侧开口接下游左边。两侧分别按起终切向构造三次 Bézier，先试控制柄长为弦长的 1/3。校验成对路宽和实际车身。角点消失时两边一起移动 | 出口已锁且航向对齐后放行接近零的曲率。向原入口反走仍拒绝。出口后有反弯时要求新边线和行进方向共同确认，再交接 `RING_EXIT_BEND` |
| END → NONE | 继续封住回环缺口。沿程平滑减小虚拟边线权重，恢复真实双边巡线 | 出口后的正常宽度、方向和前进里程共同确认。用离开该开口的实际距离防重入，不能屏蔽下一个真实路口 |

- [ ] 将 `rememberedMouth` 与有效期内的同侧开口证据真正关联，或用统一的带时间和位置的证据替代。记忆可维持候选，不能凭历史强行穿过当前可见的封闭内墙。移除依赖帧率的强制出口等待、失效和冷却计数，改为时间、距离和实测进度。保留超时退出和反向证据保护。
- [ ] 把各处分散的 190°、255°、275°、290°、295°、300° 等判断集中到一份配置。先在日志中记录真实通过对应的范围，区分车头航向变化与车辆绕岛方位变化。后者仅在岛心可靠时可观测。避免以“必须转够 360°”阻塞真实出口。已有 `RUNNING → END` 直跳需加“已通过该出口”的独立证据，不能凭长直边跳过。
- [ ] 对实测出口和虚拟出口用同一套朝向验证。加 `test_exit_aligned_zero_k` 和 `test_exit_rejects_reverse_branch`。已锁正确出口、切向和走廊匹配时，0、±0.03 1/m 的微调可通过。朝向原入口的候选即使曲率同号也必须被拒绝。不得仅删除符号检查。检查 `exitHeld`、`exitFallbackActive` 和固定 1.55/1.85 兜底不会盖过已验证的出口。

**验收**　相同车辆运动在 15、18、30、60 FPS 下比较按里程对齐的迁移点。单帧缺测不退回普通单边巡线，不复用过期入口轨迹。输出视频至少展示近口封闭、远口转入、环内缺线、出口双边、出环回接五个时刻。

## 5　验证补线真正影响底盘，给高速留出制动距离

**修改** `img_handle.hpp`、`curvature_observation.hpp`、`CODE/Track_Fsm.{c,h}`。核对 `mpc_controller.hpp` 和 `CODE/Task_Fsm.c` 的实际执行与限幅。**测试** `test_curvature.cpp`、`test_mpc_controller.cpp`、`Tests/test_car_race.c`。

- [ ] 写端到端断言。右转 `k=+1.20` 应发 `curvatureMilli=-1200`，左转反向。锁定环岛且无更高优先级元素时 `element=Ring`。推算必须带 bit2 和 bit4，连续估计不能刷新实测时间、用于起跑或确认断路接回。无路径时清曲率有效位。检查实际启动参数 `--single-edge-trusted` 不会将历史预测伪装成实测。
- [ ] 在进入 BEGIN 时计算到远端转入点的沿路距离。用实测速度 v、实车可达的入环速度 u、实测保守减速度 a>0、感知到执行的 P95 延迟 T 与余量 m 计算 `d_brake = max(0, (v²−u²)/(2a)) + v·T + m`。当剩余距离进入该范围时开始限速。转向则按可达轨迹的起弯位置及已标定响应延迟触发。若首次可靠识别已晚于最迟制动点，记录速度不可行，降低该路段准入速度或提前获取证据。
- [ ] 首版只复用已有 `Element::Ring` 通知与 F407 分圈环岛转速，不往保留字段塞速度。核实 `ringApproachReady` 和 `active_ring_speed_mps` 的实际生效时刻。环岛限速不得把本来更低的速度抬高。若需要动态速度上限，优先在 F407 内用角速度跟踪误差和饱和时长向下修正。不要把 HUD 的推荐速度当作下位机已执行的速度。
- [ ] 分别报告接近速度、过远端入口时的速度、环内最低与平均速度、出口速度。按当前轮半径 0.0325 m，默认 220/200 rpm 仅对应约 0.75/0.68 m/s，实车菜单可覆盖。以 1.6 m/s 接近后降至 0.75 m/s 通过，只能标作“1.6 m/s 接近”，不得标作“1.6 m/s 绕环”。
- [ ] 记录 PP 候选、MPC 后的最终曲率、发送掩码、下位机接收序号、目标和实测角速度、实际速度、转向饱和。对照 `--no-mpc` 做单因素试验。当前 MPC 会跳过 `ringEstimated` 帧，检查实测与记忆交接是否跳变。检查底盘菜单是否开启纯 Stanley，纯 Stanley 仅靠曲率包无法工作。先报告配置冲突，不暗改用户参数。
- [ ] 为底盘增加独立环岛失效保护。用新序号和采集年龄更新最后可靠路面时间，估计与无效包不得续期。维护从最后实测起的里程、连续无有效命令时间。有效估计也不得超过第 3 节最宽上限。完全无命令或视觉端拒绝轨迹时更早降速，预算耗尽前留出制动余量，停止旧转向持续输出。即便 220 ms 后 `ring_active` 清除，保护仍保持到真实道路连续恢复或人工复位。不能串入普通断路盲走。不要打开全局丢线宏影响全赛道。
- [ ] 加入同一包被 5 ms 循环反复读取、串口断流、连续估计、出口刚转直、断路紧接弯、停车后旧包重放测试。检查车速和转角实际响应。轮速显示用的等效 `TrackDrive.rpm[]` 不代表电机实测轮速。

## 6　专项训练、验证与实车交付

**新增** `Tools/ring_lab/tune.py`、`Tools/ring_lab/profiles.json` 和 `reports/ring/README.md`。先用失败类型决定优化项。

1. **先分组复现。** 每侧独立汇总未识别、近口误入、识别晚、补线无效、指令未发、下位机未采用、角速度跟不上、漏出口、反向出环、二次绕圈、丢线停车。每种失败至少保留一例首次偏差前后各 2 秒的原图和日志。
2. **再搜索参数。** 固定底盘 PID，首批只搜索入环提前补偿 0～120 ms、曲线控制柄比例 0.20～0.45、环岛预瞄 75～120 px、出口交接距离 0.10～0.35 m。以当前配置作对照，先试 32 组，每组同一批场景，前 5 组再扩大样本。优先消除碰撞、误入、反出和重复绕圈，再比较通过率、净距、航向误差、饱和占比和用时。禁止靠降到极慢或放宽评分线取胜。不得用测试集选参数。
3. **冻结后盲测。** 按完整运行划分开发、调参和留出集，实车按录制批次分开。建议标称测试范围为 0.8～1.6 m/s、偏角 ±10°、横偏 ±4 cm、18～60 FPS、延迟 30～80 ms、随机单帧漏检。独立种子每侧 1000 次，均衡覆盖环型、速度和入口姿态。每侧目标 ≥990 次正确通过，碰撞、反出和二次绕圈目标 0。另测普通直道、U/S 弯、十字、断路、障碍组合至少 500 次，目标 0 误入。报告每组分子、分母、最差组和失败样例，不删除失败种子。
4. **压力测试另报。** 扩展到 0.6～2.0 m/s、偏角 ±25°、横偏 ±15 cm、15～60 FPS、延迟 20～120 ms、1～8 帧漏检，分开模拟丢图、仅漏特征、全蓝画面、串口过期和打滑。排除起始已越界的姿态并单列数量。找出最大经验证的稳定速度范围。极端工况安全退出单列，不能并入正常通过率。
5. **按需训练感知。** 如果在实车日志中，把人工标注开口点替换进同一算法即可明显恢复失败案例，才训练小型关键点网络。首批每侧至少 20 段完整原始视频，成功失败都收，补录十字和急弯负样本。标注近角、远角、内圆可见弧、出口两端、可见性及左右侧。按整次运行划分 70/15/15，镜像同步换侧别。模型只输出候选位置和置信度，仍经几何和状态机校验。比较留出集漏检、误检、入口提前量及板端 P95 总延迟。若闭环无改善或延迟使制动距离不足，保留传统方案。
6. **实车按档验证。** 先架空核对方向、时间戳和失效停车，再在隔离赛道低速验证，逐档加速。实测车体外廓、相机延迟、轮速、角速度跟随、制动距离及电量影响。最终在公布的目标车速下左右各连续 30 次完整通过，含出环紧接反弯，失败重计并留档。未完成时标为未实测。仿真 99% 和实车连续 30 次均不能证明未来每次成功。

### 可执行检查

在仓库根目录用 Linux/WSL 执行。新增的 `test_ring_motion` 和 `Tools/ring_lab` 命令在相应任务实现后运行。原 `Tools/check_race.sh` 未覆盖所有环岛测试，视觉端用自带 build.sh 以链接标定表。

```bash
set -euo pipefail
mkdir -p build/ring
cc -std=c99 -Wall -Wextra -Werror -I Tests/stubs -I CODE Tests/test_car_vision.c CODE/Proto_Vision.c -lm -o build/ring/status_test
cc -std=c99 -Wall -Wextra -Werror -DTRACK_YELLOW_BYPASS_ENABLE=1 -I Tests/stubs -I CODE Tests/test_car_race.c CODE/Track_Fsm.c CODE/Sudoku.c CODE/Task_Fsm.c CODE/Pid.c CODE/Proto_Bluetooth.c -lm -o build/ring/race_test
build/ring/status_test
build/ring/race_test
(
  cd vision_inspection/vision
  for t in test_vision_link test_handshake test_serial_pty test_ring_motion test_virtual_edge test_ring_state test_frontend test_cross_fill test_curvature test_mpc test_gap test_obstacle_task test_sudoku test_zebra
  do
    bash build.sh "$t"
    "./$t"
  done
  bash build.sh vision
  ./vision --video ../tests/test_fixtures/sequence.avi
)
python3 Tools/ring_lab/run.py --lab build/pvc-check/vision_track_lab --suite smoke --seed 1213 --out build/ring/candidate
python3 Tools/ring_lab/tune.py --lab build/pvc-check/vision_track_lab --seed 1214 --trials 32 --out build/ring/tune
python3 Tools/ring_lab/run.py --lab build/pvc-check/vision_track_lab --suite holdout --seed 81971 --profile build/ring/tune/frozen.json --per-side 1000 --out build/ring/holdout
```

在 Windows 安装 Keil 和 Clang 的环境运行 `powershell -NoProfile -File .\Tools\check_car.ps1`。所有测试须退出 0，Keil 报 0 errors、0 warnings。区分基线已有失败、新增失败、依赖缺失和未执行项。

### 必须交回的材料

- 当前基线与候选版本哈希、实际改动清单、编译启动参数、v4/v5 兼容和回退方法。每一节独立留存差异，不把用户原改动一起提交。
- 每帧 CSV 至少有 `run_id, frame_id, image_us, rx_us, seq, phase_before, phase_after, reason, side, route_source, measured, memory_ms, memory_m, yaw_source, yaw_deg, odom_m, speed_mps, k_pp, k_final, wire_k, mask, element, omega_ref, omega_gyro, pwm_sat`。画面明确区分实测双边、虚拟双边、最终中心、预瞄点。另存未画线原图，采集用有界异步队列，记录丢帧数。
- 同种子修改前后对比、失败首帧、左右环通过率、非环误触发、实测与仿真的差距、最长丢线、车速上限及未验证事项。没有硬件时明确列出缺失数据，不能将断路仿真成绩算作环岛成绩。
