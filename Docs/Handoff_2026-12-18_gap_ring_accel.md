# 交接文件：断路/环岛出环加速与最新固件状态（2026-12-18）

## 当前仓库状态

- 仓库：`d:\NEUQCAR\smartcar`
- 当前分支：`feat/gap-out-accel`（本地领先 `origin/feat/gap-out-accel` 2 个提交，尚未 push）
- PR：#9（`https://github.com/another-bbzj/smart-car-vision/pull/9`），目标分支 `upstream/codex/full-code-intake`，当前 PR 只包含之前已 push 的 `4f0f32c`；以下两个提交尚未推到 PR：
  - `1765f5d fix(gap): strengthen entry heading correction and unblock exit corners`
  - `d2bc5cf feat(ring): add tunable ring-exit recovery acceleration limit`
- 开发基线选择：用户明确选择“以 `upstream/main` 为基线”，基准 `upstream/main` = `08b9432`（已包含上游数独乱序重扫/rewind + corner-seeded gap exit，以及之前合并的 PR #8）。我们的提交不改上游数独逻辑。
- 工作区剩余未提交文件只有 `MDK-ARM/.eide/eide.yml`、`MDK-ARM/NEUQ_STM32F407VET6_Opensource_Library.uvoptx`、`.uvprojx`（Keil/EIDE 元数据，不属于功能改动；一直未提交）。
- 注意：PR #9 相对目标分支 `codex/full-code-intake` 的 diff 会包含整个 `upstream/main` 相对 codex 分支的差异（电池、失效保护、黄障 C2、旧 PR #8 等），不是本次新增逻辑。

## 已完成的两部分改造

### 1. 断路出口/入口回正（`1765f5d`）

用户澄清：
- 出口角点在进入断路状态后一直在画面里，不是角点检测不到；
- 关键问题是弯道到断路入口段，断路状态已识别但发出来的曲率/回正量不足，车头摆不正。

实际修改：
- 视觉端 `vision_inspection/vision/img_handle.hpp`：
  - 出口角点检测不再被弯道遗留的 `recentTurnSeconds <= 0` 永久挡住；改为：
    - 保留 `gapFloorBelow` 蓝底断口校验；
    - 当 `recentTurnSeconds > 0` 时，要求连续 `gapBlueFloorStreak >= 2` 帧“蓝底断口 + 可见白路像素 >= 600”才解除门控；
    - 单帧 turn-loss 分支（如 partial 测试）仍走原 `DRIFT_RECOVER`，不误入角点分支。
  - `detectGapExitByCorners()` 可见距离窗口从 `[0.06, 1.05]m` 放宽到 `[0.06, 1.45]m`。
  - `GapExitCorners` 新增 `lineRightDir` / `forwardDir`；`GAP_EXIT_REACQUIRE` 曲率在 PP 位置项之外增加显式航向项：
    - `kHeading = 2.0f * forwardDir.x / gapLookM`（`gapLookM = max(0.20, gapLook * kMetersPerPixel)`）；
    - 远距 cap 从 `1.8` 提到 `4.5 /m`，近距仍 `3.5 /m`。
  - 出口角点帧发布 `HeadingValid`（编码与 `measureGapEnd` 一致：`atan2(lineRightDir.y, lineRightDir.x)`）。
  - 短直道 `shortStraightForGap` 的 `HeadingValid` 最大角度从 `0.30` 放宽到 `0.75 rad`。
- F407 `CODE/Track_Fsm.c/.h`：
  - 单帧端面轴向接受门限 `TRACK_GAP_EDGE_AXIS_MAX_RAD = 1.15 rad`（约 66°，原 `TRACK_GAP_ROAD_HEADING_MAX=0.45` 约 26°）；`TRACK_GAP_ROAD_HEADING_MAX` 放宽到 `0.85 rad`。
  - 新增 `gap_guide_yaw` / `gap_guide_valid`：GAP 段可由视觉 `HeadingValid` 实时刷新引导轴向，和 `gap_axis_yaw` 坐标轴分离，不依赖复合导航开关。
  - `gap_line_drive()` 增加速度无关航向刚度项 `TRACK_GAP_AXIS_STIFFEN=3.0`，角速度上限 `TRACK_GAP_OMEGA_MAX=4.0 rad/s`（原 4.0 公式中受速度项影响且盲走分支原上限 2.8）；盲走分支改用 `TRACK_GAP_HEADING_KP=4.8`。
  - 大航向误差 `> TRACK_GAP_EARLY_REJOIN_ERR_RAD=0.12 rad` 时，接回视觉的最小里程从 `0.55/0.75m` 提前到 `TRACK_GAP_EARLY_REJOIN_MIN_M=0.20m`。
  - 复合导航开关 `stanley_enable` 始终保持关闭，不依赖它；普通 TRACK 回退分支仍是“曲率 + 陀螺航向锁”。
- 测试：`vision_inspection/tests/test_frontend.cpp` 增加 stale-turn 出口角点、倾斜出口横边航向纠偏用例；`Tests/test_car_race.c` 增加复合导航关闭下斜入 >26° 轴向采用、出口航向刷新引导轴、提前接回视觉用例。
- 这些改动已包含在 `1765f5d`，**未单独烧录过**；后来与 `d2bc5cf` 一起编译并烧录。

### 2. 环岛出环加速参数（`d2bc5cf`）

- 新增 `TrackLapProfile.ring_out_accel_x100`：
  - 菜单名「出环加速」（发车控制、一圈常态、二圈常态三个菜单页都新增一项）；
  - 范围 `0.20..2.00 m/s²`，步进 `0.10`，默认 `0.60`；
  - 蓝牙/控制台索引 `90`，参数总数从 90 增至 91；
  - Flash v16，打包在 `r[2]` 空闲位（见下）。
- F407 行为：
  - 仅当 `ring_active` 由 1→0（视觉停止发 `Element::Ring` 且超过 `TRACK_RING_HOLD_MS=220ms`，即离开环岛）且 `phase == TRACK_SEGMENT_TRACK` 时，调用 `begin_ring_out_hold()` 置 `ring_out_hold_active=1`；
  - 保持 `1.00 m / 2000 ms` 先到者；保持期间 `active_accel_up_mps2()` 取 `min(普通加速2.0, ring_out_accel)`；
  - 首拍保留当前环岛出口 `speed_cmd` 作斜坡初值，不清 `speed_ramp_init`；
  - 再次收到 `Element::Ring`、进入 `GAP/BYPASS/RED` (`enter()`) 或 `Track_Start` 时清零；
  - 减速、环岛内目标速度、黄障、红障、数独、普通无环行驶逻辑不改；不依赖复合导航。
- 测试：`Tests/test_car_race.c` 新增 `ring_out_accel_limit_scoped_to_ring_exit`；`Tests/test_car_params.c` / `test_car_menu.c` / `test_car_console.cjs` / 字库测试同步更新并通过；`lap_separated_ring_and_sudoku_speeds` 中把 `ring_out_accel_x100` 设为最大值 200 以隔离该测试只验证分圈轮速。

## Flash v16 参数布局（调试时特别注意）

- Flash 128 字节双块记录，`r[1]=16`；`r[2]` 打包：
  - `bits[15:0]`：递增 seq16
  - `bits[21:16]`：黄障右偏 cm（15..35，6 位）
  - `bits[23:22]`：出环加速 code 低 2 位
  - `bits[28:24]`：出断加速 code（2..20，5 位）
  - `bits[31:29]`：出环加速 code 高 3 位（合计 5 位，2..20）
  - code = `x100 / 10`；两者合法值均为 2..20，对应 0.20..2.00 m/s²
- 旧记录兼容：
  - `r[1] >= 14` 读黄障偏移 `(r[2]>>16)&0x3F`；
  - `r[1] >= 15` 读出断加速 `(r[2]>>24)&0x1F`；
  - `r[1] >= 16` 读 `ring_code = ((r[2]>>22)&3) | (((r[2]>>29)&7)<<2)`；
  - 缺字段回退默认 60。
- 旧 v7~v15 记录应可加载；**当前真实板子参数区仍是 v15 记录（见下）**。

## 最新烧录/硬件状态

- 最近一次烧录：`d2bc5cf`（含 `1765f5d` 断路回正 + `d2bc5cf` 出环加速）
- Keil 编译：0 Error / 0 Warning；`Code=150930 RO-data=53594 RW-data=2264 ZI-data=23920`
- `Tools/check_pid_hex.py`：固件 205388 字节，最后地址 `0x0803224c`，PID 参数区 `0x08040000..0x0807ffff` 未被占用
- 烧录方式：只擦除 `[0 5]` 扇区，`--skipErase` 写入 HEX，保留 S6/S7
- 回读校验：
  - 回读 `fw_readback_ring.bin` 与 HEX 差异 `0`
  - HEX sha256：`0ea9149f4b8ad54b54b41c0bf637f7e1`
  - 参数前后完全一致：`params identical: True`，sha256 `daa0751edfb8e549`
- 备份文件：
  - `build/flash_backup/params_before_ring.bin`
  - `build/flash_backup/params_after_ring.bin`
  - `build/flash_backup/fw_readback_ring.bin`
- **参数区目前保存的是之前 v15 记录**（未重新保存，因此新参数 `ring_out_accel` 和之前 `gap_out_accel` 的 Flash 持久值都还是旧记录里的值/默认；旧 v15 记录最新有效记录 seq=247，粗解包 `r[7]` lap1 code=156 → 800rpm，`r[8]` lap2 code=76 → 400rpm，`r[2]=0x021900f7`：yellow_offset=25cm，gap code=2 → 0.20m/s²）。
- 香橙派视觉端：`1765f5d` 改了 `vision_inspection/vision/img_handle.hpp`，但香橙派上的 `./vision` 需要同步源码并重建后才会用上新的断路角点/航向逻辑；纯 F407 烧录不会更新 Pi 视觉。

## 当前待排查问题：用户报告“电机最高速始终在 500 左右”

用户最新反馈：烧录 `d2bc5cf` 后，“电机最高速始终在500左右”。尚未定位原因，下一步优先检查：

1. **先确认现场参数/Target 读数**：
   - 菜单或蓝牙控制台读 `一圈常态转速`(idx0)、`二圈常态转速`(idx4)、当前 `CMD`/遥测 target_rpm；
   - 确认是“菜单设定 800 实际最多 500”，还是“菜单/参数本身被读成 500”；是台架/实车、第 1 圈还是第 2 圈，是否经过环岛/断路后才出现，还是从未经过也一直 500。
   - 检查 HUD 的 `v`/`RecV`、F407 屏幕速度目标/实测。
2. **验证 v15 参数在新 v16 固件中的加载**：
   - 已创建 `build/test_load_params.c`（被中断前刚写入，尚未完成编译/运行）：它把 `build/flash_backup/params_after_ring.bin` 喂给当前 `Pid_Storage.c` 的 `CarParams_Load()`，应打印 `lap1_rpm/lap2_rpm/ring_out_accel_x100/...`；
   - 预期应读出 lap1=800、lap2=400、ring_out_accel 默认 60；若读出 300 或验证失败，说明 v16 解码/校验有 bug，重点检查 `valid_lap()`、`decode_v7()` 对 v15 记录的兼容及 `r[2]` 掩码；
   - 当前 Flash 仍是 v15 旧记录，尚未保存 v16 新记录，所以不需要考虑新版写回问题，先确认旧记录能否正确加载。
3. **检查 `ring_out_hold_active` / `gap_out_hold_active` 是否异常常驻**：
   - 在 F407 调试/桩测试中打印这两个标志及 `speed_cmd`/`v_des`/`active_accel_up_mps2()`；
   - 正常未经过环岛/断路时应为 0；若 vision 端持续/周期性发送 `Element::Ring`（环岛状态机误判或旧 Pi 视觉版本），每次 `ring_active` 清除后都会触发 1m/2s 的 `0.6 m/s²` 低加速保持，可能表现为加速很慢/始终达不到高速；
   - 检查 `active_accel_up_mps2()` 的调用点：(1) `pure_stanley` 分支 (~3390)、(2) `stanley_enable` 复合分支 (~3510)、(3) 回退分支 (~3613)；用户复合导航关闭时走回退分支，确认 `ring_out_hold_active` 在保持里程/2s 到期确实清零（`Track_Fsm.c` 约 1251 行）。
   - 若用户观察到的是“加速很慢但最终能到”，优先怀疑反复进入环岛/断路状态或保持标志未清；若“速度上限被卡死在 ~500 rpm”，优先怀疑目标 rpm 参数加载值/菜单档位或 F407 `curve_slow`/`frame_travel_limit` 限速，不是加速度斜率。
4. **排除参数/UI 改动副作用**：
   - v16 只改 `Pid_Storage.c/.h` 和菜单/控制台数量；`CarParams_Load` 失败会回落默认 `lap1_rpm=300`（不是 500）；需要确认实际加载结果。
   - 菜单新增两行「出断加速」「出环加速」后枚举/行号顺延已在 host 测试覆盖，但若车上保存了旧参数，菜单显示仍应从 Flash 加载的值；可在菜单/控制台核对。
5. **测试/验证注意**：
   - `Tests/test_car_race.c`、`test_car_params.c`、`test_car_menu.c` 和 `node --test Tests/test_car_console.cjs` 在当前代码上均通过；
   - 复现/修复后需重跑上述测试 + `Tools/check_pid_hex.py`，如需重烧仍必须保留参数区（只擦除扇区 0..5、`--skipErase`、烧录前后备份 S6/S7 对比）。
   - 注意当前本地分支比 origin 领先 `1765f5d`、`d2bc5cf`，若要更新 PR #9 需 push；PR 目标仍是 `upstream/codex/full-code-intake`。

## 关键文件/行号参考

- F407 速度斜坡与加速限制：
  - `CODE/Track_Fsm.c:258` `active_accel_up_mps2()`
  - `CODE/Track_Fsm.c:740` `begin_gap_out_hold()`
  - `CODE/Track_Fsm.c:751` `begin_ring_out_hold()`
  - `CODE/Track_Fsm.c:1245-1256` gap/ring hold 到期清除
  - `CODE/Track_Fsm.c:1587-1591` 收到 `Element::Ring` 时清除 `ring_out_hold_active`
  - `CODE/Track_Fsm.c:174?` `ring_active` 超时清除并启动 `begin_ring_out_hold`（搜索 `was_ring_active`）
  - `CODE/Track_Fsm.c:3390 / 3510 / 3613` 三个 `active_accel_up_mps2` 调用点
- 参数存储：
  - `CODE/Pid_Storage.c` `valid_lap()` / `CarParams_Equal()` / `decode_v7()` / `CarParams_Save()` / `CarParams_ReadIndex()` / `CarParams_WriteIndex()`
  - `CODE/Pid_Storage.h` `CAR_PARAM_COUNT 91U`
- 视觉断路角点/航向：
  - `vision_inspection/vision/img_handle.hpp` `GapExitCorners` (~1250)、`detectGapExitByCorners` (~1264)、角点分支 (~1780)、`GAP_EXIT_REACQUIRE` 曲率 (~4040)、`shortStraightForGap` / 出口航向发布 (~4947)
- 烧录/验证记录：`build/flash_backup/*_ring.bin`、`build/keil_car_latest.log`
