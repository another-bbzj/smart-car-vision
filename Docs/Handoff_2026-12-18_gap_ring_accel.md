# 交接文件：数独后退逻辑改造 / 最新固件与视觉状态（2026-12-18 晚）

## 一、仓库与分支状态

- 仓库：`d:\NEUQCAR\smartcar`
- 当前分支：`feat/gap-out-accel`
- 最近提交：
  - `d5cf45c 完赛1.0`：视觉端保留两项功能优化（形态学 ROI、路障无候选快速路径），删除所有细分计时日志与 `vision_profile.hpp`，`fps=` 行恢复原格式。
  - `8039f9d 完赛初版`：上一版代码 + 本交接文件。
  - `d2bc5cf feat(ring): add tunable ring-exit recovery acceleration limit`
  - `1765f5d fix(gap): strengthen entry heading correction and unblock exit corners`
  - `4f0f32c feat(gap): make post-gap acceleration limit tunable and isolated`
- **当前工作区有未提交的 F407/菜单/存储/测试改动**（本次数独改造，见第二节），文件：
  - `CODE/Track_Fsm.c/.h`、`CODE/Pid_Storage.c/.h`、`CODE/Menu_Task.c/.h`、`CODE/Platform_Main.c`
  - `Tools/car_console.html`、`Tools/car_console_README.md`
  - `Tests/test_car_race.c`、`Tests/test_car_menu.c`、`Tests/test_car_params.c`、`Tests/test_car_console.cjs`
  - 未提交的 3 个 Keil/EIDE 元数据修改（`.eide/eide.yml`、`.uvoptx`、`.uvprojx`）是历史遗留本机配置，仍不要提交；其中 `eide.yml` 会删除 `Drv_Battery` 条目，`uvprojx` 只是本机 Keil Pack 版本差异。
- 本地分支比 `origin/feat/gap-out-accel` 领先 `1765f5d`、`d2bc5cf`（以及 `8039f9d`/`d5cf45c`），尚未 push。

## 二、本次核心改动：数独后退逻辑（F407 未编译/未烧录）

### 2.1 用户需求与实现结果

1. **读完数独未满 4 块 或 无解时，后退速度改用菜单「数独轮速」**
   - `active_sudoku_rev_speed_mps()` 直接返回 `active_sudoku_speed_mps()`，删掉旧的 50~80 rpm 限幅。
   - `TRACK_SUDOKU_REV_SPEED_MAX_RPM/MIN_RPM` 宏已从 `Track_Fsm.h` 移除。
2. **后退时用两边线同时摆正车身**
   - `Track_Fsm.c` 倒车执行分支：若 `est_pose_valid` 且 `now - last_pose_ms < TRACK_CURVE_HOLD_ANCHOR_MS`：
     - `heading_err = limit(-est_heading_rad + limit(K_lat * est_lateral_m, ±TRACK_SUDOKU_REV_LAT_MAX_RAD), ±TRACK_HEADING_ERR_LIMIT_RAD)`；
     - 无效时退回原 `sudoku_road_yaw - yaw` 陀螺航向锁。
   - F407 通过 STATUS `ActiveSudokuZone` 让香橙派继续发布双边线 `Lateral/Heading` 位姿；`ActiveSudokuPause` 现在在 `REWIND/REVERSE/ENTRY_BACK` 都置位（`Platform_Main.c`），暂停 Tag 识别但不影响双边线 pose 发布与斑马线检测。
3. **倒车到“看到斑马线”为止，再继续向前**
   - `REVERSE`（未满 4 块）与 `REWIND`（无解清空）：
     - 检测到新视觉帧 `o->element == VISION_ELEMENT_ZEBRA || FINISH`、`confidence >= TRACK_ZEBRA_MIN_CONF`、无距离位或 `distance_m <= TRACK_ZEBRA_TRIGGER_DIST_M`，立即切回 `TRACK_SUDOKU_FWD`；
     - `REWIND` 切回时保持清空请求（`sudoku_clear_req=1`、tile_mask=0）；
     - 仍保留防跑飞兜底：`TRACK_SUDOKU_REV_MAX_M=6.0m`、`REV_MAX_MS=20000ms`、`sudoku_floor_odom` 底界；
     - 旧的“退到物理第 1 块前 0.65 m 目标里程”（`sudoku_rewind_target_odom`）不再作为结束条件（字段仍保留兼容，不再写入有效值）；
     - 删除了 `REVERSE` 中“见到未确认 Tag 清晰区短停 DWELL”的分支（斑马线前连续后退）；`all_tiles` 时进入 `DWELL` 等待解算的逻辑保留；
     - 倒车看到斑马线时 `sudoku_is_capturing` 为真，眼睛斑马线不会误计圈（zebra_cross_count 不增加）。
4. **第一次进入数独区域先按可调距离后退**
   - 新增可调参数 `TrackLapProfile.sudoku_entry_back_cm`（cm，0..100，步进 5，默认 30，0=不后退）。
   - 新增数独状态 `TRACK_SUDOKU_ENTRY_BACK = 7`（加在枚举末尾，原 0..6 数值不变），`sudoku_is_capturing/sudoku_is_reversing` 均包含它。
   - 流程：过第 2 条斑马线进入 `SEARCH` 后，若 `!sudoku_entry_back_done`：标记已完成；若 `entry_back_m > 0.01m`，记录 `sudoku_rev_start_odom` / `sudoku_entry_back_target_odom = distance - back_m`，切到 `TRACK_SUDOKU_ENTRY_BACK`，用同一倒车执行器（数独限速 + 双边线摆正）后退；达到目标距离（或 floor/MAX/超时）后切回 `SEARCH` 并重新开始 5 s 寻板窗口。后退期间不会启动 5 s 计时。
   - `sudoku_entry_back_done` 每次 `Track_Start*` memset 清零（每场一次）；只从 `SEARCH` 分支触发（正常比赛路径：第 2 条斑马线→SEARCH；`Track_StartAtLap` 直接进 FWD 的测试路径不触发）。
   - 注意：前进复扫时 `sudoku_retries > 0` 仍沿用原来的 `TRACK_SUDOKU_CREEP_SPEED_RPM=65 rpm` 限速逻辑（用户只要求后退速度用菜单数独限速，未改前进 creep）。
5. **菜单/参数/存储/控制台/蓝牙完整接线**
   - 菜单：`调参页 → 第二圈 → 数独` 新增 `数独后退距离`（`SUDOKU_ITEM_ENTRY_BACK`，位于数独预瞄距离之后、保存之前）；编辑页显示当前/编辑 cm、范围 `0..100 cm 步进5 0=不后退`。
   - 状态页：新增 `数独后退%ucm` 显示（`Menu_Task.c`）。
   - Flash：升级到 **v17**（见下）；`Pid_Storage.h` `CAR_PARAM_COUNT=92`；蓝牙索引 **91** 读写该参数（0..100 且 5 的倍数，0 合法）；控制台 `Tools/car_console.html` `PARAM_COUNT=92`，参数 idx=91（`数独首次进区后退距离`, 0..100 cm step5）。
   - `Track_SetLapProfile()` 用 `Track_ClampSudokuEntryBackCm()` 夹紧；`Menu_GetLapProfile()` 同步夹紧。
   - `Docs/PID_Storage.md` **尚未同步 v17 说明**（可后续补）。

### 2.2 Flash v17 布局（调试/回读时注意）

`CarParams_Save()` 仍写 128 字节（32 字）记录，但 `r[1]=17`，`r[2]` 改为混合进制压缩，兼容 v7~v16 加载：

- `r[2] bits[15:0]`：seq16（仍递增低 16 位）
- `r[2] bits[28:16]`：13 位组合码 `comb = (yoff_idx*19 + gap_idx)*19 + ring_idx`
  - `yoff_idx = yellow_offset_cm - 15`（0..20，范围 15..35）
  - `gap_idx = (gap_out_accel_x100/10) - 2`（0..18，code 2..20）
  - `ring_idx = (ring_out_accel_x100/10) - 2`（0..18，code 2..20）
- `r[2] bits[31:29]` + `r[20] bit29` + `r[23] bit15`：5 位 `sudoku_entry_back_cm/5`（0..20 → 0..100 cm）
- 旧 v14/v15/v16 解码分支保留：`r[1]<=16` 时仍按旧 `r[2]` 的 16..21/22..23/24..28/29..31 位解释；`r[1]>=17` 走新压缩码。
- 旧 v14+ `r[1]<=16` 条件已放宽到 `<=17`（`curve_min/max_outer_rpm` 解码、`scan` 版本上限）。
- 板子当前参数区仍是 **v15 record（seq=247）**，新 v17 固件加载会回退 `sudoku_entry_back_cm=30` 且保留旧 `yellow_offset=25, gap_acc=0.20, ring_acc=0.60`；保存一次参数会升级写 v17。

### 2.3 本次测试

已通过（WSL gcc / 系统 Node / 系统 Python）：
- `Tests/test_car_race.c`（新增 `sudoku_entry_backoff_speed_and_both_edge_align`，修改 `sudoku_ordered_reverse_and_double_edge_centering`、`zebra_signal_deceleration_and_lap_count`、`lap2_switches_at_zebra_rear_edge_and_starts_5s_search` 的旧期望）
- `Tests/test_car_menu.c`（新增数独后退距离菜单编辑验证）
- `Tests/test_car_params.c`（版本 17、v17 字段往返、索引 91 边界、v6 旧记录默认值）
- `Tests/test_car_console.cjs`（PARAM_COUNT 92、idx91 钳制）
- `Tests/test_gen_zh_font.py`（新文案未引入缺字）
- 其余 host C 单测：`test_car_core`、`test_car_fault_log`、`test_car_pid`、`test_car_vision`、`test_car_sudoku`、`test_car_startup`（0/1 vision）均通过
- 旧 Flash 备份 `build/flash_backup/params_after_ring.bin` 用新代码加载仍得到 lap1=800/lap2=400/ring1=520/yellow=500/gap=495/gap_acc=20/ring_acc=60（兼容性正常）
- 本机未找到 Keil/clang 编译器，**尚未做 Keil 构建/烧录**；下一窗口需在 Keil 环境编译并烧录，注意保留 S6/S7 参数扇区。

## 三、视觉端状态（已提交 `d5cf45c 完赛1.0`）

- 已完全移除 `vision_profile.hpp` 和所有分阶段计时/日志字段；`fps=` 行恢复原格式（仅 `processing_ms` 等）。
- 保留两项功能改动：
  1. `track_frontend.hpp`：白色掩膜外接框 ROI 闭运算（结果与全幅一致；实测环岛弯道 `morph_ms` 仍约 3 ms，ROI 收益有限，因为白路几乎占满画面）。
  2. `obstacle_detector.hpp`：无路障候选时第一遍只统计/记录外接框，不提前创建 3 张 640×480 零掩膜；有候选时再按需分配全幅掩膜并按原条件回填（输出与原实现一致，`test_performance` 通过）。
- 需在香橙派重新 `bash build.sh vision` 并重启 `run.sh` 才能用上；**不需要重烧 F407 来生效视觉计时移除/两项优化**（但本次 F407 数独改动需要烧录）。
- 视觉测试：WSL 里 `test_frontend`、`test_gap`、`test_performance` 通过；`test_obstacles` 仅剩一条在未修改 `HEAD` 上也失败的 `off-track frame with white road only in upper-right quadrant...`；`test_zebra/test_cross_fill` 及 `main.cpp` 在 WSL 因 OpenCV 4.10 的 ArUco API 不匹配无法本地编译（不是本次改动导致）。
- 之前实测计时数据（仅作参考，代码已删计时）：
  - 环岛弯道实际 `processing_ms≈22~26ms`：`seg_ms≈14~17ms`（`hsv_ms≈6.0`、`mask_ms≈3.9`、`morph_ms≈3.0`、`bridge_ms≈1.5~1.9`、`holes_ms≈1.0`、`setto≈0.55`、`seed≈0.2`）；`obs_ms` 均摊 2.2~3.8ms；`zebra_ms≈1.5~3.2ms`；`gap_ms≈0.6~1.9ms`（`gap_contour≈0.3~1.0 + gap_map≈0.1~0.9`，探针≈0）；`ring≈0.2~0.7`；`mpc≈0.14`。
  - 用户决定暂不改视觉性能；若后续再做，优先 `cvtColor`/手写掩膜扫描/形态学、`measureGapEnd` 的 `CHAIN_APPROX_SIMPLE`、`zebra` 门控/降频（但用户之前对第 5 项斑马线里程门控表示先不动）。

## 四、其他已定位问题与上下文（下一窗口可能继续）

- **“电机轮速一直 500 左右”/实际跑轮速低**：
  - 保存参数（v15 seq247，S6/S7 备份）中 `yaw_kp=80.00`（默认6）、`yaw_ki=11.20`（默认2.5）、`gyro_kd=250.00`（默认10）、`nav1 k_psi=5.4/k_y=12.7/ff=2.0/heading_kp=0`、二圈 `k_psi=20/k_y=15`、环岛 Kp/Ki/Kd 也偏大；`diff_out_pct=70 / diff_in_pct=130`。
  - 录屏 `C:\Users\wangzhi\Desktop\截图\屏幕录制 2026-12-18 123426.mp4`（166s）显示实际跑时 `turn` 经常在 ±10000 饱和翻转，左右输出交替 `10000/0`；`pwm_base=9110`+`turn=-5577` 时按 `0.70/1.30` 差速公式得到外轮 `10000`（削顶）、内轮 `1860`，平均有效 PWM≈5930，轮速 478/391；台架 `k=1/1`、`turn=409`、`pwm_base=7902` 得到 7493/8311，空载轮速 843/907（台架分支不调用 `sync_track_all_slots/Car_SetDiffGains`，默认 1/1）。
  - 建议（尚未实施）：先把 Flash/菜单的 yaw Kp/Ki/Kd 回默认附近、差速系数改 100/100（或100/110）；可选在 `Task_Fsm.c` 混控里外轮将超 10000 时按余量同比缩 `turn_in/turn_out`；同时确认比赛 `speed_cmd` 是否被曲率限速降低、测地面直线满载最高速及电池电压。用户声称菜单目标一直是 800。
- **黄障碍识别有一点点晚**（未改代码）：
  - `run.sh` 默认 `VISION_OBSTACLE_EVERY=2`（最多晚 1 帧）+ `obstacle::Config.confirmationFrames=3`（首次命中后再等 2 帧才 `stable`），`img_handle` 只有 `primary.stable` 才发 `YellowObstacle`；F407 再需 `TRACK_YELLOW_CONFIRM_FRAMES=2`/`TRACK_OBS_APPROACH_FRAMES=2`。计划：黄色单独 `yellowConfirmationFrames=2`（红绿保持3），之后再看是否 `VISION_OBSTACLE_EVERY=1`；需要改配置/测试。
- **H21 SIL 参考**（当前未改动的 `CODE/Track_Fsm.c` 重新编 `build/libtrack_current.dll`，H21 中心线，pose_feed=False，50Hz/40ms，lookahead=230, heading_kp=10, car_accel=2.0）：
  - grip=11、lat_accel=10：finish 21.15s、official_avg 2.312m/s、max_e 0.0742m、off0、slip294；
  - lat_accel=11：20.62s、2.372m/s、max_e0.1113、off0；lat_accel=12+ 开始 off；17：max_e0.565、off1279。
  - 临时脚本 `build/run_h21_sil.py`、`build/libtrack_current.dll`（build 目录未跟踪）。
- 之前 gap/ring 参数（v15/v16）历史说明仍在旧提交里：当前板子参数区实际 `lap1=800, lap2=400, ring1=520, ring2=410, yellow=500, gap=495, gap_out_accel=20(0.20m/s²), ring_out_accel=60(默认0.60), yellow_offset=25cm, speed PID kp=22/ki=1/kd=0, a_lat=10.0`。

### 4.1 抓地 10 / 目标轮速 800 rpm / 均速 2.4 m/s 的 H21 SIL 推荐配置（2026-12-18）

- 测试方式：当前 `CODE/Track_Fsm.c` 重新编译 `build/libtrack_current.dll`，H21 地图，`grip=10 m/s²`，`rpm=800`，50 Hz 视觉 / 40 ms 延迟、`fixed_vision=True`、`set_pose_mode=False`（对应实车复合导航关闭的回退分支），视觉内切赛车线参考（`make_racing_path(gain=0.042, dmax=0.085)`，当前分支若无赛车线则中线理论极限仅 ~2.40 m/s）。
- 推荐参数：`lookahead=175 px`、`lat_accel=8.0 m/s²`、`heading_kp=14.0`、`car_accel=2.5`（仿真纵向模型）、`rpm=800`；`yaw_kp=5.0 / yaw_ki=2.5 / gyro_kd=3.0`（角速度内环 SIL 直接理想化为 ω 指令，取抓地10分支 7b5af51 的实车默认值）、速度 PID 保持板子现有或固件默认（SIL 不建模）。
- 结果：标称 finish≈20.34 s、official_avg≈2.404 m/s、off=0、max_e≈0.102 m、slip≈16；50 次起点扰动（横偏±4 cm、航向±0.12 rad，50Hz/40ms）全部 off=0，official_avg 2.399~2.411，max_e≤0.1032；固定压力（延迟30/50ms、40/45/55Hz、抓地9.5/10.5、横偏±5cm、航向±0.15）全部 off=0，最差 max_e≈0.1098、最低 avg≈2.387；30 次混合随机（40~55Hz/延迟30~50ms/抓地9.5~10.5/起点扰动）全部 off=0，avg 2.361~2.418，max_e≤0.1242。35Hz 低帧率+低抓地组合会偶发压线/off，若实车镜头仅约35fps 需适当降低 `lat_accel`（约7.0~7.5）换取余量。
- 关键提醒：当前板子 Flash 参数是 `lookahead=175`（已符合）、`ay_max=10.0`（建议降到8.0）、`heading_kp=0`（建议改14.0）、`yaw_kp=80/yaw_ki=11.2/gyro_kd=250`（严重偏大，建议恢复 `5.0/2.5/3.0` 或默认 `6.0/2.5/10.0`），差速 `diff_out=70/diff_in=130` 建议先回 `100/100`。当前分支视觉源码尚未包含 `feat/protocol-lap-sudoku` 上的内切赛车线（7b5af51 为 `d=clamp(0.060κ,±0.10m)`，0.20m 平滑），若保持纯中线，抓地10 下平均2.4 没有安全余量，需启用赛车线或降低目标均速。

### 4.2 速度混控修正版（`Task_Fsm.c/.h`，对应提交“速度混控修正版”）

- 背景：高速时外轮 `pwm_base + k_out*|turn|` 触顶 10000 被直接削掉，内轮仍按 `k_in*|turn|` 扣减，导致实际差速小于 `turn_out+turn_in`、平均 PWM 也被拉低；同时平均速度环积分限幅原为满量程 100%，容易在削顶时积分饱和。
- 本次改动：
  1. 平均速度环 `pid_avg` 积分限幅改为 **30% 满量程 = ±3000 PWM**（`TASK_AVG_PID_INTEGRAL_FRACTION=0.30f`，`TASK_AVG_PID_INTEGRAL_LIMIT_PWM=3000.0f`）。
  2. 高速前进分支（`avg_ref > TASK_INNER_REV_MAX_RPM` 且 `pwm_base >= TASK_BRAKE_MIX_THRESH_PWM`）：外轮 raw 超过 10000 的 `excess` 从内轮再扣掉，内轮钳到 0（不反转）；`pwm_base` PID 输出本身不改，实际差速恢复为 `turn_out + turn_in`，直到内轮到 0 的物理上限。
  3. 动态抗积分饱和：按当前 `turn_out_cap` 计算 `base_budget = 10000 - turn_out_cap`，再把 `pid_avg.integral` 限制到 `clamp(base_budget - (p_term+d_term+ff_term), 0, 3000)`（下限沿用 -3000），避免外轮削顶期间速度环积分继续顶高、出弯窜车。
  4. 差速系数清洗抽成 `sanitized_diff_gains()`，混控与积分预算共用同一份 `k_out/k_in`。
- 范围：仅改 `CODE/Task_Fsm.c/.h` 与 `Tests/test_car_core.c`、`Tests/test_car_race.c`；`Pid.c`、`Track_Fsm.c`、菜单/Flash/倒车/低速制动混控分支未改。
- 测试：核心用例新增外轮削顶内轮补偿（对称/非对称/内轮钳0）、固定积分限幅±3000、大 turn 动态预算 2000→3000 恢复；全量 host C 测试（core/fault_log/pid/vision/sudoku/menu/params/race/startup 0/1）通过。

### 4.3 视觉页控自动开关（STATUS flags bit7 `VISION_REQUEST`）

- F407（`Platform_Main.c`）：进入“发车页→发车控制”（`MENU_LAUNCH_CTRL`）自动请求开视觉；离开到其它页面自动关；在发车控制页按停车（UP 急停/蓝牙 STOP/完赛停车）关并锁存，仍留在该页也不会自动重开；重新进入该页、按“发车启动 OK”（重新请求并预备）或蓝牙/网页发车请求会清除锁存重新开。比赛中（`CAR_RUN`）始终保持请求=1。
- STATUS `flags` bit7 新增 `VISION_REQUEST`（`VISION_STATUS_FLAG_VISION_REQUEST`，`vision_link.hpp` 的 `VisionRequest=128`）；图像端解码已放开 bit7。
- 香橙派（`vision_inspection/vision/main.cpp`）：`--camera + --vision-uart` 时启用状态门控，开机不立即打开相机；保持 UART 监听，收到 STATUS bit7=1 才打开/恢复相机处理，bit7=0 释放相机并跳过发帧，只发相机状态 0；`run.sh --bg` 进程常驻，不杀进程。离线 `--image/--video` 和无 UART 模式保持原行为。
- 测试：`vision_inspection/tests/test_vision_link.cpp` 新增 bit7 解码用例并通过；F407 Keil 0 error/0 warning；host C 测试回归。香橙派需重新编译部署 `vision`（`bash run.sh` 会自动 build）才能生效。

## 五、下一步建议（给下一窗口）

1. 在 Keil 工程中编译当前未提交的 F407 改动（确认 0 Error/0 Warning），备份 S6/S7 参数区后只擦除固件扇区烧录；回读比对并确认参数区不变。
2. 硬件验证数独新流程：
   - 第 2 条斑马线进入二圈：先观察 `TRACK_SUDOKU_ENTRY_BACK` 是否按菜单「数独后退距离」（默认30cm；可设0关闭）后退，且 5s 寻板计时从后退结束才开始；
   - 漏块/无解：确认倒车目标轮速=菜单数独轮速（不再卡 80rpm）、车身用双边线 heading+lateral 摆正、看到斑马线后切 FWD 重新前进（且不误计圈）；
   - 核对状态页显示与 Flash v17 保存/加载（注意保存一次后从 v15 升 v17）。
3. 香橙派重新编译/部署 `完赛1.0` 视觉（仅需视觉构建，无需为视觉改 F407），确认日志恢复原格式。
4. 如用户继续处理“500rpm/实际轮速低”和“黄障碍晚”，按第四节方案先改参数验证（转向增益/差速），再决定是否改代码/重烧。
5. 可补 `Docs/PID_Storage.md` v17 说明；本次未改 `Docs/PID_Storage.md`。提交前不要带入 3 个 Keil/EIDE 元数据文件。
