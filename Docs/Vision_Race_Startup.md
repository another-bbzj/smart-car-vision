# 图像端正式跑启动指令（协议 v3 / 第二圈数独）

> 适用：香橙派 + 640×480 UVC 相机 + F407 UART4（115200）。
> 本版本已包含：STATUS v3（圈数/数独块掩码/里程）、F407 完全过线计圈、
> 数独块免 200 ms 时效与周期重发、第二圈数独区距离、斑马线只计圈不减速，
> 以及图像端航向/横向误差（TYPE=1 bit0/bit1）与赛道曲率（bit5）。
> 默认 `publishPose=true`；只想跑纯跟踪时加 `--no-pose`。
>
> **F407 与图像端必须同版烧录**：F407 现在发 44 字节 STATUS v3，旧图像端只认
> v1/v2 会把 STATUS 全部丢掉、永远不握手。回退时两端一起回退。

## 正式跑

```bash
./vision --camera 0 --camera-mjpg --camera-fps 30 \
  --mode hsv \
  --vehicle-point 320 513 \
  --lookahead 120 \
  --vision-uart /dev/ttyS5 \
  --race \
  --publish-curvature \
  --publish-elements \
  --cross-fill \
  --obstacle-every 1 \
  --sudoku-every 2 \
  --single-edge-trusted \
  --status
```

### 每个参数的含义

| 参数 | 当前值 | 说明 |
|---|---|---|
| `--camera 0` | 0 | V4L2 设备号；也可能是 1，用 `v4l2-ctl --list-devices` 确认 |
| `--camera-mjpg` | 开 | 必须加；YUYV 实测只有 15 fps，MJPG 才稳定 30 fps |
| `--camera-fps 30` | 30 | 这颗相机上限就是 30 fps，填 60 也不会更快 |
| `--mode hsv` | hsv | 环岛/十字/斑马线/数独都按 HSV 前端工作 |
| `--vehicle-point 320 513` | 320 513 | 鸟瞰车辆参考点；换相机/支架后必须重新标定 |
| `--lookahead 120` | 120 px | 预瞄距离；实际约 0.28 m，按赛道调 |
| `--vision-uart /dev/ttyS5` | ttyS5 | 按香橙派实际串口改；F407 UART4 PC10/PC11，115200 8N1 |
| `--race` | 开 | 等价于曲率 + 数独 + 路障检测全开 |
| `--publish-curvature` | 开 | 控制端发车要求曲率有效位，不能关 |
| `--publish-elements` | 开 | 环岛/十字等元素段继续发曲率（默认开） |
| `--cross-fill` | 开 | 十字补线（默认开） |
| `--obstacle-every 1` | 1 | 每帧做三色路障；想省 CPU 可改 2 |
| `--sudoku-every 2` | 2 | 每 2 帧做一次数独识别；识别吃力可改 3 |
| `--single-edge-trusted` | 开 | 单边补线按“实测曲率”发（不带 bit4）；不想让单边参与控制就去掉 |
| `--status` | 开 | 终端打印握手、帧率、数独块状态；正式跑也建议保留 |
| `--no-pose` | 不传 | 默认发 bit0/bit1/bit5；加它则退回只发曲率、不发道路位姿 |

### 第一圈不跑数独

F407 的 STATUS v3 会带回当前圈数。图像端只在 `lap >= 2` 时识别/发送数独，
第一圈可省下 ArUco + 36 格识别的 CPU。台架单独测数独时，不要加 `--vision-uart`
（没有 STATUS 就不门控），或让 F407 用 `TRACK_START_LAP=2` 直接按第二圈起步。

### 曝光

上面**没有** `--camera-exposure`，即保持相机自动曝光（正常曝光）。

只有在高速数独数字/标签明显拖影、识别率上不去时，才临时试：

```bash
--camera-exposure 25   # 25 × 0.1 ms = 2.5 ms 手动快门
```

加之前先确认画面亮度足够；锁定快门后自动增益可能把噪声放大。

### 启动后应看到

```text
[link] F407 state=BOUND session=0x........
[sudoku] tags=0,1,2,3
[sudoku] tile0 found cells=... conf=... streak=2/2 confirmed
...
fps=30 capture_ms=... processing_ms=... sudoku_ms=...
```

`BOUND` 之前不要发车；F407 发车页应显示“视觉: 已开启”。

## 需要按实车改的编译期常量（CODE/Track_Fsm.h）

| 常量 | 默认 | 用途 |
|---|---|---|
| `TRACK_START_LINE_OFFSET_M` | 0.0 | 起步点到起跑斑马线的距离 d0，米；终点里程兜底用 |
| `TRACK_ZEBRA_REAR_M` | 0.20 | 参考点到车尾最外沿，米；卷尺量 |
| `TRACK_ZEBRA_CROSS_MARGIN_M` | 0.05 | 完全过线余量，米 |
| `TRACK_ZEBRA_LAP2_RATIO` | 0.90 | 第二/第三次过线的最小圈长比例 |
| `TRACK_ZEBRA_SLOW_ENABLE` | 0 | 默认 0：斑马线只计圈，不减速 |
| `TRACK_SUDOKU_TRIGGER_DIST_M` | 1.60 | Tag 距离小于该值进入数独区，米 |
| `TRACK_SUDOKU_SPEED_MPS` | 0.35 | 数独区限速，m/s |
| `TRACK_SUDOKU_HOLD_DIST_M` | 1.00 | 数独区保持低速的里程，米 |

## 常用变体

```bash
# 只调视觉、不接车
./vision --camera 0 --camera-mjpg --status

# 录一份 CSV/PNG 回放（输出目录必须不存在）
./vision --camera 0 --camera-mjpg --vision-uart /dev/ttyS5 --race \
  --output /tmp/run-$(date +%s) --save-every 10

# 远程看图（占带宽/CPU，正式跑别开）
./vision --camera 0 --camera-mjpg --vision-uart /dev/ttyS5 --race --tcp --status
```
