# 蓝牙差速车调试台（新版）

用桌面版 Chrome / Edge，通过 **Web Serial + 经典蓝牙 SPP** 连接小车，替代 LCD 菜单做台架调参与实时观测。

**在线版：** <https://another-bbzj.github.io/smart-car-bluetooth/>（只需浏览器）

## 文件

| 文件 | 用途 |
|---|---|
| `car_console.html` | 页面本体，CSS/JS 全部内嵌，无外部依赖 |
| `car_console.bat` | Windows 启动器：起本地服务并自动打开 Chrome/Edge |
| `car_console_server.py` | 本地 HTTP 服务（仅 Python 标准库），bat 会调用它 |

## 功能

- **台架控制**（CMD 9 子命令 2）：速度 0–900 rpm、曲率 ±15 /m，走与自动完赛相同的完整差速链路；启用时自动先 ARM。
- **自动发车**（CMD 10）：预备/取消，显示 A9 的发车条件、握手阶段、元素与 3 帧确认。
- **参数编辑器**（CMD 11/12/13）：与 LCD 菜单同源的 **90 项**参数，连接时自动全量拉取；修改即下发，可一键保存到 Flash（仅 STOP）。
- **实时数值**：左右轮转速、`pwm_base`、`turn_pwm`、左右 PWM 输出、曲率（κ_target/κ_far/κ_cmd/κ_track）、角速度（ω_ref/ω_gyro/ω_cmd）。
- **三张 10 秒滚动图**：转速、PWM 分解（AA）、曲率与角速度（A7）。
- 连接日志。

## 协议

**下行**：`C3 3C CMD LEN DATA CRC8`。使用命令 1 ARM、2 STOP、5 HEARTBEAT、9 YAW（子命令 2 台架）、10 AUTOLAUNCH、11 PARAM_WRITE、12 PARAM_READ、13 PARAM_SAVE。

**上行**：首字节为帧号、末字节 XOR。
- `A5` 转速 100 Hz、`A6` 位置 20 Hz（页面暂不显示）
- `A7` 曲率/角速度诊断 2 Hz（κ_far 复用原 κ_shaped 槽位）
- `A8` 偏航率数据流（开启时独占）
- `A9` 发车状态
- `AA` PWM 分解 20 Hz：`output[0] / output[1] / pwm_base / turn_pwm`
- `AB` 参数回送（按需，7 字节）

## 快速开始

1. Windows 配对 `JDY-31-SPP`（PIN `1234`）。
2. 双击 `car_console.bat`（需 Python 3.8+），或直接用 Chrome/Edge 打开 `car_console.html`。
3. 选择波特率并连接出站 COM 口。**默认 9600，与固件 `BOARD_UART_BT_BAUD` 一致**；要用 115200 全速遥测，必须同时修改固件和 JDY-31 模块波特率。
4. 连接后自动拉取全部参数；等待 “90/90”。
5. 台架：设置速度/曲率 → “启用台架”；“停止”等同 CMD 2 急停。
6. 调参后在 STOP 状态点“保存到 Flash”。

## 已移除的旧功能

WASD/摇杆手动驾驶、开环自动整定（FOPDT/IMC）、稳定点记录与 CSV 导出已从本页移除；固件的 CMD 6 开环阶跃仍保留，可用其他脚本调用。

## 测试

`Tests/test_car_console.cjs` 直接运行页面内联脚本，覆盖帧黄金向量、A5/A7/AA/AB 解析、参数节流、台架/发车/保存门控等：

```
node --test Tests/test_car_console.cjs
```
