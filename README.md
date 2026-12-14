# smart-car-vision



*东北大学秦皇岛分校智能车实验室 · NEUQ Smartcar*

当前固件支持 **车载按键自主比赛和蓝牙台架调试**。香橙派视觉程序在 `vision_inspection/vision`，STM32 执行左右轮速度闭环和赛项动作。编译、发车、回放、实测参数回填及现场未公布项目见 [比赛交接文档](Docs/Race_Handover.md)。

与图像组联调请先阅读 [vision1.2 视觉组交接文档](Docs/Vision12_Handover.md)，包含四个 3×3 数独子块的编号、串口协议、运行入口和验收步骤。

控制开发人员协作请阅读 [下位机控制代码开发交接](Docs/Control_Development_Handover.md)，包含代码地图、调度与接口、硬件资源、比赛状态机、测试和后续任务。菜单按“分类 → 子页/条目 → 详情/动作”三级组织，全部 84 项参数可掉电保存，操作见 [参数掉电保存](Docs/PID_Storage.md)。

接线、编译烧录、蓝牙配对和首次校准见 [蓝牙小车使用说明](Docs/Bluetooth_Car.md)（历史页面，硬件接线仍有效）；网页调试台见 [新版调试台说明](Tools/car_console_README.md)。启动主机参考工具：

```powershell
python -m pip install -r Tools/requirements-car.txt
python Tools/car_host.py
```

底盘硬件与 PID 参数在 `CODE/Board_Config.h`，轮径、轮距、赛道里程、绕障方向及练习终点在 `CODE/Track_Fsm.h`。

## VSCode + EIDE 编译

仓库根目录已自带 EIDE 工程（`.eide/eide.yml`），**克隆后不需要再从 Keil 导入**：

1. 在 VSCode 安装 **EIDE** 扩展（`cl.eide`）。
2. 安装 Keil MDK（ARMCC 5），在 EIDE 设置里选中 AC5 工具链。
3. 直接用 VSCode 打开仓库根目录——文件树中可以直接看到 `CODE/`、`Library/`、`User/`、`MDK-ARM/`；EIDE 会自动识别根目录的 `.eide/eide.yml`。
4. 在 EIDE 项目视图选择目标 `NEUQ_STM32F407VET6_Opensource_Library`，点击 Build（或 `Ctrl+Shift+B` 的 EIDE build 任务）。
5. 构建产物在 `build/NEUQ_STM32F407VET6_Opensource_Library/`，可用 ST-Link/J-Link 烧录。

`MDK-ARM/` 仍保留 Keil 工程（`.uvprojx`）以及一份同步的 EIDE 工程；习惯打开 `MDK-ARM` 目录时也能直接编译。EIDE 工程使用 AC5，包含全部 `CODE/` 下的 `.c` 文件；代码区（OCR_RVCT4）限制前 256 KB，PID 参数区固定在 `0x08040000` 的 S6/S7 扇区。

也可双击 `Tools/car_console.bat` 使用网页调试台（Python 3.8+、桌面版 Edge/Chrome，无需额外 Python 依赖）。启动器默认用 Chrome 打开本机页面（未安装时回退 Edge）；在 Windows 配对蓝牙后选择出站 SPP 串口，保持默认 9600（与固件一致）并等待停止回传。页面提供台架速度/曲率控制、自动发车、与 LCD 菜单同源的 84 项参数编辑、实时转速/PWM 分解/曲率/角速度、三张滚动图和 Flash 保存；旧版的手动驾驶、自动整定和稳定点记录已移除。网页的蓝牙连接独立于 BAT 服务，结束时先在网页断开。用法见 [新版调试台说明](Tools/car_console_README.md)。

**在线版（无需下载、无需 Python）：** <https://another-bbzj.github.io/smart-car-bluetooth/> —— 桌面版 Chrome/Edge 117+ 打开，串口权限在各自电脑上授权。

独立的 UART4 视觉串口使用 PC10/PC11，115200。比赛模式消费道路曲率、赛道元素、路障距离及四份数独子块。帧格式和 Python 参考发送器见 [图像通信接口](Docs/Vision_Interface.md)。

速度控制已加入实际采样时间、测量微分滤波、抗积分饱和、可标定前馈和双轮共享进度的加速度/加加速度受限参考，详见[速度控制升级](Docs/Speed_Control_Upgrade.md)。尚未进行实车高速过弯验证。

## 项目贡献者

- [邹俊（another-bbzj）](https://github.com/another-bbzj)

依赖库原有版权与许可声明保留在对应源码中。
