#pragma once

#include <cstddef>

namespace config {

// 阶段参数总览：输入几何约定、边线采样尺度和预瞄/车辆模型常量。
// 这些值沿用考核项目；换相机安装或镜头后需重新标定。
// 输入图像尺寸
constexpr int kInputWidth = 640;
constexpr int kInputHeight = 480;

// 迷宫巡线
constexpr int kMazeBlockSize = 7;
constexpr int kMazeClipValue = 0;
constexpr int kMazeStartDirection = 0;
constexpr int kMazeStallLimit = 50;

// 鸟瞰边线处理
constexpr int kSmoothRadius = 2;
// 控制中线内推时的切向估计跨度（采样点数，1 点 = kSampleSpacing = 5 px）。
// 2 点跨度对掩膜上 1~3 px 的黑胶带/接缝缺口过于敏感：切向被扭转 10°+，
// 内推 96 px 后放大成 15~20 px 的沿车道跳变（PP 曲率尖峰、预瞄点回卷）。
// 6 点跨度（±30 px）在圆弯上与 2 点等价，却能把缺口引起的法向抖动压到约 1/3。
constexpr int kCenterTangentSpan = 6;
// 弯道速度分档阈值（与 F407 Track_Fsm.h 的 0.50/1.20 对齐）：
//   直道 |κ|<0.50；缓弯 0.50≤|κ|<1.20；急弯 |κ|≥1.20。
constexpr float kCurveBandGentleMinInvM = 0.50f;
constexpr float kCurveBandSharpMinInvM = 1.20f;
// 急弯（|κ|≥1.20）优先内边线；缓弯/直道用几何中点中线，让车头平行中线、车身居中。
constexpr float kCurveInnerMinInvM = kCurveBandSharpMinInvM;
// 只抑制相邻采样点中的孤立横向尖峰；不沿整条边线做大窗口平滑。
constexpr int kLateralMedianRadius = 1; // 1=3点中值滤波，0=关闭
constexpr float kLateralMedianMaxDeviationPx = 4.f; // 仅替换明显偏离中值的点
constexpr float kSampleSpacing = 5.f;
constexpr float kRoadHalfWidth = 96.f;

// 鸟瞰车辆参考点（像素）；当前调试默认值，实测后可由运行参数覆盖。
constexpr float kVehicleX = 315.f;
constexpr float kVehicleY = 510.f;

// 预瞄
constexpr float kLookahead = 200.f; // 鸟瞰像素；按 0.00234 m/px 约 0.47 m（未收到 STATUS 时的兜底，与一圈实车预瞄一致）
constexpr float kMetersPerPixel = 0.45/192.f;
constexpr float kWheelBaseMeters = 0.1625f; // 实测前轮中心至后轴中点轴距：16.25 cm
} // namespace config