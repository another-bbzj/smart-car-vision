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
// 只抑制相邻采样点中的孤立横向尖峰；不沿整条边线做大窗口平滑。
constexpr int kLateralMedianRadius = 1; // 1=3点中值滤波，0=关闭
constexpr float kLateralMedianMaxDeviationPx = 4.f; // 仅替换明显偏离中值的点
constexpr float kSampleSpacing = 5.f;
constexpr float kRoadHalfWidth = 96.f;

// 鸟瞰车辆参考点（像素）；当前调试默认值，实测后可由运行参数覆盖。
constexpr float kVehicleX = 320.f;
constexpr float kVehicleY = 513.f;

// 预瞄与局部道路几何默认参数
constexpr float kLookahead = 120.f; // 鸟瞰像素；按 0.00234 m/px 约 0.28 m（直道基准，急弯自动收缩）
constexpr float kLookaheadMin = 50.f;
constexpr float kLookaheadCurvatureGainPx = 45.f;
constexpr float kLookaheadSpeedGainPxPerMps = 15.f;
constexpr float kPurePursuitMaxCurvature = 18.f;
constexpr std::size_t kTrackCurvatureStride = 6;
constexpr std::size_t kTrackCurvatureMaxSamples = 20;
constexpr float kMetersPerPixel = 0.45/192.f;
constexpr float kWheelBaseMeters = 0.1625f; // 实测前轮中心至后轴中点轴距：16.25 cm
} // namespace config