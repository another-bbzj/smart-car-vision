#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace axle_frenet {

struct Vec2 {
    float x = 0.f;
    float y = 0.f;
};

// 驱动轴正下方零盲区 Frenet 道路位姿与无偏曲率（兼容鸟瞰像素系：x 向右、y 向下，车头朝 -y）。
struct Pose {
    bool valid = false;
    bool circleFit = false;       // true=最小二乘圆弧反推，false=主轴直线反推
    float lateralMeters = 0.f;    // 车在中线左侧为正，单位 m（对齐 TYPE=1 v2 bit0）
    float headingRad = 0.f;       // 车头相对道路切向逆时针为正，单位 rad（对齐 TYPE=1 v2 bit1）
    float curvatureInvM = 0.f;    // 路径真实曲率（右转为正，供 mapRoadPose 取反成左正，bit5）
    float fitRmsPx = 0.f;         // 局部几何拟合残差 RMS，单位 px
};

namespace detail {

inline bool fitCircleKasa(const std::vector<Vec2>& rel, std::size_t n,
                          double& xc, double& yc, double& radiusPx, double& rmsPx) {
    if (n < 6) return false;
    double sx = 0.0, sy = 0.0, sxx = 0.0, syy = 0.0, sxy = 0.0;
    double sxxx = 0.0, syyy = 0.0, sxyy = 0.0, sxxy = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double x = rel[i].x;
        const double y = rel[i].y;
        const double x2 = x * x;
        const double y2 = y * y;
        sx += x; sy += y;
        sxx += x2; syy += y2; sxy += x * y;
        sxxx += x2 * x; syyy += y2 * y;
        sxyy += x * y2; sxxy += x2 * y;
    }
    const double dn = static_cast<double>(n);
    const double C = dn * sxx - sx * sx;
    const double D = dn * sxy - sx * sy;
    const double E = dn * (sxxx + sxyy) - (sxx + syy) * sx;
    const double G = dn * syy - sy * sy;
    const double H = dn * (sxxy + syyy) - (sxx + syy) * sy;
    const double denom = 2.0 * (C * G - D * D);
    if (!std::isfinite(denom) || std::abs(denom) < 1e-4) return false;

    xc = (E * G - H * D) / denom;
    yc = (C * H - D * E) / denom;
    if (!std::isfinite(xc) || !std::isfinite(yc)) return false;

    double sumR = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        sumR += std::hypot(rel[i].x - xc, rel[i].y - yc);
    }
    radiusPx = sumR / dn;
    if (!std::isfinite(radiusPx) || radiusPx < 35.0 || radiusPx > 3500.0) return false;

    double sumSq = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double err = std::hypot(rel[i].x - xc, rel[i].y - yc) - radiusPx;
        sumSq += err * err;
    }
    rmsPx = std::sqrt(sumSq / dn);
    return std::isfinite(rmsPx);
}

// 计算点列到最佳拟合直线的均方根垂直残差（用于圆弧 vs 直线模型选择，杜绝噪点直道误拟合成假圆）。
inline double lineFitRmsPx(const std::vector<Vec2>& rel, std::size_t n) {
    if (n < 3) return 0.0;
    double mx = 0.0, my = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        mx += rel[i].x;
        my += rel[i].y;
    }
    const double dn = static_cast<double>(n);
    mx /= dn;
    my /= dn;
    double sxx = 0.0, sxy = 0.0, syy = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double dx = rel[i].x - mx;
        const double dy = rel[i].y - my;
        sxx += dx * dx;
        sxy += dx * dy;
        syy += dy * dy;
    }
    const double lambdaMin = 0.5 * (sxx + syy - std::hypot(sxx - syy, 2.0 * sxy));
    return (lambdaMin > 0.0) ? std::sqrt(lambdaMin / dn) : 0.0;
}

// 计算折线转向方向：右转返回 +1，左转返回 -1（鸟瞰系 x 向右、y 向下，沿点序前行）。
inline double polylineTurnSign(const std::vector<Vec2>& rel, std::size_t n) {
    if (n < 5) return 0.0;
    const std::size_t stride = std::max<std::size_t>(2, n / 4);
    double sumCross = 0.0;
    int cnt = 0;
    for (std::size_t i = stride; i + stride < n; ++i) {
        const double v1x = rel[i].x - rel[i - stride].x;
        const double v1y = rel[i].y - rel[i - stride].y;
        const double v2x = rel[i + stride].x - rel[i].x;
        const double v2y = rel[i + stride].y - rel[i].y;
        sumCross += v1x * v2y - v1y * v2x;
        ++cnt;
    }
    if (cnt == 0 || std::abs(sumCross) < 1e-3) return 0.0;
    return (sumCross > 0.0) ? +1.0 : -1.0;
}

// 最小二乘直线主轴反推至驱动轴 (0, 0)，彻底消除车底盲区带来的横向偏移投影误差。
inline Pose fitLineToAxle(const std::vector<Vec2>& rel, std::size_t n, float metersPerPixel) {
    Pose out;
    if (n < 2) return out;
    double mx = 0.0, my = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        mx += rel[i].x;
        my += rel[i].y;
    }
    const double dn = static_cast<double>(n);
    mx /= dn;
    my /= dn;

    double sxx = 0.0, sxy = 0.0, syy = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double dx = rel[i].x - mx;
        const double dy = rel[i].y - my;
        sxx += dx * dx;
        sxy += dx * dy;
        syy += dy * dy;
    }
    // 2x2 对称协方差矩阵最大特征值对应主切向量
    const double trace = sxx + syy;
    const double diff = sxx - syy;
    const double root = std::hypot(diff, 2.0 * sxy);
    const double lambdaMax = 0.5 * (trace + root);
    double tx = 0.0, ty = -1.0;
    if (std::abs(sxy) > 1e-9 || std::abs(lambdaMax - sxx) > 1e-9) {
        tx = sxy;
        ty = lambdaMax - sxx;
        if (std::hypot(tx, ty) < 1e-9) {
            tx = lambdaMax - syy;
            ty = sxy;
        }
    } else {
        tx = (sxx >= syy) ? 1.0 : 0.0;
        ty = (sxx >= syy) ? 0.0 : -1.0;
    }
    const double tLen = std::hypot(tx, ty);
    if (tLen < 1e-9) return out;
    tx /= tLen;
    ty /= tLen;

    // 按折线实际行进方向定向（从 rel[0] 指向 rel[n-1]）
    const double dirX = rel[n - 1].x - rel[0].x;
    const double dirY = rel[n - 1].y - rel[0].y;
    if (tx * dirX + ty * dirY < 0.0) {
        tx = -tx;
        ty = -ty;
    }
    if (ty > 0.2) return out;

    double sumSq = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double rx = rel[i].x - mx;
        const double ry = rel[i].y - my;
        const double perp = rx * (-ty) + ry * tx;
        sumSq += perp * perp;
    }

    out.lateralMeters = static_cast<float>((mx * (-ty) + my * tx) * metersPerPixel);
    out.headingRad = static_cast<float>(std::atan2(tx, -ty));
    out.curvatureInvM = 0.f;
    out.fitRmsPx = static_cast<float>(std::sqrt(sumSq / dn));
    out.circleFit = false;
    out.valid = std::isfinite(out.lateralMeters) && std::isfinite(out.headingRad);
    return out;
}

} // namespace detail

// 对任意点列（支持 cv::Point2f 或 Vec2）执行“局部圆弧拟合 + 驱动轴反推”：
//   1) 环岛/弯道中线先用 Kasa 最小二乘拟合圆心 (xc, yc) 与半径 R，把驱动轴直接投影到圆上，
//      得到严格零盲区偏置的 (lateralMeters, headingRad) 与无噪真实曲率 1/R；
//   2) 遇到直道（大半径）或拟合残差偏大的直弯过渡段，先收缩到近端窗口重试圆拟合，
//      仍非圆弧则回退最小二乘直线反推至驱动轴，保证全赛道无突变、零稳态内切。
template <typename PointT>
inline Pose estimatePose(const std::vector<PointT>& center,
                         float vehicleX, float vehicleY,
                         float metersPerPixel,
                         std::size_t maxPoints = 36) {
    Pose out;
    if (center.size() < 4 || !std::isfinite(metersPerPixel) || metersPerPixel <= 0.f ||
        !std::isfinite(vehicleX) || !std::isfinite(vehicleY)) {
        return out;
    }

    const std::size_t nFull = std::min(center.size(), std::max<std::size_t>(6, maxPoints));
    std::vector<Vec2> rel;
    rel.reserve(nFull);
    for (std::size_t i = 0; i < nFull; ++i) {
        const float rx = static_cast<float>(center[i].x) - vehicleX;
        const float ry = static_cast<float>(center[i].y) - vehicleY;
        if (std::isfinite(rx) && std::isfinite(ry)) {
            rel.push_back({rx, ry});
        }
    }
    if (rel.size() < 4) return out;

    auto tryCircleWindow = [&](std::size_t win, double maxRmsPx, Pose& dst) -> bool {
        if (rel.size() < win || win < 6) return false;
        const double lineRms = detail::lineFitRmsPx(rel, win);
        if (lineRms < 0.35) return false;
        double xc = 0.0, yc = 0.0, Rpx = 0.0, rmsPx = 0.0;
        if (!detail::fitCircleKasa(rel, win, xc, yc, Rpx, rmsPx)) return false;
        if (rmsPx > maxRmsPx) return false;
        // 圆弧模型必须显著优于直线拟合（防噪点直道误拟合假圆，同时放行所有真实缓/中/急弯）
        if (rmsPx > 0.78 * lineRms) return false;
        if (lineRms < 1.35 && rmsPx > 0.25 * lineRms) return false;

        // 曲率极小（半径 > 5.5 m）说明基本为直道，交给直线反推更稳
        const double radiusM = Rpx * static_cast<double>(metersPerPixel);
        if (radiusM > 5.5) return false;

        const double distToCenter = std::hypot(xc, yc);
        if (distToCenter < 0.25 * Rpx || distToCenter > 2.5 * Rpx) return false;

        double turnSign = detail::polylineTurnSign(rel, win);
        if (turnSign == 0.0) {
            turnSign = (xc >= 0.0) ? +1.0 : -1.0;
        } else {
            // 校验圆心必须落在折线转向内侧（防止拟合出反向伪圆）
            const double ux0 = (rel[0].x - xc) / Rpx;
            const double uy0 = (rel[0].y - yc) / Rpx;
            const double tx0 = -turnSign * uy0;
            const double ty0 = +turnSign * ux0;
            const double dirX = rel[win - 1].x - rel[0].x;
            const double dirY = rel[win - 1].y - rel[0].y;
            if (tx0 * dirX + ty0 * dirY <= 0.0) return false;
        }

        // 车辆驱动轴 (0, 0) 相对圆心的单位径向向量 u = (-xc, -yc) / d
        const double ux = -xc / distToCenter;
        const double uy = -yc / distToCenter;
        // 统一精确切向公式：右转(+1) -> (-uy, +ux)，左转(-1) -> (+uy, -ux)
        const double tx = -turnSign * uy;
        const double ty = +turnSign * ux;
        if (ty > -0.15) return false; // 夹角超过 ~81° 时放弃圆弧反推

        // 统一精确横向偏差公式（左正）：turnSign * (d - R)
        const double latPx = turnSign * (distToCenter - Rpx);
        const double invM = turnSign / radiusM;
        if (!std::isfinite(latPx) || !std::isfinite(invM) || std::abs(invM) > 15.0) return false;

        dst.lateralMeters = static_cast<float>(latPx * static_cast<double>(metersPerPixel));
        dst.headingRad = static_cast<float>(std::atan2(tx, -ty));
        dst.curvatureInvM = static_cast<float>(invM);
        dst.fitRmsPx = static_cast<float>(rmsPx);
        dst.circleFit = true;
        dst.valid = std::isfinite(dst.lateralMeters) && std::isfinite(dst.headingRad);
        return dst.valid;
    };

    // 三级渐进拟合窗：优先 36 点（~42 cm，弓高翻倍、中缓弯曲率噪方差降 6~8 倍），
    // 直弯过渡段依次缩窗至 22 / 14 点，避免过早退回直线导致弯道曲率归零。
    if (tryCircleWindow(rel.size(), 7.0, out)) return out;
    if (rel.size() > 22 && tryCircleWindow(22, 5.0, out)) return out;
    if (rel.size() > 14 && tryCircleWindow(14, 3.8, out)) return out;

    // 直线反推至驱动轴（近端最多 16 点，避免远处入弯提前扭歪直道切线）
    return detail::fitLineToAxle(rel, std::min<std::size_t>(rel.size(), 16), metersPerPixel);
}

} // namespace axle_frenet
