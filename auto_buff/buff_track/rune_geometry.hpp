#pragma once

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <numbers>

namespace auto_buff
{

// 能量机关物理尺寸常量，单位均为米。
constexpr auto kRuneGlobalRadius          = 0.7;  // 转动中心（R 标投影中心）到符板靶心的半径。
constexpr auto kRuneBullseyeRadius        = 0.15; // 符板靶心到上下左右四个十字端点的半径。
constexpr auto kRuneIconProminentDistance = 0.1;  // R 标相对符板平面朝向相机一侧突出的距离。

/**
 * @brief 计算第 slot 块符板靶心在符面局部坐标系下的三维坐标。
 * @param slot 板位编号，范围 [0, 4]，5 块板绕局部 +Z 轴按 72° 等间隔分布。
 * @param angle 第 0 号板当前的局部转角，单位 rad（为 0 时位于局部 -Y 正上方）。
 * @return 符面局部系（X 向右、Y 向下、Z 沿法线指向背面）下的三维坐标，单位米。
 */
inline auto rune_board_point(int slot, double angle) -> Eigen::Vector3d
{
    const auto alpha = angle + slot * 2.0 * std::numbers::pi / 5.0;
    return {kRuneGlobalRadius * std::sin(alpha), -kRuneGlobalRadius * std::cos(alpha), 0.0};
}

/**
 * @brief 计算符面局部坐标系到世界坐标系（X 前、Y 左、Z 上）的 3x3 旋转矩阵 R_rune2world。
 * @param face_yaw 符面背向法线（局部 +Z）在世界水平面内的偏航角，单位 rad。
 * @return 3x3 旋转矩阵 R_rune2world，满足 p_world = center_in_world + R_rune2world * p_local。
 */
inline auto rune_face_to_world(double face_yaw) -> Eigen::Matrix3d
{
    Eigen::Matrix3d zero;
    // clang-format off
    zero << 0,  0, 1,
           -1,  0, 0,
            0, -1, 0;
    // clang-format on
    return Eigen::AngleAxisd(face_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * zero;
}

// 单块符板 PnP 使用的 5 个局部三维模型点（符面局部系：X 右、Y 下、Z 指向背面，单位米）。
// 顺序固定为：R 标、上端点、左端点、下端点、右端点。
struct RunePagePoints
{
    inline static const Eigen::Vector3d kIcon{0.0, 0.0, -kRuneIconProminentDistance};
    inline static const Eigen::Vector3d kT{0.0, -kRuneGlobalRadius - kRuneBullseyeRadius, 0.0};
    inline static const Eigen::Vector3d kL{-kRuneBullseyeRadius, -kRuneGlobalRadius, 0.0};
    inline static const Eigen::Vector3d kB{0.0, -kRuneGlobalRadius + kRuneBullseyeRadius, 0.0};
    inline static const Eigen::Vector3d kR{+kRuneBullseyeRadius, -kRuneGlobalRadius, 0.0};

    inline static const std::array kPoints{kIcon, kT, kL, kB, kR};
};

} // namespace auto_buff
