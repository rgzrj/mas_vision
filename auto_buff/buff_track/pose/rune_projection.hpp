#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include <array>

namespace auto_buff
{

using RuneStateVector      = Eigen::Matrix<double, 6, 1>; // [x,y,z,角速度,转角,符面偏航]，米、秒、弧度。
inline constexpr auto kX   = 0;
inline constexpr auto kY   = 1;
inline constexpr auto kZ   = 2;
inline constexpr auto kW   = 3;
inline constexpr auto kA   = 4;
inline constexpr auto kPsi = 5;

// 0 为 R，1～5 为符板中心；pose 和 track 使用完全相同的几何投影。
struct RuneObservable
{
    cv::Mat camera_matrix;
    cv::Mat distort_coeffs;
    Eigen::Isometry3d T_camera2world = Eigen::Isometry3d::Identity();

    static constexpr int kFeatureIcon  = 0; // R旋转中心
    static constexpr int kFeatureCount = 6; // 总特征数量：R点 + 5个符板图标，合计6个

    std::array<Eigen::Vector2d, kFeatureCount> points_in_image;  // 原图像素；不可见点置零。
    std::array<Eigen::Vector3d, kFeatureCount> points_in_camera; // OpenCV 右/下/前相机系，单位米。
    std::array<bool, kFeatureCount> visible;                     // 投影有效且光学深度大于 0.1 m。

    /**
     * @brief 从状态和相机变换刷新 R 与五个符板中心的投影。
     * @param state 当前六维状态 [x,y,z,角速度,转角,符面偏航]，单位为米、秒和弧度。
     * @note 只刷新投影缓存，不校正或预测状态。
     */
    auto update(const RuneStateVector &state) noexcept -> void;
};

} // namespace auto_buff
