#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core/mat.hpp>

#include <array>

namespace auto_buff
{

// 神符 6 个几何特征点（0 号 R 标 + 1～5 号符板中心）在当前相机视角下的投影结果。
struct RuneProjection
{
    static constexpr int kFeatureIcon  = 0; // 0 号槽位：R 标旋转中心。
    static constexpr int kFeatureCount = 6; // 总特征数：1 个 R 标 + 5 个符板中心。

    // 各特征在原图中的像素坐标 (u, v)；不可见时置为 (0, 0)。
    std::array<Eigen::Vector2d, kFeatureCount> points_in_image{};

    // 各特征在 OpenCV 相机系（X 右、Y 下、Z 前）下的三维坐标，单位米。
    std::array<Eigen::Vector3d, kFeatureCount> points_in_camera{};

    // 该特征是否可见（相机系坐标有限，且相机前方 Z 深度大于 0.1 米）。
    std::array<bool, kFeatureCount> visible{};
};

/**
 * @brief 把神符的 R 标和 5 个符板中心从世界系投影到当前相机图像（pose、track、predict 共用同一套几何投影）。
 * @param center_in_world   神符旋转中心在世界系（X 前、Y 左、Z 上）下的三维坐标，单位米。
 * @param face_yaw_in_world 符面背向法线在世界系水平面内的偏航角，单位弧度。
 * @param rotation_angle    0 号符板相对局部水平轴的当前转角，单位弧度。
 * @param camera_matrix     原图尺度下的 3x3 相机内参矩阵（CV_64F）。
 * @param distort_coeffs    1x5 相机畸变系数矩阵（CV_64F）。
 * @param T_camera2world    OpenCV 相机系（X 右、Y 下、Z 前）到世界系的刚体变换（旋转 + 平移，单位米）。
 * @return 包含 6 个特征的图像像素坐标、相机系三维坐标与可见性标志的纯值结果。
 */
auto project_rune_geometry(const Eigen::Vector3d &center_in_world, double face_yaw_in_world, double rotation_angle,
                           const cv::Mat &camera_matrix, const cv::Mat &distort_coeffs,
                           const Eigen::Isometry3d &T_camera2world) -> RuneProjection;

} // namespace auto_buff
