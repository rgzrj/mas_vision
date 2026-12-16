#pragma once

#include "auto_buff/buff_track/rune_config.hpp"
#include "auto_buff/buff_types.hpp"

#include <Eigen/Geometry>
#include <opencv2/core/mat.hpp>

#include <optional>
#include <span>

namespace auto_buff
{

// 单帧 PnP 求出的神符空间初始位姿（无状态几何解，供 EKF 建初值和灯臂轮廓重建使用）。
struct RunePose
{
    Eigen::Vector3d center_in_world; // 神符转动中心在世界系（X 前、Y 左、Z 上）下的三维坐标，单位米。
    double face_yaw_in_world;        // 符面背向法线在世界水平面内的偏航角，单位 rad。
    double rotation_angle;           // 被选作种子的待击板在符面局部系下的当前转角，单位 rad。
    cv::Point2d icon_pixel;          // 被选中 R 标的原图像素坐标，用于 EKF 首帧校正。
    cv::Point2d seed_pixel;          // 被选中待击板靶心的原图像素坐标，用于 EKF 首帧校正。
};

/**
 * @brief 遍历 R 标 × 待击板候选组合，通过五点 PnP 与五板空间布局检验选出最优初始位姿。
 * @param config 初始化重投影误差、符面倾角及板心关联门限。
 * @param camera_matrix 原图尺度下的 3x3 相机内参矩阵（CV_64F）。
 * @param distort_coeffs 1x5 相机畸变系数矩阵（CV_64F）。
 * @param T_camera2world OpenCV 相机系到世界系的刚体变换（3x3 旋转 + 三维平移，平移单位米）。
 * @param icons 本帧全部 R 标候选（原图像素坐标）。
 * @param bullseyes 本帧全部符板观测；仅四端点完整的待击板可作为 PnP 种子。
 * @return 满足全部几何约束时返回世界系符面位姿，否则返回 std::nullopt。
 */
auto solve_rune_pose(const RuneConfig &config, const cv::Mat &camera_matrix, const cv::Mat &distort_coeffs,
                     const Eigen::Isometry3d &T_camera2world, std::span<const RuneIcon> icons,
                     std::span<const RuneBullseye> bullseyes) -> std::optional<RunePose>;

} // namespace auto_buff
