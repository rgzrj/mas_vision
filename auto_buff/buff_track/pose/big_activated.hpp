#pragma once

#include "auto_buff/buff_track/pose/rune_pose.hpp"
#include "auto_buff/buff_track/rune_config.hpp"
#include "auto_buff/buff_types.hpp"

#include <Eigen/Geometry>
#include <opencv2/core/mat.hpp>

#include <span>
#include <vector>

namespace auto_buff
{

/**
 * @brief 将三维灯臂模型投影去匹配实测灯臂轮廓，反解大符已激活靶心在原图上的像素位置。
 * @param arms 二维灯臂提示点、R 标提示、颜色及实测外轮廓。
 * @param camera_matrix 原图尺度下的 3x3 相机内参矩阵（CV_64F，非网络缩放尺寸）。
 * @param distort_coeffs 1x5 相机畸变系数矩阵（CV_64F）。
 * @param T_camera2world OpenCV 相机系到世界系的刚体变换（旋转 + 平移，平移单位米）。
 * @param config 符面中心门限及板心去重像素门限。
 * @param pose 调用方已求出的本帧神符世界系位姿（复用位姿，不在函数内重复求 PnP）。
 * @param bullseyes 同帧已有的符板观测，用于避免与直接检出的靶心重复。
 * @return 通过轮廓支持度与误差检验的靶心观测（仅含靶心与拟合诊断，不含四臂端点）。
 */
std::vector<Board> reconstruct_big_activated(std::span<const LightArm> arms, const cv::Mat &camera_matrix,
                                             const cv::Mat &distort_coeffs, const Eigen::Isometry3d &T_camera2world,
                                             const RuneConfig &config, const RunePose &pose,
                                             std::span<const RuneBullseye> bullseyes);

} // namespace auto_buff
