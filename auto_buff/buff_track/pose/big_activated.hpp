#pragma once

#include "auto_buff/buff_track/track_types.hpp"
#include "auto_buff/buff_types.hpp"

namespace auto_buff
{

/**
 * @brief 匹配大符激活灯臂轮廓，重建其对应靶心的原图像素位置。
 * @param arms 后端无关的二维灯臂提示点、R 提示、颜色和实测轮廓。
 * @param camera_matrix 原图相机内参，不是网络输入缩放后的内参。
 * @param distort_coeffs 相机畸变系数。
 * @param T_camera2world OpenCV 相机系到世界系的刚体变换，平移单位为米。
 * @param config 符面初始化及观测去重的几何门限。
 * @param pose 调用方已经求出的本帧符面位姿，避免在本函数内重复 PnP。
 * @param bullseyes 同帧符板观测；完整待击板用于求解符面，已有靶心用于去重。
 * @return 通过几何检查的靶心观测，附带匹配误差和支持比例；不生成四端点。
 * @note 相机和符面局部坐标均采用 X 向右、Y 向下、Z 向前/沿法线的右手轴序。
 */
std::vector<Board> reconstruct_big_activated(std::span<const LightArm> arms, const cv::Mat &camera_matrix,
                                             const cv::Mat &distort_coeffs, const Eigen::Isometry3d &T_camera2world,
                                             const RuneConfig &config, const RunePose &pose,
                                             std::span<const RuneBullseye> bullseyes);

} // namespace auto_buff
