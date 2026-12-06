#pragma once
#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <span>
#include <vector>

namespace rm_utils::util
{

// 输入点必须位于 OpenCV 相机坐标系；这里只应用相机内参和畸变，不判断可见性。
std::vector<cv::Point2d> reproject_points(std::span<const cv::Point3d> points, const cv::Mat &camera_matrix,
                                          const cv::Mat &distort_coeffs);
cv::Point2d reproject_point(const Eigen::Vector3d &point, const cv::Mat &camera_matrix,
                            const cv::Mat &distort_coeffs);

} // namespace rm_utils::util
