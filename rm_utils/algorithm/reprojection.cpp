#include "reprojection.hpp"
#include <opencv2/calib3d.hpp>
#include <array>

namespace rm_utils::util
{

std::vector<cv::Point2d> reproject_points(std::span<const cv::Point3d> points, const cv::Mat &camera_matrix,
                                          const cv::Mat &distort_coeffs)
{
    std::vector<cv::Point2d> pixels;
    cv::projectPoints(std::vector<cv::Point3d>(points.begin(), points.end()), cv::Vec3d{}, cv::Vec3d{}, camera_matrix,
                      distort_coeffs, pixels);
    return pixels;
}

cv::Point2d reproject_point(const Eigen::Vector3d &point, const cv::Mat &camera_matrix,
                            const cv::Mat &distort_coeffs)
{
    const std::array<cv::Point3d, 1> points{{{point.x(), point.y(), point.z()}}};
    return reproject_points(points, camera_matrix, distort_coeffs).front();
}

} // namespace rm_utils::util
