#include "auto_buff/buff_track/rune_projection.hpp"

#include "auto_buff/buff_track/rune_geometry.hpp"
#include "rm_utils/algorithm/reprojection.hpp"

namespace auto_buff
{

auto project_rune_geometry(const Eigen::Vector3d &center_in_world, double face_yaw_in_world, double rotation_angle,
                           const cv::Mat &camera_matrix, const cv::Mat &distort_coeffs,
                           const Eigen::Isometry3d &T_camera2world) -> RuneProjection
{
    constexpr double kMinDepth = 0.1; // 相机前方最小有效光学深度（米），过滤相机背后或贴近镜头的无效点。

    // 符面局部系到世界系的 3x3 旋转矩阵。
    const Eigen::Matrix3d R_rune2world = rune_face_to_world(face_yaw_in_world);

    // 由相机到世界的刚体变换求逆：得到世界系到 OpenCV 相机系的旋转四元数，以及相机原点在世界系下的位置。
    const Eigen::Quaterniond q_camera2world(T_camera2world.rotation());
    const Eigen::Quaterniond q_world2camera = q_camera2world.conjugate();
    const Eigen::Vector3d t_camera2world(T_camera2world.translation());

    auto projection = RuneProjection{};

    for (int i = 0; i < RuneProjection::kFeatureCount; ++i)
    {
        // 0 号 R 标沿符面局部 +Z 向车方向凸出 0.1 米；1～5 号符板中心绕局部 +Z 轴等间隔分布。
        const Eigen::Vector3d point_in_rune =
            (i == RuneProjection::kFeatureIcon) ? RunePagePoints::kIcon : rune_board_point(i - 1, rotation_angle);

        const Eigen::Vector3d point_in_world  = center_in_world + R_rune2world * point_in_rune;
        const Eigen::Vector3d point_in_camera = q_world2camera * (point_in_world - t_camera2world);

        projection.points_in_camera[i] = point_in_camera;

        // 不可见点显式置零并标记 visible = false，下游关联直接跳过，不会把 (0, 0) 当成真实观测。
        if (point_in_camera.allFinite() && point_in_camera.z() > kMinDepth)
        {
            const auto pixel = rm_utils::util::reproject_point(point_in_camera, camera_matrix, distort_coeffs);

            projection.points_in_image[i] = Eigen::Vector2d{pixel.x, pixel.y};
            projection.visible[i]         = true;
        }
        else
        {
            projection.points_in_image[i].setZero();
            projection.visible[i] = false;
        }
    }

    return projection;
}

} // namespace auto_buff
