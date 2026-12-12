#include "rune_projection.hpp"

#include "auto_buff/buff_types.hpp"
#include "rm_utils/algorithm/math_tools.hpp"
#include "rm_utils/algorithm/reprojection.hpp"

#include <Eigen/Geometry>
#include <cmath>

namespace auto_buff
{
auto RuneObservable::update(const RuneStateVector &state) -> void
{
    constexpr double kMinDepth = 0.1;

    const auto angle        = state[kA];
    const auto face_yaw     = state[kPsi];
    const auto center       = Eigen::Vector3d(state[kX], state[kY], state[kZ]);
    const auto R_rune2world = rune_face_to_world(face_yaw);

    // 投影使用相机到世界变换的逆变换，直接得到 OpenCV 相机坐标。
    const auto q_camera2world = Eigen::Quaterniond(T_camera2world.rotation());
    const auto q_world2camera = q_camera2world.conjugate();
    const auto t_camera2world = Eigen::Vector3d(T_camera2world.translation());

    for (int i = 0; i < kFeatureCount; ++i)
    {
        // R 沿法线向相机突出 0.1 m；五个板心绕局部 +Z 法线等间隔分布。
        const Eigen::Vector3d local = i == kFeatureIcon ? RunePagePoints::kIcon : rune_board_point(i - 1, angle);

        const Eigen::Vector3d world  = center + R_rune2world * local;
        const Eigen::Vector3d camera = q_world2camera * (world - t_camera2world);

        points_in_camera[i] = camera;

        // 无效点显式标为不可见，供后续关联跳过，不把 (0,0) 当作观测。
        if (camera.allFinite() && camera.z() > kMinDepth)
        {
            const auto projected = rm_utils::util::reproject_point(camera, camera_matrix, distort_coeffs);
            points_in_image[i]   = Eigen::Vector2d{projected.x, projected.y};
            visible[i]           = true;
        }
        else
        {
            points_in_image[i].setZero();
            visible[i] = false;
        }
    }
}

} // namespace auto_buff
