#include "auto_buff/buff_track/track_types.hpp"
#include "rm_utils/algorithm/math_tools.hpp"

#include <Eigen/Geometry>
#include <cmath>
#include <numbers>
#include <ranges>

namespace auto_buff
{
// 原版运动积分及瞄准点几何。未来预测调用前先复制 RuneState。
// 对状态副本进行状态预测；跟踪器的 EKF 后验和协方差不受未来外推影响。
auto RuneState::transition(double seconds) -> void
{
    if (sine_valid)
    {
        // 对速度 v+a*sin(phase) 作解析积分，避免把当前瞬时角速度误当成未来恒速。
        const auto old_phase = sine_phase;

        sine_t += seconds;
        sine_phase += sine_omega * seconds;

        if (std::abs(sine_omega) > 1e-12)
        {
            rotation_angle += sine_v * seconds + sine_a / sine_omega * (std::cos(old_phase) - std::cos(sine_phase));
        }
        else
        {
            rotation_angle += rotation_speed * seconds;
        }

        rotation_speed = sine_v + sine_a * std::sin(sine_phase);
    }
    else
    {
        rotation_angle = rotation_angle + rotation_speed * seconds;
    }
}

/// 计算符面中心在世界坐标系下的坐标。
auto RuneState::center_in_world() const -> Eigen::Vector3d
{
    return {x, y, z};
}

/**
 * @param now 当前时间
 * @return 瞄准点列表
 */
auto RuneState::get_aimpoints(rm_utils::Timestamp now) const -> AimPoints
{
    // 正弦运动模型预热 6 秒，匀速运动模型预热 3 秒。
    const auto converge_duration = std::chrono::seconds{sine_valid ? 6 : 3};
    if (now - start_timestamp < converge_duration)
        return {};

    const auto r_face = rune_face_to_world(face_yaw);

    auto result = AimPoints{};
    for (const auto &[slot, is_inactive] : inactive | std::views::enumerate)
    {
        if (!is_inactive)
            continue;

        auto aimpoint = AimPoint{};
        {
            // 计算符板中心在世界坐标系下的坐标、速度和加速度。
            const auto alpha = rotation_angle + slot * 2.0 * std::numbers::pi / 5.0;
            const auto sin_a = std::sin(alpha);
            const auto cos_a = std::cos(alpha);

            // 符叶绕符面法线旋转（符中心静止、符面朝向固定）
            const auto omega     = rotation_speed;
            const auto alpha_acc = sine_valid ? sine_a * sine_omega * std::cos(sine_phase) : 0.0;

            const auto local   = rune_board_point(static_cast<int>(slot), rotation_angle);
            const auto local_v = Eigen::Vector3d{
                kRuneGlobalRadius * cos_a * omega,
                kRuneGlobalRadius * sin_a * omega,
                0.0,
            };
            const auto local_a = Eigen::Vector3d{
                kRuneGlobalRadius * cos_a * alpha_acc - kRuneGlobalRadius * sin_a * omega * omega,
                kRuneGlobalRadius * sin_a * alpha_acc + kRuneGlobalRadius * cos_a * omega * omega,
                0.0,
            };

            const auto world   = (Eigen::Vector3d{x, y, z} + r_face * local).eval();
            const auto world_v = (r_face * local_v).eval();
            const auto world_a = (r_face * local_a).eval();

            aimpoint = AimPoint{world};

            // 方向向量 d = world/|world| 的角速度 ω 与角加速度 α（射线假设）
            if (const auto distance = world.norm(); distance > 1e-6)
            {
                const auto ff_v = (world.cross(world_v) / (distance * distance)).eval();
                const auto ff_a = (world.cross(world_a) / (distance * distance) -
                                   ff_v * (2.0 * world.dot(world_v) / (distance * distance)))
                                      .eval();
                aimpoint.ff_v   = ff_v;
                aimpoint.ff_a   = ff_a;
            }
        }

        // 与 RMCS 保持一致：每次仅取遍历顺序中的首个待击板，不在此新增选板策略。
        result.emplace_back(aimpoint);
        break;
    }
    return result;
}

} // namespace auto_buff
