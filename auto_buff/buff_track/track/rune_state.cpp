#include "auto_buff/buff_track/track/rune_state.hpp"

#include "auto_buff/buff_track/rune_geometry.hpp"
#include "rm_utils/algorithm/math_tools.hpp"

#include <Eigen/Geometry>

#include <cmath>
#include <numbers>
#include <ranges>

namespace auto_buff
{

// 在状态副本上向未来积分推进转角与角速度；不影响跟踪器内部持有的 EKF 后验与协方差。
auto RuneState::transition(double seconds) -> void
{
    if (sine_valid)
    {
        // 对角速度 v + a * sin(phase) 做解析积分，避免把当前瞬时角速度误当作未来恒定转速。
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

auto RuneState::center_in_world() const -> Eigen::Vector3d
{
    return {x, y, z};
}

auto RuneState::get_aimpoints(rm_utils::Timestamp now) const -> AimPoints
{
    // 正弦模型需预热 6 秒，匀速模型需预热 3 秒。
    const auto converge_duration = std::chrono::seconds{sine_valid ? 6 : 3};
    if (now - start_timestamp < converge_duration)
        return {};

    // 符面局部系到世界系的 3x3 旋转矩阵 R_rune2world。
    const auto r_face = rune_face_to_world(face_yaw);

    auto result = AimPoints{};
    for (const auto &[slot, is_inactive] : inactive | std::views::enumerate)
    {
        if (!is_inactive)
            continue;

        // 符板绕符面法线转动（符中心静止、符面朝向固定），将局部板心变换到世界系。
        const auto local = rune_board_point(static_cast<int>(slot), rotation_angle);
        const auto world = (Eigen::Vector3d{x, y, z} + r_face * local).eval();
        auto aimpoint    = AimPoint{world};

        // [已禁用] RMCS 方向前馈 ff_v/ff_a：瞄准射线方向的角速度/角加速度。
        // 当前串口协议只发 yaw/pitch/should_shoot，电控未消费前馈，暂停计算以免每帧空算。
        // 待协议扩展并由电控作为速度/加速度前馈接入后，恢复以下计算（含 local_v/local_a/world_v/world_a）。
        // const auto alpha     = rotation_angle + slot * 2.0 * std::numbers::pi / 5.0;
        // const auto sin_a     = std::sin(alpha);
        // const auto cos_a     = std::cos(alpha);
        // const auto omega     = rotation_speed;
        // const auto alpha_acc = sine_valid ? sine_a * sine_omega * std::cos(sine_phase) : 0.0;
        // const auto local_v   = Eigen::Vector3d{kRuneGlobalRadius * cos_a * omega,
        //                                      kRuneGlobalRadius * sin_a * omega, 0.0};
        // const auto local_a   = Eigen::Vector3d{
        //     kRuneGlobalRadius * cos_a * alpha_acc - kRuneGlobalRadius * sin_a * omega * omega,
        //     kRuneGlobalRadius * sin_a * alpha_acc + kRuneGlobalRadius * cos_a * omega * omega, 0.0};
        // const auto world_v = (r_face * local_v).eval();
        // const auto world_a = (r_face * local_a).eval();
        // if (const auto distance = world.norm(); distance > 1e-6)
        // {
        //     const auto ff_v = (world.cross(world_v) / (distance * distance)).eval();
        //     const auto ff_a = (world.cross(world_a) / (distance * distance) -
        //                        ff_v * (2.0 * world.dot(world_v) / (distance * distance))).eval();
        //     aimpoint.ff_v = ff_v;
        //     aimpoint.ff_a = ff_a;
        // }

        // 与 RMCS 保持一致：每次仅取遍历顺序中的首个待击板，不在此新增选板策略。
        result.emplace_back(aimpoint);
        break;
    }
    return result;
}

} // namespace auto_buff
