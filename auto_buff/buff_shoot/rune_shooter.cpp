#include "rune_shooter.hpp"

#include "rm_utils/algorithm/math_tools.hpp"
#include "rm_utils/algorithm/trajectory.hpp"
#include "auto_buff/buff_track/track/buff_tracker.hpp"
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>

using namespace rm_utils;
using namespace auto_buff;

namespace
{
// 火控参数在模块内读取；偏置在 Impl 初始化时统一从度转换为弧度。
RuneShooter::Config load_shoot_config(const YAML::Node &settings)
{
    RuneShooter::Config config;

    config.bullet_speed        = settings["bullet_speed"].as<double>(config.bullet_speed);
    config.fire_delay_time     = settings["fire_delay_time"].as<double>(config.fire_delay_time);
    config.gravity             = settings["gravity"].as<double>(config.gravity);
    config.resistance          = settings["resistance"].as<double>(config.resistance);
    config.offset_yaw          = settings["offset_yaw"].as<double>(config.offset_yaw);
    config.offset_pitch        = settings["offset_pitch"].as<double>(config.offset_pitch);
    config.max_pitch           = settings["max_pitch"].as<double>(config.max_pitch);
    config.rune_idle_duration  = settings["rune_idle_duration"].as<double>(config.rune_idle_duration);
    config.rune_shoot_duration = settings["rune_shoot_duration"].as<double>(config.rune_shoot_duration);
    return config;
}
} // namespace

struct RuneShooter::Impl
{
    Config config;
    rm_utils::Timestamp cycle_start{};
    bool cycle_started         = false;
    std::size_t cycle_progress = 0;
    double next_cycle_time     = 0.0;

    explicit Impl(const Config &source) : config{source}
    {
        if (!std::isfinite(config.bullet_speed) || config.bullet_speed <= 0.0)
            throw std::runtime_error("shoot.bullet_speed must be finite and positive");
        if (!std::isfinite(config.fire_delay_time) || config.fire_delay_time < 0.0)
            throw std::runtime_error("shoot.fire_delay_time must be finite and nonnegative");
        if (!std::isfinite(config.gravity) || config.gravity <= 0.0 || !std::isfinite(config.resistance) ||
            config.resistance < 0.0)
            throw std::runtime_error("shoot.gravity must be finite and positive");
        if (!std::isfinite(config.offset_yaw) || !std::isfinite(config.offset_pitch))
            throw std::runtime_error("shoot angle offsets must be finite");
        if (!std::isfinite(config.max_pitch) || config.max_pitch <= 0.0 || config.max_pitch > 90.0)
            throw std::runtime_error("shoot.max_pitch must be in (0, 90] degrees");
        if (!std::isfinite(config.rune_idle_duration) || config.rune_idle_duration <= 0.0 ||
            !std::isfinite(config.rune_shoot_duration) || config.rune_shoot_duration <= 0.0)
            throw std::runtime_error("shoot rune durations must be finite and positive");

        config.offset_yaw   = deg2rad(config.offset_yaw);
        config.offset_pitch = deg2rad(config.offset_pitch);
        config.max_pitch    = deg2rad(config.max_pitch);
    }

    // 以解算时间推进 idle/shoot 两阶段；暂停、丢失或换模式由外层 reset 清周期。
    auto in_idle_phase(rm_utils::Timestamp processing_time) -> bool
    {
        if (!cycle_started)
        {
            cycle_start     = processing_time;
            cycle_started   = true;
            cycle_progress  = 0;
            next_cycle_time = config.rune_idle_duration;
        }
        const double elapsed = std::chrono::duration<double>(processing_time - cycle_start).count();
        // 对照 RMCS Repeat：跨过边界时只推进一个动作；回到 idle 后从当前时刻重启周期。
        if (elapsed > next_cycle_time)
        {
            cycle_progress = (cycle_progress + 1) % 2;
            if (cycle_progress == 0)
            {
                cycle_start     = processing_time;
                next_cycle_time = config.rune_idle_duration;
            }
            else
            {
                next_cycle_time += config.rune_shoot_duration;
            }
        }
        return cycle_progress == 0;
    }

    auto aim(const RuneState &track, rm_utils::Timestamp track_timestamp,
             rm_utils::Timestamp processing_time) -> std::optional<Aimed>
    {
        const auto direction        = track.center_in_world();
        const auto distance         = direction.norm();
        const auto initial_fly_time = distance / config.bullet_speed;
        
        // track_timestamp 是曝光时刻，processing_time 是解算时刻；两者之差是处理延迟。
        const auto stale_time  = std::max(0.0, std::chrono::duration<double>(processing_time - track_timestamp).count());
        const auto fixed_delay = config.fire_delay_time + stale_time;

        // 原版先以中心距离估算飞行时间，用该时刻的首个待击符板决定攻击/空闲状态。
        auto selected = false;
        auto idle     = true;
        {
            auto future = track;
            future.transition(initial_fly_time + fixed_delay);
            selected = !future.get_aimpoints(processing_time).empty();
            if (selected)
                idle = in_idle_phase(processing_time);
        }

        constexpr std::size_t kMaxIterate = 5;
        constexpr double kEpsilon         = 0.001;

        Eigen::Vector3d attack = Eigen::Vector3d::Zero();
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        auto target_point      = auto_buff::AimPoint{};
        auto yaw               = 0.0;
        auto pitch             = 0.0;
        auto fly_time          = initial_fly_time;
        bool have_blade        = false; // 反映最终迭代是否真选中待击板

        // 飞行时间会改变符板未来位置；按 RMCS 原版最多迭代五次至 1 ms 收敛。
        for (std::size_t i = 0; i < kMaxIterate; ++i)
        {
            auto future = track;
            future.transition(fly_time + fixed_delay);
            center = future.center_in_world();

            const auto aimpoints = future.get_aimpoints(processing_time);
            if (selected && !aimpoints.empty())
            {
                target_point = aimpoints.front();
                attack       = target_point.position;
                have_blade   = true;
            }
            else
            {
                // 预热未完成或画面没有待击板时只瞄准中心，绝不允许发弹。
                attack       = center;
                target_point = auto_buff::AimPoint{attack};
                have_blade   = false;
            }

            const auto trajectory = rm_utils::Trajectory(config.bullet_speed, attack.head<2>().norm(), attack.z(),
                                                         config.gravity, config.resistance, config.max_pitch);
            if (trajectory.unsolvable)
                return std::nullopt;

            const auto previous = fly_time;
            fly_time            = trajectory.fly_time;
            yaw                 = std::atan2(attack.y(), attack.x());
            pitch               = -trajectory.pitch;
            if (std::abs(fly_time - previous) < kEpsilon)
                break;
        }

        yaw += config.offset_yaw;
        pitch += config.offset_pitch;

        // 将已补偿的绝对 yaw/pitch 转为单位方向；空间击打点另放在 attack 字段。
        auto target = auto_buff::AimPoint{
            +std::cos(pitch) * std::cos(yaw),
            +std::cos(pitch) * std::sin(yaw),
            -std::sin(pitch),
        };
        // 由射线角速度 ω = ff_v = (p × v) / |p|² (rad/s) 投影为欧拉角速度（pitch = -atan2(z, r)，下为正）：
        //   yaw_ff   = ωz - (z / r²) * (ωx * x + ωy * y)
        //   pitch_ff = (ωy * x - ωx * y) / r；r <= 1e-3 或退回符心 (ff_v = 0) 时置零。
        const auto ff_v     = target_point.ff_v;
        const auto r2       = attack.x() * attack.x() + attack.y() * attack.y();
        const auto r        = std::sqrt(r2);
        auto       yaw_ff   = 0.0;
        auto       pitch_ff = 0.0;

        if (r > 1e-3) 
        {
            yaw_ff   = ff_v.z() - (attack.z() / r2) * (ff_v.x()*attack.x() + ff_v.y()*attack.y());
            pitch_ff = (ff_v.y()*attack.x() - ff_v.x()*attack.y()) / r;
        }

        return Aimed{
            .aim_yaw         = yaw,
            .aim_pitch       = pitch,
            .yaw_ff          = yaw_ff,
            .pitch_ff        = pitch_ff,
            .fly_time        = fly_time,
            .prediction_time = fly_time + fixed_delay,
            .fire_advice     = have_blade && !idle,
            .idle            = idle,
            .target          = target,
            .center          = center,
            .attack          = attack,
        };
    }
};

RuneShooter::RuneShooter(const Config &config) : pimpl{std::make_unique<Impl>(config)} {}

RuneShooter::RuneShooter(const std::filesystem::path &config_path)
{
    const auto settings = YAML::LoadFile(config_path.string())["auto_buff"]["shoot"];

    pimpl = std::make_unique<Impl>(load_shoot_config(settings));
}

RuneShooter::~RuneShooter() noexcept = default;

auto RuneShooter::aim(const RuneState &track, rm_utils::Timestamp track_timestamp,
                      rm_utils::Timestamp processing_time) -> std::optional<Aimed>
{
    return pimpl->aim(track, track_timestamp, processing_time);
}

auto RuneShooter::reset() noexcept -> void
{
    pimpl->cycle_started   = false;
    pimpl->cycle_start     = rm_utils::Timestamp{};
    pimpl->cycle_progress  = 0;
    pimpl->next_cycle_time = 0.0;
}

auto RuneShooter::shoot(const auto_buff::TrackResult &track, rm_utils::Timestamp processing_time) -> std::optional<Aimed>
{
    std::optional<Aimed> aimed;
    if (track.initialized)
        aimed = aim(track.state, track.timestamp, processing_time);
    else
        reset();

    return aimed;
}
