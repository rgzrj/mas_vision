#include "auto_buff/buff_shoot/rune_shooter.hpp"
#include "auto_buff/buff_track/rune_geometry.hpp"
#include "rm_utils/algorithm/trajectory.hpp"
#include "tests/common/test.hpp"
#include <cmath>
#include <fstream>

using tests::require;

int main()
{
    return tests::run(
        "buff_shoot_test",
        []
        {
            auto_buff::AimPoints points;
            points.emplace_back(1, 2, 3, false);
            points.emplace_back(1, 2, 3, true);
            require(!points[0].valid && points[1].valid, "Aimpoint validity changed");
            auto_buff::RuneState state{};
            state.x              = 5;
            state.rotation_speed = .8;
            state.rotation_angle = 3.9;
            state.inactive[0]    = true;
            const auto stamp     = rm_utils::Timestamp{} + std::chrono::milliseconds(4500);
            const auto ballistic = rm_utils::Trajectory(22.5, 5., 0., 9.81, .003, 80.0 / 57.3);
            require(!ballistic.unsolvable && ballistic.fly_time > .2 && ballistic.fly_time < .3 && ballistic.pitch > 0,
                    "Shared MAS ballistic solution changed");
            // 约41°且能在原10轮迭代内收敛，单独检验上限而非迭代次数。
            require(rm_utils::Trajectory(22.5, .5, .425, 9.81, .003).unsolvable &&
                        !rm_utils::Trajectory(22.5, .5, .425, 9.81, .003, 80.0 / 57.3).unsolvable,
                    "MAS default pitch limit or explicit buff pitch limit changed");
            require(rm_utils::Trajectory(22.5, .1, .1).unsolvable,
                    "Initial launch angle bypassed the configured pitch limit");
            require(rm_utils::Trajectory(0, 5, 0).unsolvable && rm_utils::Trajectory(22.5, 10000, 0).unsolvable,
                    "Invalid speed or unreachable target acquired a trajectory");
            auto_buff::RuneShooter shooter(auto_buff::RuneShooter::Config{});

            const auto idle_aim = shooter.aim(state, stamp, stamp);
            require(idle_aim && !idle_aim->fire_advice && idle_aim->idle &&
                        idle_aim->prediction_time > idle_aim->fly_time,
                    "Rune fire control did not begin with the RMCS idle window");
            const auto shoot_stamp = stamp + std::chrono::milliseconds(410);

            const auto shoot_aim = shooter.aim(state, stamp, shoot_stamp);
            require(shoot_aim && shoot_aim->fire_advice && !shoot_aim->idle &&
                        std::hypot(shoot_aim->attack.y() - shoot_aim->center.y(),
                                   shoot_aim->attack.z() - shoot_aim->center.z()) > .6,
                    "Rune fire control missed the RMCS shoot window or future blade");

            // 文件入口与直接配置使用相同参数、单位和解算时钟。
            tests::TemporaryDirectory directory;
            const auto config_path = directory.path / "auto_buff.yaml";
            std::ofstream(config_path) << "auto_buff: {shoot: {bullet_speed: 24.0, fire_delay_time: 0.05, "
                                          "offset_yaw: 2.0, offset_pitch: -1.0, debug: false}}\n";

            auto config            = auto_buff::RuneShooter::Config{};
            config.bullet_speed    = 24.0;
            config.fire_delay_time = 0.05;
            config.offset_yaw      = 2.0;
            config.offset_pitch    = -1.0;

            auto_buff::RuneShooter configured(config);
            auto_buff::RuneShooter loaded(config_path);
            std::filesystem::remove(config_path);


            const auto expected = configured.aim(state, stamp, stamp);
            const auto actual   = loaded.aim(state, stamp, stamp);
            require(expected && actual && std::abs(actual->aim_yaw - expected->aim_yaw) < 1e-12 &&
                        std::abs(actual->aim_pitch - expected->aim_pitch) < 1e-12 &&
                        std::abs(actual->fly_time - expected->fly_time) < 1e-12 &&
                        std::abs(actual->prediction_time - expected->prediction_time) < 1e-12 &&
                        actual->idle == expected->idle && actual->fire_advice == expected->fire_advice,
                    "File and direct fire-control configuration differ");

            require(std::abs(shoot_aim->aim_yaw - .135343) < 1e-6 && std::abs(shoot_aim->aim_pitch + .0203165) < 1e-6 &&
                        std::abs(shoot_aim->fly_time - .232633) < 1e-6,
                    "MAS trajectory integration changed the recorded buff fire-control baseline");

            // 解析前馈回归（非零 z/y/face_yaw）：独立用线速度公式复算命中时刻瞄准点角速度真值，
            // 验证 ff_v(角速度向量)→yaw_ff/pitch_ff 投影正确，防把 ω 当线速度代入的量纲错误。
            {
                auto_buff::RuneState s{};
                s.x = 5; s.y = 0.5; s.z = 1.2;
                s.face_yaw         = 0.3;
                s.rotation_speed   = 0.8;
                s.rotation_angle   = 3.9;
                s.inactive[0]      = true;
                const auto t0      = rm_utils::Timestamp{} + std::chrono::milliseconds(4500);
                auto_buff::RuneShooter sh(auto_buff::RuneShooter::Config{});
                (void)sh.aim(s, t0, t0);                                  // 启动 idle/shoot 周期
                const auto a = sh.aim(s, t0, t0 + std::chrono::milliseconds(410)); // shoot 窗，选中待击板
                require(a && a->fire_advice, "ff test: rune not in shoot window");

                // 复算命中时刻状态（prediction_time = fly_time + fixed_delay），独立求线速度真值。
                auto hit = s;
                hit.transition(a->prediction_time);
                const auto rf = auto_buff::rune_face_to_world(hit.face_yaw);
                const auto p  = (Eigen::Vector3d{hit.x, hit.y, hit.z} +
                                rf * auto_buff::rune_board_point(0, hit.rotation_angle)).eval();
                const auto al = hit.rotation_angle;
                const auto lv = Eigen::Vector3d{auto_buff::kRuneGlobalRadius * std::cos(al) * hit.rotation_speed,
                                                auto_buff::kRuneGlobalRadius * std::sin(al) * hit.rotation_speed, 0.0};
                const auto v  = (rf * lv).eval();
                const auto r2 = p.x() * p.x() + p.y() * p.y();
                const auto r  = std::sqrt(r2);
                const auto yaw_truth   = (p.x() * v.y() - p.y() * v.x()) / r2;
                const auto rdot        = (p.x() * v.x() + p.y() * v.y()) / r;
                const auto pitch_truth = -(v.z() * r - p.z() * rdot) / (r2 + p.z() * p.z());
                // 容差 1e-3 覆盖飞行迭代 <1ms 残差（attack 态与 prediction_time 态之差）；量纲错误公式误差 >>1e-3。
                require(std::abs(a->yaw_ff - yaw_truth) < 1e-3 && std::abs(a->pitch_ff - pitch_truth) < 1e-3,
                        "Buff ff projection deviates from analytic linear-velocity truth (nonzero z)");
                require(std::abs(a->yaw_ff) > 1e-3, "Buff ff should be nonzero for a spinning rune");

                // 零转速 → 前馈为零。
                auto s0 = s;
                s0.rotation_speed = 0;
                const auto a0 = sh.aim(s0, t0, t0 + std::chrono::milliseconds(410));
                require(a0 && std::abs(a0->yaw_ff) < 1e-12 && std::abs(a0->pitch_ff) < 1e-12,
                        "Buff ff should vanish at zero rotation speed");
            }

            const auto next_idle = shooter.aim(state, stamp, stamp + std::chrono::milliseconds(610));
            require(next_idle && !next_idle->fire_advice && next_idle->idle,
                    "Rune fire control did not return to the RMCS idle window");

            std::cout << "yaw=" << shoot_aim->aim_yaw << " pitch=" << shoot_aim->aim_pitch
                      << " fly_time=" << shoot_aim->fly_time << " prediction=" << shoot_aim->prediction_time << '\n';
        });
}
