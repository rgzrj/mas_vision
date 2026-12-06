#include "auto_aim/armor_shoot/armor_shoot.hpp"
#include "rm_utils/algorithm/trajectory.hpp"
#include "tests/common/test.hpp"

#include <fstream>
#include <cmath>

int main()
{
    return tests::run(
        "armor_shoot_test",
        []
        {
            tests::TemporaryDirectory temporary;
            const auto                config = temporary.path / "auto_aim.yaml";
            const auto                time   = std::chrono::steady_clock::time_point(std::chrono::seconds(1));

            // 用数值算例覆盖超过默认 40° 的解；100m/s 仅用于隔离上限传递，不代表实机弹速。
            for (const double height : {0.0, 2.6})
            {
                auto_aim::Armor observed;
                observed.number       = "3";
                observed.xyz_in_world = {3, 0, height};
                observed.ypr_in_world = {0, 0, 0};
                const auto_aim::Target target(observed, time, .2, .2, 0, 1, Eigen::VectorXd::Constant(11, .01));
                for (const double max_pitch_deg : {20.0, 40.0, 80.0})
                {
                    std::ofstream(config)
                        << "auto_aim:\n  armor_shoot:\n    bullet_speed: 100\n    max_pitch: " << max_pitch_deg << '\n';
                    auto_aim::ArmorShoot shooter(config.string());
                    const auto           result = shooter.shoot(target, time, Eigen::Matrix3d::Identity(), time);
                    if (height > 0 && max_pitch_deg <= 40)
                    {
                        tests::require(result.found && !result.should_shoot && !shooter.debug_aim_point.valid,
                                       "Pitch limit did not reject a high target safely");
                        continue;
                    }
                    tests::require(result.found && shooter.debug_aim_point.valid, "Reachable target was rejected");
                    const auto                 xyz = shooter.debug_aim_point.xyza.head<3>().eval();
                    const rm_utils::Trajectory expected(100, xyz.head<2>().norm(), xyz.z(), 9.81, .003,
                                                        max_pitch_deg / 57.3);
                    tests::require(!expected.unsolvable && std::abs(result.aim_pitch + expected.pitch) < 1e-6,
                                   "Final pitch did not reuse the configured trajectory");
                    if (height > 0)
                        tests::require(std::abs(result.aim_pitch) > 40.0 / 57.3,
                                       "High target fell back to the default pitch limit");
                }
            }
        });
}
