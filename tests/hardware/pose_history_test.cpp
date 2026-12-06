#include "hardware/serial/pose_history.hpp"
#include "tests/common/test.hpp"

#include <limits>
#include <numbers>

int main()
{
    return tests::run(
        "pose_history_test",
        []
        {
            using namespace std::chrono_literals;
            using hardware::PoseHistory;
            const auto start                  = PoseHistory::Clock::now();
            const Eigen::Quaterniond identity = Eigen::Quaterniond::Identity();
            const Eigen::Quaterniond quarter(Eigen::AngleAxisd(std::numbers::pi / 2, Eigen::Vector3d::UnitZ()));
            PoseHistory history;
            tests::require(!history.at(start, 100ms), "Empty history produced a pose");
            history.push({identity, start});
            history.push({quarter, start + 10ms});
            const auto midpoint = history.at(start + 5ms, 100ms);
            tests::require(midpoint && midpoint->angularDistance(identity.slerp(.5, quarter)) < 1e-9,
                           "Pose slerp changed");
            tests::require(!history.at(start - 1ms, 100ms) && !history.at(start + 11ms, 100ms),
                           "Pose history clamped an out-of-range query");
            tests::require(!history.at(start + 5ms, 1ms), "Pose history interpolated across an excessive gap");
            history.push({identity, start + 10ms});
            history.push({identity, start - 1ms});
            tests::require(history.at(start + 10ms, 100ms)->angularDistance(quarter) < 1e-9,
                           "Duplicate or out-of-order sample replaced a pose");
            history.push({Eigen::Quaterniond(0, 0, 0, 0), start + 11ms});
            history.push({Eigen::Quaterniond(std::numeric_limits<double>::infinity(), 0, 0, 0), start + 12ms});
            tests::require(history.latest_timestamp() == start + 10ms, "Invalid quaternion entered history");
            history.discard_before(start + 20ms);
            history.push({identity, start + 15ms});
            tests::require(!history.latest_timestamp(), "Queued pose from an old connection was accepted");
            history.discard_before(start);
            history.push({quarter, start + 21ms});
            tests::require(history.at(start + 21ms, 100ms).has_value(), "History did not recover after reconnect");
            for (int i = 0; i < 5001; ++i)
                history.push({identity, start + 1s + i * 1us});
            tests::require(!history.at(start + 1s, 100ms), "History exceeded its sample limit");
            history.push({identity, start + 4s});
            tests::require(!history.at(start + 1001ms, 100ms), "History exceeded its time limit");
        });
}
