#include "hardware/serial/pose_pool.hpp"
#include "tests/common/test.hpp"

#include <atomic>
#include <future>
#include <limits>
#include <numbers>
#include <thread>

int main()
{
    return tests::run("pose_pool_test", []
    {
        using namespace std::chrono_literals;
        using hardware::PosePool;
        using tests::require;
        using Clock = PosePool::Clock;
        const auto identity = Eigen::Quaterniond::Identity();
        const Eigen::Quaterniond quarter(Eigen::AngleAxisd(std::numbers::pi / 2, Eigen::Vector3d::UnitZ()));
        const auto start = Clock::now() - 20ms;
        PosePool poses(100ms);
        require(!poses.latest() && !poses.alive() && !poses.at(start), "Empty pool returned a pose");
        poses.push(identity, start);
        poses.push(quarter, start + 10ms);
        require(poses.at(start)->angularDistance(identity) < 1e-9, "Exact pose changed");
        require(poses.at(start + 5ms)->angularDistance(identity.slerp(.5, quarter)) < 1e-9, "Slerp changed");
        require(!poses.at(start - 1ms) && !poses.at(Clock::now()), "Pool extrapolated outside history");
        poses.push(identity, start + 10ms);
        poses.push(identity, start - 1ms);
        poses.push(Eigen::Quaterniond(0, 0, 0, 0), start + 11ms);
        poses.push(Eigen::Quaterniond(std::numeric_limits<double>::infinity(), 0, 0, 0), start + 12ms);
        poses.push(identity, Clock::now() + 1s);
        require(poses.latest()->quaternion.angularDistance(quarter) < 1e-9, "Invalid sample replaced latest");
        require(poses.alive(start + 110ms) && !poses.alive(start + 111ms) && !poses.alive(start),
                "Freshness boundary changed");
        PosePool stale(1ms);
        stale.push(identity, start);
        require(!stale.at(start, 50ms), "Stale exact sample was accepted");
        PosePool gap(5ms);
        gap.push(identity, Clock::now() - 20ms);
        const auto right = Clock::now();
        gap.push(identity, right);
        require(!gap.at(right - 10ms), "Excessive interpolation gap was accepted");
        PosePool bounded(1s);
        const auto base = Clock::now() - 10ms;
        for (int i = 0; i <= 5000; ++i) bounded.push(identity, base + i * 1us);
        require(!bounded.at(base), "Pool exceeded sample limit");
        PosePool window(10s);
        window.push(identity, Clock::now() - 3s);
        window.push(identity, Clock::now());
        require(!window.at(Clock::now() - 3s), "Pool exceeded time window");
        for (const auto timeout : {0ms, -1ms})
        {
            bool rejected = false;
            try { PosePool invalid(timeout); } catch (const std::invalid_argument &) { rejected = true; }
            require(rejected, "Nonpositive timeout accepted");
        }
        bool rejected = false;
        try { (void)poses.at(start, -1ms); } catch (const std::invalid_argument &) { rejected = true; }
        require(rejected, "Negative wait accepted");

        // 后点晚到，等待释放池锁，生产者仍可写入。
        PosePool shared(1s);
        const auto exposure = Clock::now();
        shared.push(identity, exposure - 1ms);
        auto result = std::async(std::launch::async, [&] { return shared.at(exposure, 500ms); });
        std::this_thread::sleep_for(2ms);
        shared.push(quarter, Clock::now());
        require(result.get().has_value(), "Posterior sample did not wake query");
        require(shared.at(exposure, 0ms).has_value(), "Existing pose depended on a positive wait budget");
        require(!shared.at(Clock::now() + 1s, 1ms), "Missing posterior did not time out");

        std::promise<void> entered;
        auto waiting = std::async(std::launch::async, [&]
        {
            entered.set_value();
            return shared.at(Clock::now() + 100ms, 1s);
        });
        entered.get_future().wait();
        std::this_thread::sleep_for(5ms);
        shared.clear();
        require(waiting.wait_for(200ms) == std::future_status::ready && !waiting.get(),
                "Clear did not terminate old-session query");
        require(!shared.latest() && !shared.alive(), "Clear retained samples");
        shared.push(quarter, Clock::now());
        require(shared.alive(), "New session did not recover");
    });
}
