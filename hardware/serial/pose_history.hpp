#pragma once

#include "serial_types.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <iterator>
#include <optional>

namespace hardware
{
// 由一个消费者独占；时间采用主机 steady_clock，最多保留两秒、5000 个样本。
class PoseHistory
{
public:
    using Clock = std::chrono::steady_clock;

    void push(const QuaternionWithTimestamp &sample)
    {
        const auto norm = sample.quaternion.norm();
        if (!sample.quaternion.coeffs().allFinite() || !std::isfinite(norm) || norm <= 1e-6 ||
            sample.timestamp < cutoff_ || (!samples_.empty() && sample.timestamp <= samples_.back().timestamp))
            return;

        samples_.push_back({sample.quaternion.normalized(), sample.timestamp});
        while (samples_.size() > 5000 || sample.timestamp - samples_.front().timestamp > std::chrono::seconds(2))
            samples_.pop_front();
    }

    // 重连边界只前移，尚未消费的旧样本也不能重新进入历史。
    void discard_before(Clock::time_point cutoff)
    {
        cutoff_ = std::max(cutoff_, cutoff);
        while (!samples_.empty() && samples_.front().timestamp < cutoff_)
            samples_.pop_front();
    }

    std::optional<Clock::time_point> latest_timestamp() const
    {
        if (samples_.empty())
            return {};
        return samples_.back().timestamp;
    }

    // 不外推、不钳位；相邻样本间隔超过 max_gap 时拒绝插值。
    std::optional<Eigen::Quaterniond> at(Clock::time_point time, Clock::duration max_gap) const
    {
        if (max_gap <= Clock::duration::zero() || samples_.empty() || time < samples_.front().timestamp ||
            time > samples_.back().timestamp)
            return {};

        const auto right = std::lower_bound(samples_.begin(), samples_.end(), time,
                                            [](const auto &sample, auto t) { return sample.timestamp < t; });
        if (right->timestamp == time)
            return right->quaternion;

        const auto left = std::prev(right);
        if (right->timestamp - left->timestamp > max_gap)
            return {};

        const auto interval = std::chrono::duration<double>(right->timestamp - left->timestamp).count();
        const auto ratio    = std::chrono::duration<double>(time - left->timestamp).count() / interval;
        return left->quaternion.slerp(ratio, right->quaternion).normalized();
    }

private:
    Clock::time_point cutoff_{};
    std::deque<QuaternionWithTimestamp> samples_;
};
} // namespace hardware
