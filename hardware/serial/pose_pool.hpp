#pragma once

#include "serial_types.hpp"

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <iterator>
#include <mutex>
#include <optional>
#include <stdexcept>

namespace hardware
{
// 串口接收线程单写，多线程只读；采用主机 steady_clock，不外推或钳位。
class PosePool
{
public:
    using Clock = std::chrono::steady_clock;

    static constexpr auto kPoseWait = std::chrono::milliseconds(5); // 默认等待时长

    explicit PosePool(Clock::duration timeout = std::chrono::milliseconds(100)) : timeout_(timeout)
    {
        if (timeout_ <= Clock::duration::zero())
            throw std::invalid_argument("Pose timeout must be positive");
    }

    // 非有限、模长过小和非递增样本忽略；归一化后最多保留两秒、5000 点。
    void push(const Eigen::Quaterniond &orientation, Clock::time_point timestamp)
    {
        const auto norm = orientation.norm();
        if (!orientation.coeffs().allFinite() || !std::isfinite(norm) || norm <= 1e-6 || timestamp > Clock::now())
            return;
        {
            std::lock_guard lock(mutex_);
            // 时序倒流、重复、乱序，不入队
            if (!samples_.empty() && timestamp <= samples_.back().timestamp)
                return;
            samples_.push_back({orientation.normalized(), timestamp});
            while (samples_.size() > 5000 || timestamp - samples_.front().timestamp > std::chrono::seconds(2))
                samples_.pop_front();
        }
        // 发步条件变量通知，唤醒所有 wait 线程
        ready_.notify_all();
    }

    // 写端断连时调用；终止已有等待，即使新连接很快写入也不能跨会话继续查询。
    void clear()
    {
        {
            std::lock_guard lock(mutex_);
            samples_.clear();
            ++generation_;
        }
        ready_.notify_all();
    }

    // 判断该姿态历史缓存是否 “还有效、还活着”
    bool alive(Clock::time_point now = Clock::now()) const
    {
        std::lock_guard lock(mutex_);
        return alive_locked(now);
    }

    /**
     * @brief 查询池内最后一个样本，不判断流的新鲜度，供年龄与状态诊断使用。
     * @return 最后一个姿态及时间戳；无样本或 clear 后返回空值，过期样本仍可返回。
     * @note 返回非空不代表姿态流有效；曝光配对使用 at，流有效性由 alive 判断。
     * @note clear 唤醒并终止旧会话查询；池须存活至所有读写任务退出。
     */
    std::optional<QuaternionWithTimestamp> latest() const
    {
        std::lock_guard lock(mutex_);
        if (samples_.empty())
            return {};
        return samples_.back();
    }

    /**
     * @brief 查询曝光姿态；仅流存活且只缺后点时允许等待，默认不等待。
     * @param max_wait 非负等待预算；系统调度和锁竞争不提供硬实时耗时保证。
     * @note 等待期间释放池锁；调用方不得持有显示锁或指令锁。
     * @note clear 唤醒并终止旧会话查询；池须存活至所有读写任务退出。
     */
    std::optional<Eigen::Quaterniond> at(Clock::time_point time,
                                         Clock::duration max_wait = Clock::duration::zero()) const
    {
        if (max_wait < Clock::duration::zero())
            throw std::invalid_argument("Pose wait must be nonnegative");
        // 本次查询最晚截止时间（最多等这么久）
        const auto deadline = Clock::now() + max_wait;
        std::unique_lock lock(mutex_);
        // 当前版本号，用来检测 “缓存被清空重置”
        const auto generation = generation_;
        for (;;)
        {
            const auto now = Clock::now();
            if (generation != generation_ || !alive_locked(now) || time < samples_.front().timestamp)
                return {};
            if (time <= samples_.back().timestamp)
            {
                // 二分查找：找到第一个时间戳 ≥ 目标 time 的样本 right。
                const auto right =
                    std::lower_bound(samples_.begin(), samples_.end(), time,
                                     [](const auto &sample, auto stamp) { return sample.timestamp < stamp; });
                if (right->timestamp == time)
                    return right->quaternion;
                const auto left = std::prev(right);
                if (right->timestamp - left->timestamp > timeout_)
                    return {};
                const auto interval = std::chrono::duration<double>(right->timestamp - left->timestamp).count();
                const auto ratio    = std::chrono::duration<double>(time - left->timestamp).count() / interval;
                return left->quaternion.slerp(ratio, right->quaternion).normalized();
            }
            if (now >= deadline)
                return {};
            ready_.wait_until(lock, std::min(deadline, samples_.back().timestamp + timeout_));
        }
    }

private:
    bool alive_locked(Clock::time_point now) const
    {
        return !samples_.empty() && samples_.back().timestamp <= now && now - samples_.back().timestamp <= timeout_;
    }

    std::deque<QuaternionWithTimestamp> samples_;

    const Clock::duration timeout_;

    mutable std::mutex mutex_;
    mutable std::condition_variable ready_; // 唤醒所有 wait 线程，避免丢失新样本或终止旧会话

    std::uint64_t generation_ = 0; // clear 的会话边界，clear 调用凭证。
};
} // namespace hardware
