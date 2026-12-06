#pragma once

#include "hardware/serial/serial_types.hpp"
#include "hardware/camera/camera.hpp"

#include <cmath>
#include <mutex>

namespace runtime
{
// 模式切换、结果验收和发送快照共用一把锁。算法计算期间不持锁。
class VisionCommand
{
public:
    using Clock = std::chrono::steady_clock;

    // 返回锁内复制的模式与版本快照，调用方不持有内部状态引用。
    VisionState state() const
    {
        std::lock_guard lock(mutex_);
        return state_;
    }

    /**
     * @brief 串口线程发布接收状态；模式切换或重连后撤销上一轮指令。
     * @param state 串口解析得到的一致模式与版本快照。
     */
    void update(VisionState state)
    {
        std::lock_guard lock(mutex_);
        if (state.mode == state_.mode && state.epoch == state_.epoch)
            return;

        state_ = state;
        invalidate();
    }

    /**
     * @brief 验收视觉结果；仅接收当前模式版本且未过期的有限角度。
     * @param source 提交检测时绑定的模式与版本。
     * @param exposure 主机 steady_clock 曝光时刻。
     * @param max_age 正数帧有效期。
     * @param packet 本帧控制结果。
     * @return true 已验收；false 版本不符或数据非法。
     * @note 旧版本不影响当前指令；当前版本无效结果撤销开火并保留最后角度。
     */
    bool submit(VisionState source, Clock::time_point exposure, Clock::duration max_age, SendPacket packet)
    {
        std::lock_guard lock(mutex_);
        const auto now = Clock::now();
        if (source.mode != state_.mode || source.epoch != state_.epoch)
            return false;
        if (exposure > now || max_age <= Clock::duration::zero() || now - exposure > max_age ||
            !std::isfinite(packet.target_yaw) || !std::isfinite(packet.target_pitch))
        {
            invalidate();
            return false;
        }
        if (!packet.found)
        {
            invalidate();
            return true;
        }
        packet_   = packet;
        deadline_ = exposure + max_age;
        return true;
    }

    /**
     * @brief 获取发送快照；姿态失效或指令过期时撤销跟随与开火。
     * @param now 本次发送验收时刻，使用主机 steady_clock。
     * @param pose_valid 当前姿态是否仍有效。
     * @return 可发送的控制包副本；失效时保留最后目标角度。
     */
    SendPacket packet(Clock::time_point now, bool pose_valid = true)
    {
        std::lock_guard lock(mutex_);
        if (!pose_valid || now >= deadline_)
            invalidate();
        return packet_;
    }

    /**
     * @brief 撤销指定版本的指令，保留最后角度；旧版本返回 false。
     * @param source 发起撤销的帧所绑定的模式与版本。
     * @return true 已撤销当前版本指令；false 为旧版本，当前指令不受影响。
     */
    bool clear(VisionState source)
    {
        std::lock_guard lock(mutex_);
        if (source.mode != state_.mode || source.epoch != state_.epoch)
            return false;

        invalidate();
        return true;
    }

private:
    /**
     * @brief 撤销跟随和开火，保留最后一次目标角度。
     * @details 该函数必须在持锁的情况下调用。
     */
    void invalidate()
    {
        packet_.found       = false;
        packet_.fire_advice = 0;
        deadline_           = {};
    }

    mutable std::mutex mutex_;     // 统一保护模式、控制包和截止时间，供串口与视觉线程共享。
    VisionState state_;            // 当前权威模式与版本，由串口线程通过 update 发布。
    SendPacket packet_{};          // 最近一次验收的控制结果；失效时仅撤销有效标志和开火建议。
    Clock::time_point deadline_{}; // 当前有效结果的截止时刻，等于曝光时刻加帧有效期。
};

// 单帧原图与提交时的模式快照，异步处理期间保持配对。
struct FrameContext
{
    CameraFrame camera; // 原图及曝光、主机接收时间；持有图像存储的共享引用。
    VisionState state;  // 提交时绑定的模式与版本，不能被后续串口状态替换。

    /**
     * @brief 检查帧的模式版本与曝光时效；当前版本过期时撤销对应指令。
     * @param commands 共享指令箱，提供当前模式并接收必要的撤销操作。
     * @param max_age 从曝光时刻起算的最大帧有效期，使用 steady_clock 时长。
     * @return true 模式版本匹配且曝光时间有效；false 应丢弃本帧。
     * @note 不读取最新模式替换帧元数据，旧版本帧也不能撤销新版本指令。
     */
    bool valid(VisionCommand &commands, std::chrono::steady_clock::duration max_age) const
    {
        const auto current = commands.state();
        if (state.epoch != current.epoch || state.mode != current.mode)
            return false;
        const auto now = std::chrono::steady_clock::now();
        if (camera.timestamp > now || now - camera.timestamp > max_age)
        {
            commands.clear(state);
            return false;
        }
        return true;
    }
};
} // namespace runtime
