#pragma once

#include "hardware/serial/serial_types.hpp"
#include "hardware/camera/camera.hpp"

#include <cmath>
#include <chrono>
#include <mutex>
#include <stdexcept>

namespace runtime
{
// 单帧原图与提交时的模式快照，异步处理期间保持配对。
struct FrameContext
{
    CameraFrame camera; // 原图及曝光、主机接收时间；持有图像存储的共享引用。
    VisionState state;  // 提交时绑定的模式与版本，不能被后续串口状态替换。
};

// 模式切换、结果验收和发送快照共用一把锁。算法计算期间不持锁。
class VisionCommand
{
public:
    using Clock = std::chrono::steady_clock;

    explicit VisionCommand(Clock::duration command_timeout = std::chrono::milliseconds(100))
        : command_timeout_(command_timeout)
    {
        if (command_timeout_ <= Clock::duration::zero())
            throw std::invalid_argument("Command timeout must be positive");
    }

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
        if (matches_locked(state))
            return;

        state_ = state;
        invalidate();
    }

    /**
     * @brief 预检查帧版本与时效；当前版本时间非法或过期时撤销指令，保留最后角度。
     * @param frame 原图及提交时绑定的模式版本。
     * @return true 可继续处理；false 应丢弃，旧版本不影响当前指令。
     * @note 本操作会修改共享指令；计算期间模式和时间仍可变化，submit 必须再次验收。
     */
    bool validate_frame(const FrameContext &frame)
    {
        std::lock_guard lock(mutex_);
        if (!matches_locked(frame.state))
            return false;
        if (!is_fresh(frame.camera.timestamp, Clock::now()))
        {
            invalidate();
            return false;
        }
        return true;
    }

    /**
     * @brief 验收视觉结果；仅接收当前模式版本且未过期的有限角度。
     * @param source 提交检测时绑定的模式与版本。
     * @param exposure 主机 steady_clock 曝光时刻。
     * @param packet 本帧控制结果。
     * @return true 已验收；false 版本不符或数据非法。
     * @note 旧版本不影响当前指令；当前版本无效结果撤销开火并保留最后角度。
     */
    bool submit(VisionState source, Clock::time_point exposure, SendPacket packet)
    {
        std::lock_guard lock(mutex_);
        const auto now = Clock::now();
        if (!matches_locked(source))
            return false;
        if (!is_fresh(exposure, now) ||
            !std::isfinite(packet.target_yaw) || !std::isfinite(packet.target_pitch) ||
            !std::isfinite(packet.yaw_feedforward) || !std::isfinite(packet.pitch_feedforward))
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
        deadline_ = exposure + command_timeout_;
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
        if (!matches_locked(source))
            return false;

        invalidate();
        return true;
    }

private:
    // 调用方须持有 mutex_；版本比较与指令修改处于同一临界区。
    bool matches_locked(VisionState source) const
    {
        return source.mode == state_.mode && source.epoch == state_.epoch;
    }

    bool is_fresh(Clock::time_point exposure, Clock::time_point now) const
    {
        return exposure <= now && now - exposure < command_timeout_;
    }

    /**
     * @brief 撤销跟随和开火，保留最后一次目标角度。
     * @details 该函数必须在持锁的情况下调用。
     */
    void invalidate()
    {
        packet_.found             = false;
        packet_.fire_advice       = 0;
        packet_.yaw_feedforward   = 0; // 撤销时前馈必须清零，防残留非零前馈继续驱动云台
        packet_.pitch_feedforward = 0;
        deadline_                 = {};
    }

    const Clock::duration command_timeout_; // 帧验收与发送截止采用同一有效期。
    mutable std::mutex mutex_;     // 统一保护模式、控制包和截止时间，供串口与视觉线程共享。
    VisionState state_;            // 串口线程通过 update 发布的模式版本快照，用于指令验收。
    SendPacket packet_{};          // 最近一次验收的控制结果；失效时仅撤销有效标志和开火建议。
    Clock::time_point deadline_{}; // 当前有效结果的截止时刻，等于曝光时刻加帧有效期。
};

} // namespace runtime
