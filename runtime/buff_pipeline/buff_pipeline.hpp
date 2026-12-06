#pragma once

#include "runtime/command/vision_command.hpp"
#include "auto_buff/buff_detect/buff_detector.hpp"
#include "auto_buff/buff_track/track/buff_tracker.hpp"
#include "auto_buff/buff_shoot/rune_shooter.hpp"
#include "auto_buff/debug/buff_debug.hpp"
#include "hardware/serial/pose_history.hpp"

#include <deque>
#include <exception>
#include <filesystem>
#include <optional>

class UserSerial;

namespace runtime
{
// 视觉线程内部的打符执行单元；换模式只重置算法，旧请求继续由 poll 收取。
class BuffPipeline
{
public:
    /**
     * @brief 构造打符管线；检测初始化失败时保留不可用状态，自瞄不受影响。
     * @param config 打符 YAML；同目录 hikcamera.yaml 提供相机标定。
     * @param commands 结果写入的指令箱，须存活至管线销毁。
     * @param max_age 帧有效期，基于主机 steady_clock。
     */
    BuffPipeline(const std::filesystem::path &config, VisionCommand &commands,
                 std::chrono::steady_clock::duration max_age);

    /**
     * @brief 重置跟踪与火控；保留在途检测请求，继续由 poll 排空。
     */
    void reset();

    /**
     * @brief 提交原图与模式快照；检测异常时停用打符。
     * @param camera 含曝光时间的原图；接收后至收取前保持像素只读。
     * @param state 本帧模式与版本快照。
     * @param blue 本帧敌方颜色，true 为蓝色。
     * @return true 已接收；false 检测器不可用、满槽或提交失败。
     */
    bool submit(CameraFrame camera, VisionState state, bool blue);

    /**
     * @brief 非阻塞收取检测并配对姿态；丢弃旧模式结果，异常时停用打符。
     * @note 切到自瞄后仍需调用；所有管线方法仅由视觉线程调用。
     */
    void poll(UserSerial &serial, hardware::PoseHistory &poses);

    // 是否有在途检测或已收取、尚待结算的帧。
    bool busy() const
    {
        return !pending_.empty();
    }

    // 返回累计结算帧数；reset 不清零。
    std::uint64_t frames() const
    {
        return frames_;
    }

private:
    /**
     * @brief 撤销在途帧指令并销毁检测器；损坏的设备运行时由推理层隔离。
     */
    void disable(const std::exception &error);

    VisionCommand &commands_;                     // 共享指令箱的非拥有引用，用于验收结果或撤销对应版本指令。
    std::chrono::steady_clock::duration max_age_; // 从曝光时刻起算的最大帧有效期。

    std::unique_ptr<auto_buff::BuffDetector> detector_; // 独占检测器；初始化失败或停用后为空。
    auto_buff::RmcsTracker tracker_;                    // 打符位姿求解、运动模型与跟踪状态。
    auto_buff::RuneShooter shooter_;                    // 预测瞄准与开火判定状态。
    auto_buff::BuffDebug debug_;                        // 协调显示帧边界，并在姿态不可用时提交提示。

    std::deque<FrameContext> pending_;                        // 按提交顺序保存原图与模式版本，队首结算后出队。
    std::optional<auto_buff::BuffDetector::Detection> ready_; // 已收取、尚待姿态配对或结算的队首检测结果。
    std::chrono::steady_clock::time_point pose_deadline_{};   // 队首结果收取后的姿态等待截止时刻，最多等待 5ms。

    std::uint64_t frames_ = 0; // 累计结算帧数，含姿态不可用帧，不含旧版本或过期丢弃帧。
};
} // namespace runtime
