#pragma once

#include "runtime/command/vision_command.hpp"
#include "auto_buff/buff_detect/buff_detector.hpp"
#include "auto_buff/buff_track/track/buff_tracker.hpp"
#include "auto_buff/buff_shoot/rune_shooter.hpp"
#include "auto_buff/debug/buff_debug.hpp"
#include "hardware/serial/pose_pool.hpp"

#include <deque>
#include <exception>
#include <filesystem>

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
     * @param poses 共享姿态池的只读引用，须存活至管线销毁。
     */
    BuffPipeline(const std::filesystem::path &config, VisionCommand &commands, const hardware::PosePool &poses);

    /**
     * @brief 重置跟踪、火控与敌方颜色；保留在途请求及其提交时的颜色。
     * @param blue 后续提交帧的敌方颜色，true 为蓝色。
     */
    void reset(bool blue);

    /**
     * @brief 接收原图与模式快照；异步结果由 poll 收取，检测异常时停用打符。
     * @param frame 含曝光时间的原图及提交模式版本；接收后至收取前保持像素只读。
     * @return true 已接收；false 检测器不可用、满槽或提交失败。
     */
    bool submit(FrameContext frame);

    /**
     * @brief 非阻塞收取检测，再配对姿态；旧模式结果直接丢弃，收取失败时停用打符。
     * @note 成功收取后的 OpenCV/runtime_error 帧异常只重置跟踪与火控，保留其余请求；其他异常上抛。
     * @note 单次最多收取一帧；旧版本不查姿态，只缺后点时等待预算最多 5ms。
     * @note 只读使用姿态池，等待期间不持有显示锁或指令锁。
     */
    void poll();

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
    // 只恢复当前帧算法状态；不销毁检测器，也不丢弃其他在途请求。
    void handle_frame_failure(VisionState source, const std::exception &error);

    // 提交与收取失败共用收尾，撤销在途指令并停用检测器。
    void handle_failure(const std::exception &error);

    VisionCommand &commands_;         // 共享指令箱的非拥有引用，用于验收结果或撤销对应版本指令。
    const hardware::PosePool &poses_; // 构造注入的非拥有只读引用，不保存或修改姿态副本。

    std::unique_ptr<auto_buff::BuffDetector> detector_; // 独占检测器；初始化失败或停用后为空。
    auto_buff::RmcsTracker tracker_;                    // 打符位姿求解、运动模型与跟踪状态。
    auto_buff::RuneShooter shooter_;                    // 预测瞄准与开火判定状态。
    auto_buff::BuffDebug debug_;                        // 统一持有绘制组件及显示帧边界。

    std::deque<FrameContext> pending_; // 按提交顺序保存原图与模式版本，队首结算后出队。

    std::uint64_t frames_ = 0; // 累计结算帧数，含姿态不可用帧，不含旧版本或过期丢弃帧。
};
} // namespace runtime
