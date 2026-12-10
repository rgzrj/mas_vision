#pragma once

#include "runtime/command/vision_command.hpp"
#include "auto_aim/armor_detector/armor_detector.hpp"
#include "auto_aim/armor_track/armor_track.hpp"
#include "auto_aim/armor_shoot/armor_shoot.hpp"
#include "auto_aim/debug/armor_debug.hpp"
#include "hardware/serial/pose_pool.hpp"

#include <exception>
#include <filesystem>
#include <vector>

namespace runtime
{
// 视觉线程内部的自瞄执行单元，不创建线程；同步完成检测、姿态配对和结算。
class ArmorPipeline
{
public:
    /**
     * @brief 构造自瞄管线；算法与待处理帧由视觉线程独占。
     * @param config 自瞄 YAML；同目录 hikcamera.yaml 提供相机标定。
     * @param commands 结果写入的指令箱，须存活至管线销毁。
     * @param poses 共享姿态池的只读引用，须存活至管线销毁。
     */
    ArmorPipeline(const std::filesystem::path &config, VisionCommand &commands, const hardware::PosePool &poses);

    /**
     * @brief 重置跟踪、火控和敌方颜色，不发布显示帧。
     * @param blue true 选择蓝色，false 选择红色。
     */
    void reset(bool blue);

    // 通知调试层在当前模式失效时刻清理数值；由主环在模式转换时调用一次。
    void mode_unavailable(std::chrono::steady_clock::time_point timestamp);

    /**
     * @brief 同步处理单帧图像并更新视觉指令；只缺姿态后点时最多阻塞 5ms。
     * @note 等待前后均验收版本与时效，等待期间不持有显示锁或指令锁。
     * @note OpenCV/runtime_error 帧异常撤销指令并重置跟踪、火控，继续沿用检测颜色；其他异常上抛。
     */
    void process(FrameContext frame);

    // 返回累计结算帧数；reset 不清零。
    std::uint64_t frames() const
    {
        return frames_;
    }

private:
    /// 只恢复可恢复帧异常；恢复自身失败继续上抛。
    void handle_frame_failure(VisionState source, const std::exception &error);

    VisionCommand &commands_;                     // 共享指令箱的非拥有引用，用于验收结果或撤销当前模式指令。
    const hardware::PosePool &poses_;             // 构造注入的非拥有只读引用，不保存或修改姿态副本。

    auto_aim::ArmorDetector detector_; // 装甲板二维检测及最近一次只读观测。
    auto_aim::ArmorTrack tracker_;     // 装甲板位姿求解与目标跟踪状态。
    auto_aim::ArmorShoot shooter_;     // 弹道解算、瞄准与开火判定状态。
    auto_aim::ArmorDebug debug_;       // 统一绘制本帧结果，管理显示帧边界与不可用提示。

    std::uint64_t frames_ = 0; // 累计结算帧数，含姿态不可用帧，不含过期丢弃帧。
};
} // namespace runtime
