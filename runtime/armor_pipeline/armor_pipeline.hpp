#pragma once

#include "runtime/command/vision_command.hpp"
#include "auto_aim/armor_detector/armor_detector.hpp"
#include "auto_aim/armor_track/armor_track.hpp"
#include "auto_aim/armor_shoot/armor_shoot.hpp"
#include "auto_aim/debug/armor_debug.hpp"
#include "hardware/serial/pose_history.hpp"

#include <filesystem>
#include <optional>

class UserSerial;

namespace runtime
{
// 视觉线程内部的自瞄执行单元，不创建线程；独占算法与待配姿态的检测结果。
class ArmorPipeline
{
public:
    /**
     * @brief 构造自瞄管线；算法与待处理帧由视觉线程独占。
     * @param config 自瞄 YAML；同目录 hikcamera.yaml 提供相机标定。
     * @param commands 结果写入的指令箱，须存活至管线销毁。
     * @param max_age 帧有效期，基于主机 steady_clock。
     */
    ArmorPipeline(const std::filesystem::path &config, VisionCommand &commands,
                  std::chrono::steady_clock::duration max_age);

    /**
     * @brief 丢弃待处理帧并重置跟踪、火控状态，不发布未完成的显示帧。
     * @param blue true 选择蓝色，false 选择红色。
     */
    void reset(bool blue);

    /**
     * @brief 同步检测并保存结果，姿态配对交由 poll 结算。
     * @param camera 含曝光时间的原图；接收后保持像素只读。
     * @param state 本帧模式与版本快照。
     * @return true 已接收；false 已有待处理帧，输入未进入管线。
     */
    bool submit(CameraFrame camera, VisionState state);

    /**
     * @brief 结算待处理帧；姿态后点尚未到达时在 5ms 截止前立即返回。
     * @note serial 与 poses 由同一视觉线程访问；等待期间不持有显示帧锁。
     */
    void poll(UserSerial &serial, hardware::PoseHistory &poses);

    // 是否有已完成检测、尚待结算的帧。
    bool busy() const
    {
        return pending_.has_value();
    }

    // 返回累计结算帧数；reset 不清零。
    std::uint64_t frames() const
    {
        return frames_;
    }

private:
    // 提交的待处理帧与检测结果，等待姿态配对。
    struct Pending
    {
        FrameContext frame;                                  // 原图、曝光时间及提交时绑定的模式版本。
        std::vector<auto_aim::Armor> armors;                 // 本帧二维检测结果，供姿态配对后的跟踪使用。
        std::chrono::steady_clock::time_point pose_deadline; // 姿态后点等待截止时刻，检测完成后最多等待 5ms。
    };

    VisionCommand &commands_;                     // 共享指令箱的非拥有引用，用于验收结果或撤销当前模式指令。
    std::chrono::steady_clock::duration max_age_; // 从曝光时刻起算的最大帧有效期。

    auto_aim::ArmorDetector detector_; // 装甲板二维检测及检测结果绘制。
    auto_aim::ArmorTrack tracker_;     // 装甲板位姿求解与目标跟踪状态。
    auto_aim::ArmorShoot shooter_;     // 弹道解算、瞄准与开火判定状态。
    auto_aim::ArmorDebug debug_;       // 协调显示帧边界，并在姿态不可用时提交提示。
    std::optional<Pending> pending_;   // 已完成检测、尚待结算的单帧；为空表示管线空闲。

    std::uint64_t frames_ = 0; // 累计结算帧数，含姿态不可用帧，不含过期丢弃帧。
};
} // namespace runtime
