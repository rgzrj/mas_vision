#include "buff_pipeline.hpp"
#include "runtime/command/vision_command.hpp"
#include "mas_log.hpp"

#include <opencv2/core/base.hpp>
#include <optional>
#include <stdexcept>

namespace runtime
{
BuffPipeline::BuffPipeline(const std::filesystem::path &config, VisionCommand &commands, const hardware::PosePool &poses)
    : commands_(commands), poses_(poses), detector_(auto_buff::BuffDetector::create(config)),
      tracker_(config, config.parent_path() / "hikcamera.yaml"), shooter_(config), debug_(config)
{
}

void BuffPipeline::reset(bool blue)
{
    // 检测请求不能随模式切换遗弃，保留原图与版本，后续 poll 收完再验收。
    if (detector_)
        detector_->BuffDetector_Set_Color(blue ? auto_buff::EnemyColor::BLUE : auto_buff::EnemyColor::RED);
    tracker_.reset();
    shooter_.reset();
}

void BuffPipeline::handle_failure(const std::exception &error)
{
    MAS_LOG_ERROR("Buff detector disabled; armor remains available: {}", error.what());
    for (const auto &frame : pending_)
        commands_.clear(frame.state);
    pending_.clear();
    tracker_.reset();
    shooter_.reset();
    detector_.reset(); // 设备故障后的运行时隔离由推理层负责。
}

bool BuffPipeline::submit(FrameContext frame)
{
    if (!detector_)
    {
        commands_.clear(frame.state);
        return false;
    }
    const auto source = frame.state;
    try
    {
        const auto   mode     = frame.state.mode >= BIG_RUNE_RED ? auto_buff::RuneMode::big : auto_buff::RuneMode::small;
        const double exposure = std::chrono::duration<double>(frame.camera.timestamp.time_since_epoch()).count();
        // 元数据先入队，避免 submit 成功后分配失败造成两个 FIFO 脱节。
        pending_.push_back(std::move(frame));
        if (detector_->submit(pending_.back().camera.frame, exposure, mode)) return true;
        pending_.pop_back();
    }
    catch (const std::exception &error)
    {
        commands_.clear(source);
        handle_failure(error);
    }
    return false;
}

void BuffPipeline::poll()
{
    if (!detector_ || pending_.empty()) return;
    std::optional<auto_buff::BuffDetector::Detection> detection;
    try
    {
        detection = detector_->collect();
    }
    catch (const std::exception &error)
    {
        // 收取失败可能发生在解码或精修阶段，尚不能确认请求槽位已释放。
        handle_failure(error);
        return;
    }
    if (!detection) return;
    auto frame = std::move(pending_.front());
    pending_.pop_front();

    try
    {
        if (!commands_.validate_frame(frame)) return;
        const auto pose = poses_.at(frame.camera.timestamp, hardware::PosePool::kPoseWait);
        if (!commands_.validate_frame(frame)) return;

        if (pose)
        {
            tracker_.set_imu_orientation(*pose);
            const auto tracking = tracker_.update(detection->observation, detection->seconds);
            const auto aimed    = shooter_.shoot(tracking, std::chrono::steady_clock::now());
            debug_.draw(frame.camera.timestamp, frame.camera.frame, detection->observation,
                        auto_buff::BuffDebug::Tracking{tracking, aimed});
            if (aimed)
                commands_.submit(frame.state, frame.camera.timestamp,
                                 SendPacket{.found             = true, 
                                            .fire_advice       = std::uint8_t(aimed->fire_advice),
                                            .target_yaw        = float(aimed->aim_yaw), 
                                            .yaw_feedforward   = float(aimed->yaw_ff),
                                            .target_pitch      = float(aimed->aim_pitch), 
                                            .pitch_feedforward = float(aimed->pitch_ff)});
            else
                commands_.clear(frame.state);
        }
        else
        {
            tracker_.reset();
            shooter_.reset();
            debug_.draw(frame.camera.timestamp, frame.camera.frame, detection->observation);
            commands_.clear(frame.state);
        }
        ++frames_;
    }
    catch (const cv::Exception &error)
    {
        handle_frame_failure(frame.state, error);
    }
    catch (const std::runtime_error &error)
    {
        handle_frame_failure(frame.state, error);
    }
    catch (...)
    {
        // 分配失败、逻辑错误等不作为可恢复帧异常；撤销当前指令后交给应用退出边界。
        commands_.clear(frame.state);
        throw;
    }
}

void BuffPipeline::handle_frame_failure(VisionState source, const std::exception &error)
{
    commands_.clear(source);
    MAS_LOG_ERROR("Buff frame failed; tracking reset: {}", error.what());
    tracker_.reset();
    shooter_.reset();
}
} // namespace runtime
