#include "armor_pipeline.hpp"
#include "runtime/command/vision_command.hpp"
#include "mas_log.hpp"

#include <opencv2/core/base.hpp>
#include <stdexcept>

namespace runtime
{
ArmorPipeline::ArmorPipeline(const std::filesystem::path &config, VisionCommand &commands, const hardware::PosePool &poses)
    : commands_(commands), poses_(poses), detector_(config.string()),
      tracker_(config.string(), (config.parent_path() / "hikcamera.yaml").string()), shooter_(config.string()),
      debug_(config)
{
}

void ArmorPipeline::reset(bool blue)
{
    detector_.ArmorDetector_Set_Color(blue ? auto_aim::EnemyColor::BLUE : auto_aim::EnemyColor::RED);
    tracker_.reset();
    shooter_.reset();
}

void ArmorPipeline::mode_unavailable(std::chrono::steady_clock::time_point timestamp)
{
    debug_.mode_unavailable(timestamp);
}

void ArmorPipeline::process(FrameContext frame)
{
    try
    {
        auto armors = detector_.ArmorDetect(frame.camera.frame);
        // 检测期间帧可能失效，提前丢弃，避免继续等待姿态。
        if (!commands_.validate_frame(frame)) return;
        const auto pose = poses_.at(frame.camera.timestamp, hardware::PosePool::kPoseWait);
        // 等待姿态期间模式可能切换、帧可能过期，更新跟踪与火控前再次校验。
        if (!commands_.validate_frame(frame)) return;

        if (pose)
        {
            tracker_.set_imu_orientation(*pose);
            const auto target = tracker_.track(armors, frame.camera.timestamp, frame.camera.frame);
            const auto aimed  = shooter_.shoot(target, frame.camera.timestamp, tracker_.armor_pose().Get_R_gimbal2world(),
                                                std::chrono::steady_clock::now());
            debug_.draw(frame.camera.timestamp, frame.camera.frame, detector_,
                         auto_aim::ArmorDebug::Tracking{tracker_, shooter_, target, aimed, armors});
            if (aimed.found)
                commands_.submit(frame.state, frame.camera.timestamp,
                                SendPacket{.found             = true, 
                                           .fire_advice       = std::uint8_t(aimed.fire_advice),
                                           .target_yaw        = aimed.aim_yaw, 
                                           .yaw_feedforward   = aimed.yaw_feedforward,
                                           .target_pitch      = aimed.aim_pitch, 
                                           .pitch_feedforward = aimed.pitch_feedforward});
            else
                commands_.clear(frame.state);
        }
        else
        {
            tracker_.reset();
            shooter_.reset();
            debug_.draw(frame.camera.timestamp, frame.camera.frame, detector_);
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
        commands_.clear(frame.state);
        throw;
    }
}

void ArmorPipeline::handle_frame_failure(VisionState source, const std::exception &error)
{
    // 显示帧已按栈展开取消；只重置本管线，检测器颜色设置继续沿用。
    commands_.clear(source);
    MAS_LOG_ERROR("Armor frame failed; tracking reset: {}", error.what());
    tracker_.reset();
    shooter_.reset();
}
} // namespace runtime
