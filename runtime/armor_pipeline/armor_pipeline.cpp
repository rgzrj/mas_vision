#include "armor_pipeline.hpp"
#include "runtime/command/vision_command.hpp"
#include "hardware/serial/user_serial.hpp"

namespace runtime
{
ArmorPipeline::ArmorPipeline(const std::filesystem::path &config, VisionCommand &commands,
                             std::chrono::steady_clock::duration max_age)
    : commands_(commands), max_age_(max_age), detector_(config.string()),
      tracker_(config.string(), (config.parent_path() / "hikcamera.yaml").string()), shooter_(config.string()),
      debug_(config)
{
}

void ArmorPipeline::reset(bool blue)
{
    pending_.reset();
    tracker_.reset();
    shooter_.reset();
    detector_.ArmorDetector_Set_Color(blue ? auto_aim::EnemyColor::BLUE : auto_aim::EnemyColor::RED);
}

bool ArmorPipeline::submit(CameraFrame camera, VisionState state)
{
    if (pending_) return false;
    auto armors = detector_.ArmorDetect(camera.frame);
    // 先完成检测再等待姿态后点，用检测耗时吸收串口样本到达延迟。
    pending_.emplace(Pending{{std::move(camera), state},
                             std::move(armors),
                             std::chrono::steady_clock::now() + std::chrono::milliseconds(5)});
    return true;
}

void ArmorPipeline::poll(UserSerial &serial, hardware::PoseHistory &poses)
{
    if (!pending_) return;
    const auto &frame = pending_->frame;
    if (!frame.valid(commands_, max_age_))
    {
        pending_.reset();
        return;
    }
    const auto pose = serial.poseAt(poses, frame.camera.timestamp);
    if (!pose && serial.isQuaternionValid() &&
        poses.latest_timestamp().value_or(std::chrono::steady_clock::time_point{}) < frame.camera.timestamp &&
        std::chrono::steady_clock::now() < pending_->pose_deadline)
        return;

    // 仅在结算时持有显示帧锁；等待姿态或模式切换丢帧时不发布残帧。
    const auto display_frame = debug_.begin_frame(frame.camera.timestamp);
    detector_.draw(frame.camera.frame);
    if (pose)
    {
        tracker_.armor_pose().set_R_gimbal2world(*pose);
        const auto target = tracker_.track(pending_->armors, frame.camera.timestamp, frame.camera.frame);
        const auto aimed  = shooter_.shoot(target, frame.camera.timestamp, tracker_.armor_pose().Get_R_gimbal2world(),
                                           std::chrono::steady_clock::now(), frame.camera.frame);
        if (aimed.found)
            commands_.submit(frame.state, frame.camera.timestamp, max_age_,
                             {true, aimed.aim_yaw, aimed.aim_pitch, std::uint8_t(aimed.should_shoot)});
        else
            commands_.clear(frame.state);
    }
    else
    {
        tracker_.reset();
        shooter_.reset();
        debug_.pose_unavailable(frame.camera.frame);
        commands_.clear(frame.state);
    }
    ++frames_;
    pending_.reset();
}
} // namespace runtime
