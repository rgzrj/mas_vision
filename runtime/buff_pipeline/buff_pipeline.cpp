#include "buff_pipeline.hpp"
#include "runtime/command/vision_command.hpp"
#include "hardware/serial/user_serial.hpp"
#include "mas_log.hpp"

namespace runtime
{
BuffPipeline::BuffPipeline(const std::filesystem::path &config, VisionCommand &commands,
                           std::chrono::steady_clock::duration max_age)
    : commands_(commands), max_age_(max_age), detector_(auto_buff::BuffDetector::create(config)),
      tracker_(config, config.parent_path() / "hikcamera.yaml"), shooter_(config), debug_(config)
{
}

void BuffPipeline::reset()
{
    // 检测请求不能随模式切换遗弃，保留原图与版本，后续 poll 收完再验收。
    tracker_.reset();
    shooter_.reset();
}

void BuffPipeline::disable(const std::exception &error)
{
    MAS_LOG_ERROR("Buff detector disabled; armor remains available: {}", error.what());
    for (const auto &frame : pending_)
        commands_.clear(frame.state);
    pending_.clear();
    ready_.reset();
    reset();
    detector_.reset(); // 设备故障后的运行时隔离由推理层负责，管线仍按独占所有权销毁检测器。
}

bool BuffPipeline::submit(CameraFrame camera, VisionState state, bool blue)
{
    if (!detector_)
    {
        commands_.clear(state);
        return false;
    }
    detector_->BuffDetector_Set_Color(blue ? auto_buff::EnemyColor::BLUE : auto_buff::EnemyColor::RED);
    const auto   mode     = state.mode >= BIG_RUNE_RED ? auto_buff::RuneMode::big : auto_buff::RuneMode::small;
    const double exposure = std::chrono::duration<double>(camera.timestamp.time_since_epoch()).count();
    // 元数据先入队，避免 submit 成功后分配失败造成两个 FIFO 脱节。
    pending_.push_back({std::move(camera), state});
    try
    {
        if (detector_->submit(pending_.back().camera.frame, exposure, mode)) return true;
        pending_.pop_back();
    }
    catch (const std::exception &error)
    {
        disable(error);
    }
    return false;
}

void BuffPipeline::poll(UserSerial &serial, hardware::PoseHistory &poses)
{
    if (!detector_ || pending_.empty()) return;
    if (!ready_)
    {
        try
        {
            ready_         = detector_->collect();
            pose_deadline_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(5);
        }
        catch (const std::exception &error)
        {
            disable(error);
            return;
        }
    }
    if (!ready_) return;

    const auto &frame = pending_.front();
    // 先收完旧请求再验收版本，既释放旧图引用，也避免旧结果影响新模式。
    if (!frame.valid(commands_, max_age_))
    {
        ready_.reset();
        pending_.pop_front();
        return;
    }
    const auto pose = serial.poseAt(poses, frame.camera.timestamp);
    if (!pose && serial.isQuaternionValid() &&
        poses.latest_timestamp().value_or(std::chrono::steady_clock::time_point{}) < frame.camera.timestamp &&
        std::chrono::steady_clock::now() < pose_deadline_)
        return;

    // 姿态等待已结束，显示帧锁只覆盖本次结算，不保存到 ready_ 或 pending_。
    const auto display_frame = debug_.begin_frame(frame.camera.timestamp);
    detector_->draw(*ready_);
    std::optional<SendPacket> packet;
    if (pose)
    {
        tracker_.set_imu_orientation(*pose);
        const auto tracking = tracker_.update(*ready_, ready_->seconds, ready_->image);
        if (tracking.initialized) shooter_.update({std::chrono::steady_clock::now()});
        const auto aimed = shooter_.shoot(tracking, ready_->image);
        if (aimed)
            packet =
                SendPacket{true, float(aimed->aim_yaw), float(aimed->aim_pitch), std::uint8_t(aimed->should_shoot)};
    }
    else
    {
        reset();
        debug_.pose_unavailable(ready_->image);
    }
    if (packet)
        commands_.submit(frame.state, frame.camera.timestamp, max_age_, *packet);
    else
        commands_.clear(frame.state);
    ++frames_;
    ready_.reset();
    pending_.pop_front();
}
} // namespace runtime
