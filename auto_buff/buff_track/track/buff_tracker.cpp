#include "buff_tracker.hpp"
#include "rune_model.hpp"
#include "mas_log.hpp"
#include "../predict/rune_predictor.hpp"
#include "../pose/big_activated.hpp"
#include "../pose/rune_pose.hpp"
#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <yaml-cpp/yaml.h>

namespace auto_buff
{
RmcsTracker::RmcsTracker(const std::filesystem::path &config_path, const std::filesystem::path &camera_config)
    : camera_(camera_config)
{
    const auto config   = YAML::LoadFile(config_path.string());
    const auto settings = config["auto_buff"]["track"];

    // 丢失计时和显示预测时长分开配置，均使用媒体/曝光时间，而非循环运行耗时。
    timeout_ = settings["lost_timeout_s"].as<double>();
    horizon_ = settings["prediction_seconds"].as<double>();
    if (!std::isfinite(timeout_) || timeout_ <= 0)
        throw std::runtime_error(config_path.string() + ": auto_buff.track.lost_timeout_s must be finite and positive");
    if (!std::isfinite(horizon_) || horizon_ < 0)
        throw std::runtime_error(config_path.string() +
                                 ": auto_buff.track.prediction_seconds must be finite and nonnegative");

    MAS_LOG_INFO("Buff tracker ready: camera={}, lost_timeout={}s, prediction={}s", camera_config.string(), timeout_,
                 horizon_);
}

RmcsTracker::~RmcsTracker() = default;

void RmcsTracker::set_imu_orientation(const Eigen::Quaterniond &orientation)
{
    q_gimbal2world_ = camera_.set_imu_orientation(orientation);
}

void RmcsTracker::reset()
{
    if (EKF_model_)
        MAS_LOG_DEBUG("Buff model reset");

    EKF_model_.reset();
    last_time_      = -1;
    corrected_time_ = -1;
    q_gimbal2world_.reset();
}

TrackResult RmcsTracker::update(const RuneObservation &detection, double seconds)
{
    // 先消费本帧姿态；异常或内部重建均不把它遗留给后续帧。
    const auto q_gimbal2world = std::exchange(q_gimbal2world_, std::nullopt);
    if (!std::isfinite(seconds) || seconds < 0)
        throw std::runtime_error("Invalid media timestamp");
    // 时间倒退或中断过久时旧模型已不适用；短时漏检仍走下面的 predict 分支。
    if (last_time_ >= 0 && (seconds <= last_time_ || seconds - last_time_ > timeout_))
    {
        MAS_LOG_DEBUG("Buff reset: media time discontinuity, previous={}, current={}", last_time_, seconds);
        reset();
    }
    // 颜色由 mode 决定并在检测层过滤；track 不再判断颜色或按颜色重置模型。
    const auto stamp =
        rm_utils::Timestamp{} + std::chrono::duration_cast<rm_utils::Duration>(std::chrono::duration<double>(seconds));
    // 纯二维观测只在适配层转换一次；模型只消费 R 和符板的几何观测。
    std::vector<auto_buff::RuneIcon> icons;
    std::vector<auto_buff::RuneBullseye> bullseyes;
    for (const auto &marker : detection.markers)
    {
        if (marker.observed)
            icons.push_back(marker);
    }
    for (const auto &b : detection.boards)
    {
        if (b.appearance == Appearance::unknown)
            continue;
        // 初始化必须有完整物理端点；已初始化后缺点板仍可提供中心观测。
        if (b.appearance == Appearance::full_mark && !b.features_valid && !EKF_model_)
            continue;

        // 留存副本
        auto_buff::RuneBullseye converted{};
        converted.center = cv::Point2d(b.center);
        for (int i = 0; i < 4; ++i)
            converted.corners[i] = cv::Point2d(b.corners[i]);
        converted.active = b.appearance == Appearance::single_ring || b.appearance == Appearance::big_activated;
        converted.score  = 1.; // 仅占位作用，score用于传统检测debug使用，track也需复用RuneBullseye
        bullseyes.push_back(converted);
    }
    TrackResult result;

    // 未初始化时只求一次单帧位姿；已有模型时直接复用当前空间状态。
    std::optional<RunePose> frame_pose;
    if (EKF_model_)
    {
        // 将上一帧的状态推进到当前帧时刻
        EKF_model_->predict(seconds - last_time_, stamp, camera_.camera_to_world());
        if (!detection.light_arms.empty())
        {
            const auto state = EKF_model_->state();
            frame_pose       = RunePose{state.center_in_world(), state.face_yaw, state.rotation_angle, {}, {}};
        }
    }
    else
    {
        // 依靠当前图像中的检测结果进行空间位姿求解
        frame_pose = solve_rune_pose(config_, camera_.camera_matrix(), camera_.distort_coeffs(),
                                     camera_.camera_to_world(), icons, bullseyes);
    }

    if (frame_pose && !detection.light_arms.empty())
    {
        std::vector<LightArm> arms;
        for (const auto &arm : detection.light_arms)
            arms.push_back(arm);
        result.geometry_boards =
            reconstruct_big_activated(arms, camera_.camera_matrix(), camera_.distort_coeffs(),
                                      camera_.camera_to_world(), config_, *frame_pose, bullseyes);
        // 初始化帧保留诊断几何；只有已有模型才消费重建的校正观测。
        if (EKF_model_)
        {
            for (const auto &board : result.geometry_boards)
            {
                auto_buff::RuneBullseye converted{};
                converted.center = cv::Point2d(board.center);
                converted.active = true;
                converted.score  = 1.;
                bullseyes.push_back(converted);
            }
        }
    }
    result.q_gimbal2world = q_gimbal2world;
    bool initialized_now  = false;
    // 未初始化时只尝试几何建模；成功后的后续帧才执行 EKF 预测和观测校正。
    if (!EKF_model_)
    {
        if (frame_pose)
        {
            EKF_model_ = std::make_unique<auto_buff::RuneModel>(config_, camera_.camera_matrix(),
                                                                camera_.distort_coeffs(), camera_.camera_to_world(),
                                                                *frame_pose, stamp);
            corrected_time_ = seconds;
            initialized_now = true;

            const auto now = std::chrono::steady_clock::now();
            if (init_log_time_ == std::chrono::steady_clock::time_point{} ||
                now - init_log_time_ >= std::chrono::seconds(5))
            {
                const auto state = EKF_model_->state();
                MAS_LOG_INFO("Buff model initialized: center=[{:.3f},{:.3f},{:.3f}]m, angle={:.3f}rad", state.x,
                             state.y, state.z, state.rotation_angle);
                init_log_time_ = now;
            }
        }
    }
    else
    {
        // 执行当前帧的 EKF 观测校正。
        bool pending_corrected = EKF_model_->correct(icons, bullseyes);
        // 记录最近一次待击板成功校正的时间。
        if (pending_corrected)
            corrected_time_ = seconds;
        const bool diverged = EKF_model_->diverged();
        if (diverged || seconds - corrected_time_ > timeout_)
        {
            const auto now = std::chrono::steady_clock::now();
            if (!diverged && (lost_log_time_ == std::chrono::steady_clock::time_point{} ||
                              now - lost_log_time_ >= std::chrono::seconds(5)))
            {
                MAS_LOG_WARN("Buff model lost: no pending-board correction for {:.3f}s (limit={}s)",
                             seconds - corrected_time_, timeout_);
                lost_log_time_ = now;
            }
            reset();
            result.status = "lost_or_diverged";
        }
    }
    last_time_ = seconds;
    if (!EKF_model_)
    {
        return result;
    }
    result.initialized = true;
    result.timestamp   = stamp;
    result.state       = EKF_model_->state();
    result.ekf         = EKF_model_->ekf_snapshot();
    // 空观测分支已清空 tracked，不会把上一帧的匹配当作本帧新观测。
    result.matched   = EKF_model_->association().matched;
    result.observed  = initialized_now || !result.matched.empty();
    result.predicted = EKF_model_->association().predicted;
    // 上游 converge 恒为 true；实际可用条件由瞄准点预热和待击板有效期决定。
    result.ready  = !result.state.get_aimpoints(stamp).empty();
    result.status = result.observed ? (result.ready ? "tracking" : "warming_up") : "predicting";
    // 未来投影只修改状态副本，直接复用当前相机参数。
    result.future = auto_buff::predict_rune_features(result.state, horizon_, camera_.camera_matrix(),
                                                     camera_.distort_coeffs(), camera_.camera_to_world());
    return result;
}

} // namespace auto_buff
