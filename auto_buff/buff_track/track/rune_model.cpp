#include "rune_model.hpp"

#include "auto_buff/buff_track/rune_geometry.hpp"
#include "mas_log.hpp"
#include "rm_utils/algorithm/hungarian.hpp"
#include "rm_utils/algorithm/kalman.hpp"
#include "rm_utils/algorithm/mahalanobis.hpp"
#include "rm_utils/algorithm/math_tools.hpp"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <numbers>

namespace auto_buff
{

RuneModel::RuneModel(const RuneConfig &config, const cv::Mat &camera_matrix, const cv::Mat &distort_coeffs,
                     const Eigen::Isometry3d &T_camera2world, const RunePose &pose, rm_utils::Timestamp timestamp)
    : config_(config), camera_matrix_(camera_matrix), distort_coeffs_(distort_coeffs),
      T_camera2world_(T_camera2world), init_timestamp_(timestamp), current_stamp_(timestamp)
{
    x_[kX]   = pose.center_in_world.x();
    x_[kY]   = pose.center_in_world.y();
    x_[kZ]   = pose.center_in_world.z();
    x_[kW]   = 0.0;
    x_[kA]   = pose.rotation_angle;
    x_[kPsi] = pose.face_yaw_in_world;

    // 初始误差协方差 P_ 的对角线方差（对应 [x, y, z, w, angle, face_yaw]，单位为 m²、(rad/s)²、rad²）。
    P_.diagonal() << 64.0, 64.0, 64.0, 100.0, 25.0, 10.0;
    Q_.diagonal() << config_.noise_x, config_.noise_y, config_.noise_z, config_.noise_rotation_speed,
                     config_.noise_rotation_angle, config_.noise_face_yaw;
    R_.diagonal() << config_.noise_observation, config_.noise_observation;

    update_projection();

    // 初始化保留 R 标（槽位 0）和种子板（槽位 1）两次顺序校正，不套用关联距离门限。
    const std::array<cv::Point2d, 2> seed_pixels{pose.icon_pixel, pose.seed_pixel};
    for (int feature = 0; feature < 2; ++feature)
    {
        const Eigen::Vector2d innovation =
            Eigen::Vector2d{seed_pixels[feature].x, seed_pixels[feature].y} - projection_.points_in_image[feature];
        const ObsJacobian H      = compute_observation_jacobian(feature); // 观测雅可比矩阵
        const ObservationNoise S = innovation_covariance(H);              // 残差协方差，包含观测噪声 + 状态传播带来的不确定性
        update_ekf(innovation, H, S);
    }

    sync_predicted_features();
}

// 更新特征投影
void RuneModel::update_projection()
{
    projection_ = project_rune_geometry(Eigen::Vector3d{x_[kX], x_[kY], x_[kZ]}, x_[kPsi], x_[kA], camera_matrix_,
                                        distort_coeffs_, T_camera2world_);
}

// 同步预测特征; 给关联模块准备预测点
void RuneModel::sync_predicted_features()
{
    association_.predicted.clear();
    for (int feature_id = 0; feature_id < RuneProjection::kFeatureCount; ++feature_id)
    {
        if (!projection_.visible[feature_id])
            continue;

        association_.predicted.push_back({ feature_id, cv::Point2d{projection_.points_in_image[feature_id].x(),
                                            projection_.points_in_image[feature_id].y()},
        });
    }
}

// 计算观测雅可比矩阵 H（状态 -> 像素）
RuneModel::ObsJacobian RuneModel::compute_observation_jacobian(int feature_id) const
{
    if (x_.hasNaN())
        return ObsJacobian::Zero();

    const Eigen::Vector3d &point_in_camera = projection_.points_in_camera[feature_id];
    const double depth                     = point_in_camera.z();
    constexpr double kMinZ                 = 0.1;
    if (depth < kMinZ)
        return ObsJacobian::Zero();

    const double fx = camera_matrix_.at<double>(0, 0);
    const double fy = camera_matrix_.at<double>(1, 1);

    // 2x3 投影雅可比：OpenCV 相机系三维点 -> 图像二维像素（针孔近似，实际重投影仍带畸变）。
    Eigen::Matrix<double, 2, 3> J_camera2pixel;
    J_camera2pixel << fx / depth, 0.0       , -fx * point_in_camera.x() / (depth * depth),
                      0.0       , fy / depth, -fy * point_in_camera.y() / (depth * depth);

    // 3x3 旋转矩阵：世界系 -> OpenCV 相机系。
    const Eigen::Matrix3d R_world2camera = T_camera2world_.rotation().transpose().eval();

    // 3x6 状态雅可比：EKF 六维状态 -> 特征点世界系三维坐标。
    Eigen::Matrix<double, 3, 6> J_state2world = Eigen::Matrix<double, 3, 6>::Zero();
    J_state2world(0, kX) = 1.0;
    J_state2world(1, kY) = 1.0;
    J_state2world(2, kZ) = 1.0;

    const double angle                 = x_[kA];
    const double face_yaw              = x_[kPsi];
    const Eigen::Matrix3d R_rune2world = rune_face_to_world(face_yaw); // 3x3 旋转矩阵：符面局部系 -> 世界系。

    Eigen::Vector3d point_in_rune = Eigen::Vector3d::Zero();
    if (feature_id == RuneProjection::kFeatureIcon)
    {
        point_in_rune = RunePagePoints::kIcon;
    }
    else
    {
        const int slot     = feature_id - 1;
        const double alpha = angle + slot * 2.0 * std::numbers::pi / 5.0;
        point_in_rune      = rune_board_point(slot, angle);

        // 符板绕中心旋转的局部切向向量（局部坐标对转角 kA 的导数），旋到世界系后填入第 kA 列。
        const Eigen::Vector3d tangent_in_rune(kRuneGlobalRadius * std::cos(alpha),
                                              kRuneGlobalRadius * std::sin(alpha), 0.0);
        J_state2world.col(kA) = R_rune2world * tangent_in_rune;
    }
    J_state2world.col(kPsi) = Eigen::Vector3d::UnitZ().cross(R_rune2world * point_in_rune);

    // 链式相乘：(camera -> pixel) * (world -> camera) * (state -> world) = (state -> pixel)。
    ObsJacobian H;
    H.noalias() = J_camera2pixel * R_world2camera * J_state2world;
    return H;
}

RuneModel::ObservationNoise RuneModel::innovation_covariance(const ObsJacobian &H) const
{
    return H * P_ * H.transpose() + R_;
}

bool RuneModel::update_ekf(const Eigen::Vector2d &innovation, const ObsJacobian &H, const ObservationNoise &S)
{
    if (!innovation.allFinite() || !H.allFinite() || !S.allFinite())
        return false;

    const ObservationNoise S_inv = S.inverse();
    if (!S_inv.allFinite())
        return false;

    const KalmanGain K = P_ * H.transpose() * S_inv;

    StateVector next_x = x_;
    next_x.noalias() += K * innovation;
    if (!next_x.allFinite())
        return false;

    next_x[kPsi] = rm_utils::limit_rad(next_x[kPsi]);

    P_ = rm_utils::util::correct_covariance(P_, H, K, R_);
    x_ = next_x;

    update_projection();
    return true;
}

void RuneModel::predict(double dt, rm_utils::Timestamp now, const Eigen::Isometry3d &T_camera2world)
{
    T_camera2world_ = T_camera2world;
    current_stamp_  = now;

    // EKF 预测按恒角速度推进转角；正弦/恒速拟合参数单独推进，用于导出角速度与未来状态。
    x_[kA]   = x_[kA] + x_[kW] * dt;
    x_[kPsi] = rm_utils::limit_rad(x_[kPsi]);

    Covariance F = Covariance::Identity();
    F(kA, kW)    = dt;
    P_           = rm_utils::util::predict_covariance(P_, F, Q_);

    if (prediction_.sine_valid)
    {
        prediction_.sine_t += dt;
        prediction_.sine_phase += prediction_.sine_omega * dt;
    }

    update_projection();
}

std::vector<std::optional<int>> RuneModel::match_observations(std::span<const RawObservation> observations) const
{
    const int obs_count  = static_cast<int>(observations.size());
    constexpr int kSlots = RuneProjection::kFeatureCount;

    // 统一兼容判据：特征当前可见，且 R 标只配 0 号槽、符板/圆环只配 1～5 号槽。
    const auto can_match = [&](const RawObservation &obs, int slot) noexcept
    {
        return projection_.visible[slot] && (obs.is_icon == (slot == RuneProjection::kFeatureIcon));
    };

    std::array<ObservationNoise, kSlots> prior_S{};
    for (int slot = 0; slot < kSlots; ++slot)
    {
        const bool needed = std::ranges::any_of(observations, [&](const auto &obs) { return can_match(obs, slot); });
        if (needed)
            prior_S[slot] = innovation_covariance(compute_observation_jacobian(slot));
    }

    // 用平方马氏距离构造代价矩阵；不可见点或类型不符组合保持无穷大，由匈牙利虚拟节点拒绝超门限观测。
    constexpr double kInf = std::numeric_limits<double>::max() / 4.0;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> cost(obs_count, kSlots);
    cost.setConstant(kInf);

    for (int i = 0; i < obs_count; ++i)
    {
        for (int slot = 0; slot < kSlots; ++slot)
        {
            if (!can_match(observations[i], slot))
                continue;

            const Eigen::Vector2d innovation = observations[i].pixel - projection_.points_in_image[slot];
            if (const auto d2 = rm_utils::util::mahalanobis_distance(innovation, prior_S[slot]))
                cost(i, slot) = *d2;
        }
    }

    return rm_utils::util::hungarian_assign(cost, config_.gate_threshold);
}

bool RuneModel::correct(std::span<const RuneIcon> icons, std::span<const RuneBullseye> bullseyes)
{
    for (std::size_t blade = 0; blade < blade_inactive_.size(); ++blade)
    {
        if (current_stamp_ >= blade_inactive_timeout_[blade])
            blade_inactive_[blade] = false;
    }

    sync_predicted_features();

    std::vector<RawObservation> observations;
    observations.reserve(icons.size() + bullseyes.size());
    for (const auto &ic : icons)
        observations.push_back({Eigen::Vector2d{ic.center.x, ic.center.y}, true, false});
    for (const auto &bs : bullseyes)
        observations.push_back({Eigen::Vector2d{bs.center.x, bs.center.y}, false, !bs.active});

    if (observations.empty())
    {
        // 空观测只刷新投影和板位有效期，不校正、不向拟合器添加预测点。
        association_.matched.clear();
        return false;
    }

    const auto assignments = match_observations(observations);

    association_.matched.clear();
    int inactive_corrected = 0;
    int active_corrected   = 0;

    for (std::size_t i = 0; i < observations.size(); ++i)
    {
        if (!assignments[i])
            continue;

        const int slot = *assignments[i];
        if (slot < 0 || slot >= RuneProjection::kFeatureCount)
            continue;

        // 前一个观测的更新可能把当前特征推到近裁剪面后，不能将零增益校正计为成功观测。
        if (!projection_.visible[slot])
            continue;

        // 每条匹配观测必须按最新状态 x_、协方差 P_ 与投影重算一次 H 和 S，不复用匹配阶段的先验。
        const Eigen::Vector2d innovation = observations[i].pixel - projection_.points_in_image[slot];
        const ObsJacobian H              = compute_observation_jacobian(slot);
        const ObservationNoise S         = innovation_covariance(H);
        if (!rm_utils::util::mahalanobis_distance(innovation, S))
            continue;

        if (!update_ekf(innovation, H, S))
            continue;

        if (!observations[i].is_icon && slot != RuneProjection::kFeatureIcon)
        {
            const auto blade = static_cast<std::size_t>(slot - 1);
            if (observations[i].is_inactive)
            {
                blade_inactive_[blade] = true;
                ++inactive_corrected;
                blade_inactive_timeout_[blade] = current_stamp_ + kInactiveTimeout;
            }
            else
            {
                ++active_corrected;
            }
        }
        association_.matched.push_back({slot, cv::Point2d{observations[i].pixel.x(), observations[i].pixel.y()}});
    }

    const double elapsed = std::chrono::duration<double>(current_stamp_ - init_timestamp_).count();
    predictor_.correct(inactive_corrected, active_corrected, current_stamp_, elapsed, x_[kA], prediction_);

    return inactive_corrected > 0;
}

bool RuneModel::diverged() const
{
    // 符面背向法线与“世界系原点 -> 符心”连线的水平夹角，正常正对时应远小于 45 度。
    double face_angle = std::numeric_limits<double>::quiet_NaN();
    if (const double r_xy = std::hypot(x_[kX], x_[kY]); r_xy > 0.5)
    {
        const double to_center = std::atan2(x_[kY], x_[kX]);
        face_angle             = std::abs(rm_utils::limit_rad(x_[kPsi] - to_center));
    }

    const std::array checks{
        P_(kX, kX) > 150.0,
        P_(kY, kY) > 150.0,
        std::abs(x_[kX]) > 15.0,
        std::abs(x_[kY]) > 15.0,
        std::abs(x_[kZ]) > 5.0,
        std::abs(x_[kW]) > 10.0 * std::numbers::pi,
        face_angle > rm_utils::deg2rad(config_.diverge_face_angle),
        x_.hasNaN(),
        !x_.allFinite(),
    };
    if (std::ranges::any_of(checks, std::identity{}))
    {
        // 限频跨越模型重建，避免不稳定观测导致每帧输出整组状态。
        static thread_local std::chrono::steady_clock::time_point log_time{};
        const auto now = std::chrono::steady_clock::now();
        if (log_time == std::chrono::steady_clock::time_point{} || now - log_time >= std::chrono::seconds(5))
        {
            constexpr std::array reasons{"cov_x", "cov_y",      "range_x",   "range_y",        "range_z",
                                         "speed", "face_angle", "state_nan", "state_nonfinite"};
            const auto failed = std::ranges::find(checks, true) - checks.begin();
            MAS_LOG_WARN("Rune diverged: reason={}, state=[{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f}], "
                         "cov_diag=[{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f}], face_angle={:.4f}, update_count={}",
                         reasons[failed], x_[kX], x_[kY], x_[kZ], x_[kW], x_[kA], x_[kPsi], P_(kX, kX), P_(kY, kY),
                         P_(kZ, kZ), P_(kW, kW), P_(kA, kA), P_(kPsi, kPsi), face_angle, prediction_.update_count);
            log_time = now;
        }
        return true;
    }
    return false;
}

RuneState RuneModel::state() const noexcept
{
    return RuneState{
        .x               = x_[kX],
        .y               = x_[kY],
        .z               = x_[kZ],
        .start_timestamp = init_timestamp_,
        .rotation_speed  = prediction_.sine_valid
                               ? prediction_.sine_v + prediction_.sine_a * std::sin(prediction_.sine_phase)
                               : (prediction_.use_prediction_speed ? prediction_.prediction_speed : x_[kW]),
        .rotation_angle       = x_[kA],
        .face_yaw             = x_[kPsi],
        .inactive             = blade_inactive_,
        .use_prediction_speed = prediction_.use_prediction_speed,
        .prediction_cost      = prediction_.sine_valid ? prediction_.sine_cost : prediction_.prediction_cost,
        .sine_C               = prediction_.sine_C,
        .sine_v               = prediction_.sine_v,
        .sine_a               = prediction_.sine_a,
        .sine_omega           = prediction_.sine_omega,
        .sine_phase           = prediction_.sine_phase,
        .sine_t               = prediction_.sine_t,
        .sine_valid           = prediction_.sine_valid,
        .update_count         = prediction_.update_count,
    };
}

RuneEkfSnapshot RuneModel::ekf_snapshot() const noexcept
{
    RuneEkfSnapshot result;
    for (int i = 0; i < 6; ++i)
    {
        result.state[i]    = x_[i];
        result.variance[i] = P_(i, i);
    }
    return result;
}

const RuneAssociation &RuneModel::association() const
{
    return association_;
}

} // namespace auto_buff
