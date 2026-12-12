#include "rune_predictor.hpp"
#include "auto_buff/buff_track/pose/rune_projection.hpp"

#include <cmath>

namespace auto_buff
{

void RunePredictor::reset()
{
    fitter_.reset();
    force_sine_until_ = rm_utils::Timestamp{};
}

void RunePredictor::correct(int pending_count, int active_count, rm_utils::Timestamp current_stamp, double t_now,
                            double rotation_angle, RunePrediction &prediction)
{
    // 1 秒拟合热身期，避免初始化阶段的零速或零角度扰动拟合。
    constexpr double kFitWarmupSeconds = 1.0;

    // 同帧匹配多个待击板时，沿用上游三秒正弦模型优先窗口。
    if (pending_count > 1)
        force_sine_until_ = current_stamp + std::chrono::seconds{3};

    if (pending_count > 0 || active_count > 0)
    {
        prediction.update_count += 1;

        // 跳过初始化后的首秒，再由拟合器自身检查最小时间跨度与样本窗口。
        if (t_now >= kFitWarmupSeconds)
        {
            fitter_.push(t_now, rotation_angle);

            // 计算恒速与正弦模型的拟合结果；恒速模型的斜率即为预测角速度。
            auto res_linear = fitter_.fit_linear();
            auto res_sine   = fitter_.fit_sine();

            // 常规比较两种模型的代价，并限制正弦振幅；多待击板时优先窗口可覆盖该比较。
            if (res_sine && (!res_linear || current_stamp < force_sine_until_ ||
                             (res_sine->cost < res_linear->cost && res_sine->a >= 0.6)))
            {
                prediction.use_prediction_speed = false;
                prediction.sine_cost            = res_sine->cost;
                prediction.sine_C               = res_sine->C;
                prediction.sine_v               = res_sine->v;
                prediction.sine_a               = res_sine->a;
                prediction.sine_omega           = res_sine->omega;
                // 保存“本帧相位”，后续外推只增加 omega*dt，不再把绝对时间重复代入。
                prediction.sine_phase = res_sine->omega * t_now + res_sine->phi;
                prediction.sine_t     = t_now;
                prediction.sine_valid = true;
            }
            else if (res_linear)
            {
                prediction.prediction_speed     = res_linear->speed;
                prediction.use_prediction_speed = true;
                prediction.prediction_cost      = res_linear->cost;
                prediction.sine_valid           = false;
            }
        }
    }
}

auto predict_rune_features(const RuneState &state, double seconds, const cv::Mat &camera_matrix,
                           const cv::Mat &distort_coeffs, const Eigen::Isometry3d &transform)
    -> std::vector<RuneAssociation::Tracked>
{
    // 修改状态副本，不能影响 tracker 正在使用的当前状态。
    auto future = state;
    future.transition(seconds);

    RuneStateVector values;
    values << future.x, future.y, future.z, future.rotation_speed, future.rotation_angle, future.face_yaw;

    RuneObservable observable{camera_matrix, distort_coeffs, transform};
    observable.update(values);

    auto result = std::vector<RuneAssociation::Tracked>{};
    for (int feature = 1; feature < RuneObservable::kFeatureCount; ++feature)
        if (observable.visible[feature])
            result.push_back({feature, cv::Point2d{observable.points_in_image[feature].x(),
                                                   observable.points_in_image[feature].y()}});

    return result;
}

} // namespace auto_buff
