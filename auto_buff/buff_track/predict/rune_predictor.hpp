#pragma once

#include "auto_buff/buff_track/rune_feature.hpp"
#include "auto_buff/buff_track/track/rune_state.hpp"
#include "rm_utils/algorithm/rune_energy_fitter.hpp"
#include "rm_utils/clock.hpp"

#include <Eigen/Geometry>
#include <opencv2/core/mat.hpp>

#include <cstddef>
#include <vector>

namespace auto_buff
{

// 恒速 / 正弦运动曲线的拟合参数（由 RuneModel 内部持有，不反写回 EKF 状态向量）。
struct RunePrediction
{
    double prediction_speed   = 0.0;   // 恒速线性拟合得到的角速度（斜率），单位 rad/s。
    bool use_prediction_speed = false; // 当前是否采用恒速拟合（与 sine_valid 共同决定导出模型）。
    double prediction_cost    = 0.0;   // 恒速拟合的加权转角残差均方值。

    double sine_C     = 0.0;   // 正弦转角拟合的常数偏置项，单位 rad。
    double sine_v     = 0.0;   // 正弦角速度的基准值，单位 rad/s。
    double sine_a     = 0.0;   // 正弦角速度的振幅，单位 rad/s。
    double sine_omega = 0.0;   // 正弦角速度的角频率，单位 rad/s。
    double sine_phase = 0.0;   // 当前曝光时刻的相位（每帧 predict 随 dt 推进），单位 rad。
    double sine_t     = 0.0;   // 距模型初始化已过去的秒数。
    bool sine_valid   = false; // 当前是否选用了正弦拟合模型。
    double sine_cost  = 0.0;   // 正弦拟合的加权转角残差均方值。

    std::size_t update_count = 0; // 有符板或圆环完成校正的累计帧数（纯预测帧不计入）。
};

// 神符转速曲线拟合器：维护真实校正样本滑窗，并在恒速与正弦模型间择优。
class RunePredictor
{
public:
    /// 清空历史拟合滑窗与正弦优先计时；外部持有的 RunePrediction 由调用方重置。
    void reset();

    /**
     * @brief 用本帧真实完成 EKF 校正的转角样本更新拟合器，并选出恒速或正弦参数。
     * @param pending_count 本帧完成校正的待击板数量（大于 1 时开启 3 秒正弦优先窗口）。
     * @param active_count 本帧完成校正的已激活圆环数量（待击板和圆环均为 0 时不采样）。
     * @param stamp 当前帧曝光时刻，用于维护正弦优先窗口截止时间。
     * @param elapsed_seconds 从模型初始化到本帧的经过时长，单位秒。
     * @param rotation_angle EKF 当前连续累计转角，单位 rad。
     * @param prediction 输出更新后的拟合参数与采样帧计数。
     */
    void correct(int pending_count, int active_count, rm_utils::Timestamp stamp, double elapsed_seconds,
                 double rotation_angle, RunePrediction &prediction);

private:
    rm_utils::RuneEnergyFitter fitter_;      // 恒速 / 正弦能量机关转速数值拟合器。
    rm_utils::Timestamp force_sine_until_{}; // 在此截止时刻前，只要正弦拟合有解就优先采用正弦模型。
};

/**
 * @brief 在状态副本上向未来推进指定时长，再把 5 个符板中心投影回原图像素系（供调试画面绘制）。
 * @param state          当前世界系神符状态（函数内拷贝副本，不改动原状态）。
 * @param seconds        向未来预测的时长，单位秒。
 * @param camera_matrix  原图尺度下的 3x3 相机内参矩阵（CV_64F）。
 * @param distort_coeffs 1x5 相机畸变系数矩阵（CV_64F）。
 * @param T_camera2world 当前帧 OpenCV 相机系（X 右、Y 下、Z 前）到世界系的刚体变换（旋转 + 平移，单位米）。
 * @return 深度有效的可见符板中心像素点列表（feature_id 为 1～5，不含 R 标）。
 */
auto predict_rune_features(const RuneState &state, double seconds, const cv::Mat &camera_matrix,
                           const cv::Mat &distort_coeffs, const Eigen::Isometry3d &T_camera2world)
    -> std::vector<RuneFeature>;

} // namespace auto_buff
