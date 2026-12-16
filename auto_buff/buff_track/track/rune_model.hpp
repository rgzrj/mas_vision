#pragma once

// buff_track 内部实现头文件：仅供 buff_tracker.cpp 与跟踪单元测试包含；外部模块请通过 buff_tracker.hpp 访问。

#include "auto_buff/buff_track/pose/rune_pose.hpp"
#include "auto_buff/buff_track/predict/rune_predictor.hpp"
#include "auto_buff/buff_track/rune_config.hpp"
#include "auto_buff/buff_track/rune_feature.hpp"
#include "auto_buff/buff_track/rune_projection.hpp"
#include "auto_buff/buff_track/track/rune_state.hpp"
#include "auto_buff/buff_types.hpp"
#include "rm_utils/clock.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core/mat.hpp>

#include <array>
#include <chrono>
#include <optional>
#include <span>
#include <vector>

namespace auto_buff
{

// 神符六维 EKF 跟踪模型：独占滤波状态、5 个板位的待击有效期及转速曲线拟合，不接触检测器或串口。
class RuneModel
{
public:
    /**
     * @brief 用相机内参、当帧相机位姿与单帧 PnP 初值直接构造并完成 EKF 初始化（无未初始化空壳状态）。
     * @param config         EKF 过程/观测噪声与数据关联门限参数。
     * @param camera_matrix  原图尺度下的 3x3 相机内参矩阵（CV_64F，模型存活期间保持不变）。
     * @param distort_coeffs 1x5 相机畸变系数矩阵（CV_64F，模型存活期间保持不变）。
     * @param T_camera2world 初始化当帧 OpenCV 相机系（X 右、Y 下、Z 前）到世界系的刚体变换（单位米）。
     * @param pose           单帧 PnP 求出的世界系神符初始位姿（内部不再重复跑 PnP）。
     * @param timestamp      初始化当帧曝光时刻。
     */
    RuneModel(const RuneConfig &config, const cv::Mat &camera_matrix, const cv::Mat &distort_coeffs,
              const Eigen::Isometry3d &T_camera2world, const RunePose &pose, rm_utils::Timestamp timestamp);
    ~RuneModel() noexcept = default;

    RuneModel(const RuneModel &)            = delete;
    RuneModel &operator=(const RuneModel &) = delete;

    /**
     * @brief 用本帧相机位姿按恒定角速度推进 EKF 状态与协方差矩阵，并同步刷新图像投影与正弦相位。
     * @param dt             距上一帧的时间间隔，单位秒。
     * @param now            当前帧曝光时刻，用于检查待击板有效期及后续拟合采样。
     * @param T_camera2world 当前帧 OpenCV 相机系（X 右、Y 下、Z 前）到世界系的刚体变换（单位米）。
     */
    void predict(double dt, rm_utils::Timestamp now, const Eigen::Isometry3d &T_camera2world);

    /**
     * @brief 用马氏距离和匈牙利算法匹配本帧图像观测，再逐点校正 EKF 状态。
     * @param icons     本帧 R 标候选（仅允许与 0 号 R 特征槽位匹配）。
     * @param bullseyes 本帧待击板或已激活圆环（仅允许与 1～5 号符板中心槽位匹配）。
     * @return 至少有一块待击板成功完成校正时返回 true；仅校正了 R 标或圆环时返回 false（供外部丢失计时使用）。
     */
    [[nodiscard]] bool correct(std::span<const RuneIcon> icons, std::span<const RuneBullseye> bullseyes);

    /// 检查位置、转速、协方差对角项及符面朝向是否超出合理物理范围（发散）。
    bool diverged() const;

    /// 导出供预测与火控使用的世界系状态快照（角速度优先取正弦拟合，其次恒速拟合，最后取 EKF）。
    RuneState state() const noexcept;

    /// 导出未经拟合替换的原始 EKF 6 维状态与协方差矩阵 P 对角线方差。
    RuneEkfSnapshot ekf_snapshot() const noexcept;

    /// 返回本帧校正前预测投影点与关联成功的实测像素点（只读引用，不复制容器）。
    const RuneAssociation &association() const;

private:
    // 6x1 状态向量顺序：[世界系 x, y, z, 角速度 w, 连续转角 angle, 符面偏航角 face_yaw]。
    using StateVector = Eigen::Matrix<double, 6, 1>;

    static constexpr int kX   = 0; // 神符中心在世界系 X 轴坐标（前），单位米。
    static constexpr int kY   = 1; // 神符中心在世界系 Y 轴坐标（左），单位米。
    static constexpr int kZ   = 2; // 神符中心在世界系 Z 轴坐标（上），单位米。
    static constexpr int kW   = 3; // 神符旋转角速度，单位 rad/s。
    static constexpr int kA   = 4; // 0 号符板连续累计转角，单位 rad。
    static constexpr int kPsi = 5; // 符面背向法线在世界水平面内的偏航角，单位 rad。

    using Covariance       = Eigen::Matrix<double, 6, 6>; // 6x6 状态误差协方差矩阵 P。
    using ProcessNoise     = Eigen::Matrix<double, 6, 6>; // 6x6 过程噪声协方差矩阵 Q。
    using ObservationNoise = Eigen::Matrix<double, 2, 2>; // 2x2 单特征像素观测噪声 / 新息协方差矩阵（R / S）。
    using KalmanGain       = Eigen::Matrix<double, 6, 2>; // 6x2 卡尔曼增益矩阵 K（二维像素残差 -> 六维状态修正）。
    using ObsJacobian      = Eigen::Matrix<double, 2, 6>; // 2x6 观测雅可比矩阵 H（六维状态 -> 二维图像像素偏导）。

    static constexpr auto kInactiveTimeout = std::chrono::milliseconds{100}; // 待击板观测有效期。

    // 单条二维图像观测：统一封装 R 标、待击板和已激活圆环，供全局匹配与顺序更新使用。
    struct RawObservation
    {
        Eigen::Vector2d pixel = Eigen::Vector2d::Zero(); // 原图像素坐标 (u, v)。
        bool is_icon          = false;                   // true 为 R 标（仅配 0 号槽）；false 为符板/圆环（仅配 1～5 号槽）。
        bool is_inactive      = false;                   // true 为待击板（更新后刷新该板位 100ms 有效期）。
    };

    // 用当前状态 x_ 与相机位姿 T_camera2world_ 刷新 6 个特征的相机系坐标与图像投影。
    void update_projection();

    // 将当前可见的特征投影点写入 association_.predicted（不改动 association_.matched）。
    void sync_predicted_features();

    // 求指定特征槽位的 2x6 观测雅可比矩阵 H。
    ObsJacobian compute_observation_jacobian(int feature_id) const;

    // 基于当前协方差 P_ 计算 2x2 新息协方差 S = H * P_ * H^T + R_。
    ObservationNoise innovation_covariance(const ObsJacobian &H) const;

    // 基于本帧统一先验构造马氏距离代价矩阵，并用匈牙利算法求一对一匹配（返回每条观测对应的槽位号）。
    std::vector<std::optional<int>> match_observations(std::span<const RawObservation> observations) const;

    // 用单条二维像素残差执行一次 EKF 状态与协方差更新，成功后同步刷新 projection_。
    bool update_ekf(const Eigen::Vector2d &innovation, const ObsJacobian &H, const ObservationNoise &S);

    RuneConfig config_{};
    cv::Mat camera_matrix_;                                            // 原图尺度下的 3x3 相机内参矩阵（CV_64F）。
    cv::Mat distort_coeffs_;                                           // 1x5 相机畸变系数矩阵（CV_64F）。
    Eigen::Isometry3d T_camera2world_ = Eigen::Isometry3d::Identity(); // 当前帧 OpenCV 相机系到世界系的刚体变换（米）。

    StateVector x_      = StateVector::Zero();      // 6x1 当前状态估计向量 x。
    Covariance P_       = Covariance::Zero();       // 6x6 当前状态误差协方差矩阵 P。
    ProcessNoise Q_     = ProcessNoise::Zero();     // 6x6 固定过程噪声协方差矩阵 Q。
    ObservationNoise R_ = ObservationNoise::Zero(); // 2x2 固定像素观测噪声协方差矩阵 R。

    RuneProjection projection_{};   // 当前状态 x_ 对应的 6 特征投影缓存。
    RuneAssociation association_{}; // 本帧预测投影点与关联成功观测点（供外部诊断读取）。

    std::array<bool, 5> blade_inactive_{};                        // 5 个板位是否仍待击打（沿用 RMCS inactive 命名）。
    std::array<rm_utils::Timestamp, 5> blade_inactive_timeout_{}; // 各板位待击状态的有效截止时刻。
    rm_utils::Timestamp init_timestamp_{};                        // 模型建立时刻。
    rm_utils::Timestamp current_stamp_{};                         // 最近一帧曝光时刻。

    RunePredictor predictor_;   // 转速曲线拟合器（滑窗维护真实校正样本）。
    RunePrediction prediction_; // 当前选中的恒速 / 正弦拟合参数（不反写回 EKF 状态 x_）。
};

} // namespace auto_buff
