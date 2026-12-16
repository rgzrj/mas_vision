#pragma once

#include "rm_utils/clock.hpp"

#include <Eigen/Core>

#include <array>
#include <cstddef>
#include <vector>

namespace auto_buff
{

// 世界系（X 前、Y 左、Z 上）下的三维瞄准点与方向前馈（保留 RMCS 原接口）。
struct AimPoint
{
    Eigen::Vector3d position = Eigen::Vector3d::Zero(); // 世界系三维坐标，单位米。

    bool valid           = true;
    Eigen::Vector3d ff_v = Eigen::Vector3d::Zero(); // 瞄准射线方向角速度，单位 rad/s；当前前馈禁用，恒为零。
    Eigen::Vector3d ff_a = Eigen::Vector3d::Zero(); // 瞄准射线方向角加速度，单位 rad/s²；当前前馈禁用，恒为零。

    AimPoint() = default;
    AimPoint(double x, double y, double z, bool valid = true) : position(x, y, z), valid(valid) {}
    explicit AimPoint(const Eigen::Vector3d &point, bool valid = true) : position(point), valid(valid) {}
};

using AimPoints = std::vector<AimPoint>;

// 神符在世界系下的跟踪状态快照：track 导出当前状态，predict 和 shoot 在状态副本上向未来推进。
struct RuneState
{
    // 神符转动中心在世界系（X 前、Y 左、Z 上）下的位置，单位米。
    double x;
    double y;
    double z;

    rm_utils::Timestamp start_timestamp; // 模型建立时刻，用于判断匀速 3 秒 / 正弦 6 秒预热是否完成。

    double rotation_speed; // 当前采用的角速度（优先取运动拟合，否则取 EKF），单位 rad/s。
    double rotation_angle; // 连续累计转角（不每帧折回 [-pi, pi]，供曲线拟合使用），单位 rad。
    double face_yaw = 0;   // 符面背向法线在世界水平面内的偏航角，单位 rad。

    std::array<bool, 5> inactive; // 5 个板位是否仍待击打（沿用 RMCS 命名：true 表示待击打）。

    bool use_prediction_speed = false; // 是否选中了恒速线性拟合（为 false 时再看 sine_valid）。
    double prediction_cost    = 0.0;   // 当前采用拟合模型的加权转角残差均方值。

    double sine_C     = 0.0;   // 正弦转角拟合的常数项，单位 rad（保留以对照 RMCS 拟合输出）。
    double sine_v     = 0.0;   // 正弦角速度的基准偏置，单位 rad/s。
    double sine_a     = 0.0;   // 正弦角速度的振幅，单位 rad/s。
    double sine_omega = 0.0;   // 正弦角速度的角频率，单位 rad/s。
    double sine_phase = 0.0;   // 当前时刻相位 omega * t + phi，单位 rad（不是初相 phi）。
    double sine_t     = 0.0;   // 距模型初始化已过去的秒数。
    bool sine_valid   = false; // 当前是否使用正弦模型积分推进转角。

    std::size_t update_count = 0; // 至少有一块符板或圆环完成校正的累计帧数（不含纯预测或仅 R 标校正）。

    /**
     * @brief 按恒速或正弦解析积分把当前状态向未来推进（调用前请先拷贝副本，避免改动跟踪后验）。
     * @param seconds 向未来推进的时长，单位秒。
     */
    auto transition(double seconds) -> void;

    /// 返回神符转动中心在世界系下的三维坐标 (x, y, z)，单位米。
    auto center_in_world() const -> Eigen::Vector3d;

    /**
     * @brief 取得当前首个有效待击板在世界系下的瞄准点。
     * @param now 用于检查三秒/六秒预热是否完成的当前时刻。
     * @return 未满预热时长或无待击板时返回空列表；否则返回按固定板位顺序找到的首个待击板。
     */
    auto get_aimpoints(rm_utils::Timestamp now) const -> AimPoints;
};

// EKF 原始后验状态与协方差对角线快照（角速度未经运动拟合替换，仅供曲线与诊断显示）。
// 下标顺序固定为：[世界 x (m), y (m), z (m), 角速度 (rad/s), 转角 (rad), 符面偏航角 (rad)]。
struct RuneEkfSnapshot
{
    std::array<double, 6> state{};    // 6x1 后验状态向量 x。
    std::array<double, 6> variance{}; // 6x6 后验协方差矩阵 P 的对角线方差项，单位为对应状态单位的平方。
};

} // namespace auto_buff
