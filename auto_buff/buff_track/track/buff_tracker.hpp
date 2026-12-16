#pragma once

#include "auto_buff/buff_track/pose/rune_camera.hpp"
#include "auto_buff/buff_track/rune_config.hpp"
#include "auto_buff/buff_track/rune_feature.hpp"
#include "auto_buff/buff_track/track/rune_state.hpp"
#include "auto_buff/buff_types.hpp"

#include <Eigen/Geometry>

#include <chrono>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace auto_buff
{
class RuneModel;

// 单帧打符跟踪输出：像素点均在原图坐标系下，三维空间状态均在世界系（X 前、Y 左、Z 上）下。
struct TrackResult
{
    bool initialized = false; // 当前是否已建立有效跟踪模型（不代表已满足开火条件）。
    bool observed    = false; // 本帧是否刚完成初始化，或至少有一个观测点通过了关联校正。
    bool ready       = false; // 模型预热完成且存在有效待击板，允许火控瞄准待击板。

    rm_utils::Timestamp timestamp{}; // 本帧状态对应的相机曝光 / 媒体时刻。

    std::string status = "waiting_for_full_mark";

    std::vector<Board> geometry_boards;               // 本帧由大符激活灯臂轮廓反解出的靶心（单独留作诊断）。
    RuneState state{};                                // 供火控外推的世界系状态快照。
    RuneEkfSnapshot ekf;                              // 原始 EKF 后验与协方差对角线（initialized=false 时无效）。
    std::optional<Eigen::Quaterniond> q_gimbal2world; // 本帧云台系到世界系的旋转四元数（仅供火控画面叠字与曲线显示）。
    std::vector<RuneFeature> predicted;               // 本帧校正前各可见特征在原图上的预测投影点。
    std::vector<RuneFeature> matched;                 // 本帧关联成功并参与校正的实测像素点。
    std::vector<RuneFeature> future;                  // 向未来推进 prediction_seconds 后的 5 个符板中心像素投影。
};

// 打符跟踪入口：串联相机外参更新、单帧 PnP 初始化、大符灯臂板心重建、EKF 滤波与丢失重置。
class RmcsTracker
{
public:
    /**
     * @brief 读取跟踪配置并初始化相机标定（内参、畸变与手眼矩阵由 RuneCamera 内部加载）。
     * @param config_path 打符业务 YAML 路径，auto_buff.track 段下必填 lost_timeout_s 和 prediction_seconds。
     * @param camera_config 含 calibration 与 handeye_calibration 的相机标定 YAML 路径。
     * @note EKF 噪声和关联/初始化门限固定采用 RuneConfig 编译期默认值，不从 YAML 读取。
     */
    RmcsTracker(const std::filesystem::path &config_path, const std::filesystem::path &camera_config);
    ~RmcsTracker();

    /**
     * @brief 输入本帧二维检测结果，执行 PnP 初始化，或推进 EKF 预测 → 关联校正 → 发散/超时检查。
     * @param detection 本帧已按当前 mode 过滤好的二维观测；首次建模型需要 R 标和四端点完整的待击板。
     * @param media_seconds 本帧曝光 / 媒体时间戳，单位秒；时间倒退或间隔超限会自动重置旧模型。
     * @return 本帧跟踪状态、关联特征点与未来投影；尚未建模型时 initialized=false。
     * @note 每次调用在入口消费一次 set_imu_orientation 写入的姿态；即便中途抛异常也不会遗留到下一帧。
     */
    TrackResult update(const RuneObservation &detection, double media_seconds);

    /// 清空 EKF 模型、计时与未消费的当帧云台姿态；已加载的相机内参和手眼标定保持不变。
    void reset();

    /**
     * @brief 用本帧曝光时刻的串口 IMU 四元数更新相机到世界系的变换矩阵 T_camera2world。
     * @param orientation 串口发来的 IMU 本体系到世界系旋转四元数 q_imubody2world（wxyz 顺序，内部自动归一化）。
     * @note 相机标定须配齐手眼矩阵与 R_gimbal2imubody，并在当帧 update() 之前调用。
     */
    void set_imu_orientation(const Eigen::Quaterniond &orientation);

private:
    RuneCamera camera_; // 持有相机内参、畸变、手眼变换及当前帧 T_camera2world。

    std::chrono::steady_clock::time_point init_log_time_{}, lost_log_time_{}; // 日志 5 秒限频时间戳，reset 时不清零。
    std::optional<Eigen::Quaterniond> q_gimbal2world_; // 本帧云台系到世界系旋转四元数，由下一次 update 单帧消费。

    RuneConfig config_;                    // EKF 与 PnP 固定参数（使用编译期默认值）。
    std::unique_ptr<RuneModel> EKF_model_; // 六维 EKF 模型实例；未初始化或丢失重置后为空。

    double last_time_ = -1, corrected_time_ = -1; // 上一帧时间 / 最近一次待击板成功校正的时间，单位秒。
    double timeout_   = 1.5, horizon_ = .1;       // 待击板丢失重置门限 / 调试画面未来投影时长，单位秒。
};

} // namespace auto_buff
