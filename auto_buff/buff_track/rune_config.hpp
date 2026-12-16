#pragma once

namespace auto_buff
{

// EKF 滤波与 PnP 初始化的固定参数（保持 RMCS 原版默认值，不从 YAML 读取）。
// 状态向量顺序：[世界系 x, y, z, 角速度, 转角, 符面偏航角]。
struct RuneConfig
{
    // 6x6 过程噪声矩阵 Q 的对角线元素：位置单位 m²，角度单位 rad²，角速度单位 (rad/s)²。
    double noise_x              = 1e-5;
    double noise_y              = 1e-5;
    double noise_z              = 1e-5;
    double noise_rotation_angle = 1e-3;
    double noise_rotation_speed = 1e-0;
    double noise_face_yaw       = 1e-5;

    // 2x2 像素观测噪声矩阵 R 的对角线元素，对应原图像素 (u, v) 的方差，单位 px²。
    double noise_observation = 20.0;

    // 匈牙利匹配接受观测的平方马氏距离上限。
    double gate_threshold = 13.816;

    // 单帧 PnP 初始化的几何校验门限。
    double init_seed_mean_error = 10.0; // R + 种子板四端点共 5 点的重投影均方根误差上限，单位 px。
    double init_seed_max_error  = 20.0; // 上述 5 点中单点最大重投影误差上限，单位 px。
    double init_center_gate     = 30.0; // 布局验证及观测去重时的板心像素距离门限，单位 px。
    double init_pitch_bound     = 20.0; // 初始化允许的符面法线俯仰角绝对值上限，单位度。

    // 发散判据：符面法线与“世界原点 → 符中心”连线在水平面上的夹角上限，单位度。
    double diverge_face_angle = 45.0;
};

} // namespace auto_buff
