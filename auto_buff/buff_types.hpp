#pragma once

#include <Eigen/Geometry>
#include <opencv2/core/types.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <string>
#include <vector>

namespace auto_buff
{

// UNKNOWN 表示观测颜色未确定；目标检测颜色使用 RED 或 BLUE。
enum class EnemyColor
{
    UNKNOWN,
    RED,
    BLUE
};

enum class RuneMode
{
    unknown,
    small,
    big
};

enum class Appearance
{
    unknown,      // 无法判定。
    full_mark,    // 待击打符板。
    single_ring,  // 小符打击后圆环。
    big_activated // 大符激活灯臂对应的板心。
};

// 传统检测与 YOLO 共用的符板观测。
// 图像坐标以左上角为原点，x 向右、y 向下，长度单位为像素。
struct Board
{
    EnemyColor color = EnemyColor::UNKNOWN; // 符板颜色
    std::string source;                     // 观测分支
    cv::Point2d center;                     // 符板圆心
    cv::Size2d ellipse_axes;                // 椭圆两条完整轴长

    // 原图四个臂端点，YOLO 按 top/left/bottom/right，传统检测按环向顺序。
    std::array<cv::Point2d, 4> corners{};

    double radius         = 0.0;                 // 图像尺度估计，像素。
    double ellipse_angle  = 0.0;                 // 椭圆轴旋转角，度。
    double pvd            = 0.0;                 // 臂方向与臂间方向的峰谷亮度对比。
    double arc_coverage   = 0.0;                 // 精修保留的圆弧采样点数 / 180，范围 [0,1]。
    double fit_error      = 0.0;                 // 精修的归一化椭圆径向残差 RMS。
    Appearance appearance = Appearance::unknown; // 当前帧识别出的外观状态

    bool features_valid      = false; // 四个真实臂端点是否全部可用。
    double geometry_error_px = 0.0;   // 灯臂模型轮廓匹配 RMS，像素。
    double geometry_support  = 0.0;   // 灯臂模型点中得到实测轮廓支持的比例。
};

// 大符激活灯臂的后端无关二维观测；网络点序只在 YOLO 适配层解释。
struct LightArm
{
    EnemyColor color = EnemyColor::UNKNOWN;
    cv::Point2d r_hint;                     // 同一候选给出的 R 像素位置。
    bool r_hint_valid = false;              // R 点是否可信
    std::array<cv::Point2d, 4> arm_points;  // 灯臂上的四个提示点
    std::array<bool, 4> arm_points_valid{}; // 灯臂点是否可信
    std::vector<cv::Point> contour;         // 实测灯臂轮廓；提取失败时为空，不覆盖网络关键点。
};

// 供空间跟踪使用的符板观测，四端点在 PnP 时结合 R 重新排序。
struct RuneBullseye
{
    cv::Point2d center;
    std::array<cv::Point2d, 4> corners;
    bool active;
    double score;
};

// 单个 R 标候选；检测与跟踪共用原图像素坐标。
struct RuneIcon
{
    cv::Point2d center;
    // 传统检测为骨架匹配评分；YOLO 为产生该 R 点的目标分类分数，不是点置信度。
    double score     = 0.0;
    EnemyColor color = EnemyColor::UNKNOWN; // 无色 R 不推断所属阵营。
    bool observed    = true;                // 是否为本帧有效观测。
};

// 一帧后端无关的二维业务观测；像素坐标沿用原图，不包含设备、原图或帧时钟。
struct RuneObservation
{
    std::vector<RuneIcon> markers;
    std::vector<Board> boards;
    std::vector<LightArm> light_arms;
};

// 世界空间瞄准点与方向前馈，保留 RMCS 原接口。
struct AimPoint
{
    Eigen::Vector3d position = Eigen::Vector3d::Zero(); // 世界坐标，米。

    bool valid           = true;
    Eigen::Vector3d ff_v = Eigen::Vector3d::Zero(); // 方向角速度，rad/s。
    Eigen::Vector3d ff_a = Eigen::Vector3d::Zero(); // 方向角加速度，rad/s²。

    AimPoint() = default;
    AimPoint(double x, double y, double z, bool valid = true) : position(x, y, z), valid(valid) {}
    explicit AimPoint(const Eigen::Vector3d &point, bool valid = true) : position(point), valid(valid) {}
};

using AimPoints = std::vector<AimPoint>;

constexpr auto kRuneGlobalRadius          = 0.7;  // 机构中心到符板中心的距离，米。
constexpr auto kRuneBullseyeRadius        = 0.15; // 符板中心到十字端点的距离，米。
constexpr auto kRuneIconProminentDistance = 0.1;  // R 标相对符板平面的突出距离，米。

// 五个板位绕局部 +Z 法线等间隔转动；slot 范围为 [0,4]。
inline auto rune_board_point(int slot, double angle) -> Eigen::Vector3d
{
    const auto alpha = angle + slot * 2.0 * std::numbers::pi / 5.0;
    return {kRuneGlobalRadius * std::sin(alpha), -kRuneGlobalRadius * std::cos(alpha), 0.0};
}

// 零偏航时，局部右/下/背分别对应世界右/下/前；再绕世界 +Z 应用符面偏航。
inline auto rune_face_to_world(double face_yaw) -> Eigen::Matrix3d
{
    Eigen::Matrix3d zero;
    // clang-format off
    zero << 0,  0, 1,
           -1,  0, 0,
            0, -1, 0;
    // clang-format on
    return Eigen::AngleAxisd(face_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * zero;
}

// 符面局部坐标沿用 OpenCV 轴序：X 向右、Y 向下、Z 沿法线指向背面，单位米。
struct RunePagePoints
{
    inline static const Eigen::Vector3d kIcon{0.0, 0.0, -kRuneIconProminentDistance};
    inline static const Eigen::Vector3d kT{0.0, -kRuneGlobalRadius - kRuneBullseyeRadius, 0.0};
    inline static const Eigen::Vector3d kL{-kRuneBullseyeRadius, -kRuneGlobalRadius, 0.0};
    inline static const Eigen::Vector3d kB{0.0, -kRuneGlobalRadius + kRuneBullseyeRadius, 0.0};
    inline static const Eigen::Vector3d kR{+kRuneBullseyeRadius, -kRuneGlobalRadius, 0.0};

    inline static const std::array kPoints{kIcon, kT, kL, kB, kR};
};


} // namespace auto_buff
