#pragma once

#include <opencv2/core/types.hpp>

#include <array>
#include <string>
#include <vector>

namespace auto_buff
{

// 敌方颜色枚举：UNKNOWN 表示观测自身未分辨出红蓝；目标筛选只使用 RED 或 BLUE。
enum class EnemyColor
{
    UNKNOWN,
    RED,
    BLUE
};

// 能量机关运行模式：小符恒速转动，大符正弦变速转动。
enum class RuneMode
{
    unknown,
    small,
    big
};

// 单块符板在当前帧的外观类别。
enum class Appearance
{
    unknown,      // 无法判定。
    full_mark,    // 待击打的完整十字靶板。
    single_ring,  // 小符击打后亮起的单环靶心。
    big_activated // 大符已激活灯臂反解出的靶心。
};

// 传统检测与 YOLO 共用的二维符板观测（原图像素坐标：左上角为原点，x 向右、y 向下，单位 px）。
struct Board
{
    EnemyColor color = EnemyColor::UNKNOWN; // 符板颜色。
    std::string source;                     // 产出该观测的检测分支标识。
    cv::Point2d center;                     // 符板靶心原图像素坐标。

    // 靶板四个十字臂端点的原图像素坐标（YOLO 按上/左/下/右，传统检测按环向排列）。
    std::array<cv::Point2d, 4> corners{};

    double radius         = 0.0;                 // 靶板在图像中的像素半径估计，单位 px。
    double pvd            = 0.0;                 // 十字臂方向与臂间方向的峰谷亮度对比度。
    Appearance appearance = Appearance::unknown; // 当前帧识别出的外观状态。

    bool features_valid      = false; // 四个真实臂端点是否全部落在图像内且有效（PnP 种子必要条件）。
    double geometry_error_px = 0.0;   // 大符灯臂三维模型投影与实测轮廓的均方根距离误差，单位 px。
    double geometry_support  = 0.0;   // 灯臂模型采样点中落在实测轮廓门限内的比例，范围 [0, 1]。
};

// 大符已激活灯臂的二维观测（网络原始关键点下标已在 YOLO 适配层转换完毕）。
struct LightArm
{
    EnemyColor color = EnemyColor::UNKNOWN; // 灯臂颜色。
    cv::Point2d r_hint;                     // 同一网络候选框给出的 R 标提示像素坐标。
    bool r_hint_valid = false;              // R 标提示点是否可信。
    std::array<cv::Point2d, 4> arm_points;  // 灯臂上的四个提示关键点（原图像素坐标）。
    std::array<bool, 4> arm_points_valid{}; // 四个灯臂提示点各自是否有效。
    std::vector<cv::Point> contour;         // 局部二值化提取的实测灯臂外轮廓（失败时为空，不覆盖提示点）。
};

// 送入位姿求解与 EKF 关联的符板候选（四端点在 PnP 阶段会结合 R 标重新排成固定物理顺序）。
struct RuneBullseye
{
    cv::Point2d center;                 // 靶心原图像素坐标。
    std::array<cv::Point2d, 4> corners; // 四个十字臂端点原图像素坐标。
    bool active;                        // true 表示已激活（圆环/已点亮灯臂），false 表示待击打靶板。
    double score;                       // 传统检测存放 PVD 评分；跟踪层不按此值加权。
};

// 单个 R 标二维候选（检测与跟踪统一使用原图像素坐标）。
struct RuneIcon
{
    cv::Point2d center;                     // R 标中心原图像素坐标。
    double score     = 0.0;                 // 传统检测为骨架拓扑评分；YOLO 为候选框分类置信度。
    EnemyColor color = EnemyColor::UNKNOWN; // R 标颜色；无色 R（UNKNOWN）不单独决定敌方阵营。
    bool observed    = true;                // 是否为本帧真实检出的有效观测。
};

// 单帧后端无关的纯二维检测结果（不含原图、相机外参或曝光时间戳）。
// 颜色已由检测层按当前 mode 过滤，跟踪层直接消费这些几何实体。
struct RuneObservation
{
    std::vector<RuneIcon> markers;
    std::vector<Board> boards;
    std::vector<LightArm> light_arms;
};

} // namespace auto_buff
