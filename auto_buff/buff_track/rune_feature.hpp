#pragma once

#include <opencv2/core/types.hpp>

#include <vector>

namespace auto_buff
{

// 单个带编号的二维图像特征点（R 标或 5 个固定板位之一）。
struct RuneFeature
{
    int feature_id;    // 特征槽位编号：0 为 R 标，1～5 为五个符板中心（不是检测数组下标）。
    cv::Point2d point; // 原图像素坐标。
};

// 单帧 EKF 预测投影与实测图像点的数据关联结果。
struct RuneAssociation
{
    std::vector<RuneFeature> matched;   // 本帧通过马氏距离门限并完成校正的实测像素点。
    std::vector<RuneFeature> predicted; // 本帧校正前各可见特征在原图上的预测投影点。
};

} // namespace auto_buff
