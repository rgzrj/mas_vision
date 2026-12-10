#pragma once

#include "auto_buff/debug/buff_debug.hpp"
#include "auto_buff/buff_types.hpp"

namespace auto_buff
{

// 检测最终观测与原始分数；收取完成并通过帧验收后绘制。
class DetectDebug : public BuffDebugBase
{
public:
    explicit DetectDebug(bool enabled = false) : BuffDebugBase(enabled, "detect") {}
    void draw(const RuneObservation &detection, const cv::Mat &image);
    static void clear();
};
} // namespace auto_buff
