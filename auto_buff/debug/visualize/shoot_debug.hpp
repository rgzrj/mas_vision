#pragma once

#include "auto_buff/debug/buff_debug.hpp"
#include "auto_buff/buff_shoot/rune_shooter.hpp"

namespace auto_buff
{
struct TrackResult;

// BuffDebug 持有本对象，使用本帧火控结果绘制。
class ShootDebug : public BuffDebugBase
{
public:
    explicit ShootDebug(bool enabled = false) : BuffDebugBase(enabled, "shoot") {}
    void draw(const TrackResult &track, const std::optional<RuneShooter::Aimed> &aimed, const cv::Mat &image);
    static void clear();
};
} // namespace auto_buff
