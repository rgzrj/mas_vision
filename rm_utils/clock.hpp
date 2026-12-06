#pragma once
#include <chrono>

namespace rm_utils
{

using Clock     = std::chrono::steady_clock;
using TimePoint = Clock::time_point;
using Duration  = TimePoint::duration;
using Timestamp = TimePoint;

inline double elapsed_ms(Timestamp begin, Timestamp end)
{
    return std::chrono::duration<double, std::milli>(end - begin).count();
}

} // namespace rm_utils
