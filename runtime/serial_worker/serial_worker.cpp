#include "serial_worker.hpp"
#include "runtime/command/vision_command.hpp"
#include "mas_log.hpp"
#include "hardware/serial/user_serial.hpp"

#include <thread>
#include <algorithm>

namespace runtime
{
void serial_worker_func(UserSerial &serial, hardware::PosePool &poses, VisionCommand &commands)
{
    MAS_LOG_INFO("Serial processing thread started");

    using Clock                      = std::chrono::steady_clock;
    const auto send_interval         = std::chrono::milliseconds(4); // 目标发送周期，使用主机单调时钟。
    auto       next_send_time        = Clock::now() + send_interval; // 下一个发送栅格，不按实际唤醒时刻重置。
    bool       last_quaternion_valid = false;                        // 上轮姿态有效性，仅用于记录状态变化。

    while (!g_shutdown)
    {
        // 先接收并同步模式版本，避免重连后发送旧指令。
        serial.receiveSerial(poses);
        // 判断模式版本是否更新
        commands.update(serial.getVisionState());

        const bool quaternion_valid = serial.isConnectedStatus() && poses.alive();
        if (quaternion_valid != last_quaternion_valid)
        {
            const auto latest = poses.latest();
            MAS_LOG_WARN("Quaternion stream {} (age={} ms)", quaternion_valid ? "recovered" : "lost",
                         latest ? std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - latest->timestamp).count() : -1);
            last_quaternion_valid = quaternion_valid;
        }

        const auto current_time = Clock::now();
        // 沿 4ms 栅格推进，跳过阻塞期间错过的周期，不突发补发旧控制包。
        if (current_time >= next_send_time)
        {
            serial.sendPacketToSerial(commands.packet(current_time, serial.isConnectedStatus() && poses.alive(current_time)));
            const auto sent_at = Clock::now();
            // 计算下一个发送栅格，保证间隔为 send_interval 的整数倍，避免突发发送。
            next_send_time += send_interval * ((sent_at - next_send_time) / send_interval + 1);
        }
        // 最多等待 1ms 继续收包，临近发送截止时提前醒来。
        std::this_thread::sleep_until(std::min(next_send_time, Clock::now() + std::chrono::milliseconds(1)));
    }

    serial.closeSerial();
    MAS_LOG_INFO("Serial processing thread exited");
}
} // namespace runtime
