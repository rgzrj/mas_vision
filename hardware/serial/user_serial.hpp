#ifndef _USER_SERIAL_H_
#define _USER_SERIAL_H_

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "serial.h"
#include "serial_types.hpp"
#include "pose_pool.hpp"

class UserSerial
{
  public:
    // 独占设备会话；收发任务退出后才能销毁。
    explicit UserSerial(const std::string &config_path = "config/serial_config.yaml");
    UserSerial(const UserSerial &)            = delete;
    UserSerial &operator=(const UserSerial &) = delete;
    UserSerial(UserSerial &&)                 = delete;
    UserSerial &operator=(UserSerial &&)      = delete;

    ~UserSerial();

    /*
     * @brief 关闭串口
     * @note 与收发串行调用；重复关闭无操作，清理失败记录日志，不传播异常。
     */
    void closeSerial() noexcept;
    /*
     * @brief 检查串口是否连接
     * @return true 已连接 false 未连接
     */
    bool isConnectedStatus() const { return isConnected; }
    /*
     * @brief 发送调度层给出的数据包；未连接时跳过，不在发送路径重连。
     */
    void sendPacketToSerial(SendPacket packet);
    /*
     * @brief 接收串口数据并写姿态池；仅由同一个收发任务调用。
     */
    void receiveSerial(hardware::PosePool &poses);
    /**
     * @brief 读取模式与会话版本的一致快照。
     * @return VisionState 当前模式及其 epoch。
     */
    VisionState getVisionState() const
    {
        std::lock_guard lock(state_mutex_);
        return state_;
    }
    std::chrono::milliseconds dataTimeout() const noexcept { return std::chrono::milliseconds(data_timeout_ms_); }

    /**
     * @brief 获取裁判系统数据
     * @return RefereePacket 裁判系统数据
     */
    RefereePacket getRefereeData() const
    {
        std::lock_guard<std::mutex> lock(referee_mutex_);
        return referee_data_;
    }

  private:
    // 接收路径统一触发断连和重连；退避期间直接返回。
    void reconnect(hardware::PosePool &poses);
    // 串口对象
    std::shared_ptr<serial::Serial>       serial_port;
    std::atomic<bool>                     isConnected{false};
    std::chrono::steady_clock::time_point last_reconnect_time_;

    // 接收模式及其版本；每次切换和重连都使旧帧失效。
    VisionState state_;
    mutable std::mutex state_mutex_;

    // 配置参数
    std::string           port_{"/dev/mascdc"};
    uint32_t              baudrate_{115200};
    int                   timeout_{2};
    serial::bytesize_t    bytesize_{serial::eightbits};
    serial::parity_t      parity_{serial::parity_none};
    serial::stopbits_t    stopbits_{serial::stopbits_one};
    serial::flowcontrol_t flowcontrol_{serial::flowcontrol_none};
    bool                  debug_{false};
    int                   data_timeout_ms_{100};

    // 接收缓冲区
    std::vector<uint8_t> recv_buffer_;
    std::vector<uint8_t> temp_read_buf_;
    RefereePacket referee_data_{}; // 接收到的裁判系统数据
    mutable std::mutex     referee_mutex_;

    // 会话状态只由串口收发任务修改；TX 失败由下一次接收统一收尾。
    bool session_active_ = false;
    void disconnect(hardware::PosePool &poses);
};

#endif
