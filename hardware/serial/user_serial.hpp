#ifndef _USER_SERIAL_H_
#define _USER_SERIAL_H_

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "SPSCQueue.h"
#include "serial.h"
#include "serial_types.hpp"
#include "pose_history.hpp"

class UserSerial
{
  public:
    // 禁用拷贝构造函数和赋值运算符, 确保单例模式
    UserSerial(const UserSerial &)            = delete;
    UserSerial &operator=(const UserSerial &) = delete;

    static UserSerial &getInstance(const std::string &config_path = "config/serial_config.yaml")
    {
        static UserSerial instance(config_path);
        return instance;
    }

    ~UserSerial();

    /*
     * @brief 关闭串口
     */
    void closeSerial();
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
     * @brief 接收串口数据，serial线程调用
     */
    void receiveSerial();
    /*
     * @brief 重新连接串口
     */
    void reconnect();
    struct PoseSnapshot
    {
        std::optional<QuaternionWithTimestamp> sample;
        VisionState state;
        std::chrono::steady_clock::time_point valid_from{};
        bool valid = false; // 取快照时检查连接和接收年龄。
    };
    PoseSnapshot latestPose() const;

    /**
     * @brief 检查四元数数据是否有效（未超时）
     * @return true 数据有效，false 数据超时或无效
     */
    bool isQuaternionValid() const;

    /** 返回最近一次合法四元数的主机接收年龄，未收到时返回 -1。 */
    int64_t quaternionAgeMs() const;

    /**
     * @brief 获取当前模式
     * @return VisionMode 模式
     */
    VisionMode getVisionMode() const
    {
        return getVisionState().mode;
    }
    VisionState getVisionState() const
    {
        std::lock_guard lock(state_mutex_);
        return state_;
    }
    // 以下接口仅供一个姿态消费者调用；history 由调用方独占，串口不保存其引用。
    void pollPose(hardware::PoseHistory &history);
    std::optional<Eigen::Quaterniond> poseAt(hardware::PoseHistory &history, std::chrono::steady_clock::time_point t);
    // 录制、标定等同步入口最多等待后点 5ms；视觉主环使用非阻塞 poseAt。
    std::optional<Eigen::Quaterniond> awaitPose(hardware::PoseHistory &history,
                                                std::chrono::steady_clock::time_point t);

    bool hasReceivedData() const
    {
        return latestPose().sample.has_value();
    }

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
    UserSerial(const std::string &config_path = "config/serial_config.yaml");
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

    // 数据队列
    rigtorp::SPSCQueue<QuaternionWithTimestamp> data_queue_{5000};
    // 最新样本和重连边界与 state_ 共用 state_mutex_，不包含消费者的历史。
    std::optional<QuaternionWithTimestamp> latest_pose_;
    std::chrono::steady_clock::time_point pose_cutoff_{};
};

#endif
