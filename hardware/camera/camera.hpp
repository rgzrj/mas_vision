#pragma once

#include <opencv2/core/mat.hpp>
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <utility>

struct CameraFrame
{
    cv::Mat frame;
    std::chrono::steady_clock::time_point timestamp{}; // 估计曝光中点，主机 steady_clock。
    std::chrono::steady_clock::time_point t_recv{};    // 主机接收时刻。
};

namespace hardware
{
// 单生产者、单消费者；覆盖旧帧，图像发布后保持只读，关闭立即唤醒读者。
class LatestFrameSlot
{
public:
    /**
     * @brief 发布只读原图与时间戳，覆盖尚未取走的旧帧。
     * @note 空图或已关闭时丢弃；旧图在解锁后释放，避免延长临界区。
     */
    void publish(CameraFrame frame)
    {
        if (frame.frame.empty())
            return;
        {
            std::lock_guard lock(mutex_);
            if (closed_)
                return;
            std::swap(frame, latest_);
        }
        ready_.notify_one();
    }

    /**
     * @brief 取走最新帧，不保留历史积压。
     * @param timeout 最长等待时间；0ms 非阻塞，负值抛 invalid_argument。
     * @return 最新帧；超时无帧或已关闭时返回空帧。
     */
    CameraFrame read(std::chrono::milliseconds timeout)
    {
        if (timeout < std::chrono::milliseconds::zero())
            throw std::invalid_argument("Camera timeout must be nonnegative");
            
        std::unique_lock lock(mutex_);
        // 阻塞，直到：超时 / closed_ == true / latest_ 有有效帧。
        ready_.wait_for(lock, timeout, [&] { return closed_ || !latest_.frame.empty(); });
        return std::exchange(latest_, CameraFrame{});
    }

    /**
     * @brief 丢弃缓存并唤醒读者；关闭后拒绝后续发布。
     */
    void close()
    {
        CameraFrame dropped;
        {
            std::lock_guard lock(mutex_);
            closed_ = true;
            std::swap(dropped, latest_);
        }
        ready_.notify_all();
    }

    /**
     * @brief 清空缓存并开启新会话。
     * @pre 生产者已停止，上一轮消费者已退出。
     */
    void reset()
    {
        std::lock_guard lock(mutex_);
        latest_ = {};
        closed_ = false;
    }

private:
    std::mutex mutex_;
    std::condition_variable ready_; // 唤醒读者；发布新帧或关闭时通知。
    CameraFrame latest_;            // 最新帧；空帧表示无新帧。
    bool closed_ = false;           // 关闭标志；发布后拒绝新帧，读者立即返回空帧。
};

class Camera
{
public:
    virtual ~Camera() = default;

    /**
     * @brief 启动驱动及内部采集、重连任务。
     * @return 当前连接状态；首次连接失败仍可由内部任务继续重连。
     * @note open/close 由同一生命周期所有者串行调用。
     */
    virtual bool open() = 0;

    /**
     * @brief 唤醒取帧等待，停止并回收内部任务，释放设备句柄。
     * @note 底层 SDK 或 ioctl 的阻塞时限仍取决于设备与驱动。
     */
    virtual void close() = 0;

    virtual bool connected() const = 0;

    /**
     * @brief 单消费者取走最新帧，返回图像持有像素所有权引用。
     * @param timeout 最长取帧等待时间；0ms 非阻塞，负值非法。
     * @return 最新帧；无新帧、超时或关闭时返回空帧。
     */
    virtual CameraFrame read(std::chrono::milliseconds timeout) = 0;

    /**
     * @brief 读取一次相机 YAML，构造选定后端，不打开设备。
     * @param config_path 相机 YAML，camera.backend 为 hik 或 usb；缺省兼容海康旧快照。
     * @return 相机独占所有权；非法配置或构造失败时抛异常。
     * @note 仅解析启用后端的专属配置。
     */
    static std::unique_ptr<Camera> create(const std::filesystem::path &config_path);
};
} // namespace hardware
