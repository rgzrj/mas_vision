#pragma once

#include "hardware/camera/camera.hpp"

#include <opencv2/videoio.hpp>
#include <atomic>
#include <thread>
#include <vector>

namespace YAML
{
class Node;
}

namespace hardware
{
class UsbCamera final : public Camera
{
public:
    /**
     * @brief 从内存配置构造 USB 驱动；校验 usbcamera 参数，不打开设备。
     * @param config 已加载的相机 YAML；时间补偿使用微秒和毫秒字段。
     */
    explicit UsbCamera(const YAML::Node &config);

    ~UsbCamera() override;

    // 生命周期与读取契约继承 Camera；后台采集独占 VideoCapture 句柄。
    bool open() override;
    void close() override;

    bool connected() const override
    {
        return connected_.load();
    }

    CameraFrame read(std::chrono::milliseconds timeout) override
    {
        return frames_.read(timeout);
    }

private:
    /**
     * @brief 打开 V4L2 设备并应用控制参数；失败时记录上下文，等待下一轮重连。
     */
    bool connect();

    /**
     * @brief 采集最新帧并补偿时间戳；断连后退避重试，响应停止请求。
     */
    void capture(std::stop_token stop);

    std::string device_path_;
    int width_, height_, fps_, auto_exposure_, exposure_, gain_, auto_wb_;
    std::chrono::steady_clock::duration timestamp_offset_{}; // 半曝光时间与搬运延迟之和。
    LatestFrameSlot frames_;
    std::atomic<bool> connected_{false};
    std::vector<cv::VideoCapture> streams_{1}; // 句柄只在 open 启动前及采集线程内访问。
    std::jthread worker_;
};
} // namespace hardware
