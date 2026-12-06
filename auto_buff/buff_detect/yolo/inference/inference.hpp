#pragma once

#include "auto_buff/buff_types.hpp"

#include <opencv2/core/mat.hpp>
#include <array>
#include <chrono>
#include <filesystem>
#include <memory>
#include <span>

namespace YAML
{
class Node;
}

namespace auto_buff
{
// YOLO 内部推理资源；CPU 单槽同步，GPU 双槽异步，单线程提交和收取。
class Inference
{
public:
    struct Slot
    {
        cv::Mat image;
        EnemyColor color = EnemyColor::RED;
        RuneMode mode    = RuneMode::unknown;
        double seconds   = 0.0;
        double scale     = 1.0;
        cv::Point pad;

        std::span<const float> output; // front 返回后有效，pop 或销毁后不可再访问。

        bool profiling    = false;
        double prepare_ms = 0.0;
        std::chrono::steady_clock::time_point submitted;
    };

    // settings 为已读入的 yolo 节点；资源相对路径以 resource_dir 为基准。
    Inference(const YAML::Node &settings, const std::filesystem::path &resource_dir);
    ~Inference();
    Inference(const Inference &)            = delete;
    Inference &operator=(const Inference &) = delete;

    // 满槽拒收；成功接收后，图像像素须保持只读直至 pop。
    bool submit(const cv::Mat &image, double seconds, RuneMode mode, EnemyColor color);
    const Slot *front(); // 只读队首；未完成返回空，等待超过 5 秒或设备失败则抛异常并停用。
    void pop();          // front 返回非空且后处理结束后调用。

private:
    using Clock = std::chrono::steady_clock;

    // 由构建时选中的后端实现；厂商资源不进入公共头文件。
    struct Runtime;
    float *input(std::size_t index);
    void start(std::size_t index);
    bool ready(std::size_t index);
    std::span<const float> output(std::size_t index);
    void prepare(Slot &frame, const cv::Mat &image, float *data);

    std::unique_ptr<Runtime> runtime_;
    std::array<Slot, 2> slots_;

    std::size_t capacity_ = 1;
    std::size_t head_     = 0;
    std::size_t pending_  = 0;

    bool failed_ = false; // 设备异常或请求超时后，禁止复用在途资源。

    bool tracy_debug_   = false;
    bool reuse_buffers_ = false;

    int input_width_          = 0;
    int input_height_         = 0;
    std::size_t input_count_  = 0;
    std::size_t output_count_ = 0;

    cv::Mat input_, floating_;
};
} // namespace auto_buff
