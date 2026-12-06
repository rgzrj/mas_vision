#include "inference.hpp"

#include "../timing.hpp"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cassert>
#include <stdexcept>

namespace auto_buff
{
bool Inference::submit(const cv::Mat &image, double seconds, RuneMode mode, EnemyColor color)
{
    if (failed_) throw std::runtime_error("YOLO inference is unavailable after a request failure");

    if (pending_ == capacity_) return false;

    const auto index = (head_ + pending_) % capacity_;
    auto      &frame = slots_[index];
    float     *data  = nullptr;
    try
    {
        data = input(index);
    }
    catch (...)
    {
        failed_ = true;
        throw;
    }
    prepare(frame, image, data);
    frame.seconds = seconds;
    frame.mode    = mode;
    frame.color   = color;

    try
    {
        ZoneNamedN(zone, "YOLO inference", frame.profiling);
        start(index);
    }
    catch (...)
    {
        failed_ = true;
        throw;
    }

    ++pending_;
    return true;
}

const Inference::Slot *Inference::front()
{
    if (failed_) throw std::runtime_error("YOLO inference is unavailable after a request failure");

    if (!pending_) return nullptr;

    auto &frame = slots_[head_];
    try
    {
        if (!ready(head_))
        {
            // 单帧执行的故障阈值，独立于控制链路的图像有效期。
            if (Clock::now() - frame.submitted >= std::chrono::seconds(5))
                throw std::runtime_error("YOLO inference request timed out after 5 seconds");
            return nullptr;
        }

        frame.output = output(head_);
    }
    catch (...)
    {
        failed_ = true;
        throw;
    }
    return &frame;
}

void Inference::pop()
{
    assert(pending_ > 0 && !slots_[head_].output.empty());

    auto &frame  = slots_[head_];
    frame.output = {};
    frame.image.release();

    head_ = (head_ + 1) % capacity_;
    --pending_;
}

void Inference::prepare(Slot &frame, const cv::Mat &image, float *data)
{
    if (image.empty() || image.type() != CV_8UC3) throw std::runtime_error("YOLO needs a BGR image");

    frame.image      = image;
    frame.profiling  = tracy_debug_ && tracy::IsProfilerStarted();
    frame.prepare_ms = 0.0;

    TracyCZoneN(zone, "YOLO preprocess", frame.profiling);
    TimedZone timer(frame.prepare_ms, zone, frame.profiling);

    // 居中 letterbox，保存还原坐标所需的缩放和填充量。
    frame.scale = std::min(double(input_width_) / image.cols, double(input_height_) / image.rows);
    const cv::Size size(cvRound(image.cols * frame.scale), cvRound(image.rows * frame.scale));
    frame.pad = {(input_width_ - size.width) / 2, (input_height_ - size.height) / 2};

    if (!reuse_buffers_)
    {
        input_.release();
        floating_.release();
    }
    input_.create(input_height_, input_width_, CV_8UC3);
    input_.setTo(cv::Scalar(114, 114, 114));
    cv::resize(image, input_(cv::Rect(frame.pad, size)), size);
    input_.convertTo(floating_, CV_32F, 1.0 / 255.0);

    // 按反向平面写入 B/G/R，得到 RGB/NCHW；每个请求独占输入张量。
    const auto             plane = input_width_ * input_height_;
    std::array<cv::Mat, 3> channels{cv::Mat(input_height_, input_width_, CV_32F, data + 2 * plane),
                                    cv::Mat(input_height_, input_width_, CV_32F, data + plane),
                                    cv::Mat(input_height_, input_width_, CV_32F, data)};
    cv::split(floating_, channels.data());

    timer.finish();
    frame.submitted = Clock::now();
}

} // namespace auto_buff
