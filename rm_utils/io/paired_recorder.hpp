#pragma once

#include "rm_utils/io/media_recorder.hpp"
#include "rm_utils/io/paired_frame.hpp"
#include "rm_utils/io/recorder_config.hpp"

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>

namespace record
{

/**
 * @brief 按提交顺序保存图像及对应的 frames.csv 记录。
 * @note 采集线程串行调用 push、check 和 close，后台线程独占编码与元数据写入。
 */
class PairedRecorder
{
public:
    /**
     * @brief 校验配置后创建会话目录、写入 CSV 表头并启动写入线程。
     * @param config 构造期间读取。直接传入的相对输出目录以进程工作目录为基准。
     * @throws std::invalid_argument 配置校验失败，此时尚未创建会话目录。
     */
    explicit PairedRecorder(const RecorderConfig &config);

    // 析构时尝试关闭但不传播异常。需要确认录制成功时必须显式调用 close()。
    ~PairedRecorder();

    /**
     * @brief 复制图像和元数据并入队，成功返回仅表示已接收。
     * @param frame 调用期间像素须保持只读。返回后可复用原图，写入序号按入队顺序分配。
     * @throws std::runtime_error 已关闭或队列满。满队时拒收当前帧并记录错误，后台继续处理已接收帧。
     * @note 已记录的写入异常会在再次提交时重新抛出。
     */
    void push(const tool::RecordedFrame &frame);

    // 重新抛出已记录的队列或写入错误，不等待后台写完。
    void check();

    /**
     * @brief 停止接收并等待后台线程退出，关闭文件后写入录制摘要。
     * @note 正常关闭会写完已接收帧。若写入线程异常退出，队列中可能仍有未写入帧。
     *       首次关闭会报告录制或收尾错误。线程回收后重复调用直接返回。
     */
    void close();

    // 本次会话的实际目录。引用在录制器销毁前有效，关闭后仍可读取。
    [[nodiscard]] const std::filesystem::path &directory() const
    {
        return output_.directory();
    }

private:
    void write_loop();

    tool::MediaRecorder output_;
    bool images_;
    std::size_t capacity_; // 只统计等待写入的帧，后台取走后即释放队列名额。
    std::ofstream metadata_;

    std::deque<tool::RecordedFrame> queue_;
    std::mutex mutex_;
    std::condition_variable ready_;
    bool stopping_ = false;
    std::exception_ptr error_; // 保存满队或写入异常，供采集线程检查。

    // received_ 包含触发满队的输入，accepted_ 统计入队帧，written_ 统计已写入图像和元数据的帧。
    std::int64_t accepted_ = 0, written_ = 0;
    std::int64_t received_ = 0, first_input_ns_ = 0, last_input_ns_ = 0;
    std::int64_t first_written_ns_ = 0, last_written_ns_ = 0;
    std::size_t peak_queue_ = 0;
    double image_write_ms_ = 0, max_image_write_ms_ = 0, metadata_write_ms_ = 0;

    std::thread writer_;
};

} // namespace record
