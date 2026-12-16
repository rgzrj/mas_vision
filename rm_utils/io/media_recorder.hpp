#pragma once

#include "rm_utils/io/media_reader.hpp"

#include <opencv2/videoio.hpp>
#include <cstdint>
#include <filesystem>
#include <fstream>

namespace tool
{
// 创建带时间戳的独立输出目录；同一秒重复启动时追加序号。
std::filesystem::path create_session_directory(const std::filesystem::path &root);

// 同步媒体写入器：维护会话目录，按需输出原图、叠图及媒体时间表。
class MediaRecorder
{
public:
    enum class Format{ Auto, Avi };

    struct Options
    {
        bool save_raw        = false;
        bool save_annotated  = false;
        Format format        = Format::Auto; // 优先 MP4，编码器不可用时回退到 AVI/MJPEG。
        bool save_timestamps = true;         // 成对录制已有 frames.csv，可关闭单独的时间表。
    };

    /**
     * @brief 创建独立会话目录，视频编码器在首帧到来时打开。
     * @param directory 输出根目录。
     * @param fps 名义帧率，单位为帧/秒。零表示保存 PNG，正值表示写视频。
     * @param options 指定原图、叠图、视频格式和时间表的输出策略。
     * @throws std::invalid_argument 帧率为负数或非有限值。
     */
    MediaRecorder(const std::filesystem::path &directory, double fps, Options options);

    /**
     * @brief 按输入顺序写入完整尺寸图像和可选时间表；不裁剪或缩放。
     */
    void write(const Frame &frame, const cv::Mat &annotated);

    // 释放编码器并刷新时间表；刷新失败抛 std::runtime_error，成功后可读取最终输出路径及帧数。
    void close();

    [[nodiscard]] const std::filesystem::path &directory() const
    {
        return directory_;
    }

    [[nodiscard]] std::int64_t frames() const
    {
        return frames_;
    }

    [[nodiscard]] const std::filesystem::path &raw_path() const
    {
        return raw_path_;
    }

    [[nodiscard]] const std::filesystem::path &annotated_path() const
    {
        return annotated_path_;
    }

private:
    void open_video(cv::VideoWriter &writer, std::filesystem::path &output, const char *stem);

    std::filesystem::path directory_;
    std::filesystem::path raw_path_, annotated_path_;
    cv::VideoWriter raw_writer_, annotated_writer_;
    cv::Size size_;
    double fps_;
    Options options_;
    std::int64_t frames_ = 0;
    std::ofstream timestamps_;
};
} // namespace tool
