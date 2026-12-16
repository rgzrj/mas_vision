#pragma once

#include <filesystem>

namespace YAML
{
class Node;
}

namespace record
{

// Video 写入 raw.avi，Images 在 images 目录按帧序号写入 PNG。两种模式均生成 frames.csv。
enum class Storage
{
    Video,
    Images
};

// 仅描述存储和编码。预览、运行时限及回放选择归应用管理。
struct RecorderConfig
{
    std::filesystem::path output_directory = "../output/record"; // 会话根目录，每次录制在其下新建子目录。
    double fps                             = 80.0;               // 视频容器名义帧率，不替代原始时间戳。
    Storage storage                        = Storage::Video;
    int queue_size                         = 32; // 待写队列容量，单位为帧，不含后台线程正在写入的帧。

    /**
     * @brief 读取并校验录制参数，不创建会话目录。
     * @param settings YAML 的 recording 节点，缺失的字段沿用成员默认值。
     * @param path 配置文件路径，默认和显式指定的相对输出目录均以其所在目录为基准。
     * @return 输出目录已解析为绝对路径的录制配置。
     * @throws std::runtime_error 字段类型、存储模式或参数范围无效。
     */
    [[nodiscard]] static RecorderConfig from_yaml(const YAML::Node &settings, const std::filesystem::path &path);

    /**
     * @brief 检查录制参数，不访问文件系统或检查目录权限。
     * @throws std::invalid_argument 输出目录为空、帧率不是有限正数或队列容量非正。
     */
    void validate() const;
};

} // namespace record
