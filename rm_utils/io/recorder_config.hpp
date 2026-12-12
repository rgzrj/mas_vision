#pragma once

#include <filesystem>

namespace YAML
{
class Node;
}

namespace record
{

enum class Storage { Video, Images };

// 仅描述存储和编码。预览、运行时限及回放选择归应用管理。
struct RecorderConfig
{
    std::filesystem::path output_directory = "../output/record";
    double fps = 80.0; // 视频容器名义帧率，不替代原始时间戳。
    Storage storage = Storage::Video;
    int queue_size = 32;

    [[nodiscard]] static RecorderConfig from_yaml(const YAML::Node &settings, const std::filesystem::path &path);
    void validate() const;
};

} // namespace record
