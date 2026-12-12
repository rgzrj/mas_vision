#pragma once

#include <filesystem>
#include <string>

namespace YAML
{
class Node;
}

namespace rm_utils
{

enum class DisplayBackend { Sdl, Rerun };

struct DisplayConfig
{
    enum class ImageEncoding { Jpeg, Bgr };
    enum class HudEncoding { Png, Bgra };

    DisplayBackend backend = DisplayBackend::Sdl;

    // 以下选项仅 Rerun 使用。空录制路径表示不写文件。
    bool spawn = true;
    std::filesystem::path recording{};
    std::string address{};
    ImageEncoding image_encoding = ImageEncoding::Jpeg;
    HudEncoding hud_encoding     = HudEncoding::Png;

    // 相对录制路径基于定义该节点的文件。解析不创建目录或显示会话。
    [[nodiscard]] static DisplayConfig from_yaml(const YAML::Node &settings, const std::filesystem::path &path,
                                                 const std::filesystem::path &output = {});
};

} // namespace rm_utils
