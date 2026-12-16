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

// 一次显示会话只选择一个后端。直接构造时使用成员默认值。
struct DisplayConfig
{
    enum class ImageEncoding { Jpeg, Bgr };
    enum class HudEncoding { Png, Bgra };

    DisplayBackend backend = DisplayBackend::Sdl;

    // 以下选项仅对 Rerun 生效。可同时连接 Viewer 并写入 RRD。
    bool spawn = true;                 // 未指定 address 时，是否启动本地 Viewer。
    std::filesystem::path recording{}; // 解析后的 RRD 文件路径，空路径表示不写文件。
    std::string address{};             // 非空时连接指定地址，跳过本地 Viewer 启动。

    ImageEncoding image_encoding = ImageEncoding::Jpeg;
    HudEncoding hud_encoding     = HudEncoding::Png;

    /**
     * @brief 解析显示配置，不创建目录或启动后端。
     * @param settings YAML 的 display 节点。缺少后端时使用 SDL，SDL 忽略 Rerun 专属字段。
     * @param path 提供该节点的 YAML 文件，相对 recording 路径以其所在目录为基准。
     * @param output Rerun 未指定 recording 时，若此目录非空则写入其中的 debug.rrd。
     * @return 独立的配置值，不借用 YAML 节点。
     * @throws std::runtime_error 后端名称、启用的编码选项或字段类型无效。
     */
    [[nodiscard]] static DisplayConfig from_yaml(const YAML::Node &settings, const std::filesystem::path &path,
                                                 const std::filesystem::path &output = {});
};

} // namespace rm_utils
