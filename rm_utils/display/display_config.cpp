#include "display_config.hpp"
#include "rm_utils/config/yaml_field.hpp"

namespace rm_utils
{

DisplayConfig DisplayConfig::from_yaml(const YAML::Node &settings, const std::filesystem::path &path,
                                       const std::filesystem::path &output)
{
    DisplayConfig config;
    const auto field = [&](const char *key, const auto &fallback)
    {
        return yaml_field(settings, key, fallback, path, "display");
    };

    const auto backend = field("backend", std::string{});
    if (!settings.IsDefined() || !settings["backend"] || backend == "sdl")
        return config;
    if (backend != "rerun")
        throw std::runtime_error(path.string() + ": display.backend must be sdl or rerun");

    config.backend = DisplayBackend::Rerun;
    config.spawn   = field("spawn", config.spawn);
    config.address = field("address", config.address);

    const auto image = field("image_encoding", std::string{});
    if (image == "bgr")
        config.image_encoding = ImageEncoding::Bgr;
    else if (settings["image_encoding"] && image != "jpeg")
        throw std::runtime_error(path.string() + ": display.image_encoding must be jpeg or bgr");

    const auto hud = field("hud_encoding", std::string{});
    if (hud == "bgra")
        config.hud_encoding = HudEncoding::Bgra;
    else if (settings["hud_encoding"] && hud != "png")
        throw std::runtime_error(path.string() + ": display.hud_encoding must be png or bgra");

    const auto file = field("recording", std::string{});
    if (!file.empty())
        config.recording = path.parent_path() / file;
    else if (!output.empty())
        config.recording = output / "debug.rrd";

    if (!config.recording.empty())
        config.recording = std::filesystem::absolute(config.recording).lexically_normal();
    return config;
}

} // namespace rm_utils
