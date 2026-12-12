#include "display_config.hpp"
#include "rm_utils/config/yaml_field.hpp"

namespace rm_utils
{

DisplayConfig DisplayConfig::from_yaml(const YAML::Node &settings, const std::filesystem::path &path,
                                       const std::filesystem::path &output)
{
    DisplayConfig config;
    const auto text = [&](const char *key) { return yaml_field<std::string>(settings, key, path, "display"); };

    const auto backend = text("backend");
    if (!backend || backend == "sdl")
        return config;
    if (backend != "rerun")
        throw std::runtime_error(path.string() + ": display.backend must be sdl or rerun");

    config.backend = DisplayBackend::Rerun;
    config.spawn   = yaml_field<bool>(settings, "spawn", path, "display").value_or(config.spawn);
    config.address = text("address").value_or(config.address);

    const auto image = text("image_encoding");
    if (image == "bgr")
        config.image_encoding = ImageEncoding::Bgr;
    else if (image && image != "jpeg")
        throw std::runtime_error(path.string() + ": display.image_encoding must be jpeg or bgr");

    const auto hud = text("hud_encoding");
    if (hud == "bgra")
        config.hud_encoding = HudEncoding::Bgra;
    else if (hud && hud != "png")
        throw std::runtime_error(path.string() + ": display.hud_encoding must be png or bgra");

    const auto file = text("recording");
    if (file && !file->empty())
        config.recording = path.parent_path() / *file;
    else if (!output.empty())
        config.recording = output / "debug.rrd";

    if (!config.recording.empty())
        config.recording = std::filesystem::absolute(config.recording).lexically_normal();
    return config;
}

} // namespace rm_utils
