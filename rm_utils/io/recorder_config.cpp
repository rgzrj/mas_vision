#include "recorder_config.hpp"
#include "media_reader.hpp"
#include "rm_utils/config/yaml_field.hpp"

#include <cmath>

namespace record
{

void RecorderConfig::validate() const
{
    if (output_directory.empty())
        throw std::invalid_argument("recording.output_dir must not be empty");
    if (!std::isfinite(fps) || fps <= 0)
        throw std::invalid_argument("recording.fps must be finite and positive");
    if (queue_size <= 0)
        throw std::invalid_argument("recording.queue_size must be positive");
}

RecorderConfig RecorderConfig::from_yaml(const YAML::Node &settings, const std::filesystem::path &path)
{
    RecorderConfig config;
    using rm_utils::yaml_field;
    config.fps        = yaml_field<double>(settings, "fps", path, "recording").value_or(config.fps);
    config.queue_size = yaml_field<int>(settings, "queue_size", path, "recording").value_or(config.queue_size);
    if (const auto directory = yaml_field<std::string>(settings, "output_dir", path, "recording"))
        config.output_directory = tool::from_utf8(*directory);

    const auto storage = yaml_field<std::string>(settings, "storage", path, "recording");
    if (storage == "images")
        config.storage = Storage::Images;
    else if (storage && storage != "video")
        throw std::runtime_error(path.string() + ": recording.storage must be video or images");

    try
    {
        config.validate();
    }
    catch (const std::invalid_argument &error)
    {
        throw std::runtime_error(path.string() + ": " + error.what());
    }
    config.output_directory =
        std::filesystem::absolute(path.parent_path() / config.output_directory).lexically_normal();
    return config;
}

} // namespace record
