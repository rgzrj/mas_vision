#include "rm_utils/io/paired_recorder.hpp"
#include "tests/common/test.hpp"

#include <yaml-cpp/yaml.h>
#include <limits>
#include <type_traits>

// 防止恢复可互换原图、叠图开关的位置参数。
static_assert(!std::is_constructible_v<tool::MediaRecorder, std::filesystem::path, double, bool, bool>);

int main()
{
    return tests::run(
        "recorder_config_test",
        []
        {
            using tests::require;
            tests::TemporaryDirectory temporary;
            const auto path  = temporary.path / "config/record.yaml";
            const auto parse = [&](const std::string &yaml)
            { return record::RecorderConfig::from_yaml(YAML::Load(yaml), path); };
            const auto defaults = parse("{}");
            require(defaults.fps == 80 && defaults.queue_size == 32 && defaults.storage == record::Storage::Video &&
                        defaults.output_directory == temporary.path / "output/record",
                    "Wrong recording defaults");
            const auto images = parse("{output_dir: ../frames, storage: images, fps: 29.97, queue_size: 2}");
            require(images.storage == record::Storage::Images && images.fps == 29.97 && images.queue_size == 2 &&
                        images.output_directory == temporary.path / "frames",
                    "Recording overrides were ignored");

            for (const auto *yaml : {"{fps: bad}", "{fps: .nan}", "{fps: .inf}", "{fps: 0}", "{queue_size: -1}",
                                     "{queue_size: null}", "{queue_size: 2.5}", "{output_dir: ''}", "{storage: other}"})
            {
                try
                {
                    (void)parse(yaml);
                }
                catch (const std::runtime_error &error)
                {
                    const std::string message = error.what();
                    require(message.find("record.yaml") != std::string::npos &&
                                message.find("recording.") != std::string::npos,
                            "Error omitted the file or field name");
                    continue;
                }
                throw std::runtime_error(std::string("Accepted invalid recording options: ") + yaml);
            }

            for (double fps : {-1.0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
            {
                try
                {
                    tool::MediaRecorder invalid(temporary.path / "invalid", fps, {.save_raw = true});
                }
                catch (const std::invalid_argument &)
                {
                    continue;
                }
                throw std::runtime_error("Accepted invalid media frame rate");
            }

            try
            {
                record::PairedRecorder invalid({.output_directory = temporary.path / "invalid", .queue_size = 0});
            }
            catch (const std::invalid_argument &)
            {
                require(std::filesystem::is_empty(temporary.path), "Invalid configuration left a session directory");
                return;
            }
            throw std::runtime_error("Accepted zero queue capacity");
        });
}
