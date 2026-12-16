#include "rm_utils/display/display.hpp"
#include "tests/common/test.hpp"

#include <yaml-cpp/yaml.h>
#include <type_traits>

using namespace rm_utils;

// 旧接口会把字符串字面量隐式转换成 spawn=true。
static_assert(!std::is_invocable_v<decltype(&Display::start), Display &, const char *, const char *>);
static_assert(!std::is_invocable_v<decltype(&Display::start), Display &, bool>);
static_assert(!std::is_invocable_v<decltype(&Display::start), Display &, const char *>);

int main()
{
    return tests::run(
        "display_config_test",
        []
        {
            using tests::require;
            tests::TemporaryDirectory temporary;
            const auto path   = temporary.path / "settings.yaml";
            const auto output = temporary.path / "run";
            const auto parse  = [&](const std::string &yaml)
            { return DisplayConfig::from_yaml(YAML::Load(yaml), path, output); };
            const YAML::Node root = YAML::Load("{}");
            require(DisplayConfig::from_yaml(root["display"], path).backend == DisplayBackend::Sdl,
                    "Missing display did not default to SDL");
            require(parse("{backend: sdl, spawn: [], recording: {}, hud_encoding: unknown}").recording.empty(),
                    "SDL consumed Rerun options");
            const auto defaults = parse("{backend: rerun}");
            require(defaults.spawn && defaults.recording == output / "debug.rrd", "Wrong Rerun defaults");
            const auto config = parse("{backend: rerun, recording: logs/a.rrd, spawn: false, "
                                      "image_encoding: bgr, hud_encoding: bgra}");
            require(!config.spawn && config.recording == temporary.path / "logs/a.rrd" &&
                        config.image_encoding == DisplayConfig::ImageEncoding::Bgr &&
                        config.hud_encoding == DisplayConfig::HudEncoding::Bgra,
                    "Wrong Rerun settings");
            require(!std::filesystem::exists(output) && !std::filesystem::exists(temporary.path / "logs"),
                    "Parsing created output directories");

            for (const auto *yaml : {"null", "[]", "{backend: other}", "{backend: null}", "{backend: ''}",
                                     "{backend: rerun, spawn: invalid}", "{backend: rerun, address: []}",
                                     "{backend: rerun, image_encoding: png}", "{backend: rerun, hud_encoding: jpeg}"})
            {
                try
                {
                    (void)parse(yaml);
                }
                catch (const std::runtime_error &error)
                {
                    require(std::string(error.what()).find("settings.yaml") != std::string::npos,
                            "Error omitted the configuration path");
                    continue;
                }
                throw std::runtime_error(std::string("Accepted invalid display options: ") + yaml);
            }
        });
}
