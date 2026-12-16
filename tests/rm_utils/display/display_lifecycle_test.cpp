#define SDL_MAIN_HANDLED
#include <SDL.h>
#include "rm_utils/display/display.hpp"
#include "tests/common/test.hpp"
#include <fstream>
#include <limits>

int main()
{
    return tests::run(
        "display_lifecycle_test",
        []
        {
            using tests::require;
            SDL_setenv("SDL_VIDEODRIVER", "dummy", 1);
            SDL_SetHint(SDL_HINT_RENDER_DRIVER, "software");
            tests::TemporaryDirectory temporary;
            const auto config = temporary.path / "display.yaml";
            std::ofstream(config) << "display: {backend: sdl, recording: unwanted/debug.rrd, "
                                     "spawn: unused, address: unused, image_encoding: unused, hud_encoding: unused}\n";
            auto &display = rm_utils::Display::get_instance();
            display.start_when_ready(config, temporary.path / "output");

            bool rejected = false;
            try
            {
                display.start({});
            }
            catch (const std::runtime_error &)
            {
                rejected = true;
            }
            require(rejected, "Immediate startup replaced a pending display session");
            display.select_layout("disabled");
            display.register_layout("disabled", {});
            display.poll();
            require(SDL_WasInit(SDL_INIT_VIDEO) == 0 && !std::filesystem::exists(temporary.path / "output"),
                    "Disabled debug initialized a renderer or recording session");
            display.shutdown();

            display.start_when_ready(config);
            display.select_layout("armor");
            display.poll(); // 模块还未完成构造，等待注册即可。
            require(SDL_WasInit(SDL_INIT_VIDEO) == 0, "Session started before its module registered views");
            display.register_layout("armor", {{"HikCamera", 0}});
            display.poll();
            require(SDL_WasInit(SDL_INIT_VIDEO) != 0, "Registered view did not start the configured backend");
            {
                const auto frame = display.begin_frame(1);
                display.display_add("HikCamera", cv::Mat::zeros(40, 60, CV_8UC3));
            }

            // 前一帧允许绘制。无效时间不能沿用它的采样结果，也不能推进采样时钟。
            for (double invalid : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(),
                                   -std::numeric_limits<double>::infinity()})
            {
                bool failed = false;
                try
                {
                    const auto frame = display.begin_frame(invalid);
                }
                catch (const std::invalid_argument &)
                {
                    failed = true;
                }
                require(failed && !display.image_due(), "Invalid time reused the previous frame");
            }
            {
                const auto frame = display.begin_frame(1.001);
                require(!display.image_due(), "Rejected frame reset the sampling clock");
            }
            {
                const auto frame = display.begin_frame(1.04);
                require(display.image_due(), "Valid frame after invalid time was lost");
            }
            display.poll();
            int windows = 0;
            for (Uint32 i = 1; i <= 16; ++i)
                if (auto *window = SDL_GetWindowFromID(i))
                {
                    ++windows;
                    require(std::string(SDL_GetWindowTitle(window)) == "mas_vision | HikCamera", "Wrong module window");
                }
            require(windows == 1, "Module did not create exactly one independent window");
            require(!display.values_enabled() && !std::filesystem::exists(temporary.path / "unwanted"),
                    "SDL parsed Rerun settings or created a recording directory");
            display.shutdown();
            require(SDL_WasInit(SDL_INIT_VIDEO) == 0, "Shutdown retained SDL resources");

            // 切换后端重新开始独立会话；Rerun不初始化SDL，图像采样不截断曲线。
            const auto recording = temporary.path / "rerun.rrd";
            display.start({.backend = rm_utils::DisplayBackend::Rerun, .spawn = false, .recording = recording});
            require(display.values_enabled() && SDL_WasInit(SDL_INIT_VIDEO) == 0,
                    "Rerun initialized SDL or disabled numeric recording");
            {
                const auto frame = display.begin_frame(0);
                display.scalar("test/value", 1);
            }
            {
                const auto frame = display.begin_frame(.001);
                require(!display.image_due() && display.values_enabled(), "Rerun sampled out numeric records");
                display.scalar("test/value", 2);
            }
            display.shutdown();
            require(std::filesystem::is_regular_file(recording) && std::filesystem::file_size(recording) > 0 &&
                        !display.values_enabled() && !display.image_due(),
                    "Rerun recording or session cleanup failed");
        });
}
