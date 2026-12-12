#include <atomic>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <opencv2/core.hpp>
#include <thread>

#include "BS_thread_pool.hpp"
#include "mas_log.hpp"

#include "rm_utils/display/display.hpp"
#include "apps/calibration/calibrate_camera.hpp"
#include "apps/calibration/calibrate_handeye.hpp"
#include "rm_utils/io/runtime_path.hpp"
#include "rm_utils/io/media_recorder.hpp"
#include "hardware/camera/camera.hpp"
#include "hardware/serial/user_serial.hpp"
#include "runtime/serial_worker/serial_worker.hpp"
#include "runtime/command/vision_command.hpp"
#include "runtime/vision_worker/vision_worker.hpp"

// 全局原子变量用于控制所有线程的生命周期
std::atomic<bool> g_shutdown{false};

// 信号处理函数
void signal_handler(int)
{
    g_shutdown = true;
}

int main(int argc, char **argv)
{
    // 信号、日志和标定命令。
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    try
    {
        const auto project = rm_utils::project_root();
        if (argc > 1)
        {
            std::filesystem::current_path(project);
            third_party::MasLog::init("logs/mas_vision.log");
            const std::string command = argv[1];
            if (command == "calibrate_camera")
            {
                return calibrate_camera_main();
            }
            else if (command == "calibrate_handeye")
            {
                return calibration::calibrate_handeye_main();
            }
            else
            {
                if (command != "--help") fmt::print("未知命令: {}\n", command);
                fmt::print("相机校准 : ./mas_vision calibrate_camera\n"
                           "手眼标定 : ./mas_vision calibrate_handeye\n"
                           "录制 : ./mas_vision_record\n"
                           "回放 : ./mas_vision_replay\n");
                return command == "--help" ? 0 : 1;
            }
        }
        const auto output = tool::create_session_directory(project / "output/live");
        // SDK 初始化按工作目录创建文件，统一归入本次运行输出；在启动后台任务前设置。
        std::filesystem::current_path(output);
        third_party::MasLog::init(tool::utf8(output / "app.log"));
        MAS_LOG_INFO("Mas Vision System Start");

        // OpenCV进程内统一单线程；OpenVINO推理线程仍由配置单独控制。
        cv::setNumThreads(1);

        // 显示模块。
        const auto config_dir       = project / "config";
        const auto aim_config_path  = config_dir / "auto_aim.yaml";
        const auto buff_config_path = config_dir / "auto_buff.yaml";
        const auto executor_path    = config_dir / "executor.yaml";

        auto &display = rm_utils::Display::get_instance();
        display.start_when_ready(executor_path, output);

        {
            auto camera = hardware::Camera::create(config_dir / "hikcamera.yaml");
            if (!camera->open()) MAS_LOG_WARN("Initial camera connection failed; waiting for driver reconnect");
            
            UserSerial serial(tool::utf8(config_dir / "serial_config.yaml"));
            hardware::PosePool poses(serial.dataTimeout());
            runtime::VisionCommand commands;
            BS::thread_pool        pool(2);

            try
            {
                // 任务异常先通知所有线程退出，再交给 future 传回主线程。
                const auto submit_task = [&pool](auto task)
                {
                    return pool.submit_task(
                        [task]
                        {
                            try
                            {
                                task();
                            }
                            catch (...)
                            {
                                g_shutdown = true;
                                throw;
                            }
                        });
                };
                // 相机内部采集；串口与视觉各一个常驻任务。
                auto serial_future = submit_task([&] { runtime::serial_worker_func(serial, poses, commands); });
                auto vision_future = submit_task(
                    [&] { runtime::vision_worker_func(poses, commands, *camera, executor_path,
                                                       aim_config_path, buff_config_path); });

                MAS_LOG_INFO("Thread pool created with {} threads; output: {}", pool.get_thread_count(),
                             tool::utf8(output));
                // 主线程处理SDL事件，收到退出通知后读取任务结果。
                while (!g_shutdown)
                {
                    display.poll();
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                }
                serial_future.get();
                vision_future.get();
            }
            catch (...)
            {
                // 投递任务或SDL处理失败时，先通知退出，再让线程池析构等待。
                g_shutdown = true;
                throw;
            }
        }
        display.shutdown();
        MAS_LOG_INFO("Mas Vision System Stopped");
        return 0;
    }
    catch (const std::exception &e)
    {
        g_shutdown = true;
        rm_utils::Display::get_instance().shutdown();
        MAS_LOG_ERROR("Vision stopped: {}", e.what());
        return 1;
    }
}
