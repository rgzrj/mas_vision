#include "runtime/vision_worker/vision_worker.hpp"
#include "runtime/command/vision_command.hpp"
#include "hardware/serial/user_serial.hpp"
#include "hardware/serial/crc16.hpp"
#include "auto_buff/buff_detect/buff_detector.hpp"
#include "auto_buff/debug/visualize/detect_debug.hpp"
#include "tests/common/test.hpp"

#include <yaml-cpp/yaml.h>
#include <atomic>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <thread>

std::atomic<bool> g_shutdown{false};

namespace
{
class MockCamera final : public hardware::Camera
{
public:
    explicit MockCamera(std::function<CameraFrame(std::chrono::milliseconds)> source) : source_(std::move(source)) {}
    bool open() override
    {
        return true;
    }
    void close() override {}
    bool connected() const override
    {
        return true;
    }
    CameraFrame read(std::chrono::milliseconds timeout) override
    {
        return source_(timeout);
    }

private:
    std::function<CameraFrame(std::chrono::milliseconds)> source_;
};

bool complete_requests = false, fail_submit = false, fail_collect = false, fail_init = false;
int  submitted = 0, collected = 0, destroyed = 0;
std::vector<std::pair<auto_buff::RuneMode, auto_buff::EnemyColor>> identities;

// 只替换推理检测入口和串口传输；调度、姿态解析、跟踪与火控仍使用生产实现。
class DelayedDetector final : public auto_buff::BuffDetector
{
public:
    DelayedDetector() : BuffDetector(YAML::Node{}) {}
    ~DelayedDetector() override
    {
        ++destroyed;
    }

    bool submit(const cv::Mat &image, double seconds, auto_buff::RuneMode mode) override
    {
        if (fail_submit) throw std::runtime_error("Simulated submit failure");
        if (requests_.size() == 2) return false;
        Detection detection;
        detection.image   = image;
        detection.seconds = seconds;
        detection.mode    = mode;
        detection.color   = color();
        requests_.push_back(std::move(detection));
        identities.emplace_back(mode, color());
        ++submitted;
        return true;
    }

private:
    std::optional<Detection> collect_impl() override
    {
        if (fail_collect) throw std::runtime_error("Simulated inference request timed out after 5 seconds");
        if (!complete_requests || requests_.empty()) return {};
        auto result = std::move(requests_.front());
        requests_.pop_front();
        ++collected;
        return result;
    }
    std::deque<Detection> requests_;
};

void feed(UserSerial &serial, runtime::VisionCommand &commands, std::uint8_t mode)
{
    ReceivePacket packet{};
    packet.mode = mode;
    packet.q[0] = 1;
    std::vector<std::uint8_t> bytes(1 + sizeof(packet) + 2);
    bytes[0] = 0x5a;
    std::memcpy(bytes.data() + 1, &packet, sizeof(packet));
    const auto crc          = hardware::checksum(bytes.data(), bytes.size() - 2);
    bytes[bytes.size() - 2] = std::uint8_t(crc);
    bytes.back()            = std::uint8_t(crc >> 8);
    serial::Serial::incoming.insert(serial::Serial::incoming.end(), bytes.begin(), bytes.end());
    serial.receiveSerial();
    commands.update(serial.getVisionState());
}
} // namespace

// 使用同一公开契约提供可控双槽后端，避免把设备故障注入接口放入生产代码。
namespace auto_buff
{
BuffDetector::BuffDetector(const YAML::Node &) {}
BuffDetector::~BuffDetector() = default;
std::unique_ptr<BuffDetector> BuffDetector::create(const std::filesystem::path &)
{
    return fail_init ? nullptr : std::make_unique<DelayedDetector>();
}
std::optional<BuffDetector::Detection> BuffDetector::collect()
{
    return collect_impl();
}
void BuffDetector::draw(const Detection &) {}
} // namespace auto_buff

int main()
{
    return tests::run(
        "vision_runtime_test",
        []
        {
            using namespace std::chrono_literals;
            using tests::require;
            tests::TemporaryDirectory temporary;
            const auto                root      = std::filesystem::absolute(std::filesystem::path(BUFF_PROJECT_DIR));
            const auto                aim_path  = temporary.path / "auto_aim.yaml";
            const auto                buff_path = temporary.path / "auto_buff.yaml";
            auto                      aim       = YAML::LoadFile((root / "config/auto_aim.yaml").string());
            auto                      armor     = aim["auto_aim"];
            armor["armor_detector"]["debug"]    = false;
            armor["armor_detector"]["detect_color"] = "RED";
            armor["armor_detector"]["number_params"]["model_path"] =
                (root / "auto_aim/armor_detector/model/lenet.onnx").string();
            armor["armor_detector"]["number_params"]["label_path"] =
                (root / "auto_aim/armor_detector/model/label.txt").string();
            for (const auto key : {"armor_track", "armor_shoot"})
            {
                armor[key]["debug"]          = false;
                armor[key]["plotter_enable"] = false;
            }
            armor["armor_track"]["armor_track_debug"] = false;
            armor["armor_track"]["armor_pose_debug"]  = false;
            std::ofstream(aim_path) << aim;
            auto buff                                      = YAML::LoadFile((root / "config/auto_buff.yaml").string());
            buff["auto_buff"]["detect"]["common"]["debug"] = false;
            buff["auto_buff"]["track"]["debug"]            = false;
            buff["auto_buff"]["shoot"]["debug"]            = false;
            buff["runtime"]["max_frame_age_ms"]            = 1000;
            buff["runtime"]["max_runtime_s"]               = 1;
            std::ofstream(buff_path) << buff;
            std::filesystem::copy_file(root / "config/hikcamera.yaml", temporary.path / "hikcamera.yaml");
            const auto serial_path = temporary.path / "serial.yaml";
            std::ofstream(serial_path) << "serial: {port: mock, data_timeout_ms: 1000}\n";
            auto                  &serial = UserSerial::getInstance(serial_path.string());
            runtime::VisionCommand commands;
            feed(serial, commands, 2);

            const auto run = [&](auto source)
            {
                MockCamera camera(std::move(source));
                runtime::vision_worker_func(serial, commands, camera, aim_path, buff_path);
            };
            cv::Mat first = cv::Mat::zeros(64, 64, CV_8UC3), second = first.clone();
            int     phase = 0, armor_polls = 0;
            run(
                [&](auto timeout)
                {
                    require(timeout >= 0ms && timeout <= 2ms, "Frame acquisition could block inference collection");
                    if (phase == 0 && submitted == 2)
                    {
                        feed(serial, commands, 0);
                        require(commands.submit(commands.state(), std::chrono::steady_clock::now(), 1s,
                                                {true, .25f, -.5f, 1}),
                                "Cannot seed armor command");
                        complete_requests = true;
                        phase             = 1;
                    }
                    if (phase == 1)
                    {
                        require(commands.packet(std::chrono::steady_clock::now()).found,
                                "Old buff result cleared the active armor command");
                        if (collected == 2)
                        {
                            require(first.u->refcount == 1 && second.u->refcount == 1,
                                    "Mode switch retained old camera buffers");
                            feed(serial, commands, 5);
                            phase = 2;
                        }
                        return CameraFrame{};
                    }
                    if (phase == 2 && collected >= 3)
                    {
                        require(identities.back().first == auto_buff::RuneMode::big &&
                                    identities.back().second == auto_buff::EnemyColor::BLUE,
                                "New buff mode or color used old request metadata");
                        fail_submit = true;
                        phase       = 3;
                    }
                    if (phase == 3 && destroyed == 1)
                    {
                        feed(serial, commands, 0);
                        phase = 4;
                        return CameraFrame{};
                    }
                    if (phase == 4)
                    {
                        if (armor_polls++ == 0)
                        {
                            feed(serial, commands, 0);
                            const auto now = std::chrono::steady_clock::now();
                            return CameraFrame{first, now - 1ms, now};
                        }
                        // 无目标自瞄帧必须撤销有效标志并保留上一有效指令角度。
                        const auto packet = commands.packet(std::chrono::steady_clock::now());
                        require(!packet.found && !packet.fire_advice && packet.target_yaw == .25f &&
                                    packet.target_pitch == -.5f,
                                "No-target armor result overwrote the last angles");
                        g_shutdown = true;
                        return CameraFrame{};
                    }
                    feed(serial, commands, phase == 0 ? 2 : (phase == 4 ? 0 : 5));
                    const auto now = std::chrono::steady_clock::now();
                    return CameraFrame{submitted == 0 ? first : second, now - 1ms, now};
                });
            require(phase == 4 && submitted >= 3 && collected >= 3 && destroyed == 1,
                    "Vision mode-switch/submit-failure scenario did not finish");

            // 收取异常也必须正常销毁检测器，不能把整个检测器遗留到进程退出。
            g_shutdown   = false;
            fail_submit  = false;
            fail_collect = true;
            feed(serial, commands, 2);
            int recovery = 0;
            run(
                [&](auto)
                {
                    if (destroyed != 2)
                    {
                        const auto now = std::chrono::steady_clock::now();
                        return CameraFrame{first, now - 1ms, now};
                    }
                    if (recovery++ == 0)
                    {
                        feed(serial, commands, 0);
                        require(commands.submit(commands.state(), std::chrono::steady_clock::now(), 1s,
                                                {true, .25f, -.5f, 1}),
                                "Cannot seed command after inference timeout");
                        return CameraFrame{};
                    }
                    if (recovery == 2)
                    {
                        feed(serial, commands, 0);
                        const auto now = std::chrono::steady_clock::now();
                        return CameraFrame{first, now - 1ms, now};
                    }
                    require(!commands.packet(std::chrono::steady_clock::now()).found,
                            "Armor pipeline did not continue after a buff inference timeout");
                    g_shutdown = true;
                    return CameraFrame{};
                });
            require(destroyed == 2 && recovery == 3, "Timeout recovery did not finish");

            // 开启检测 debug，确认等姿态的循环不再跨调用持有 Display::Frame。
            armor["armor_detector"]["debug"] = true;
            std::ofstream(aim_path) << aim;
            // 检测完成后后点晚到：等待期间主环仍能调用帧源，后点到达后再处理该帧。
            g_shutdown   = false;
            fail_collect = false;
            feed(serial, commands, 0);
            require(commands.submit(commands.state(), std::chrono::steady_clock::now(), 1s, {true, .25f, -.5f, 1}),
                    "Cannot seed pose-wait command");
            int pose_polls = 0;
            run(
                [&](auto)
                {
                    ++pose_polls;
                    if (pose_polls == 1)
                    {
                        feed(serial, commands, 0);
                        const auto now = std::chrono::steady_clock::now();
                        return CameraFrame{first, now, now};
                    }
                    if (pose_polls == 2)
                    {
                        const auto probe_frame =
                            rm_utils::Display::getInstance().begin_frame(std::chrono::steady_clock::now());
                        require(commands.packet(std::chrono::steady_clock::now()).found,
                                "Missing posterior pose was rejected without its bounded wait");
                        feed(serial, commands, 0);
                    }
                    if (pose_polls == 3)
                    {
                        require(!commands.packet(std::chrono::steady_clock::now()).found,
                                "A completed armor frame did not resume after its posterior pose arrived");
                        g_shutdown = true;
                    }
                    return CameraFrame{};
                });
            require(pose_polls == 3, "Posterior-pose scenario did not finish");

            // 无图像时也必须响应运行时长；初始化失败时不阻止视觉主环退出。
            g_shutdown                       = false;
            fail_init                        = true;
            buff["runtime"]["max_runtime_s"] = .02;
            std::ofstream(buff_path) << buff;
            run([](auto) { return CameraFrame{}; });
            require(g_shutdown, "Camera silence ignored the runtime deadline");

            g_shutdown                       = false;
            buff["runtime"]["max_runtime_s"] = 0;
            std::ofstream(buff_path) << buff;
            int idle_polls = 0;
            run(
                [&](auto)
                {
                    if (++idle_polls == 4) g_shutdown = true;
                    return CameraFrame{};
                });
            require(idle_polls == 4, "Zero runtime did not wait for explicit shutdown");

            buff["runtime"]["max_frame_age_ms"] = 0;
            std::ofstream(buff_path) << buff;
            bool rejected = false;
            try
            {
                run([](auto) { return CameraFrame{}; });
            }
            catch (const std::runtime_error &)
            {
                rejected = true;
            }
            require(rejected, "Invalid frame age was accepted");
            serial.closeSerial();
        });
}
