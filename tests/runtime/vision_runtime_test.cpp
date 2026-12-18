#include "runtime/vision_worker/vision_worker.hpp"
#include "runtime/command/vision_command.hpp"
#include "runtime/armor_pipeline/armor_pipeline.hpp"
#include "runtime/buff_pipeline/buff_pipeline.hpp"
#include "hardware/serial/user_serial.hpp"
#include "hardware/serial/crc16.hpp"
#include "auto_buff/buff_detect/buff_detector.hpp"
#include "auto_buff/debug/visualize/detect_debug.hpp"
#include "tests/common/test.hpp"

#include <yaml-cpp/yaml.h>
#include <opencv2/core/utility.hpp>
#include <atomic>
#include <cstring>
#include <deque>
#include <fstream>
#include <functional>
#include <new>
#include <stdexcept>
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
bool fail_draw = false, invalid_tracking_time = false;
bool fail_draw_logic = false, fail_draw_allocation = false;
int  submitted = 0, collected = 0, destroyed = 0, created = 0;
std::vector<std::pair<auto_buff::RuneMode, auto_buff::EnemyColor>> identities;
std::vector<auto_buff::EnemyColor> collected_colors;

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
        if (invalid_tracking_time) result.seconds = -1;
        collected_colors.push_back(result.color);
        ++collected;
        return result;
    }
    std::deque<Detection> requests_;
};

void feed(UserSerial &serial, hardware::PosePool &poses, runtime::VisionCommand &commands, std::uint8_t mode)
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
    serial.receiveSerial(poses);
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
    ++created;
    return fail_init ? nullptr : std::make_unique<DelayedDetector>();
}
std::optional<BuffDetector::Detection> BuffDetector::collect()
{
    return collect_impl();
}
void DetectDebug::draw(const RuneObservation &, const cv::Mat &)
{
    if (fail_draw_allocation) throw std::bad_alloc();
    if (fail_draw_logic) throw std::logic_error("Simulated internal drawing error");
    if (fail_draw) CV_Error(cv::Error::StsError, "Simulated buff drawing failure");
}
void DetectDebug::clear() {}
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
            const auto                root      = std::filesystem::absolute(std::filesystem::path(VISION_SOURCE_DIR));
            const auto                aim_path  = temporary.path / "auto_aim.yaml";
            const auto                buff_path = temporary.path / "auto_buff.yaml";
            const auto                executor_path = temporary.path / "executor.yaml";
            auto executor = YAML::LoadFile((root / "config/executor.yaml").string());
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
            executor["runtime"]["max_runtime_s"]               = 1;
            std::ofstream(buff_path) << buff;
            std::ofstream(executor_path) << executor;
            std::filesystem::copy_file(root / "config/hikcamera.yaml", temporary.path / "hikcamera.yaml");
            const auto serial_path = temporary.path / "serial.yaml";
            std::ofstream(serial_path) << "serial: {port: mock, data_timeout_ms: 1000}\n";
            UserSerial serial(serial_path.string());
            hardware::PosePool poses(serial.dataTimeout());
            runtime::VisionCommand commands(1s);
            feed(serial, poses, commands, 2);

            const auto run = [&](auto source)
            {
                MockCamera camera(std::move(source));
                runtime::vision_worker_func(poses, commands, camera, executor_path, aim_path, buff_path);
            };
            cv::Mat first = cv::Mat::zeros(64, 64, CV_8UC3), second = first.clone();
            int     phase = 0, armor_polls = 0;
            run(
                [&](auto timeout)
                {
                    require(timeout >= 0ms && timeout <= 2ms, "Frame acquisition could block inference collection");
                    if (phase == 0 && submitted == 2)
                    {
                        feed(serial, poses, commands, 0);
                        require(commands.submit(commands.state(), std::chrono::steady_clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}),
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
                            feed(serial, poses, commands, 5);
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
                        feed(serial, poses, commands, 0);
                        phase = 4;
                        return CameraFrame{};
                    }
                    if (phase == 4)
                    {
                        if (armor_polls++ == 0)
                        {
                            feed(serial, poses, commands, 0);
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
                    feed(serial, poses, commands, phase == 0 ? 2 : (phase == 4 ? 0 : 5));
                    const auto now = std::chrono::steady_clock::now();
                    return CameraFrame{submitted == 0 ? first : second, now - 1ms, now};
                });
            require(phase == 4 && submitted >= 3 && collected >= 3 && destroyed == 1,
                    "Vision mode-switch/submit-failure scenario did not finish");

            // 收取异常也必须正常销毁检测器，不能把整个检测器遗留到进程退出。
            g_shutdown   = false;
            fail_submit  = false;
            fail_collect = true;
            feed(serial, poses, commands, 2);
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
                        feed(serial, poses, commands, 0);
                        require(commands.submit(commands.state(), std::chrono::steady_clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}),
                                "Cannot seed command after inference timeout");
                        return CameraFrame{};
                    }
                    if (recovery == 2)
                    {
                        feed(serial, poses, commands, 0);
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
            feed(serial, poses, commands, 0);
            require(commands.submit(commands.state(), std::chrono::steady_clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}),
                    "Cannot seed pose-wait command");
            int pose_polls = 0;
            std::jthread posterior;
            run([&](auto)
            {
                if (++pose_polls == 1)
                {
                    feed(serial, poses, commands, 0);
                    const auto now = std::chrono::steady_clock::now();
                    posterior = std::jthread([&]
                    {
                        std::this_thread::sleep_for(1ms);
                        poses.push(Eigen::Quaterniond::Identity(), std::chrono::steady_clock::now());
                    });
                    return CameraFrame{first, now, now};
                }
                const auto probe_frame = rm_utils::Display::get_instance().begin_frame(std::chrono::steady_clock::now());
                require(!commands.packet(std::chrono::steady_clock::now()).found,
                        "Completed armor frame did not settle after its posterior arrived");
                g_shutdown = true;
                return CameraFrame{};
            });
            posterior.join();
            require(pose_polls == 2, "Posterior-pose scenario did not finish");

            // 无图像时也必须响应运行时长；初始化失败时不阻止视觉主环退出。
            g_shutdown                       = false;
            fail_init                        = true;
            executor["runtime"]["max_runtime_s"] = .02;
            std::ofstream(executor_path) << executor;
            run([](auto) { return CameraFrame{}; });
            require(g_shutdown, "Camera silence ignored the runtime deadline");

            g_shutdown                       = false;
            executor["runtime"]["max_runtime_s"] = 0;
            std::ofstream(executor_path) << executor;
            int idle_polls = 0;
            run(
                [&](auto)
                {
                    if (++idle_polls == 4) g_shutdown = true;
                    return CameraFrame{};
                });
            require(idle_polls == 4, "Zero runtime did not wait for explicit shutdown");

            executor["runtime"]["max_runtime_s"] = -1;
            std::ofstream(executor_path) << executor;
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

            // 禁用打符时，缺少整份打符 YAML 也不能触发后端构造，仍能切回自瞄。
            executor["runtime"]["max_runtime_s"] = 0;
            executor["enable_buff"] = false;
            std::ofstream(executor_path) << executor;
            std::filesystem::remove(buff_path);
            const auto previous_created = created;
            const auto previous_submitted = submitted;
            g_shutdown = false;
            fail_init = false;
            feed(serial, poses, commands, 2);
            require(commands.submit(commands.state(), std::chrono::steady_clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}), "Cannot seed disabled-mode command");
            int disabled_polls = 0;
            run([&](auto timeout)
            {
                require(timeout == 2ms, "Disabled buff created a busy pipeline");
                ++disabled_polls;
                if (disabled_polls <= 2)
                {
                    const auto packet = commands.packet(std::chrono::steady_clock::now());
                    require(!packet.found && !packet.fire_advice && packet.target_yaw == .25f,
                            "Disabled buff retained control or changed the last angle");
                    if (disabled_polls == 2) feed(serial, poses, commands, 0);
                }
                else if (disabled_polls == 3)
                {
                    feed(serial, poses, commands, 0);
                    require(commands.submit(commands.state(), std::chrono::steady_clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}), "Cannot seed recovered armor command");
                }
                else
                {
                    require(!commands.packet(std::chrono::steady_clock::now()).found,
                            "Armor did not resume after leaving disabled buff mode");
                    g_shutdown = true;
                    return CameraFrame{};
                }
                const auto now = std::chrono::steady_clock::now();
                return CameraFrame{first, now - 1ms, now};
            });
            require(disabled_polls == 4 && created == previous_created && submitted == previous_submitted,
                    "Disabled buff accessed the detector or stopped consuming frames");

            executor["enable_buff"] = true;
            std::ofstream(executor_path) << executor;
            bool missing_rejected = false;
            try { run([](auto) { return CameraFrame{}; }); }
            catch (const std::exception &) { missing_rejected = true; }
            require(missing_rejected, "Enabled buff silently ignored its missing configuration");

            // 模式切换与姿态查询并发，旧帧不得更新算法或撤销新版本指令。
            std::ofstream(buff_path) << buff;
            fail_submit = fail_collect = false;
            complete_requests = true;
            const auto check_wait_switch = [&](auto create_pipeline, auto process)
            {
                hardware::PosePool shared(1s);
                auto pipeline = create_pipeline(shared);
                pipeline.reset(false);
                const auto exposure = std::chrono::steady_clock::now();
                shared.push(Eigen::Quaterniond::Identity(), exposure - 1ms);
                const runtime::FrameContext frame{CameraFrame{first, exposure, exposure}, commands.state()};
                std::atomic<bool> seeded{false};
                std::atomic<bool> ready{false}, begin{false};
                std::jthread switcher([&]
                {
                    ready = true;
                    while (!begin) std::this_thread::yield();
                    commands.update({frame.state.mode, frame.state.epoch + 1});
                    seeded = commands.submit(commands.state(), std::chrono::steady_clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = .75f, .target_pitch = .5f});
                    shared.push(Eigen::Quaterniond::Identity(), std::chrono::steady_clock::now());
                });
                while (!ready) std::this_thread::yield();
                begin = true;
                process(pipeline, frame);
                switcher.join();
                require(commands.state().epoch != frame.state.epoch,
                        "Mode-switch waiter did not publish the new version");
                const auto current_packet = commands.packet(std::chrono::steady_clock::now());
                require(seeded && current_packet.found && current_packet.target_yaw == .75f,
                        "Old waiting frame revoked or replaced the new version's command");
                require(pipeline.frames() == 0, "Pipeline updated algorithms after the mode changed while waiting");
            };
            check_wait_switch(
                [&](const auto &shared) { return runtime::ArmorPipeline(aim_path, commands, shared); },
                [](auto &pipeline, auto frame) { pipeline.process(std::move(frame)); });
            check_wait_switch(
                [&](const auto &shared) { return runtime::BuffPipeline(buff_path, commands, shared); },
                [](auto &pipeline, auto frame)
                {
                    require(pipeline.submit(std::move(frame)), "Buff wait frame rejected");
                    pipeline.poll();
                });

            // 真实自瞄检测异常，以及打符绘制/真实跟踪异常，均不能结束视觉主环。
            const auto check_fault_isolation = [&](bool armor_fault, bool draw_fault, bool track_fault)
            {
                g_shutdown = false;
                fail_draw = draw_fault;
                buff["auto_buff"]["detect"]["common"]["debug"] = draw_fault;
                std::ofstream(buff_path) << buff;
                invalid_tracking_time = track_fault;
                const auto previous_destroyed = destroyed;
                const auto previous_collected = collected;
                feed(serial, poses, commands, 0);
                int step = 0;
                run([&](auto)
                {
                    ++step;
                    require(!g_shutdown, "Pipeline exception stopped the shared vision worker");
                    if (step == 2)
                    {
                        require(!commands.packet(std::chrono::steady_clock::now()).found,
                                "Armor failure retained the active command");
                        feed(serial, poses, commands, 2);
                        return CameraFrame{};
                    }
                    if (step == 4)
                    {
                        require(collected == previous_collected + 1,
                                "Buff did not run after the armor frame");
                        require(destroyed == previous_destroyed,
                                "Buff settlement failure destroyed a reusable detector");
                        require(!commands.packet(std::chrono::steady_clock::now()).found,
                                "Already-popped failed buff frame retained its command");
                        // 异常栈展开后显示帧锁必须已释放。
                        const auto probe = rm_utils::Display::get_instance().begin_frame(std::chrono::steady_clock::now());
                        feed(serial, poses, commands, 0);
                        return CameraFrame{};
                    }
                    if (step == 6)
                    {
                        require(!commands.packet(std::chrono::steady_clock::now()).found,
                                "Armor did not resume after a buff settlement failure");
                        g_shutdown = true;
                        return CameraFrame{};
                    }
                    feed(serial, poses, commands, step == 3 ? 2 : 0);
                    const auto now = std::chrono::steady_clock::now();
                    require(commands.submit(commands.state(), now, {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}),
                            "Cannot seed command for pipeline fault");
                    cv::Mat image = step == 1 && armor_fault ? cv::Mat::zeros(64, 64, CV_8UC2) : first;
                    return CameraFrame{image, now - 1ms, now};
                });
                require(step == 6, "Fault isolation scenario did not finish");
                fail_draw = invalid_tracking_time = false;
            };
            check_fault_isolation(true, false, false);
            check_fault_isolation(false, true, false);
            check_fault_isolation(false, false, true);

            // 已完成收取的一帧失败不销毁检测器，也不能丢掉另一个在途帧。
            for (const bool draw_fault : {false, true})
            {
                buff["auto_buff"]["detect"]["common"]["debug"] = true;
                std::ofstream(buff_path) << buff;
                hardware::PosePool shared(1s);
                runtime::BuffPipeline pipeline(buff_path, commands, shared);
                pipeline.reset(false);
                const auto exposure = std::chrono::steady_clock::now();
                shared.push(Eigen::Quaterniond::Identity(), exposure);
                const runtime::FrameContext frame{CameraFrame{first, exposure, exposure}, commands.state()};
                require(commands.submit(frame.state, exposure, {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}), "Cannot seed recovery command");
                const auto previous_destroyed = destroyed;
                const auto previous_created = created;
                const auto previous_collected = collected;
                require(pipeline.submit(frame) && pipeline.submit(frame), "Cannot fill two in-flight slots");
                require(!pipeline.submit(frame), "Full detector accepted an extra request");
                fail_draw = draw_fault;
                invalid_tracking_time = !draw_fault;
                pipeline.poll();
                require(destroyed == previous_destroyed && created == previous_created && pipeline.busy() &&
                            pipeline.frames() == 0 && collected == previous_collected + 1,
                        "Frame recovery discarded the detector or another in-flight request");
                const auto packet = commands.packet(std::chrono::steady_clock::now());
                require(!packet.found && !packet.fire_advice && packet.target_yaw == .25f && packet.target_pitch == -.5f,
                        "Frame recovery retained firing advice or overwrote the last angles");
                fail_draw = invalid_tracking_time = false;
                pipeline.poll();
                require(!pipeline.busy() && pipeline.frames() == 1 && collected == previous_collected + 2,
                        "Remaining request did not settle after a frame failure");
                require(pipeline.submit(frame), "Reusable detector rejected the next frame");
                pipeline.poll();
                require(!pipeline.busy() && pipeline.frames() == 2 && destroyed == previous_destroyed &&
                            created == previous_created, "Recovery secretly recreated or disabled the detector");
            }

            // 逻辑错误与内存分配失败不降级为普通坏帧，显示锁须随异常栈展开释放。
            for (const bool allocation_failure : {false, true})
            {
                hardware::PosePool shared(1s);
                runtime::BuffPipeline pipeline(buff_path, commands, shared);
                const auto exposure = std::chrono::steady_clock::now();
                shared.push(Eigen::Quaterniond::Identity(), exposure);
                const runtime::FrameContext frame{CameraFrame{first, exposure, exposure}, commands.state()};
                require(commands.submit(frame.state, exposure, {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}), "Cannot seed fatal-frame command");
                require(pipeline.submit(frame), "Fatal-frame request was rejected");
                fail_draw_allocation = allocation_failure;
                fail_draw_logic = !allocation_failure;
                bool propagated = false;
                try { pipeline.poll(); }
                catch (const std::bad_alloc &) { propagated = allocation_failure; }
                catch (const std::logic_error &) { propagated = !allocation_failure; }
                fail_draw_allocation = fail_draw_logic = false;
                require(propagated && !commands.packet(std::chrono::steady_clock::now()).found,
                        "Internal error was swallowed or left an active command");
                const auto probe = rm_utils::Display::get_instance().begin_frame(exposure);
            }

            // 通过 OpenCV 的公开错误回调，在真实自瞄检测路径注入不同异常类型。
            struct RestoreCvError
            {
                cv::ErrorCallback callback;
                void *userdata;
                ~RestoreCvError() { cv::redirectError(callback, userdata); }
            };
            for (int failure = 0; failure < 3; ++failure)
            {
                hardware::PosePool shared(1s);
                runtime::ArmorPipeline pipeline(aim_path, commands, shared);
                const auto exposure = std::chrono::steady_clock::now();
                shared.push(Eigen::Quaterniond::Identity(), exposure);
                const runtime::FrameContext invalid_frame{
                    CameraFrame{cv::Mat::zeros(64, 64, CV_8UC2), exposure, exposure}, commands.state()};
                require(commands.submit(invalid_frame.state, exposure, {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}),
                        "Cannot seed armor exception command");
                bool propagated = false;
                {
                    void *previous_data = nullptr;
                    const auto previous = cv::redirectError(
                        [](int, const char *, const char *, const char *, int, void *userdata) -> int
                        {
                            const auto kind = *static_cast<const int *>(userdata);
                            if (kind == 0) throw std::runtime_error("Simulated armor frame error");
                            if (kind == 1) throw std::logic_error("Simulated armor internal error");
                            throw std::bad_alloc();
                        }, &failure, &previous_data);
                    const RestoreCvError restore{previous, previous_data};
                    try { pipeline.process(invalid_frame); }
                    catch (const std::logic_error &) { propagated = failure == 1; }
                    catch (const std::bad_alloc &) { propagated = failure == 2; }
                }
                const auto packet = commands.packet(std::chrono::steady_clock::now());
                require(propagated == (failure != 0) && !packet.found && !packet.fire_advice &&
                            packet.target_yaw == .25f && packet.target_pitch == -.5f && pipeline.frames() == 0,
                        "Armor swallowed an internal error or failed to revoke its command");
                if (failure == 0)
                {
                    pipeline.process({CameraFrame{first, exposure, exposure}, commands.state()});
                    require(pipeline.frames() == 1, "Armor did not resume after a recoverable frame error");
                }
            }

            // 同一模式内换色也不覆盖旧请求的颜色；两帧按 FIFO 分别保留红、蓝。
            g_shutdown = false;
            feed(serial, poses, commands, 2);
            runtime::BuffPipeline color_pipeline(buff_path, commands, poses);
            const auto color_exposure = poses.latest()->timestamp;
            const runtime::FrameContext color_frame{CameraFrame{first, color_exposure, color_exposure}, commands.state()};
            const auto color_count = collected_colors.size();
            color_pipeline.reset(false);
            require(color_pipeline.submit(color_frame), "Red frame rejected before color switch");
            color_pipeline.reset(true);
            require(color_pipeline.submit(color_frame), "Blue frame rejected after color switch");
            color_pipeline.poll();
            color_pipeline.poll();
            require(!color_pipeline.busy() && collected_colors.size() == color_count + 2 &&
                        collected_colors[color_count] == auto_buff::EnemyColor::RED &&
                        collected_colors[color_count + 1] == auto_buff::EnemyColor::BLUE,
                    "Reset recolored an in-flight detection or failed to color the next frame");
            serial.closeSerial();
        });
}
