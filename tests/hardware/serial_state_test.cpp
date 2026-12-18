#include "hardware/serial/user_serial.hpp"
#include "hardware/serial/crc16.hpp"
#include <cstring>
#include <fstream>
#include <filesystem>
#include <iostream>
#include <thread>
#include <numbers>
#include <stdexcept>
std::atomic<bool> g_shutdown{false};
static void require(bool ok, const char *message)
{
    if (!ok)
        throw std::runtime_error(message);
}
static void feed(UserSerial &serial, hardware::PosePool &poses, std::uint8_t mode,
                 const Eigen::Quaterniond &orientation = Eigen::Quaterniond::Identity())
{
    ReceivePacket packet{};
    packet.mode = mode;
    packet.q[0] = orientation.w();
    packet.q[1] = orientation.x();
    packet.q[2] = orientation.y();
    packet.q[3] = orientation.z();
    std::vector<std::uint8_t> bytes(1 + sizeof(packet) + 2);
    bytes[0] = 0x5a;
    std::memcpy(bytes.data() + 1, &packet, sizeof(packet));
    const auto crc          = hardware::checksum(bytes.data(), bytes.size() - 2);
    bytes[bytes.size() - 2] = std::uint8_t(crc);
    bytes.back()            = std::uint8_t(crc >> 8);
    serial::Serial::incoming.insert(serial::Serial::incoming.end(), bytes.begin(), bytes.end());
    serial.receiveSerial(poses);
}
int main()
{
    try
    {
        const auto config = std::filesystem::temp_directory_path() / "mas_vision_serial_state_test.yaml";
        std::ofstream(config) << "serial: {port: mock, data_timeout_ms: 1000}\n";
        UserSerial serial(config.string());
        const auto live_devices = serial::Serial::live_instances;
        const auto closes = serial::Serial::close_calls;
        {
            UserSerial second(config.string());
            require(serial::Serial::live_instances == live_devices + 1, "Explicit objects shared one serial device");
            second.closeSerial();
            second.closeSerial();
        }
        require(serial::Serial::live_instances == live_devices && serial::Serial::close_calls == closes + 1,
                "Explicit close and destructor were not idempotent");
        try
        {
            UserSerial temporary(config.string());
            throw std::runtime_error("Simulated application initialization failure");
        }
        catch (const std::runtime_error &) {}
        require(serial::Serial::live_instances == live_devices && serial::Serial::close_calls == closes + 2,
                "Exception unwinding did not close the serial device");
        hardware::PosePool poses(serial.dataTimeout());
        // 通过生产接收解析与公开姿态查询验证插值，不访问内部容器。
        using namespace std::chrono_literals;
        const auto before_first = std::chrono::steady_clock::now();
        feed(serial, poses, 0);
        const auto left_time = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(10ms);
        const auto right_time = std::chrono::steady_clock::now();
        const Eigen::Quaterniond rotated(Eigen::AngleAxisd(std::numbers::pi / 2, Eigen::Vector3d::UnitZ()));
        feed(serial, poses, 0, rotated);
        const auto after_second = std::chrono::steady_clock::now();
        require(!poses.at(before_first - 1ms) && !poses.at(after_second + 1ms),
                "Pose query silently clamped outside history");
        const auto left     = poses.at(left_time);
        const auto right    = poses.at(right_time);
        const auto midpoint = poses.at(left_time + (right_time - left_time) / 2);
        require(left && right && midpoint && midpoint->angularDistance(left->slerp(.5, *right)) < 1e-6,
                "UserSerial pose interpolation changed");
        const auto latest = poses.latest();
        require(poses.alive() && latest && latest->quaternion.angularDistance(rotated) < 1e-6,
                "Latest pose snapshot did not retain the received orientation");
        require(serial.dataTimeout() == 1000ms, "Pose snapshot lost the configured interpolation timeout");
        std::this_thread::sleep_for(1100ms);
        feed(serial, poses, 0);
        require(!poses.at(after_second + 500ms), "Pose interpolation bridged an excessive sample gap");

        for (int i = 0; i < 5100; ++i)
            feed(serial, poses, 0);
        feed(serial, poses, 4);
        require(serial.getVisionState().mode == BIG_RUNE_RED && poses.alive(),
                "Full pose queue blocked mode or freshness update");
        const auto state = serial.getVisionState();
        serial.sendPacketToSerial({.found = 1, .fire_advice = 1, .target_yaw = .1f, .target_pitch = .2f});
        require(serial::Serial::sent.size() == 21 && serial::Serial::sent[1] == 1, "21-byte found packet changed");
        const auto crc = hardware::checksum(serial::Serial::sent.data(), serial::Serial::sent.size() - 2);
        require(serial::Serial::sent[19] == std::uint8_t(crc) && serial::Serial::sent[20] == std::uint8_t(crc >> 8),
                "Send packet checksum changed");
        serial.sendPacketToSerial({.found = 0, .fire_advice = 0, .target_yaw = .1f, .target_pitch = .2f});
        require(serial::Serial::sent[1] == 0 && serial::Serial::sent[2] == 0,
                "Inactive packet flags changed");

        feed(serial, poses, 4);
        require(serial.getVisionState().epoch == state.epoch, "Repeated mode changed its epoch");
        feed(serial, poses, 2);
        feed(serial, poses, 4);
        const auto switched = serial.getVisionState();
        require(switched.mode == state.mode && switched.epoch == state.epoch + 2,
                "A->B->A lost a mode transition");
        require(!poses.at(left_time), "Bounded pose history retained samples beyond its capacity");
        serial::Serial::fail_write = true;
        serial.sendPacketToSerial({.found = 1, .fire_advice = 1, .target_yaw = .1f, .target_pitch = .2f});
        serial::Serial::fail_write = false;
        serial.receiveSerial(poses);
        const auto reconnected = serial.getVisionState();
        require(reconnected.mode == switched.mode && reconnected.epoch == switched.epoch + 1,
                "Reconnect did not invalidate the previous mode version");
        require(!poses.alive() && !poses.latest(), "Reconnect retained a valid latest pose");
        feed(serial, poses, 2);
        require(!poses.at(right_time), "Reconnect retained a pose from the previous session");
        feed(serial, poses, 3);
        require(serial.getVisionState().mode == SMALL_RUNE_BLUE, "Pose consumer failed to recover after a full queue");
        std::atomic<bool> finished{false};
        std::jthread writer(
            [&]
            {
                for (int i = 0; i < 128; ++i)
                    feed(serial, poses, i % 2, i % 2 ? rotated : Eigen::Quaterniond::Identity());
                finished = true;
            });
        do
        {
            const auto snapshot = poses.latest();
            if (snapshot)
                require(snapshot->quaternion.coeffs().allFinite() && std::abs(snapshot->quaternion.norm() - 1) < 1e-9,
                        "Concurrent pose read observed a partial quaternion");
            std::this_thread::yield();
        } while (!finished);
        writer.join();
        // 发送失败后的下一次接收立即清池、升版本；退避期间不重复失效。
        const auto before_failure = serial.getVisionState();
        serial::Serial::fail_write = true;
        serial.sendPacketToSerial({.found = 1, .fire_advice = 1, .target_yaw = .1f, .target_pitch = .2f});
        serial::Serial::fail_write = false;
        serial.receiveSerial(poses);
        require(!poses.latest() && serial.getVisionState().epoch == before_failure.epoch + 1,
                "Disconnect cleanup waited for reconnect backoff");
        serial.receiveSerial(poses);
        require(serial.getVisionState().epoch == before_failure.epoch + 1,
                "Reconnect backoff repeatedly invalidated the same session");
        serial.closeSerial();
        std::filesystem::remove(config);
        std::cout << "Production serial parser: full queue, mode versions, reconnect and packet encoding passed\n";
        return 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
