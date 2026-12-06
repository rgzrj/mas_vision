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
static void feed(UserSerial &serial, std::uint8_t mode,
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
    serial.receiveSerial();
}
int main()
{
    try
    {
        const auto config = std::filesystem::temp_directory_path() / "mas_vision_serial_state_test.yaml";
        std::ofstream(config) << "serial: {port: mock, data_timeout_ms: 1000}\n";
        auto &serial = UserSerial::getInstance(config.string());
        hardware::PoseHistory poses;
        // 通过生产接收解析与公开姿态查询验证插值，不访问内部容器。
        using namespace std::chrono_literals;
        const auto before_first = std::chrono::steady_clock::now();
        feed(serial, 0);
        const auto left_time = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(10ms);
        const auto right_time = std::chrono::steady_clock::now();
        const Eigen::Quaterniond rotated(Eigen::AngleAxisd(std::numbers::pi / 2, Eigen::Vector3d::UnitZ()));
        feed(serial, 0, rotated);
        const auto after_second = std::chrono::steady_clock::now();
        require(!serial.poseAt(poses, before_first - 1ms) && !serial.poseAt(poses, after_second + 1ms),
                "Pose query silently clamped outside history");
        const auto left     = serial.poseAt(poses, left_time);
        const auto right    = serial.poseAt(poses, right_time);
        const auto midpoint = serial.poseAt(poses, left_time + (right_time - left_time) / 2);
        require(left && right && midpoint && midpoint->angularDistance(left->slerp(.5, *right)) < 1e-6,
                "UserSerial pose interpolation changed");
        const auto latest = serial.latestPose();
        require(latest.valid && latest.sample && latest.sample->quaternion.angularDistance(rotated) < 1e-6,
                "Latest pose snapshot did not retain the received orientation");
        std::this_thread::sleep_for(1100ms);
        feed(serial, 0);
        require(!serial.poseAt(poses, after_second + 500ms), "Pose interpolation bridged an excessive sample gap");

        for (int i = 0; i < 5100; ++i)
            feed(serial, 0);
        feed(serial, 4);
        require(serial.getVisionMode() == BIG_RUNE_RED && serial.isQuaternionValid(),
                "Full pose queue blocked mode or freshness update");
        const auto state = serial.getVisionState();
        serial.sendPacketToSerial({true, .1f, .2f, 1});
        require(serial::Serial::sent.size() == 13 && serial::Serial::sent[1] == 1, "13-byte found packet changed");
        const auto crc = hardware::checksum(serial::Serial::sent.data(), serial::Serial::sent.size() - 2);
        require(serial::Serial::sent[11] == std::uint8_t(crc) && serial::Serial::sent[12] == std::uint8_t(crc >> 8),
                "Send packet checksum changed");
        serial.sendPacketToSerial({false, .1f, .2f, 0});
        require(serial::Serial::sent[1] == 0 && serial::Serial::sent[10] == 0,
                "Inactive packet flags changed");

        feed(serial, 4);
        require(serial.getVisionState().epoch == state.epoch, "Repeated mode changed its epoch");
        feed(serial, 2);
        feed(serial, 4);
        const auto switched = serial.getVisionState();
        require(switched.mode == state.mode && switched.epoch == state.epoch + 2,
                "A->B->A lost a mode transition");
        serial.pollPose(poses);
        require(!serial.poseAt(poses, left_time), "Bounded pose history retained samples beyond its capacity");
        serial.reconnect();
        const auto reconnected = serial.getVisionState();
        require(reconnected.mode == switched.mode && reconnected.epoch == switched.epoch + 1,
                "Reconnect did not invalidate the previous mode version");
        require(!serial.latestPose().valid && !serial.latestPose().sample, "Reconnect retained a valid latest pose");
        feed(serial, 2);
        require(!serial.poseAt(poses, right_time), "Reconnect retained a pose from the previous session");
        feed(serial, 3);
        require(serial.getVisionMode() == SMALL_RUNE_BLUE, "Pose consumer failed to recover after a full queue");
        std::atomic<bool> finished{false};
        std::jthread writer(
            [&]
            {
                for (int i = 0; i < 128; ++i)
                    feed(serial, i % 2, i % 2 ? rotated : Eigen::Quaterniond::Identity());
                finished = true;
            });
        do
        {
            const auto snapshot = serial.latestPose();
            if (snapshot.sample && snapshot.state.mode <= AUTO_AIM_BLUE)
            {
                const auto expected = snapshot.state.mode == AUTO_AIM_BLUE ? rotated : Eigen::Quaterniond::Identity();
                require(snapshot.sample->quaternion.angularDistance(expected) < 1e-6,
                        "Latest pose and mode were read from different publications");
            }
            std::this_thread::yield();
        } while (!finished);
        writer.join();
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
