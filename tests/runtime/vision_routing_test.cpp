#include "runtime/command/vision_command.hpp"

#include <atomic>
#include <iostream>
#include <thread>
#include <stdexcept>

int main()
{
    try
    {
        const auto require = [](bool value, const char *message)
        {
            if (!value) throw std::runtime_error(message);
        };
        using namespace std::chrono_literals;
        using runtime::VisionCommand;
        VisionCommand commands;
        commands.update({SMALL_RUNE_RED, commands.state().epoch + 1});
        const auto old = commands.state();
        require(commands.submit(old, VisionCommand::Clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = .1f, .target_pitch = .2f}), "Valid result rejected");
        std::atomic<bool> switched{false}, accepted{true};
        std::thread       delayed(
            [&]
            {
                while (!switched.load())
                    std::this_thread::yield();
                accepted = commands.submit(old, VisionCommand::Clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = 9, .target_pitch = 9});
            });
        commands.update({BIG_RUNE_RED, commands.state().epoch + 1});
        switched = true;
        delayed.join();
        require(!accepted, "Old in-flight result crossed a mode switch");
        require(!commands.packet(VisionCommand::Clock::now()).found, "Switch retained the previous command");
        commands.update({SMALL_RUNE_RED, commands.state().epoch + 1});
        require(!commands.submit(old, VisionCommand::Clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = 1, .target_pitch = 1}),
                "A->B->A accepted an old epoch");
        const auto current = commands.state();
        require(commands.submit(current, VisionCommand::Clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}),
                "Could not seed last command angles");
        commands.update(current);
        require(commands.packet(VisionCommand::Clock::now()).found, "Unchanged state cleared the command");
        require(!commands.clear(old), "Old frame cancelled the current command");
        require(commands.packet(VisionCommand::Clock::now()).found, "Current command was cleared by old frame");
        require(commands.clear(current), "Could not clear current command");
        const auto cleared = commands.packet(VisionCommand::Clock::now());
        require(!cleared.found && !cleared.fire_advice && cleared.target_yaw == .25f && cleared.target_pitch == -.5f &&
                    cleared.yaw_feedforward == 0 && cleared.pitch_feedforward == 0,
                "Clearing a command copied zero angles or kept the command active");

        require(commands.submit(current, VisionCommand::Clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = 1, .target_pitch = 1}),
                "Current epoch rejected");
        const auto expired = commands.packet(VisionCommand::Clock::now() + 101ms);
        require(!expired.found && !expired.fire_advice, "Camera silence retained a firing command");
        require(!commands.submit(current, VisionCommand::Clock::now() - 101ms, {.found = 1, .fire_advice = 1, .target_yaw = 1, .target_pitch = 1}),
                "Stale frame accepted");
        require(!commands.submit(current, VisionCommand::Clock::now() + 1s, {}), "Future timestamp accepted");
        const auto last_angles = commands.packet(VisionCommand::Clock::now());
        require(commands.submit(current, VisionCommand::Clock::now(), {.found = 0, .fire_advice = 1, .target_yaw = 0, .target_pitch = 0}),
                "No-target result rejected");
        const auto no_target = commands.packet(VisionCommand::Clock::now());
        require(!no_target.found && !no_target.fire_advice && no_target.target_yaw == last_angles.target_yaw &&
                    no_target.target_pitch == last_angles.target_pitch,
                "No-target result changed the last angles or retained fire");

        require(commands.submit(current, VisionCommand::Clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}),
                "Could not seed command before pose loss");
        const auto no_pose = commands.packet(VisionCommand::Clock::now(), false);
        require(!no_pose.found && !no_pose.fire_advice && no_pose.target_yaw == .25f && no_pose.target_pitch == -.5f &&
                    no_pose.yaw_feedforward == 0 && no_pose.pitch_feedforward == 0,
                "Pose loss retained firing or changed the last angles");
        require(!commands.packet(VisionCommand::Clock::now(), true).found, "Pose recovery revived an invalid command");

        const auto before_reconnect = commands.state();
        commands.update({before_reconnect.mode, before_reconnect.epoch + 1});
        require(!commands.submit(before_reconnect, VisionCommand::Clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = 1, .target_pitch = 1}),
                "Reconnect accepted an old command");

        const auto version = commands.state();
        const auto seed_command = [&]
        {
            require(commands.submit(version, VisionCommand::Clock::now(), {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}),
                    "Cannot seed command for frame validation");
        };
        const auto require_invalidated = [&]
        {
            const auto packet = commands.packet(VisionCommand::Clock::now());
            require(!packet.found && !packet.fire_advice && packet.target_yaw == .25f && packet.target_pitch == -.5f,
                    "Frame validation did not revoke control while preserving angles");
        };
        runtime::FrameContext frame;
        frame.state = before_reconnect;
        frame.camera.timestamp = VisionCommand::Clock::now() - 2s;
        seed_command();
        require(!commands.validate_frame(frame), "Old frame passed prevalidation");
        require(commands.packet(VisionCommand::Clock::now()).found,
                "Old expired frame revoked the new version's command");

        frame.state = version;
        require(!commands.validate_frame(frame), "Expired current frame passed prevalidation");
        require_invalidated();
        seed_command();
        frame.camera.timestamp = VisionCommand::Clock::now() + 1s;
        require(!commands.validate_frame(frame), "Future frame passed prevalidation");
        require_invalidated();
        for (const auto timeout : {0ms, -1ms})
        {
            bool rejected = false;
            try { VisionCommand invalid(timeout); }
            catch (const std::invalid_argument &) { rejected = true; }
            require(rejected, "Nonpositive command timeout accepted");
        }

        // 发送端在精确截止点即失效，与帧验收的半开有效区间一致。
        const auto exposure = VisionCommand::Clock::now();
        require(commands.submit(version, exposure, {.found = 1, .fire_advice = 1, .target_yaw = .25f, .target_pitch = -.5f}), "Cannot seed deadline check");
        require(commands.packet(exposure + 100ms - VisionCommand::Clock::duration{1}).found,
                "Command expired before its deadline");
        require(!commands.packet(exposure + 100ms).found, "Command remained valid at its exact deadline");

        seed_command();
        frame.camera.timestamp = VisionCommand::Clock::now();
        require(commands.validate_frame(frame), "Fresh current frame rejected by prevalidation");
        require(commands.packet(VisionCommand::Clock::now()).found, "Valid precheck revoked an active command");
        commands.update({version.mode, version.epoch + 1});
        require(!commands.submit(frame.state, frame.camera.timestamp, {.found = 1, .fire_advice = 1, .target_yaw = 9, .target_pitch = 9}),
                "Successful precheck bypassed final version acceptance");

        std::cout << "Vision routing and stale-command checks passed\n";
        return 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
