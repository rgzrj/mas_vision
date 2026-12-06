#include "hardware/camera/camera.hpp"
#include "tests/common/test.hpp"

#include <atomic>
#include <future>

int main()
{
    return tests::run(
        "latest_frame_slot_test",
        []
        {
            using namespace std::chrono_literals;
            hardware::LatestFrameSlot frames;
            tests::require(frames.read(0ms).frame.empty(), "Empty camera buffer returned a frame");
            cv::Mat    first = cv::Mat::zeros(2, 2, CV_8UC3), second = first.clone();
            const auto now = std::chrono::steady_clock::now();
            frames.publish({first, now, now});
            frames.publish({second, now + 1ms, now + 2ms});
            tests::require(first.u->refcount == 1, "Overwritten camera frame remained referenced");
            const auto latest = frames.read(0ms);
            tests::require(latest.frame.data == second.data && latest.timestamp == now + 1ms &&
                               latest.t_recv == now + 2ms,
                           "Camera buffer did not retain the latest paired frame");
            tests::require(frames.read(0ms).frame.empty(), "Camera frame was consumed twice");

            auto timed = std::async(std::launch::async, [&] { return frames.read(20ms); });
            tests::require(timed.wait_for(1s) == std::future_status::ready && timed.get().frame.empty(),
                           "Empty slot did not return after its timeout");

            std::promise<void> started;
            auto               waiting = std::async(std::launch::async,
                                                    [&]
                                                    {
                                          started.set_value();
                                          return frames.read(5s);
                                                    });
            started.get_future().wait();
            frames.publish({first, now, now});
            tests::require(waiting.wait_for(1s) == std::future_status::ready && waiting.get().frame.data == first.data,
                           "Camera publication did not wake its consumer");

            auto closing = std::async(std::launch::async, [&] { return frames.read(5s); });
            frames.close();
            tests::require(closing.wait_for(1s) == std::future_status::ready && closing.get().frame.empty(),
                           "Camera close did not wake its consumer");
            frames.publish({first, now, now});
            tests::require(frames.read(0ms).frame.empty(), "Closed camera buffer accepted another frame");
            bool rejected = false;
            try
            {
                frames.read(-1ms);
            }
            catch (const std::invalid_argument &)
            {
                rejected = true;
            }
            tests::require(rejected, "Negative camera timeout was accepted");
        });
}
