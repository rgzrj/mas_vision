#include "hardware/camera/camera.hpp"
#include "tests/common/test.hpp"

#include <fstream>

int main()
{
    return tests::run(
        "camera_factory_test",
        []
        {
            tests::TemporaryDirectory temporary;
            const auto                path = temporary.path / "camera.yaml";
            std::ofstream(path) << "camera: {backend: hik, exposuretime: 4000, gain: 15}\n"
                                   "usbcamera: {width: invalid}\n";
            auto hik = hardware::Camera::create(path);
            tests::require(hik && !hik->connected(), "Hik factory opened a device or parsed inactive USB settings");
            std::ofstream(path) << "camera: {backend: usb}\nusbcamera: {device_path: /dev/nonexistent, width: 640}\n";
            auto usb = hardware::Camera::create(path);
            tests::require(usb && !usb->connected(), "USB factory opened a device while constructing");
            for (const auto config : {"camera: {backend: invalid}", "camera: {backend: usb}\nusbcamera: {width: -1}",
                                      "camera: {backend: usb}\nusbcamera: {exposure_time_us: .nan}",
                                      "camera: {backend: usb}\nusbcamera: {transfer_latency_ms: 1e300}"})
            {
                std::ofstream(path) << config;
                bool rejected = false;
                try
                {
                    hardware::Camera::create(path);
                }
                catch (const std::exception &)
                {
                    rejected = true;
                }
                tests::require(rejected, "Invalid camera backend or USB settings were accepted");
            }
        });
}
