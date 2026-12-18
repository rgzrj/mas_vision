#include "tests/common/detection.hpp"
#include "auto_aim/debug/armor_debug.hpp"
#include "auto_aim/debug/visualize/detect_debug.hpp"
#include "auto_aim/debug/visualize/pose_debug.hpp"
#include "auto_aim/debug/visualize/track_debug.hpp"
#include "auto_aim/debug/visualize/shoot_debug.hpp"
#include "auto_aim/armor_detector/armor_detector.hpp"
#include "auto_aim/armor_track/armor_track.hpp"
#include "auto_aim/armor_shoot/armor_shoot.hpp"
#include "auto_buff/debug/buff_debug.hpp"
#include "auto_buff/debug/visualize/detect_debug.hpp"
#include "auto_buff/debug/visualize/track_debug.hpp"
#include "auto_buff/debug/visualize/shoot_debug.hpp"
#include "auto_buff/buff_track/track/buff_tracker.hpp"
#include "rm_utils/display/display.hpp"
#include "tests/common/test.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <iostream>
#include <fstream>
#include <atomic>
#include <type_traits>
#include <map>
#include <cmath>

namespace
{
struct Panel
{
    std::string name;
    std::vector<rm_utils::DisplayText> texts;
    std::vector<rm_utils::DisplayPoint> points;
    std::vector<rm_utils::DisplayLine> lines;
};
std::vector<Panel> panels;
std::vector<rm_utils::DisplayView> views;
std::map<std::string, double> series;
std::size_t scalar_calls = 0;
double display_time = -1;
bool draw_image = true, record_values = true;
bool text_contains(const Panel &panel, const std::string &value)
{
    return std::any_of(panel.texts.begin(), panel.texts.end(),
                       [&](const auto &text) { return text.content.find(value) != std::string::npos; });
}
} // namespace

// 只替换显示接收端，执行生产绘制代码，检查原诊断信息而不依赖GPU或Viewer。
namespace rm_utils
{
struct Display::Impl
{
};
Display::Display() : impl_(std::make_unique<Impl>()) {}
Display::~Display() = default;
Display &Display::get_instance()
{
    static Display value;
    return value;
}
void Display::layout(const std::vector<DisplayView> &value, std::span<const unsigned char>)
{
    views = value;
}
void Display::set_time(double seconds) { display_time = seconds; }
void Display::register_layout(const std::string &, const std::vector<DisplayView> &value,
                              std::span<const unsigned char>)
{
    views = value;
}
void Display::select_layout(const std::string &) {}
bool Display::image_due(double, std::optional<double>) const
{
    return true;
}
bool Display::image_due() const { return draw_image; }
bool Display::values_enabled() const { return record_values; }
void Display::points2d(const std::string &, const std::vector<cv::Point2d> &, const std::vector<std::string> &) {}
void Display::point3d(const std::string &, double, double, double) {}
std::string processing_fps_text(double value)
{
    return "Process FPS: " + std::to_string(value);
}
void Display::scalar(const std::string &path, double value)
{
    series[path] = value;
    ++scalar_calls;
}
void Display::end_frame() {}
void Display::cancel_frame() {}
void Display::display_add(const std::string &name, const cv::Mat &, const std::vector<DisplayText> &texts,
                          const std::vector<DisplayPoint> &points, const std::vector<DisplayLine> &lines, int, int)
{
    panels.push_back({name, texts, points, lines});
}
} // namespace rm_utils

int main()
{
    return tests::run(
        "armor_visual_test",
        []
        {
            using tests::require;
            using namespace auto_aim;
            static_assert(std::is_base_of_v<ArmorDebugBase, DetectDebug>);
            static_assert(std::is_base_of_v<ArmorDebugBase, TrackDebug>);
            static_assert(std::is_base_of_v<ArmorDebugBase, PoseDebug>);
            static_assert(std::is_base_of_v<ArmorDebugBase, ShootDebug>);
            DetectDebug detect_view(true);
            TrackDebug track_view(true);
            PoseDebug pose_view(true);
            ShootDebug shoot_view(true);
            const std::filesystem::path root(VISION_SOURCE_DIR);
            tests::TemporaryDirectory temporary;
            auto config                             = YAML::LoadFile((root / "config/auto_aim.yaml").string());
            auto aim                                = config["auto_aim"];
            aim["armor_detector"]["debug"]          = false;
            aim["armor_track"]["armor_track_debug"] = false;
            aim["armor_track"]["armor_pose_debug"]  = false;
            aim["armor_shoot"]["debug"]             = false;
            aim["armor_track"]["plotter_enable"]    = false;
            aim["armor_shoot"]["plotter_enable"]    = false;
            for (const auto *key : {"model_path", "label_path"})
                aim["armor_detector"]["number_params"][key] =
                    std::filesystem::absolute(root / "config" /
                                              aim["armor_detector"]["number_params"][key].as<std::string>())
                        .string();
            const auto path = temporary.path / "auto_aim.yaml";
            std::ofstream(path) << config;
            ArmorPose pose((root / "config/hikcamera.yaml").string());
            pose.set_R_gimbal2world(Eigen::Quaterniond::Identity());
            for (const auto *name : {"1", "3", "base", "outpost"})
            {
                Armor sample{};
                sample.number = name;
                sample.points = pose.reproject_armor({3, 0, 0}, 0, sample.number);
                require(sample.points.size() == 4 && pose.GetArmorPose(sample), "Small armor pose failed");
                require((sample.xyz_in_world - Eigen::Vector3d{3, 0, 0}).norm() < .01,
                        "Small armor pose uses inconsistent physical dimensions");
                const auto projected = pose.reproject_armor(sample.xyz_in_world, sample.ypr_in_world[0], sample.number);
                for (std::size_t i = 0; i < projected.size(); ++i)
                    require(cv::norm(projected[i] - sample.points[i]) < .1, "Pose and debug projection disagree");
            }
            Armor observed{};
            observed.number            = "3";
            observed.confidence        = .9f;
            observed.ratio             = 2;
            observed.side_ratio        = 1;
            observed.rectangular_error = 0;
            observed.points            = pose.reproject_armor({3, 0, 0}, 0, observed.number);
            observed.center            = (observed.points[0] + observed.points[2]) * .5f;
            observed.xyz_in_world      = {3, 0, 0};
            observed.xyz_in_gimbal     = {3, 0, 0};
            const cv::Mat image        = cv::Mat::zeros(480, 640, CV_8UC3);
            const std::vector<LightBar> lights{LightBar(cv::RotatedRect({120, 120}, {8, 40}, 5))};
            std::vector<Armor> armors{observed};
            detect_view.draw(image, armors, lights);
            require(text_contains(panels.back(), "Lights: 1") && panels.back().points.size() >= 6 &&
                        panels.back().lines.size() >= 8,
                    "Detection lost lightbars, corners or counts");
            require(panels.back().name == "HikCamera" &&
                        std::all_of(panels.back().texts.begin(), panels.back().texts.end(),
                                    [](const auto &text) { return text.image_overlay; }),
                    "Base display submission changed window naming or text overlays");
            auto tilted = observed;
            tilted.rectangular_error = 20 * CV_PI / 180.0;
            detect_view.draw(image, {tilted}, lights);
            require(text_contains(panels.back(), "2.00 1.00 20.0 0.90 3 SMALL"),
                    "Detector angular diagnostic is not displayed in degrees");
            const auto before_disable = panels.size();
            ArmorDebugBase &base_debug = detect_view;
            base_debug.set_enabled(false);
            detect_view.draw(image, armors, lights);
            require(!detect_view.enabled() && panels.size() == before_disable,
                    "Base debug switch did not control derived drawing");
            detect_view.set_enabled(true);
            pose_view.draw(image, armors, pose);
            for (const auto *label :
                 {"IMU YPR", "Gimbal XYZ", "Gimbal YPR", "World XYZ", "World YPR", "World YPD", "Reproj Error"})
                require(text_contains(panels.back(), label), "Pose diagnostic missing");
            require(panels.back().lines.size() >= 8, "Pose contours missing");
            require(std::all_of(panels.back().texts.begin(), panels.back().texts.end(),
                                [](const auto &text) { return text.color.a == 255; }),
                    "Pose diagnostics contain transparent text");
            auto diagnostic = observed;
            diagnostic.xyz_in_gimbal = {-1234.56789, .00049, .0049};
            diagnostic.ypr_in_gimbal = {-CV_PI / 2, CV_PI / 4, 0};
            pose_view.draw(image, {diagnostic}, pose);
            require(text_contains(panels.back(), "Gimbal XYZ: [-1234.568, 0.000, 0.005]") &&
                        text_contains(panels.back(), "Gimbal YPR: [-90.00, 45.00, 0.00]"),
                    "Pose values were truncated or radians were displayed as degrees");
            ArmorTrack tracker(path.string(), (root / "config/hikcamera.yaml").string());
            tracker.set_imu_orientation(Eigen::Quaterniond::Identity());
            const auto time  = std::chrono::steady_clock::now();
            const auto ready = tracker.track(armors, time, image);
            require(!ready && tracker.target_state(), "Synthetic sample did not enter tracker warm-up");
            track_view.draw(image, armors, tracker);
            for (const auto *label :
                 {"detecting", "Target: 3", "Updates:", "type: SMALL", "jumped:", "switch:", "armor_num:", "x:", "y:",
                  "z:", "vx:", "vy:", "vz:", "yaw:", "w:", "r02:", "r13:", "h:"})
                require(text_contains(panels.back(), label), "Requested track diagnostic missing");
            for (const auto *id : {"0", "3"})
                require(std::any_of(panels.back().texts.begin(), panels.back().texts.end(),
                                    [&](const auto &t) { return t.content == id; }),
                        "Model board ID missing");
            require(std::any_of(panels.back().lines.begin(), panels.back().lines.end(),
                                [](const auto &l) { return l.color.g == 255 && l.thickness == 3; }) &&
                        std::any_of(panels.back().lines.begin(), panels.back().lines.end(),
                                    [](const auto &l) { return l.color.r == 255 && l.color.g == 0; }),
                    "Selected and other boards lost their distinction");
            const AimPoint point{true, Eigen::Vector4d{3, 0, 0, 0}, true, 0, AimMode::CENTER};
            shoot_view.draw(image, ready, {}, point, pose.Get_R_gimbal2world());
            require(text_contains(panels.back(), "No Target"), "Warm-up model exposed as a shoot target");
            const auto &shoot_texts = panels.back().texts;
            const auto gimbal_text = std::find_if(shoot_texts.begin(), shoot_texts.end(),
                [](const auto &text) { return text.content.starts_with("Gimbal"); });
            const auto no_target = std::find_if(shoot_texts.begin(), shoot_texts.end(),
                [](const auto &text) { return text.content == "No Target"; });
            require(gimbal_text != shoot_texts.end() && no_target != shoot_texts.end() &&
                        no_target->y >= gimbal_text->y + gimbal_text->size,
                    "No Target overlaps the gimbal angles");
            shoot_view.draw(image, tracker.target_state(), {.found = true, .fire_advice = true, .aim_yaw = .1f, .aim_pitch = .2f}, point, pose.Get_R_gimbal2world());
            for (const auto *label : {"Gimbal", "Target", "Diff_yaw", "Diff_pitch", "CENTER", "Dist:", "ArmorID:"})
                require(text_contains(panels.back(), label), "Shoot diagnostic missing");
            shoot_view.draw(image, tracker.target_state(), {.found = true, .fire_advice = true, .aim_yaw = float(-CV_PI / 2), .aim_pitch = float(CV_PI / 4)},
                            point, pose.Get_R_gimbal2world());
            require(text_contains(panels.back(), "Target  yaw:-90.00  pitch:45.00 deg"),
                    "Shoot diagnostics lost numeric precision or angle units");
            Armor outpost            = observed;
            outpost.number           = "outpost";
            outpost.xyz_in_world.z() = .3;
            Target three_plates(outpost, time, .2765, .2765, 0, 3, Eigen::VectorXd::Constant(11, .01));
            require(std::abs(three_plates.armor_xyza_list()[0].z() - .3) < 1e-9, "Outpost M0 height changed");
            const auto labels = temporary.path / "small_labels.txt";
            for (const auto *name : {"1", "base"})
            {
                std::ifstream original(aim["armor_detector"]["number_params"]["label_path"].as<std::string>());
                std::ofstream mapped(labels);
                std::string line;
                while (std::getline(original, line))
                    mapped << name << '\n';
                mapped.close();
                NumberClassifier classifier(aim["armor_detector"]["number_params"]["model_path"].as<std::string>(),
                                            labels.string(), 0);
                Armor small(LightBar(cv::RotatedRect({120, 120}, {8, 40}, 0)),
                            LightBar(cv::RotatedRect({200, 120}, {8, 40}, 0)));
                require(classifier.classify(image, small) == NumberClassifier::RejectReason::PASS &&
                            small.number == name && small.number_img.size() == cv::Size(28, 28),
                        "Small armor class/ROI changed");
            }
            ArmorDetector detector(path.string());
            ArmorShoot shooter(path.string());
            ArmorDebug debug(path);
            panels.clear();
            require(ArmorDebug::enabled_views(config) == 0, "Disabled YAML flags enabled a view");
            auto empty        = detector.ArmorDetect(image);
            const auto absent = tracker.track(empty, time + std::chrono::milliseconds(20), image);
            const auto absent_aim = shooter.shoot(absent, time, Eigen::Matrix3d::Identity(), time);
            debug.draw(time, image, detector, ArmorDebug::Tracking{tracker, shooter, absent, absent_aim, empty});
            require(panels.empty(), "Disabled module debug generated a panel");
            aim["armor_detector"]["debug"]          = true;
            aim["armor_track"]["armor_track_debug"] = true;
            aim["armor_track"]["armor_pose_debug"]  = true;
            aim["armor_shoot"]["debug"]             = true;
            std::ofstream(path) << config;
            ArmorDetector on_detector(path.string());
            ArmorTrack on_tracker(path.string(), (root / "config/hikcamera.yaml").string());
            ArmorShoot on_shooter(path.string());
            ArmorDebug on_debug(path);
            const auto mask = ArmorDebug::enabled_views(config);
            ArmorDebug::configure_layout(mask, false);
            require(mask == 15 && views.size() == 4, "YAML layout lost a requested view");
            panels.clear();
            empty             = on_detector.ArmorDetect(image);
            const auto target = on_tracker.track(empty, time, image);
            const auto packet = on_shooter.shoot(target, time, Eigen::Matrix3d::Identity(), time);
            require(panels.empty(), "Algorithm computation implicitly submitted a panel");
            on_debug.draw(time, image, on_detector,
                           ArmorDebug::Tracking{on_tracker, on_shooter, target, packet, empty});
            static_assert(std::is_same_v<std::remove_cv_t<decltype(packet)>, AimResult>);
            require(panels.size() == 4 && text_contains(panels[0], "Armors: 0") &&
                        text_contains(panels.back(), "No Target"),
                    "Unified drawing did not submit each enabled stage");
            panels.clear();
            on_debug.draw(time, image, on_detector);
            require(panels.size() == 4 && text_contains(panels[1], "Pose unavailable"),
                    "Missing pose did not preserve detection and clear downstream views");
            panels.clear();
            on_debug.disable();
            empty = on_detector.ArmorDetect(image);
            const auto disabled_target = on_tracker.track(empty, time, image);
            const auto disabled_aim = on_shooter.shoot(disabled_target, time, Eigen::Matrix3d::Identity(), time);
            on_debug.draw(time, image, on_detector,
                           ArmorDebug::Tracking{on_tracker, on_shooter, disabled_target, disabled_aim, empty});
            require(panels.empty(), "Replay display=false failed to suppress direct module drawing");
            TrackDebug::plot(three_plates);
            ShootDebug::plot({.found = true, .fire_advice = true, .aim_yaw = .1f, .aim_pitch = .2f});
            const auto before_status = scalar_calls;
            ArmorDebug status_debug(path);
            status_debug.draw(time, image, on_detector);
            require(panels.size() == 4 && text_contains(panels.back(), "Pose unavailable"),
                    "Missing pose retained old panels");
            require(scalar_calls > before_status, "Unavailable state did not clear derived curve data");
            require(series.at("armor/track/valid") == 0 && std::isnan(series.at("armor/track/position/x_m")) &&
                        std::isnan(series.at("armor/track/covariance/0")),
                    "Unavailable state retained old track curves");
            require(series.at("armor/shoot/angles/yaw_rad") == 0 && series.at("armor/shoot/angles/pitch_rad") == 0 &&
                        series.at("armor/shoot/state/fire") == 0,
                    "Unavailable state retained old aim or fire state");
            detect_view.draw(image, armors, lights);
            status_debug.mode_unavailable(time);
            require(series.at("armor/detect/count/armors") == 0 && series.at("armor/detect/count/lights") == 0,
                    "Inactive mode retained old detector counts");
            const auto panel_count = panels.size();
            const auto switched_at = std::chrono::steady_clock::time_point(std::chrono::seconds(42));
            ArmorDebug mode_debug(path);
            mode_debug.mode_unavailable(switched_at);
            require(display_time == 42 && panels.size() == panel_count &&
                        series.at("armor/track/valid") == 0 &&
                        std::isnan(series.at("armor/track/position/x_m")),
                    "Mode deactivation used an old timestamp, redrew an image or retained track values");
            panels.clear();
            {
                static_assert(std::is_base_of_v<auto_buff::BuffDebugBase, auto_buff::DetectDebug>);
                static_assert(std::is_base_of_v<auto_buff::BuffDebugBase, auto_buff::TrackDebug>);
                static_assert(std::is_base_of_v<auto_buff::BuffDebugBase, auto_buff::ShootDebug>);
                tests::FrameDetector detector(tests::traditional_config("red", YAML::Load("debug: true")));
                auto &result = detector.observation;
                result.markers.push_back({{40, 50}, .9, auto_buff::EnemyColor::RED, true});
                auto_buff::Board ring;
                ring.color      = auto_buff::EnemyColor::RED;
                ring.appearance = auto_buff::Appearance::single_ring;
                result.boards.push_back(ring);
                const auto detection = tests::detect(detector, image, 2, auto_buff::RuneMode::big);
                auto_buff::DetectDebug(true).draw(detection.observation, image);
                require(detection.observation.boards.empty() && panels.size() == 1 && text_contains(panels.front(), "boards=0"),
                        "Detector drew before mode filtering");
                require(std::count_if(panels.front().texts.begin(), panels.front().texts.end(),
                                      [](const auto &text) { return text.image_overlay; }) == 3 &&
                            std::any_of(panels.front().texts.begin(), panels.front().texts.end(),
                                        [](const auto &text) {
                                            return text.content.starts_with("R: ") && !text.image_overlay;
                                        }),
                        "Target labels expanded the detect HUD background over the image");
                const auto buff_config = temporary.path / "buff_shoot.yaml";
                std::ofstream(buff_config) << "auto_buff: {detect: {common: {debug: true}}, track: {debug: true, "
                                              "lost_timeout_s: 1.5, prediction_seconds: 0.1}, shoot: {debug: true}}\n";
                auto_buff::RmcsTracker rune(buff_config, root / "config/hikcamera.yaml");
                const auto track = rune.update(detection.observation, 2);
                auto_buff::RuneShooter fire(buff_config);
                auto_buff::BuffDebug buff_debug(buff_config, false);
                const auto aimed = fire.shoot(track, time);
                require(panels.size() == 1, "Buff computation implicitly drew a frame");
                panels.clear();
                buff_debug.draw(time, image, detection.observation, auto_buff::BuffDebug::Tracking{track, aimed});
                require(panels.size() == 3 && panels[1].name == "track" && panels[2].name == "shoot",
                        "Unified buff drawing did not submit all three stages");
                panels.clear();
                buff_debug.draw(time, image, detection.observation);
                require(panels.size() == 3 && text_contains(panels[1], "Pose unavailable"),
                        "Missing buff pose did not preserve detection and clear downstream views");
                const auto count = panels.size();
                buff_debug.disable();
                const auto disabled_detection = tests::detect(detector, image, 3);
                rune.update(detection.observation, 3);
                fire.shoot(track, time);
                buff_debug.draw(time, image, disabled_detection.observation);
                require(panels.size() == count, "Disabled buff debug still drew a frame");
                // 模型投影依特征 ID 连线，不按观测向量排列；替代已删除的视频标注检查。
            auto_buff::TrackResult overlay;
            overlay.initialized = true;
            overlay.predicted = {{3, {350, 420}}, {0, {480, 270}}, {5, {680, 210}},
                                 {2, {280, 210}}, {1, {480, 80}}, {4, {610, 420}}};
            auto_buff::TrackDebug track_view(true);
            track_view.draw(overlay, image);
            require(panels.back().lines.size() == 6 && panels.back().lines[0].x1 == 480 &&
                        panels.back().lines[0].y1 == 80 && panels.back().lines[0].x2 == 280 &&
                        panels.back().lines[0].y2 == 210, "Buff polygon did not follow feature IDs");
            overlay.predicted[0].feature_id = 2;
            track_view.draw(overlay, image);
            require(panels.back().lines.empty(), "Duplicate feature IDs produced a misleading polygon");
            auto_buff::BuffDebug status_debug(buff_config, false);
            status_debug.mode_unavailable(time);
                require(series.at("track/ready") == 0 && std::isnan(series.at("track/ekf/x_m")) &&
                            series.at("shoot/fire_advice") == 0 && std::isnan(series.at("shoot/yaw_rad")),
                        "Invalid buff state retained old curves or firing advice");

                // SDL只准备采样帧的图元；Rerun在图像跳过时仍保留数值。
                const auto draw_stages = [&]
                {
                    detect_view.draw(image, armors, lights);
                    track_view.draw(overlay, image);
                    auto_aim::TrackDebug(true).draw(image, armors, tracker);
                    pose_view.draw(image, armors, pose);
                    auto_buff::ShootDebug(true).draw(track, {}, image);
                    auto_aim::ShootDebug(true).draw(image, {}, {}, point, pose.Get_R_gimbal2world());
                    auto_buff::DetectDebug(true).draw(detection.observation, image);
                };
                auto before_panels = panels.size();
                const auto before_values = scalar_calls;
                draw_image = record_values = false;
                draw_stages();
                auto_buff::DetectDebug::clear();
                auto_buff::TrackDebug::clear();
                auto_buff::ShootDebug::clear();
                auto_aim::DetectDebug::clear();
                auto_aim::TrackDebug::clear();
                auto_aim::ShootDebug::clear();
                require(panels.size() == before_panels && scalar_calls == before_values,
                        "Sampled-out SDL frame still submitted images or Rerun numbers");
                draw_image = true;
                draw_stages();
                require(panels.size() == before_panels + 7 && scalar_calls == before_values,
                        "SDL lost a debug window or submitted Rerun values");
                before_panels = panels.size();
                draw_image = false;
                record_values = true;
                draw_stages();
                require(panels.size() == before_panels && scalar_calls > before_values,
                        "Rerun image sampling suppressed curves or prepared an image");
                draw_image = true;
            }
        });
}
