#include "auto_buff/buff_track/track/buff_tracker.hpp"
#include "auto_buff/buff_track/track/rune_model.hpp"
#include "auto_buff/buff_track/rune_geometry.hpp"
#include "auto_buff/buff_track/rune_projection.hpp"
#include "tests/common/synthetic_rune.hpp"
#include "tests/common/test.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>

using namespace auto_buff;
using tests::require;
using tests::synthetic;

int main() {
    return tests::run("buff_track_test", [] {
        tests::TemporaryDirectory directory;
        const auto temporary = directory.path;
        auto camera = temporary / "camera.yaml";
        std::ofstream(camera) << "calibration: {"
                                 "camera_matrix: [900,0,480,0,900,270,0,0,1], distort_coeffs: [0,0,0,0,0]}\n"
                                 "handeye_calibration: {R_camera2gimbal: [0,0,1,-1,0,0,0,-1,0], "
                                 "t_camera2gimbal: [0,0,0], R_gimbal2imubody: [1,0,0,0,1,0,0,0,1]}\n";
        auto hik = temporary / "hikcamera.yaml";
        std::ofstream(hik) << "camera: {exposuretime: 4000, gain: 15}\n"
                              "calibration: {camera_matrix: "
                              "[900,0,480,0,900,270,0,0,1], distort_coeffs: [0,0,0,0,0]}\n"
                              "handeye_calibration: {R_camera2gimbal: [0,0,1,-1,0,0,0,-1,0], "
                              "t_camera2gimbal: [0.1,0.2,0.3], R_gimbal2imubody: [1,0,0,0,1,0,0,0,1]}\n";
        const cv::Mat image = cv::Mat::zeros(540, 960, CV_8UC3);
        std::array<double, 9> k{900, 0, 480, 0, 900, 270, 0, 0, 1};
        const auto track_config = temporary / "auto_buff.yaml";
        std::ofstream(track_config) << "auto_buff: {track: {lost_timeout_s: 1.5, prediction_seconds: 0.1}}\n";
        auto_buff::RmcsTracker calibrated_tracker(track_config, hik);
        const auto calibrated = calibrated_tracker.update(
            synthetic(0, k, Eigen::Quaterniond::Identity(), Eigen::Vector3d(.1, .2, .3)), 0);
        require(calibrated.initialized &&
                    cv::norm(cv::Vec3d(calibrated.state.x - 5, calibrated.state.y, calibrated.state.z)) < .05,
                "Optical-to-RMCS handeye conversion changed");
        // 无效相机输入触发的 OpenCV 异常必须能越过模型/投影边界，由上层处理。
        {
            bool propagated = false;
            try
            {
                auto_buff::RuneModel model({}, cv::Mat::eye(1, 1, CV_64F), cv::Mat::zeros(1, 5, CV_64F),
                                           Eigen::Isometry3d::Identity(), {Eigen::Vector3d(0, 0, 5), 0, 0, {}, {}}, {});
            }
            catch (const cv::Exception &)
            {
                propagated = true;
            }
            require(propagated, "Projection exception did not propagate through RuneModel construction");
        }
        {
            const auto projection = auto_buff::project_rune_geometry(
                Eigen::Vector3d{0.0, 0.0, std::numeric_limits<double>::infinity()}, 0.0, 0.0,
                {}, {}, Eigen::Isometry3d::Identity());
            require(std::ranges::none_of(projection.visible, [](bool value) { return value; }),
                    "Nonfinite camera points were marked visible");
        }
        {
            // 大创新的 R 校正将板位推至近裁剪面后；后续板观测不能按零增益续期。
            cv::Mat intrinsic                = (cv::Mat_<double>(3, 3) << 900, 0, 480, 0, 900, 270, 0, 0, 1);
            cv::Mat distortion               = cv::Mat::zeros(1, 5, CV_64F);
            Eigen::Isometry3d T_camera2world = Eigen::Isometry3d::Identity();
            T_camera2world.linear()          = rune_face_to_world(0);
            const auto initial_projection    = project_rune_geometry(
                Eigen::Vector3d{0.21, 0.01, 0.01}, 0.0, 0.0, intrinsic, distortion, T_camera2world);
            const auto icon_pixel  = initial_projection.points_in_image[0];
            const auto board_pixel = initial_projection.points_in_image[1];
            require(initial_projection.visible[0] && initial_projection.visible[1],
                    "Visibility fixture starts behind camera");
            RuneConfig config;
            config.gate_threshold = 1e15; // 允许极端创新进入顺序校正，专门验证可见性边界。
            RuneModel model(config, intrinsic, distortion, T_camera2world,
                            {Eigen::Vector3d(0.21, 0.01, 0.01), 0, 0,
                             {icon_pixel.x(), icon_pixel.y()}, {board_pixel.x(), board_pixel.y()}},
                            {});
            model.predict(0.02, rm_utils::Timestamp{} + std::chrono::milliseconds(20), T_camera2world);
            RuneIcon icon{};
            icon.center = {480 + 100 * (icon_pixel.x() - 480), 270 + 100 * (icon_pixel.y() - 270)};
            RuneBullseye board{};
            board.center = {board_pixel.x(), board_pixel.y()};
            board.active = false;
            require(!model.correct(std::array{icon}, std::array{board}),
                    "Invisible board was counted as a pending-board correction");
            const auto &matched         = model.association().matched;
            const auto state            = model.state();
            const auto after_projection = project_rune_geometry(
                state.center_in_world(), state.face_yaw, state.rotation_angle, intrinsic, distortion, T_camera2world);
            require(!after_projection.visible[1] && matched.size() == 1 && matched.front().feature_id == 0,
                    "Invisible board remained in accepted observations");
            require(state.update_count == 0 &&
                        std::ranges::none_of(state.inactive, [](bool value) { return value; }),
                    "Invisible correction entered fitting or extended blade validity");
        }
        {
            auto_buff::RmcsTracker probe(track_config, camera);
            probe.set_imu_orientation(Eigen::Quaterniond::Identity());
            probe.reset();
            require(!probe.update({}, 0).q_gimbal2world, "Explicit reset retained an unconsumed pose");
            probe.set_imu_orientation(Eigen::Quaterniond::Identity());
            bool rejected = false;
            try {
                (void)probe.update({}, -1);
            } catch (const std::runtime_error &) {
                rejected = true;
            }
            require(rejected && !probe.update({}, .02).q_gimbal2world,
                    "Rejected frame leaked its pose to the next update");
            // 时间跳变在 update 内部重置模型，仍须保留本帧已配对的姿态。
            probe.set_imu_orientation(Eigen::Quaterniond::Identity());
            require(probe.update({}, 2).q_gimbal2world.has_value(),
                    "Internal reset discarded the current frame pose");
            require(!probe.update({}, 2.02).q_gimbal2world,
                    "Internal reset caused a frame pose to be consumed twice");
        }
        auto_buff::RmcsTracker tracker(track_config, camera);
        auto only_single = synthetic(0, k);
        for (auto &b : only_single.boards)
            b.appearance = auto_buff::Appearance::single_ring;
        require(!tracker.update(only_single, 0).initialized,
                "Single rings must not initialize a pose");
        auto clipped_seed = synthetic(.02, k);
        clipped_seed.boards[0].features_valid = false;
        require(!tracker.update(clipped_seed, .02).initialized,
                "Clipped endpoints must not seed PnP");
        auto unobserved_r = synthetic(.025, k);
        unobserved_r.markers[0].observed = false;
        require(!tracker.update(unobserved_r, .025).initialized,
                "Unobserved R must not seed PnP");
        tracker.reset();
        auto neutral_r = synthetic(.03, k);
        neutral_r.markers[0].color = auto_buff::EnemyColor::UNKNOWN;
        const auto neutral_state = tracker.update(neutral_r, .03);
        require(neutral_state.initialized, "Neutral R must initialize from the filtered observation");
        auto neutral_update = synthetic(.04, k);
        neutral_update.markers[0].color = auto_buff::EnemyColor::UNKNOWN;
        require(tracker.update(neutral_update, .04).observed,
                "Neutral R or selected board disappeared after initialization");
        tracker.reset();
        auto multiple_r = synthetic(.04, k);
        // A high glyph score must not hide the lower-scored geometrically correct
        // R.
        multiple_r.markers.insert(multiple_r.markers.begin(), auto_buff::RuneIcon{{80, 60}, 2, auto_buff::EnemyColor::RED, true});
        const auto multi_state = tracker.update(multiple_r, .04);
        require(multi_state.initialized && cv::norm(cv::Vec3d(multi_state.state.x - 5, multi_state.state.y,
                                                              multi_state.state.z)) < .05,
                "Higher-scored false R suppressed the correct PnP candidate");
        tracker.reset();
        auto_buff::TrackResult state;
        std::size_t count_before_occlusion = 0;
        double angle_before_occlusion = 0;
        for (int i = 0; i <= 225; ++i) {
            double time = i / 50.;
            auto_buff::RuneObservation input = synthetic(time, k);
            if (i >= 100 && i < 104)
                input = {}; // Occlusion must predict, not inject held measurements.
            state = tracker.update(input, time);
            require(state.initialized, "RMCS failed known-calibration initialization/tracking");
            require(std::abs(state.ekf.state[0] - state.state.x) < 1e-10 &&
                        std::abs(state.ekf.state[4] - state.state.rotation_angle) < 1e-10 &&
                        std::abs(state.ekf.state[5] - state.state.face_yaw) < 1e-10,
                    "EKF snapshot order differs from the posterior state");
            require(std::ranges::all_of(state.ekf.variance, [](double p) { return std::isfinite(p) && p >= 0; }),
                    "EKF covariance display contains invalid variances");
            if (i == 99) {
                count_before_occlusion = state.state.update_count;
                angle_before_occlusion = state.state.rotation_angle;
            }
            if (i >= 100 && i < 104) {
                require(!state.observed && state.matched.empty(), "Occlusion became a fake observation");
                require(state.state.update_count == count_before_occlusion,
                        "Prediction-only frames entered motion fitting");
                require(state.state.rotation_angle > angle_before_occlusion,
                        "Occlusion stopped time prediction");
            }
        }
        require(cv::norm(cv::Vec3d(state.state.x - 5, state.state.y, state.state.z)) < .05,
                "RMCS center estimate regressed");
        require(std::abs(state.state.rotation_speed - .8) < .08, "Media-time angular speed is wrong");
        require(state.ready, "RMCS warmup used wall time instead of media time");
        require(state.future.size() == 5, "RMCS must predict all five board slots");
        // 相机转动、手眼有平移且 IMU 基不同，空间神符中心仍应固定在已知世界位置。
        const auto moving_camera = temporary / "moving_camera.yaml";
        std::ofstream(moving_camera) << "calibration: {camera_matrix: "
                                        "[900,0,480,0,900,270,0,0,1], distort_coeffs: [0,0,0,0,0]}\n"
                                        "handeye_calibration:\n"
                                        "  R_camera2gimbal: [0,0,1,-1,0,0,0,-1,0]\n"
                                        "  t_camera2gimbal: [0.1,0.02,0.03]\n"
                                        "  R_gimbal2imubody: [0,1,0,-1,0,0,0,0,1]\n";
        const auto moving_config = temporary / "moving_buff.yaml";
        std::ofstream(moving_config) << "auto_buff: {track: {lost_timeout_s: 0.5, prediction_seconds: 0.1}}\n";
        auto_buff::RmcsTracker moving_tracker(moving_config, moving_camera);
        const Eigen::Quaterniond basis(Eigen::AngleAxisd(-std::numbers::pi / 2, Eigen::Vector3d::UnitZ()));
        auto_buff::TrackResult moving_state;
        for (int i = 0; i <= 225; ++i) {
            const double time = i / 50.;
            const Eigen::Quaterniond gimbal =
                Eigen::AngleAxisd(.12 * std::sin(time), Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(.04 * std::cos(time), Eigen::Vector3d::UnitY());
            const Eigen::Vector3d translation = gimbal * Eigen::Vector3d(.1, .02, .03);
            moving_tracker.set_imu_orientation(basis * gimbal * basis.conjugate());
            moving_state = moving_tracker.update(synthetic(time, k, gimbal, translation), time);
            require(moving_state.initialized, "Dynamic handeye failed to initialize or track");
            require(moving_state.q_gimbal2world && moving_state.q_gimbal2world->angularDistance(gimbal) < 1e-8,
                    "Shoot display lost the exposure-paired gimbal orientation");
            require(cv::norm(cv::Vec3d(moving_state.state.x - 5, moving_state.state.y,
                                       moving_state.state.z)) < .05,
                    "Camera motion leaked into the world rune center");
        }
        require(std::abs(moving_state.state.rotation_speed - .8) < .08,
                "Camera motion corrupted the fitted rune speed");
        require(!moving_tracker.update({}, 4.52).q_gimbal2world,
                "Shoot display reused the previous frame's gimbal observation");
        auto future = synthetic(4.6, k);
        double worst = 0;
        for (const auto &p : state.future) {
            double best = 1e9;
            for (const auto &b : future.boards)
                best = std::min(best, cv::norm(b.center - cv::Point2d(p.point.x, p.point.y)));
            worst = std::max(worst, best);
        }
        require(worst < 3, "RMCS future pixels disagree with the known motion");
        auto clipped_update = synthetic(4.52, k);
        clipped_update.boards[0].features_valid = false;
        auto updated = tracker.update(clipped_update, 4.52);
        require(updated.initialized &&
                    std::ranges::any_of(updated.matched,
                                        [&](const auto &p) {
                                            return p.feature_id > 0 &&
                                                   cv::norm(cv::Point2d(p.point.x, p.point.y) -
                                                            clipped_update.boards[0].center) < 1;
                                        }),
                "An initialized RMCS tracker discarded a valid clipped-ring center");
        require(!tracker.update({}, 6.1).initialized, "Lost tracker failed to reset");
        require(tracker.update(synthetic(6.2, k), 6.2).initialized, "RMCS failed reacquisition");
        // 纯观测入口负责时间校验；图像分辨率由 traditional_check 的检测边界验证。
        for (const double invalid_time : {-1.0, std::numeric_limits<double>::infinity(),
                                          std::numeric_limits<double>::quiet_NaN()}) {
            bool rejected = false;
            try {
                (void)tracker.update({}, invalid_time);
            } catch (const std::runtime_error &) {
                rejected = true;
            }
            require(rejected, "Invalid tracker timestamp was accepted");
        }
        const auto after_invalid = tracker.update(synthetic(6.3, k), 6.3);
        require(after_invalid.initialized && after_invalid.observed,
                "Rejected timestamp corrupted the existing tracking state");
        // 颜色由检测层按 mode 过滤；track 对观测颜色无感，换色由调度层 reset() 重新初始化。
        auto mixed = synthetic(6.4, k);
        for (auto &board : mixed.boards)
            board.color = auto_buff::EnemyColor::BLUE; // 红蓝同帧：R 保持红色，板已换蓝。
        const auto mixed_state = tracker.update(mixed, 6.4);
        require(mixed_state.initialized && mixed_state.observed &&
                    std::ranges::any_of(mixed_state.matched, [](const auto &p) { return p.feature_id > 0; }),
                "Mixed-color observation reset or color-filtered the color-agnostic tracker");
        auto blue = synthetic(6.42, k);
        for (auto &marker : blue.markers)
            marker.color = auto_buff::EnemyColor::BLUE;
        for (auto &board : blue.boards)
            board.color = auto_buff::EnemyColor::BLUE;
        tracker.reset(); // 等价于实机 BuffPipeline::reset(blue) / 回放 modules.reset()。
        const auto reinitialized = tracker.update(blue, 6.42);
        require(reinitialized.initialized && reinitialized.observed && reinitialized.state.update_count == 0,
                "Color switch driven by reset() failed to reinitialize from blue observations");
        std::cout << "RMCS: known 3D geometry, 0.8 rad/s, occlusion, replay "
                     "warmup, prediction, reacquisition and color-agnostic reset passed.\n";
    });
}
