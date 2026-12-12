#include "auto_buff/buff_track/pose/rune_pose.hpp"
#include "auto_buff/buff_track/pose/rune_camera.hpp"
#include "auto_buff/buff_track/pose/rune_projection.hpp"
#include "auto_buff/buff_track/pose/big_activated.hpp"
#include "auto_buff/buff_track/track/buff_tracker.hpp"
#include "auto_buff/buff_detect/yolo/observation/pose_output.hpp"
#include "auto_buff/buff_detect/yolo/pixels/pixel_geometry.hpp"
#include "auto_buff/buff_detect/yolo/timing.hpp"
#include "rm_utils/algorithm/math_tools.hpp"
#include "rm_utils/algorithm/orientation.hpp"
#include "tests/common/synthetic_rune.hpp"
#include "tests/common/test.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <numbers>

static void check_big_activated(const std::filesystem::path &camera_yaml, const std::filesystem::path &track_config)
{
    using namespace auto_buff;
    using tests::require;
    for (int scenario = 0; scenario < 5; ++scenario)
    {
        cv::Mat intrinsic(3, 3, CV_64F, const_cast<double *>(tests::intrinsics.data()));
        const std::array<double, 5> coefficients =
            scenario == 0 ? std::array<double, 5>{} : std::array<double, 5>{.08, -.02, .002, -.001, 0};
        cv::Mat distortion(1, 5, CV_64F, const_cast<double *>(coefficients.data()));

        const double face_yaw                 = scenario == 0 ? 0. : .18;
        const Eigen::Matrix3d camera_zero     = rune_face_to_world(0);
        const Eigen::Matrix3d camera_rotation = (scenario == 0 ? Eigen::Matrix3d::Identity()
                                                               : (Eigen::AngleAxisd(.04, Eigen::Vector3d::UnitZ()) *
                                                                  Eigen::AngleAxisd(-.03, Eigen::Vector3d::UnitY()))
                                                                     .toRotationMatrix()) *
                                                camera_zero;
        const Eigen::Vector3d camera_origin = scenario == 0 ? Eigen::Vector3d::Zero() : Eigen::Vector3d(.1, -.03, .04);
        Eigen::Isometry3d camera_transform  = Eigen::Isometry3d::Identity();
        camera_transform.linear()           = camera_rotation;
        camera_transform.translation()      = camera_origin;
        const Eigen::Vector3d center(5, 0, 0);
        const Eigen::Matrix3d rune_rotation = rune_face_to_world(face_yaw);
        const double phase                  = scenario == 2 ? -1.2 : .3;
        const auto project                  = [&](const Eigen::Vector3d &local, double angle)
        {
            const Eigen::Vector3d world =
                center + rune_rotation * (Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()) * local);
            const Eigen::Vector3d position = camera_rotation.transpose() * (world - camera_origin);
            std::vector<cv::Point2d> pixels;
            cv::projectPoints(std::vector<cv::Point3d>{{position.x(), position.y(), position.z()}}, cv::Vec3d{},
                              cv::Vec3d{}, intrinsic, distortion, pixels);
            return pixels[0];
        };
        const auto icon = project({0, 0, -.1}, 0);
        auto_buff::RuneBullseye pending{};
        pending.center = cv::Point2d(project({0, -.7, 0}, phase));
        constexpr std::array<std::array<double, 3>, 4> tips{
            {{{0, -.85, 0}}, {{-.15, -.7, 0}}, {{0, -.55, 0}}, {{.15, -.7, 0}}}};
        for (int i = 0; i < 4; ++i)
            pending.corners[i] = cv::Point2d(project(Eigen::Vector3d(tips[i].data()), phase));
        const std::vector<auto_buff::RuneBullseye> boards{pending};
        const RunePose pose{center, face_yaw, phase, icon, pending.center};

        struct RenderedArm
        {
            PoseDetection raw;
            LightArm observation;
        };
        // Render a filled physical silhouette independently of the production model point array.
        const auto render_arm = [&](double angle, cv::Mat &image)
        {
            PoseDetection raw;
            raw.state = 2;
            raw.score = .95;
            raw.valid.fill(true);
            raw.point_scores.fill(.99);
            raw.points = {{project({-.16, -.32, -.0111}, angle), project({-.06, -.164, -.0111}, angle), icon,
                           project({.06, -.164, -.0111}, angle), project({.16, -.32, -.0111}, angle)}};
            const std::array<cv::Point2d, 12> silhouette{{{-.068, .15394},
                                                          {.068, .15394},
                                                          {.182776, .311916},
                                                          {.158635, .312715},
                                                          {.057809, .17394},
                                                          {.03, .17394},
                                                          {.03, .306107},
                                                          {-.03, .306107},
                                                          {-.03, .17394},
                                                          {-.057809, .17394},
                                                          {-.158635, .312715},
                                                          {-.182776, .311916}}};
            std::vector<cv::Point> polygon;
            for (auto p : silhouette)
                polygon.emplace_back(project({p.x, -p.y, -.0111}, angle));
            cv::fillPoly(image, std::vector<std::vector<cv::Point>>{polygon}, {0, 0, 255});
            YoloTiming timing;
            auto detection = make_pose_detection({raw}, image, false, timing);
            require(detection.observation.light_arms.size() == 1, "YOLO light-arm adapter rejected a valid arm");
            return RenderedArm{raw, std::move(detection.observation.light_arms.front())};
        };
        // Deliberately not a 72-degree multiple in scenario 1: fitting must follow the measured rod.
        // 覆盖正负 pi 附近，检查换轴后转角正方向与分支边界保持一致。
        const double arm_phase = scenario == 3   ? std::numbers::pi - .03
                                 : scenario == 4 ? -std::numbers::pi + .03
                                                 : phase + (scenario == 1 ? 1.12 : 2 * std::numbers::pi / 5);
        cv::Mat image(540, 960, CV_8UC3, cv::Scalar());
        const auto rendered = render_arm(arm_phase, image);
        const auto &arm     = rendered.observation;
        require(arm.contour.size() >= 8, "Physical lamp silhouette failed contour extraction");
        const std::vector<LightArm> arms{arm};
        const auto derived = reconstruct_big_activated(arms, intrinsic, distortion, camera_transform, {}, pose, boards);
        if (derived.empty())
            std::cerr << "Contour solver failed scenario " << scenario << '\n';
        require(derived.size() == 1 && cv::norm(derived[0].center - project({0, -.7, 0}, arm_phase)) < 2.,
                "Lamp-contour fitting failed the independently projected board center");
        require(!derived[0].features_valid && derived[0].appearance == Appearance::big_activated &&
                    derived[0].geometry_support >= .8 && derived[0].geometry_error_px < 2 &&
                    std::ranges::all_of(
                        derived[0].corners, [](auto p) { return p == cv::Point2d{}; }),
                "Derived big-activated center manufactured endpoints or became a ring");
        require(reconstruct_big_activated(std::vector<LightArm>{arm, arm}, intrinsic, distortion, camera_transform, {},
                                          pose, boards)
                        .size() == 1,
                "Duplicate light arms generated duplicate board measurements");
        auto direct = boards;
        auto_buff::RuneBullseye active{};
        active.center = cv::Point2d(derived[0].center);
        active.active = true;
        direct.push_back(active);
        require(reconstruct_big_activated(arms, intrinsic, distortion, camera_transform, {}, pose, direct).empty(),
                "Derived center duplicated a direct board measurement");
        for (int bad = 0; bad < 5; ++bad)
        {
            auto broken = arm;
            if (bad == 0)
                broken.contour.clear();
            if (bad == 1)
                broken.r_hint_valid = false;
            if (bad == 2)
                broken.r_hint += cv::Point2d(100, 100);
            if (bad == 3)
                broken.arm_points.fill(icon);
            if (bad == 4)
                broken.contour.assign(20, cv::Point(icon));
            require(reconstruct_big_activated(std::vector<LightArm>{broken}, intrinsic, distortion, camera_transform,
                                              {}, pose, boards)
                        .empty(),
                    "Missing, collapsed or unrelated lamp observations were accepted");
        }
        if (scenario == 0)
        {
            YoloTiming timing;
            auto blank_arm =
                make_pose_detection({rendered.raw}, cv::Mat::zeros(image.size(), image.type()), false, timing);
            require(blank_arm.observation.light_arms.size() == 1 && blank_arm.observation.light_arms[0].contour.empty(),
                    "Blank ROI acquired a measured lamp contour");
            auto occluded_image = image.clone();
            const auto lamp_box = cv::boundingRect(arm.contour);
            cv::rectangle(occluded_image, {lamp_box.x, lamp_box.y, lamp_box.width / 2, lamp_box.height}, {}, -1);
            const auto occluded = make_pose_detection({rendered.raw}, occluded_image, false, timing);
            require(occluded.observation.light_arms.empty() || reconstruct_big_activated(occluded.observation.light_arms, intrinsic, distortion,
                                                                             camera_transform, {}, pose, boards)
                                                       .empty(),
                    "Heavily occluded silhouette produced a reliable-looking board center");
            cv::Mat multiple_image(image.size(), image.type(), cv::Scalar());
            const auto first_arm  = render_arm(arm_phase, multiple_image);
            const auto second_arm = render_arm(arm_phase + 2 * std::numbers::pi / 5, multiple_image);
            require(reconstruct_big_activated(std::vector<LightArm>{first_arm.observation, second_arm.observation},
                                              intrinsic, distortion, camera_transform, {}, pose, boards)
                            .size() == 2,
                    "Two measured rods were merged or a missing third rod was invented");
            auto jittered      = arm;
            const auto radial  = derived[0].center - icon;
            const auto tangent = cv::Point2d(-radial.y, radial.x) * (.4 / cv::norm(radial));
            for (auto &point : jittered.arm_points)
                point += tangent;
            const auto stable = reconstruct_big_activated(std::vector<LightArm>{jittered}, intrinsic, distortion,
                                                          camera_transform, {}, pose, boards);
            require(stable.size() == 1 && cv::norm(stable[0].center - derived[0].center) < .2,
                    "NN point jitter displaced an unchanged measured contour");
            cv::Mat moved_image(image.size(), image.type(), cv::Scalar());
            auto moved         = render_arm(arm_phase + .04, moved_image);
            const auto shifted = reconstruct_big_activated(std::vector<LightArm>{moved.observation}, intrinsic,
                                                           distortion, camera_transform, {}, pose, boards);
            require(shifted.size() == 1 && cv::norm(shifted[0].center - derived[0].center) > 3 &&
                        cv::norm(shifted[0].center - project({0, -.7, 0}, arm_phase + .04)) < 2,
                    "Derived center ignored fresh contour motion or snapped to a slot");
            auto partial                = arm;
            partial.arm_points_valid[0] = false;
            partial.arm_points[0].x     = std::numeric_limits<double>::quiet_NaN();
            require(reconstruct_big_activated(std::vector<LightArm>{partial}, intrinsic, distortion, camera_transform,
                                              {}, pose, boards)
                            .size() == 1,
                    "One missing NN corner discarded a complete measured lamp contour");
            PoseDetection seed;
            seed.valid.fill(true);
            seed.score  = .99;
            seed.points = {{pending.corners[0], pending.corners[1], icon, pending.corners[3], pending.corners[2]}};
            for (int i : {0, 1, 3, 4})
                cv::circle(image, seed.points[i], 3, {0, 0, 255}, -1);
            for (bool refine : {false, true})
            {
                auto detection = make_pose_detection({seed, rendered.raw}, image, refine, timing);
                require(detection.observation.light_arms[0].arm_points == arm.arm_points,
                        "Contour extraction overwrote semantic arm points");
                filter_rune_observations(detection, RuneMode::big, auto_buff::EnemyColor::RED);
                RmcsTracker tracker(track_config, camera_yaml);
                const auto initialized = tracker.update(detection.observation, 0);
                require(initialized.initialized && initialized.geometry_boards.size() == 1,
                        "Three-class detect/pose/RMCS integration failed under the refinement switch");
                const auto updated = tracker.update(detection.observation, .02);
                require(std::count(updated.state.inactive.begin(), updated.state.inactive.end(), true) == 1,
                        "Derived active center created an extra pending blade");
                require(updated.initialized &&
                            std::ranges::any_of(updated.matched,
                                                [&](const auto &match)
                                                {
                                                    return match.feature_id > 0 &&
                                                           cv::norm(cv::Point2d(match.point.x, match.point.y) -
                                                                    initialized.geometry_boards[0].center) < 1.;
                                                }),
                        "Original RMCS correct() did not consume the derived active center");
                const auto only_arm = make_pose_detection({rendered.raw}, image, refine, timing);
                RmcsTracker uninitialized(track_config, camera_yaml);
                require(!uninitialized.update(only_arm.observation, 0).initialized,
                        "An activated arm initialized RMCS without a pending board");
            }
        }
        std::cout << "lamp scenario=" << scenario
                  << " error_px=" << cv::norm(derived[0].center - project({0, -.7, 0}, arm_phase))
                  << " contour_rms=" << derived[0].geometry_error_px << '\n';
    }
    std::cout << "Big activated: measured contours, moving camera, rejection and original RMCS integration passed.\n";
}

int main()
{
    return tests::run(
        "buff_pose_test",
        []
        {
            using tests::require;
            const double pi = std::numbers::pi;
            require(std::abs(rm_utils::limit_rad(-pi) - pi) < 1e-12 &&
                        std::abs(rm_utils::limit_rad(7 * pi / 2) + pi / 2) < 1e-12 &&
                        std::abs(rm_utils::rad2deg(rm_utils::deg2rad(123.4)) - 123.4) < 1e-12,
                    "MAS angle normalization or degree conversion contract changed");
            const Eigen::Quaterniond rotation(Eigen::AngleAxisd(pi / 2, Eigen::Vector3d::UnitZ()));
            require((rm_utils::eulers(rotation, 2, 1, 0) - Eigen::Vector3d(pi / 2, 0, 0)).norm() < 1e-12,
                    "MAS Euler angle order changed");
            const Eigen::Vector3d xyz(3, 4, 2);
            require((rm_utils::ypd2xyz(rm_utils::xyz2ypd(xyz)) - xyz).norm() < 1e-12,
                    "MAS spherical coordinate round trip failed");
            const auto halfway = rm_utils::util::interpolate_orientation(Eigen::Quaterniond::Identity(), rotation, .5);
            require(std::abs(Eigen::AngleAxisd(halfway).angle() - pi / 4) < 1e-12,
                    "Retained public orientation interpolation changed");
            // 直接使用 pose 的加载入口，再以已知几何检验 PnP，避免只测 YAML 能否解析。
            tests::TemporaryDirectory directory;
            const auto camera_yaml = directory.path / "hikcamera.yaml";
            std::ofstream(camera_yaml) << "calibration: {camera_matrix: [900,0,480,0,900,270,0,0,1], "
                                          "distort_coeffs: [0,0,0,0,0]}\n"
                                          "handeye_calibration: {R_camera2gimbal: [0,0,1,-1,0,0,0,-1,0], "
                                          "t_camera2gimbal: [0,0,0], R_gimbal2imubody: [1,0,0,0,1,0,0,0,1]}\n";
            const auto track_config = directory.path / "auto_buff.yaml";
            std::ofstream(track_config) << "auto_buff: {track: {}}\n";
            auto_buff::RuneCamera pose_camera(camera_yaml);
            check_big_activated(camera_yaml, track_config);
            const auto &intrinsic        = pose_camera.camera_matrix();
            const auto &distortion       = pose_camera.distort_coeffs();
            const auto &camera_transform = pose_camera.camera_to_world();
            const auto seed_observation  = tests::synthetic(0, tests::intrinsics);
            // 按新模型的 top/left/R/right/bottom 编码，再走生产解码与公共观测转换。
            // 验证五点中的 R 不会被误当成板心，RMCS 的 PnP 无需分辨权重来源。
            const auto &pending = seed_observation.boards.front();
            const std::array<cv::Point2d, 5> points{pending.corners[0], pending.corners[1],
                                                    seed_observation.markers.front().center, pending.corners[3],
                                                    pending.corners[2]};
            std::vector<float> raw(18);
            raw[0] = .99f;
            cv::Mat image(540, 960, CV_8UC3, cv::Scalar());
            for (int i = 0; i < 5; ++i)
            {
                raw[3 + 3 * i] = float(points[i].x);
                raw[4 + 3 * i] = float(points[i].y);
                raw[5 + 3 * i] = .99f;
                if (i != 2)
                    cv::circle(image, points[i], 4, {0, 0, 255}, -1);
            }
            const auto decoded = auto_buff::decode_pose_output(raw, 1, image.size(), 1, {}, .25, .8, 30);
            auto_buff::YoloTiming timing;
            auto observation = auto_buff::make_pose_detection(decoded, image, false, timing);
            auto_buff::filter_rune_observations(observation, auto_buff::RuneMode::small, auto_buff::EnemyColor::RED);
            require(observation.observation.markers.size() == 1 && observation.observation.boards.size() == 1 &&
                        observation.observation.boards.front().features_valid,
                    "SZU five-point protocol failed before PnP");
            // 指定红色检测后，无色 R 应配合红色待击板建立模型。
            auto_buff::RmcsTracker tracker(track_config, camera_yaml);
            const auto tracked = tracker.update(observation.observation, 0);
            require(tracked.initialized && tracked.color == auto_buff::EnemyColor::RED,
                    "YOLO red selection prevented RMCS initialization with a real red board");
            std::vector<auto_buff::RuneIcon> icons;
            std::vector<auto_buff::RuneBullseye> boards;
            for (const auto &marker : observation.observation.markers)
                icons.push_back({cv::Point2d(marker.center), marker.score});
            for (const auto &board : observation.observation.boards)
            {
                auto_buff::RuneBullseye target{};
                target.center = cv::Point2d(board.center);
                for (int i = 0; i < 4; ++i)
                    target.corners[i] = cv::Point2d(board.corners[i]);
                target.active = board.appearance == auto_buff::Appearance::single_ring;
                target.score  = 1;
                boards.push_back(target);
            }
            const auto pose = auto_buff::solve_rune_pose({}, intrinsic, distortion, camera_transform, icons, boards);
            require(pose && (pose->center_in_world - Eigen::Vector3d(5, 0, 0)).norm() < .05,
                    "PnP failed known 3D geometry");
            // 使用生产代码的投影检验解，而非只检查 PnP 返回了一个值。
            auto_buff::RuneObservable projection;
            projection.camera_matrix  = intrinsic;
            projection.distort_coeffs = distortion;
            projection.T_camera2world = camera_transform;
            auto_buff::RuneStateVector state;
            state << pose->center_in_world, .8, pose->rotation_angle, pose->face_yaw_in_world;
            projection.update(state);
            const auto r       = icons.front().center;
            const double error = (projection.points_in_image[0] - Eigen::Vector2d(r.x, r.y)).norm();
            require(error < 1, "PnP R reprojection error exceeds one pixel");
            // 检测端四端点的排列应统一还原为同一物理点序。
            const auto corners = boards.front().corners;
            std::array order{0, 1, 2, 3};
            do
            {
                for (std::size_t i = 0; i < order.size(); ++i)
                    boards.front().corners[i] = corners[order[i]];

                const auto reordered =
                    auto_buff::solve_rune_pose({}, intrinsic, distortion, camera_transform, icons, boards);
                require(reordered && (reordered->center_in_world - pose->center_in_world).norm() < 1e-6 &&
                            std::abs(rm_utils::limit_rad(reordered->rotation_angle - pose->rotation_angle)) < 1e-6,
                        "Corner permutation changed the PnP solution");
            } while (std::next_permutation(order.begin(), order.end()));
            boards.front().corners = corners;

            icons.insert(icons.begin(), auto_buff::RuneIcon{cv::Point2d(80, 60), 2});
            const auto multiple =
                auto_buff::solve_rune_pose({}, intrinsic, distortion, camera_transform, icons, boards);
            require(multiple && (multiple->center_in_world - Eigen::Vector3d(5, 0, 0)).norm() < .05,
                    "Higher-scored false R displaced the geometrically valid candidate");
            require(!auto_buff::solve_rune_pose({}, intrinsic, distortion, camera_transform, {}, boards),
                    "Pose initialized without R");
            auto active = boards;
            for (auto &board : active)
                board.active = true;
            require(!auto_buff::solve_rune_pose({}, intrinsic, distortion, camera_transform, icons, active),
                    "Hit rings initialized PnP");
            boards.front().corners.fill({});
            require(!auto_buff::solve_rune_pose({}, intrinsic, distortion, camera_transform, icons, boards),
                    "Collapsed endpoints initialized PnP");
            std::cout << "center_m=" << pose->center_in_world.transpose() << " angle_rad=" << pose->rotation_angle
                      << " R_reprojection_px=" << error << '\n';
        });
}
