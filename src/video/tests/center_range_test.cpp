#include "../center_range.hpp"
#include <chrono>
#include <filesystem>
#include <iostream>

static void require(bool ok, const char *message) {
    if (!ok) throw std::runtime_error(message);
}

template<class F> static void rejects(F action, const char *message) {
    bool rejected = false;
    try { action(); } catch (const std::exception &) { rejected = true; }
    require(rejected, message);
}

static void write(const std::filesystem::path &path, const Json::Value &value) {
    std::ofstream out(path);
    out << value;
}

static Json::Value matrix(const cv::Mat &m) {
    Json::Value result(Json::arrayValue);
    for (int y = 0; y < m.rows; ++y) {
        Json::Value row(Json::arrayValue);
        for (int x = 0; x < m.cols; ++x) row.append(m.at<double>(y, x));
        result.append(row);
    }
    return result;
}

int main() {
    const auto dir = std::filesystem::temp_directory_path() /
        ("auv-center-range-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(dir);
    try {
        cv::Mat k = (cv::Mat_<double>(3, 3) << 400, 0, 300, 0, 400, 170, 0, 0, 1);
        Json::Value camera;
        camera["model"] = "pinhole";
        camera["image_size"].append(640); camera["image_size"].append(360);
        camera["K"] = matrix(k);
        for (int i = 0; i < 5; ++i) camera["D"].append(0.0);
        write(dir / "camera.json", camera);
        Json::Value extrinsics;
        extrinsics["schema_version"] = 1;
        extrinsics["model"] = "pinhole";
        extrinsics["units"] = "m";
        extrinsics["image_size"] = camera["image_size"];
        extrinsics["swap_sides"] = false;
        extrinsics["left_camera"]["K"] = camera["K"];
        extrinsics["left_camera"]["D"] = camera["D"];
        extrinsics["right_camera"] = extrinsics["left_camera"];
        extrinsics["R_left_to_right"] = matrix(cv::Mat::eye(3, 3, CV_64F));
        extrinsics["T_left_to_right_m"].append(-.04);
        extrinsics["T_left_to_right_m"].append(0.0);
        extrinsics["T_left_to_right_m"].append(0.0);
        CenterRangeOptions defaults; defaults.match_width = 320; defaults.num_disparities = 64;
        auto create = [&](CenterRangeOptions options) {
            write(dir / "extrinsics.json", extrinsics);
            return StereoCenterRange((dir / "camera.json").string(), (dir / "camera.json").string(),
                                     (dir / "extrinsics.json").string(), extrinsics["swap_sides"].asBool(), options);
        };
        cv::RNG rng(43642);
        cv::Mat texture(360, 640, CV_8UC3);
        rng.fill(texture, cv::RNG::UNIFORM, 0, 256);
        cv::GaussianBlur(texture, texture, cv::Size(3, 3), .5);
        const double expected_range = std::sqrt(1 + .05*.05 + .025*.025);
        for (const bool swap : {false, true}) {
            for (const int sign : {-1, 1}) {
                extrinsics["swap_sides"] = swap;
                extrinsics["T_left_to_right_m"][0] = -.04 * sign;
                for (const int width : {320, 640}) {
                    CenterRangeOptions options;
                    options.match_width = width;
                    options.num_disparities = 64;
                    auto ranger = create(options);
                    cv::Mat input(360, 1280, CV_8UC3, cv::Scalar(0, 0, 0));
                    cv::Mat left = input(cv::Rect(swap ? 640 : 0, 0, 640, 360));
                    cv::Mat right = input(cv::Rect(swap ? 0 : 640, 0, 640, 360));
                    texture.copyTo(left);
                    if (sign > 0) texture(cv::Rect(16, 0, 624, 360)).copyTo(right(cv::Rect(0, 0, 624, 360)));
                    else texture(cv::Rect(0, 0, 624, 360)).copyTo(right(cv::Rect(16, 0, 624, 360)));
                    const cv::Mat original = input.clone();
                    const auto result = ranger.measure(input);
                    if (!result.valid) std::cerr << result.reason << '\n';
                    require(result.valid, "known disparity pair rejected");
                    // Half-resolution matching has only ~8px disparity, so allow
                    // 3% interpolation/subpixel matching error, not geometry error.
                    require(std::abs(result.range_m - expected_range) < .03, "wrong scaled/signed metric range");
                    require(std::abs(result.left_xyz_m[2] - 1) < .03, "wrong Z");
                    require(result.range_m > result.left_xyz_m[2], "range confused with optical depth");
                    require(cv::norm(input, original, cv::NORM_INF) == 0, "raw input modified");
                    ranger.draw(input, result);
                    require(cv::norm(right, original(cv::Rect(swap ? 0 : 640, 0, 640, 360)), cv::NORM_INF) == 0,
                            "overlay modified right eye");
                    require(cv::norm(left, original(cv::Rect(swap ? 640 : 0, 0, 640, 360)), cv::NORM_INF) > 0,
                            "missing left crosshair/overlay");
                    require(!ranger.measure(cv::Mat::zeros(360, 1280, CV_8UC3)).valid, "textureless pair accepted");
                    texture.copyTo(right); texture.copyTo(left);
                    require(!ranger.measure(input).valid, "zero disparity accepted");
                    rng.fill(right, cv::RNG::UNIFORM, 0, 256);
                    require(!ranger.measure(input).valid, "unrelated right image accepted");
                    require(!ranger.reconstruct(cv::Point2d(160, 90), 0).valid, "infinite depth accepted");
                    rejects([&] { ranger.measure(cv::Mat(100, 200, CV_8UC3)); }, "bad image size accepted");
                }
            }
        }
        // A rotated rectification frame must be transformed back to original
        // LEFT optical axes, with consistent Q scaling at both matching sizes.
        extrinsics["swap_sides"] = false;
        cv::Mat rotation;
        cv::Rodrigues(cv::Vec3d(.005, .02, -.004), rotation);
        extrinsics["R_left_to_right"] = matrix(rotation);
        cv::Mat t = (cv::Mat_<double>(3, 1) << -.04, .001, -.002);
        for (int i = 0; i < 3; ++i) extrinsics["T_left_to_right_m"][i] = t.at<double>(i);
        for (int width : {320, 640}) {
            CenterRangeOptions options; options.match_width = width; options.num_disparities = 64;
            auto ranger = create(options);
            cv::Mat r1, r2, p1, p2, q;
            cv::stereoRectify(k, cv::Mat::zeros(1, 5, CV_64F), k, cv::Mat::zeros(1, 5, CV_64F),
                             cv::Size(640, 360), rotation, t, r1, r2, p1, p2, q,
                             cv::CALIB_ZERO_DISPARITY, 0, cv::Size(width, width * 360 / 640));
            cv::Mat xyz = (cv::Mat_<double>(3, 1) << .0375, .01875, .75);
            cv::Mat rect = r1 * xyz;
            cv::Mat pl = p1(cv::Rect(0, 0, 3, 3)) * rect;
            cv::Mat pr = p2(cv::Rect(0, 0, 3, 3)) * rect + p2.col(3);
            const cv::Point2d pixel(pl.at<double>(0) / pl.at<double>(2), pl.at<double>(1) / pl.at<double>(2));
            const auto result = ranger.reconstruct(pixel, pixel.x - pr.at<double>(0) / pr.at<double>(2));
            require(result.valid, "rotated geometry rejected");
            for (int i = 0; i < 3; ++i) require(std::abs(result.left_xyz_m[i] - xyz.at<double>(i)) < 1e-9,
                                               "rectified XYZ not converted to left optical frame");
            require(!ranger.reconstruct(pixel, -10).valid, "negative Z accepted");
            require(!ranger.reconstruct(pixel, .01).valid, "out of range accepted");
        }
        create(defaults);  // Confirm the negative tests start from valid calibration.
        auto saved = extrinsics;
        for (const char *key : {"units", "model"}) {
            extrinsics = saved; extrinsics[key] = "invalid";
            rejects([&] { create(defaults); }, "bad units/model accepted");
        }
        extrinsics = saved; extrinsics["R_left_to_right"][0][0] = 2;
        rejects([&] { create(defaults); }, "nonrigid R accepted");
        extrinsics = saved; extrinsics["T_left_to_right_m"][0] = 0;
        rejects([&] { create(defaults); }, "nonhorizontal baseline accepted");
        extrinsics = saved; extrinsics["left_camera"]["K"][0][0] = 401;
        rejects([&] { create(defaults); }, "different intrinsics accepted");
        extrinsics = saved;
        CenterRangeOptions invalid; invalid.match_width = 320; invalid.num_disparities = 63;
        rejects([&] { create(invalid); }, "invalid matcher options accepted");
        std::filesystem::remove_all(dir);
        std::cout << "Center range: metric/signed/scaled disparity, swap, rotated XYZ, invalid matches and calibration: PASS\n";
        return 0;
    } catch (const std::exception &e) {
        std::filesystem::remove_all(dir);
        std::cerr << e.what() << '\n';
        return 1;
    }
}
