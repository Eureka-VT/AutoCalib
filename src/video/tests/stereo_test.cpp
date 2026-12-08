#include "../stereo.hpp"

#include <filesystem>
#include <chrono>
#include <iostream>

static void require(bool ok, const char *message) {
    if (!ok) throw std::runtime_error(message);
}

template<class F> static void rejects(F action, const char *message) {
    bool rejected = false;
    try { action(); } catch (const std::exception &) { rejected = true; }
    require(rejected, message);
}

static cv::Mat reference(const cv::Mat &image, const CameraCalibration &c) {
    cv::Mat x, y, output;
    const cv::Mat identity = cv::Mat::eye(3, 3, CV_64F);
    if (c.model == "fisheye") {
        cv::fisheye::initUndistortRectifyMap(c.k, c.d, identity, c.k_new, c.size, CV_32FC1, x, y);
    } else {
        cv::initUndistortRectifyMap(c.k, c.d, identity, c.k_new, c.size, CV_32FC1, x, y);
    }
    cv::remap(image, output, x, y, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
    return output;
}

int main(int argc, char **argv) {
    try {
        require(argc == 2, "calibration directory required");
        const auto dir = std::filesystem::path(argv[1]);
        const auto left = (dir / "front_left.json").string();
        const auto right = (dir / "front_right.json").string();
        const auto l = read_camera_calibration(left), r = read_camera_calibration(right);
        cv::Mat input(1080, 3840, CV_8UC3);
        cv::RNG rng(8675309);
        rng.fill(input, cv::RNG::UNIFORM, 0, 256);
        const cv::Rect first(0, 0, 1920, 1080), second(1920, 0, 1920, 1080);
        for (const bool swap : {false, true}) {
            StereoUndistorter corrector(left, right, 3840, 1080, swap);
            const auto output = corrector.apply(input);
            require(cv::norm(output(first), reference(input(first), swap ? r : l), cv::NORM_INF) == 0,
                    "first half does not match reference calibration algorithm");
            require(cv::norm(output(second), reference(input(second), swap ? l : r), cv::NORM_INF) == 0,
                    "second half does not match reference calibration algorithm");
            rejects([&] { corrector.apply(cv::Mat(100, 200, CV_8UC3)); }, "wrong image size accepted");
            rejects([&] { corrector.apply(cv::Mat(1080, 3840, CV_8UC1)); }, "non-BGR image accepted");
        }
        rejects([&] { StereoUndistorter c(left, right, 1920, 1080, false); }, "scaled capture accepted");
        rejects([&] { StereoUndistorter c(left, right, 3839, 1080, false); }, "odd width accepted");
        rejects([&] { read_camera_calibration((dir / "missing.json").string()); }, "missing file accepted");
        // When run on a calibration session, compare the live rectification
        // against the independently saved projection and rotation matrices.
        if (std::filesystem::exists(dir / "rectification.json")) {
            Json::Value maps, extrinsics;
            std::ifstream(dir / "rectification.json") >> maps;
            std::ifstream(dir / "extrinsics.json") >> extrinsics;
            const auto extrinsics_path = (dir / "extrinsics.json").string();
            const bool swap = extrinsics["swap_sides"].asBool();
            StereoUndistorter rectifier(left, right, 3840, 1080, swap, extrinsics_path);
            const auto corrected = rectifier.apply(input);
            for (int slot = 0; slot < 2; ++slot) {
                const bool is_left = (slot == 0) != swap;
                const auto &cam = is_left ? l : r;
                const auto &roi = slot == 0 ? first : second;
                const auto rr = read_finite_matrix(maps[is_left ? "R1" : "R2"], 3, 3, "rectification R");
                const auto pp = read_finite_matrix(maps[is_left ? "P1" : "P2"], 3, 4, "rectification P");
                cv::Mat mx, my, expected;
                cv::initUndistortRectifyMap(cam.k, cam.d, rr, pp, cam.size, CV_32FC1, mx, my);
                cv::remap(input(roi), expected, mx, my, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
                require(cv::norm(corrected(roi), expected, cv::NORM_INF) == 0, "live rectification differs from saved model");
            }
            rejects([&] { StereoUndistorter c(left, right, 3840, 1080, !swap, extrinsics_path); },
                    "rectification accepted mismatched slot order");
            std::cout << "Live rectification matches saved R1/R2 and P1/P2: PASS\n";
        }
        const auto temporary = std::filesystem::temp_directory_path() /
            ("robot-stereo-test-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directories(temporary);
        try {
            Json::Value c;
            std::ifstream file(left);
            file >> c;
            // Exercise fisheye and explicitly supplied K_new with small synthetic images.
            c["model"] = "fisheye";
            c["image_size"][0] = 64; c["image_size"][1] = 48;
            c["K"][0][0] = 50; c["K"][1][1] = 50;
            c["K"][0][2] = 32; c["K"][1][2] = 24;
            c["K_new"] = c["K"];
            c["D"] = Json::Value(Json::arrayValue);
            for (int i = 0; i < 4; ++i) c["D"].append(0.0);
            const auto path = (temporary / "camera.json").string();
            { std::ofstream out(path); out << c; }
            StereoUndistorter fisheye(path, path, 128, 48, false);
            cv::Mat small(48, 128, CV_8UC3);
            rng.fill(small, cv::RNG::UNIFORM, 0, 256);
            const auto calibration = read_camera_calibration(path);
            require(cv::norm(fisheye.apply(small)(cv::Rect(0, 0, 64, 48)),
                             reference(small(cv::Rect(0, 0, 64, 48)), calibration), cv::NORM_INF) == 0,
                    "fisheye reference mismatch");
            c["model"] = "pinhole";
            { std::ofstream out(path); out << c; }
            StereoUndistorter identity(path, path, 128, 48, false);
            require(cv::norm(identity.apply(small), small, cv::NORM_INF) == 0, "identity map changed image");
            c["K"][0][0] = -1;
            { std::ofstream out(path); out << c; }
            rejects([&] { read_camera_calibration(path); }, "invalid K accepted");
        } catch (...) {
            std::filesystem::remove_all(temporary);
            throw;
        }
        std::filesystem::remove_all(temporary);
        std::cout << "Stereo pinhole/fisheye, swap mapping, identity, calibration validation: PASS\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
