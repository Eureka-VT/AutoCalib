#pragma once

#include <json/json.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>

// Monocular files contain independent K/D; stereo R/T is loaded separately
// for stereo rectification and the optional center-range processor.
// Keep the original K as K_new unless the calibration explicitly supplies K_new.
struct CameraCalibration {
    cv::Size size;
    cv::Mat k;
    cv::Mat d;
    cv::Mat k_new;
    std::string model;
};

inline cv::Mat read_intrinsics(const Json::Value &value, const std::string &name) {
    if (!value.isArray() || value.size() != 3) {
        throw std::runtime_error(name + " must be a 3x3 matrix");
    }
    cv::Mat k(3, 3, CV_64F);
    for (int row = 0; row < 3; ++row) {
        if (!value[row].isArray() || value[row].size() != 3) {
            throw std::runtime_error(name + " must be a 3x3 matrix");
        }
        for (int col = 0; col < 3; ++col) {
            if (!value[row][col].isNumeric() || !std::isfinite(value[row][col].asDouble())) {
                throw std::runtime_error(name + " must contain finite numbers");
            }
            k.at<double>(row, col) = value[row][col].asDouble();
        }
    }
    if (k.at<double>(0, 0) <= 0 || k.at<double>(1, 1) <= 0 ||
        k.at<double>(0, 1) != 0 || k.at<double>(1, 0) != 0 ||
        k.at<double>(2, 0) != 0 || k.at<double>(2, 1) != 0 || k.at<double>(2, 2) != 1) {
        throw std::runtime_error(name + " must be standard intrinsics without skew");
    }
    return k;
}

inline CameraCalibration read_camera_calibration(const std::string &path) {
    std::ifstream input(path);
    Json::Value c;
    Json::CharReaderBuilder builder;
    std::string errors;
    if (!input || !Json::parseFromStream(builder, input, &c, &errors)) {
        throw std::runtime_error("cannot read camera calibration " + path + ": " + errors);
    }
    CameraCalibration result;
    result.model = c.get("model", "").asString();
    if (result.model != "pinhole" && result.model != "fisheye") {
        throw std::runtime_error("unknown calibration model in " + path);
    }
    const auto &size = c["image_size"];
    if (!size.isArray() || size.size() != 2 || !size[0].isInt() || !size[1].isInt() ||
        size[0].asInt() < 2 || size[1].asInt() < 2) {
        throw std::runtime_error("invalid calibration image_size in " + path);
    }
    result.size = cv::Size(size[0].asInt(), size[1].asInt());
    result.k = read_intrinsics(c["K"], path + ": K");
    result.k_new = c["K_new"].isNull() ? result.k.clone() : read_intrinsics(c["K_new"], path + ": K_new");
    const auto &d = c["D"];
    if (!d.isArray() || (result.model == "fisheye" ? d.size() != 4 :
                        (d.size() != 4 && d.size() != 5 && d.size() != 8))) {
        throw std::runtime_error("invalid distortion coefficient count in " + path);
    }
    result.d = cv::Mat(1, static_cast<int>(d.size()), CV_64F);
    for (Json::ArrayIndex i = 0; i < d.size(); ++i) {
        if (!d[i].isNumeric() || !std::isfinite(d[i].asDouble())) {
            throw std::runtime_error("distortion coefficients must be finite in " + path);
        }
        result.d.at<double>(0, static_cast<int>(i)) = d[i].asDouble();
    }
    return result;
}

inline cv::Mat read_finite_matrix(const Json::Value &value, int rows, int cols, const char *name) {
    if (!value.isArray() || static_cast<int>(value.size()) != rows) {
        throw std::runtime_error(std::string(name) + ": invalid matrix dimensions");
    }
    cv::Mat result(rows, cols, CV_64F);
    for (int y = 0; y < rows; ++y) {
        if (!value[y].isArray() || static_cast<int>(value[y].size()) != cols) {
            throw std::runtime_error(std::string(name) + ": invalid matrix row");
        }
        for (int x = 0; x < cols; ++x) {
            if (!value[y][x].isNumeric() || !std::isfinite(value[y][x].asDouble())) {
                throw std::runtime_error(std::string(name) + ": expected finite numbers");
            }
            result.at<double>(y, x) = value[y][x].asDouble();
        }
    }
    return result;
}

struct StereoExtrinsics {
    cv::Mat rotation, translation;
};

inline StereoExtrinsics read_stereo_extrinsics(const std::string &path,
                                               const CameraCalibration &left,
                                               const CameraCalibration &right, bool swap_sides) {
    const auto full = left.size;
    if (left.model != "pinhole" || right.model != "pinhole" || right.size != full) {
        throw std::runtime_error("stereo extrinsics require matching pinhole cameras");
    }
    auto check_camera = [](const Json::Value &value, const CameraCalibration &camera) {
        const cv::Mat k = read_intrinsics(value["K"], "extrinsics K");
        Json::Value row(Json::arrayValue);
        row.append(value["D"]);
        const cv::Mat d = read_finite_matrix(row, 1, camera.d.cols, "extrinsics D");
        if (cv::norm(k, camera.k, cv::NORM_INF) > 1e-9 || cv::norm(d, camera.d, cv::NORM_INF) > 1e-9) {
            throw std::runtime_error("stereo extrinsics are bound to different monocular K/D");
        }
    };
    Json::Value c;
    std::ifstream input(path);
    Json::CharReaderBuilder builder;
    std::string errors;
    if (!input || !Json::parseFromStream(builder, input, &c, &errors)) {
        throw std::runtime_error("cannot read stereo extrinsics: " + path);
    }
    if (!c["schema_version"].isInt() || c["schema_version"].asInt() != 1 ||
        c["units"] != "m" || c["model"] != "pinhole" ||
        !c["image_size"].isArray() || c["image_size"].size() != 2 ||
        !c["image_size"][0].isInt() || !c["image_size"][1].isInt() ||
        c["image_size"][0].asInt() != full.width || c["image_size"][1].asInt() != full.height ||
        !c["swap_sides"].isBool() || c["swap_sides"].asBool() != swap_sides) {
        throw std::runtime_error("stereo extrinsics units/model/size/slot ordering mismatch");
    }
    check_camera(c["left_camera"], left);
    check_camera(c["right_camera"], right);
    cv::Mat rotation = read_finite_matrix(c["R_left_to_right"], 3, 3, "R_left_to_right");
    Json::Value tv(Json::arrayValue);
    tv.append(c["T_left_to_right_m"]);
    cv::Mat translation = read_finite_matrix(tv, 1, 3, "T_left_to_right_m").t();
    const double baseline = cv::norm(translation);
    if (cv::norm(rotation * rotation.t() - cv::Mat::eye(3, 3, CV_64F)) > 1e-5 ||
        std::abs(cv::determinant(rotation) - 1) > 1e-5 ||
        baseline < .001 || baseline > 2 || std::abs(translation.at<double>(0)) < .9 * baseline) {
        throw std::runtime_error("stereo extrinsics require a rigid rotation and horizontal metric baseline");
    }
    return {rotation, translation};
}

class StereoUndistorter {
public:
    StereoUndistorter(const std::string &left, const std::string &right,
                      int composite_width, int composite_height, bool swap_sides,
                      const std::string &extrinsics = {})
        : swap_sides_(swap_sides), size_(composite_width, composite_height) {
        if (composite_width < 4 || composite_width % 2 != 0 || composite_height < 2) {
            throw std::runtime_error("stereo input must have an even width and two equal horizontal views");
        }
        auto left_calibration = read_camera_calibration(left);
        auto right_calibration = read_camera_calibration(right);
        const cv::Size half(composite_width / 2, composite_height);
        if (left_calibration.size != half || right_calibration.size != half) {
            throw std::runtime_error("capture resolution must exactly match both calibration image_size values; no implicit scaling");
        }
        cv::Mat r1 = cv::Mat::eye(3, 3, CV_64F), r2 = r1.clone();
        cv::Mat p1 = left_calibration.k_new.clone(), p2 = right_calibration.k_new.clone();
        if (!extrinsics.empty()) {
            const auto geometry = read_stereo_extrinsics(extrinsics, left_calibration, right_calibration, swap_sides_);
            cv::Mat q;
            cv::stereoRectify(left_calibration.k, left_calibration.d, right_calibration.k, right_calibration.d,
                              half, geometry.rotation, geometry.translation, r1, r2, p1, p2, q,
                              cv::CALIB_ZERO_DISPARITY, 0);
            if (std::abs(p2.at<double>(1, 3)) > 1e-6) {
                throw std::runtime_error("vertical stereo is not supported");
            }
        }
        build_maps(left_calibration, r1, p1, left_x_, left_y_);
        build_maps(right_calibration, r2, p2, right_x_, right_y_);
    }

    cv::Mat apply(const cv::Mat &image) const {
        if (image.size() != size_ || image.type() != CV_8UC3) {
            throw std::runtime_error("stereo image must be BGR8 at the calibrated capture resolution");
        }
        cv::Mat result(size_, CV_8UC3);
        for (int slot = 0; slot < 2; ++slot) {
            const bool physical_left = (slot == 0) != swap_sides_;
            const cv::Rect roi(slot * size_.width / 2, 0, size_.width / 2, size_.height);
            cv::Mat output = result(roi);
            cv::remap(image(roi), output, physical_left ? left_x_ : right_x_,
                      physical_left ? left_y_ : right_y_, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
        }
        return result;  // Retain USB slot order; never mirror or silently swap output halves.
    }

private:
    static void build_maps(const CameraCalibration &c, const cv::Mat &r, const cv::Mat &p,
                           cv::Mat &x, cv::Mat &y) {
        if (c.model == "fisheye") {
            cv::fisheye::initUndistortRectifyMap(c.k, c.d, r, p, c.size, CV_32FC1, x, y);
        } else {
            cv::initUndistortRectifyMap(c.k, c.d, r, p, c.size, CV_32FC1, x, y);
        }
    }

    bool swap_sides_;
    cv::Size size_;
    cv::Mat left_x_, left_y_, right_x_, right_y_;
};
