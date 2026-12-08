#pragma once

#include "stereo.hpp"
#include <algorithm>
#include <iomanip>
#include <sstream>
#include <vector>

struct CenterRangeOptions {
    int match_width = 960;
    int num_disparities = 128;
    double min_distance_m = 0.15;
    double max_distance_m = 10.0;
};

struct CenterRangeResult {
    bool valid = false;
    std::string reason = "no_match";
    double range_m = 0;
    cv::Vec3d left_xyz_m{0, 0, 0};
    double disparity_px = 0;
    int valid_samples = 0;
};

// Rectification/matching is internal only. The displayed left image retains its
// original monocular-undistorted FOV, and the measurement ray is its exact center.
class StereoCenterRange {
public:
    StereoCenterRange(const std::string &left_path, const std::string &right_path,
                      const std::string &extrinsics_path, bool swap_sides,
                      const CenterRangeOptions &options = {})
        : left_(read_camera_calibration(left_path)), right_(read_camera_calibration(right_path)),
          swap_(swap_sides), options_(options) {
        const auto full = left_.size;
        if (left_.model != "pinhole" || right_.model != "pinhole" || right_.size != full ||
            options.match_width < 160 || options.match_width > full.width ||
            options.num_disparities < 16 || options.num_disparities % 16 ||
            options.num_disparities >= options.match_width / 2 ||
            !std::isfinite(options.min_distance_m) || !std::isfinite(options.max_distance_m) ||
            options.min_distance_m <= 0 || options.max_distance_m <= options.min_distance_m) {
            throw std::runtime_error("invalid pinhole center_range geometry/options");
        }
        const auto geometry = read_stereo_extrinsics(extrinsics_path, left_, right_, swap_);
        match_size_ = cv::Size(options.match_width,
            static_cast<int>(std::lround(full.height * static_cast<double>(options.match_width) / full.width)));
        cv::Mat r2, p1, p2;
        cv::stereoRectify(left_.k, left_.d, right_.k, right_.d, full, geometry.rotation, geometry.translation,
                          r1_, r2, p1, p2, q_, cv::CALIB_ZERO_DISPARITY, 0, match_size_, &roi_left_, &roi_right_);
        if (std::abs(p2.at<double>(1, 3)) > 1e-6) {
            throw std::runtime_error("vertical stereo is not supported");
        }
        cv::initUndistortRectifyMap(left_.k, left_.d, r1_, p1, match_size_, CV_32FC1, lx_, ly_);
        cv::initUndistortRectifyMap(right_.k, right_.d, r2, p2, match_size_, CV_32FC1, rx_, ry_);
        // Center in the displayed UNDISTORTED left eye, not in raw or rectified pixels.
        cv::Mat ray = (cv::Mat_<double>(3, 1) << full.width / 2, full.height / 2, 1);
        cv::Mat projected = p1(cv::Rect(0, 0, 3, 3)) * r1_ * left_.k_new.inv() * ray;
        target_ = cv::Point2d(projected.at<double>(0) / projected.at<double>(2),
                              projected.at<double>(1) / projected.at<double>(2));
        min_disparity_ = p2.at<double>(0, 3) < 0 ? 0 : -options.num_disparities;
        right_min_ = -min_disparity_ - options.num_disparities + 1;
        left_matcher_ = matcher(min_disparity_, options.num_disparities);
        right_matcher_ = matcher(right_min_, options.num_disparities);
    }

    CenterRangeResult measure(const cv::Mat &composite) {
        if (composite.type() != CV_8UC3 || composite.cols != left_.size.width * 2 ||
            composite.rows != left_.size.height) {
            throw std::runtime_error("center_range requires calibrated BGR stereo capture");
        }
        const int w = left_.size.width;
        cv::Mat l, r, gray_l, gray_r;
        cv::remap(composite(cv::Rect(swap_ ? w : 0, 0, w, composite.rows)), l, lx_, ly_, cv::INTER_LINEAR);
        cv::remap(composite(cv::Rect(swap_ ? 0 : w, 0, w, composite.rows)), r, rx_, ry_, cv::INTER_LINEAR);
        cv::cvtColor(l, gray_l, cv::COLOR_BGR2GRAY);
        cv::cvtColor(r, gray_r, cv::COLOR_BGR2GRAY);
        CenterRangeResult result;
        const cv::Point center(cvRound(target_.x), cvRound(target_.y));
        const cv::Rect patch(center.x - 3, center.y - 3, 7, 7);
        const cv::Rect texture_patch(center.x - 5, center.y - 5, 11, 11);
        if ((texture_patch & roi_left_) != texture_patch) {
            result.reason = "outside_rectified_overlap";
            return result;
        }
        cv::Scalar mean, deviation;
        cv::meanStdDev(gray_l(texture_patch), mean, deviation);
        if (deviation[0] < 5.0) {
            result.reason = "low_texture";
            return result;
        }
        cv::Mat dl, dr;
        left_matcher_->compute(gray_l, gray_r, dl);
        right_matcher_->compute(gray_r, gray_l, dr);
        // A valid center match is mandatory. Never borrow a different object from
        // the surrounding ROI to produce a plausible-looking center distance.
        auto valid_disparity = [&](int x, int y, double &d) {
            const short raw = dl.at<short>(y, x);
            d = raw / 16.0;
            if (raw <= (min_disparity_ - 1) * 16 || std::abs(d) < 1.0) return false;
            const double xr = x - d;
            const int rx = cvRound(xr);
            if (!roi_right_.contains(cv::Point(rx, y))) return false;
            const short reverse = dr.at<short>(y, rx);
            if (reverse <= (right_min_ - 1) * 16 || std::abs(d + reverse / 16.0) > 1.0) return false;
            return true;
        };
        double center_disparity;
        if (!valid_disparity(center.x, center.y, center_disparity)) {
            result.reason = "center_match_invalid";
            return result;
        }
        std::vector<double> values;
        for (int y = patch.y; y < patch.y + patch.height; ++y) {
            for (int x = patch.x; x < patch.x + patch.width; ++x) {
                double d;
                if (valid_disparity(x, y, d)) values.push_back(d);
            }
        }
        result.valid_samples = static_cast<int>(values.size());
        if (values.size() < 30) {
            result.reason = "insufficient_consistent_matches";
            return result;
        }
        std::sort(values.begin(), values.end());
        const double median = values[values.size() / 2];
        if (std::abs(median - center_disparity) > 1 ||
            values[values.size() * 9 / 10] - values[values.size() / 10] > 1.5) {
            result.reason = "depth_edge_or_unstable_match";
            return result;
        }
        result = reconstruct(target_, median);
        result.valid_samples = static_cast<int>(values.size());
        return result;
    }

    // Public for deterministic geometry tests. Q uses matching-resolution pixels.
    CenterRangeResult reconstruct(cv::Point2d pixel, double disparity) const {
        CenterRangeResult result;
        if (!std::isfinite(disparity) || !std::isfinite(pixel.x) || !std::isfinite(pixel.y)) return result;
        cv::Mat v = (cv::Mat_<double>(4, 1) << pixel.x, pixel.y, disparity, 1);
        cv::Mat h = q_ * v;
        if (!cv::checkRange(h) || std::abs(h.at<double>(3)) < 1e-9) return result;
        cv::Mat xyz = r1_.t() * (h.rowRange(0, 3) / h.at<double>(3));
        result.left_xyz_m = cv::Vec3d(xyz.at<double>(0), xyz.at<double>(1), xyz.at<double>(2));
        result.range_m = cv::norm(result.left_xyz_m);
        result.disparity_px = disparity;
        if (!std::isfinite(result.range_m) || result.left_xyz_m[2] <= 0) {
            result.reason = "nonpositive_depth";
        } else if (result.range_m < options_.min_distance_m || result.range_m > options_.max_distance_m) {
            result.reason = "outside_configured_range";
        } else {
            result.valid = true;
            result.reason = "ok";
        }
        return result;
    }

    void draw(cv::Mat &corrected, const CenterRangeResult &result, double age_s = -1) const {
        const int w = left_.size.width;
        cv::Mat eye = corrected(cv::Rect(swap_ ? w : 0, 0, w, left_.size.height));
        const cv::Point center(w / 2, eye.rows / 2);
        const cv::Scalar color = result.valid ? cv::Scalar(40, 240, 40) : cv::Scalar(0, 180, 255);
        cv::drawMarker(eye, center, cv::Scalar(0, 0, 0), cv::MARKER_CROSS, 35, 5);
        cv::drawMarker(eye, center, color, cv::MARKER_CROSS, 31, 2);
        std::ostringstream text;
        if (result.valid) text << "Range: " << std::fixed << std::setprecision(3) << result.range_m << " m";
        else text << "Range: N/A (" << result.reason << ")";
        const cv::Point position(30, 55);
        cv::putText(eye, text.str(), position, cv::FONT_HERSHEY_SIMPLEX, .9, cv::Scalar(0, 0, 0), 5);
        cv::putText(eye, text.str(), position, cv::FONT_HERSHEY_SIMPLEX, .9, color, 2);
        std::ostringstream detail;
        detail << "LEFT center / stereo estimate";
        if (age_s >= 0) detail << " / sample age " << std::fixed << std::setprecision(1) << age_s << " s";
        cv::putText(eye, detail.str(), cv::Point(30, 90), cv::FONT_HERSHEY_SIMPLEX, .65, color, 2);
    }

private:
    static cv::Ptr<cv::StereoSGBM> matcher(int minimum, int count) {
        return cv::StereoSGBM::create(minimum, count, 5, 8 * 25, 32 * 25,
                                      1, 31, 12, 50, 2, cv::StereoSGBM::MODE_SGBM);
    }
    CameraCalibration left_, right_;
    bool swap_;
    CenterRangeOptions options_;
    cv::Size match_size_;
    cv::Point2d target_;
    cv::Rect roi_left_, roi_right_;
    cv::Mat r1_, q_, lx_, ly_, rx_, ry_;
    int min_disparity_, right_min_;
    cv::Ptr<cv::StereoSGBM> left_matcher_, right_matcher_;
};
