#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <gst/app/gstappsrc.h>
#include <gst/rtsp-server/rtsp-server.h>
#include <json/json.h>
#include "stereo.hpp"
#include "center_range.hpp"
#include <glib-unix.h>
#include <filesystem>
#include <set>

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <algorithm>
#include <atomic>
#include <cctype>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

struct RtspUrl {
    std::string host;
    std::string port = "8554";
    std::string path = "/video";
};

struct StreamConfig {
    int index = 0;
    std::string name;
    std::string url;
    RtspUrl parsed_url;
    std::string device;
    std::string source;
    std::shared_ptr<StereoUndistorter> undistorter;
    std::shared_ptr<StereoCenterRange> center_range;
    int width = 1920;
    int height = 1080;
    int output_width = 1920;
    int output_height = 1080;
    int fps = 30;
    bool limit_processing_fps = false;
    std::string format = "mjpg";
    std::string output_format = "mjpg";
    int bitrate_kbps = 2048;
    int jpeg_quality = 80;
    bool local_jpeg_enabled = true;
    std::string local_jpeg_host = "127.0.0.1";
    int local_jpeg_port = 18600;
};

struct ServerContext {
    GstRTSPServer *server = nullptr;
    GstRTSPMountPoints *mounts = nullptr;
    GstRTSPSessionPool *session_pool = nullptr;
    guint cleanup_source = 0;
    guint server_source = 0;
    std::string port;
};

static bool device_available(const std::string &dev_path) {
    int fd = open(dev_path.c_str(), O_RDONLY | O_NONBLOCK);
    if (fd < 0) {
        return false;
    }
    close(fd);
    return true;
}

static std::vector<std::string> missing_devices(const std::vector<StreamConfig> &streams) {
    std::vector<std::string> missing;
    for (const auto &stream : streams) {
        if (stream.source.empty() && !device_available(stream.device)) {
            missing.push_back(stream.name + "=" + stream.device);
        }
    }
    return missing;
}

static void wait_for_configured_devices(const std::vector<StreamConfig> &streams) {
    while (true) {
        std::vector<std::string> missing = missing_devices(streams);
        if (missing.empty()) {
            g_print("All configured camera devices are available.\n");
            return;
        }

        std::ostringstream message;
        for (size_t i = 0; i < missing.size(); ++i) {
            if (i > 0) {
                message << ", ";
            }
            message << missing[i];
        }
        g_printerr("Waiting for camera device(s): %s\n", message.str().c_str());
        std::this_thread::sleep_for(std::chrono::seconds(3));
    }
}

static std::string json_string(const Json::Value &value, const std::string &key, const std::string &fallback = "") {
    if (!value.isMember(key) || !value[key].isString()) {
        return fallback;
    }
    return value[key].asString();
}

static int json_int(const Json::Value &value, const std::string &key, int fallback) {
    if (!value.isMember(key) || !value[key].isInt()) {
        return fallback;
    }
    return value[key].asInt();
}

static bool json_bool(const Json::Value &value, const std::string &key, bool fallback) {
    if (!value.isMember(key) || !value[key].isBool()) {
        return fallback;
    }
    return value[key].asBool();
}

static std::string normalized_format(std::string format) {
    std::transform(format.begin(), format.end(), format.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return format;
}

static bool is_jpeg_format(const std::string &format) {
    return format == "mjpg" || format == "mjpeg" || format == "jpeg";
}

static void set_bool_property_if_available(GObject *object, const char *name, gboolean value) {
    if (g_object_class_find_property(G_OBJECT_GET_CLASS(object), name)) {
        g_object_set(object, name, value, nullptr);
    }
}

static void set_int_property_if_available(GObject *object, const char *name, gint value) {
    if (g_object_class_find_property(G_OBJECT_GET_CLASS(object), name)) {
        g_object_set(object, name, value, nullptr);
    }
}

static RtspUrl parse_rtsp_url(const std::string &url) {
    static const std::regex pattern(R"(^rtsp://([^/:]+)(?::([0-9]+))?(/.*)$)");
    std::smatch match;
    if (!std::regex_match(url, match, pattern)) {
        throw std::runtime_error("invalid RTSP URL: " + url);
    }

    RtspUrl parsed;
    parsed.host = match[1];
    if (match[2].matched) {
        parsed.port = match[2];
    }
    parsed.path = match[3];
    if (parsed.path.empty() || parsed.path == "/") {
        throw std::runtime_error("RTSP URL must include a non-root path: " + url);
    }
    return parsed;
}

static std::vector<StreamConfig> load_streams(const std::string &config_path) {
    std::ifstream input(config_path);
    if (!input) {
        throw std::runtime_error("failed to open config: " + config_path);
    }

    Json::CharReaderBuilder builder;
    Json::Value root;
    std::string errors;
    if (!Json::parseFromStream(builder, input, &root, &errors)) {
        throw std::runtime_error("failed to parse config: " + errors);
    }

    if (!json_bool(root["video"], "enabled", true)) {
        return {};
    }
    const Json::Value streams_json = root["video"]["streams"];
    if (!streams_json.isArray() || streams_json.empty()) {
        throw std::runtime_error("config video.streams must be a non-empty array");
    }

    std::vector<StreamConfig> streams;
    std::set<std::string> names, devices, mounts;
    std::set<int> local_ports;
    for (Json::ArrayIndex i = 0; i < streams_json.size(); ++i) {
        const Json::Value &item = streams_json[i];
        StreamConfig stream;
        stream.index = static_cast<int>(i);
        stream.name = json_string(item, "name", "stream" + std::to_string(i));
        stream.url = json_string(item, "url");
        stream.device = json_string(item, "device");
        stream.width = json_int(item, "width", 1920);
        stream.height = json_int(item, "height", 1080);
        stream.source = json_string(item, "source");
        if (item.isMember("source")) {
            const auto parent = std::find_if(streams.begin(), streams.end(), [&](const StreamConfig &s) {
                return s.name == stream.source && s.source.empty();
            });
            const std::string processing = json_string(item, "processing");
            if (parent == streams.end() || !is_jpeg_format(parent->format) ||
                item.isMember("device") || (processing != "undistort" && processing != "rectify")) {
                throw std::runtime_error("derived stream requires an earlier MJPEG source, processing=undistort or rectify, and no device");
            }
            if ((item.isMember("width") && json_int(item, "width", 0) != parent->width) ||
                (item.isMember("height") && json_int(item, "height", 0) != parent->height) ||
                (item.isMember("format") && normalized_format(json_string(item, "format")) != parent->format)) {
                throw std::runtime_error("derived capture geometry/format must match source; use output_width/output_height to resize");
            }
            stream.device = parent->device;
            stream.width = parent->width;
            stream.height = parent->height;
            const auto &cal = item["calibration"];
            if (!cal.isObject() || json_string(cal, "left").empty() || json_string(cal, "right").empty() ||
                (cal.isMember("swap_sides") && !cal["swap_sides"].isBool())) {
                throw std::runtime_error("derived calibration requires left/right JSON paths and boolean swap_sides");
            }
            const auto dir = std::filesystem::absolute(config_path).parent_path();
            std::string extrinsics;
            if (processing == "rectify") {
                const std::string file = json_string(cal, "extrinsics");
                if (file.empty() || item.isMember("center_range")) {
                    throw std::runtime_error("processing=rectify requires calibration.extrinsics and does not support the monocular center_range overlay");
                }
                extrinsics = (dir / file).string();
            } else if (cal.isMember("extrinsics")) {
                throw std::runtime_error("calibration.extrinsics requires processing=rectify");
            }
            stream.undistorter = std::make_shared<StereoUndistorter>(
                (dir / json_string(cal, "left")).string(), (dir / json_string(cal, "right")).string(),
                stream.width, stream.height, json_bool(cal, "swap_sides", false), extrinsics);
            if (item.isMember("center_range")) {
                const auto &range = item["center_range"];
                if (!range.isObject() || !range["enabled"].isBool()) {
                    throw std::runtime_error("center_range requires an object with boolean enabled");
                }
                if (range["enabled"].asBool()) {
                    CenterRangeOptions options;
                    for (const char *key : {"match_width", "num_disparities"}) {
                        if (range.isMember(key) && !range[key].isInt()) {
                            throw std::runtime_error(std::string("center_range.") + key + " must be integer");
                        }
                    }
                    for (const char *key : {"min_distance_m", "max_distance_m"}) {
                        if (range.isMember(key) && !range[key].isNumeric()) {
                            throw std::runtime_error(std::string("center_range.") + key + " must be numeric");
                        }
                    }
                    options.match_width = json_int(range, "match_width", options.match_width);
                    options.num_disparities = json_int(range, "num_disparities", options.num_disparities);
                    options.min_distance_m = range.get("min_distance_m", options.min_distance_m).asDouble();
                    options.max_distance_m = range.get("max_distance_m", options.max_distance_m).asDouble();
                    if (json_string(range, "extrinsics").empty()) {
                        throw std::runtime_error("center_range.extrinsics must be a JSON path");
                    }
                    stream.center_range = std::make_shared<StereoCenterRange>(
                        (dir / json_string(cal, "left")).string(), (dir / json_string(cal, "right")).string(),
                        (dir / json_string(range, "extrinsics")).string(), json_bool(cal, "swap_sides", false), options);
                }
            }
        } else if (item.isMember("processing") || item.isMember("calibration") || item.isMember("center_range")) {
            throw std::runtime_error("processing/calibration/center_range requires a source");
        }
        stream.output_width = json_int(item, "output_width", stream.width);
        stream.output_height = json_int(item, "output_height", stream.height);
        const auto parent = std::find_if(streams.begin(), streams.end(), [&](const StreamConfig &s) {
            return s.name == stream.source;
        });
        stream.fps = json_int(item, "fps", parent == streams.end() ? 30 : parent->fps);
        // At source FPS there is no extra video-processing throttle. Explicit
        // lower FPS remains supported for installations that want to save CPU.
        stream.limit_processing_fps = parent != streams.end() && stream.fps < parent->fps;
        stream.format = parent == streams.end() ? normalized_format(json_string(item, "format", "mjpg")) : parent->format;
        if (parent != streams.end() && stream.fps > parent->fps) {
            throw std::runtime_error("derived fps cannot exceed source fps");
        }
        stream.output_format = normalized_format(json_string(item, "output_format", stream.format));
        stream.bitrate_kbps = json_int(item, "bitrate_kbps", 2048);
        stream.jpeg_quality = json_int(item, "jpeg_quality", 80);
        stream.local_jpeg_port = json_int(item, "local_jpeg_port", 18600 + static_cast<int>(i));
        stream.local_jpeg_host = json_string(item, "local_jpeg_host", "127.0.0.1");
        stream.local_jpeg_enabled = json_bool(item, "local_jpeg_enabled", true);
        if (item.isMember("local_jpeg") && item["local_jpeg"].isObject()) {
            const Json::Value &local_jpeg = item["local_jpeg"];
            stream.local_jpeg_enabled = json_bool(local_jpeg, "enabled", stream.local_jpeg_enabled);
            stream.local_jpeg_host = json_string(local_jpeg, "host", stream.local_jpeg_host);
            stream.local_jpeg_port = json_int(local_jpeg, "port", stream.local_jpeg_port);
        }

        if (stream.url.empty() || stream.device.empty()) {
            throw std::runtime_error("stream " + stream.name + " must include url and device");
        }
        if (stream.width <= 0 || stream.height <= 0 || stream.output_width <= 0 ||
            stream.output_height <= 0 || stream.fps <= 0 || stream.bitrate_kbps <= 0 ||
            stream.jpeg_quality <= 0 || stream.jpeg_quality > 100) {
            throw std::runtime_error("stream " + stream.name + " has invalid width/height/fps/bitrate");
        }
        if (stream.local_jpeg_enabled &&
            (stream.local_jpeg_port <= 0 || stream.local_jpeg_port > 65535 || stream.local_jpeg_host.empty())) {
            throw std::runtime_error("stream " + stream.name + " has invalid local_jpeg host/port");
        }
        const bool jpeg_output = is_jpeg_format(stream.output_format);
        if (stream.output_format != "h264" && stream.output_format != "raw" && !jpeg_output) {
            throw std::runtime_error("unsupported output format for " + stream.name + ": " + stream.output_format);
        }
        if (jpeg_output && !is_jpeg_format(stream.format)) {
            throw std::runtime_error("JPEG output requires JPEG input for " + stream.name);
        }
        if (stream.output_format == "raw" && stream.format != "raw") {
            throw std::runtime_error("raw output requires raw input for " + stream.name);
        }
        stream.parsed_url = parse_rtsp_url(stream.url);
        const int port = std::stoi(stream.parsed_url.port);
        if (port < 1 || port > 65535 || !names.insert(stream.name).second ||
            !mounts.insert(std::to_string(port) + stream.parsed_url.path).second ||
            (stream.source.empty() && !devices.insert(stream.device).second) ||
            (stream.local_jpeg_enabled && !local_ports.insert(stream.local_jpeg_port).second)) {
            throw std::runtime_error("duplicate name/device/RTSP mount/local JPEG port or invalid RTSP port");
        }
        if (stream.output_format == "h264" && (stream.output_width % 2 || stream.output_height % 2)) {
            throw std::runtime_error("H264 output dimensions must be even");
        }
        streams.push_back(stream);
    }
    return streams;
}

static std::string caps_for_stream(const StreamConfig &stream) {
    std::ostringstream caps;
    if (stream.format == "h264") {
        caps << "video/x-h264";
    } else if (is_jpeg_format(stream.format)) {
        caps << "image/jpeg";
    } else if (stream.format == "raw") {
        caps << "video/x-raw";
    } else {
        throw std::runtime_error("unsupported video format for " + stream.name + ": " + stream.format);
    }
    caps << ",width=" << stream.width
         << ",height=" << stream.height
         << ",framerate=" << stream.fps << "/1";
    return caps.str();
}

static bool needs_resize(const StreamConfig &stream) {
    return stream.output_width != stream.width || stream.output_height != stream.height;
}

struct JpegFrame {
    std::vector<unsigned char> data;
    guint64 timestamp_us = 0;
    guint64 monotonic_us = 0;
    guint64 seq = 0;
    int width = 0;
    int height = 0;
};

static void append_u32(std::vector<unsigned char> &out, guint32 value) {
    guint32 be = htonl(value);
    const auto *ptr = reinterpret_cast<const unsigned char *>(&be);
    out.insert(out.end(), ptr, ptr + sizeof(be));
}

static void append_u64(std::vector<unsigned char> &out, guint64 value) {
    append_u32(out, static_cast<guint32>((value >> 32) & 0xffffffffULL));
    append_u32(out, static_cast<guint32>(value & 0xffffffffULL));
}

static bool set_nonblocking(int fd) {
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0) {
        return false;
    }
    return fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

static bool send_all_nonblocking(int fd, const unsigned char *data, size_t size) {
    size_t sent = 0;
    while (sent < size) {
        ssize_t ret = send(fd, data + sent, size - sent, MSG_NOSIGNAL | MSG_DONTWAIT);
        if (ret > 0) {
            sent += static_cast<size_t>(ret);
            continue;
        }
        if (ret < 0 && errno == EINTR) {
            continue;
        }
        if (ret < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            return false;
        }
        return false;
    }
    return true;
}

static bool client_is_closed(int fd) {
    char byte = 0;
    ssize_t ret = recv(fd, &byte, sizeof(byte), MSG_PEEK | MSG_DONTWAIT);
    if (ret == 0) {
        return true;
    }
    if (ret < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        return true;
    }
    return false;
}

class LocalJpegServer {
public:
    ~LocalJpegServer() {
        stop();
    }

    bool start(const std::string &host, int port, const std::string &stream_name) {
        if (running_) {
            return true;
        }

        listen_fd_ = socket(AF_INET, SOCK_STREAM, 0);
        if (listen_fd_ < 0) {
            g_printerr("[%s] local JPEG socket failed: %s\n", stream_name.c_str(), strerror(errno));
            return false;
        }

        int value = 1;
        setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &value, sizeof(value));

        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<guint16>(port));
        if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
            g_printerr("[%s] local JPEG host must be an IPv4 address: %s\n", stream_name.c_str(), host.c_str());
            close(listen_fd_);
            listen_fd_ = -1;
            return false;
        }

        if (bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
            g_printerr("[%s] local JPEG bind %s:%d failed: %s\n",
                       stream_name.c_str(), host.c_str(), port, strerror(errno));
            close(listen_fd_);
            listen_fd_ = -1;
            return false;
        }

        if (listen(listen_fd_, 16) < 0) {
            g_printerr("[%s] local JPEG listen failed: %s\n", stream_name.c_str(), strerror(errno));
            close(listen_fd_);
            listen_fd_ = -1;
            return false;
        }

        running_ = true;
        accept_thread_ = std::thread([this, stream_name]() { accept_loop(stream_name); });
        worker_thread_ = std::thread([this]() { send_loop(); });
        g_print("[%s] local JPEG frame server listening on %s:%d\n", stream_name.c_str(), host.c_str(), port);
        return true;
    }

    void stop() {
        running_ = false;
        frame_cv_.notify_all();
        if (listen_fd_ >= 0) {
            shutdown(listen_fd_, SHUT_RDWR);
            close(listen_fd_);
            listen_fd_ = -1;
        }
        if (accept_thread_.joinable()) {
            accept_thread_.join();
        }
        if (worker_thread_.joinable()) {
            worker_thread_.join();
        }

        std::lock_guard<std::mutex> lock(clients_mutex_);
        for (int fd : clients_) {
            close(fd);
        }
        clients_.clear();
    }

    void broadcast(std::shared_ptr<const JpegFrame> frame) {
        if (!running_ || !frame) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            pending_frame_ = std::move(frame);
        }
        frame_cv_.notify_one();
    }

private:
    static std::vector<unsigned char> packet_for_frame(const JpegFrame &frame) {
        std::vector<unsigned char> packet;
        packet.reserve(28 + frame.data.size());
        packet.insert(packet.end(), {'R', 'J', 'P', 'G'});
        append_u32(packet, static_cast<guint32>(frame.seq & 0xffffffffULL));
        append_u64(packet, frame.timestamp_us);
        append_u32(packet, static_cast<guint32>(frame.width));
        append_u32(packet, static_cast<guint32>(frame.height));
        append_u32(packet, static_cast<guint32>(frame.data.size()));
        packet.insert(packet.end(), frame.data.begin(), frame.data.end());
        return packet;
    }

    void send_loop() {
        guint64 last_seq = 0;
        while (running_) {
            std::shared_ptr<const JpegFrame> frame;
            {
                std::unique_lock<std::mutex> lock(frame_mutex_);
                frame_cv_.wait_for(lock, std::chrono::milliseconds(250), [this, last_seq]() {
                    return !running_ || (pending_frame_ && pending_frame_->seq != last_seq);
                });
                if (!running_) {
                    break;
                }
                if (!pending_frame_ || pending_frame_->seq == last_seq) {
                    prune_closed_clients();
                    continue;
                }
                frame = pending_frame_;
                last_seq = frame ? frame->seq : last_seq;
            }
            if (!frame) {
                continue;
            }

            std::vector<unsigned char> packet = packet_for_frame(*frame);
            send_packet(packet);
        }
    }

    void prune_closed_clients() {
        std::lock_guard<std::mutex> lock(clients_mutex_);
        for (auto it = clients_.begin(); it != clients_.end();) {
            if (client_is_closed(*it)) {
                close(*it);
                it = clients_.erase(it);
            } else {
                ++it;
            }
        }
    }

    void send_packet(const std::vector<unsigned char> &packet) {
        std::lock_guard<std::mutex> lock(clients_mutex_);
        for (auto it = clients_.begin(); it != clients_.end();) {
            if (send_all_nonblocking(*it, packet.data(), packet.size())) {
                ++it;
            } else {
                close(*it);
                it = clients_.erase(it);
            }
        }
    }

    void accept_loop(const std::string &stream_name) {
        while (running_) {
            sockaddr_in addr = {};
            socklen_t len = sizeof(addr);
            int fd = accept(listen_fd_, reinterpret_cast<sockaddr *>(&addr), &len);
            if (fd < 0) {
                if (running_) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
                continue;
            }

            int value = 1;
            setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &value, sizeof(value));
            value = 1024 * 1024;
            setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &value, sizeof(value));
            if (!set_nonblocking(fd)) {
                close(fd);
                continue;
            }
            std::lock_guard<std::mutex> lock(clients_mutex_);
            clients_.push_back(fd);
            g_print("[%s] local JPEG client connected (%zu client(s))\n", stream_name.c_str(), clients_.size());
        }
    }

    int listen_fd_ = -1;
    std::atomic<bool> running_{false};
    std::thread accept_thread_;
    std::thread worker_thread_;
    std::mutex clients_mutex_;
    std::vector<int> clients_;
    std::mutex frame_mutex_;
    std::condition_variable frame_cv_;
    std::shared_ptr<const JpegFrame> pending_frame_;
};

struct CenterRangeSnapshot {
    CenterRangeResult result;
    guint64 seq = 0;
    guint64 timestamp_us = 0;
    gint64 capture_us = 0;
    gint64 started_us = 0;
    gint64 completed_us = 0;
    double age_s = -1;

    CenterRangeSnapshot() { result.reason = "pending"; }
};

class JpegFrameSource {
public:
    explicit JpegFrameSource(StreamConfig stream, std::shared_ptr<JpegFrameSource> parent = nullptr)
        : stream_(std::move(stream)), parent_(std::move(parent)) {}

    virtual ~JpegFrameSource() {
        stop();
    }

    bool start() {
        if (stream_.local_jpeg_enabled &&
            !local_server_.start(stream_.local_jpeg_host, stream_.local_jpeg_port, stream_.name)) {
            return false;
        }

        running_ = true;
        started_us_ = g_get_monotonic_time();
        if (parent_) {
            if (stream_.center_range) {
                range_worker_ = std::thread(&JpegFrameSource::range_loop, this);
            }
            worker_ = std::thread(&JpegFrameSource::process_loop, this);
            g_print("[%s] correction worker uses shared source %s\n", stream_.name.c_str(), stream_.source.c_str());
            return true;
        }
        GError *err = nullptr;
        const std::string launch = capture_pipeline();
        pipeline_ = gst_parse_launch(launch.c_str(), &err);
        if (!pipeline_) {
            g_printerr("[%s] capture pipeline parse failed: %s\n",
                       stream_.name.c_str(), err ? err->message : "unknown");
            if (err) {
                g_error_free(err);
            }
            return false;
        }
        if (err) {
            g_error_free(err);
        }

        GstElement *sink = gst_bin_get_by_name(GST_BIN(pipeline_), "capture_sink");
        if (!sink) {
            g_printerr("[%s] capture pipeline missing appsink capture_sink\n", stream_.name.c_str());
            return false;
        }
        sink_ = GST_APP_SINK(sink);
        g_object_set(sink_, "emit-signals", TRUE, "sync", FALSE, "max-buffers", 1, "drop", TRUE, nullptr);
        g_signal_connect(sink_, "new-sample", G_CALLBACK(on_new_sample), this);

        GstStateChangeReturn ret = gst_element_set_state(pipeline_, GST_STATE_PLAYING);
        if (ret == GST_STATE_CHANGE_FAILURE) {
            g_printerr("[%s] failed to start capture pipeline\n", stream_.name.c_str());
            return false;
        }

        g_print("[%s] shared capture pipeline: %s\n", stream_.name.c_str(), launch.c_str());
        return true;
    }

    void stop() {
        running_ = false;
        frame_cv_.notify_all();
        range_cv_.notify_all();
        if (range_worker_.joinable()) {
            range_worker_.join();
        }
        if (worker_.joinable()) {
            worker_.join();
        }
        local_server_.stop();
        if (pipeline_) {
            gst_element_set_state(pipeline_, GST_STATE_NULL);
            gst_object_unref(pipeline_);
            pipeline_ = nullptr;
        }
        if (sink_) {
            gst_object_unref(sink_);
            sink_ = nullptr;
        }
    }

    std::shared_ptr<const JpegFrame> latest() const {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        return latest_;
    }

    std::shared_ptr<const JpegFrame> wait_next(guint64 seq) {
        std::unique_lock<std::mutex> lock(frame_mutex_);
        frame_cv_.wait_for(lock, std::chrono::milliseconds(200), [&] {
            return !running_ || (latest_ && latest_->seq != seq);
        });
        return latest_;
    }

    bool healthy() {
        if (pipeline_) {
            GstBus *bus = gst_element_get_bus(pipeline_);
            GstMessage *msg = gst_bus_pop_filtered(bus, static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS));
            gst_object_unref(bus);
            if (msg) {
                if (GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR) {
                    GError *error = nullptr;
                    gst_message_parse_error(msg, &error, nullptr);
                    g_printerr("[%s] capture failed: %s\n", stream_.name.c_str(), error ? error->message : "unknown");
                    if (error) g_error_free(error);
                } else {
                    g_printerr("[%s] capture EOS\n", stream_.name.c_str());
                }
                gst_message_unref(msg);
                failed_ = true;
            }
        }
        const auto frame = latest();
        const auto last = frame ? frame->monotonic_us : started_us_;
        if (failed_ || static_cast<guint64>(g_get_monotonic_time()) > last + 60000000ULL) {
            g_printerr("[%s] failed or no fresh frame for 60s; exiting for systemd restart\n", stream_.name.c_str());
            return false;
        }
        return true;
    }

    const StreamConfig &stream() const {
        return stream_;
    }

    CenterRangeSnapshot range_snapshot() const {
        std::lock_guard<std::mutex> lock(range_mutex_);
        auto snapshot = range_latest_;
        if (snapshot.capture_us > 0) {
            snapshot.age_s = std::max(0.0, (g_get_monotonic_time() - snapshot.capture_us) / 1000000.0);
            // Never present an indefinitely cached valid distance as current.
            if (snapshot.age_s > 2.5) {
                snapshot.result = CenterRangeResult{};
                snapshot.result.reason = "stale";
            }
        }
        return snapshot;
    }

private:
    void publish(const std::shared_ptr<JpegFrame> &frame) {
        {
            std::lock_guard<std::mutex> lock(frame_mutex_);
            latest_ = frame;
        }
        frame_cv_.notify_all();
        local_server_.broadcast(frame);
    }

    void process_loop() {
        guint64 seq = 0;
        const auto period = std::chrono::microseconds(1000000 / stream_.fps);
        auto next = std::chrono::steady_clock::now();
        try {
            while (running_) {
                const auto input = parent_->wait_next(seq);
                if (!running_) break;
                if (!input || input->seq == seq) continue;
                seq = input->seq;
                const auto now = std::chrono::steady_clock::now();
                if (stream_.limit_processing_fps) {
                    if (now < next) continue;
                    next = now + period;
                }  // Otherwise process every available latest frame, never queue.
                const cv::Mat decoded = cv::imdecode(input->data, cv::IMREAD_COLOR);
                cv::Mat corrected = stream_.undistorter->apply(decoded);
                if (stream_.center_range) {
                    const auto snapshot = range_snapshot();
                    stream_.center_range->draw(corrected, snapshot.result, snapshot.age_s);
                }
                auto frame = std::make_shared<JpegFrame>();
                if (!cv::imencode(".jpg", corrected, frame->data, {cv::IMWRITE_JPEG_QUALITY, stream_.jpeg_quality})) {
                    throw std::runtime_error("corrected JPEG encoding failed");
                }
                frame->seq = input->seq;
                frame->timestamp_us = input->timestamp_us;
                frame->monotonic_us = input->monotonic_us;
                frame->width = input->width;
                frame->height = input->height;
                publish(frame);
            }
        } catch (const std::exception &exc) {
            g_printerr("[%s] correction failed: %s\n", stream_.name.c_str(), exc.what());
            failed_ = true;
        }
    }

    void range_loop() {
        guint64 last_seq = 0;
        while (running_) {
            // One job at a time, latest raw frame only, start-to-start >= 1s.
            // If a job takes >1s, run the next at completion, never catch up.
            const auto next = std::chrono::steady_clock::now() + std::chrono::seconds(1);
            CenterRangeSnapshot snapshot;
            snapshot.started_us = g_get_monotonic_time();
            const auto input = parent_->latest();
            try {
                if (!input) {
                    snapshot.result.reason = "no_frame";
                } else {
                    snapshot.seq = input->seq;
                    snapshot.timestamp_us = input->timestamp_us;
                    snapshot.capture_us = input->monotonic_us;
                    if (snapshot.started_us - snapshot.capture_us > 2500000) {
                        snapshot.result.reason = "stale";
                    } else if (input->seq == last_seq) {
                        snapshot.result.reason = "no_new_frame";
                    } else {
                        last_seq = input->seq;
                        const auto decoded = cv::imdecode(input->data, cv::IMREAD_COLOR);
                        snapshot.result = measure_range(decoded);
                    }
                }
            } catch (const std::exception &exc) {
                snapshot.result = CenterRangeResult{};
                snapshot.result.reason = "processing_error";
                g_printerr("[%s] range failed, video continues: %s\n", stream_.name.c_str(), exc.what());
            }
            snapshot.completed_us = g_get_monotonic_time();
            {
                std::lock_guard<std::mutex> lock(range_mutex_);
                range_latest_ = snapshot;  // Invalid results replace valid ones too.
            }
            Json::Value record;
            record["stream"] = stream_.name;
            record["seq"] = Json::UInt64(snapshot.seq);
            record["timestamp_us"] = Json::UInt64(snapshot.timestamp_us);
            record["started_monotonic_us"] = Json::Int64(snapshot.started_us);
            record["completed_monotonic_us"] = Json::Int64(snapshot.completed_us);
            record["interval_ms"] = 1000;
            record["valid"] = snapshot.result.valid;
            record["reason"] = snapshot.result.reason;
            record["valid_samples"] = snapshot.result.valid_samples;
            record["range_m"] = snapshot.result.valid ? Json::Value(snapshot.result.range_m) : Json::Value();
            record["left_xyz_m"] = Json::Value();
            if (snapshot.result.valid) {
                record["left_xyz_m"] = Json::Value(Json::arrayValue);
                for (int axis = 0; axis < 3; ++axis) record["left_xyz_m"].append(snapshot.result.left_xyz_m[axis]);
            }
            record["processing_ms"] = (snapshot.completed_us - snapshot.started_us) / 1000.0;
            record["capture_age_ms"] = snapshot.capture_us > 0
                ? Json::Value((snapshot.completed_us - snapshot.capture_us) / 1000.0) : Json::Value();
            Json::StreamWriterBuilder writer;
            writer["indentation"] = "";
            g_print("CENTER_RANGE %s\n", Json::writeString(writer, record).c_str());
            std::unique_lock<std::mutex> lock(range_mutex_);
            range_cv_.wait_until(lock, next, [&] { return !running_; });
        }
    }

protected:
    virtual CenterRangeResult measure_range(const cv::Mat &decoded) {
        return stream_.center_range->measure(decoded);
    }

    // Override in offline tests to exercise the identical capture/processing path.
    virtual std::string capture_pipeline() const {
        std::ostringstream pipeline;
        pipeline << "v4l2src device=" << stream_.device
                 << " io-mode=2 do-timestamp=true ! "
                 << caps_for_stream(stream_) << " ! "
                 << "queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream ! "
                 << "appsink name=capture_sink emit-signals=true sync=false max-buffers=1 drop=true";
        return pipeline.str();
    }

private:
    static GstFlowReturn on_new_sample(GstAppSink *sink, gpointer user_data) {
        return static_cast<JpegFrameSource *>(user_data)->handle_sample(sink);
    }

    GstFlowReturn handle_sample(GstAppSink *sink) {
        GstSample *sample = gst_app_sink_pull_sample(sink);
        if (!sample) {
            return GST_FLOW_OK;
        }

        GstBuffer *buffer = gst_sample_get_buffer(sample);
        GstMapInfo map = {};
        if (!buffer || !gst_buffer_map(buffer, &map, GST_MAP_READ)) {
            gst_sample_unref(sample);
            return GST_FLOW_OK;
        }

        auto frame = std::make_shared<JpegFrame>();
        frame->data.assign(map.data, map.data + map.size);
        frame->timestamp_us = static_cast<guint64>(g_get_real_time());
        frame->monotonic_us = static_cast<guint64>(g_get_monotonic_time());
        frame->seq = ++seq_;
        frame->width = stream_.width;
        frame->height = stream_.height;

        gst_buffer_unmap(buffer, &map);
        gst_sample_unref(sample);

        publish(frame);
        return GST_FLOW_OK;
    }

    StreamConfig stream_;
    std::shared_ptr<JpegFrameSource> parent_;
    std::thread worker_;
    std::thread range_worker_;
    mutable std::mutex range_mutex_;
    std::condition_variable range_cv_;
    CenterRangeSnapshot range_latest_;
    std::atomic<bool> running_{false};
    std::atomic<bool> failed_{false};
    guint64 started_us_ = 0;
    std::condition_variable frame_cv_;
    GstElement *pipeline_ = nullptr;
    GstAppSink *sink_ = nullptr;
    mutable std::mutex frame_mutex_;
    std::shared_ptr<const JpegFrame> latest_;
    std::atomic<guint64> seq_{0};
    LocalJpegServer local_server_;
};

static std::string pipeline_for_stream(const StreamConfig &stream) {
    std::ostringstream pipeline;
    pipeline << "( v4l2src device=" << stream.device
             << " io-mode=2 do-timestamp=true ! "
             << caps_for_stream(stream) << " ! ";

    if (stream.output_format == "h264" && stream.format == "h264") {
        pipeline << "queue max-size-buffers=2 leaky=downstream ! "
                 << "h264parse config-interval=1 ! "
                 << "rtph264pay config-interval=1 pt=96 name=pay0 ";
    } else if (stream.output_format == "h264" && is_jpeg_format(stream.format)) {
        pipeline << "queue max-size-buffers=2 max-size-bytes=0 max-size-time=0 leaky=downstream ! "
                 << "jpegdec max-errors=-1 ! ";
        if (needs_resize(stream)) {
            pipeline << "videoscale method=nearest-neighbour add-borders=false ! "
                     << "video/x-raw,width=" << stream.output_width
                     << ",height=" << stream.output_height
                     << ",pixel-aspect-ratio=1/1 ! ";
        }
        pipeline << "videoconvert ! video/x-raw,format=I420 ! "
                 << "queue max-size-buffers=2 leaky=downstream ! "
                 << "x264enc tune=zerolatency speed-preset=ultrafast bitrate="
                 << stream.bitrate_kbps << " key-int-max=" << stream.fps << " ! "
                 << "rtph264pay config-interval=1 pt=96 name=pay0 ";
    } else if (stream.output_format == "h264") {
        pipeline << "videoconvert ! video/x-raw,format=I420 ! "
                 << "queue max-size-buffers=2 leaky=downstream ! "
                 << "x264enc tune=zerolatency speed-preset=ultrafast bitrate="
                 << stream.bitrate_kbps << " key-int-max=" << stream.fps << " ! "
                 << "rtph264pay config-interval=1 pt=96 name=pay0 ";
    } else if (is_jpeg_format(stream.output_format)) {
        pipeline << "queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream ! ";
        if (needs_resize(stream)) {
            pipeline << "jpegdec max-errors=-1 ! "
                     << "videoscale method=nearest-neighbour add-borders=false ! "
                     << "video/x-raw,width=" << stream.output_width
                     << ",height=" << stream.output_height
                     << ",pixel-aspect-ratio=1/1 ! "
                     << "queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream ! "
                     << "jpegenc idct-method=ifast quality=" << stream.jpeg_quality << " ! ";
        }
        pipeline << "rtpjpegpay pt=96 name=pay0 ";
    } else {
        pipeline << "queue max-size-buffers=2 leaky=downstream ! "
                 << "rtpvrawpay pt=96 name=pay0 ";
    }
    pipeline << ")";
    return pipeline.str();
}

static gboolean bus_watch_cb(GstBus *, GstMessage *msg, gpointer user_data) {
    const char *stream_name = static_cast<const char *>(user_data);
    switch (GST_MESSAGE_TYPE(msg)) {
    case GST_MESSAGE_ERROR: {
        GError *err = nullptr;
        gchar *debug = nullptr;
        gst_message_parse_error(msg, &err, &debug);
        g_printerr("[%s] GStreamer error from %s: %s\nDebug info: %s\n",
                   stream_name,
                   GST_OBJECT_NAME(msg->src),
                   err ? err->message : "unknown",
                   debug ? debug : "none");
        if (err) {
            g_error_free(err);
        }
        g_free(debug);
        break;
    }
    case GST_MESSAGE_EOS:
        g_print("[%s] end-of-stream reached\n", stream_name);
        break;
    default:
        break;
    }
    return TRUE;
}

struct MediaConfigureData {
    std::string stream_name;
    JpegFrameSource *frame_source = nullptr;
    int fps = 30;
};

struct AppsrcContext {
    GstElement *appsrc = nullptr;
    JpegFrameSource *frame_source = nullptr;
    std::atomic<guint> source_id{0};
    // appsrc stamps the current media clock; never invent a new zero from the
    // first capture. That zero becomes wrong when shared RTSP media is reused.
    bool leaky_appsrc = false;
    bool log_latency = false;
    std::string stream_name;
    GstCaps *capture_reference = nullptr;
    std::mutex timing_mutex;
    std::deque<std::pair<GstClockTime, guint64>> capture_times;
    gint64 last_latency_log_us = 0;
    double age_sum_ms = 0, age_max_ms = 0;
    guint64 age_samples = 0;
    guint64 duration = GST_SECOND / 30;
    guint64 last_seq = 0;

    ~AppsrcContext() {
        if (capture_reference) gst_caps_unref(capture_reference);
        if (appsrc) gst_object_unref(appsrc);
    }
};

using AppsrcHandle = std::shared_ptr<AppsrcContext>;

static void stop_appsrc_timer(const AppsrcHandle &ctx) {
    const guint id = ctx->source_id.exchange(0);
    if (id) g_source_remove(id);
}

static gboolean push_appsrc_frame_cb(gpointer user_data) {
    // Keep the context alive if RTSP unprepares media on another thread.
    const auto ctx = *static_cast<AppsrcHandle *>(user_data);
    if (!ctx || !ctx->appsrc || !ctx->frame_source) {
        return FALSE;
    }

    std::shared_ptr<const JpegFrame> frame = ctx->frame_source->latest();
    if (!frame || frame->data.empty() || frame->seq == ctx->last_seq) {
        return TRUE;
    }

    guint64 queued = 0;
    g_object_get(ctx->appsrc, "current-level-bytes", &queued, nullptr);
    // 1.20+ can replace queued old frames. On older GStreamer keep the
    // existing bounded fallback rather than allowing an unbounded appsrc FIFO.
    if (!ctx->leaky_appsrc && queued > 0) return TRUE;
    // Do not resend an old last frame after a capture freeze. Allow more time
    // for the full-resolution derived stream's processing than the raw source.
    const guint64 max_age_us = ctx->frame_source->stream().source.empty() ? 250000 : 2000000;
    if (static_cast<guint64>(g_get_monotonic_time()) > frame->monotonic_us + max_age_us) return TRUE;
    GstBuffer *buffer = gst_buffer_new_allocate(nullptr, frame->data.size(), nullptr);
    if (!buffer) {
        return TRUE;
    }
    gst_buffer_fill(buffer, 0, frame->data.data(), frame->data.size());
    GST_BUFFER_PTS(buffer) = GST_CLOCK_TIME_NONE;
    GST_BUFFER_DTS(buffer) = GST_CLOCK_TIME_NONE;
    if (ctx->log_latency) {
        gst_buffer_add_reference_timestamp_meta(buffer, ctx->capture_reference,
                                               frame->monotonic_us * GST_USECOND, GST_CLOCK_TIME_NONE);
    }
    GST_BUFFER_DURATION(buffer) = ctx->duration;
    ctx->last_seq = frame->seq;

    GstFlowReturn ret = gst_app_src_push_buffer(GST_APP_SRC(ctx->appsrc), buffer);
    if (ret != GST_FLOW_OK) {
        ctx->source_id = 0;
        return FALSE;
    }
    return TRUE;
}

// Optional same-clock measurement: USB sample delivery -> H264 payloader.
// This excludes camera exposure/USB buffering, network, decoding and display.
static GstClockTime buffer_running_time(GstPad *pad, GstBuffer *buffer) {
    GstClockTime result = GST_CLOCK_TIME_NONE;
    GstEvent *event = gst_pad_get_sticky_event(pad, GST_EVENT_SEGMENT, 0);
    if (event) {
        const GstSegment *segment = nullptr;
        gst_event_parse_segment(event, &segment);
        if (segment && segment->format == GST_FORMAT_TIME && GST_BUFFER_PTS_IS_VALID(buffer)) {
            result = gst_segment_to_running_time(segment, GST_FORMAT_TIME, GST_BUFFER_PTS(buffer));
        }
        gst_event_unref(event);
    }
    return result;
}

static GstPadProbeReturn latency_probe(GstPad *pad, GstPadProbeInfo *info, gpointer user_data) {
    const auto ctx = static_cast<std::weak_ptr<AppsrcContext> *>(user_data)->lock();
    GstBuffer *buffer = GST_PAD_PROBE_INFO_BUFFER(info);
    if (!ctx || !buffer) return GST_PAD_PROBE_OK;
    const auto pts = buffer_running_time(pad, buffer);
    if (!GST_CLOCK_TIME_IS_VALID(pts)) return GST_PAD_PROBE_OK;
    std::lock_guard<std::mutex> lock(ctx->timing_mutex);
    const bool source_pad = g_strcmp0(GST_PAD_NAME(pad), "src") == 0;
    const auto *meta = source_pad ? gst_buffer_get_reference_timestamp_meta(buffer, ctx->capture_reference) : nullptr;
    if (meta) {
        // On the source pad the capture timestamp is still attached. Never
        // rely on a JPEG decoder or encoder preserving arbitrary buffer meta.
        ctx->capture_times.emplace_back(pts, meta->timestamp / GST_USECOND);
        if (ctx->capture_times.size() > 256) ctx->capture_times.pop_front();
    }
    if (source_pad) return GST_PAD_PROBE_OK;
    const auto it = std::find_if(ctx->capture_times.begin(), ctx->capture_times.end(),
                               [pts](const auto &item) { return item.first == pts; });
    if (it == ctx->capture_times.end()) return GST_PAD_PROBE_OK;
    const gint64 now = g_get_monotonic_time();
    const double age_ms = (now - static_cast<gint64>(it->second)) / 1000.0;
    ctx->capture_times.erase(ctx->capture_times.begin(), std::next(it));
    ctx->age_sum_ms += age_ms;
    ctx->age_max_ms = std::max(ctx->age_max_ms, age_ms);
    ++ctx->age_samples;
    if (now - ctx->last_latency_log_us >= 5000000) {
        g_print("VIDEO_LATENCY stream=%s samples=%" G_GUINT64_FORMAT
                " capture_to_pay_mean_ms=%.1f capture_to_pay_max_ms=%.1f\n",
                ctx->stream_name.c_str(), ctx->age_samples,
                ctx->age_sum_ms / ctx->age_samples, ctx->age_max_ms);
        ctx->age_sum_ms = ctx->age_max_ms = 0;
        ctx->age_samples = 0;
        ctx->last_latency_log_us = now;
    }
    return GST_PAD_PROBE_OK;
}

static void attach_latency_probe(GstElement *element, const char *pad_name, const AppsrcHandle &ctx) {
    if (!element) return;
    GstPad *pad = gst_element_get_static_pad(element, pad_name);
    if (!pad) return;
    gst_pad_add_probe(pad, GST_PAD_PROBE_TYPE_BUFFER, latency_probe,
                      new std::weak_ptr<AppsrcContext>(ctx), [](gpointer data) {
                          delete static_cast<std::weak_ptr<AppsrcContext> *>(data);
                      });
    gst_object_unref(pad);
}

static void appsrc_media_unprepared_cb(GstRTSPMedia *, gpointer user_data) {
    stop_appsrc_timer(*static_cast<AppsrcHandle *>(user_data));
}

struct MediaBusWatch {
    guint id = 0;
    ~MediaBusWatch() { if (id) g_source_remove(id); }
};

static void media_configure(GstRTSPMediaFactory *, GstRTSPMedia *media, gpointer user_data) {
    const auto *configure = static_cast<const MediaConfigureData *>(user_data);
    const char *stream_name = configure ? configure->stream_name.c_str() : "unknown";

    GstElement *pipeline = gst_rtsp_media_get_element(media);
    if (!pipeline) {
        return;
    }
    GstBus *bus = gst_element_get_bus(pipeline);
    if (bus) {
        auto *watch = new MediaBusWatch();
        watch->id = gst_bus_add_watch_full(bus, G_PRIORITY_DEFAULT, bus_watch_cb,
                                           g_strdup(stream_name), g_free);
        g_object_set_data_full(G_OBJECT(media), "video-bus-watch", watch,
                              [](gpointer data) { delete static_cast<MediaBusWatch *>(data); });
        gst_object_unref(bus);
    }

    if (configure && configure->frame_source) {
        GstElement *appsrc = gst_bin_get_by_name_recurse_up(GST_BIN(pipeline), "framesrc");
        if (appsrc) {
            const auto ctx = std::make_shared<AppsrcContext>();
            ctx->appsrc = GST_ELEMENT(gst_object_ref(appsrc));
            ctx->frame_source = configure->frame_source;
            ctx->stream_name = stream_name;
            ctx->leaky_appsrc = g_object_class_find_property(G_OBJECT_GET_CLASS(appsrc), "max-buffers") &&
                                g_object_class_find_property(G_OBJECT_GET_CLASS(appsrc), "leaky-type");
            if (ctx->leaky_appsrc) {
                g_object_set(appsrc, "max-buffers", guint64{1}, "leaky-type", 2, nullptr);
            }
            ctx->log_latency = g_strcmp0(g_getenv("AUV_VIDEO_LATENCY_LOG"), "1") == 0;
            if (ctx->log_latency) {
                ctx->capture_reference = gst_caps_new_empty_simple("timestamp/x-auv-capture-monotonic");
                attach_latency_probe(appsrc, "src", ctx);
                GstElement *pay = gst_bin_get_by_name_recurse_up(GST_BIN(pipeline), "pay0");
                attach_latency_probe(pay, "sink", ctx);
                if (pay) gst_object_unref(pay);
            }
            ctx->duration = gst_util_uint64_scale_int(GST_SECOND, 1, std::max(1, configure->fps));
            guint interval_ms = static_cast<guint>(std::max(1, 1000 / std::max(1, configure->fps)));
            ctx->source_id = g_timeout_add_full(G_PRIORITY_DEFAULT, interval_ms, push_appsrc_frame_cb,
                                                new AppsrcHandle(ctx), [](gpointer data) {
                                                    delete static_cast<AppsrcHandle *>(data);
                                                });
            auto *handle = new AppsrcHandle(ctx);
            g_object_set_data_full(G_OBJECT(media), "appsrc-context", handle, [](gpointer data) {
                auto *owned = static_cast<AppsrcHandle *>(data);
                stop_appsrc_timer(*owned);
                delete owned;
            });
            g_signal_connect(media, "unprepared", G_CALLBACK(appsrc_media_unprepared_cb), handle);
            g_print("[%s] RTSP appsrc connected to shared capture\n", stream_name);
            gst_object_unref(appsrc);
        } else {
            g_printerr("[%s] RTSP appsrc pipeline missing framesrc\n", stream_name);
        }
    }

    gst_object_unref(pipeline);
}

static gboolean cleanup_sessions_cb(gpointer user_data) {
    ServerContext *ctx = static_cast<ServerContext *>(user_data);
    if (!ctx || !ctx->session_pool) {
        return TRUE;
    }

    guint removed = gst_rtsp_session_pool_cleanup(ctx->session_pool);
    if (removed > 0) {
        g_print("RTSP session cleanup on port %s removed %u expired session(s)\n",
                ctx->port.c_str(), removed);
    }
    return TRUE;
}

static void client_closed_cb(GstRTSPClient *, gpointer user_data) {
    ServerContext *ctx = static_cast<ServerContext *>(user_data);
    g_print("RTSP client closed on port %s\n", ctx ? ctx->port.c_str() : "unknown");
    cleanup_sessions_cb(user_data);
}

static void client_connected_cb(GstRTSPServer *, GstRTSPClient *client, gpointer user_data) {
    ServerContext *ctx = static_cast<ServerContext *>(user_data);
    g_print("RTSP client connected on port %s\n", ctx ? ctx->port.c_str() : "unknown");
    g_signal_connect(client, "closed", G_CALLBACK(client_closed_cb), user_data);
    cleanup_sessions_cb(user_data);
}

static std::string appsrc_rtsp_pipeline_for_stream(const StreamConfig &stream) {
    std::ostringstream pipeline;
    pipeline << "( appsrc name=framesrc is-live=true format=time block=false do-timestamp=true min-latency=0 max-bytes=0 "
             << "caps=\"image/jpeg,width=" << stream.width
             << ",height=" << stream.height
             << ",framerate=" << stream.fps << "/1\" ! "
             << "queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream ! ";
    if (stream.output_format == "h264") {
        pipeline << "jpegdec max-errors=-1 ! ";
        if (needs_resize(stream)) {
            pipeline << "videoscale method=nearest-neighbour add-borders=false ! "
                     << "video/x-raw,width=" << stream.output_width
                     << ",height=" << stream.output_height
                     << ",pixel-aspect-ratio=1/1 ! ";
        }
        pipeline << "videoconvert ! video/x-raw,format=I420 ! "
                 << "queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream ! "
                 << "x264enc tune=zerolatency speed-preset=ultrafast threads=2 sliced-threads=true "
                 << "bframes=0 rc-lookahead=0 sync-lookahead=0 ref=1 vbv-buf-capacity=100 bitrate="
                 << stream.bitrate_kbps << " key-int-max=" << stream.fps << " ! "
                 << "video/x-h264,profile=constrained-baseline,stream-format=byte-stream,alignment=au ! "
                 << "rtph264pay config-interval=-1 mtu=1200 pt=96 name=pay0 ";
    } else if (is_jpeg_format(stream.output_format) && needs_resize(stream)) {
        pipeline << "jpegdec max-errors=-1 ! "
                 << "videoscale method=nearest-neighbour add-borders=false ! "
                 << "video/x-raw,width=" << stream.output_width
                 << ",height=" << stream.output_height
                 << ",pixel-aspect-ratio=1/1 ! "
                 << "queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream ! "
                 << "jpegenc idct-method=ifast quality=" << stream.jpeg_quality << " ! "
                 << "rtpjpegpay pt=96 name=pay0 ";
    } else {
        pipeline << "rtpjpegpay pt=96 name=pay0 ";
    }
    pipeline << ")";
    return pipeline.str();
}

static GstRTSPMediaFactory *create_factory(const StreamConfig &stream, JpegFrameSource *frame_source) {
    std::string launch = frame_source ? appsrc_rtsp_pipeline_for_stream(stream) : pipeline_for_stream(stream);
    GstRTSPMediaFactory *factory = gst_rtsp_media_factory_new();
    gst_rtsp_media_factory_set_launch(factory, launch.c_str());
    gst_rtsp_media_factory_set_shared(factory, TRUE);
    gst_rtsp_media_factory_set_latency(factory, 0);
    set_bool_property_if_available(G_OBJECT(factory), "stop-on-disconnect", frame_source ? FALSE : TRUE);
    set_bool_property_if_available(G_OBJECT(factory), "eos-shutdown", frame_source ? FALSE : TRUE);
    if (!frame_source) {
        set_int_property_if_available(G_OBJECT(factory), "suspend-mode", 2);
    }
    auto *configure = new MediaConfigureData();
    configure->stream_name = stream.name;
    configure->frame_source = frame_source;
    configure->fps = stream.fps;
    g_signal_connect_data(factory, "media-configure", G_CALLBACK(media_configure), configure,
                          [](gpointer data, GClosure *) {
                              delete static_cast<MediaConfigureData *>(data);
                          },
                          static_cast<GConnectFlags>(0));
    g_print("[%s] pipeline: %s\n", stream.name.c_str(), launch.c_str());
    return factory;
}

int main(int argc, char *argv[]) {
    gst_init(&argc, &argv);

    const std::string config_path = argc > 1 ? argv[1] : "/opt/base_service/config/base_service.json";
    // Calibration can start a temporary raw-only server without exposing it on the LAN.
    const char *bind_address = "0.0.0.0";
    if (argc == 3 && std::string(argv[2]) == "--loopback") {
        bind_address = "127.0.0.1";
    } else if (argc > 2) {
        g_printerr("Usage: robot-video [CONFIG [--loopback]]\n");
        return 2;
    }

    std::vector<StreamConfig> streams;
    try {
        streams = load_streams(config_path);
    } catch (const std::exception &exc) {
        std::cerr << "robot-video config error: " << exc.what() << std::endl;
        return 2;
    }

    if (streams.empty()) {
        g_print("Video disabled in configuration.\n");
        return 0;
    }
    wait_for_configured_devices(streams);

    GMainLoop *loop = g_main_loop_new(nullptr, FALSE);
    std::map<std::string, ServerContext> servers;
    std::vector<std::shared_ptr<JpegFrameSource>> frame_sources;
    std::map<std::string, JpegFrameSource *> frame_source_by_name;

    for (const auto &stream : streams) {
        if (!is_jpeg_format(stream.format)) {
            continue;
        }
        std::shared_ptr<JpegFrameSource> parent;
        for (const auto &candidate : frame_sources) {
            if (candidate->stream().name == stream.source) parent = candidate;
        }
        auto source = std::make_shared<JpegFrameSource>(stream, parent);
        if (!source->start()) {
            g_printerr("[%s] failed to start shared JPEG capture\n", stream.name.c_str());
            return 1;
        }
        frame_source_by_name[stream.name] = source.get();
        frame_sources.push_back(std::move(source));
    }

    for (const auto &stream : streams) {
        ServerContext &ctx = servers[stream.parsed_url.port];
        if (!ctx.server) {
            ctx.port = stream.parsed_url.port;
            ctx.server = gst_rtsp_server_new();
            gst_rtsp_server_set_address(ctx.server, bind_address);
            gst_rtsp_server_set_service(ctx.server, stream.parsed_url.port.c_str());
            ctx.mounts = gst_rtsp_server_get_mount_points(ctx.server);
            ctx.session_pool = gst_rtsp_server_get_session_pool(ctx.server);
            ctx.cleanup_source = g_timeout_add_seconds(2, cleanup_sessions_cb, &ctx);
            g_signal_connect(ctx.server, "client-connected", G_CALLBACK(client_connected_cb), &ctx);
        }

        JpegFrameSource *frame_source = nullptr;
        auto source_it = frame_source_by_name.find(stream.name);
        if (source_it != frame_source_by_name.end()) {
            frame_source = source_it->second;
        }
        GstRTSPMediaFactory *factory = create_factory(stream, frame_source);
        gst_rtsp_mount_points_add_factory(ctx.mounts, stream.parsed_url.path.c_str(), factory);
        g_print("[%s] mounted %s\n", stream.name.c_str(), stream.url.c_str());
    }

    for (auto &entry : servers) {
        ServerContext &ctx = entry.second;
        ctx.server_source = gst_rtsp_server_attach(ctx.server, nullptr);
        if (ctx.server_source == 0) {
            g_printerr("failed to attach RTSP server on port %s\n", entry.first.c_str());
            return 1;
        }
        g_object_unref(ctx.mounts);
        ctx.mounts = nullptr;
        g_print("RTSP server listening on %s:%s\n", bind_address, entry.first.c_str());
    }

    struct HealthContext {
        GMainLoop *loop;
        const std::vector<std::shared_ptr<JpegFrameSource>> *sources;
        bool failed = false;
    } health{loop, &frame_sources};
    const guint watchdog = g_timeout_add_seconds(1, [](gpointer data) -> gboolean {
        auto *h = static_cast<HealthContext *>(data);
        for (const auto &source : *h->sources) {
            if (!source->healthy()) {
                h->failed = true;
                g_main_loop_quit(h->loop);
                break;
            }
        }
        return TRUE;
    }, &health);
    auto quit = [](gpointer data) -> gboolean { g_main_loop_quit(static_cast<GMainLoop *>(data)); return G_SOURCE_CONTINUE; };
    const guint sigterm = g_unix_signal_add(SIGTERM, quit, loop);
    const guint sigint = g_unix_signal_add(SIGINT, quit, loop);
    g_main_loop_run(loop);
    g_source_remove(watchdog);
    g_source_remove(sigterm);
    g_source_remove(sigint);

    g_main_loop_unref(loop);
    for (auto &entry : servers) {
        ServerContext &ctx = entry.second;
        if (ctx.server) {
            if (ctx.server_source) g_source_remove(ctx.server_source);
            if (ctx.cleanup_source != 0) {
                g_source_remove(ctx.cleanup_source);
            }
            if (ctx.session_pool) {
                gst_rtsp_session_pool_cleanup(ctx.session_pool);
                g_object_unref(ctx.session_pool);
            }
            g_object_unref(ctx.server);
        }
    }
    return health.failed ? 1 : 0;
}
