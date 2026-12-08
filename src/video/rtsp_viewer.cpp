// Standalone C++/GStreamer low-latency viewer. No Python/OpenCV VideoCapture.
#include <gst/gst.h>
#include <glib-unix.h>
#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <iostream>
#include <mutex>
#include <string>
#include <stdexcept>
#include <vector>

struct Stats {
    std::mutex mutex;
    guint64 frames = 0;
    gint64 started_us = 0, first_us = 0, last_us = 0;
    double max_gap_ms = 0;
    int width = 0, height = 0;
    std::vector<double> timeline_lag_ms;
};

static GstPadProbeReturn decoded_frame(GstPad *pad, GstPadProbeInfo *info, gpointer data) {
    auto &stats = *static_cast<Stats *>(data);
    GstBuffer *buffer = GST_PAD_PROBE_INFO_BUFFER(info);
    if (!buffer) return GST_PAD_PROBE_OK;
    const gint64 now = g_get_monotonic_time();
    GstClockTime running_pts = GST_CLOCK_TIME_NONE;
    GstEvent *event = gst_pad_get_sticky_event(pad, GST_EVENT_SEGMENT, 0);
    if (event) {
        const GstSegment *segment = nullptr;
        gst_event_parse_segment(event, &segment);
        if (segment && segment->format == GST_FORMAT_TIME && GST_BUFFER_PTS_IS_VALID(buffer))
            running_pts = gst_segment_to_running_time(segment, GST_FORMAT_TIME, GST_BUFFER_PTS(buffer));
        gst_event_unref(event);
    }
    auto *element = gst_pad_get_parent_element(pad);
    GstClock *clock = element ? gst_element_get_clock(element) : nullptr;
    double lag = NAN;
    if (clock && GST_CLOCK_TIME_IS_VALID(running_pts)) {
        const auto base = gst_element_get_base_time(element);
        const auto current = gst_clock_get_time(clock);
        if (GST_CLOCK_TIME_IS_VALID(base) && current >= base)
            lag = (static_cast<double>(current - base) - static_cast<double>(running_pts)) / GST_MSECOND;
    }
    if (clock) gst_object_unref(clock);
    if (element) gst_object_unref(element);
    std::lock_guard<std::mutex> lock(stats.mutex);
    if (!stats.width) {
        GstCaps *caps = gst_pad_get_current_caps(pad);
        if (caps) {
            const auto *s = gst_caps_get_structure(caps, 0);
            gst_structure_get_int(s, "width", &stats.width);
            gst_structure_get_int(s, "height", &stats.height);
            gst_caps_unref(caps);
        }
    }
    // Exclude connection setup and decoder warm-up from the steady-state sample.
    if (now - stats.started_us >= 3000000) {
        if (!stats.first_us) stats.first_us = now;
        if (stats.last_us) stats.max_gap_ms = std::max(stats.max_gap_ms, (now - stats.last_us) / 1000.0);
        stats.last_us = now;
        ++stats.frames;
        // Bound statistics for an indefinitely running display (recent samples).
        if (std::isfinite(lag)) {
            if (stats.timeline_lag_ms.size() >= 100000) stats.timeline_lag_ms.erase(stats.timeline_lag_ms.begin(), stats.timeline_lag_ms.begin() + 50000);
            stats.timeline_lag_ms.push_back(lag);
        }
    }
    return GST_PAD_PROBE_OK;
}

static double percentile(std::vector<double> values, double fraction) {
    if (values.empty()) return 0;
    std::sort(values.begin(), values.end());
    return values[static_cast<size_t>((values.size() - 1) * fraction)];
}

int main(int argc, char **argv) {
    gst_init(&argc, &argv);
    std::string url, transport = "tcp";
    int seconds = 0, latency_ms = 50, preview_w = 0, preview_h = 0;
    bool headless = false;
    try {
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg == "--headless") headless = true;
            else if ((arg == "--seconds" || arg == "--latency-ms" || arg == "--transport" || arg == "--preview-size") && i + 1 < argc) {
                const std::string value = argv[++i];
                if (arg == "--seconds") seconds = std::stoi(value);
                else if (arg == "--latency-ms") latency_ms = std::stoi(value);
                else if (arg == "--preview-size") {
                    char trailing = 0;
                    if (std::sscanf(value.c_str(), "%4dx%4d%c", &preview_w, &preview_h, &trailing) != 2 ||
                        preview_w < 16 || preview_h < 16 || preview_w > 3840 || preview_h > 2160) {
                        throw std::runtime_error("invalid preview size (expected WIDTHxHEIGHT)");
                    }
                } else transport = value;
            } else if (arg.rfind("rtsp://", 0) == 0 && url.empty()) url = arg;
            else throw std::runtime_error("unknown/incomplete argument: " + arg);
        }
        if (url.empty() || seconds < 0 || latency_ms < 0 || (transport != "tcp" && transport != "udp"))
            throw std::runtime_error("Usage: auv-rtsp-viewer rtsp://HOST:8554/raw [--headless] [--seconds 60] [--latency-ms 50] [--transport tcp|udp] [--preview-size WIDTHxHEIGHT]");
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 2;
    }
    const std::string resize = preview_w > 0
        ? "videoscale ! video/x-raw,width=" + std::to_string(preview_w) + ",height=" +
            std::to_string(preview_h) + ",pixel-aspect-ratio=1/1 ! "
        : "";
    const std::string launch =
        "rtspsrc name=source protocols=" + transport + " latency=" + std::to_string(latency_ms) +
        " drop-on-latency=true buffer-mode=none tcp-timeout=5000000 ! "
        "application/x-rtp,media=video,encoding-name=H264 ! rtph264depay ! h264parse ! "
        "avdec_h264 max-threads=2 thread-type=slice ! identity name=decoded silent=true ! "
        "queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream ! " +
        (headless ? "fakesink sync=false async=false enable-last-sample=false" :
                    "videoconvert ! " + resize + "autovideosink sync=false");
    GError *error = nullptr;
    GstElement *pipeline = gst_parse_launch(launch.c_str(), &error);
    if (!pipeline || error) {
        std::cerr << "Pipeline error: " << (error ? error->message : "unknown") << '\n';
        if (error) g_error_free(error);
        if (pipeline) gst_object_unref(pipeline);
        return 1;
    }
    GstElement *source = gst_bin_get_by_name(GST_BIN(pipeline), "source");
    g_object_set(source, "location", url.c_str(), nullptr);
    gst_object_unref(source);
    Stats stats;
    stats.started_us = g_get_monotonic_time();
    auto *decoded = gst_bin_get_by_name(GST_BIN(pipeline), "decoded");
    auto *pad = gst_element_get_static_pad(decoded, "src");
    const auto probe = gst_pad_add_probe(pad, GST_PAD_PROBE_TYPE_BUFFER, decoded_frame, &stats, nullptr);
    GstBus *bus = gst_element_get_bus(pipeline);
    int result = 0;
    bool quit = false;
    const auto sigint = g_unix_signal_add(SIGINT, [](gpointer p) -> gboolean {
        *static_cast<bool *>(p) = true; return G_SOURCE_CONTINUE;
    }, &quit);
    const auto sigterm = g_unix_signal_add(SIGTERM, [](gpointer p) -> gboolean {
        *static_cast<bool *>(p) = true; return G_SOURCE_CONTINUE;
    }, &quit);
    std::cerr << "C++/GStreamer " << gst_version_string() << " " << url << '\n' << launch << '\n';
    if (gst_element_set_state(pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) result = 1;
    while (!result && !quit) {
        for (int i = 0; i < 16 && g_main_context_iteration(nullptr, FALSE); ++i) {}
        if (seconds && g_get_monotonic_time() - stats.started_us >= seconds * 1000000LL) break;
        GstMessage *msg = gst_bus_timed_pop_filtered(bus, 50 * GST_MSECOND,
            static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS));
        if (msg) {
            if (GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR) {
                GError *err = nullptr; gchar *debug = nullptr;
                gst_message_parse_error(msg, &err, &debug);
                std::cerr << "Stream error: " << (err ? err->message : "unknown") << " " << (debug ? debug : "") << '\n';
                g_clear_error(&err); g_free(debug); result = 1;
            }
            gst_message_unref(msg); break;
        }
        std::lock_guard<std::mutex> lock(stats.mutex);
        const auto last = stats.last_us ? stats.last_us : stats.started_us;
        if (g_get_monotonic_time() - last > 15000000) {
            std::cerr << "No decoded frame for 15 seconds\n"; result = 1;
        }
    }
    gst_element_set_state(pipeline, GST_STATE_NULL);
    gst_pad_remove_probe(pad, probe);
    g_source_remove(sigint); g_source_remove(sigterm);
    gst_object_unref(pad); gst_object_unref(decoded); gst_object_unref(bus); gst_object_unref(pipeline);
    const double wall = (stats.last_us - stats.first_us) / 1000000.0;
    std::cout << "{\"width\":" << stats.width << ",\"height\":" << stats.height
              << ",\"frames\":" << stats.frames << ",\"fps\":" << (wall > 0 ? (stats.frames - 1) / wall : 0)
              << ",\"max_gap_ms\":" << stats.max_gap_ms
              << ",\"receiver_timeline_lag_p50_ms\":" << percentile(stats.timeline_lag_ms, .50)
              << ",\"receiver_timeline_lag_p95_ms\":" << percentile(stats.timeline_lag_ms, .95) << "}\n";
    // Timeline lag is a receiver scheduling diagnostic, NOT glass-to-glass latency.
    return !result && stats.frames > 0 ? 0 : 1;
}
