// Exercise production threads using a synthetic camera, without touching V4L2.
#define main robot_video_entrypoint
#include "../main.cpp"
#undef main
#include <functional>

static void require(bool value, const char *message) {
    if (!value) throw std::runtime_error(message);
}

static bool wait_for(const std::function<bool()> &condition, int milliseconds = 5000) {
    const auto deadline = g_get_monotonic_time() + milliseconds * 1000LL;
    while (g_get_monotonic_time() < deadline) {
        if (condition()) return true;
        g_usleep(10000);
    }
    return condition();
}

class SyntheticCamera : public JpegFrameSource {
public:
    using JpegFrameSource::JpegFrameSource;
protected:
    std::string capture_pipeline() const override {
        return "videotestsrc is-live=true pattern=ball ! video/x-raw,width=3840,height=1080,framerate=5/1 "
               "! jpegenc quality=90 ! appsink name=capture_sink";
    }
};

class SlowRangeSource : public JpegFrameSource {
public:
    using JpegFrameSource::JpegFrameSource;
    ~SlowRangeSource() override { stop(); }
    std::atomic<int> calls{0};
    std::atomic<int> delay_ms{1500};
    std::atomic<int> mode{0};  // valid / invalid / exception
protected:
    CenterRangeResult measure_range(const cv::Mat &) override {
        ++calls;
        std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms.load()));
        if (mode == 2) throw std::runtime_error("injected matching error");
        CenterRangeResult result;
        result.valid = mode == 0;
        result.reason = result.valid ? "ok" : "no_match";
        result.range_m = result.valid ? 1.25 : 0;
        return result;
    }
};

int main(int argc, char **argv) {
    gst_init(&argc, &argv);
    try {
        require(argc == 2, "config path required");
        auto configs = load_streams(argv[1]);
        const auto range = std::find_if(configs.begin(), configs.end(), [](const auto &s) { return bool(s.center_range); });
        require(range != configs.end(), "range profile required");
        const auto source = std::find_if(configs.begin(), configs.end(), [&](const auto &s) { return s.name == range->source; });
        require(source != configs.end(), "range source required");
        require(range->fps == source->fps && !range->limit_processing_fps,
                "derived stream should inherit source FPS without processing cap");
        for (auto &c : configs) { c.local_jpeg_enabled = false; c.fps = 5; }
        auto raw = std::make_shared<SyntheticCamera>(*source);
        auto video = std::make_shared<SlowRangeSource>(*range, raw);
        require(video->range_snapshot().result.reason == "pending", "initial cache not pending");
        require(raw->start(), "synthetic camera failed");
        require(wait_for([&] { return static_cast<bool>(raw->latest()); }), "no camera input");
        require(video->start(), "derived source failed");
        require(wait_for([&] { return video->calls > 0; }), "range worker did not start");
        int frames = 0;
        guint64 seq = 0;
        const auto deadline = g_get_monotonic_time() + 1100000;
        while (g_get_monotonic_time() < deadline) {
            const auto frame = video->latest();
            if (frame && frame->seq != seq) { ++frames; seq = frame->seq; }
            g_usleep(10000);
        }
        require(frames >= 3, "slow 1.5s matching blocked continuous video");
        require(video->range_snapshot().completed_us == 0, "slow job unexpectedly finished early");
        require(wait_for([&] { return video->range_snapshot().result.valid; }), "valid result not cached");
        auto first = video->range_snapshot();
        require(first.result.range_m == 1.25 && first.age_s >= 1.4, "cached value/sample age wrong");
        require(first.started_us - first.capture_us < 300000, "range job used queued old input");

        video->delay_ms = 50;
        video->mode = 1;
        require(wait_for([&] { return video->range_snapshot().result.reason == "no_match"; }),
                "invalid result did not replace valid cache");
        auto second = video->range_snapshot();
        require(!second.result.valid && second.started_us - first.started_us >= 1000000,
                "jobs overlapped or ran faster than 1Hz");
        require(second.seq > first.seq && second.started_us - second.capture_us < 300000,
                "next job did not sample latest frame");

        video->mode = 2;
        require(wait_for([&] { return video->range_snapshot().result.reason == "processing_error"; }),
                "matching exception not exposed as invalid result");
        auto third = video->range_snapshot();
        require(third.started_us - second.started_us >= 1000000, "matching rate exceeded 1Hz");
        seq = video->latest()->seq;
        require(wait_for([&] { return video->latest()->seq > seq; }) && video->healthy(),
                "matching exception stopped video");

        video->mode = 0;
        require(wait_for([&] { return video->range_snapshot().result.valid; }), "worker failed to recover");
        raw->stop();
        require(wait_for([&] { return video->range_snapshot().result.reason == "stale"; }, 5000),
                "stopped camera left an indefinitely valid distance");
        require(!video->range_snapshot().result.valid, "stale result still valid");
        const auto before_stop = g_get_monotonic_time();
        video->stop();
        require(g_get_monotonic_time() - before_stop < 1500000, "stop did not interrupt worker timer");
        const auto count = video->calls.load();
        g_usleep(250000);
        require(video->calls == count, "range worker survived stop");
        std::cout << "Async 1Hz range / continuous video / latest-only / invalid/error/stale / stop: PASS ("
                  << frames << " video frames during first 1.1s matching block)\n";
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
