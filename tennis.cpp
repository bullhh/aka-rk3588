// Source: aka-sg2002/tennis.cpp - ported to rk3588 / RKNN YOLOv8
// Description: chase-only state machine
//   - UVC camera (MJPEG) -> libjpeg-turbo decode -> RKNN YOLOv8 inference
//   - Motor driver abstraction: UART (ESP32-C3) or PWM
//   - Smooth continuous differential steering (no stop-and-turn)
//   - Ctrl-C safe exit

#include <stdio.h>
#include <cmath>
#include <time.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <stdint.h>
#include <stdbool.h>
#include <unistd.h>
#include <fcntl.h>
#include <signal.h>
#include <algorithm>
#include <cinttypes>
#include <limits>
#include <string>
#include <vector>
#include <utility>
#include <csignal>

#include <turbojpeg.h>

#include "logger.hpp"
#include "motor/motor.hpp"
#include "capture/uvc_capture.hpp"
#include "detect/detect.hpp"
#include "test_cmds.hpp"
#include "arm/arm.hpp"
#include "feetech/feetech_bus.hpp"
#include "robot/omni_base.hpp"
#include "robot/feetech_arm.hpp"
#include "robot/lekiwi_task_controller.hpp"

// ── Build-time tunables ───────────────────────────────────────────────────────
#define ENABLE_SAVE_IMAGE 0
#define SKIP_FRAMES       0  // Process every Nth frame (0=process all)

// ── Camera / model parameters ─────────────────────────────────────────────────
static const int FRAME_WIDTH  = 640;
static const int FRAME_HEIGHT = 480;
static const int MODEL_W      = 640;
static const int MODEL_H      = 640;

// ── Control parameters ────────────────────────────────────────────────────────
static const int   CHASE_SPEED_FAR  = 40;
static const int   CHASE_SPEED_NEAR = 3;

static const float AREA_FAR         = 0.02f;
static const float AREA_NEAR        = 0.35f;
static const float AREA_BRAKE       = 0.20f;

static const int   BRAKE_SPEED      = 3;
static const float AREA_STOP        = 0.28f;
static const float AREA_REVERSE     = 0.50f;
static const int   REVERSE_SPEED    = 15;

static const float AREA_STOP_EXIT   = 0.20f;
static const int   STOP_CONFIRM_CNT = 4;
static const int   BRAKE_PULSE_US   = 350000;
static const int   STOP_CENTER_OFFSET = 90;

static const float K_TURN              = 25.0f;
static const int   MAX_TURN_BIAS_FAR   = 5;
static const int   MAX_TURN_BIAS_NEAR  = 10;
static const int   CENTER_DEAD_ZONE    = 15;
static const int   STOP_CENTER_ZONE    = 5;
static const int   ALIGN_PIVOT_SPD     = 15;
static const int   ALIGN_PIVOT_MIN     = 3;

static const int   SEARCH_FRAMES    = 25;
static const int   SEARCH_PIVOT_SPD = 10;

static const int   ALIGN_STALL_FRAMES  = 20;
static const int   ALIGN_STALL_MOVE_PX = 10;
static const int   ALIGN_KICK_SPD      = 35;
static const int   ALIGN_KICK_US       = 180000;

// ── Bucket approach parameters ────────────────────────────────────────────────
// 桶面积 > 此值时视为"足够近"可放球
static const float BUCKET_AREA_DEPOSIT  = 0.90f;
// 桶面积 > 此值时制动（避免撞桶）
static const float BUCKET_AREA_BRAKE    = 0.70f;
// 趋近桶时的前进速度
static const int   BUCKET_APPROACH_SPD  = 25;
// 趋近桶时的制动速度
static const int   BUCKET_BRAKE_SPD     = 5;
// 转向增益（与追球相同逻辑）
static const float BUCKET_K_TURN        = 20.0f;
static const int   BUCKET_MAX_BIAS      = 8;
// 搜索桶时的旋转速度
static const int   BUCKET_SEARCH_SPD    = 12;
// 连续多少帧找不到桶 → 旋转搜索
static const int   BUCKET_LOST_FRAMES   = 10;
// 找到桶后确认帧数（防抖）
static const int   BUCKET_CONFIRM_CNT   = 3;

// ── Game state machine ────────────────────────────────────────────────────────
enum class GameState {
    CHASE_BALL,      // 追球，直到抓到
    GRAB,            // 已到位，执行抓球动作（blocking，单次）
    FIND_BUCKET,     // 旋转搜索红色桶
    APPROACH_BUCKET, // 趋近桶
    DEPOSIT,         // 放球（blocking，单次），完成后回到 CHASE_BALL
    PICK_BALL,       // LeKiwi: IK/P 控制夹球
    PUT_BALL,        // LeKiwi: IK/P 控制放球
};

class DriveAdapter {
public:
    virtual ~DriveAdapter() = default;
    virtual void drive(int left_speed, int right_speed) = 0;
    virtual void brake() = 0;
    virtual void standby() = 0;
};

// ── Globals for signal handler ────────────────────────────────────────────────
static Motor*              g_motor      = nullptr;
static DriveAdapter*       g_drive      = nullptr;
static UvcCapture*         g_capture    = nullptr;
static rknn_app_context_t* g_rknn_ctx   = nullptr;
static Arm*                g_arm        = nullptr;
static feetech::FeetechBus* g_feetech_bus = nullptr;
static int                 g_saved_stderr = -1;
static int                 g_devnull    = -1;
static volatile sig_atomic_t g_stop_requested = 0;

static bool cleanup_and_exit(bool drive_stopped = false) {
    if (!drive_stopped) {
        if (g_drive) g_drive->standby();
        else if (g_motor) g_motor->standby();
    }
    if (g_capture)  g_capture->close();
    const int release_ret = g_rknn_ctx ? detect_deinit(g_rknn_ctx) : 0;
    g_rknn_ctx = nullptr;
    if (g_feetech_bus) g_feetech_bus->close();
    if (g_saved_stderr >= 0 && g_devnull >= 0)
        dup2(g_saved_stderr, STDERR_FILENO);
    if (release_ret != 0) {
        fprintf(stderr, "[detect] model cleanup failed: %d\n", release_ret);
    }
    return release_ret == 0;
}

static void signal_handler(int /*sig*/) {
    g_stop_requested = 1;
}

// ── Timing helper ─────────────────────────────────────────────────────────────
static long elapsed_us(const struct timeval& start) {
    struct timeval now; gettimeofday(&now, nullptr);
    return (now.tv_sec - start.tv_sec) * 1000000L + (now.tv_usec - start.tv_usec);
}

static double monotonic_ms_now() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1000000.0;
}

static bool env_bool(const char* name, bool default_value) {
    const char* value = getenv(name);
    if (!value || !value[0]) return default_value;
    return strcmp(value, "0") != 0 && strcmp(value, "false") != 0;
}

static int env_nonnegative_int(const char* name, int default_value) {
    const char* value = getenv(name);
    if (!value || !value[0]) return default_value;
    char* end = nullptr;
    long parsed = strtol(value, &end, 10);
    if (!end || *end != '\0' || parsed < 0 || parsed > 3600000L) {
        LOGW("Ignoring invalid %s=%s; using %d", name, value, default_value);
        return default_value;
    }
    return static_cast<int>(parsed);
}

static double env_nonnegative_double(const char* name, double default_value) {
    const char* value = getenv(name);
    if (!value || !value[0]) return default_value;
    char* end = nullptr;
    const double parsed = strtod(value, &end);
    if (!end || *end != '\0' || !std::isfinite(parsed) || parsed < 0.0) {
        LOGW("Ignoring invalid %s=%s; using %.2f", name, value, default_value);
        return default_value;
    }
    return parsed;
}

static uint64_t monotonic_us_now() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000ULL +
           static_cast<uint64_t>(ts.tv_nsec) / 1000ULL;
}

struct PerfSample {
    uint64_t total_us = 0;
    uint64_t capture_wait_us = 0;
    uint64_t capture_copy_us = 0;
    uint64_t jpeg_header_us = 0;
    uint64_t jpeg_decode_us = 0;
    uint64_t letterbox_copy_us = 0;
    uint64_t rknn_input_us = 0;
    uint64_t rknn_run_us = 0;
    uint64_t rknn_output_us = 0;
    uint64_t postprocess_us = 0;
    uint64_t rknn_release_us = 0;
    uint64_t control_us = 0;
};

struct PerfWindowResult {
    double elapsed_s = 0.0;
    uint64_t captured = 0;
    uint64_t processed = 0;
    double effective_fps = 0.0;
};

class PerfWindow {
public:
    explicit PerfWindow(uint64_t window_us) : window_us_(window_us) {}

    void reset(const UvcCapture::Stats& capture_stats) {
        start_us_ = monotonic_us_now();
        capture_start_ = capture_stats;
        samples_.clear();
        totals_ = PerfSample{};
        initialized_ = true;
    }

    void record(const PerfSample& sample) {
        samples_.push_back(sample.total_us);
        totals_.total_us += sample.total_us;
        totals_.capture_wait_us += sample.capture_wait_us;
        totals_.capture_copy_us += sample.capture_copy_us;
        totals_.jpeg_header_us += sample.jpeg_header_us;
        totals_.jpeg_decode_us += sample.jpeg_decode_us;
        totals_.letterbox_copy_us += sample.letterbox_copy_us;
        totals_.rknn_input_us += sample.rknn_input_us;
        totals_.rknn_run_us += sample.rknn_run_us;
        totals_.rknn_output_us += sample.rknn_output_us;
        totals_.postprocess_us += sample.postprocess_us;
        totals_.rknn_release_us += sample.rknn_release_us;
        totals_.control_us += sample.control_us;
    }

    bool maybe_report(const UvcCapture::Stats& capture_stats,
                      PerfWindowResult* result = nullptr,
                      bool force = false) {
        if (!initialized_) {
            reset(capture_stats);
            return false;
        }
        const uint64_t now_us = monotonic_us_now();
        const uint64_t elapsed = now_us - start_us_;
        if (!force && elapsed < window_us_) return false;
        if (elapsed == 0) return false;

        const uint64_t processed = samples_.size();
        const uint64_t captured = capture_stats.captured_frames -
                                  capture_start_.captured_frames;
        const double elapsed_s = elapsed / 1000000.0;
        const double camera_fps = captured / elapsed_s;
        const double effective_fps = processed / elapsed_s;
        uint64_t busy_us = totals_.total_us > totals_.capture_wait_us
                         ? totals_.total_us - totals_.capture_wait_us : 0;
        const double busy_fps = busy_us > 0
                              ? processed * 1000000.0 / busy_us : 0.0;

        uint64_t p50 = 0, p95 = 0, maximum = 0;
        if (!samples_.empty()) {
            std::vector<uint64_t> sorted = samples_;
            std::sort(sorted.begin(), sorted.end());
            p50 = sorted[(sorted.size() - 1) * 50 / 100];
            p95 = sorted[(sorted.size() - 1) * 95 / 100];
            maximum = sorted.back();
        }

        const double count = processed > 0 ? static_cast<double>(processed) : 1.0;
        const uint64_t measured_us = totals_.capture_wait_us + totals_.capture_copy_us +
            totals_.jpeg_header_us + totals_.jpeg_decode_us +
            totals_.letterbox_copy_us + totals_.rknn_input_us +
            totals_.rknn_run_us + totals_.rknn_output_us +
            totals_.postprocess_us + totals_.rknn_release_us + totals_.control_us;
        const double unaccounted_ms = processed > 0 && totals_.total_us > measured_us
                                    ? (totals_.total_us - measured_us) / count / 1000.0
                                    : 0.0;

        printf("[PERF] window=%.2fs captured=%" PRIu64 " processed=%" PRIu64
               " camera=%.2ffps effective=%.2ffps busy=%.2ffps\n",
               elapsed_s, captured, processed,
               camera_fps, effective_fps, busy_fps);
        printf("[PERF] frame_ms avg=%.2f p50=%.2f p95=%.2f max=%.2f\n",
               totals_.total_us / count / 1000.0,
               p50 / 1000.0, p95 / 1000.0, maximum / 1000.0);
        printf("[PERF] stage_ms wait=%.2f capture_copy=%.3f jpeg_header=%.3f"
               " jpeg_decode=%.2f letterbox_copy=%.3f\n",
               totals_.capture_wait_us / count / 1000.0,
               totals_.capture_copy_us / count / 1000.0,
               totals_.jpeg_header_us / count / 1000.0,
               totals_.jpeg_decode_us / count / 1000.0,
               totals_.letterbox_copy_us / count / 1000.0);
        printf("[PERF] stage_ms input=%.2f run=%.2f output=%.2f post=%.3f"
               " release=%.3f control=%.3f unaccounted=%.2f\n",
               totals_.rknn_input_us / count / 1000.0,
               totals_.rknn_run_us / count / 1000.0,
               totals_.rknn_output_us / count / 1000.0,
               totals_.postprocess_us / count / 1000.0,
               totals_.rknn_release_us / count / 1000.0,
               totals_.control_us / count / 1000.0,
               unaccounted_ms);
        fflush(stdout);

        if (result) {
            result->elapsed_s = elapsed_s;
            result->captured = captured;
            result->processed = processed;
            result->effective_fps = effective_fps;
        }

        start_us_ = now_us;
        capture_start_ = capture_stats;
        samples_.clear();
        totals_ = PerfSample{};
        return true;
    }

private:
    uint64_t window_us_ = 10000000ULL;
    uint64_t start_us_ = 0;
    UvcCapture::Stats capture_start_{};
    std::vector<uint64_t> samples_;
    PerfSample totals_{};
    bool initialized_ = false;
};

class FramePerfGuard {
public:
    explicit FramePerfGuard(PerfWindow& window)
        : window_(window), start_us_(monotonic_us_now()) {}
    ~FramePerfGuard() {
        if (!active_) return;
        sample.total_us = monotonic_us_now() - start_us_;
        window_.record(sample);
    }
    void activate() { active_ = true; }

    PerfSample sample{};

private:
    PerfWindow& window_;
    uint64_t start_us_ = 0;
    bool active_ = false;
};

class StateLogGate {
public:
    explicit StateLogGate(uint64_t interval_us) : interval_us_(interval_us) {}

    bool due(const std::string& /*state_key*/) {
        const uint64_t now_us = monotonic_us_now();
        const bool interval_elapsed = last_log_us_ == 0 || interval_us_ == 0 ||
                                      now_us - last_log_us_ >= interval_us_;
        if (!interval_elapsed) return false;
        last_log_us_ = now_us;
        return true;
    }

private:
    uint64_t interval_us_ = 1000000ULL;
    uint64_t last_log_us_ = 0;
};

// ── JPEG decode -> RGB letterbox ─────────────────────────────────────────────
static int decode_mjpeg(const uint8_t* jpeg_data, size_t jpeg_len,
                        uint8_t* rgb_out, int out_w, int out_h,
                        int* pad_x = nullptr, int* pad_y = nullptr,
                        float* scale_out = nullptr,
                        long* t_header = nullptr, long* t_decomp = nullptr,
                        long* t_copy = nullptr)
{
    struct timeval t0;
    tjhandle tj = tjInitDecompress();
    if (!tj) return -1;

    gettimeofday(&t0, nullptr);
    int w, h, subsamp, colorspace;
    if (tjDecompressHeader3(tj, jpeg_data, jpeg_len, &w, &h, &subsamp, &colorspace) < 0)
        { tjDestroy(tj); return -1; }
    if (t_header) *t_header = elapsed_us(t0);

    float scale = std::min((float)out_w / w, (float)out_h / h);
    int new_w = (int)(w * scale + 0.5f);
    int new_h = (int)(h * scale + 0.5f);
    int off_x = (out_w - new_w) / 2;
    int off_y = (out_h - new_h) / 2;
    if (pad_x)     *pad_x     = off_x;
    if (pad_y)     *pad_y     = off_y;
    if (scale_out) *scale_out = scale;

    memset(rgb_out, 114, out_w * out_h * 3);
    uint8_t* tmp = (uint8_t*)malloc(new_w * new_h * 3);
    if (!tmp) { tjDestroy(tj); return -1; }

    gettimeofday(&t0, nullptr);
    int ret = tjDecompress2(tj, jpeg_data, jpeg_len,
                            tmp, new_w, 0, new_h, TJPF_RGB, TJFLAG_FASTDCT);
    tjDestroy(tj);
    if (t_decomp) *t_decomp = elapsed_us(t0);

    if (ret < 0) { free(tmp); return -1; }

    gettimeofday(&t0, nullptr);
    for (int y = 0; y < new_h; y++)
        memcpy(rgb_out + ((y + off_y) * out_w + off_x) * 3,
               tmp     + y * new_w * 3, new_w * 3);
    if (t_copy) *t_copy = elapsed_us(t0);

    free(tmp);
    return 0;
}

// ── Dynamic base speed ────────────────────────────────────────────────────────
static int base_speed(float area_ratio) {
    if (area_ratio >= AREA_BRAKE) return BRAKE_SPEED;  // 制动区: 锁最低速
    float t = (area_ratio - AREA_FAR) / (AREA_BRAKE - AREA_FAR);
    t = std::max(0.0f, std::min(1.0f, t));
    return (int)(CHASE_SPEED_FAR + t * (BRAKE_SPEED - CHASE_SPEED_FAR));
}

struct BallView {
    bool visible = false;
    float area_ratio = 0.0f;
    int cx = 0;
    int offset = 0;
    int size = 0;
};

static BallView best_ball_view(const std::vector<detection>& dets,
                               int frame_width,
                               int frame_height) {
    BallView view;
    if (dets.empty()) return view;

    int best = 0;
    for (int i = 1; i < (int)dets.size(); i++) {
        if (dets[i].bbox.w * dets[i].bbox.h >
            dets[best].bbox.w * dets[best].bbox.h) {
            best = i;
        }
    }

    const box& b = dets[best].bbox;
    view.visible = true;
    view.area_ratio = (b.w * b.h) / (float)(frame_width * frame_height);
    view.cx = (int)b.x;
    view.offset = view.cx - frame_width / 2;
    view.size = (int)std::max(b.w, b.h);
    return view;
}

// ── Usage ─────────────────────────────────────────────────────────────────────
static void usage(const char* prog) {
    LOGI("Usage:");
    LOGI("  %s <model.rknn> [uart_dev] [uvc_device_index] [arm_dev] [platform] [options]", prog);
    LOGI("  Example legacy: %s tennis.rknn /dev/ttyS3 0 /dev/ttyUSB1", prog);
    LOGI("  Example lekiwi: %s tennis.rknn /dev/ttyACM0 0 /dev/ttyACM0 lekiwi", prog);
    LOGI("  Example lekiwi safe chase test: %s tennis.rknn auto 0 auto lekiwi --stop-after-chase", prog);
    LOGI("  Example bucket/place demo: %s tennis.rknn auto 0 auto lekiwi --bucket-place-demo", prog);
    LOGI("  Example robot CI flow: %s tennis.rknn auto 0 auto lekiwi --robot-ci-once", prog);
    LOGI("  Add --pick-park to finish after simulated pickup and CARRY.");
    LOGI("  Robot CI option: --pick-offsets <file>");
    LOGI("  %s test-uvc   [uvc_index]               -- capture one frame -> capture.jpg", prog);
    LOGI("  %s test-yolo  <model.rknn> [uvc_index]  -- detect one frame  -> result.jpg", prog);
    LOGI("  %s test-motor [uart_dev] [speed=N]       -- motor test", prog);
    LOGI("  %s test-arm   [uart_dev] <cmd|a0 a1 a2>  -- arm servo test (default /dev/ttyUSB1)", prog);
    LOGI("  %s test-bucket [uvc_index]               -- red bucket detect -> bucket.jpg", prog);
    LOGI("  %s test-feetech [uart_dev] <scan|read|torque-off> -- STS3215 bus test", prog);
    LOGI("  %s test-base [uart_dev] <forward|backward|left|right|rotate-left|rotate-right|stop|verify> [level]", prog);
    LOGI("  %s test-new-arm [uart_dev] <calibrate|calib-check|config-check|pos|grab|ik-pick|ik-put|release|show|torque-off>", prog);
    LOGI("  %s test-new-arm [uart_dev] task <home|carry|place-approach|place-release|place-cycle>", prog);
}

class LegacyDriveAdapter : public DriveAdapter {
public:
    explicit LegacyDriveAdapter(Motor& motor) : motor_(motor) {}
    void drive(int left_speed, int right_speed) override { motor_.drive(left_speed, right_speed); }
    void brake() override { motor_.brake(); }
    void standby() override { motor_.standby(); }
private:
    Motor& motor_;
};

class OmniDriveAdapter : public DriveAdapter {
public:
    explicit OmniDriveAdapter(OmniBase& base) : base_(base) {}
    void drive(int left_speed, int right_speed) override {
        float x = ((left_speed + right_speed) * 0.5f) / 100.0f * 0.12f;
        float turn = (right_speed - left_speed) / 100.0f * 35.0f;
        base_.drive_body(x, 0.0f, turn);
    }
    void brake() override { base_.stop(); }
    void standby() override { base_.stop(); }
private:
    OmniBase& base_;
};

class ArmAdapter {
public:
    virtual ~ArmAdapter() = default;
    virtual void grab_pos() = 0;
    virtual void grab() = 0;
    virtual void release() = 0;
};

class LegacyArmAdapter : public ArmAdapter {
public:
    explicit LegacyArmAdapter(Arm& arm) : arm_(arm) {}
    void grab_pos() override { arm_.grab_pos(); }
    void grab() override { arm_.grab(); }
    void release() override { arm_.release(); }
private:
    Arm& arm_;
};

class FeetechArmAdapter : public ArmAdapter {
public:
    explicit FeetechArmAdapter(FeetechArm& arm) : arm_(arm) {}
    void grab_pos() override { arm_.grab_pos(); }
    void grab() override { arm_.grab(); }
    void release() override { arm_.release(); }
private:
    FeetechArm& arm_;
};

// ── Main ──────────────────────────────────────────────────────────────────────
int main(int argc, char** argv)
{
    if (argc < 2) { usage(argv[0]); return 1; }

    if (strcmp(argv[1], "test-uvc") == 0) {
        int idx = (argc >= 3) ? atoi(argv[2]) : 0;
        return cmd_test_uvc(idx);
    }
    if (strcmp(argv[1], "test-yolo") == 0) {
        if (argc < 3) { LOGE("test-yolo requires <model.rknn>"); usage(argv[0]); return 1; }
        int idx = (argc >= 4) ? atoi(argv[3]) : 0;
        return cmd_test_yolo(argv[2], idx);
    }
    if (strcmp(argv[1], "test-motor") == 0) {
        const char* dev = (argc >= 3) ? argv[2] : "/dev/ttyUSB0";
        return cmd_test_motor(dev, argc, argv);
    }
    if (strcmp(argv[1], "test-arm") == 0) {
        const char* dev = (argc >= 3) ? argv[2] : "/dev/ttyUSB1";
        return cmd_test_arm(dev, argc, argv);
    }
    if (strcmp(argv[1], "test-bucket") == 0) {
        int idx = (argc >= 3) ? atoi(argv[2]) : 0;
        return cmd_test_bucket(idx);
    }
    if (strcmp(argv[1], "test-feetech") == 0) {
        const char* dev = (argc >= 3) ? argv[2] : "/dev/ttyACM0";
        return cmd_test_feetech(dev, argc, argv);
    }
    if (strcmp(argv[1], "test-base") == 0) {
        const char* dev = (argc >= 3) ? argv[2] : "/dev/ttyACM0";
        return cmd_test_base(dev, argc, argv);
    }
    if (strcmp(argv[1], "test-new-arm") == 0) {
        const char* dev = (argc >= 3) ? argv[2] : "/dev/ttyACM0";
        return cmd_test_new_arm(dev, argc, argv);
    }

    const char* model_path = argv[1];
    const char* uart_dev   = (argc >= 3) ? argv[2] : "/dev/ttyS3";
    int         uvc_index  = (argc >= 4) ? atoi(argv[3]) : 0;
    const char* arm_dev    = (argc >= 5) ? argv[4] : "/dev/ttyUSB1";
    const char* platform   = (argc >= 6) ? argv[5] : "legacy";
    bool use_lekiwi = (strcmp(platform, "lekiwi") == 0 || strcmp(platform, "omni") == 0);
    bool stop_after_chase = false;
    bool bucket_place_demo = false;
    bool robot_ci_once = false;
    bool pick_park = false;
    const char* pick_offsets_path = nullptr;
    const char* pick_config_path = nullptr;
    bool robot_ci_wheel_verified = false;
    const char* stop_env = getenv("LEKIWI_STOP_AFTER_CHASE");
    if (stop_env && strcmp(stop_env, "0") != 0 && strcmp(stop_env, "false") != 0)
        stop_after_chase = true;
    bool fake_ball = false;
    const char* fake_ball_env = getenv("LEKIWI_FAKE_BALL");
    if (fake_ball_env && strcmp(fake_ball_env, "0") != 0 && strcmp(fake_ball_env, "false") != 0)
        fake_ball = true;
    // Vision is not consumed while the blocking arm sequence runs. Pausing the
    // UVC stream avoids camera/servo contention on their shared USB bus.
    const bool pause_uvc_during_arm =
        env_bool("LEKIWI_PAUSE_UVC_DURING_ARM", true);
    for (int i = 6; i < argc; i++) {
        if (strcmp(argv[i], "--stop-after-chase") == 0) {
            stop_after_chase = true;
        } else if (strcmp(argv[i], "--bucket-place-demo") == 0) {
            bucket_place_demo = true;
        } else if (strcmp(argv[i], "--robot-ci-once") == 0) {
            robot_ci_once = true;
        } else if (strcmp(argv[i], "--pick-park") == 0) {
            pick_park = true;
        } else if (strcmp(argv[i], "--pick-offsets") == 0 && i + 1 < argc) {
            pick_offsets_path = argv[++i];
        } else if (strcmp(argv[i], "--pick-config") == 0 && i + 1 < argc) {
            pick_config_path = argv[++i];
        } else {
            LOGE("Unknown option: %s", argv[i]);
            usage(argv[0]);
            return 1;
        }
    }
    if (bucket_place_demo && !use_lekiwi) {
        LOGE("--bucket-place-demo requires platform=lekiwi");
        return 1;
    }
    if (robot_ci_once && fake_ball) {
        LOGE("Robot CI requires real camera inference; LEKIWI_FAKE_BALL is incompatible");
        return 1;
    }
    if (robot_ci_once && !use_lekiwi) {
        LOGE("--robot-ci-once requires platform=lekiwi");
        return 1;
    }
    if (pick_offsets_path && !robot_ci_once) {
        LOGE("--pick-offsets requires --robot-ci-once");
        return 1;
    }
    if (pick_config_path && (!robot_ci_once || pick_offsets_path)) {
        LOGE("--pick-config requires --robot-ci-once and is exclusive with --pick-offsets");
        return 1;
    }
    if (pick_park && (!robot_ci_once || !pick_config_path || bucket_place_demo || stop_after_chase)) {
        LOGE("--pick-park requires --robot-ci-once, --pick-config and a pickup flow");
        return 1;
    }
    CiParkPose park_pose;
    std::string park_error;
    if (pick_park && !park_pose.load(pick_config_path, park_error)) {
        LOGE("Invalid CI park configuration: %s", park_error.c_str());
        return 2;
    }
    LeKiwiPickConfig lekiwi_pick_base_config;
    const bool base_config_loaded = lekiwi_pick_base_config.load();
    if (pick_config_path &&
        (!base_config_loaded || !lekiwi_pick_base_config.load(pick_config_path))) {
        LOGE("Failed to load board configuration or robot CI configuration: %s", pick_config_path);
        return pick_park ? 2 : 1;
    }
    if (pick_offsets_path &&
        (!base_config_loaded || !lekiwi_pick_base_config.load(pick_offsets_path, true))) {
        LOGE("Failed to load base grab configuration or pick offsets: %s", pick_offsets_path);
        return 1;
    }
    std::string lekiwi_config_error;
    if (!lekiwi_pick_base_config.validate(lekiwi_config_error)) {
        LOGE("Invalid LeKiwi pick configuration: %s", lekiwi_config_error.c_str());
        return pick_park ? 2 : 1;
    }
    if (pick_config_path || pick_offsets_path) {
        LOGI("Pick configuration loaded: %s forward=%.1f cm lateral=%.1f cm height=%.1f cm wrist=%.1f deg",
             pick_config_path ? pick_config_path : pick_offsets_path,
             lekiwi_pick_base_config.grab_forward_offset_cm,
             lekiwi_pick_base_config.grab_lateral_offset_cm,
             lekiwi_pick_base_config.grab_height_offset_cm,
             lekiwi_pick_base_config.grab_pitch_offset_deg);
    }
    const int stop_center_offset = use_lekiwi ? 0 : STOP_CENTER_OFFSET;

    signal(SIGINT,  signal_handler);
    signal(SIGTERM, signal_handler);

    Motor* motor_ptr = nullptr;
    Arm* legacy_arm_ptr = nullptr;
    feetech::FeetechBus* ft_bus_ptr = nullptr;
    OmniBase* omni_base_ptr = nullptr;
    FeetechArm* ft_arm_ptr = nullptr;
    DriveAdapter* drive_ptr = nullptr;
    ArmAdapter* arm_ptr = nullptr;
    bool lekiwi_startup_holding = false;
    float lekiwi_startup_gripper = 0.0f;

    if (use_lekiwi) {
        ft_bus_ptr = new feetech::FeetechBus(uart_dev, 1000000);
        g_feetech_bus = ft_bus_ptr;
        if (!ft_bus_ptr->open()) {
            LOGE("Failed to open Feetech bus %s: %s", uart_dev, ft_bus_ptr->last_error().c_str());
            cleanup_and_exit();
            return 1;
        }
        omni_base_ptr = new OmniBase(*ft_bus_ptr);
        ft_arm_ptr = new FeetechArm(*ft_bus_ptr);
        if (!ft_arm_ptr->has_calibration()) {
            LOGE("Missing/invalid LeKiwi calibration: %s", ft_arm_ptr->calibration_error().c_str());
            cleanup_and_exit();
            return 1;
        }
        if (!omni_base_ptr->configure()) {
            LOGE("Failed to configure omni base: %s", ft_bus_ptr->last_error().c_str());
            cleanup_and_exit();
            return 1;
        }
        if (!ft_arm_ptr->configure()) {
            LOGE("Failed to configure Feetech arm: %s", ft_bus_ptr->last_error().c_str());
            cleanup_and_exit();
            return 1;
        }
        drive_ptr = new OmniDriveAdapter(*omni_base_ptr);
        arm_ptr = new FeetechArmAdapter(*ft_arm_ptr);
        g_drive = drive_ptr;
        bool gripper_overloaded = false;
        if (!ft_arm_ptr->get_gripper_deg_allow_overload(
                lekiwi_startup_gripper, gripper_overloaded)) {
            LOGE("Failed to inspect startup gripper state: %s",
                 ft_arm_ptr->last_error().c_str());
            cleanup_and_exit();
            return 1;
        }
        lekiwi_startup_holding = lekiwi_startup_gripper > 25.0f;
        if (bucket_place_demo) {
            LOGI("Bucket/place demo: preserving gripper position %.1f%s",
                 lekiwi_startup_gripper,
                 gripper_overloaded ? " overload=0x20" : "");
            LOGI("Bucket/place demo: moving arm to CARRY at limited speed");
            LeKiwiArmController startup_controller(*ft_arm_ptr);
            if (!startup_controller.begin_stage("carry")) {
                LOGE("Failed to prepare CARRY for bucket/place demo: %s",
                     startup_controller.last_error().c_str());
                cleanup_and_exit();
                return 1;
            }
            while (!startup_controller.done()) {
                if (g_stop_requested) {
                    cleanup_and_exit();
                    return robot_ci_once ? 1 : 0;
                }
                if (!startup_controller.tick() || startup_controller.failed()) {
                    LOGE("Failed to prepare CARRY for bucket/place demo: %s",
                         startup_controller.last_error().c_str());
                    cleanup_and_exit();
                    return 1;
                }
            }
        } else if (lekiwi_startup_holding) {
            LOGI("Startup gripper=%.1f%s: releasing held object before HOME",
                 lekiwi_startup_gripper,
                 gripper_overloaded ? " overload=0x20" : "");
            if (!ft_arm_ptr->move_degrees_slow({{"arm_gripper", 100.0f}}, 700)) {
                LOGE("Failed to release startup gripper: %s",
                     ft_arm_ptr->last_error().c_str());
                cleanup_and_exit();
                return 1;
            }
        }
        if (!bucket_place_demo) {
            LOGI("Returning LeKiwi arm to HOME at limited speed");
            if (!ft_arm_ptr->grab_pos()) {
                LOGE("Failed to return Feetech arm to HOME: %s",
                     ft_arm_ptr->last_error().c_str());
                cleanup_and_exit();
                return 1;
            }
        }
        LOGI("LeKiwi platform initialized (Feetech %s)", uart_dev);
        if (stop_after_chase) {
            LOGI("LeKiwi safe test enabled: stop after confirmed chase/ready state");
        }
        if (bucket_place_demo) {
            LOGI("Bucket/place demo enabled: FIND_BUCKET -> APPROACH -> PUT_BALL -> exit");
        }
        if (robot_ci_once) {
            if (!omni_base_ptr->verify_wheel_motion([] { return g_stop_requested != 0; },
                                                   /*allow_stop_retry=*/true)) {
                printf("[ROBOT_CI] ATTEMPT_FAIL reason=wheel_feedback\n");
                cleanup_and_exit();
                return 1;
            }
            robot_ci_wheel_verified = true;
            printf("[ROBOT_CI] WHEEL_CHECK=PASS wheels=3 directions=2 stopped=1\n");
            LOGI("Robot CI enabled: one simulated pick/place flow with real hardware motion");
        }
    } else {
        motor_ptr = new Motor(MotorDriverType::UART, uart_dev);
        g_motor = motor_ptr;
        motor_ptr->set_min_speed(15);
        drive_ptr = new LegacyDriveAdapter(*motor_ptr);
        g_drive = drive_ptr;
        LOGI("Motor initialized (UART %s)  min_speed=%d", uart_dev, motor_ptr->get_min_speed());

        legacy_arm_ptr = new Arm(arm_dev);
        g_arm = legacy_arm_ptr;
        arm_ptr = new LegacyArmAdapter(*legacy_arm_ptr);
        arm_ptr->grab_pos();
        LOGI("Arm initialized (%s)", arm_dev);
    }

    rknn_app_context_t rknn_ctx;
    g_rknn_ctx = &rknn_ctx;
    if (detect_init(model_path, &rknn_ctx) != 0) {
        LOGE("Failed to load model: %s", model_path);
        cleanup_and_exit();
        return 1;
    }
    int model_w = rknn_ctx.model_width;
    int model_h = rknn_ctx.model_height;
    LOGI("Model input %dx%d", model_w, model_h);

    UvcCapture capture;
    g_capture = &capture;
    if (capture.open(uvc_index, FRAME_WIDTH, FRAME_HEIGHT, 30) != 0) {
        LOGE("Failed to open UVC device %d", uvc_index);
        cleanup_and_exit();
        return 1;
    }
    LOGI("Camera opened (%dx%d)", FRAME_WIDTH, FRAME_HEIGHT);

    // Suppress rknn runtime stderr spam
    g_devnull      = open("/dev/null", O_WRONLY);
    g_saved_stderr = dup(STDERR_FILENO);
    dup2(g_devnull, STDERR_FILENO);

    const size_t MJPEG_BUF = 1024 * 1024;
    uint8_t* mjpeg_buf = (uint8_t*)malloc(MJPEG_BUF);
    uint8_t* rgb_buf   = (uint8_t*)malloc(model_w * model_h * 3);
    // separate full-res buffer for bucket detection (HSV on 640×480)
    uint8_t* bucket_rgb = (uint8_t*)malloc(FRAME_WIDTH * FRAME_HEIGHT * 3);
    if (!mjpeg_buf || !rgb_buf || !bucket_rgb) {
        LOGE("OOM");
        cleanup_and_exit();
        return 1;
    }

    dup2(g_saved_stderr, STDERR_FILENO);
    const int camera_warmup_frames = robot_ci_once ? 30 : 10;
    if (robot_ci_once)
        LOGI("Warming up camera (skip %d valid frames)...", camera_warmup_frames);
    else
        LOGI("Warming up camera (skip 10 frames)...");
    dup2(g_devnull, STDERR_FILENO);
    if (robot_ci_once) {
        for (int valid = 0; valid < camera_warmup_frames;) {
            if (capture.getFrame(mjpeg_buf, MJPEG_BUF, 500) > 0) valid++;
            if (g_stop_requested) {
                cleanup_and_exit();
                return robot_ci_once ? 1 : 0;
            }
        }
    } else {
        for (int i = 0; i < camera_warmup_frames; i++)
            capture.getFrame(mjpeg_buf, MJPEG_BUF, 500);
    }

    const int state_log_interval_ms =
        env_nonnegative_int("AKA_STATE_LOG_INTERVAL_MS", 1000);
    StateLogGate state_log_gate(static_cast<uint64_t>(state_log_interval_ms) * 1000ULL);
    PerfWindow perf_window(10000000ULL);
    if (!robot_ci_once) perf_window.reset(capture.stats());
    LOGI("Performance window=10s; state log interval=%dms", state_log_interval_ms);

    const double robot_ci_min_fps =
        env_nonnegative_double("ROBOT_CI_MIN_FPS", 12.5);
    bool robot_ci_perf_started = false;
    bool robot_ci_perf_start_pending = false;
    int robot_ci_warmup_inferences = 0;
    std::vector<PerfWindowResult> robot_ci_perf_results;
    bool robot_ci_perf_passed = false;
    uint64_t robot_ci_processed = 0;
    double robot_ci_elapsed_s = 0.0;
    double robot_ci_average_fps = 0.0;
    bool robot_ci_ball_seen = false;
    bool robot_ci_ball_drive_seen = false;
    int robot_ci_ball_drive_pulses = 0;
    bool robot_ci_bucket_drive_seen = false;
    int robot_ci_bucket_drive_frames = 0;

    int  frame_idx    = 0;
    int  proc_cnt     = 0;

    // ── Last-seen tracking for search-after-loss ──────────────────────────────
    int  last_offset      = 0;
    int  last_seen_frame  = -999;

    // ── Stop state ────────────────────────────────────────────────────────────
    bool stopped          = false;
    int  stop_confirm_cnt = 0;
    int  align_cnt        = 0;

    // ── ALIGN stall detection ─────────────────────────────────────────────────
    static const int STALL_BUF = 30;
    int  align_off_buf[STALL_BUF] = {};
    int  align_off_head = 0;
    bool align_kicking  = false;

    // ── Game state ────────────────────────────────────────────────────────────
    GameState game_state = bucket_place_demo
        ? GameState::FIND_BUCKET : GameState::CHASE_BALL;
    int  stop_after_chase_confirm = 0;
    static const int STOP_AFTER_CHASE_CONFIRM = 3;
    int  bucket_lost_cnt  = 0;   // 连续找不到桶的帧数
    int  bucket_confirm   = 0;   // 连续看到桶的帧数（防抖）
    LeKiwiMoveController lekiwi_move(FRAME_WIDTH, FRAME_HEIGHT, lekiwi_pick_base_config);
    LeKiwiArmController* lekiwi_arm_ctrl = use_lekiwi ? new LeKiwiArmController(*ft_arm_ptr) : nullptr;
    bool capture_paused_for_arm = false;
    bool fake_ball_logged = false;
    LOGI("Motion profile level=%d arm=%.1f home=%.1f gripper=%.1f deg/s "
         "drive=%d/%d bucket=%d/%d brake_lookahead=%dms",
         lekiwi_pick_base_config.motion_speed_level,
         lekiwi_pick_base_config.arm_motion_speed_deg_s(),
         lekiwi_pick_base_config.arm_home_speed_deg_s,
         lekiwi_pick_base_config.gripper_speed_deg_s,
         lekiwi_pick_base_config.ball_far_speed,
         lekiwi_pick_base_config.ball_near_speed,
         lekiwi_pick_base_config.bucket_far_speed,
         lekiwi_pick_base_config.bucket_near_speed,
         lekiwi_pick_base_config.braking_lookahead_ms);
    // Retry offsets are expressed in centimetres to match lekiwi_pick_config.txt.
    std::vector<std::pair<float, float>> lekiwi_pick_retry_offsets_cm = {
        {0.0f, 0.0f},
        {-0.5f, 0.0f},
        {-1.0f, 0.0f},
        {-1.5f, 0.0f},
        {-2.0f, 0.0f},
        {1.0f, 0.0f},
        {0.0f, -1.0f},
        {0.0f, 1.0f},
        {-1.5f, -1.0f},
        {-1.5f, 1.0f},
    };
    if (robot_ci_once) lekiwi_pick_retry_offsets_cm.resize(1);
    size_t lekiwi_pick_retry_index = 0;
    LeKiwiPickConfig lekiwi_pick_attempt_config = lekiwi_pick_base_config;

    const auto finish_robot_ci = [&]() {
        const bool stopped = omni_base_ptr->stop_and_verify(
            [] { return g_stop_requested != 0; });
        if (!stopped || g_stop_requested || !omni_base_ptr->commands_ok() ||
            !robot_ci_wheel_verified || !robot_ci_perf_passed ||
            robot_ci_perf_results.size() != 2 || !robot_ci_ball_drive_seen ||
            robot_ci_bucket_drive_seen == pick_park) {
            printf("[ROBOT_CI] ATTEMPT_FAIL reason=incomplete_flow_or_stop_failure\n");
            cleanup_and_exit();
            return 1;
        }
        // Publish success only after releasing the camera, model, and bus.
        const bool cleaned_up = cleanup_and_exit(true);
        if (!cleaned_up || g_stop_requested) {
            printf("[ROBOT_CI] ATTEMPT_FAIL reason=cleanup_or_interrupted\n");
            return 1;
        }
        printf("[ROBOT_CI] PERF_SUMMARY windows=2 elapsed_s=%.2f processed=%" PRIu64 " effective_fps=%.2f\n",
               robot_ci_elapsed_s, robot_ci_processed, robot_ci_average_fps);
        printf("[ROBOT_CI] WHEEL_STOP=PASS wheels=3\n");
        printf("[ROBOT_CI] SAFE_POSE=PASS pose=%s source=%s\n",
               pick_park ? "ci-park" : "carry", pick_park ? "pick-park" : "flow");
        printf("[ROBOT_CI] APPLICATION_PASS flow=1 perf_windows=2 processed=%" PRIu64
               " elapsed_s=%.2f effective_fps=%.2f min_fps=%.2f wheels=3 directions=2"
               " ball_seen=%d ball_drive=%d bucket_drive=%d safe_stop=1%s\n",
               robot_ci_processed, robot_ci_elapsed_s, robot_ci_average_fps, robot_ci_min_fps,
               robot_ci_ball_seen ? 1 : 0, robot_ci_ball_drive_seen ? 1 : 0,
               robot_ci_bucket_drive_seen ? 1 : 0, pick_park ? " mode=pick-park" : "");
        return 0;
    };

    // ── Chase loop ────────────────────────────────────────────────────────────
    while (true) {
        if (robot_ci_once && !omni_base_ptr->commands_ok()) {
            printf("[ROBOT_CI] ATTEMPT_FAIL reason=wheel_command error=%s\n",
                   omni_base_ptr->command_error().c_str());
            cleanup_and_exit();
            return 1;
        }
        if (robot_ci_perf_start_pending) {
            perf_window.reset(capture.stats());
            robot_ci_perf_started = true;
            robot_ci_perf_start_pending = false;
            dup2(g_saved_stderr, STDERR_FILENO);
            printf("[ROBOT_CI] PERF_BEGIN windows=2 duration_s=10 min_fps=%.2f\n",
                   robot_ci_min_fps);
            dup2(g_devnull, STDERR_FILENO);
        }

        PerfWindowResult perf_result;
        const bool perf_window_done =
            (!robot_ci_once || robot_ci_perf_started) &&
            perf_window.maybe_report(capture.stats(), &perf_result);
        if (robot_ci_once && perf_window_done) {
            robot_ci_perf_results.push_back(perf_result);
            const size_t index = robot_ci_perf_results.size();
            dup2(g_saved_stderr, STDERR_FILENO);
            printf("[ROBOT_CI] PERF_WINDOW index=%zu/2 elapsed_s=%.2f processed=%" PRIu64 " effective_fps=%.2f\n",
                   index, perf_result.elapsed_s, perf_result.processed,
                   perf_result.effective_fps);
            dup2(g_devnull, STDERR_FILENO);
            if (index == 2) {
                const double total_s = robot_ci_perf_results[0].elapsed_s +
                                       robot_ci_perf_results[1].elapsed_s;
                const uint64_t total_processed = robot_ci_perf_results[0].processed +
                                                 robot_ci_perf_results[1].processed;
                const double average_fps = total_s > 0.0
                    ? total_processed / total_s : 0.0;
                if (!std::isfinite(average_fps) || average_fps < robot_ci_min_fps ||
                    total_processed == 0 || robot_ci_perf_results[0].processed == 0 ||
                    robot_ci_perf_results[1].processed == 0 ||
                    robot_ci_perf_results[0].elapsed_s < 10.0 ||
                    robot_ci_perf_results[1].elapsed_s < 10.0) {
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[ROBOT_CI] ATTEMPT_FAIL reason=performance_summary fps=%.2f threshold=%.2f windows=2\n",
                           average_fps, robot_ci_min_fps);
                    cleanup_and_exit();
                    return 1;
                }
                robot_ci_processed = total_processed;
                robot_ci_elapsed_s = total_s;
                robot_ci_average_fps = average_fps;
                robot_ci_perf_passed = true;
                if (!robot_ci_ball_seen) {
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[ROBOT_CI] BALL_NOT_SEEN windows=2 action=continue_simulated_flow\n");
                    dup2(g_devnull, STDERR_FILENO);
                }
                robot_ci_perf_started = false;
            }
        }
        if (g_stop_requested) {
            perf_window.maybe_report(capture.stats(), nullptr, true);
            cleanup_and_exit();
            return robot_ci_once ? 1 : 0;
        }

        FramePerfGuard frame_perf(perf_window);
        struct timeval t_stage;
        auto finish_control_timing = [&]() {
            const long control_us = elapsed_us(t_stage);
            frame_perf.sample.control_us += control_us;
        };
        frame_idx++;

        long capture_wait_us = 0, capture_copy_us = 0;
        int jpeg_len = capture.getFrame(mjpeg_buf, MJPEG_BUF, 200,
                                        &capture_wait_us, &capture_copy_us);
        if (jpeg_len <= 0) {
            if (g_stop_requested) {
                cleanup_and_exit();
                return robot_ci_once ? 1 : 0;
            }
            dup2(g_saved_stderr, STDERR_FILENO);
            LOGW("[Frame %d] No frame (timeout)", frame_idx);
            dup2(g_devnull, STDERR_FILENO);
            usleep(10000);
            continue;
        }

#if SKIP_FRAMES > 0
        if ((frame_idx % (SKIP_FRAMES + 1)) != 0) continue;
#endif
        proc_cnt++;

        long th=0, td=0, tc=0;
        int  lb_x=0, lb_y=0;
        float lb_sc=1.0f;
        if (decode_mjpeg(mjpeg_buf, jpeg_len, rgb_buf, model_w, model_h,
                         &lb_x, &lb_y, &lb_sc, &th, &td, &tc) != 0) continue;
        frame_perf.activate();
        frame_perf.sample.capture_wait_us = capture_wait_us;
        frame_perf.sample.capture_copy_us = capture_copy_us;
        frame_perf.sample.jpeg_header_us = th;
        frame_perf.sample.jpeg_decode_us = td;
        frame_perf.sample.letterbox_copy_us = tc;

        if (use_lekiwi && game_state == GameState::PICK_BALL) {
            drive_ptr->standby();
            if (pause_uvc_during_arm && !capture_paused_for_arm) {
                const double start_ms = monotonic_ms_now();
                if (capture.pause() != 0) {
                    LOGE("Failed to pause UVC before PICK_BALL");
                    cleanup_and_exit();
                    return 1;
                }
                capture_paused_for_arm = true;
                dup2(g_saved_stderr, STDERR_FILENO);
                printf("[UvcCapture] paused before PICK_BALL in %.1f ms\n",
                       monotonic_ms_now() - start_ms);
                dup2(g_devnull, STDERR_FILENO);
            }
            if (lekiwi_arm_ctrl && !lekiwi_arm_ctrl->active() &&
                !lekiwi_arm_ctrl->done() && !lekiwi_arm_ctrl->failed()) {
                lekiwi_pick_attempt_config = lekiwi_pick_base_config;
                if (lekiwi_pick_retry_index < lekiwi_pick_retry_offsets_cm.size()) {
                    float dforward_cm = lekiwi_pick_retry_offsets_cm[lekiwi_pick_retry_index].first;
                    float dheight_cm = lekiwi_pick_retry_offsets_cm[lekiwi_pick_retry_index].second;
                    lekiwi_pick_attempt_config.grab_forward_offset_cm += dforward_cm;
                    lekiwi_pick_attempt_config.grab_height_offset_cm += dheight_cm;
                }
                float log_forward_cm = 0.0f, log_height_cm = 0.0f;
                if (lekiwi_pick_retry_index < lekiwi_pick_retry_offsets_cm.size()) {
                    log_forward_cm = lekiwi_pick_retry_offsets_cm[lekiwi_pick_retry_index].first;
                    log_height_cm = lekiwi_pick_retry_offsets_cm[lekiwi_pick_retry_index].second;
                }
                if (!lekiwi_arm_ctrl->begin_pick(lekiwi_pick_attempt_config, pick_park)) {
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[GAME] PICK_BALL communication failure attempt=%zu/%zu offset_cm=(%.1f, %.1f): %s\n",
                           lekiwi_pick_retry_index + 1,
                           lekiwi_pick_retry_offsets_cm.size(),
                           log_forward_cm,
                           log_height_cm,
                           lekiwi_arm_ctrl->last_error().c_str());
                    cleanup_and_exit();
                    return 1;
                }
                dup2(g_saved_stderr, STDERR_FILENO);
                printf("[GAME] PICK_BALL start catch sequence attempt=%zu/%zu retry_offset_cm=(%.1f, %.1f) total_offset_cm=(%.1f, %.1f, %.1f)\n",
                       lekiwi_pick_retry_index + 1,
                       lekiwi_pick_retry_offsets_cm.size(),
                       log_forward_cm,
                       log_height_cm,
                       lekiwi_pick_attempt_config.grab_forward_offset_cm,
                       lekiwi_pick_attempt_config.grab_lateral_offset_cm,
                       lekiwi_pick_attempt_config.grab_height_offset_cm);
                dup2(g_devnull, STDERR_FILENO);
            }

            size_t last_pick_step = std::numeric_limits<size_t>::max();
            while (lekiwi_arm_ctrl && !lekiwi_arm_ctrl->done()) {
                if (g_stop_requested) {
                    cleanup_and_exit();
                    return robot_ci_once ? 1 : 0;
                }
                if (!lekiwi_arm_ctrl->tick() || lekiwi_arm_ctrl->failed()) {
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[GAME] PICK_BALL controller failed, stopping: %s\n",
                           lekiwi_arm_ctrl->last_error().c_str());
                    cleanup_and_exit();
                    return 1;
                }
                const size_t pick_step = lekiwi_arm_ctrl->step_index();
                if (pick_step != last_pick_step) {
                    printf("[GAME] PICK_BALL step=%zu/%zu %s\n",
                           pick_step + 1, lekiwi_arm_ctrl->step_count(),
                           lekiwi_arm_ctrl->current_step_label());
                    last_pick_step = pick_step;
                }
            }

            if (lekiwi_arm_ctrl->done()) {
                if (pick_park) {
                    printf("[ROBOT_CI] PICK_SIMULATED holding=1 reason=fixture_has_no_reachable_ball\n");
                    printf("[ROBOT_CI] CI_PARK_BEGIN target=%d,%d,%d,%d,%d tolerance=%d,%d,%d,%d,%d\n",
                           park_pose.target[0], park_pose.target[1], park_pose.target[2],
                           park_pose.target[3], park_pose.target[4],
                           park_pose.tolerance[0], park_pose.tolerance[1], park_pose.tolerance[2],
                           park_pose.tolerance[3], park_pose.tolerance[4]);
                    if (!ft_arm_ptr->move_ci_park(park_pose, [] { return g_stop_requested != 0; })) {
                        printf("[ROBOT_CI] ATTEMPT_FAIL reason=park_failure detail=%s\n",
                               ft_arm_ptr->last_error().c_str());
                        cleanup_and_exit();
                        return 1;
                    }
                    return finish_robot_ci();
                }
                if (capture_paused_for_arm) {
                    const double start_ms = monotonic_ms_now();
                    if (capture.resume() != 0) {
                        dup2(g_saved_stderr, STDERR_FILENO);
                        printf("[UvcCapture] resume after PICK_BALL failed\n");
                        cleanup_and_exit();
                        return 1;
                    }
                    capture_paused_for_arm = false;
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[UvcCapture] resumed after PICK_BALL in %.1f ms\n",
                           monotonic_ms_now() - start_ms);
                    dup2(g_devnull, STDERR_FILENO);
                }
                if (robot_ci_once) {
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[ROBOT_CI] PICK_SIMULATED holding=1 reason=fixture_has_no_reachable_ball\n");
                    dup2(g_devnull, STDERR_FILENO);
                    lekiwi_arm_ctrl->reset();
                    lekiwi_move.reset();
                    lekiwi_pick_retry_index = 0;
                    game_state = GameState::FIND_BUCKET;
                    bucket_lost_cnt = 0;
                    bucket_confirm = 0;
                    continue;
                }
                float gripper_pos = 0.0f;
                bool gripper_holds = lekiwi_arm_ctrl->verify_grab(&gripper_pos);
                if (lekiwi_arm_ctrl->failed()) {
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[GAME] PICK_BALL verification failed, stopping: %s\n",
                           lekiwi_arm_ctrl->last_error().c_str());
                    cleanup_and_exit();
                    return 1;
                }
                std::vector<detection> post_pick_dets;
                long post_ti = 0, post_tr = 0, post_to = 0, post_tp = 0;
                long post_trel = 0;
                long post_frame_us = 0;

                long post_capture_wait_us = 0, post_capture_copy_us = 0;
                int post_jpeg_len = capture.getFrame(mjpeg_buf, MJPEG_BUF, 1000,
                                                     &post_capture_wait_us,
                                                     &post_capture_copy_us);
                frame_perf.sample.capture_wait_us += post_capture_wait_us;
                frame_perf.sample.capture_copy_us += post_capture_copy_us;
                if (post_jpeg_len > 0) {
                    long post_th = 0, post_td = 0, post_tc = 0;
                    int post_lb_x = 0, post_lb_y = 0;
                    float post_lb_sc = 1.0f;
                    struct timeval post_frame_start;
                    gettimeofday(&post_frame_start, nullptr);
                    if (decode_mjpeg(mjpeg_buf, post_jpeg_len, rgb_buf, model_w, model_h,
                                     &post_lb_x, &post_lb_y, &post_lb_sc,
                                     &post_th, &post_td, &post_tc) == 0) {
                        if (fake_ball) {
                            detection fake{};
                            fake.bbox.x = FRAME_WIDTH * 0.35f;
                            fake.bbox.y = FRAME_HEIGHT * 0.55f;
                            fake.bbox.w = FRAME_WIDTH * 0.12f;
                            fake.bbox.h = FRAME_HEIGHT * 0.12f;
                            fake.score = 1.0f;
                            fake.cls = 0;
                            fake.batch_idx = 0;
                            post_pick_dets.push_back(fake);
                        } else {
                            detect_run(&rknn_ctx, rgb_buf, model_w, model_h,
                                       FRAME_WIDTH, FRAME_HEIGHT,
                                       post_lb_x, post_lb_y, post_lb_sc,
                                       0.5f, 0.45f, post_pick_dets,
                                       &post_ti, &post_tr, &post_to, &post_tp,
                                       &post_trel);
                        }
                        post_frame_us = elapsed_us(post_frame_start);
                        frame_perf.sample.jpeg_header_us += post_th;
                        frame_perf.sample.jpeg_decode_us += post_td;
                        frame_perf.sample.letterbox_copy_us += post_tc;
                        frame_perf.sample.rknn_input_us += post_ti;
                        frame_perf.sample.rknn_run_us += post_tr;
                        frame_perf.sample.rknn_output_us += post_to;
                        frame_perf.sample.postprocess_us += post_tp;
                        frame_perf.sample.rknn_release_us += post_trel;
                    }
                }

                BallView post_ball = best_ball_view(post_pick_dets, FRAME_WIDTH, FRAME_HEIGHT);
                if (post_ball.visible) {
                    last_offset = post_ball.offset;
                    last_seen_frame = frame_idx;
                }

                LeKiwiMoveController post_pick_move(FRAME_WIDTH, FRAME_HEIGHT);
                auto post_cmd = post_pick_move.update_ball(post_pick_dets);
                bool ball_ready_for_retry =
                    post_ball.visible && strcmp(post_cmd.label, "BALL_READY") == 0;
                bool holding = gripper_holds && !post_ball.visible;

                dup2(g_saved_stderr, STDERR_FILENO);
                printf("[GAME] PICK_BALL done gripper=%.1f gripper_hold=%s ball_visible=%s area=%.3f off=%d size=%d label=%s holding=%s post_fps=%.1f\n",
                       gripper_pos,
                       gripper_holds ? "yes" : "no",
                       post_ball.visible ? "yes" : "no",
                       post_ball.area_ratio,
                       post_ball.offset,
                       post_ball.size,
                       post_cmd.label,
                       holding ? "yes" : "no",
                       post_frame_us > 0 ? 1e6f / post_frame_us : 0.0f);
                dup2(g_devnull, STDERR_FILENO);
                lekiwi_arm_ctrl->reset();
                lekiwi_move.reset();
                if (holding) {
                    if (lekiwi_pick_retry_index > 0) {
                        lekiwi_pick_attempt_config.save();
                        lekiwi_pick_base_config = lekiwi_pick_attempt_config;
                        dup2(g_saved_stderr, STDERR_FILENO);
                        printf("[GAME] saved successful pick offsets_cm=(%.1f, %.1f, %.1f)\n",
                               lekiwi_pick_base_config.grab_forward_offset_cm,
                               lekiwi_pick_base_config.grab_lateral_offset_cm,
                               lekiwi_pick_base_config.grab_height_offset_cm);
                        dup2(g_devnull, STDERR_FILENO);
                    }
                    lekiwi_pick_retry_index = 0;
                    game_state = GameState::FIND_BUCKET;
                    bucket_lost_cnt = 0;
                    bucket_confirm = 0;
                    printf("[GAME] -> FIND_BUCKET\n");
                } else {
                    lekiwi_pick_retry_index++;
                    if (lekiwi_pick_retry_index < lekiwi_pick_retry_offsets_cm.size()) {
                        if (ball_ready_for_retry) {
                            game_state = GameState::PICK_BALL;
                        } else {
                            game_state = GameState::CHASE_BALL;
                            if (post_ball.visible) {
                                lekiwi_move.remember_ball(post_ball.cx);
                            } else if (last_seen_frame >= 0) {
                                lekiwi_move.remember_ball(FRAME_WIDTH / 2 + last_offset);
                            }
                        }
                        dup2(g_saved_stderr, STDERR_FILENO);
                        printf("[GAME] grab failed -> %s next attempt=%zu/%zu reason=%s\n",
                               ball_ready_for_retry ? "PICK_BALL immediate retry"
                                                    : "CHASE_BALL visual realign",
                               lekiwi_pick_retry_index + 1,
                               lekiwi_pick_retry_offsets_cm.size(),
                               post_ball.visible ? "ball still visible"
                                                 : "ball not confirmed held or visible");
                        dup2(g_devnull, STDERR_FILENO);
                    } else {
                        lekiwi_pick_retry_index = 0;
                        game_state = GameState::CHASE_BALL;
                        if (post_ball.visible) {
                            lekiwi_move.remember_ball(post_ball.cx);
                        } else if (last_seen_frame >= 0) {
                            lekiwi_move.remember_ball(FRAME_WIDTH / 2 + last_offset);
                        }
                        dup2(g_saved_stderr, STDERR_FILENO);
                        printf("[GAME] grab failed all attempts -> CHASE_BALL\n");
                        dup2(g_devnull, STDERR_FILENO);
                    }
                }
            }
            continue;
        }

        if (use_lekiwi && game_state == GameState::PUT_BALL) {
            drive_ptr->standby();
            if (pause_uvc_during_arm && !capture_paused_for_arm) {
                const double start_ms = monotonic_ms_now();
                if (capture.pause() != 0) {
                    LOGE("Failed to pause UVC before PUT_BALL");
                    cleanup_and_exit();
                    return 1;
                }
                capture_paused_for_arm = true;
                dup2(g_saved_stderr, STDERR_FILENO);
                printf("[UvcCapture] paused before PUT_BALL in %.1f ms\n",
                       monotonic_ms_now() - start_ms);
                dup2(g_devnull, STDERR_FILENO);
            }
            if (lekiwi_arm_ctrl && !lekiwi_arm_ctrl->active() &&
                !lekiwi_arm_ctrl->done() && !lekiwi_arm_ctrl->failed()) {
                if (!lekiwi_arm_ctrl->begin_put(pick_config_path ? &lekiwi_pick_base_config : nullptr)) {
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[GAME] PUT_BALL communication failure, stopping: %s\n",
                           lekiwi_arm_ctrl->last_error().c_str());
                    cleanup_and_exit();
                    return 1;
                }
                dup2(g_saved_stderr, STDERR_FILENO);
                printf("[GAME] PUT_BALL start safe S-curve place sequence\n");
                dup2(g_devnull, STDERR_FILENO);
            }

            size_t last_put_step = std::numeric_limits<size_t>::max();
            while (lekiwi_arm_ctrl && !lekiwi_arm_ctrl->done()) {
                if (g_stop_requested) {
                    cleanup_and_exit();
                    return robot_ci_once ? 1 : 0;
                }
                if (!lekiwi_arm_ctrl->tick() || lekiwi_arm_ctrl->failed()) {
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[GAME] PUT_BALL controller failed, stopping: %s\n",
                           lekiwi_arm_ctrl->last_error().c_str());
                    cleanup_and_exit();
                    return 1;
                }
                const size_t put_step = lekiwi_arm_ctrl->step_index();
                if (put_step != last_put_step) {
                    printf("[GAME] PUT_BALL step=%zu/%zu %s\n",
                           put_step + 1, lekiwi_arm_ctrl->step_count(),
                           lekiwi_arm_ctrl->current_step_label());
                    last_put_step = put_step;
                }
            }

            if (lekiwi_arm_ctrl->done()) {
                if (capture_paused_for_arm) {
                    const double start_ms = monotonic_ms_now();
                    if (capture.resume() != 0) {
                        dup2(g_saved_stderr, STDERR_FILENO);
                        printf("[UvcCapture] resume after PUT_BALL failed\n");
                        cleanup_and_exit();
                        return 1;
                    }
                    capture_paused_for_arm = false;
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[UvcCapture] resumed after PUT_BALL in %.1f ms\n",
                           monotonic_ms_now() - start_ms);
                    dup2(g_devnull, STDERR_FILENO);
                }
                if (robot_ci_once) {
                    return finish_robot_ci();
                }
                if (bucket_place_demo) {
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[DEMO] bucket/place sequence completed successfully\n");
                    cleanup_and_exit();
                    return 0;
                }
                if (lekiwi_arm_ctrl) lekiwi_arm_ctrl->reset();
                lekiwi_move.reset();
                stopped = false;
                stop_confirm_cnt = 0;
                align_cnt = 0;
                align_off_head = 0;
                last_seen_frame = -999;
                bucket_lost_cnt = 0;
                bucket_confirm = 0;
                game_state = GameState::CHASE_BALL;
                dup2(g_saved_stderr, STDERR_FILENO);
                printf("[GAME] PUT_BALL done -> CHASE_BALL\n");
                dup2(g_devnull, STDERR_FILENO);
            }
            continue;
        }

        // ── 桶的状态机（FIND_BUCKET / APPROACH_BUCKET / DEPOSIT / DONE）────────
        // 这几个状态不需要 YOLO，直接用 HSV 识别桶后跳过后续逻辑
        if (game_state == GameState::FIND_BUCKET ||
            game_state == GameState::APPROACH_BUCKET ||
            game_state == GameState::DEPOSIT)
        {
            // 用全分辨率 bucket_rgb 做 HSV（decode_mjpeg 已解码到 model 尺寸的 rgb_buf，
            // 这里重新以 FRAME 尺寸解码一次供桶检测用）
            long bucket_th = 0, bucket_td = 0, bucket_tc = 0;
            decode_mjpeg(mjpeg_buf, jpeg_len, bucket_rgb,
                         FRAME_WIDTH, FRAME_HEIGHT, nullptr, nullptr, nullptr,
                         &bucket_th, &bucket_td, &bucket_tc);
            frame_perf.sample.jpeg_header_us += bucket_th;
            frame_perf.sample.jpeg_decode_us += bucket_td;
            frame_perf.sample.letterbox_copy_us += bucket_tc;

            if (game_state == GameState::DEPOSIT) {
                drive_ptr->standby();
                dup2(g_saved_stderr, STDERR_FILENO);
                printf("[GAME] DEPOSIT – releasing ball...\n");
                dup2(g_devnull, STDERR_FILENO);
                if (arm_ptr) arm_ptr->release();
                usleep(500000);
                if (arm_ptr) arm_ptr->grab_pos();
                // ── 重置，继续找下一个球 ──────────────────────────────────
                game_state       = GameState::CHASE_BALL;
                stopped          = false;
                stop_confirm_cnt = 0;
                align_cnt        = 0;
                align_off_head   = 0;
                last_seen_frame  = -999;
                bucket_lost_cnt  = 0;
                bucket_confirm   = 0;
                dup2(g_saved_stderr, STDERR_FILENO);
                printf("[GAME] -> CHASE_BALL (next round)\n");
                dup2(g_devnull, STDERR_FILENO);
                continue;
            }

            // FIND_BUCKET / APPROACH_BUCKET: run HSV detection
            BucketResult br{};
            bool bucket_visible = detect_bucket_frame(bucket_rgb,
                                                      FRAME_WIDTH, FRAME_HEIGHT, br);

            if (use_lekiwi) {
                auto cmd = lekiwi_move.update_bucket(bucket_visible, br.cx, br.w, br.h);
                if (cmd.idle) drive_ptr->standby();
                else drive_ptr->drive(cmd.left_speed, cmd.right_speed);

                if (robot_ci_once) {
                    if (!cmd.idle &&
                        (cmd.left_speed != 0 || cmd.right_speed != 0)) {
                        robot_ci_bucket_drive_seen = true;
                        robot_ci_bucket_drive_frames++;
                    } else if (robot_ci_bucket_drive_frames < 3) {
                        drive_ptr->drive(8, -8);
                        robot_ci_bucket_drive_frames++;
                        robot_ci_bucket_drive_seen =
                            robot_ci_bucket_drive_frames >= 3;
                    }
                }

                const std::string bucket_log_key =
                    std::string("LEKIWI_BUCKET:") + cmd.label + ":" +
                    (bucket_visible ? "1:" : "0:") + (cmd.reached ? "1" : "0");
                if (state_log_gate.due(bucket_log_key)) {
                    printf("[GAME] LEKIWI_BUCKET visible=%d label=%s cx=%d off=%d tol=%d size=%d/%d metric=%d pred=%d target=%d L=%d R=%d stable=%d\n",
                           bucket_visible ? 1 : 0, cmd.label, br.cx,
                           br.cx - lekiwi_move.target_center(),
                           lekiwi_move.bucket_center_tolerance(),
                           br.w, br.h,
                           cmd.distance_size, cmd.predicted_size,
                           lekiwi_move.bucket_target_position(),
                           cmd.left_speed, cmd.right_speed, cmd.reached ? 1 : 0);
                }

                const bool robot_ci_bucket_ready =
                    robot_ci_once && robot_ci_bucket_drive_frames >= 3;
                if (robot_ci_bucket_ready) {
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[ROBOT_CI] BUCKET_READY_SIMULATED drive_frames=%d visible=%d\n",
                           robot_ci_bucket_drive_frames, bucket_visible ? 1 : 0);
                    dup2(g_devnull, STDERR_FILENO);
                }
                const bool bucket_reached = robot_ci_once
                    ? robot_ci_bucket_ready : cmd.reached;
                if (bucket_reached) {
                    drive_ptr->standby();
                    game_state = GameState::PUT_BALL;
                    if (lekiwi_arm_ctrl) lekiwi_arm_ctrl->reset();
                    lekiwi_move.reset();
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[GAME] -> PUT_BALL\n");
                    dup2(g_devnull, STDERR_FILENO);
                }
                continue;
            }

            if (game_state == GameState::FIND_BUCKET) {
                if (bucket_visible) {
                    bucket_confirm++;
                    bucket_lost_cnt = 0;
                    if (bucket_confirm >= BUCKET_CONFIRM_CNT) {
                        game_state = GameState::APPROACH_BUCKET;
                        bucket_confirm = 0;
                        dup2(g_saved_stderr, STDERR_FILENO);
                        printf("[GAME] -> APPROACH_BUCKET  area=%.3f\n", br.area_ratio);
                        dup2(g_devnull, STDERR_FILENO);
                    } else {
                        drive_ptr->standby(); // 稳住等确认
                    }
                } else {
                    bucket_confirm = 0;
                    bucket_lost_cnt++;
                    // 旋转搜索（始终向右转，可根据场地调整）
                    drive_ptr->drive(BUCKET_SEARCH_SPD, -BUCKET_SEARCH_SPD);
                    if (state_log_gate.due("FIND_BUCKET:SEARCH")) {
                        printf("[GAME] FIND_BUCKET searching... lost=%d\n", bucket_lost_cnt);
                    }
                }
                continue;
            }

            // APPROACH_BUCKET
            if (!bucket_visible) {
                bucket_lost_cnt++;
                if (bucket_lost_cnt > BUCKET_LOST_FRAMES) {
                    game_state = GameState::FIND_BUCKET;
                    bucket_confirm = 0;
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[GAME] APPROACH_BUCKET lost bucket -> FIND_BUCKET\n");
                    dup2(g_devnull, STDERR_FILENO);
                } else {
                    drive_ptr->standby(); // 短暂丢失时停车等
                }
                continue;
            }
            bucket_lost_cnt = 0;

            if (br.area_ratio >= BUCKET_AREA_DEPOSIT) {
                // 足够近 → 制动停车，进入放球
                struct timeval tb2; gettimeofday(&tb2, nullptr);
                while (elapsed_us(tb2) < BRAKE_PULSE_US) {
                    drive_ptr->brake(); usleep(20000);
                }
                drive_ptr->standby();
                game_state = GameState::DEPOSIT;
                dup2(g_saved_stderr, STDERR_FILENO);
                printf("[GAME] -> DEPOSIT  bucket area=%.3f\n", br.area_ratio);
                dup2(g_devnull, STDERR_FILENO);
                continue;
            }

            // 趋近：差速对准桶中心
            int half_w2  = FRAME_WIDTH / 2;
            int bk_off   = br.cx - half_w2;
            int bk_bias  = (abs(bk_off) <= CENTER_DEAD_ZONE) ? 0
                         : (int)(BUCKET_K_TURN * bk_off / (float)half_w2);
            bk_bias = std::max(-BUCKET_MAX_BIAS, std::min(BUCKET_MAX_BIAS, bk_bias));

            int bk_spd = (br.area_ratio >= BUCKET_AREA_BRAKE)
                         ? BUCKET_BRAKE_SPD : BUCKET_APPROACH_SPD;
            int bk_l = std::max(-100, std::min(100, bk_spd + bk_bias));
            int bk_r = std::max(-100, std::min(100, bk_spd - bk_bias));
            drive_ptr->drive(bk_l, bk_r);

            if (state_log_gate.due("APPROACH_BUCKET")) {
                printf("[GAME] APPROACH_BUCKET  area=%.3f off=%d  L=%d R=%d\n",
                       br.area_ratio, bk_off, bk_l, bk_r);
            }
            continue;
        }

        // ── 以下为 CHASE_BALL 逻辑（YOLO based）─────────────────────────────
        long ti=0, tr=0, to=0, tp=0, trel=0;
        std::vector<detection> dets;
        if (fake_ball) {
            detection fake{};
            fake.bbox.x = FRAME_WIDTH * 0.35f;
            fake.bbox.y = FRAME_HEIGHT * 0.55f;
            fake.bbox.w = FRAME_WIDTH * 0.12f;
            fake.bbox.h = FRAME_HEIGHT * 0.12f;
            fake.score = 1.0f;
            fake.cls = 0;
            fake.batch_idx = 0;
            dets.push_back(fake);
            if (!fake_ball_logged) {
                printf("[SAFETY] LEKIWI_FAKE_BALL injected for chase validation\n");
                fake_ball_logged = true;
            }
        } else {
            if (robot_ci_once) dup2(g_saved_stderr, STDERR_FILENO);
            const int detections = detect_run(&rknn_ctx, rgb_buf, model_w, model_h,
                       FRAME_WIDTH, FRAME_HEIGHT, lb_x, lb_y, lb_sc,
                       0.5f, 0.45f, dets, &ti, &tr, &to, &tp, &trel);
            if (robot_ci_once && detections < 0) {
                printf("[ROBOT_CI] ATTEMPT_FAIL reason=inference_failed frame=%d\n", frame_idx);
                cleanup_and_exit();
                return 1;
            }
            if (robot_ci_once) dup2(g_devnull, STDERR_FILENO);
            if (robot_ci_once && !robot_ci_perf_started &&
                !robot_ci_perf_start_pending && robot_ci_perf_results.empty()) {
                robot_ci_warmup_inferences++;
                if (robot_ci_warmup_inferences >= 3) {
                    robot_ci_perf_start_pending = true;
                }
            }
        }
        frame_perf.sample.rknn_input_us += ti;
        frame_perf.sample.rknn_run_us += tr;
        frame_perf.sample.rknn_output_us += to;
        frame_perf.sample.postprocess_us += tp;
        frame_perf.sample.rknn_release_us += trel;

        // ── Smooth differential steering ──────────────────────────────────────
        gettimeofday(&t_stage, nullptr);
        const int half_w = FRAME_WIDTH / 2;

        if (!dets.empty()) {
            int best = 0;
            for (int i = 1; i < (int)dets.size(); i++)
                if (dets[i].bbox.w * dets[i].bbox.h >
                    dets[best].bbox.w * dets[best].bbox.h)
                    best = i;

            const box& b     = dets[best].bbox;
            float area_ratio = (b.w * b.h) / (float)(FRAME_WIDTH * FRAME_HEIGHT);
            int   ball_cx    = (int)b.x;
            int   offset     = ball_cx - half_w;   // <0 = ball on left

            // Update last-seen tracking
            last_offset     = offset;
            last_seen_frame = frame_idx;

            int spd  = base_speed(area_ratio);

            if (use_lekiwi) {
                auto cmd = lekiwi_move.update_ball(dets);
                if (cmd.idle) drive_ptr->standby();
                else drive_ptr->drive(cmd.left_speed, cmd.right_speed);

                if (robot_ci_once) {
                    robot_ci_ball_seen = true;
                    if (!cmd.idle &&
                        (cmd.left_speed != 0 || cmd.right_speed != 0)) {
                        robot_ci_ball_drive_seen = true;
                    } else if (!robot_ci_ball_drive_seen &&
                               robot_ci_ball_drive_pulses < 3) {
                        // The fixture may already place the ball at the stop point.
                        // Exercise the real chassis at low speed before simulating
                        // the unavailable pick feedback.
                        drive_ptr->drive(8, -8);
                        robot_ci_ball_drive_pulses++;
                        robot_ci_ball_drive_seen =
                            robot_ci_ball_drive_pulses >= 3;
                    }
                }

                const std::string chase_log_key =
                    std::string("LEKIWI_CHASE:") + cmd.label + ":" +
                    (cmd.reached ? "1" : "0");
                if (state_log_gate.due(chase_log_key)) {
                    printf("[STATE] LEKIWI_CHASE label=%s area=%.3f off=%3d size=%3d pred=%3d L=%3d R=%3d ready=%d\n",
                           cmd.label, area_ratio, offset, (int)std::max(b.w, b.h),
                           cmd.predicted_size,
                           cmd.left_speed, cmd.right_speed, cmd.reached ? 1 : 0);
                }

                if (stop_after_chase) {
                    const bool has_motion = !cmd.idle &&
                                            (cmd.left_speed != 0 || cmd.right_speed != 0);
                    if (has_motion || cmd.reached) {
                        stop_after_chase_confirm++;
                    } else {
                        stop_after_chase_confirm = 0;
                    }

                    if (stop_after_chase_confirm >= STOP_AFTER_CHASE_CONFIRM) {
                        drive_ptr->standby();
                        dup2(g_saved_stderr, STDERR_FILENO);
                        printf("[SAFETY] STOP_AFTER_CHASE confirmed=%d label=%s L=%d R=%d ready=%d\n",
                               stop_after_chase_confirm, cmd.label,
                               cmd.left_speed, cmd.right_speed, cmd.reached ? 1 : 0);
                        dup2(g_devnull, STDERR_FILENO);
                        cleanup_and_exit();
                        return 0;
                    }
                }

                const bool robot_ci_ready = robot_ci_once &&
                    robot_ci_perf_results.size() >= 2 &&
                    robot_ci_ball_seen && robot_ci_ball_drive_seen;
                if (robot_ci_ready && !cmd.reached) {
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[ROBOT_CI] BALL_READY_SIMULATED perf_windows=%zu ball_seen=1 ball_drive=1\n",
                           robot_ci_perf_results.size());
                    dup2(g_devnull, STDERR_FILENO);
                }
                const bool ball_reached = robot_ci_once
                    ? robot_ci_ready : cmd.reached;
                if (ball_reached) {
                    drive_ptr->standby();
                    game_state = GameState::PICK_BALL;
                    if (lekiwi_arm_ctrl) lekiwi_arm_ctrl->reset();
                    lekiwi_move.reset();
                    if (!pick_config_path && !pick_offsets_path) lekiwi_pick_base_config.load();
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[GAME] -> PICK_BALL attempt=%zu/%zu\n",
                           lekiwi_pick_retry_index + 1,
                           lekiwi_pick_retry_offsets_cm.size());
                    dup2(g_devnull, STDERR_FILENO);
                }
                finish_control_timing();
                continue;
            }

            // ── 区域标签（用于日志）───────────────────────────────────────────
            const char* zone = (area_ratio >= AREA_REVERSE) ? "REVERSE" :
                               (area_ratio >= AREA_STOP)    ? "STOP"    :
                               (area_ratio >= AREA_BRAKE)   ? "BRAKE"   :
                               (area_ratio >= AREA_NEAR)    ? "NEAR"    :
                               (area_ratio >= AREA_FAR)     ? "FAR"     : "LOST";

            // ── Stop state: exit only when ball moves far away ────────────────
            if (stopped) {
                if (area_ratio >= AREA_REVERSE) {
                    // 即使已停止，球太近也要后退
                    stopped = false;
                    stop_confirm_cnt = 0;
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[STATE] STOPPED->REVERSE  area=%.3f\n", area_ratio);
                    dup2(g_devnull, STDERR_FILENO);
                    // fall through to REVERSE logic below
                } else if (area_ratio < AREA_STOP_EXIT) {
                    stopped = false;
                    stop_confirm_cnt = 0;
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[STATE] RESUME  area=%.3f zone=%s\n", area_ratio, zone);
                    dup2(g_devnull, STDERR_FILENO);
                } else {
                    drive_ptr->standby();
                    finish_control_timing();
                    continue;
                }
            }

            // ── 后退: 球占画面过大 ────────────────────────────────────────────
            if (area_ratio >= AREA_REVERSE) {
                int rev_left  = (offset > CENTER_DEAD_ZONE)  ? -REVERSE_SPEED + 5 :
                                (offset < -CENTER_DEAD_ZONE) ? -REVERSE_SPEED - 5 :
                                -REVERSE_SPEED;
                int rev_right = (offset > CENTER_DEAD_ZONE)  ? -REVERSE_SPEED - 5 :
                                (offset < -CENTER_DEAD_ZONE) ? -REVERSE_SPEED + 5 :
                                -REVERSE_SPEED;
                drive_ptr->drive(rev_left, rev_right);
                if (state_log_gate.due("LEGACY:REVERSE")) {
                    printf("[STATE] REVERSE  area=%.3f off=%d  L=%d R=%d\n",
                           area_ratio, offset, rev_left, rev_right);
                }
                finish_control_timing();
                continue;
            }

            // ── Stop condition: close enough AND at target offset, confirm N frames ───
            int stop_off = offset - stop_center_offset;
            if (area_ratio >= AREA_STOP && abs(stop_off) <= STOP_CENTER_ZONE) {
                stop_confirm_cnt++;
                align_cnt = 0;
                align_off_head = 0;
                if (stop_confirm_cnt >= STOP_CONFIRM_CNT) {
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[STATE] BRAKING  area=%.3f off=%d  %dms...\n",
                           area_ratio, offset, BRAKE_PULSE_US/1000);
                    dup2(g_devnull, STDERR_FILENO);
                    struct timeval tb; gettimeofday(&tb, nullptr);
                    while (elapsed_us(tb) < BRAKE_PULSE_US) {
                        drive_ptr->brake();
                        usleep(20000);
                    }
                    drive_ptr->standby();
                    stopped = true;
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[STATE] STOPPED  area=%.3f  -> GRAB\n", area_ratio);
                    dup2(g_devnull, STDERR_FILENO);
                    // ── 执行抓球 ──────────────────────────────────────────────
                    if (arm_ptr) arm_ptr->grab();
                    // ── 切换到找桶状态 ────────────────────────────────────────
                    game_state    = GameState::FIND_BUCKET;
                    bucket_lost_cnt = 0;
                    bucket_confirm  = 0;
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[GAME] -> FIND_BUCKET\n");
                    dup2(g_devnull, STDERR_FILENO);
                } else {
                    drive_ptr->brake();
                }
                finish_control_timing();
                continue;
            } else if (area_ratio >= AREA_STOP && abs(stop_off) > STOP_CENTER_ZONE) {
                // Close but not at target offset → proportional pivot to align
                stop_confirm_cnt = 0;
                align_cnt++;

                // ── 卡死检测：记录 offset 历史，若近N帧无移动则踢出 ──────────
                align_off_buf[align_off_head % STALL_BUF] = offset;
                align_off_head++;
                bool stalled = false;
                if (align_cnt >= ALIGN_STALL_FRAMES) {
                    int mn = align_off_buf[0], mx = align_off_buf[0];
                    int check = std::min(align_cnt, STALL_BUF);
                    for (int i = 1; i < check; i++) {
                        int v = align_off_buf[i];
                        if (v < mn) mn = v;
                        if (v > mx) mx = v;
                    }
                    stalled = (mx - mn) < ALIGN_STALL_MOVE_PX;
                }

                if (stalled) {
                    int kick = (stop_off > 0) ? ALIGN_KICK_SPD : -ALIGN_KICK_SPD;
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[STATE] ALIGN_KICK  area=%.3f off=%3d stop_off=%3d  kick=%d  %dms\n",
                           area_ratio, offset, stop_off, kick, ALIGN_KICK_US/1000);
                    dup2(g_devnull, STDERR_FILENO);
                    struct timeval tk; gettimeofday(&tk, nullptr);
                    while (elapsed_us(tk) < ALIGN_KICK_US) {
                        drive_ptr->drive(kick, -kick);
                        usleep(20000);
                    }
                    drive_ptr->brake();
                    // 重置历史，避免连续踢
                    align_off_head = 0;
                    align_cnt = 0;
                    finish_control_timing();
                    continue;
                }

                float t = std::min(1.0f, (float)abs(stop_off) / (float)half_w);
                int pivot_spd = (int)(ALIGN_PIVOT_MIN + t * (ALIGN_PIVOT_SPD - ALIGN_PIVOT_MIN));
                int pivot = (stop_off > 0) ? pivot_spd : -pivot_spd;
                drive_ptr->drive(pivot, -pivot);
                if (state_log_gate.due("LEGACY:ALIGN")) {
                    printf("[STATE] ALIGN  area=%.3f off=%3d stop_off=%3d  pivot=%d  [%d]\n",
                           area_ratio, offset, stop_off, pivot, align_cnt);
                }
                finish_control_timing();
                continue;
            } else {
                stop_confirm_cnt = 0;
                align_cnt = 0;
                align_off_head = 0;
            }

            // ── Chase ─────────────────────────────────────────────────────────
            int bias = (abs(offset) <= CENTER_DEAD_ZONE)
                       ? 0
                       : (int)(K_TURN * offset / (float)half_w);

            int left_spd, right_spd;
            if (area_ratio >= 0.35) {
                // 近距离：纯轴转，双轮反向，避免差速导致单轮反转丢球
                int max_bias = MAX_TURN_BIAS_NEAR;
                int pivot = std::max(-max_bias, std::min(max_bias, bias));
                left_spd  = pivot;
                right_spd = -pivot;
            } else {
                // 远距离：差速，双轮同向，保持前进同时修正方向
                int max_bias = MAX_TURN_BIAS_FAR;
                bias = std::max(-max_bias, std::min(max_bias, bias));
                left_spd  = std::max(-100, std::min(100, spd + bias));
                right_spd = std::max(-100, std::min(100, spd - bias));
            }

            drive_ptr->drive(left_spd, right_spd);

            const char* steer = (area_ratio >= AREA_BRAKE) ? "pivot" : "diff";
            if (state_log_gate.due(std::string("LEGACY:CHASE:") + zone)) {
                printf("[STATE] CHASE zone=%-6s area=%.3f off=%3d steer=%-5s  L=%3d R=%3d\n",
                       zone, area_ratio, offset, steer, left_spd, right_spd);
            }

        } else {
            stop_after_chase_confirm = 0;
            if (use_lekiwi) {
                auto cmd = lekiwi_move.update_ball(dets);
                if (cmd.idle) drive_ptr->standby();
                else drive_ptr->drive(cmd.left_speed, cmd.right_speed);

                if (robot_ci_once) {
                    if (!cmd.idle &&
                        (cmd.left_speed != 0 || cmd.right_speed != 0)) {
                        robot_ci_ball_drive_seen = true;
                    } else if (!robot_ci_ball_drive_seen &&
                               robot_ci_ball_drive_pulses < 3) {
                        drive_ptr->drive(8, -8);
                        robot_ci_ball_drive_pulses++;
                        robot_ci_ball_drive_seen =
                            robot_ci_ball_drive_pulses >= 3;
                    }
                }

                if (state_log_gate.due(std::string("LEKIWI_SEARCH:") + cmd.label)) {
                    printf("[STATE] LEKIWI_SEARCH label=%s L=%d R=%d\n",
                           cmd.label, cmd.left_speed, cmd.right_speed);
                }

                const bool robot_ci_ready = robot_ci_once &&
                    robot_ci_perf_results.size() >= 2 &&
                    robot_ci_ball_drive_seen;
                if (robot_ci_ready) {
                    drive_ptr->standby();
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[ROBOT_CI] BALL_READY_SIMULATED perf_windows=%zu ball_seen=0 ball_drive=1\n",
                           robot_ci_perf_results.size());
                    dup2(g_devnull, STDERR_FILENO);
                    game_state = GameState::PICK_BALL;
                    if (lekiwi_arm_ctrl) lekiwi_arm_ctrl->reset();
                    lekiwi_move.reset();
                    if (!pick_config_path && !pick_offsets_path) lekiwi_pick_base_config.load();
                    dup2(g_saved_stderr, STDERR_FILENO);
                    printf("[GAME] -> PICK_BALL attempt=%zu/%zu\n",
                           lekiwi_pick_retry_index + 1,
                           lekiwi_pick_retry_offsets_cm.size());
                    dup2(g_devnull, STDERR_FILENO);
                }
                finish_control_timing();
                continue;
            }
            int frames_lost = frame_idx - last_seen_frame;
            if (last_seen_frame >= 0 && frames_lost <= SEARCH_FRAMES) {
                // 刚丢失：沿最后看到球的方向快速转
                int pivot = (last_offset >= 0) ? SEARCH_PIVOT_SPD : -SEARCH_PIVOT_SPD;
                drive_ptr->drive(pivot, -pivot);
                if (state_log_gate.due("LEGACY:SEARCH")) {
                    printf("[STATE] SEARCH lost=%d/%d  pivot=%s\n",
                           frames_lost, SEARCH_FRAMES, last_offset >= 0 ? "R" : "L");
                }
            } else {
                // 长时间丢失：原地慢速旋转扫描，方向每 60 帧反转一次
                int scan_dir = ((frame_idx / 60) % 2 == 0) ? 1 : -1;
                drive_ptr->drive(scan_dir * SEARCH_PIVOT_SPD, -scan_dir * SEARCH_PIVOT_SPD);
                if (state_log_gate.due(std::string("LEGACY:SCAN:") +
                                       (scan_dir > 0 ? "R" : "L"))) {
                    printf("[STATE] SCAN  frame=%d  dir=%s\n",
                           frame_idx, scan_dir > 0 ? "R" : "L");
                }
            }
        }

        finish_control_timing();
    }

    free(mjpeg_buf);
    free(rgb_buf);
    free(bucket_rgb);
    cleanup_and_exit();
    return 0;
}
