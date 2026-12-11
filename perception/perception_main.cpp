#include "perception_result.hpp"
#include "bucket_detector.hpp"

#include "capture/uvc_capture.hpp"
#include "detect/detect.hpp"
#include "logger.hpp"
#include "protocol/robot_runtime_config_v1.h"
#include "robot/ivc_reply_policy.hpp"
#include "robot/lekiwi_runtime_config.hpp"

#include <ivshmem.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <time.h>
#include <sys/random.h>
#include <turbojpeg.h>
#include <unistd.h>
#include <vector>

namespace {

constexpr int kFrameWidth = 640;
constexpr int kFrameHeight = 480;
constexpr size_t kMjpegCapacity = 1024 * 1024;
constexpr int kIvcRetryCount = 5;
constexpr useconds_t kIvcRetryDelayUs = 1000;
constexpr uint16_t kControlPeer = 1;
// Keep crash-reproduction progress visible in the host-side serial capture.
// At roughly 25-30 FPS this emits one sampled stage trace per second.
constexpr uint64_t kDebugTraceEveryResults = 30;
constexpr uint64_t kSlowIvcWriteMs = 20;
constexpr uint64_t kRobotCiPerceptionMs = 20000;
constexpr uint64_t kRobotCiTotalMs = 62000;
constexpr uint64_t kRobotCiPickReadyMs = 5000;
constexpr uint64_t kRobotCiPickParkTimeoutMs = 24000;
constexpr int kConfigAckTimeoutMs = 1000;
constexpr int kConfigBeginAckTimeoutMs = 90000;
constexpr int kConfigRetryCount = 3;

std::atomic<bool> g_stop{false};
std::atomic<bool> g_diag_stop{false};
std::atomic<uint64_t> g_diag_attempt{0};
std::atomic<uint64_t> g_diag_inference{0};
std::atomic<uint64_t> g_diag_progress{0};

enum class DiagStage : int {
    Idle,
    Capture,
    Decode,
    Rknn,
    Result,
    Ivc,
};

std::atomic<DiagStage> g_diag_stage{DiagStage::Idle};

const char* diag_stage_name(DiagStage stage) {
    switch (stage) {
    case DiagStage::Idle: return "idle";
    case DiagStage::Capture: return "capture";
    case DiagStage::Decode: return "decode";
    case DiagStage::Rknn: return "rknn";
    case DiagStage::Result: return "result";
    case DiagStage::Ivc: return "ivc";
    }
    return "unknown";
}

static_assert(sizeof(perception::PerceptionResultV2) == IVSHMEM_MAX_RECORD_BYTES,
              "PerceptionResultV2 must exactly fill the IVSHMEM record");
static_assert(sizeof(robot_config_message_v1) == IVSHMEM_MAX_RECORD_BYTES,
              "Robot configuration message must exactly fill one IVSHMEM record");

uint64_t monotonic_ms();

class IvcPublisher {
public:
    IvcPublisher() = default;
    ~IvcPublisher() {
        if (channel_ != nullptr) ivshmem_close(channel_);
    }

    IvcPublisher(const IvcPublisher&) = delete;
    IvcPublisher& operator=(const IvcPublisher&) = delete;

    int close() {
        auto* channel = channel_;
        channel_ = nullptr;
        return channel ? ivshmem_close(channel) : 0;
    }

    uint32_t session_id() const { return session_id_; }

    bool open_channel() {
        const int status = ivshmem_open_peer(kControlPeer, &channel_);
        if (status != 0) {
            LOGE("Failed to open IVSHMEM peer %u: %s (%d)",
                 kControlPeer, std::strerror(-status), status);
            return false;
        }
        return true;
    }

    bool send(const perception::PerceptionResultV2& result, bool& dropped) {
        dropped = false;
        for (int attempt = 0; attempt < kIvcRetryCount; ++attempt) {
            const int status =
                ivshmem_send(channel_, &result, sizeof(result), 0);
            if (status == 0) return true;
            // Retry briefly when the peer cannot accept another frame.
            if (status == -EAGAIN || status == -ETIMEDOUT) {
                usleep(kIvcRetryDelayUs);
                continue;
            }
            LOGE("AxVisor IVC send failed at seq=%llu: %s (%d)",
                 static_cast<unsigned long long>(result.sequence),
                 std::strerror(-status), status);
            return false;
        }

        dropped = true;
        return true;
    }

    bool sync_config(const robot_runtime_config_v2& config) {
        const size_t size = config.base.size;
        const auto* bytes = reinterpret_cast<const uint8_t*>(&config);
        const uint16_t chunk_count = static_cast<uint16_t>(
            (size + ROBOT_CONFIG_CHUNK_PAYLOAD_SIZE - 1U) /
            ROBOT_CONFIG_CHUNK_PAYLOAD_SIZE);
        const uint32_t crc = robot_config_crc32(&config, size);
        uint32_t session = 0;
        ssize_t random_size;
        do {
            random_size = getrandom(&session, sizeof(session), 0);
        } while (random_size < 0 && errno == EINTR && !g_stop.load());
        if (random_size != sizeof(session)) {
            LOGE("Failed to create robot configuration session: %s", std::strerror(errno));
            return false;
        }
        if (session == 0U) session = 1U;
        session_id_ = session;
        config_crc_ = crc;

        robot_config_message_v1 message{};
        initialize_config_message(message, ROBOT_CONFIG_BEGIN, session,
                                  chunk_count, crc, config.base.size);
        if (!exchange_config_message(message, ROBOT_CONFIG_ACK, 0U)) return false;

        for (uint16_t chunk = 0; chunk < chunk_count; ++chunk) {
            initialize_config_message(message, ROBOT_CONFIG_CHUNK, session,
                                      chunk_count, crc, config.base.size);
            message.chunk_index = chunk;
            const size_t offset = static_cast<size_t>(chunk) *
                                  ROBOT_CONFIG_CHUNK_PAYLOAD_SIZE;
            const size_t remaining = size - offset;
            message.payload_size = static_cast<uint16_t>(std::min(
                remaining, static_cast<size_t>(ROBOT_CONFIG_CHUNK_PAYLOAD_SIZE)));
            std::memcpy(message.payload, bytes + offset, message.payload_size);
            if (!exchange_config_message(message, ROBOT_CONFIG_ACK,
                                         static_cast<uint16_t>(chunk + 1U))) {
                return false;
            }
        }

        initialize_config_message(message, ROBOT_CONFIG_COMMIT, session,
                                  chunk_count, crc, config.base.size);
        message.chunk_index = chunk_count;
        if (!exchange_config_message(message, ROBOT_CONFIG_APPLIED,
                                     chunk_count)) {
            return false;
        }
        std::printf("ROBOT_CONFIG_APPLIED session=%u chunks=%u crc=0x%08x\n",
                    session, chunk_count, crc);
        std::printf("IVSHMEM_BIDIRECTIONAL_PASS tx=%u rx=%u\n",
                    static_cast<unsigned>(chunk_count + 2U),
                    static_cast<unsigned>(chunk_count + 2U));
        std::fflush(stdout);
        return true;
    }

    bool wait_control_complete(const perception::PerceptionResultV2& last,
                               bool pick_park, uint32_t expected_checks) {
        const uint64_t timeout_ms = pick_park ? kRobotCiPickParkTimeoutMs : 10000;
        const uint64_t deadline = monotonic_ms() + timeout_ms;
        std::printf("ROBOT_CONTROL_WAIT session=%u timeout_ms=%llu\n", session_id_,
                    static_cast<unsigned long long>(timeout_ms));
        std::fflush(stdout);
        robot_config_message_v1 query{};
        initialize_config_message(query, ROBOT_CONTROL_FINISH, session_id_, 0, config_crc_);
        auto heartbeat = last;
        while (!g_stop.load() && monotonic_ms() < deadline) {
            bool dropped = false;
            ++heartbeat.sequence;
            if (!send(heartbeat, dropped) || dropped) return false;
            const int sent = ivshmem_send(channel_, &query, sizeof(query), 0);
            if (sent != 0 && sent != -EAGAIN && sent != -ETIMEDOUT) return false;
            robot_config_message_v1 reply{};
            const int received = ivshmem_recv(channel_, &reply, sizeof(reply), 100);
            if (received == -ETIMEDOUT || received == -EAGAIN) continue;
            if (received != static_cast<int>(sizeof(reply)) ||
                reply.magic != ROBOT_CONFIG_MESSAGE_MAGIC ||
                reply.version != ROBOT_CONFIG_MESSAGE_VERSION) return false;
            if (reply.session_id != session_id_) continue;
            if (reply.type == ROBOT_CONFIG_ACK || reply.type == ROBOT_CONFIG_APPLIED) continue;
            if (reply.type != ROBOT_CONTROL_RESULT || reply.config_crc32 != config_crc_ ||
                reply.payload_size != sizeof(robot_control_result_v1)) return false;
            robot_control_result_v1 result{};
            std::memcpy(&result, reply.payload, sizeof(result));
            if (reply.status == ROBOT_CONTROL_STATUS_PENDING) {
                usleep(50000);
                continue;
            }
            const bool cycles_match =
                pick_park ? result.completed_cycles == 0 : result.completed_cycles > 0;
            if (reply.status != ROBOT_CONFIG_STATUS_OK || result.error_code != 0 ||
                !cycles_match || result.checks != expected_checks) {
                LOGE("Robot control failed session=%u status=%u state=%u error=%d",
                     session_id_, reply.status, result.controller_state, result.error_code);
                return false;
            }
            std::printf("ROBOT_CONTROL_DONE session=%u status=ok cycles=%u checks=%u\n",
                        session_id_, result.completed_cycles, result.checks);
            std::fflush(stdout);
            return true;
        }
        LOGE("Robot control completion timeout/interrupted session=%u", session_id_);
        return false;
    }

private:
    static void initialize_config_message(robot_config_message_v1& message,
                                          uint8_t type, uint32_t session,
                                          uint16_t chunk_count, uint32_t crc,
                                          uint16_t config_size = sizeof(robot_runtime_config_v1)) {
        std::memset(&message, 0, sizeof(message));
        message.magic = ROBOT_CONFIG_MESSAGE_MAGIC;
        message.version = ROBOT_CONFIG_MESSAGE_VERSION;
        message.type = type;
        message.session_id = session;
        message.chunk_count = chunk_count;
        message.config_size = config_size;
        message.config_crc32 = crc;
    }

    bool exchange_config_message(const robot_config_message_v1& message,
                                 uint8_t expected_type,
                                 uint16_t expected_next) {
        const uint64_t deadline = monotonic_ms() + (message.type == ROBOT_CONFIG_BEGIN ?
            kConfigBeginAckTimeoutMs : kConfigAckTimeoutMs * kConfigRetryCount);
        uint64_t resend_at = 0;
        int attempt = 0;
        while (!g_stop.load() && monotonic_ms() < deadline) {
            if (monotonic_ms() >= resend_at) {
                ++attempt;
                const int send_status = ivshmem_send(channel_, &message, sizeof(message), 0);
                if (send_status != 0 && send_status != -EAGAIN && send_status != -ETIMEDOUT) {
                    LOGE("Robot config send failed type=%u chunk=%u attempt=%d: %s (%d)",
                         message.type, message.chunk_index, attempt,
                         std::strerror(-send_status), send_status);
                    return false;
                }
                resend_at = monotonic_ms() + 1000;
            }

            robot_config_message_v1 response{};
            const uint64_t now = monotonic_ms();
            if (now >= deadline) break;
            const int recv_status = ivshmem_recv(
                channel_, &response, sizeof(response),
                static_cast<int>(std::min<uint64_t>(1000, deadline - now)));
            if (recv_status == -ETIMEDOUT || recv_status == -EAGAIN) {
                if (attempt == 1 || attempt % 5 == 0) {
                    std::printf("ROBOT_CONFIG_WAIT type=%u session=%u attempt=%d\n",
                                message.type, session_id_, attempt);
                    std::fflush(stdout);
                }
                continue;
            }
            if (recv_status < 0) return false;
            const auto verdict = config_reply_policy(response, static_cast<size_t>(recv_status), message,
                                                     expected_type, expected_next);
            if (verdict == IvcReply::Ignore) continue;
            if (verdict == IvcReply::Reject) {
                LOGE("Robot config ACK invalid type=%u chunk=%u response_type=%u "
                     "status=%u next=%u size=%zu",
                     message.type, message.chunk_index, response.type,
                     response.status, response.chunk_count, static_cast<size_t>(recv_status));
                return false;
            }
            std::printf("ROBOT_CONFIG_ACK type=%u chunk=%u next=%u attempt=%d\n",
                        message.type, message.chunk_index,
                        response.chunk_count, attempt);
            std::fflush(stdout);
            return true;
        }
        LOGE("Robot config exchange exhausted retries type=%u chunk=%u",
             message.type, message.chunk_index);
        return false;
    }

    struct ivshmem* channel_ = nullptr;
    uint32_t session_id_ = 0;
    uint32_t config_crc_ = 0;
};

void signal_handler(int) {
    g_stop.store(true);
}

uint64_t monotonic_ms() {
    timespec now{};
    clock_gettime(CLOCK_MONOTONIC, &now);
    return static_cast<uint64_t>(now.tv_sec) * 1000ULL +
           static_cast<uint64_t>(now.tv_nsec) / 1000000ULL;
}

uint64_t monotonic_us() {
    timespec now{};
    clock_gettime(CLOCK_MONOTONIC, &now);
    return static_cast<uint64_t>(now.tv_sec) * 1000000ULL + now.tv_nsec / 1000ULL;
}

bool parse_nonnegative(const char* value, int& output) {
    errno = 0;
    char* end = nullptr;
    const long parsed = std::strtol(value, &end, 10);
    if (errno != 0 || end == value || *end != '\0' || parsed < 0 || parsed > 100000000L) {
        return false;
    }
    output = static_cast<int>(parsed);
    return true;
}

bool parse_positive_double(const char* value, double& output) {
    errno = 0;
    char* end = nullptr;
    const double parsed = std::strtod(value, &end);
    if (errno != 0 || end == value || *end != '\0' || parsed <= 0.0 || parsed > 1000.0) {
        return false;
    }
    output = parsed;
    return true;
}

void usage(const char* program) {
    std::fprintf(
        stderr,
        "Usage: %s <model.rknn> [uvc-index] [--max-results N] [--report-every N]\n"
        "       [--status-every N] [--pipeline-heartbeat 0|1] [--profile-pipeline]\n"
        "       [--transport stdout|ivc]\n"
        "       [--calibration FILE] [--pick-config FILE]\n"
        "       [--robot-ci-once [--pick-park] [--min-fps N] | --robot-demo-once]\n"
        "  --max-results 0 keeps the perception loop running (default).\n"
        "  --report-every N emits one result per N inferences (default 1).\n"
        "  --status-every N prints rate and the latest detection in one status\n"
        "    line every N emitted results; 0 disables it (default 60).\n"
        "  --pipeline-heartbeat 1 prints a pipeline diagnostic every second;\n"
        "    0 disables the diagnostic thread (default 0).\n"
        "  --transport ivc publishes each result through IVSHMEM.\n"
        "  --robot-ci-once measures real perception for 20 seconds, then\n"
        "    publishes a deterministic raised-wheel pick/place validation.\n"
        "  --pick-park ends robot CI after a simulated pick and verified park.\n"
        "  --min-fps N sets the robot-CI perception threshold (default 15).\n",
        program);
}

class JpegDecoder {
public:
    JpegDecoder() : handle_(tjInitDecompress()) {}
    ~JpegDecoder() { close(); }
    JpegDecoder(const JpegDecoder&) = delete;
    JpegDecoder& operator=(const JpegDecoder&) = delete;
    tjhandle get() const { return handle_; }
    int close() {
        tjhandle handle = handle_;
        handle_ = nullptr;
        return handle ? tjDestroy(handle) : 0;
    }
private:
    tjhandle handle_;
};

int decode_mjpeg(JpegDecoder& context, const uint8_t* jpeg,
                 size_t jpeg_length,
                 uint8_t* output,
                 int output_width,
                 int output_height,
                 int& pad_x,
                 int& pad_y,
                 float& scale) {
    tjhandle decoder = context.get();
    if (decoder == nullptr) return -1;

    int source_width = 0;
    int source_height = 0;
    int subsampling = 0;
    int colorspace = 0;
    if (tjDecompressHeader3(decoder,
                            jpeg,
                            jpeg_length,
                            &source_width,
                            &source_height,
                            &subsampling,
                            &colorspace) < 0) {
        return -1;
    }

    scale = std::min(output_width / static_cast<float>(source_width),
                     output_height / static_cast<float>(source_height));
    const int scaled_width = std::max(1, static_cast<int>(source_width * scale));
    const int scaled_height = std::max(1, static_cast<int>(source_height * scale));
    pad_x = (output_width - scaled_width) / 2;
    pad_y = (output_height - scaled_height) / 2;

    // A matching camera/model scale needs neither a temporary RGB allocation
    // nor a full-frame copy. TurboJPEG's pitch writes directly into letterbox.
    const bool direct = scaled_width == source_width && scaled_height == source_height;
    if (direct && (pad_x != 0 || pad_y != 0)) {
        std::memset(output, 114, static_cast<size_t>(output_width) * output_height * 3);
    }
    std::vector<uint8_t> scaled(direct ? 0 : static_cast<size_t>(scaled_width) * scaled_height * 3);
    uint8_t* decoded = direct ? output + (static_cast<size_t>(pad_y) * output_width + pad_x) * 3
                              : scaled.data();
    const int result = tjDecompress2(decoder,
                                     jpeg,
                                     jpeg_length,
                                     decoded,
                                     scaled_width,
                                     direct ? output_width * 3 : 0,
                                     scaled_height,
                                     TJPF_RGB,
                                     TJFLAG_FASTDCT);
    if (result < 0) return -1;
    if (direct) return 0;

    std::memset(output, 114, static_cast<size_t>(output_width) * output_height * 3);
    for (int row = 0; row < scaled_height; ++row) {
        std::memcpy(output + (static_cast<size_t>(row + pad_y) * output_width + pad_x) * 3,
                    scaled.data() + static_cast<size_t>(row) * scaled_width * 3,
                    static_cast<size_t>(scaled_width) * 3);
    }
    return 0;
}

perception::PerceptionResultV2 make_result(
    uint64_t sequence,
    const std::vector<detection>& detections,
    const perception::BucketDetection& bucket) {
    perception::PerceptionResultV2 result;
    result.sequence = sequence;
    result.monotonic_ms = monotonic_ms();
    result.frame_width = kFrameWidth;
    result.frame_height = kFrameHeight;
    if (bucket.visible) {
        result.flags |= perception::kBucketVisible;
        result.bucket_center_x = perception::clamp_u16(bucket.center_x);
        result.bucket_center_y = perception::clamp_u16(bucket.center_y);
        result.bucket_box_width = perception::clamp_u16(bucket.width);
        result.bucket_box_height = perception::clamp_u16(bucket.height);
    }
    if (detections.empty()) return result;

    const detection* best = &detections.front();
    for (const auto& candidate : detections) {
        if (candidate.score > best->score) best = &candidate;
    }

    result.flags |= perception::kTargetVisible;
    result.confidence_milli = perception::clamp_u16(
        static_cast<int>(std::max(0.0f, std::min(1.0f, best->score)) * 1000.0f));
    result.center_x = perception::clamp_u16(static_cast<int>(best->bbox.x));
    result.center_y = perception::clamp_u16(static_cast<int>(best->bbox.y));
    result.box_width = perception::clamp_u16(static_cast<int>(best->bbox.w));
    result.box_height = perception::clamp_u16(static_cast<int>(best->bbox.h));
    return result;
}

const char* apply_robot_ci_scene(perception::PerceptionResultV2& result,
                                 uint64_t script_ms, bool pick_park) {
    result.flags = perception::kRobotCi;
    if (pick_park) result.flags |= PERCEPTION_ROBOT_CI_PICK_PARK;
    result.confidence_milli = 1000;
    result.center_x = kFrameWidth / 2;
    result.center_y = kFrameHeight / 2;
    result.box_width = 0;
    result.box_height = 0;
    result.bucket_center_x = kFrameWidth / 2;
    result.bucket_center_y = kFrameHeight / 2;
    result.bucket_box_width = 0;
    result.bucket_box_height = 0;

    if (script_ms < 1000) return "ball-missing";
    result.flags |= perception::kTargetVisible;
    result.box_width = 80;
    result.box_height = 80;
    if (script_ms < 2000) {
        result.center_x = 180;
        return "ball-left";
    }
    if (script_ms < 3000) {
        result.center_x = 460;
        return "ball-right";
    }
    if (script_ms < 4000) return "ball-forward";
    if (script_ms < kRobotCiPickReadyMs) {
        result.box_width = 180;
        result.box_height = 180;
        return "ball-reverse";
    }

    result.box_width = 155;
    result.box_height = 155;
    if (pick_park || script_ms < 19000) return "ball-ready-arm-pick";

    result.flags &= static_cast<uint16_t>(~perception::kTargetVisible);
    if (script_ms < 20000) return "bucket-missing";
    result.flags |= perception::kBucketVisible;
    result.bucket_box_width = 200;
    result.bucket_box_height = 200;
    if (script_ms < 21000) {
        result.bucket_center_x = 180;
        return "bucket-left";
    }
    if (script_ms < 22000) {
        result.bucket_center_x = 460;
        return "bucket-right";
    }
    if (script_ms < 23000) return "bucket-forward";
    if (script_ms < 24000) {
        result.bucket_box_width = 420;
        result.bucket_box_height = 420;
        return "bucket-reverse";
    }
    result.bucket_box_width = 380;
    result.bucket_box_height = 380;
    return "bucket-ready-arm-place";
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        usage(argv[0]);
        return 2;
    }

    const char* model_path = argv[1];
    int uvc_index = 0;
    int max_results = 0;
    int report_every = 1;
    int status_every = 60;
    int pipeline_heartbeat = 0;
    bool profile_pipeline = false;
    bool robot_ci_once = false;
    bool robot_demo_once = false;
    bool ci_pick_park = false;
    double robot_ci_min_fps = 15.0;
    std::string transport = "stdout";
    std::string calibration_path = "config/lekiwi_calibration.json";
    const char* pick_config_path = nullptr;
    int argument = 2;
    if (argument < argc && argv[argument][0] != '-') {
        if (!parse_nonnegative(argv[argument], uvc_index)) {
            LOGE("Invalid UVC index: %s", argv[argument]);
            return 2;
        }
        ++argument;
    }
    while (argument < argc) {
        if (std::strcmp(argv[argument], "--max-results") == 0 && argument + 1 < argc) {
            if (!parse_nonnegative(argv[argument + 1], max_results)) {
                LOGE("Invalid --max-results value: %s", argv[argument + 1]);
                return 2;
            }
            argument += 2;
        } else if (std::strcmp(argv[argument], "--report-every") == 0 && argument + 1 < argc) {
            if (!parse_nonnegative(argv[argument + 1], report_every) || report_every == 0) {
                LOGE("Invalid --report-every value: %s", argv[argument + 1]);
                return 2;
            }
            argument += 2;
        } else if (std::strcmp(argv[argument], "--status-every") == 0 &&
                   argument + 1 < argc) {
            if (!parse_nonnegative(argv[argument + 1], status_every)) {
                LOGE("Invalid --status-every value: %s", argv[argument + 1]);
                return 2;
            }
            argument += 2;
        } else if (std::strcmp(argv[argument], "--pipeline-heartbeat") == 0 &&
                   argument + 1 < argc) {
            if (!parse_nonnegative(argv[argument + 1], pipeline_heartbeat) ||
                pipeline_heartbeat > 1) {
                LOGE("Invalid --pipeline-heartbeat value: %s", argv[argument + 1]);
                return 2;
            }
            argument += 2;
        } else if (std::strcmp(argv[argument], "--profile-pipeline") == 0) {
            profile_pipeline = true;
            ++argument;
        } else if (std::strcmp(argv[argument], "--transport") == 0 && argument + 1 < argc) {
            transport = argv[argument + 1];
            if (transport != "stdout" && transport != "ivc") {
                LOGE("Invalid --transport value: %s", transport.c_str());
                return 2;
            }
            argument += 2;
        } else if (std::strcmp(argv[argument], "--robot-ci-once") == 0) {
            robot_ci_once = true;
            ++argument;
        } else if (std::strcmp(argv[argument], "--robot-demo-once") == 0) {
            robot_demo_once = true;
            ++argument;
        } else if (std::strcmp(argv[argument], "--pick-park") == 0) {
            ci_pick_park = true;
            ++argument;
        } else if (std::strcmp(argv[argument], "--min-fps") == 0 && argument + 1 < argc) {
            if (!parse_positive_double(argv[argument + 1], robot_ci_min_fps)) {
                LOGE("Invalid --min-fps value: %s", argv[argument + 1]);
                return 2;
            }
            argument += 2;
        } else if (std::strcmp(argv[argument], "--calibration") == 0 &&
                   argument + 1 < argc) {
            calibration_path = argv[argument + 1];
            argument += 2;
        } else if (std::strcmp(argv[argument], "--pick-config") == 0 &&
                   argument + 1 < argc) {
            pick_config_path = argv[argument + 1];
            argument += 2;
        } else {
            LOGE("Unknown argument: %s", argv[argument]);
            usage(argv[0]);
            return 2;
        }
    }

    if (ci_pick_park && (!robot_ci_once || robot_demo_once || transport != "ivc")) {
        LOGE("--pick-park requires --robot-ci-once with --transport ivc");
        return 2;
    }
    const uint32_t expected_checks = ci_pick_park ?
        ROBOT_CONTROL_CHECKS_PICK_PARK : ROBOT_CONTROL_CHECKS_REQUIRED;
    if (pick_config_path == nullptr) {
        pick_config_path = ci_pick_park ?
            "config/lekiwi_pick_park_config.txt" : "config/lekiwi_pick_config.txt";
    }
    if (robot_demo_once) {
        robot_ci_once = true;
        robot_ci_min_fps = 0.0;
    }

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    IvcPublisher ivc;
    if (transport == "ivc") {
        robot_runtime_config_v2 runtime_config{};
        std::string config_error;
        const bool config_built = ci_pick_park ?
            build_lekiwi_ci_park_config(calibration_path, pick_config_path,
                                       runtime_config, config_error) :
            build_lekiwi_runtime_config(calibration_path, pick_config_path,
                                        runtime_config.base, config_error);
        if (!config_built) {
            LOGE("Failed to build robot runtime configuration: %s",
                 config_error.c_str());
            return 1;
        }
        if (!ivc.open_channel() ||
            !ivc.sync_config(runtime_config)) {
            return 1;
        }
    }

    rknn_app_context_t rknn_context{};
    if (detect_init(model_path, &rknn_context) != 0) {
        LOGE("Failed to load model: %s", model_path);
        return 1;
    }

    UvcCapture capture;
    if (capture.open(uvc_index, kFrameWidth, kFrameHeight, 30) != 0) {
        LOGE("Failed to open UVC device %d", uvc_index);
        detect_deinit(&rknn_context);
        return 1;
    }

    JpegDecoder decoder;
    if (decoder.get() == nullptr) {
        LOGE("Failed to create JPEG decoder");
        detect_deinit(&rknn_context);
        return 1;
    }
    std::unique_ptr<uint8_t[]> mjpeg(new uint8_t[kMjpegCapacity]);
    const size_t rgb_size = static_cast<size_t>(rknn_context.model_width) *
                            rknn_context.model_height * 3;
    std::unique_ptr<uint8_t[]> rgb(new uint8_t[rgb_size]);
    perception::BucketDetector bucket_detector;

    LOGI("Starry perception-only pipeline: camera=%d frame=%dx%d model=%dx%d",
         uvc_index,
         kFrameWidth,
         kFrameHeight,
         rknn_context.model_width,
         rknn_context.model_height);
    for (int valid = 0; valid < 10 && !g_stop.load();) {
        if (capture.getFrame(mjpeg.get(), kMjpegCapacity, 500) > 0) ++valid;
    }
    std::printf("STARRY_PERCEPTION_READY protocol=2 transport=%s robot_ci=%u\n",
                transport.c_str(), robot_ci_once ? 1U : 0U);
    std::fflush(stdout);

    std::thread diag_thread;
    if (pipeline_heartbeat != 0) {
        diag_thread = std::thread([] {
            uint64_t last_progress = g_diag_progress.load(std::memory_order_relaxed);
            unsigned stalled_seconds = 0;
            while (!g_diag_stop.load(std::memory_order_relaxed)) {
                sleep(1);
                const uint64_t progress = g_diag_progress.load(std::memory_order_relaxed);
                stalled_seconds = progress == last_progress ? stalled_seconds + 1 : 0;
                last_progress = progress;
                std::printf("STARRY_PIPELINE_HEARTBEAT stage=%s attempt=%llu "
                            "inference=%llu progress=%llu stalled_s=%u\n",
                            diag_stage_name(g_diag_stage.load(std::memory_order_relaxed)),
                            static_cast<unsigned long long>(
                                g_diag_attempt.load(std::memory_order_relaxed)),
                            static_cast<unsigned long long>(
                                g_diag_inference.load(std::memory_order_relaxed)),
                            static_cast<unsigned long long>(progress), stalled_seconds);
                std::fflush(stdout);
            }
        });
    }

    const uint64_t started_ms = monotonic_ms();
    uint64_t perf_window_started_ms = started_ms;
    uint64_t perf_window_started_inferences = 0;
    unsigned perf_windows = 0;
    bool robot_ci_perf_passed = !robot_ci_once;
    bool robot_ci_complete = false;
    uint64_t robot_ci_duration_ms = 0;
    std::string robot_ci_phase;
    uint64_t inference_sequence = 0;
    int emitted = 0;
    int ivc_sent = 0;
    int ivc_dropped = 0;
    int consecutive_failures = 0;
    unsigned capture_failures = 0;
    unsigned decode_failures = 0;
    bool transport_failed = false;
    uint64_t rate_window_started_ms = started_ms;
    uint64_t rate_window_started_inferences = 0;
    int rate_window_started_ivc_sent = 0;
    int rate_window_started_ivc_dropped = 0;
    int rate_window_started_results = 0;
    perception::PerceptionResultV2 latest_result{};
    bool has_latest_result = false;
    bool ball_seen = false;
    uint64_t timing[9]{};
    uint64_t max_frame_us = 0;
    uint64_t max_capture_us = 0;
    const auto maybe_report_status = [&](uint64_t now_ms) {
        if (status_every == 0 || !has_latest_result) return;
        const int window_results = emitted - rate_window_started_results;
        if (window_results < status_every) return;
        const uint64_t window_ms = now_ms - rate_window_started_ms;

        const uint64_t window_inferences =
            inference_sequence - rate_window_started_inferences;
        const int window_ivc_sent = ivc_sent - rate_window_started_ivc_sent;
        const int window_ivc_dropped =
            ivc_dropped - rate_window_started_ivc_dropped;
        const double inference_fps =
            window_inferences * 1000.0 / static_cast<double>(window_ms);
        const double ivc_fps =
            window_ivc_sent * 1000.0 / static_cast<double>(window_ms);

        perception::print_status(latest_result,
                                 static_cast<uint64_t>(window_results),
                                 window_ms / 1000.0,
                                 inference_fps,
                                 ivc_fps,
                                 window_ivc_sent,
                                 window_ivc_dropped);

        if (profile_pipeline) {
            const double divisor = std::max<uint64_t>(window_inferences, 1) * 1000.0;
            std::printf("STARRY_PIPELINE_TIMING frames=%llu capture_ms=%.3f copy_ms=%.3f "
                        "decode_ms=%.3f input_ms=%.3f run_ms=%.3f output_ms=%.3f "
                        "post_release_ms=%.3f bucket_ms=%.3f ivc_ms=%.3f "
                        "max_frame_ms=%.3f max_capture_ms=%.3f\n",
                        static_cast<unsigned long long>(window_inferences),
                        timing[0]/divisor, timing[1]/divisor, timing[2]/divisor,
                        timing[3]/divisor, timing[4]/divisor, timing[5]/divisor,
                        timing[6]/divisor, timing[7]/divisor, timing[8]/divisor,
                        max_frame_us/1000.0, max_capture_us/1000.0);
            std::memset(timing, 0, sizeof(timing));
            max_frame_us = max_capture_us = 0;
        }
        std::fflush(stdout);
        rate_window_started_ms = now_ms;
        rate_window_started_inferences = inference_sequence;
        rate_window_started_ivc_sent = ivc_sent;
        rate_window_started_ivc_dropped = ivc_dropped;
        rate_window_started_results = emitted;
    };
    while (!g_stop.load() && (max_results == 0 || emitted < max_results)) {
        g_diag_attempt.fetch_add(1, std::memory_order_relaxed);
        g_diag_stage.store(DiagStage::Capture, std::memory_order_relaxed);
        const uint64_t frame_started_us = profile_pipeline ? monotonic_us() : 0;
        long wait_us = 0, copy_us = 0;
        const int jpeg_length = capture.getFrame(mjpeg.get(), kMjpegCapacity, 1000,
                                                 &wait_us, &copy_us);
        timing[0] += wait_us;
        timing[1] += copy_us;
        max_capture_us = std::max(max_capture_us, static_cast<uint64_t>(wait_us));
        g_diag_progress.fetch_add(1, std::memory_order_relaxed);
        if (jpeg_length <= 0) {
            ++capture_failures;
            if (++consecutive_failures >= 10) {
                LOGE("Camera capture failed");
                break;
            }
            continue;
        }

        int pad_x = 0;
        int pad_y = 0;
        float scale = 1.0f;
        g_diag_stage.store(DiagStage::Decode, std::memory_order_relaxed);
        const uint64_t decode_started_us = profile_pipeline ? monotonic_us() : 0;
        if (decode_mjpeg(decoder, mjpeg.get(),
                         static_cast<size_t>(jpeg_length),
                         rgb.get(),
                         rknn_context.model_width,
                         rknn_context.model_height,
                         pad_x,
                         pad_y,
                         scale) != 0) {
            ++decode_failures;
            if (++consecutive_failures >= 10) {
                LOGE("MJPEG decode failed");
                break;
            }
            continue;
        }
        g_diag_progress.fetch_add(1, std::memory_order_relaxed);

        if (profile_pipeline) timing[2] += monotonic_us() - decode_started_us;
        long input_us = 0, run_us = 0, output_us = 0, post_us = 0, release_us = 0;
        std::vector<detection> detections;
        g_diag_stage.store(DiagStage::Rknn, std::memory_order_relaxed);
        if (detect_run(&rknn_context,
                       rgb.get(),
                       rknn_context.model_width,
                       rknn_context.model_height,
                       kFrameWidth,
                       kFrameHeight,
                       pad_x,
                       pad_y,
                       scale,
                       0.5f,
                       0.45f,
                       detections,
                       profile_pipeline ? &input_us : nullptr,
                       profile_pipeline ? &run_us : nullptr,
                       profile_pipeline ? &output_us : nullptr,
                       profile_pipeline ? &post_us : nullptr,
                       profile_pipeline ? &release_us : nullptr) < 0) {
            if (++consecutive_failures >= 10 || robot_ci_once) {
                LOGE("RKNN inference failed");
                break;
            }
            continue;
        }
        g_diag_progress.fetch_add(1, std::memory_order_relaxed);
        timing[3] += input_us;
        timing[4] += run_us;
        timing[5] += output_us;
        timing[6] += post_us + release_us;
        consecutive_failures = 0;
        ++inference_sequence;
        g_diag_inference.store(inference_sequence, std::memory_order_relaxed);
        g_diag_stage.store(DiagStage::Result, std::memory_order_relaxed);
        const uint64_t elapsed_ms = monotonic_ms() - started_ms;
        if (robot_ci_once && perf_windows < 2 &&
            monotonic_ms() - perf_window_started_ms >= 10000) {
            const uint64_t window_elapsed_ms = monotonic_ms() - perf_window_started_ms;
            const uint64_t window_inferences =
                inference_sequence - perf_window_started_inferences;
            const double fps = window_elapsed_ms > 0
                ? window_inferences * 1000.0 / window_elapsed_ms : 0.0;
            ++perf_windows;
            std::printf("STARRY_ROBOT_CI_PERF_WINDOW index=%u/2 elapsed_ms=%llu "
                        "inferences=%llu effective_fps=%.2f threshold=%.2f\n",
                        perf_windows,
                        static_cast<unsigned long long>(window_elapsed_ms),
                        static_cast<unsigned long long>(window_inferences),
                        fps, robot_ci_min_fps);
            std::fflush(stdout);
            if (fps < robot_ci_min_fps) {
                LOGE("Robot CI perception performance failed: %.2f < %.2f FPS",
                     fps, robot_ci_min_fps);
                transport_failed = true;
                break;
            }
            perf_window_started_ms = monotonic_ms();
            perf_window_started_inferences = inference_sequence;
            robot_ci_perf_passed = perf_windows == 2;
        }
        if (inference_sequence % static_cast<uint64_t>(report_every) != 0) {
            continue;
        }

        const uint64_t bucket_started_us = profile_pipeline ? monotonic_us() : 0;
        const perception::BucketDetection bucket = bucket_detector.detect(
            rgb.get(), rknn_context.model_width, rknn_context.model_height);
        if (profile_pipeline) timing[7] += monotonic_us() - bucket_started_us;
        perception::PerceptionResultV2 result =
            make_result(inference_sequence, detections, bucket);
        if (robot_ci_once && !ball_seen && (result.flags & perception::kTargetVisible)) {
            ball_seen = true;
            std::printf("STARRY_ROBOT_BALL_SEEN ball_seen=1 seq=%llu\n",
                        static_cast<unsigned long long>(result.sequence));
            std::fflush(stdout);
        }
        latest_result = result;
        has_latest_result = true;
        if (robot_ci_once && elapsed_ms >= kRobotCiPerceptionMs &&
            (!ci_pick_park || robot_ci_perf_passed)) {
            const char* phase = apply_robot_ci_scene(
                result, elapsed_ms - kRobotCiPerceptionMs, ci_pick_park);
            if (robot_ci_phase != phase) {
                robot_ci_phase = phase;
                std::printf("STARRY_ROBOT_CI_PHASE name=%s elapsed_ms=%llu\n",
                            phase, static_cast<unsigned long long>(elapsed_ms));
                std::fflush(stdout);
            }
        } else if (ci_pick_park) {
            // Measure the existing capture-to-IVSHMEM path with the robot stationary.
            result.flags |= PERCEPTION_ROBOT_CI_PICK_PARK;
        }
        const uint64_t emitted_index = static_cast<uint64_t>(emitted) + 1U;
        const bool debug_trace =
            emitted_index % kDebugTraceEveryResults == 0U;
        if (transport == "ivc") {
            g_diag_stage.store(DiagStage::Ivc, std::memory_order_relaxed);
            bool dropped = false;
            const uint64_t ivc_started_us = monotonic_us();
            if (debug_trace) {
                LOGD("STARRY_DIAG seq=%llu stage=ivc-send-enter sent=%d dropped=%d",
                     static_cast<unsigned long long>(result.sequence), ivc_sent,
                     ivc_dropped);
                std::fflush(stdout);
            }
            if (!ivc.send(result, dropped)) {
                transport_failed = true;
                break;
            }
            const uint64_t ivc_elapsed_us = monotonic_us() - ivc_started_us;
            timing[8] += ivc_elapsed_us;
            const uint64_t ivc_elapsed_ms = ivc_elapsed_us / 1000;
            if (dropped) {
                ++ivc_dropped;
                if (robot_ci_once) {
                    transport_failed = true;
                    break;
                }
                LOGW("AxVisor IVC ring stayed full; dropped seq=%llu total=%d",
                     static_cast<unsigned long long>(result.sequence),
                     ivc_dropped);
            } else {
                ++ivc_sent;
            }
            if (debug_trace || ivc_elapsed_ms >= kSlowIvcWriteMs) {
                LOGD("STARRY_DIAG seq=%llu stage=ivc-send-exit elapsed_ms=%llu "
                     "result=%s sent=%d dropped=%d slow=%u",
                     static_cast<unsigned long long>(result.sequence),
                     static_cast<unsigned long long>(ivc_elapsed_ms),
                     dropped ? "dropped" : "sent", ivc_sent, ivc_dropped,
                     ivc_elapsed_ms >= kSlowIvcWriteMs ? 1U : 0U);
                std::fflush(stdout);
            }
        }
        g_diag_progress.fetch_add(1, std::memory_order_relaxed);
        g_diag_stage.store(DiagStage::Idle, std::memory_order_relaxed);
        if (profile_pipeline) {
            max_frame_us = std::max(max_frame_us, monotonic_us() - frame_started_us);
        }
        ++emitted;
        maybe_report_status(monotonic_ms());
        const bool ready_to_finish = ci_pick_park ?
            robot_ci_perf_passed && elapsed_ms >= kRobotCiPerceptionMs + kRobotCiPickReadyMs :
            elapsed_ms >= kRobotCiTotalMs;
        if (robot_ci_once && ready_to_finish) {
            if (!ivc.wait_control_complete(result, ci_pick_park, expected_checks)) {
                transport_failed = true;
                break;
            }
            robot_ci_complete = true;
            robot_ci_duration_ms = ci_pick_park ? monotonic_ms() - started_ms : elapsed_ms;
            break;
        }
    }

    g_diag_stop.store(true, std::memory_order_relaxed);
    if (diag_thread.joinable()) diag_thread.join();
    capture.close();
    const int jpeg_cleanup = decoder.close();
    const int model_cleanup = detect_deinit(&rknn_context);
    const int ivc_cleanup = ivc.close();
    const bool failed = (robot_ci_once ? consecutive_failures != 0 : consecutive_failures >= 10) ||
        transport_failed || jpeg_cleanup != 0 || model_cleanup != 0 || ivc_cleanup != 0 ||
        (robot_ci_once && (g_stop.load() || !robot_ci_complete ||
                          !robot_ci_perf_passed || ivc_dropped != 0));
    if (failed) {
        std::printf("DUAL_PICK_APPLICATION_FAIL session=%u complete=%u "
                    "interrupted=%u jpeg_cleanup=%d model_cleanup=%d ivc_cleanup=%d dropped=%d\n",
                    ivc.session_id(), robot_ci_complete, g_stop.load(),
                    jpeg_cleanup, model_cleanup, ivc_cleanup, ivc_dropped);
        return 1;
    }
    std::printf("STARRY_PERCEPTION_OK results=%d inferences=%llu ivc_sent=%d ivc_dropped=%d\n",
                emitted, static_cast<unsigned long long>(inference_sequence),
                ivc_sent, ivc_dropped);
    if (std::fflush(stdout) != 0) return 1;
    if (robot_ci_once) {
        std::printf("STARRY_ROBOT_CI_DONE perf=pass duration_ms=%llu\n",
                    static_cast<unsigned long long>(robot_ci_duration_ms));
        if (std::fflush(stdout) != 0) return 1;
        std::printf("DUAL_PICK_APPLICATION_PASS session=%u checks=%u perf_windows=%u "
                    "min_fps=%.2f duration_ms=%llu cleanup=1 ivc_dropped=0 "
                    "capture_dropped=%u decode_dropped=%u\n",
                    ivc.session_id(), expected_checks, perf_windows,
                    robot_ci_min_fps, static_cast<unsigned long long>(robot_ci_duration_ms),
                    capture_failures, decode_failures);
        if (std::fflush(stdout) != 0) return 1;
    }
    return 0;
}
