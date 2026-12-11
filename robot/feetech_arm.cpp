#include "feetech_arm.hpp"
#include "robot/feetech_motion_policy.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdio.h>
#include <time.h>
#include <unistd.h>
#include <vector>

namespace {
const std::array<const char*, 5> kParkJointNames = {{
    "arm_shoulder_pan", "arm_shoulder_lift", "arm_elbow_flex",
    "arm_wrist_flex", "arm_wrist_roll",
}};

double monotonic_ms() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1000000.0;
}

void pace_slow_move(double& deadline_ms, int& overrun_warnings) {
    constexpr double kPeriodMs = 50.0;
    double now_ms = monotonic_ms();
    if (deadline_ms <= 0.0) deadline_ms = now_ms;
    while (now_ms + 0.05 < deadline_ms) {
        const double remaining_ms = deadline_ms - now_ms;
        usleep((useconds_t)std::max(1.0, std::ceil(remaining_ms * 1000.0)));
        now_ms = monotonic_ms();
    }
    const double late_ms = now_ms - deadline_ms;
    if (late_ms > 100.0 && overrun_warnings < 3) {
        fprintf(stderr,
                "[FeetechArm] slow-move cycle late by %.1f ms; "
                "keeping per-command speed limit\n",
                late_ms);
        overrun_warnings++;
    }
    deadline_ms = late_ms > kPeriodMs
        ? now_ms + kPeriodMs : deadline_ms + kPeriodMs;
}

class FeetechGoalRegisterIo final : public feetech_motion::GoalRegisterIo {
public:
    explicit FeetechGoalRegisterIo(feetech::FeetechBus& bus) : bus_(bus) {}

    bool read_goal_position(int id, int& value) override {
        constexpr int kReadAttempts = 3;
        for (int attempt = 1; attempt <= kReadAttempts; attempt++) {
            if (bus_.read_u16(id, feetech::reg::GOAL_POSITION, value, true)) {
                return true;
            }
            if (attempt < kReadAttempts) usleep(20000);
        }
        return false;
    }

    bool write_goal_position(int id, int value) override {
        return bus_.set_goal_position(id, value);
    }

    const std::string& last_error() const override { return bus_.last_error(); }

private:
    feetech::FeetechBus& bus_;
};
} // namespace

FeetechArm::FeetechArm(feetech::FeetechBus& bus, const std::string& calibration_path) : bus_(bus) {
    joints_ = {
        {"arm_shoulder_pan",  {1, -100.0f, 100.0f, false}},
        {"arm_shoulder_lift", {2, -100.0f, 100.0f, false}},
        {"arm_elbow_flex",    {3, -100.0f, 100.0f, false}},
        {"arm_wrist_flex",    {4, -100.0f, 100.0f, false}},
        {"arm_wrist_roll",    {5, -100.0f, 100.0f, false}},
        {"arm_gripper",       {6,    0.0f, 100.0f, true}},
    };
    load_calibration(calibration_path);
    poses_.load("config/lekiwi_arm_poses.txt");
}

bool FeetechArm::load_calibration(const std::string& path) {
    calibrated_ = calibration_.load(path);
    calibration_error_ = calibration_.last_error();
    if (!calibrated_) return false;

    for (auto& kv : joints_) {
        const JointCalibration* cal = calibration_.get(kv.first);
        if (!cal) {
            calibrated_ = false;
            calibration_error_ = "missing joint calibration: " + kv.first;
            return false;
        }
        kv.second.id = cal->id;
    }
    return true;
}

bool FeetechArm::configure() {
    if (!calibrated_) {
        last_error_ = "not calibrated: " + calibration_error_;
        return false;
    }
    auto write_config_u8 = [&](const Joint& joint, uint8_t addr, uint8_t value) {
        if (joint.gripper) {
            return bus_.write_u8_allow_status(
                joint.id, addr, value, feetech::STATUS_ERROR_OVERLOAD);
        }
        return bus_.write_u8(joint.id, addr, value);
    };

    // Disable every arm joint first. Configuring and re-enabling one joint at
    // a time can let an early joint chase a stale power-on goal while the
    // remaining joints are still being prepared.
    for (const auto& kv : joints_) {
        int id = kv.second.id;
        const bool torque_off_ok = kv.second.gripper
            ? write_config_u8(kv.second, feetech::reg::TORQUE_ENABLE, 0)
            : bus_.enable_torque(id, false);
        if (!torque_off_ok) {
            last_error_ = "configure " + kv.first + " id=" + std::to_string(id) +
                          " torque-off failed: " + bus_.last_error();
            fprintf(stderr, "[FeetechArm] configure %s id=%d torque-off failed: %s\n",
                    kv.first.c_str(), id, bus_.last_error().c_str());
            return false;
        }
    }

    std::vector<std::pair<int, int>> hold_goals;
    for (const auto& kv : joints_) {
        int id = kv.second.id;
        if (!write_config_u8(kv.second, feetech::reg::OPERATING_MODE,
                             static_cast<uint8_t>(feetech::OperatingMode::POSITION))) {
            last_error_ = "configure " + kv.first + " id=" + std::to_string(id) +
                          " position-mode failed: " + bus_.last_error();
            fprintf(stderr, "[FeetechArm] configure %s id=%d position-mode failed: %s\n",
                    kv.first.c_str(), id, bus_.last_error().c_str());
            return false;
        }
        if (!write_config_u8(kv.second, feetech::reg::P_COEFFICIENT, 16)) {
            fprintf(stderr, "[FeetechArm] configure %s id=%d P coefficient skipped: %s\n",
                    kv.first.c_str(), id, bus_.last_error().c_str());
        }
        if (!write_config_u8(kv.second, feetech::reg::I_COEFFICIENT, 0)) {
            fprintf(stderr, "[FeetechArm] configure %s id=%d I coefficient skipped: %s\n",
                    kv.first.c_str(), id, bus_.last_error().c_str());
        }
        if (!write_config_u8(kv.second, feetech::reg::D_COEFFICIENT, 32)) {
            fprintf(stderr, "[FeetechArm] configure %s id=%d D coefficient skipped: %s\n",
                    kv.first.c_str(), id, bus_.last_error().c_str());
        }
        if (!write_config_u8(kv.second, feetech::reg::ACCELERATION, 80)) {
            fprintf(stderr, "[FeetechArm] configure %s id=%d acceleration skipped: %s\n",
                    kv.first.c_str(), id, bus_.last_error().c_str());
        }

        int current_raw = 0;
        bool read_ok = false;
        for (int attempt = 0; attempt < 4 && !read_ok; attempt++) {
            if (kv.second.gripper) {
                uint8_t status_error = 0;
                read_ok = bus_.read_u16_allow_status(
                    id, feetech::reg::PRESENT_POSITION, current_raw, true,
                    feetech::STATUS_ERROR_OVERLOAD, status_error);
            } else {
                read_ok = bus_.read_u16(id, feetech::reg::PRESENT_POSITION,
                                        current_raw, true);
            }
            if (!read_ok && attempt < 3) usleep(20000);
        }
        if (!read_ok) {
            last_error_ = "configure " + kv.first + " id=" + std::to_string(id) +
                          " current-position read failed: " + bus_.last_error();
            fprintf(stderr, "[FeetechArm] %s\n", last_error_.c_str());
            return false;
        }
        hold_goals.push_back({id, current_raw});
    }

    // Seed every goal with its measured position while torque is still off.
    // Enabling torque now holds the current pose instead of snapping to an old
    // goal retained by the servo.
    if (!bus_.sync_write_u16(feetech::reg::GOAL_POSITION, hold_goals, true)) {
        last_error_ = "configure current-position hold failed: " + bus_.last_error();
        fprintf(stderr, "[FeetechArm] %s\n", last_error_.c_str());
        return false;
    }

    for (const auto& kv : joints_) {
        int id = kv.second.id;
        const bool torque_on_ok = kv.second.gripper
            ? write_config_u8(kv.second, feetech::reg::TORQUE_ENABLE, 1)
            : bus_.enable_torque(id, true);
        if (!torque_on_ok) {
            last_error_ = "configure " + kv.first + " id=" + std::to_string(id) +
                          " torque-on failed: " + bus_.last_error();
            fprintf(stderr, "[FeetechArm] configure %s id=%d torque-on failed: %s\n",
                    kv.first.c_str(), id, bus_.last_error().c_str());
            for (const auto& rollback : joints_) {
                bus_.enable_torque(rollback.second.id, false);
            }
            return false;
        }
    }
    fprintf(stderr, "[FeetechArm] torque enabled at current positions; no startup jump\n");
    last_error_.clear();
    return true;
}

int FeetechArm::deg_to_raw(const Joint& joint, float deg) const {
    deg = std::max(joint.min_deg, std::min(joint.max_deg, deg));
    const JointCalibration* cal = nullptr;
    for (const auto& kv : joints_) {
        if (kv.second.id == joint.id) {
            cal = calibration_.get(kv.first);
            break;
        }
    }
    if (!cal) return 2048;

    // LeRobot LeKiwi uses normalized positions by default:
    // arm joints 1-5 are RANGE_M100_100, gripper is RANGE_0_100.
    // The variable is still named deg for compatibility with older commands.
    float t = (deg - joint.min_deg) / (joint.max_deg - joint.min_deg);
    int raw = (int)(cal->range_min + t * (cal->range_max - cal->range_min) + 0.5f);
    return std::max(cal->range_min, std::min(cal->range_max, raw));
}

float FeetechArm::raw_to_deg(const Joint& joint, int raw) const {
    const JointCalibration* cal = nullptr;
    for (const auto& kv : joints_) {
        if (kv.second.id == joint.id) {
            cal = calibration_.get(kv.first);
            break;
        }
    }
    if (!cal) return 0.0f;

    int span = std::max(1, cal->range_max - cal->range_min);
    float t = (raw - cal->range_min) / (float)span;
    float deg = joint.min_deg + t * (joint.max_deg - joint.min_deg);
    return std::max(joint.min_deg, std::min(joint.max_deg, deg));
}

bool FeetechArm::set_joint_deg(const std::string& name, float deg) {
    auto it = joints_.find(name);
    if (it == joints_.end()) {
        last_error_ = "unknown joint: " + name;
        return false;
    }
    return move_degrees_slow({{name, deg}}, 0);
}

bool FeetechArm::set_joint_raw(const std::string& name, int raw) {
    auto it = joints_.find(name);
    if (it == joints_.end()) {
        last_error_ = "unknown joint: " + name;
        return false;
    }
    raw = std::max(0, std::min(4095, raw));
    if (!bus_.set_goal_position(it->second.id, raw)) {
        last_error_ = "write raw joint " + name + " id=" + std::to_string(it->second.id) +
                      " failed: " + bus_.last_error();
        return false;
    }
    return true;
}

bool FeetechArm::get_joint_deg(const std::string& name, float& deg) {
    return get_joint_deg_impl(name, deg, 0, nullptr);
}

bool FeetechArm::get_gripper_deg_allow_overload(float& deg,
                                                 bool& gripper_overloaded) {
    uint8_t status_error = 0;
    const bool ok = get_joint_deg_impl("arm_gripper", deg,
                                       feetech::STATUS_ERROR_OVERLOAD,
                                       &status_error);
    gripper_overloaded = ok &&
        (status_error & feetech::STATUS_ERROR_OVERLOAD) != 0;
    return ok;
}

bool FeetechArm::get_joint_deg_impl(const std::string& name, float& deg,
                                    uint8_t allowed_error_mask,
                                    uint8_t* status_error) {
    auto it = joints_.find(name);
    if (it == joints_.end()) {
        last_error_ = "unknown joint: " + name;
        return false;
    }
    int raw = 0;
    static const int kReadAttempts = 4;
    for (int attempt = 1; attempt <= kReadAttempts; attempt++) {
        uint8_t error = 0;
        if (bus_.read_u16_allow_status(
                it->second.id, feetech::reg::PRESENT_POSITION, raw, true,
                allowed_error_mask, error)) {
            if (attempt > 1) {
                fprintf(stderr, "[FeetechArm] read joint %s id=%d recovered on attempt %d\n",
                        name.c_str(), it->second.id, attempt);
            }
            if (status_error) *status_error = error;
            deg = raw_to_deg(it->second, raw);
            return true;
        }
        if (attempt < kReadAttempts) usleep(20000);
    }
    last_error_ = "read joint " + name + " id=" + std::to_string(it->second.id) +
                  " position failed: " + bus_.last_error();
    fprintf(stderr, "[FeetechArm] %s\n", last_error_.c_str());
    return false;
}

bool FeetechArm::get_joint_degs(std::map<std::string, float>& positions) {
    return get_joint_degs_impl(positions, false, nullptr);
}

bool FeetechArm::get_joint_degs_allow_gripper_overload(
    std::map<std::string, float>& positions, bool& gripper_overloaded) {
    gripper_overloaded = false;
    return get_joint_degs_impl(positions, true, &gripper_overloaded);
}

bool FeetechArm::get_joint_degs_impl(std::map<std::string, float>& positions,
                                     bool allow_gripper_overload,
                                     bool* gripper_overloaded) {
    positions.clear();
    bool ok = true;
    for (const auto& kv : joints_) {
        float deg = 0.0f;
        if (allow_gripper_overload && kv.second.gripper) {
            uint8_t status_error = 0;
            if (get_joint_deg_impl(kv.first, deg,
                                   feetech::STATUS_ERROR_OVERLOAD,
                                   &status_error)) {
                positions[kv.first] = deg;
                if (gripper_overloaded &&
                    (status_error & feetech::STATUS_ERROR_OVERLOAD)) {
                    *gripper_overloaded = true;
                }
            } else {
                ok = false;
            }
        } else if (get_joint_deg(kv.first, deg)) {
            positions[kv.first] = deg;
        } else {
            ok = false;
        }
    }
    return ok;
}

std::vector<std::string> FeetechArm::joint_names() const {
    std::vector<std::string> names;
    names.reserve(joints_.size());
    for (const auto& kv : joints_) names.push_back(kv.first);
    return names;
}

bool FeetechArm::write_degrees(const std::map<std::string, float>& pose, int settle_ms) {
    return write_pose(pose, settle_ms);
}

bool FeetechArm::move_degrees_slow(const std::map<std::string, float>& pose, int settle_ms) {
    if (pose.empty()) {
        last_error_ = "slow move failed: empty pose";
        return false;
    }

    constexpr float kArmStepDeg = 1.25f;       // 25 deg/s at 20 Hz
    constexpr float kGripperStepDeg = 2.0f;   // gripper may move faster
    constexpr int kMaxTicks = 500;             // 25 seconds maximum

    fprintf(stderr,
            "[FeetechArm] slow move: arm<=%.1f deg/s gripper<=%.1f deg/s\n",
            kArmStepDeg * 20.0f, kGripperStepDeg * 20.0f);

    const bool moves_gripper = pose.find("arm_gripper") != pose.end();
    std::map<std::string, float> positions;
    bool gripper_overloaded = false;
    const bool initial_read_ok = moves_gripper
        ? get_joint_degs_allow_gripper_overload(positions, gripper_overloaded)
        : get_joint_degs(positions);
    if (!initial_read_ok) return false;
    const bool gripper_opening = moves_gripper &&
        pose.at("arm_gripper") > positions["arm_gripper"];
    if (gripper_overloaded && !gripper_opening) {
        last_error_ = "slow move refused: overloaded gripper may only open";
        return false;
    }
    std::map<std::string, float> commanded;
    for (const auto& target : pose) {
        auto joint = joints_.find(target.first);
        auto actual = positions.find(target.first);
        if (joint == joints_.end() || actual == positions.end()) {
            last_error_ = "slow move failed: unknown joint " + target.first;
            return false;
        }
        if (target.second < joint->second.min_deg || target.second > joint->second.max_deg) {
            last_error_ = "slow move failed: target outside joint range for " + target.first;
            return false;
        }
        commanded[target.first] = actual->second;
    }

    const double move_start_ms = monotonic_ms();
    double next_tick_deadline_ms = move_start_ms;
    int overrun_warnings = 0;
    int settled_feedback_miss_ticks = 0;
    bool goal_delivery_checked = false;
    for (int tick = 0; tick < kMaxTicks; tick++) {
        pace_slow_move(next_tick_deadline_ms, overrun_warnings);
        std::map<std::string, float> next;
        bool command_reached = true;
        for (const auto& target : pose) {
            auto joint = joints_.find(target.first);
            float error = target.second - commanded[target.first];
            float max_step = joint->second.gripper ? kGripperStepDeg : kArmStepDeg;
            if (std::abs(error) > max_step) {
                command_reached = false;
                error = std::max(-max_step, std::min(max_step, error));
            }
            commanded[target.first] += error;
            next[target.first] = commanded[target.first];
        }
        if (!write_pose(next, 0)) return false;

        gripper_overloaded = false;
        const bool feedback_ok = moves_gripper
            ? get_joint_degs_allow_gripper_overload(positions, gripper_overloaded)
            : get_joint_degs(positions);
        if (!feedback_ok) return false;
        if (gripper_overloaded && !gripper_opening) {
            last_error_ = "slow move stopped: gripper overload while closing";
            return false;
        }
        bool feedback_reached = command_reached;
        std::map<std::string, float> stalled_pose;
        for (const auto& target : pose) {
            auto joint = joints_.find(target.first);
            // Match the real arm's settled feedback accuracy. Tighter bounds
            // make the controller push continuously against normal static
            // load without improving the visible pose.
            const float tolerance = joint->second.gripper ? 12.0f : 5.0f;
            const JointCalibration* cal = calibration_.get(target.first);
            const int raw_span = cal ? cal->range_max - cal->range_min : 1;
            const float logical_span = joint->second.max_deg - joint->second.min_deg;
            if (!feetech_motion::feedback_within_tolerance(
                    deg_to_raw(joint->second, target.second),
                    deg_to_raw(joint->second, positions[target.first]),
                    tolerance, raw_span, logical_span)) {
                feedback_reached = false;
                if (!joint->second.gripper) {
                    stalled_pose[target.first] = target.second;
                }
            }
        }
        if (feedback_reached) {
            if (settle_ms > 0) usleep(settle_ms * 1000);
            fprintf(stderr, "[FeetechArm] slow move complete in %.2f s\n",
                    (monotonic_ms() - move_start_ms) / 1000.0);
            last_error_.clear();
            return true;
        }

        if (command_reached && !stalled_pose.empty()) {
            settled_feedback_miss_ticks++;
            constexpr int kGoalVerificationDelayTicks = 4;
            if (!goal_delivery_checked &&
                settled_feedback_miss_ticks >= kGoalVerificationDelayTicks) {
                if (!verify_goal_delivery(stalled_pose)) return false;
                goal_delivery_checked = true;
            }
        } else {
            settled_feedback_miss_ticks = 0;
        }
    }

    std::ostringstream error;
    error << "slow move timed out, residuals=";
    bool first = true;
    for (const auto& target : pose) {
        if (!first) error << ',';
        error << target.first << ':' << (target.second - positions[target.first]);
        first = false;
    }
    last_error_ = error.str();
    fprintf(stderr, "[FeetechArm] %s\n", last_error_.c_str());
    return false;
}

bool FeetechArm::verify_goal_delivery(const std::map<std::string, float>& pose) {
    std::vector<std::pair<int, int>> goals;
    for (const auto& target : pose) {
        auto joint = joints_.find(target.first);
        if (joint == joints_.end() || joint->second.gripper) continue;
        goals.push_back({
            joint->second.id,
            deg_to_raw(joint->second, target.second),
        });
    }
    if (goals.empty()) {
        last_error_ = "goal verification failed: no arm joints";
        return false;
    }

    FeetechGoalRegisterIo io(bus_);
    std::vector<feetech_motion::GoalRepair> repairs;
    std::string error;
    if (!feetech_motion::verify_or_repair_goal_delivery(
            io, goals, repairs, error)) {
        last_error_ = "goal verification failed: " + error;
        fprintf(stderr, "[FeetechArm] %s\n", last_error_.c_str());
        return false;
    }

    if (repairs.empty()) {
        fprintf(stderr,
                "[FeetechArm] stalled goal registers match the requested "
                "values; USB delivery confirmed\n");
    } else {
        for (const auto& repair : repairs) {
            fprintf(stderr,
                    "[FeetechArm] repaired motor id=%d stale goal "
                    "raw=%d expected=%d with acknowledged unicast write\n",
                    repair.id, repair.observed, repair.expected);
        }
    }
    last_error_.clear();
    return true;
}

bool FeetechArm::write_pose(const std::map<std::string, float>& pose, int settle_ms) {
    std::vector<std::pair<int, int>> goals;
    for (const auto& kv : pose) {
        auto it = joints_.find(kv.first);
        if (it == joints_.end()) continue;
        goals.push_back({it->second.id, deg_to_raw(it->second, kv.second)});
    }
    if (goals.empty()) {
        last_error_ = "write pose failed: no valid joints";
        return false;
    }
    bool ok = bus_.sync_write_u16(feetech::reg::GOAL_POSITION, goals, true);
    if (!ok) last_error_ = "sync write pose failed: " + bus_.last_error();
    if (settle_ms > 0) usleep(settle_ms * 1000);
    return ok;
}

bool FeetechArm::write_raw_pose(const ArmRawPose& pose, int settle_ms) {
    std::vector<std::pair<int, int>> goals;
    for (const auto& kv : pose.joints) {
        auto it = joints_.find(kv.first);
        if (it == joints_.end()) continue;
        const JointCalibration* cal = calibration_.get(kv.first);
        int raw = kv.second;
        if (cal) raw = std::max(cal->range_min, std::min(cal->range_max, raw));
        else raw = std::max(0, std::min(4095, raw));
        goals.push_back({it->second.id, raw});
    }
    if (goals.empty()) return false;
    bool ok = bus_.sync_write_u16(feetech::reg::GOAL_POSITION, goals, true);
    if (settle_ms > 0) usleep(settle_ms * 1000);
    return ok;
}

bool FeetechArm::move_raw_pose_slow(const ArmRawPose& pose, int settle_ms) {
    std::map<std::string, float> degrees;
    for (const auto& kv : pose.joints) {
        auto joint = joints_.find(kv.first);
        if (joint == joints_.end()) continue;
        degrees[kv.first] = raw_to_deg(joint->second, kv.second);
    }
    return move_degrees_slow(degrees, settle_ms);
}

bool FeetechArm::run_pose(const std::string& name, int settle_ms) {
    const ArmRawPose* pose = poses_.get(name);
    if (!pose) {
        last_error_ = "unknown arm pose: " + name;
        return false;
    }
    return move_raw_pose_slow(*pose, settle_ms);
}

bool CiParkPose::load(const std::string& path, std::string& error) {
    std::ifstream file(path);
    if (!file) {
        error = "could not read " + path;
        return false;
    }
    std::map<std::string, int> values;
    for (std::string line; std::getline(file, line);) {
        const size_t comment = line.find('#');
        if (comment != std::string::npos) line.resize(comment);
        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::istringstream key_stream(line.substr(0, eq));
        std::string key;
        key_stream >> key;
        if (key.compare(0, 10, "ci_park_id") != 0) continue;
        std::istringstream value_stream(line.substr(eq + 1));
        int value = 0;
        char extra = 0;
        if (key_stream >> extra || !(value_stream >> value) ||
            value_stream >> extra || value < 0 || value > 4095 ||
            !values.emplace(key, value).second) {
            error = "invalid CI park setting " + key;
            return false;
        }
    }
    LekiwiCalibration calibration;
    if (!calibration.load("config/lekiwi_calibration.json")) {
        error = calibration.last_error();
        return false;
    }
    for (size_t i = 0; i < target.size(); ++i) {
        const std::string key = "ci_park_id" + std::to_string(i + 1);
        const auto goal = values.find(key + "_raw");
        const auto margin = values.find(key + "_tolerance_raw");
        const JointCalibration* joint = calibration.get(kParkJointNames[i]);
        if (!joint || joint->id != static_cast<int>(i + 1) ||
            goal == values.end() || values.count(key + "_deg") ||
            goal->second < joint->range_min || goal->second > joint->range_max) {
            error = key + "_raw missing or outside calibrated axis range";
            return false;
        }
        target[i] = goal->second;
        tolerance[i] = margin == values.end() ? 220 : margin->second;
        if (tolerance[i] == 0) {
            error = key + "_tolerance_raw must be positive";
            return false;
        }
    }
    return true;
}

bool FeetechArm::move_ci_park(const CiParkPose& pose,
                             const std::function<bool()>& cancelled) {
    constexpr int trajectory_ms = 2200;
    constexpr int timeout_ms = 2500;
    constexpr int stable_samples = 3;
    std::array<int, 5> start{}, measured{};
    const auto read = [&](std::array<int, 5>& positions) {
        for (size_t i = 0; i < positions.size(); ++i) {
            const int id = static_cast<int>(i + 1);
            if (cancelled() ||
                !bus_.read_u16(id, feetech::reg::PRESENT_POSITION, positions[i], true)) {
                last_error_ = "CI park read id=" + std::to_string(id) + ": " + bus_.last_error();
                return false;
            }
        }
        return true;
    };
    if (!read(start)) return false;
    const double started_ms = monotonic_ms();
    double tick_ms = started_ms;
    int overrun_warnings = 0;
    int stable = 0;
    bool goal_sent = false;
    while (!cancelled()) {
        pace_slow_move(tick_ms, overrun_warnings);
        const double elapsed_ms = monotonic_ms() - started_ms;
        if (cancelled() || elapsed_ms >= timeout_ms) break;
        if (!goal_sent) {
            const double t = std::min(1.0, elapsed_ms / trajectory_ms);
            const double progress = t * t * (3.0 - 2.0 * t);
            std::vector<std::pair<int, int>> goals;
            for (size_t i = 0; i < start.size(); ++i) {
                const auto* joint = calibration_.get(kParkJointNames[i]);
                const int raw = std::lround(start[i] + progress * (pose.target[i] - start[i]));
                goals.emplace_back(joint->id, std::max(joint->range_min, std::min(joint->range_max, raw)));
            }
            if (!bus_.sync_write_u16(feetech::reg::GOAL_POSITION, goals, true)) {
                last_error_ = "CI park write: " + bus_.last_error();
                return false;
            }
            goal_sent = t >= 1.0;
        }
        if (!goal_sent) continue;
        if (!read(measured)) return false;
        if (monotonic_ms() - started_ms >= timeout_ms) break;
        bool in_range = true;
        for (size_t i = 0; i < measured.size(); ++i) {
            if (std::abs(measured[i] - pose.target[i]) <= pose.tolerance[i]) continue;
            printf("[ROBOT_CI] CI_PARK_OUTSIDE id=%zu goal=%d actual=%d tolerance=%d\n",
                   i + 1, pose.target[i], measured[i], pose.tolerance[i]);
            in_range = false;
        }
        stable = in_range ? stable + 1 : 0;
        if (stable == stable_samples) {
            printf("[ROBOT_CI] CI_PARK_PASS elapsed_ms=%.0f samples=%d actual=%d,%d,%d,%d,%d\n",
                   monotonic_ms() - started_ms, stable,
                   measured[0], measured[1], measured[2], measured[3], measured[4]);
            return true;
        }
    }
    last_error_ = cancelled() ? "CI park interrupted" : "CI park timeout";
    return false;
}

bool FeetechArm::grab_pos() {
    if (has_pose("home")) return run_pose("home", 1200);
    return move_degrees_slow({
        {"arm_shoulder_pan", 0.0f},
        {"arm_shoulder_lift", -31.7f},
        {"arm_elbow_flex", 27.7f},
        {"arm_wrist_flex", 80.0f},
        {"arm_wrist_roll", 0.0f},
        {"arm_gripper", 10.0f},
    }, 1200);
}

bool FeetechArm::release_pos() {
    if (has_pose("release_pos")) return run_pose("release_pos", 1200);
    return move_degrees_slow({
        {"arm_shoulder_pan", -12.0f},
        {"arm_shoulder_lift", -55.0f},
        {"arm_elbow_flex", 45.0f},
        {"arm_wrist_flex", 80.0f},
        {"arm_wrist_roll", 0.0f},
        {"arm_gripper", 60.0f},
    }, 1200);
}

bool FeetechArm::grab() {
    if (has_pose("grab_down")) {
        if (!run_pose("grab_down", 1000)) return false;
        bool ok = true;
        if (has_pose("grab_close")) ok = run_pose("grab_close", 700) && ok;
        if (has_pose("lift")) ok = run_pose("lift", 1000) && ok;
        return ok;
    }
    bool ok = true;
    ok = move_degrees_slow({
        {"arm_shoulder_pan", -12.0f},
        {"arm_shoulder_lift", -50.0f},
        {"arm_elbow_flex", 40.0f},
        {"arm_wrist_flex", 80.0f},
        {"arm_gripper", 60.0f},
    }, 1000) && ok;
    ok = move_degrees_slow({{"arm_gripper", 5.0f}}, 700) && ok;
    ok = show() && ok;
    return ok;
}

bool FeetechArm::release() {
    if (has_pose("release")) return run_pose("release", 700);
    return move_degrees_slow({{"arm_gripper", 60.0f}}, 700);
}

bool FeetechArm::show() {
    if (has_pose("lift")) return run_pose("lift", 1000);
    return move_degrees_slow({
        {"arm_shoulder_pan", 0.0f},
        {"arm_shoulder_lift", -31.7f},
        {"arm_elbow_flex", 27.7f},
        {"arm_wrist_flex", 80.0f},
        {"arm_gripper", 5.0f},
    }, 1000);
}

bool FeetechArm::stop_torque() {
    bool ok = true;
    for (const auto& kv : joints_) ok = bus_.enable_torque(kv.second.id, false) && ok;
    return ok;
}
