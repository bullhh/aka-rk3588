/* SPDX-License-Identifier: Apache-2.0 */

#include "robot_controller.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#define ENDPOINT_TOLERANCE_RAW 220U
#define CI_PARK_INTERPOLATION_MS 2200U
#define CI_PARK_TIMEOUT_MS 2500U
#define CI_PARK_STABLE_SAMPLES 3U

static const uint16_t *pose(const struct robot_controller *controller,
			    enum robot_pose_index index)
{
	return controller->config.base.poses[index];
}

static const char *state_name(enum robot_state state)
{
	switch (state) {
	case ROBOT_STATE_STARTUP_HOME: return "startup-home";
	case ROBOT_STATE_SEARCH_BALL: return "search-ball";
	case ROBOT_STATE_PICK_HOME: return "pick-home";
	case ROBOT_STATE_PICK_PRE: return "pick-pre";
	case ROBOT_STATE_PICK_GRAB: return "pick-grab";
	case ROBOT_STATE_PICK_CLOSE: return "pick-close";
	case ROBOT_STATE_PICK_VERIFY: return "pick-verify";
	case ROBOT_STATE_PICK_CLEAR: return "pick-clear";
	case ROBOT_STATE_PICK_CARRY: return "pick-carry";
	case ROBOT_STATE_SEARCH_BUCKET: return "search-bucket";
	case ROBOT_STATE_PLACE_APPROACH: return "place-approach";
	case ROBOT_STATE_PLACE_RELEASE: return "place-release";
	case ROBOT_STATE_PLACE_OPEN: return "place-open";
	case ROBOT_STATE_PLACE_RETRACT: return "place-retract";
	case ROBOT_STATE_PLACE_CARRY: return "place-carry";
	case ROBOT_STATE_PLACE_CLOSE: return "place-close";
	case ROBOT_STATE_RECOVER_OPEN: return "recover-open";
	case ROBOT_STATE_RECOVER_HOME: return "recover-home";
	case ROBOT_STATE_CI_WHEELS: return "ci-wheels";
	case ROBOT_STATE_CI_PARK: return "ci-park";
	case ROBOT_STATE_TEST_COMPLETE: return "test-complete";
	case ROBOT_STATE_FAULT: return "fault";
	default: return "unknown";
	}
}

const char *robot_controller_state_name(const struct robot_controller *controller)
{
	return state_name(controller->state);
}

static void set_state(struct robot_controller *controller, enum robot_state state)
{
	const enum robot_state previous = controller->state;

	controller->state = state;
	controller->state_started_ms = k_uptime_get();
	controller->stable_frames = 0U;
	printk("ZEPHYR_STATE from=%s to=%s\n", state_name(previous), state_name(state));
}

static void command_wheels(struct robot_controller *controller, int16_t left,
			   int16_t right, const char *label)
{
	if (controller->wheel_command_valid && controller->last_left == left &&
	    controller->last_right == right) {
		return;
	}
	if (feetech_send_diff_drive(controller->bus, left, right, label) != 0) {
		if (controller->fault_code == 0) controller->fault_code = -EIO;
		controller->motion.active = false;
		set_state(controller, ROBOT_STATE_FAULT);
		feetech_stop_wheels(controller->bus, "BUS_ERROR_STOP");
		return;
	}
	controller->last_left = left;
	controller->last_right = right;
	controller->wheel_command_valid = true;
}

static void fault(struct robot_controller *controller, const char *reason, int status)
{
	if (controller->fault_code == 0) controller->fault_code = status != 0 ? status : -EIO;
	controller->motion.active = false;
	command_wheels(controller, 0, 0, "FAULT_STOP");
	set_state(controller, ROBOT_STATE_FAULT);
	printk("ZEPHYR_ROBOT_FAULT reason=%s status=%d\n", reason, status);
}

static int begin_motion(struct robot_controller *controller, enum robot_state state,
			const uint16_t target[FEETECH_ARM_COUNT], uint32_t duration_ms);

static void begin_ci_park(struct robot_controller *controller)
{
	controller->ci_park_samples = 0U;
	(void)begin_motion(controller, ROBOT_STATE_CI_PARK,
			   controller->config.ci_park_pose, CI_PARK_INTERPOLATION_MS);
}

/* Only the controller owner touches the bus. Read position and speed together
 * for one wheel per 50 ms tick, bounding receive waits to one transaction. */
static int wheel_direction(uint8_t stage)
{
    return stage == 1U ? 1 : stage == 3U ? -1 : 0;
}

static int wheel_position_delta(uint16_t current, uint16_t previous)
{
    const unsigned delta = (current - previous) & 0x0fffU;
    return delta >= 2048U ? (int)delta - 4096 : (int)delta;
}

/* Four complete groups span three 150 ms intervals for each wheel. Stationary
 * STS feedback can alternate by one encoder step and report +/-50 steps/s.
 * Bound the whole position window, not individual deltas, to reject creeping.
 * Motion also needs encoder progress, so noisy speed alone cannot pass it. */
static bool wheel_window_matches(const struct robot_controller *controller, int direction)
{
    for (unsigned wheel = 0; wheel < 3U; ++wheel) {
        uint16_t previous = controller->wheel_positions[controller->wheel_group][wheel];
        int offset = 0, minimum = 0, maximum = 0;
        for (unsigned group = 1; group < 4U; ++group) {
            const uint16_t position =
                controller->wheel_positions[(controller->wheel_group + group) % 4U][wheel];
            const int delta = wheel_position_delta(position, previous);
            if (direction != 0 && delta * direction < 2) return false;
            offset += delta;
            minimum = MIN(minimum, offset);
            maximum = MAX(maximum, offset);
            previous = position;
        }
        if (direction == 0 && maximum - minimum > 1) return false;
    }
    return true;
}

static void wheel_stage_begin(struct robot_controller *controller, uint8_t stage,
                              int64_t now_ms)
{
    controller->wheel_stage = stage;
    controller->wheel_index = 0U;
    controller->wheel_groups = 0U;
    controller->wheel_group = 0U;
    controller->wheel_samples = 0U;
    memset(controller->wheel_velocity, 0, sizeof(controller->wheel_velocity));
    memset(controller->wheel_positions, 0, sizeof(controller->wheel_positions));
    controller->wheel_sample_matches = true;
    controller->wheel_deadline_ms = now_ms + 2000;
    static const int16_t ci_wheel_speed[] = {5, 7, 12, 15};
    const bool use_ci_profile =
        controller->config.base.version == ROBOT_RUNTIME_CONFIG_VERSION_CI_PARK;
    const unsigned int level = CLAMP(controller->config.base.motion_speed_level,
                                     1U, ARRAY_SIZE(ci_wheel_speed));
    const int16_t limit = use_ci_profile ? ci_wheel_speed[level - 1U] : 15;
    const int16_t speed = wheel_direction(stage) * limit;
    if (stage == 0U && use_ci_profile) {
        printk("ZEPHYR_CI_WHEEL_PROFILE level=%u speed=%d\n", level, limit);
    }
    controller->wheel_command_valid = false;
    command_wheels(controller, -speed, speed, "CI_WHEEL_FEEDBACK");
}

static void wheel_feedback_tick(struct robot_controller *controller, int64_t now_ms)
{
    int16_t velocity;
    uint16_t position;
    if (now_ms >= controller->wheel_deadline_ms) {
        printk("ZEPHYR_WHEEL_FEEDBACK_TIMEOUT stage=%u groups=%u samples=%u velocity=%d,%d,%d\n",
               controller->wheel_stage, controller->wheel_groups, controller->wheel_samples,
               controller->wheel_velocity[0], controller->wheel_velocity[1],
               controller->wheel_velocity[2]);
        fault(controller, "wheel-feedback-timeout", -ETIMEDOUT);
        return;
    }
    int result = feetech_read_wheel_feedback(controller->bus,
                                            controller->wheel_index, &velocity, &position);
    if (result != 0) {
        fault(controller, "wheel-feedback-read", result);
        return;
    }
    const int direction = wheel_direction(controller->wheel_stage);
    const uint8_t index = controller->wheel_index;
    controller->wheel_velocity[index] = velocity;
    controller->wheel_positions[controller->wheel_group][index] = position;
    ++controller->wheel_samples;
    controller->wheel_sample_matches &= direction == 0 ?
        (velocity >= -50 && velocity <= 50) : velocity * direction >= 20;
    if (++controller->wheel_index < 3U) return;
    controller->wheel_index = 0U;
    const bool matches = controller->wheel_sample_matches;
    controller->wheel_sample_matches = true;
    if (!matches) {
        controller->wheel_groups = 0U;
        controller->wheel_group = 0U;
        return;
    }
    controller->wheel_groups = MIN(controller->wheel_groups + 1U, 4U);
    controller->wheel_group = (controller->wheel_group + 1U) % 4U;
    if (controller->wheel_groups < 4U || !wheel_window_matches(controller, direction)) return;
    printk("ZEPHYR_WHEEL_FEEDBACK_PASS stage=%u direction=%d wheels=3 samples=4 "
           "position_verified=1\n", controller->wheel_stage, direction);
    if (controller->wheel_stage == 3U) {
        controller->ci_checks |= ROBOT_CONTROL_CHECK_WHEEL_DIRECTIONS;
    }
    if (controller->wheel_stage == 4U) {
        controller->ci_checks |= ROBOT_CONTROL_CHECK_WHEEL_STOP;
        if (controller->ci_pick_park) {
            if ((controller->ci_checks & ROBOT_CONTROL_CHECK_PARK) != 0U) {
                set_state(controller, ROBOT_STATE_TEST_COMPLETE);
            } else {
                controller->ci_checks &= ~ROBOT_CONTROL_CHECK_WHEEL_STOP;
                (void)begin_motion(controller, ROBOT_STATE_PICK_HOME,
                                   pose(controller, ROBOT_POSE_HOME), 3000U);
            }
        } else if (controller->config.base.version == ROBOT_RUNTIME_CONFIG_VERSION_CI_PARK) {
            begin_ci_park(controller);
        } else {
            set_state(controller, ROBOT_STATE_TEST_COMPLETE);
        }
        return;
    }
    wheel_stage_begin(controller, controller->wheel_stage + 1U, now_ms);
}

static int begin_motion(struct robot_controller *controller, enum robot_state state,
			const uint16_t target[FEETECH_ARM_COUNT], uint32_t duration_ms)
{
	uint8_t gripper_status = 0U;
	int result;

	command_wheels(controller, 0, 0, "ARM_MOTION_STOP");
	if (controller->state == ROBOT_STATE_FAULT) {
		return -EIO;
	}
	result = feetech_read_arm(controller->bus, controller->motion.start,
				 &gripper_status);
	if (result != 0) {
		fault(controller, "arm-start-feedback", result);
		return result;
	}
	memcpy(controller->motion.target, target, sizeof(controller->motion.target));
	controller->motion.started_ms = k_uptime_get();
	controller->motion.duration_ms = duration_ms;
	controller->motion.active = true;
	set_state(controller, state);
	printk("ZEPHYR_ARM_MOTION state=%s duration_ms=%u\n", state_name(state),
	       duration_ms);
	return 0;
}

static uint32_t smoothstep_milli(uint32_t elapsed, uint32_t duration)
{
	if (elapsed >= duration) {
		return 1000U;
	}
	const uint64_t t = (uint64_t)elapsed * 1000U / duration;
	return (uint32_t)((3U * t * t * 1000U - 2U * t * t * t) / 1000000U);
}

static int motion_tick(struct robot_controller *controller, int64_t now_ms)
{
	uint16_t goal[FEETECH_ARM_COUNT];
	uint32_t elapsed = (uint32_t)MAX(now_ms - controller->motion.started_ms, 0);
	const uint32_t amount = smoothstep_milli(elapsed,
						 controller->motion.duration_ms);

	for (size_t index = 0; index < FEETECH_ARM_COUNT; ++index) {
		const int32_t delta = (int32_t)controller->motion.target[index] -
				      controller->motion.start[index];
		goal[index] = (uint16_t)((int32_t)controller->motion.start[index] +
					 delta * (int32_t)amount / 1000);
	}
	int result = feetech_send_arm_pose(controller->bus, goal);
	if (result != 0) {
		fault(controller, "arm-command", result);
		return result;
	}
	if (amount < 1000U) {
		return 0;
	}
	controller->motion.active = false;
	return 1;
}

static uint32_t integer_sqrt(uint32_t value)
{
	uint32_t result = 0U;
	uint32_t bit = 1U << 30;

	while (bit > value) {
		bit >>= 2;
	}
	while (bit != 0U) {
		if (value >= result + bit) {
			value -= result + bit;
			result = (result >> 1) + bit;
		} else {
			result >>= 1;
		}
		bit >>= 2;
	}
	return result;
}

static void control_ball(struct robot_controller *controller)
{
	const struct perception_result_v2 *result = &controller->latest;
	if ((result->flags & PERCEPTION_TARGET_VISIBLE) == 0U) {
		const int16_t speed = (int16_t)controller->config.base.ball_search_speed;
		const int16_t turn = controller->last_ball_side < 0 ? -speed : speed;
		controller->stable_frames = 0U;
		command_wheels(controller, -turn, turn, "SEARCH_BALL");
		return;
	}
	const int32_t center_error = (int32_t)result->center_x - result->frame_width / 2;
	if (center_error < -(int32_t)controller->config.base.ball_center_tolerance) {
		controller->last_ball_side = -1;
		controller->stable_frames = 0U;
		const int16_t speed = (int16_t)controller->config.base.ball_turn_speed;
		command_wheels(controller, -speed, speed, "BALL_LEFT");
		return;
	}
	if (center_error > (int32_t)controller->config.base.ball_center_tolerance) {
		controller->last_ball_side = 1;
		controller->stable_frames = 0U;
		const int16_t speed = (int16_t)controller->config.base.ball_turn_speed;
		command_wheels(controller, speed, -speed, "BALL_RIGHT");
		return;
	}
	const uint32_t size = MAX(result->box_width, result->box_height);
	if (size + controller->config.base.ball_size_tolerance <
	    controller->config.base.ball_target_size) {
		controller->stable_frames = 0U;
		const int16_t speed = size + 30U < controller->config.base.ball_target_size ?
			(int16_t)controller->config.base.ball_far_speed :
			(int16_t)controller->config.base.ball_near_speed;
		command_wheels(controller, speed, speed, "BALL_FORWARD");
		return;
	}
	if (size > controller->config.base.ball_target_size +
	    controller->config.base.ball_size_tolerance) {
		controller->stable_frames = 0U;
		const int16_t speed = (int16_t)controller->config.base.ball_reverse_speed;
		command_wheels(controller, -speed, -speed, "BALL_REVERSE");
		return;
	}
	command_wheels(controller, 0, 0, "BALL_ALIGNED");
	if (controller->state == ROBOT_STATE_FAULT) {
		return;
	}
	if (++controller->stable_frames >= controller->config.base.ball_stable_frames) {
		if (controller->ci_pick_park) {
			set_state(controller, ROBOT_STATE_CI_WHEELS);
			wheel_stage_begin(controller, 0U, k_uptime_get());
		} else {
			(void)begin_motion(controller, ROBOT_STATE_PICK_HOME,
					   pose(controller, ROBOT_POSE_HOME), 3000U);
		}
	}
}

static void control_bucket(struct robot_controller *controller)
{
	const struct perception_result_v2 *result = &controller->latest;
	if ((result->flags & PERCEPTION_BUCKET_VISIBLE) == 0U) {
		controller->stable_frames = 0U;
		const int16_t speed = (int16_t)controller->config.base.bucket_search_speed;
		command_wheels(controller, -speed, speed, "SEARCH_BUCKET");
		return;
	}
	const int32_t center_error = (int32_t)result->bucket_center_x -
				     result->frame_width / 2;
	if (center_error < -(int32_t)controller->config.base.bucket_center_tolerance) {
		controller->stable_frames = 0U;
		const int16_t speed = (int16_t)controller->config.base.bucket_turn_speed;
		command_wheels(controller, -speed, speed, "BUCKET_LEFT");
		return;
	}
	if (center_error > (int32_t)controller->config.base.bucket_center_tolerance) {
		controller->stable_frames = 0U;
		const int16_t speed = (int16_t)controller->config.base.bucket_turn_speed;
		command_wheels(controller, speed, -speed, "BUCKET_RIGHT");
		return;
	}
	const uint32_t size = integer_sqrt((uint32_t)result->bucket_box_width *
					   result->bucket_box_height);
	if (size + controller->config.base.bucket_size_tolerance <
	    controller->config.base.bucket_target_size) {
		controller->stable_frames = 0U;
		const int16_t speed = size + 60U < controller->config.base.bucket_target_size ?
			(int16_t)controller->config.base.bucket_far_speed :
			(int16_t)controller->config.base.bucket_near_speed;
		command_wheels(controller, speed, speed, "BUCKET_FORWARD");
		return;
	}
	if (size > controller->config.base.bucket_target_size +
	    controller->config.base.bucket_size_tolerance) {
		controller->stable_frames = 0U;
		const int16_t speed = (int16_t)controller->config.base.bucket_reverse_speed;
		command_wheels(controller, -speed, -speed, "BUCKET_REVERSE");
		return;
	}
	command_wheels(controller, 0, 0, "BUCKET_ALIGNED");
	if (++controller->stable_frames >= controller->config.base.bucket_stable_frames) {
		(void)begin_motion(controller, ROBOT_STATE_PLACE_APPROACH,
				   pose(controller, ROBOT_POSE_PLACE_APPROACH), 2500U);
	}
}

static bool endpoint_ok(struct robot_controller *controller, bool check_gripper)
{
	uint16_t observed[FEETECH_ARM_COUNT];
	uint8_t gripper_status = 0U;
	int result = feetech_read_arm(controller->bus, observed, &gripper_status);

	if (result != 0) {
		fault(controller, "arm-end-feedback", result);
		return false;
	}
	const size_t count = check_gripper ? FEETECH_ARM_COUNT : FEETECH_ARM_COUNT - 1U;
	for (size_t index = 0; index < count; ++index) {
		const int32_t difference = (int32_t)observed[index] -
					   controller->motion.target[index];
		const uint32_t absolute = difference < 0 ? (uint32_t)(-difference) :
							   (uint32_t)difference;
		if (absolute > ENDPOINT_TOLERANCE_RAW) {
			printk("ZEPHYR_ARM_ENDPOINT_FAIL state=%s id=%u goal=%u actual=%u\n",
			       state_name(controller->state), (unsigned int)index + 1U,
			       controller->motion.target[index], observed[index]);
			fault(controller, "arm-endpoint", -ERANGE);
			return false;
		}
	}
	return true;
}

static void advance_motion(struct robot_controller *controller, int64_t now_ms)
{
	const enum robot_state completed = controller->state;
	const bool check_gripper =
		completed == ROBOT_STATE_STARTUP_HOME ||
		completed == ROBOT_STATE_PICK_HOME ||
		completed == ROBOT_STATE_PICK_PRE ||
		completed == ROBOT_STATE_PICK_GRAB ||
		completed == ROBOT_STATE_PLACE_OPEN ||
		completed == ROBOT_STATE_RECOVER_OPEN ||
		completed == ROBOT_STATE_RECOVER_HOME;

	if (!endpoint_ok(controller, check_gripper)) {
		return;
	}
	switch (completed) {
	case ROBOT_STATE_STARTUP_HOME:
		set_state(controller, ROBOT_STATE_SEARCH_BALL);
		break;
	case ROBOT_STATE_PICK_HOME:
		(void)begin_motion(controller, ROBOT_STATE_PICK_PRE,
				   pose(controller, ROBOT_POSE_PRE), 2500U);
		break;
	case ROBOT_STATE_PICK_PRE:
		(void)begin_motion(controller, ROBOT_STATE_PICK_GRAB,
				   pose(controller, ROBOT_POSE_GRAB), 1800U);
		break;
	case ROBOT_STATE_PICK_GRAB:
		(void)begin_motion(controller, ROBOT_STATE_PICK_CLOSE,
				   pose(controller, ROBOT_POSE_CLOSED), 1200U);
		break;
	case ROBOT_STATE_PICK_CLOSE:
		set_state(controller, ROBOT_STATE_PICK_VERIFY);
		break;
	case ROBOT_STATE_PICK_CLEAR:
		if (controller->ci_pick_park) {
			begin_ci_park(controller);
		} else {
			(void)begin_motion(controller, ROBOT_STATE_PICK_CARRY,
					   pose(controller, ROBOT_POSE_CARRY), 2500U);
		}
		break;
	case ROBOT_STATE_PICK_CARRY:
		set_state(controller, ROBOT_STATE_SEARCH_BUCKET);
		break;
	case ROBOT_STATE_PLACE_APPROACH:
		(void)begin_motion(controller, ROBOT_STATE_PLACE_RELEASE,
				   pose(controller, ROBOT_POSE_PLACE_RELEASE), 2200U);
		break;
	case ROBOT_STATE_PLACE_RELEASE:
		(void)begin_motion(controller, ROBOT_STATE_PLACE_OPEN,
				   pose(controller, ROBOT_POSE_PLACE_OPEN), 1200U);
		break;
	case ROBOT_STATE_PLACE_OPEN:
		(void)begin_motion(controller, ROBOT_STATE_PLACE_RETRACT,
				   pose(controller, ROBOT_POSE_PLACE_APPROACH), 1800U);
		break;
	case ROBOT_STATE_PLACE_RETRACT:
		(void)begin_motion(controller, ROBOT_STATE_PLACE_CARRY,
				   pose(controller, ROBOT_POSE_CARRY), 2500U);
		break;
	case ROBOT_STATE_PLACE_CARRY:
		(void)begin_motion(controller, ROBOT_STATE_PLACE_CLOSE,
				   pose(controller, ROBOT_POSE_HOME_CLOSED), 2500U);
		break;
	case ROBOT_STATE_PLACE_CLOSE:
		if (controller->robot_ci_mode) {
			/* Force a fresh stop write; do not reuse cached zero goals. */
			controller->wheel_command_valid = false;
			command_wheels(controller, 0, 0, "ROBOT_CI_COMPLETE_STOP");
			if (controller->state == ROBOT_STATE_FAULT) {
				return;
			}
            controller->ci_checks = ROBOT_CONTROL_CHECK_CYCLE |
                ROBOT_CONTROL_CHECK_ARM_ENDPOINT | ROBOT_CONTROL_CHECK_STOP_COMMAND;
            set_state(controller, ROBOT_STATE_CI_WHEELS);
            wheel_stage_begin(controller, 0U, now_ms);
		} else {
			set_state(controller, ROBOT_STATE_SEARCH_BALL);
		}
		++controller->completed_cycles;
		printk("ZEPHYR_PICK_CYCLE_PASS cycles=%llu\n", controller->completed_cycles);
		break;
	case ROBOT_STATE_RECOVER_OPEN:
		(void)begin_motion(controller, ROBOT_STATE_RECOVER_HOME,
				   pose(controller, ROBOT_POSE_HOME), 3000U);
		break;
	case ROBOT_STATE_RECOVER_HOME:
		set_state(controller, ROBOT_STATE_SEARCH_BALL);
		break;
	default:
		fault(controller, "invalid-motion-state", -EINVAL);
		break;
	}
}

static void verify_pick(struct robot_controller *controller)
{
	uint16_t positions[FEETECH_ARM_COUNT];
	uint8_t gripper_status = 0U;
	int result = feetech_read_arm(controller->bus, positions, &gripper_status);

	if (result != 0) {
		fault(controller, "pick-feedback", result);
		return;
	}
	const int32_t gripper_span = MAX((int32_t)controller->config.base.gripper_range_max -
					 (int32_t)controller->config.base.gripper_range_min, 1);
	const int32_t logical_percent = CLAMP(
		((int32_t)positions[5] - (int32_t)controller->config.base.gripper_range_min) *
		100 / gripper_span, 0, 100);
	const bool measured_holding =
		logical_percent > controller->config.base.gripper_hold_percent ||
				      (gripper_status & 0x20U) != 0U;
	const bool holding = measured_holding || controller->robot_ci_mode;
	printk("ZEPHYR_PICK_VERIFY holding=%u measured_holding=%u simulated=%u "
	       "gripper_raw=%u logical=%d status=0x%02x\n", holding,
	       measured_holding, controller->robot_ci_mode && !measured_holding,
	       positions[5], logical_percent, gripper_status);
	if (holding) {
		if (controller->ci_pick_park) {
			controller->wheel_command_valid = false;
			command_wheels(controller, 0, 0, "ROBOT_CI_PICK_STOP");
			if (controller->state == ROBOT_STATE_FAULT) {
				return;
			}
			controller->ci_checks |= ROBOT_CONTROL_CHECK_PICK_CLOSED |
				ROBOT_CONTROL_CHECK_ARM_ENDPOINT | ROBOT_CONTROL_CHECK_STOP_COMMAND;
			printk("ZEPHYR_CI_PICK_CLOSED\n");
		}
		/* Lift through the known clearance pose before folding from the floor. */
		(void)begin_motion(controller, ROBOT_STATE_PICK_CLEAR,
				   pose(controller, ROBOT_POSE_CLEAR), 1800U);
	} else {
		printk("ZEPHYR_PICK_RETRY reason=empty-gripper\n");
		(void)begin_motion(controller, ROBOT_STATE_RECOVER_OPEN,
				   pose(controller, ROBOT_POSE_GRAB), 1200U);
	}
}

int robot_controller_init(struct robot_controller *controller,
				  struct feetech_bus *bus,
				  const struct robot_runtime_config_v2 *config)
{
	memset(controller, 0, sizeof(*controller));
	controller->bus = bus;
	controller->config = *config;
	controller->state = ROBOT_STATE_STARTUP_HOME;
	controller->last_ball_side = 1;
	return begin_motion(controller, ROBOT_STATE_STARTUP_HOME,
			    pose(controller, ROBOT_POSE_HOME), 4000U);
}

bool robot_controller_prepare_config_update(struct robot_controller *controller)
{
	if (controller->motion.active ||
	    (controller->state != ROBOT_STATE_SEARCH_BALL &&
	     controller->state != ROBOT_STATE_SEARCH_BUCKET &&
	     controller->state != ROBOT_STATE_TEST_COMPLETE)) {
		return false;
	}
	command_wheels(controller, 0, 0, "CONFIG_UPDATE_STOP");
	controller->stable_frames = 0U;
	controller->have_input = false;
	return true;
}

int robot_controller_apply_config(
	struct robot_controller *controller,
	const struct robot_runtime_config_v2 *config)
{
	if (!robot_controller_prepare_config_update(controller)) {
		return -EBUSY;
	}
	controller->config = *config;
	controller->robot_ci_mode = false;
	controller->ci_pick_park = false;
	controller->completed_cycles = 0;
	controller->ci_checks = 0;
	controller->ci_park_samples = 0U;
	controller->fault_code = 0;
	controller->wheel_command_valid = false;
	controller->state = ROBOT_STATE_STARTUP_HOME;
	return begin_motion(controller, ROBOT_STATE_STARTUP_HOME,
			    pose(controller, ROBOT_POSE_HOME), 4000U);
}

void robot_controller_process_perception(
	struct robot_controller *controller,
	const struct perception_result_v2 *result, int64_t received_ms)
{
	controller->latest = *result;
	controller->last_input_ms = received_ms;
	controller->have_input = true;
	const bool pick_park_frame =
		(result->flags & PERCEPTION_ROBOT_CI_PICK_PARK) != 0U &&
		controller->config.base.version == ROBOT_RUNTIME_CONFIG_VERSION_CI_PARK;
	/* Pick/park preview frames exercise the transport with the chassis idle. */
	if (pick_park_frame && (result->flags & PERCEPTION_ROBOT_CI) == 0U) {
		return;
	}
	if ((result->flags & PERCEPTION_ROBOT_CI) != 0U) {
		if (!controller->robot_ci_mode &&
		    (controller->state == ROBOT_STATE_STARTUP_HOME ||
		     controller->state == ROBOT_STATE_SEARCH_BALL)) {
			controller->ci_pick_park = pick_park_frame;
		}
		controller->robot_ci_mode = true;
	}

	/* Perception-driven chassis decisions are deliberately made here, at
	 * message arrival time.  They must not wait for the arm interpolation
	 * timer: the producer frame rate, rather than the 50 ms arm cadence,
	 * determines how quickly the chassis reacts.
	 */
	if (controller->state == ROBOT_STATE_SEARCH_BALL) {
		control_ball(controller);
	} else if (controller->state == ROBOT_STATE_SEARCH_BUCKET) {
		control_bucket(controller);
	}
}

static void ci_park_feedback_tick(struct robot_controller *controller, int64_t now_ms)
{
	uint16_t observed[FEETECH_ARM_COUNT];
	uint8_t gripper_status = 0U;
	const int64_t read_started_ms = k_uptime_get();
	const int result = feetech_read_arm(controller->bus, observed, &gripper_status);
	if (result != 0) {
		fault(controller, "ci-park-feedback", result);
		return;
	}
	const int64_t elapsed_ms = now_ms - controller->motion.started_ms +
		(k_uptime_get() - read_started_ms);
	if (elapsed_ms >= CI_PARK_TIMEOUT_MS) {
		fault(controller, "ci-park-timeout", -ETIMEDOUT);
		return;
	}

	for (size_t axis = 0; axis < FEETECH_ARM_COUNT - 1U; ++axis) {
		const uint16_t goal = controller->motion.target[axis];
		const uint16_t tolerance = controller->config.ci_park_tolerance[axis];
		if (abs((int)observed[axis] - (int)goal) > (int)tolerance) {
			printk("ZEPHYR_CI_PARK_OUTSIDE id=%u goal=%u actual=%u tolerance=%u elapsed_ms=%lld\n",
			       (unsigned int)axis + 1U, goal, observed[axis], tolerance,
			       (long long)elapsed_ms);
			controller->ci_park_samples = 0U;
			return;
		}
	}

	if (++controller->ci_park_samples == CI_PARK_STABLE_SAMPLES) {
		printk("ZEPHYR_CI_PARK_PASS elapsed_ms=%lld samples=%u actual=%u,%u,%u,%u,%u\n",
		       (long long)elapsed_ms, controller->ci_park_samples,
		       observed[0], observed[1], observed[2], observed[3], observed[4]);
		if (controller->ci_pick_park) {
			controller->ci_checks |= ROBOT_CONTROL_CHECK_PARK;
			set_state(controller, ROBOT_STATE_CI_WHEELS);
			wheel_stage_begin(controller, 4U, k_uptime_get());
		} else {
			set_state(controller, ROBOT_STATE_TEST_COMPLETE);
		}
	}
}

void robot_controller_arm_tick(struct robot_controller *controller,
			       int64_t now_ms)
{
	if (controller->state == ROBOT_STATE_FAULT) {
		command_wheels(controller, 0, 0, "FAULT_HOLD_STOP");
		return;
	}
	if (controller->state == ROBOT_STATE_CI_PARK &&
	    now_ms - controller->motion.started_ms >= CI_PARK_TIMEOUT_MS) {
		fault(controller, "ci-park-timeout", -ETIMEDOUT);
		return;
	}
	if (controller->motion.active) {
		const int result = motion_tick(controller, now_ms);
		if (result > 0 && controller->state != ROBOT_STATE_CI_PARK) {
			advance_motion(controller, now_ms);
		}
		return;
	}
	switch (controller->state) {
	case ROBOT_STATE_CI_WHEELS:
		wheel_feedback_tick(controller, now_ms);
		break;
	case ROBOT_STATE_CI_PARK:
		ci_park_feedback_tick(controller, now_ms);
		break;
	case ROBOT_STATE_PICK_VERIFY:
		verify_pick(controller);
		break;
	case ROBOT_STATE_SEARCH_BALL:
	case ROBOT_STATE_SEARCH_BUCKET:
	case ROBOT_STATE_TEST_COMPLETE:
		break;
	default:
		fault(controller, "inactive-state-without-motion", -EINVAL);
		break;
	}
}

bool robot_controller_input_timeout(struct robot_controller *controller,
				    int64_t now_ms)
{
	if (!controller->have_input ||
	    now_ms - controller->last_input_ms < ROBOT_INPUT_TIMEOUT_MS) {
		return false;
	}

	controller->have_input = false;
	controller->stable_frames = 0U;
    command_wheels(controller, 0, 0, "PERCEPTION_INPUT_WATCHDOG");
    if (controller->robot_ci_mode && controller->state != ROBOT_STATE_TEST_COMPLETE) {
        fault(controller, "ci-input-timeout", -ETIMEDOUT);
    }
	printk("ZEPHYR_INPUT_WATCHDOG state=%s elapsed_ms=%lld timeout_ms=%u\n",
	       state_name(controller->state), now_ms - controller->last_input_ms,
	       ROBOT_INPUT_TIMEOUT_MS);
	return true;
}

void robot_controller_control_result(
	const struct robot_controller *controller, uint32_t applied_session,
	uint32_t applied_crc, const struct robot_config_message_v1 *request,
	struct robot_config_message_v1 *response)
{
	memset(response, 0, sizeof(*response));
	response->magic = ROBOT_CONFIG_MESSAGE_MAGIC;
	response->version = ROBOT_CONFIG_MESSAGE_VERSION;
	response->type = ROBOT_CONTROL_RESULT;
	response->session_id = request->session_id;
	response->config_crc32 = request->config_crc32;
	response->chunk_index = request->chunk_index;
	response->payload_size = sizeof(struct robot_control_result_v1);
	struct robot_control_result_v1 result = {
		.completed_cycles = (uint32_t)MIN(controller->completed_cycles, UINT32_MAX),
		.controller_state = controller->state,
		.error_code = controller->fault_code,
	};
	if (request->type != ROBOT_CONTROL_FINISH || request->payload_size != 0U ||
	    request->magic != ROBOT_CONFIG_MESSAGE_MAGIC ||
	    request->version != ROBOT_CONFIG_MESSAGE_VERSION) {
		response->status = ROBOT_CONFIG_STATUS_INVALID_MESSAGE;
	} else if (applied_session == 0U || request->session_id != applied_session ||
		   request->config_crc32 != applied_crc) {
		response->status = ROBOT_CONFIG_STATUS_WRONG_SESSION;
	} else if (controller->state == ROBOT_STATE_FAULT || controller->fault_code != 0) {
		response->status = ROBOT_CONTROL_STATUS_FAILED;
	} else if (controller->robot_ci_mode && controller->state == ROBOT_STATE_TEST_COMPLETE &&
		   !controller->motion.active &&
		   (controller->ci_pick_park ?
		    (controller->completed_cycles == 0 &&
		     controller->ci_checks == ROBOT_CONTROL_CHECKS_PICK_PARK) :
		    (controller->completed_cycles > 0 &&
		     controller->ci_checks == ROBOT_CONTROL_CHECKS_REQUIRED)) &&
		   controller->wheel_command_valid && controller->last_left == 0 &&
		   controller->last_right == 0) {
		response->status = ROBOT_CONFIG_STATUS_OK;
		result.checks = controller->ci_checks;
	} else {
		response->status = ROBOT_CONTROL_STATUS_PENDING;
	}
	memcpy(response->payload, &result, sizeof(result));
}
