/* SPDX-License-Identifier: Apache-2.0 */

#ifndef ROBOT_CONTROLLER_H_
#define ROBOT_CONTROLLER_H_

#include "feetech_bus.h"
#include "perception_result_v2.h"
#include "robot_runtime_config_v1.h"

#include <stdbool.h>
#include <stdint.h>

#define ROBOT_INPUT_TIMEOUT_MS 350U

enum robot_state {
	ROBOT_STATE_STARTUP_HOME,
	ROBOT_STATE_SEARCH_BALL,
	ROBOT_STATE_PICK_HOME,
	ROBOT_STATE_PICK_PRE,
	ROBOT_STATE_PICK_GRAB,
	ROBOT_STATE_PICK_CLOSE,
	ROBOT_STATE_PICK_VERIFY,
	ROBOT_STATE_PICK_CLEAR,
	ROBOT_STATE_PICK_CARRY,
	ROBOT_STATE_SEARCH_BUCKET,
	ROBOT_STATE_PLACE_APPROACH,
	ROBOT_STATE_PLACE_RELEASE,
	ROBOT_STATE_PLACE_OPEN,
	ROBOT_STATE_PLACE_RETRACT,
	ROBOT_STATE_PLACE_CARRY,
	ROBOT_STATE_PLACE_CLOSE,
	ROBOT_STATE_RECOVER_OPEN,
	ROBOT_STATE_RECOVER_HOME,
	ROBOT_STATE_CI_WHEELS,
	ROBOT_STATE_TEST_COMPLETE,
	ROBOT_STATE_FAULT,
	ROBOT_STATE_CI_PARK,
};

struct arm_motion {
	uint16_t start[FEETECH_ARM_COUNT];
	uint16_t target[FEETECH_ARM_COUNT];
	int64_t started_ms;
	uint32_t duration_ms;
	bool active;
};

struct robot_controller {
	struct feetech_bus *bus;
	struct robot_runtime_config_v2 config;
	struct perception_result_v2 latest;
	struct arm_motion motion;
	enum robot_state state;
	int64_t last_input_ms;
	int64_t state_started_ms;
	uint64_t completed_cycles;
    uint32_t ci_checks;
    int64_t wheel_deadline_ms;
    uint8_t ci_park_samples;
    uint8_t wheel_stage;
    uint8_t wheel_index;
    uint8_t wheel_groups;
    uint8_t wheel_group;
    uint16_t wheel_samples;
    int16_t wheel_velocity[3];
    uint16_t wheel_positions[4][3];
    bool wheel_sample_matches;
	uint32_t stable_frames;
	int32_t fault_code;
	int16_t last_left;
	int16_t last_right;
	int8_t last_ball_side;
	bool have_input;
	bool wheel_command_valid;
	bool robot_ci_mode;
	bool ci_pick_park;
};

int robot_controller_init(struct robot_controller *controller,
				  struct feetech_bus *bus,
				  const struct robot_runtime_config_v2 *config);
void robot_controller_process_perception(
	struct robot_controller *controller,
	const struct perception_result_v2 *result, int64_t received_ms);
void robot_controller_arm_tick(struct robot_controller *controller,
			       int64_t now_ms);
bool robot_controller_input_timeout(struct robot_controller *controller,
				    int64_t now_ms);
const char *robot_controller_state_name(const struct robot_controller *controller);
bool robot_controller_prepare_config_update(struct robot_controller *controller);
int robot_controller_apply_config(
	struct robot_controller *controller,
	const struct robot_runtime_config_v2 *config);

/* Caller holds controller_lock; send the returned snapshot after unlocking. */
void robot_controller_control_result(
	const struct robot_controller *controller, uint32_t applied_session,
	uint32_t applied_crc, const struct robot_config_message_v1 *request,
	struct robot_config_message_v1 *response);

#endif /* ROBOT_CONTROLLER_H_ */
