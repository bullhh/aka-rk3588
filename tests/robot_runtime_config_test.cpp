#include "protocol/robot_runtime_config_v1.h"
#include "robot/lekiwi_runtime_config.hpp"
#include "robot/ivc_reply_policy.hpp"
#include "robot_config_receiver.h"

#include <cassert>
#include <cstring>
#include <fstream>
#include <iostream>
#include <unistd.h>
#include <string>

namespace {

robot_config_message_v1 make_message(uint8_t type, uint32_t session,
                                     uint16_t chunks, uint32_t crc,
                                     uint16_t size = sizeof(robot_runtime_config_v1)) {
    robot_config_message_v1 message{};
    message.magic = ROBOT_CONFIG_MESSAGE_MAGIC;
    message.version = ROBOT_CONFIG_MESSAGE_VERSION;
    message.type = type;
    message.session_id = session;
    message.chunk_count = chunks;
    message.config_size = size;
    message.config_crc32 = crc;
    return message;
}

void expect_response(const robot_config_message_v1& response, uint8_t type,
                     uint16_t next) {
    assert(response.type == type);
    assert(response.status == ROBOT_CONFIG_STATUS_OK);
    assert(response.chunk_count == next);
}

} // namespace

int main() {
    robot_runtime_config_v1 config{};
    std::string error;
    const std::string root = AKA_TEST_SOURCE_DIR;
    assert(build_lekiwi_runtime_config(
        root + "/config/lekiwi_calibration.json",
        root + "/config/lekiwi_pick_config.txt", config, error));
    assert(config.magic == ROBOT_RUNTIME_CONFIG_MAGIC);
    assert(config.version == ROBOT_RUNTIME_CONFIG_VERSION);
    assert(config.size == sizeof(config));
    assert(config.motion_speed_level == 4U);
    assert(config.ball_target_size == 155U);
    assert(config.bucket_target_size == 380U);
    const uint16_t expected_poses[ROBOT_POSE_COUNT][ROBOT_JOINT_COUNT] = {
        {2197U, 1699U, 2250U, 3042U, 2048U, 2289U},
        {2197U, 1699U, 2250U, 3042U, 2048U, 1404U},
        {1937U, 2112U, 1891U, 3042U, 2048U, 2289U},
        {1937U, 2628U, 2183U, 2537U, 2048U, 2289U},
        {1937U, 2628U, 2183U, 2537U, 2048U, 1404U},
        {1937U, 2112U, 1891U, 3042U, 2048U, 1404U},
        {2048U, 1871U, 1489U, 2686U, 2052U, 1404U},
        {2009U, 2054U, 1408U, 3042U, 2048U, 1404U},
        {2009U, 2369U, 1691U, 2916U, 2048U, 1404U},
        {2009U, 2369U, 1691U, 2916U, 2048U, 2289U},
    };
    assert(std::memcmp(config.poses, expected_poses,
                       sizeof(expected_poses)) == 0);

    const uint32_t crc = robot_config_crc32(&config, sizeof(config));
    const uint16_t chunks = static_cast<uint16_t>(
        (sizeof(config) + ROBOT_CONFIG_CHUNK_PAYLOAD_SIZE - 1U) /
        ROBOT_CONFIG_CHUNK_PAYLOAD_SIZE);
    const uint32_t session = 0x12345678U;
    auto request = make_message(ROBOT_CONFIG_CHUNK, session, chunks, crc);
    request.chunk_index = 2;
    auto reply = make_message(ROBOT_CONFIG_ACK, session, 3, crc);
    reply.chunk_index = 2;
    assert(config_reply_policy(reply, sizeof(reply), request, ROBOT_CONFIG_ACK, 3) == IvcReply::Accept);
    assert(config_reply_policy(reply, sizeof(reply), request, ROBOT_CONFIG_APPLIED, 3) == IvcReply::Ignore);
    reply.chunk_count = 1;
    assert(config_reply_policy(reply, sizeof(reply), request, ROBOT_CONFIG_ACK, 3) == IvcReply::Ignore);
    reply.session_id--;
    assert(config_reply_policy(reply, sizeof(reply), request, ROBOT_CONFIG_ACK, 3) == IvcReply::Ignore);
    reply.session_id = session;
    reply.type = ROBOT_CONFIG_REJECTED;
    assert(config_reply_policy(reply, sizeof(reply), request, ROBOT_CONFIG_ACK, 3) == IvcReply::Reject);
    assert(config_reply_policy(reply, 1, request, ROBOT_CONFIG_ACK, 3) == IvcReply::Reject);
    robot_config_receiver receiver{};
    robot_config_receiver_init(&receiver);
    robot_runtime_config_v2 applied_config{};
    robot_config_message_v1 response{};
    bool applied = false;

    robot_config_message_v1 begin = make_message(
        ROBOT_CONFIG_BEGIN, session, chunks, crc);
    robot_config_receiver_handle(&receiver, &begin, &response,
                                 &applied_config, &applied);
    expect_response(response, ROBOT_CONFIG_ACK, 0U);
    assert(!applied);

    const auto* bytes = reinterpret_cast<const uint8_t*>(&config);
    for (uint16_t chunk = 0; chunk < chunks; ++chunk) {
        robot_config_message_v1 message = make_message(
            ROBOT_CONFIG_CHUNK, session, chunks, crc);
        message.chunk_index = chunk;
        const size_t offset = static_cast<size_t>(chunk) *
                              ROBOT_CONFIG_CHUNK_PAYLOAD_SIZE;
        message.payload_size = static_cast<uint16_t>(std::min(
            sizeof(config) - offset,
            static_cast<size_t>(ROBOT_CONFIG_CHUNK_PAYLOAD_SIZE)));
        std::memcpy(message.payload, bytes + offset, message.payload_size);
        robot_config_receiver_handle(&receiver, &message, &response,
                                     &applied_config, &applied);
        expect_response(response, ROBOT_CONFIG_ACK,
                        static_cast<uint16_t>(chunk + 1U));
        assert(!applied);

        robot_config_receiver_handle(&receiver, &message, &response,
                                     &applied_config, &applied);
        expect_response(response, ROBOT_CONFIG_ACK,
                        static_cast<uint16_t>(chunk + 1U));
        assert(!applied);
    }

    robot_config_message_v1 commit = make_message(
        ROBOT_CONFIG_COMMIT, session, chunks, crc);
    commit.chunk_index = chunks;
    robot_config_receiver_handle(&receiver, &commit, &response,
                                 &applied_config, &applied);
    expect_response(response, ROBOT_CONFIG_APPLIED, chunks);
    assert(applied);
    assert(std::memcmp(&config, &applied_config.base, sizeof(config)) == 0);
    assert(receiver.receiving);
    assert(receiver.applied_session_id == 0U);

    // A controller-side rejection must leave COMMIT retryable rather than
    // caching a false APPLIED response.
    applied = false;
    robot_config_receiver_handle(&receiver, &commit, &response,
                                 &applied_config, &applied);
    expect_response(response, ROBOT_CONFIG_APPLIED, chunks);
    assert(applied);
    assert(receiver.receiving);

    robot_config_receiver_mark_applied(&receiver);
    assert(!receiver.receiving);
    assert(receiver.applied_session_id == session);
    assert(receiver.applied_crc32 == crc);

    applied = false;
    robot_config_receiver_handle(&receiver, &commit, &response,
                                 &applied_config, &applied);
    expect_response(response, ROBOT_CONFIG_APPLIED, chunks);
    assert(!applied);

    robot_runtime_config_v2 ci_config{};
    const auto calibration = root + "/config/lekiwi_calibration.json";
    const auto pick_config = root + "/config/lekiwi_pick_config.txt";
    assert(!build_lekiwi_ci_park_config(calibration, pick_config, ci_config, error));
    assert(error.find("ci_park_id1") != std::string::npos);

    char temp_path[] = "/tmp/aka-ci-park-config-XXXXXX";
    const int temp_fd = mkstemp(temp_path);
    assert(temp_fd >= 0);
    close(temp_fd);
    {
        std::ofstream temp_config(temp_path);
        temp_config << std::ifstream(pick_config).rdbuf() << '\n'
                    << "ci_park_id1_deg=0\nci_park_id2_raw=1699\nci_park_id3_deg=27.69\n"
                    << "ci_park_id4_deg=80\nci_park_id5_deg=0\nci_park_id2_tolerance_raw=280\n";
    }
    assert(build_lekiwi_ci_park_config(calibration, temp_path, ci_config, error));
    unlink(temp_path);
    assert(ci_config.base.version == ROBOT_RUNTIME_CONFIG_VERSION_CI_PARK);
    assert(ci_config.base.size == sizeof(ci_config));
    assert(std::memcmp(ci_config.base.poses, expected_poses, sizeof(expected_poses)) == 0);
    assert(std::memcmp(ci_config.ci_park_pose, expected_poses[ROBOT_POSE_HOME_CLOSED],
                       sizeof(ci_config.ci_park_pose)) == 0);
    assert(ci_config.ci_park_tolerance[0] == 220U);
    assert(ci_config.ci_park_tolerance[1] == 280U);

    const auto* ci_bytes = reinterpret_cast<const uint8_t*>(&ci_config);
    const uint32_t ci_crc = robot_config_crc32(ci_bytes, sizeof(ci_config));
    const uint16_t ci_chunks = (sizeof(ci_config) + ROBOT_CONFIG_CHUNK_PAYLOAD_SIZE - 1U) /
                               ROBOT_CONFIG_CHUNK_PAYLOAD_SIZE;
    auto ci_message = make_message(ROBOT_CONFIG_BEGIN, session + 1U, ci_chunks,
                                   ci_crc, sizeof(ci_config));
    robot_config_receiver_handle(&receiver, &ci_message, &response, &applied_config, &applied);
    expect_response(response, ROBOT_CONFIG_ACK, 0U);
    for (uint16_t chunk = 0; chunk < ci_chunks; ++chunk) {
        const size_t offset = chunk * ROBOT_CONFIG_CHUNK_PAYLOAD_SIZE;
        ci_message.type = ROBOT_CONFIG_CHUNK;
        ci_message.chunk_index = chunk;
        ci_message.payload_size = std::min(sizeof(ci_config) - offset,
                                           static_cast<size_t>(ROBOT_CONFIG_CHUNK_PAYLOAD_SIZE));
        std::memcpy(ci_message.payload, ci_bytes + offset, ci_message.payload_size);
        robot_config_receiver_handle(&receiver, &ci_message, &response, &applied_config, &applied);
        expect_response(response, ROBOT_CONFIG_ACK, chunk + 1U);
    }
    ci_message.type = ROBOT_CONFIG_COMMIT;
    ci_message.chunk_index = ci_chunks;
    ci_message.payload_size = 0U;
    robot_config_receiver_handle(&receiver, &ci_message, &response, &applied_config, &applied);
    expect_response(response, ROBOT_CONFIG_APPLIED, ci_chunks);
    assert(applied);
    assert(std::memcmp(&ci_config, &applied_config, sizeof(ci_config)) == 0);

    std::cout << "robot runtime config PASS chunks=" << chunks
              << " crc=0x" << std::hex << crc << std::dec << '\n';
    return 0;
}
