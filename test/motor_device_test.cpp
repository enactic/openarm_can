// Copyright 2026 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cmath>
#include <cstdio>
#include <openarm/damiao_motor/dm_motor.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <openarm/damiao_motor/dm_motor_device.hpp>
#include <vector>

using namespace openarm::damiao_motor;

namespace {
int n_failures = 0;

void check(bool condition, const char* message) {
    if (!condition) {
        std::printf("FAILED: %s\n", message);
        n_failures++;
    }
}

using Data = std::vector<uint8_t>;

// Enabled, 0.5 rad, no velocity, no torque, 25 degrees.
const Data STATE_REPLY = {0x18, 0x85, 0x1E, 0x80, 0x08, 0x00, 25, 25};
// Disabled, at the lowest position that can be reported.
const Data LOWEST_STATE_REPLY = {0x08, 0x00, 0x00, 0x80, 0x08, 0x00, 25, 25};
// Disabled, at the position whose raw value is the write command's byte.
const Data AMBIGUOUS_STATE_REPLY = {0x08, 0x00, 0x55, 0x80, 0x08, 0x00, 25, 25};
const Data READ_REPLY = {0x08, 0x00, 0x33, 0x0A, 0x01, 0x00, 0x00, 0x00};
const Data WRITE_REPLY = {0x08, 0x00, 0x55, 0x0A, 0x04, 0x00, 0x00, 0x00};
// Captured from a DM4310 that isn't enabled (GH-187).
const Data CAPTURED_STATE_REPLY = {0x08, 0x7F, 0xE8, 0x7F, 0xF7, 0xFF, 0x20, 0x1E};
// A motor answers a save with 4 bytes (test/cli/damiao_behavior.md).
const Data SAVE_REPLY = {0x08, 0x00, 0xAA, 0x01};
// The simulator answers it with 8.
const Data LONG_SAVE_REPLY = {0x08, 0x00, 0xAA, 0x01, 0x00, 0x00, 0x00, 0x00};

void receive(DMCANDevice& device, const Data& data, bool use_fd) {
    if (use_fd) {
        device.callback(device.create_canfd_frame(0x18, data));
    } else {
        device.callback(device.create_can_frame(0x18, data));
    }
}

void test_param_reply_keeps_state(const Data& reply, bool use_fd) {
    Motor motor(MotorType::DM4310, 0x08, 0x18);
    DMCANDevice device(motor, CAN_SFF_MASK, use_fd);
    receive(device, STATE_REPLY, use_fd);
    receive(device, reply, use_fd);
    check(std::abs(motor.get_position() - 0.5) < 0.001, "the position is kept");
    check(motor.is_enabled(), "the enable state is kept");
    check(motor.get_state_tmos() == 25, "the temperature is kept");
    check(device.get_link_stats().responses == 2, "the reply is counted as a response");
    check(device.get_link_stats().malformed_frames == 0, "the reply isn't malformed");
}

void test_state_reply_is_used(const Data& reply, double position, bool use_fd,
                              int temperature = 25) {
    Motor motor(MotorType::DM4310, 0x08, 0x18);
    DMCANDevice device(motor, CAN_SFF_MASK, use_fd);
    receive(device, reply, use_fd);
    check(std::abs(motor.get_position() - position) < 0.001, "the position is updated");
    check(motor.get_state_tmos() == temperature, "the temperature is updated");
}

void test_param_mode(bool use_fd) {
    Motor motor(MotorType::DM4310, 0x08, 0x18);
    DMCANDevice device(motor, CAN_SFF_MASK, use_fd);
    device.set_callback_mode(CallbackMode::PARAM);
    receive(device, WRITE_REPLY, use_fd);
    check(motor.get_param(static_cast<int>(RID::CTRL_MODE)) == 4, "the parameter is stored");
}
}  // namespace

int main() {
    for (bool use_fd : {false, true}) {
        for (const auto& reply : {READ_REPLY, WRITE_REPLY, SAVE_REPLY, LONG_SAVE_REPLY}) {
            test_param_reply_keeps_state(reply, use_fd);
        }
        test_state_reply_is_used(STATE_REPLY, 0.5, use_fd);
        test_state_reply_is_used(LOWEST_STATE_REPLY, -12.5, use_fd);
        test_state_reply_is_used(AMBIGUOUS_STATE_REPLY, -12.468, use_fd);
        test_state_reply_is_used(CAPTURED_STATE_REPLY, -0.009, use_fd, 0x20);
        test_param_mode(use_fd);
    }
    if (n_failures == 0) std::printf("All tests passed\n");
    return n_failures == 0 ? 0 : 1;
}
