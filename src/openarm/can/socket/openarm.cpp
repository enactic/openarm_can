// Copyright 2025 Enactic, Inc.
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

#include <linux/can.h>
#include <linux/can/raw.h>

#include <openarm/can/socket/openarm.hpp>

#include "openarm/damiao_motor/dm_motor_constants.hpp"

namespace openarm::can::socket {

OpenArm::OpenArm(const std::string& can_interface, bool enable_fd)
    : can_interface_(can_interface), enable_fd_(enable_fd) {
    can_socket_ = std::make_unique<canbus::CANSocket>(can_interface_, enable_fd_);
    master_can_device_collection_ = std::make_unique<canbus::CANDeviceCollection>(*can_socket_);
    arm_ = std::make_unique<ArmComponent>(*can_socket_);
    gripper_ = std::make_unique<GripperComponent>(*can_socket_);
}

void OpenArm::init_arm_motors(const std::vector<damiao_motor::MotorType>& motor_types,
                              const std::vector<uint32_t>& send_can_ids,
                              const std::vector<uint32_t>& recv_can_ids,
                              const std::vector<damiao_motor::ControlMode>& control_modes) {
    if (motor_types.size() != send_can_ids.size() || motor_types.size() != recv_can_ids.size()) {
        throw std::invalid_argument(
            "Motor types, send CAN IDs, and receive CAN IDs vectors must have the same size, "
            "currently: " +
            std::to_string(motor_types.size()) + ", " + std::to_string(send_can_ids.size()) + ", " +
            std::to_string(recv_can_ids.size()));
    }
    arm_->init_motor_devices(motor_types, send_can_ids, recv_can_ids, enable_fd_, control_modes);
    register_dm_device_collection(*arm_);
}

void OpenArm::init_gripper_motor(damiao_motor::MotorType motor_type, uint32_t send_can_id,
                                 uint32_t recv_can_id, damiao_motor::ControlMode control_mode) {
    gripper_->init_motor_device(motor_type, send_can_id, recv_can_id, enable_fd_, control_mode);
    register_dm_device_collection(*gripper_);
}

void OpenArm::register_dm_device_collection(damiao_motor::DMDeviceCollection& device_collection) {
    const auto& devices = device_collection.get_device_collection().get_devices();
    // Once a motor is registered, the socket only receives the ids that have a
    // filter. A motor whose master id (RID 7) was never set replies on 0x00,
    // which no motor is registered for, so listen there too:
    // get_unmatched_frames() then reports those replies.
    if (!devices.empty() && master_can_device_collection_->get_devices().empty())
        can_socket_->add_recv_filter(0x00, CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_SFF_MASK);
    for (const auto& [id, device] : devices) {
        master_can_device_collection_->add_device(device);
    }
    sub_dm_device_collections_.push_back(&device_collection);
}

void OpenArm::enable_all() {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->enable_all();
    }
}

void OpenArm::set_zero_all() {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->set_zero_all();
    }
}

void OpenArm::refresh_all() {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->refresh_all();
    }
}

void OpenArm::refresh_one(int i) {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->refresh_one(i);
    }
}

void OpenArm::disable_all() {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->disable_all();
    }
}

void OpenArm::recv_all(int first_timeout_us) {
    // The timeout for select() of the first response is set to
    // first_timeout_us (default: 500 us). Following responses use 0
    // us as timeout.
    //
    // Tuning this value may improve the performance but should be
    // done with caution.
    int timeout_us = first_timeout_us;

    // Cap on frames handled per call. A fault can put frames in the queue faster
    // than a single cycle should spend draining it; whatever is left is simply
    // read next cycle, and BusStatus latches so nothing is lost by stopping here.
    constexpr int max_frames_per_call = 64;
    int frames = 0;

    // CAN FD
    if (enable_fd_) {
        canfd_frame response_frame;
        while (frames++ < max_frames_per_call && can_socket_->is_data_available(timeout_us) &&
               can_socket_->read_canfd_frame(response_frame)) {
            timeout_us = 0;
            // Error frames carry bus state, not motor state, and match no
            // device id. Dispatching them would silently drop them.
            if (response_frame.can_id & CAN_ERR_FLAG) {
                can_socket_->get_bus_status().record_error_frame(
                    response_frame.can_id, response_frame.data, response_frame.len);
                continue;
            }
            master_can_device_collection_->dispatch_frame_callback(response_frame);
        }
    }
    // CAN 2.0
    else {
        can_frame response_frame;
        while (frames++ < max_frames_per_call && can_socket_->is_data_available(timeout_us) &&
               can_socket_->read_can_frame(response_frame)) {
            timeout_us = 0;
            if (response_frame.can_id & CAN_ERR_FLAG) {
                can_socket_->get_bus_status().record_error_frame(
                    response_frame.can_id, response_frame.data, response_frame.can_dlc);
                continue;
            }
            master_can_device_collection_->dispatch_frame_callback(response_frame);
        }
    }
}

void OpenArm::query_param_all(int RID) {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->query_param_all(RID);
    }
}

void OpenArm::set_callback_mode_all(damiao_motor::CallbackMode callback_mode) {
    for (damiao_motor::DMDeviceCollection* device_collection : sub_dm_device_collections_) {
        device_collection->set_callback_mode_all(callback_mode);
    }
}

}  // namespace openarm::can::socket
