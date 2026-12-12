// Copyright 2026 The go2_sim_ws Authors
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

#include "go2_gazebo_hardware/go2_gazebo_system.hpp"

#include <gazebo/sensors/SensorManager.hh>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <hardware_interface/types/hardware_interface_type_values.hpp>

namespace go2_gazebo_hardware
{
namespace
{
constexpr char kImuSensorName[] = "imu_sensor";
constexpr char kFootForceSensorName[] = "foot_force";

double parseInitialValue(const hardware_interface::InterfaceInfo & interface, double fallback)
{
  if (interface.initial_value.empty()) {
    return fallback;
  }
  try {
    return std::stod(interface.initial_value);
  } catch (const std::exception & error) {
    std::ostringstream message;
    message << "Invalid initial_value '" << interface.initial_value << "' for interface '"
            << interface.name << "': " << error.what();
    throw std::runtime_error(message.str());
  }
}
}  // namespace

CallbackReturn Go2GazeboSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

bool Go2GazeboSystem::initSim(
  rclcpp::Node::SharedPtr & model_nh,
  gazebo::physics::ModelPtr parent_model,
  const hardware_interface::HardwareInfo & hardware_info,
  sdf::ElementPtr /*sdf*/)
{
  nh_ = model_nh;
  model_ = parent_model;
  if (!nh_ || !model_) {
    return false;
  }

  try {
    registerJoints(hardware_info);
    registerSensors(hardware_info);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(nh_->get_logger(), "Cannot initialize Go2 Gazebo hardware: %s", error.what());
    return false;
  }

  if (joints_.empty()) {
    RCLCPP_FATAL(nh_->get_logger(), "Go2 Gazebo hardware has no joints");
    return false;
  }
  return true;
}

void Go2GazeboSystem::registerJoints(const hardware_interface::HardwareInfo & hardware_info)
{
  joints_.resize(hardware_info.joints.size());

  for (std::size_t index = 0; index < hardware_info.joints.size(); ++index) {
    const auto & joint_info = hardware_info.joints[index];
    auto & joint = joints_[index];
    joint.name = joint_info.name;
    joint.sim_joint = model_->GetJoint(joint.name);
    if (!joint.sim_joint) {
      throw std::runtime_error("Joint '" + joint.name + "' is not part of the Gazebo model");
    }

    joint.effort_limit = joint.sim_joint->GetEffortLimit(0);
    if (!std::isfinite(joint.effort_limit) || joint.effort_limit <= 0.0) {
      throw std::runtime_error("Joint '" + joint.name + "' has no positive effort limit");
    }

    // Commands default to the current initial pose so activating the passive state
    // does not command an unrelated configuration.
    auto initial_position = std::numeric_limits<double>::quiet_NaN();
    auto initial_velocity = std::numeric_limits<double>::quiet_NaN();
    auto initial_effort = std::numeric_limits<double>::quiet_NaN();
    bool has_position_cmd = false;
    bool has_velocity_cmd = false;
    bool has_effort_cmd = false;
    bool has_kp_cmd = false;
    bool has_kd_cmd = false;

    RCLCPP_INFO(nh_->get_logger(), "Loading joint: %s", joint.name.c_str());
    for (const auto & interface : joint_info.state_interfaces) {
      if (interface.name == hardware_interface::HW_IF_POSITION) {
        initial_position = parseInitialValue(interface, 0.0);
        joint.position = initial_position;
        state_interfaces_.emplace_back(
          joint.name, hardware_interface::HW_IF_POSITION, &joint.position);
      } else if (interface.name == hardware_interface::HW_IF_VELOCITY) {
        initial_velocity = parseInitialValue(interface, 0.0);
        joint.velocity = initial_velocity;
        state_interfaces_.emplace_back(
          joint.name, hardware_interface::HW_IF_VELOCITY, &joint.velocity);
      } else if (interface.name == hardware_interface::HW_IF_EFFORT) {
        initial_effort = parseInitialValue(interface, 0.0);
        joint.effort = initial_effort;
        state_interfaces_.emplace_back(
          joint.name, hardware_interface::HW_IF_EFFORT, &joint.effort);
      } else {
        throw std::runtime_error(
                "Unsupported state interface '" + interface.name + "' for joint '" + joint.name +
                "'");
      }
    }

    for (const auto & interface : joint_info.command_interfaces) {
      if (interface.name == hardware_interface::HW_IF_POSITION) {
        has_position_cmd = true;
        joint.position_cmd = parseInitialValue(interface, initial_position);
        command_interfaces_.emplace_back(
          joint.name, hardware_interface::HW_IF_POSITION, &joint.position_cmd);
      } else if (interface.name == hardware_interface::HW_IF_VELOCITY) {
        has_velocity_cmd = true;
        joint.velocity_cmd = parseInitialValue(interface, initial_velocity);
        command_interfaces_.emplace_back(
          joint.name, hardware_interface::HW_IF_VELOCITY, &joint.velocity_cmd);
      } else if (interface.name == hardware_interface::HW_IF_EFFORT) {
        has_effort_cmd = true;
        joint.effort_cmd = parseInitialValue(interface, initial_effort);
        command_interfaces_.emplace_back(
          joint.name, hardware_interface::HW_IF_EFFORT, &joint.effort_cmd);
      } else if (interface.name == "kp") {
        has_kp_cmd = true;
        joint.kp = parseInitialValue(interface, 0.0);
        command_interfaces_.emplace_back(joint.name, "kp", &joint.kp);
      } else if (interface.name == "kd") {
        has_kd_cmd = true;
        joint.kd = parseInitialValue(interface, 0.0);
        command_interfaces_.emplace_back(joint.name, "kd", &joint.kd);
      } else {
        throw std::runtime_error(
                "Unsupported command interface '" + interface.name + "' for joint '" + joint.name +
                "'");
      }
    }

    if (!has_position_cmd || !has_velocity_cmd || !has_effort_cmd || !has_kp_cmd || !has_kd_cmd) {
      throw std::runtime_error(
              "Joint '" + joint.name +
              "' must expose position, velocity, effort, kp and kd command interfaces");
    }

    if (std::isfinite(initial_position)) {
      joint.sim_joint->SetPosition(0, initial_position, true);
    }
    if (std::isfinite(initial_velocity)) {
      joint.sim_joint->SetVelocity(0, initial_velocity);
    }
    if (std::isfinite(initial_effort)) {
      joint.sim_joint->SetForce(0, initial_effort);
    }
  }
}

void Go2GazeboSystem::registerSensors(const hardware_interface::HardwareInfo & hardware_info)
{
  bool has_imu = false;
  bool has_foot_force = false;

  static const std::map<std::string, std::size_t> imu_interface_index = {
    {"orientation.x", 0},
    {"orientation.y", 1},
    {"orientation.z", 2},
    {"orientation.w", 3},
    {"angular_velocity.x", 4},
    {"angular_velocity.y", 5},
    {"angular_velocity.z", 6},
    {"linear_acceleration.x", 7},
    {"linear_acceleration.y", 8},
    {"linear_acceleration.z", 9},
  };

  for (const auto & sensor : hardware_info.sensors) {
    if (sensor.name == kImuSensorName) {
      has_imu = true;
      for (const auto & interface : sensor.state_interfaces) {
        const auto index = imu_interface_index.find(interface.name);
        if (index == imu_interface_index.end()) {
          throw std::runtime_error("Unsupported IMU interface '" + interface.name + "'");
        }
        state_interfaces_.emplace_back(
          sensor.name, interface.name, &imu_state_[index->second]);
      }
    } else if (sensor.name == kFootForceSensorName) {
      has_foot_force = true;
      feet_.reserve(feet_.size() + sensor.state_interfaces.size());
      for (const auto & interface : sensor.state_interfaces) {
        FootData foot;
        foot.interface_name = interface.name;
        foot.sensor_name = interface.name + "_foot_contact";
        feet_.push_back(std::move(foot));
        state_interfaces_.emplace_back(
          sensor.name, interface.name, &feet_.back().force);
      }
    } else {
      throw std::runtime_error("Unsupported sensor component '" + sensor.name + "'");
    }
  }

  if (!has_imu) {
    throw std::runtime_error("Missing IMU sensor component '" + std::string(kImuSensorName) + "'");
  }

  if (has_foot_force) {
    RCLCPP_INFO(nh_->get_logger(), "Go2 hardware foot contact sensors enabled");
  }
}

void Go2GazeboSystem::updateImu()
{
  if (!imu_sensor_) {
    imu_sensor_ = std::dynamic_pointer_cast<gazebo::sensors::ImuSensor>(
      gazebo::sensors::SensorManager::Instance()->GetSensor(kImuSensorName));
    if (!imu_sensor_) {
      if (!imu_missing_reported_) {
        imu_missing_reported_ = true;
        RCLCPP_WARN(
          nh_->get_logger(), "IMU sensor '%s' is not available yet", kImuSensorName);
      }
      return;
    }
    RCLCPP_INFO(nh_->get_logger(), "Go2 hardware IMU sensor: %s", kImuSensorName);
  }

  const auto orientation = imu_sensor_->Orientation();
  const auto angular_velocity = imu_sensor_->AngularVelocity();
  const auto linear_acceleration = imu_sensor_->LinearAcceleration();
  imu_state_[0] = orientation.X();
  imu_state_[1] = orientation.Y();
  imu_state_[2] = orientation.Z();
  imu_state_[3] = orientation.W();
  imu_state_[4] = angular_velocity.X();
  imu_state_[5] = angular_velocity.Y();
  imu_state_[6] = angular_velocity.Z();
  imu_state_[7] = linear_acceleration.X();
  imu_state_[8] = linear_acceleration.Y();
  imu_state_[9] = linear_acceleration.Z();
}

std::vector<hardware_interface::StateInterface> Go2GazeboSystem::export_state_interfaces()
{
  return std::move(state_interfaces_);
}

std::vector<hardware_interface::CommandInterface> Go2GazeboSystem::export_command_interfaces()
{
  return std::move(command_interfaces_);
}

CallbackReturn Go2GazeboSystem::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  return CallbackReturn::SUCCESS;
}

CallbackReturn Go2GazeboSystem::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Drop the PD gains so a stopped controller cannot keep a stale torque command.
  for (auto & joint : joints_) {
    joint.kp = 0.0;
    joint.kd = 0.0;
    joint.effort_cmd = 0.0;
    joint.position_cmd = joint.position;
    joint.velocity_cmd = 0.0;
  }
  return CallbackReturn::SUCCESS;
}

void Go2GazeboSystem::updateFootForces()
{
  for (auto & foot : feet_) {
    if (!foot.sensor) {
      foot.sensor = std::dynamic_pointer_cast<gazebo::sensors::ContactSensor>(
        gazebo::sensors::SensorManager::Instance()->GetSensor(foot.sensor_name));
      if (!foot.sensor) {
        if (!foot.missing_reported) {
          foot.missing_reported = true;
          RCLCPP_WARN(
            nh_->get_logger(), "Foot contact sensor '%s' is not available", foot.sensor_name.c_str());
        }
        foot.force = 0.0;
        continue;
      }
    }

    const auto contacts = foot.sensor->Contacts();
    double force = 0.0;
    for (int index = 0; index < contacts.contact_size(); ++index) {
      const auto & contact = contacts.contact(index);
      if (contact.wrench_size() == 0) {
        continue;
      }
      const auto & wrench = contact.wrench(0).body_1_wrench().force();
      force += std::sqrt(wrench.x() * wrench.x() + wrench.y() * wrench.y() + wrench.z() * wrench.z());
    }
    foot.force = force;
  }
}

hardware_interface::return_type Go2GazeboSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  for (auto & joint : joints_) {
    joint.position = joint.sim_joint->Position(0);
    joint.velocity = joint.sim_joint->GetVelocity(0);
    joint.effort = joint.sim_joint->GetForce(0);
  }

  updateImu();
  updateFootForces();
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Go2GazeboSystem::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  for (auto & joint : joints_) {
    double torque = joint.effort_cmd +
      joint.kp * (joint.position_cmd - joint.position) +
      joint.kd * (joint.velocity_cmd - joint.velocity);
    if (!std::isfinite(torque)) {
      torque = 0.0;
    }
    torque = std::clamp(torque, -joint.effort_limit, joint.effort_limit);
    joint.sim_joint->SetForce(0, torque);
  }
  return hardware_interface::return_type::OK;
}
}  // namespace go2_gazebo_hardware

#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(
  go2_gazebo_hardware::Go2GazeboSystem, gazebo_ros2_control::GazeboSystemInterface)
