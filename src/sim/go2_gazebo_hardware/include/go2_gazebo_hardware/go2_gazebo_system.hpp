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

#ifndef GO2_GAZEBO_HARDWARE__GO2_GAZEBO_SYSTEM_HPP_
#define GO2_GAZEBO_HARDWARE__GO2_GAZEBO_SYSTEM_HPP_

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <gazebo/physics/Joint.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/sensors/ContactSensor.hh>
#include <gazebo/sensors/ImuSensor.hh>
#include <gazebo_ros2_control/gazebo_system_interface.hpp>
#include <rclcpp/rclcpp.hpp>

namespace go2_gazebo_hardware
{
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

/// Gazebo Classic system interface exposing the joint and sensor contract used by
/// rl_quadruped_controller: position/velocity/effort/kp/kd commands, joint states,
/// one IMU and four scalar foot contact forces.
class Go2GazeboSystem : public gazebo_ros2_control::GazeboSystemInterface
{
public:
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;

  bool initSim(
    rclcpp::Node::SharedPtr & model_nh,
    gazebo::physics::ModelPtr parent_model,
    const hardware_interface::HardwareInfo & hardware_info,
    sdf::ElementPtr sdf) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  struct JointData
  {
    std::string name;
    gazebo::physics::JointPtr sim_joint;
    double position{0.0};
    double velocity{0.0};
    double effort{0.0};
    double position_cmd{0.0};
    double velocity_cmd{0.0};
    double effort_cmd{0.0};
    double kp{0.0};
    double kd{0.0};
    double effort_limit{0.0};
  };

  struct FootData
  {
    std::string interface_name;
    std::string sensor_name;
    gazebo::sensors::ContactSensorPtr sensor;
    double force{0.0};
    bool missing_reported{false};
  };

  void registerJoints(const hardware_interface::HardwareInfo & hardware_info);
  void registerSensors(const hardware_interface::HardwareInfo & hardware_info);
  void updateImu();
  void updateFootForces();

  rclcpp::Node::SharedPtr nh_;
  gazebo::physics::ModelPtr model_;
  std::vector<JointData> joints_;
  std::vector<FootData> feet_;
  std::vector<hardware_interface::StateInterface> state_interfaces_;
  std::vector<hardware_interface::CommandInterface> command_interfaces_;

  gazebo::sensors::ImuSensorPtr imu_sensor_;
  bool imu_missing_reported_{false};
  std::array<double, 10> imu_state_{0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
};
}  // namespace go2_gazebo_hardware

#endif  // GO2_GAZEBO_HARDWARE__GO2_GAZEBO_SYSTEM_HPP_
