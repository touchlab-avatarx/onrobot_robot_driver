// Copyright (c) 2025 Touchlab Limited. All Rights Reserved
// Unauthorized copying or modifications of this file, via any medium is strictly prohibited.

#ifndef ONROBOT_ROBOT_DRIVER__HARDWARE_INTERFACE_HPP_
#define ONROBOT_ROBOT_DRIVER__HARDWARE_INTERFACE_HPP_

#include <memory>
#include <utility>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_component_interface_params.hpp>

#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"

#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp/node.hpp"

#include "onrobot_api/onrobot_api.hpp"

namespace onrobot
{

class Onrobot2FG7PositionHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(Onrobot2FG7PositionHardwareInterface)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) final;

  // Interfaces are exported with fixed names (independent of the URDF) and bound to the
  // hw_* vectors below; read()/write() copy between the vectors and the interface handles.
  std::vector<hardware_interface::StateInterface::ConstSharedPtr>
  on_export_state_interfaces() final;
  std::vector<hardware_interface::CommandInterface::SharedPtr>
  on_export_command_interfaces() final;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) final;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) final;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) final;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) final;

protected:
  void publish_states();
  void fetch_commands();

  std::vector<std::pair<hardware_interface::StateInterface::SharedPtr, const double *>>
  state_bindings_;
  std::vector<std::pair<hardware_interface::CommandInterface::SharedPtr, double *>>
  command_bindings_;

  std::unique_ptr<Robot2FG7> api_;

  std::vector<double> joints_offset_;

  // exposed to hw_interface
  std::vector<double> hw_commands_;
  std::vector<double> hw_states_position_;
  std::vector<double> hw_states_velocity_;
  std::vector<double> hw_states_command_;
  std::vector<double> hw_states_force_;
  double position_min_;
  double position_max_;

  // filter parameters
  double alpha_;
  double beta_;
  double force_;
  bool use_commanded;
  std::shared_ptr<rclcpp::ParameterEventHandler> param_subscriber_;

  // callback handles for dynamic configuration
  std::shared_ptr<rclcpp::ParameterCallbackHandle> cb_handle_pos;
  std::shared_ptr<rclcpp::ParameterCallbackHandle> cb_handle_vel;
  std::shared_ptr<rclcpp::ParameterCallbackHandle> cb_handle_force;
  rclcpp::Node::SharedPtr node_;
};

}   // namespace onrobot

#endif   // ONROBOT_ROBOT_DRIVER__HARDWARE_INTERFACE_HPP_
