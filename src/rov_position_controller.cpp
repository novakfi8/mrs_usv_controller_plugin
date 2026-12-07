/* includes //{ */

#include <rclcpp/rclcpp.hpp>

#include <mrs_uav_managers/controller.h>

#include <mrs_lib/dynparam_mgr.h>
#include <mrs_lib/param_loader.h>
#include <mrs_lib/mutex.h>
#include <mrs_lib/attitude_converter.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

//}

namespace mrs_usv_controller_plugin
{

namespace rov_position_controller
{

/* DrsParams_t //{ */

struct DrsParams_t
{
  bool debug;
};

//}

/* //{ class RovPositionController */

/**
 * Position passthrough for an ROV: hands the tracker's 3D position and heading
 * to the HW API as a position command, leaving the position control to the
 * autopilot (e.g. ArduSub GUIDED through mrs_uuv_ardusub_api).
 *
 * Unlike the PositionController, which serves surface vessels and passes x and
 * y only, it passes z (depth) and the heading. Where the tracker does not
 * command the vertical position or the heading, it holds the current one, so
 * an unset field never drives the vehicle to z = 0 or heading 0.
 */
class RovPositionController : public mrs_uav_managers::Controller {

public:
  bool initialize(const rclcpp::Node::SharedPtr &node, std::shared_ptr<mrs_uav_managers::control_manager::CommonHandlers_t> common_handlers,
                  std::shared_ptr<mrs_uav_managers::control_manager::PrivateHandlers_t> private_handlers);

  bool activate(const ControlOutput &last_control_output);

  void deactivate(void);

  void destroy(void);

  void updateInactive(const mrs_msgs::msg::UavState &uav_state, const std::optional<mrs_msgs::msg::TrackerCommand> &tracker_command);

  ControlOutput updateActive(const mrs_msgs::msg::UavState &uav_state, const mrs_msgs::msg::TrackerCommand &tracker_command);

  const mrs_msgs::msg::ControllerStatus getStatus();

  void switchOdometrySource(const mrs_msgs::msg::UavState &new_uav_state);

  void resetDisturbanceEstimators(void);

  const std::shared_ptr<mrs_msgs::srv::DynamicsConstraintsSrv::Response>
  setConstraints(const std::shared_ptr<mrs_msgs::srv::DynamicsConstraintsSrv::Request> &constraints);

private:
  rclcpp::Node::SharedPtr  node_;
  rclcpp::Clock::SharedPtr clock_;

  bool is_initialized_ = false;
  bool is_active_      = false;

  std::shared_ptr<mrs_uav_managers::control_manager::CommonHandlers_t>  common_handlers_;
  std::shared_ptr<mrs_uav_managers::control_manager::PrivateHandlers_t> private_handlers_;

  // | ------------------------ uav state ----------------------- |

  mrs_msgs::msg::UavState uav_state_;
  std::mutex              mutex_uav_state_;

  // | --------------- dynamic reconfigure server --------------- |

  std::shared_ptr<mrs_lib::DynparamMgr> dynparam_mgr_;
  std::mutex                            mutex_dynparam_mgr_;
  DrsParams_t                           drs_params_;

  // | ----------------------- constraints ---------------------- |

  mrs_msgs::msg::DynamicsConstraints constraints_;
  std::mutex                         mutex_constraints_;

  // | ------------------------- output ------------------------- |

  ControlOutput last_control_output_;
};

//}

// --------------------------------------------------------------
// |                   controller's interface                   |
// --------------------------------------------------------------

/* //{ initialize() */

bool RovPositionController::initialize(const rclcpp::Node::SharedPtr &node,
                                       std::shared_ptr<mrs_uav_managers::control_manager::CommonHandlers_t>  common_handlers,
                                       std::shared_ptr<mrs_uav_managers::control_manager::PrivateHandlers_t> private_handlers) {

  node_  = node;
  clock_ = node_->get_clock();

  common_handlers_  = common_handlers;
  private_handlers_ = private_handlers;

  // | ------------------- loading parameters ------------------- |

  private_handlers->param_loader->addYamlFile(ament_index_cpp::get_package_share_directory("mrs_usv_controller_plugin") +
                                              "/config/rov_position_controller.yaml");

  dynparam_mgr_ = std::make_shared<mrs_lib::DynparamMgr>(node_, mutex_dynparam_mgr_);
  dynparam_mgr_->get_param_provider().copyYamls(private_handlers->param_loader->getParamProvider());

  dynparam_mgr_->register_param("debug", &drs_params_.debug);

  if (!private_handlers->param_loader->loadedSuccessfully() || !dynparam_mgr_->loaded_successfully()) {
    RCLCPP_ERROR(node_->get_logger(), "could not load all parameters!");
    return false;
  }

  // | ----------------------- finish init ---------------------- |

  RCLCPP_INFO(node_->get_logger(), "initialized");

  is_initialized_ = true;

  return true;
}

//}

/* //{ activate() */

bool RovPositionController::activate([[maybe_unused]] const ControlOutput &last_control_output) {

  if (!common_handlers_->control_output_modalities.position) {
    RCLCPP_ERROR(node_->get_logger(), "cannot activate, the HW API does not accept the position output");
    return false;
  }

  is_active_ = true;

  RCLCPP_INFO(node_->get_logger(), "activated");

  return true;
}

//}

/* //{ deactivate() */

void RovPositionController::deactivate(void) {

  is_active_ = false;

  RCLCPP_INFO(node_->get_logger(), "deactivated");
}

//}

/* //{ destroy() */

void RovPositionController::destroy(void) {

  is_active_ = false;

  RCLCPP_INFO(node_->get_logger(), "destroyed");
}

//}

/* updateInactive() //{ */

void RovPositionController::updateInactive(const mrs_msgs::msg::UavState                           &uav_state,
                                           [[maybe_unused]] const std::optional<mrs_msgs::msg::TrackerCommand> &tracker_command) {

  mrs_lib::set_mutexed(mutex_uav_state_, uav_state, uav_state_);
}

//}

/* //{ updateActive() */

RovPositionController::ControlOutput RovPositionController::updateActive(const mrs_msgs::msg::UavState      &uav_state,
                                                                         const mrs_msgs::msg::TrackerCommand &tracker_command) {

  const auto drs_params = mrs_lib::get_mutexed(mutex_dynparam_mgr_, drs_params_);

  mrs_lib::set_mutexed(mutex_uav_state_, uav_state, uav_state_);

  // clear all the optional parts of the result
  last_control_output_.desired_heading_rate          = {};
  last_control_output_.desired_orientation           = {};
  last_control_output_.desired_unbiased_acceleration = {};
  last_control_output_.control_output                = {};

  if (!is_active_) {
    return last_control_output_;
  }

  // | ---------------- prepare the control output --------------- |

  // the tracker command and the uav state share the estimator's world frame
  const double current_heading = mrs_lib::AttitudeConverter(uav_state.pose.orientation).getHeading();

  mrs_msgs::msg::HwApiPositionCmd position_cmd;

  position_cmd.header = tracker_command.header;

  if (tracker_command.use_position_horizontal) {
    position_cmd.position.x = tracker_command.position.x;
    position_cmd.position.y = tracker_command.position.y;
  } else {
    position_cmd.position.x = uav_state.pose.position.x;
    position_cmd.position.y = uav_state.pose.position.y;
  }

  position_cmd.position.z = tracker_command.use_position_vertical ? tracker_command.position.z : uav_state.pose.position.z;
  position_cmd.heading    = tracker_command.use_heading ? tracker_command.heading : current_heading;

  last_control_output_.control_output = position_cmd;

  // | --------------- fill in the optional parts --------------- |

  // used to plot the reference and to check the attitude control error
  last_control_output_.desired_orientation = mrs_lib::AttitudeConverter(0, 0, 0).setHeading(position_cmd.heading);

  // | ----------------- fill in the diagnostics ---------------- |

  last_control_output_.diagnostics.controller = "RovPositionController";

  if (drs_params.debug) {
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *clock_, 1000, "position_cmd: [%.3f, %.3f, %.3f], heading: %.3f", position_cmd.position.x,
                         position_cmd.position.y, position_cmd.position.z, position_cmd.heading);
  }

  return last_control_output_;
}

//}

/* //{ getStatus() */

const mrs_msgs::msg::ControllerStatus RovPositionController::getStatus() {

  mrs_msgs::msg::ControllerStatus controller_status;

  controller_status.active = is_active_;

  return controller_status;
}

//}

/* switchOdometrySource() //{ */

void RovPositionController::switchOdometrySource([[maybe_unused]] const mrs_msgs::msg::UavState &new_uav_state) {
}

//}

/* resetDisturbanceEstimators() //{ */

void RovPositionController::resetDisturbanceEstimators(void) {
}

//}

/* setConstraints() //{ */

const std::shared_ptr<mrs_msgs::srv::DynamicsConstraintsSrv::Response>
RovPositionController::setConstraints(const std::shared_ptr<mrs_msgs::srv::DynamicsConstraintsSrv::Request> &constraints) {

  auto response = std::make_shared<mrs_msgs::srv::DynamicsConstraintsSrv::Response>();

  if (!is_initialized_) {
    return response;
  }

  mrs_lib::set_mutexed(mutex_constraints_, constraints->constraints, constraints_);

  RCLCPP_INFO(node_->get_logger(), "updating constraints");

  response->success = true;
  response->message = "constraints updated";

  return response;
}

//}

}  // namespace rov_position_controller

}  // namespace mrs_usv_controller_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mrs_usv_controller_plugin::rov_position_controller::RovPositionController, mrs_uav_managers::Controller)
