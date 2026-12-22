#include "linear_feedback_controller/linear_feedback_controller_ros.hpp"

#include <algorithm>

#include "controller_interface/helpers.hpp"
#include "linear_feedback_controller_msgs/eigen_conversions.hpp"
#include "pal_statistics/pal_statistics_macros.hpp"

using namespace std::chrono_literals;

namespace linear_feedback_controller {

const std::string LinearFeedbackControllerRos::robot_description_name_ =
    "robot_description";

LinearFeedbackControllerRos::LinearFeedbackControllerRos()
    : ChainableControllerInterface() {}

LinearFeedbackControllerRos::~LinearFeedbackControllerRos() {}

CallbackReturn LinearFeedbackControllerRos::on_init() {
  std::string robot_description = "";
  if (!load_parameters()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Issues loading the parameters.");
    return CallbackReturn::FAILURE;
  }
  if (!wait_for_robot_description()) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Issues waiting for the robot_description parameter service.");
    return CallbackReturn::FAILURE;
  }
  if (!get_robot_description(robot_description)) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Issues loading the robot_description.");
    return CallbackReturn::FAILURE;
  }
  if (!load_linear_feedback_controller(robot_description)) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Issues loading the linear feedback controller");
    return CallbackReturn::FAILURE;
  }
  if (!setup_reference_interface()) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Issues setting up the reference interfaces.");
    return CallbackReturn::FAILURE;
  }
  if (!allocate_memory()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Issues allocating the memory");
    return CallbackReturn::FAILURE;
  }
  if (!initialize_introspection()) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Issues initializing the introspection.");
    return CallbackReturn::FAILURE;
  }
  if (parameters_.chainable_controller.command_interfaces.size() !=
      lfc_.get_robot_model()->get_moving_joint_names().size()) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Size mismatch between robot model and parameters. "
                 "Robot description have %zu moving joints declared in it "
                 "while chainable_controller.command_interfaces contains %zu",
                 lfc_.get_robot_model()->get_moving_joint_names().size(),
                 parameters_.chainable_controller.command_interfaces.size());
    return CallbackReturn::FAILURE;
  }
  first_time_update_and_write_commands_ = true;
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration
LinearFeedbackControllerRos::command_interface_configuration() const {
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          parameters_.chainable_controller.command_interfaces};
}

InterfaceConfiguration
LinearFeedbackControllerRos::state_interface_configuration() const {
  return controller_interface::InterfaceConfiguration{
      controller_interface::interface_configuration_type::NONE};
}

#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
std::vector<hardware_interface::CommandInterface::SharedPtr>
LinearFeedbackControllerRos::on_export_reference_interfaces_list() {
  setup_reference_interface();
  reference_interface_handles_.clear();
  reference_interface_handles_.reserve(reference_interface_names_.size());
  for (const auto& name : reference_interface_names_) {
    hardware_interface::InterfaceInfo info;
    info.name = name;
    info.data_type = "double";
    reference_interface_handles_.push_back(
        std::make_shared<hardware_interface::CommandInterface>(
            hardware_interface::InterfaceDescription(get_node()->get_name(),
                                                     info)));
  }
  return reference_interface_handles_;
}
#else  // humble version
std::vector<hardware_interface::CommandInterface>
LinearFeedbackControllerRos::on_export_reference_interfaces() {
  setup_reference_interface();
  std::vector<hardware_interface::CommandInterface> reference_interfaces;
  reference_interfaces.clear();
  for (size_t i = 0; i < reference_interface_names_.size(); ++i) {
    reference_interfaces.push_back(hardware_interface::CommandInterface(
        get_node()->get_name(), reference_interface_names_[i],
        reference_interfaces_.data() + i));
  }
  return reference_interfaces;
}
#endif

CallbackReturn LinearFeedbackControllerRos::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  first_time_update_and_write_commands_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn LinearFeedbackControllerRos::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  if (!is_in_chained_mode()) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Wrong activation, the controller needs to be in chain mode.");
  }

  const std::vector<std::string> joint_names =
      lfc_.get_robot_model()->get_moving_joint_names();

  // Testing variable.
  bool all_good = true;

  // Assign the command interface.
  all_good &= controller_interface::get_ordered_interfaces(
      command_interfaces_, parameters_.chainable_controller.command_interfaces,
      "", joint_effort_command_interface_);
  if (!all_good || parameters_.chainable_controller.command_interfaces.size() !=
                       joint_effort_command_interface_.size()) {
    RCLCPP_ERROR(this->get_node()->get_logger(),
                 "Expected %zu command interfaces, got %zu",
                 parameters_.chainable_controller.command_interfaces.size(),
                 joint_effort_command_interface_.size());
    return controller_interface::CallbackReturn::ERROR;
  }

#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
  for (auto& handle : reference_interface_handles_) {
    (void)handle->set_value(std::numeric_limits<double>::quiet_NaN());
  }
#else  // humble version
  std::fill(reference_interfaces_.begin(), reference_interfaces_.end(),
            std::numeric_limits<double>::quiet_NaN());
#endif

  // Feedback-torque low-pass (delay comp, paper's u3). Sample rate = the
  // controller-manager update rate. Disabled if cutoff is 0 or rate unknown.
  const double update_rate = static_cast<double>(get_update_rate());
  lfc_.configure_feedback_lowpass(parameters_.feedback_lowpass_cutoff_hz,
                                  update_rate);
  if (parameters_.feedback_lowpass_cutoff_hz > 0.0 && update_rate <= 0.0) {
    RCLCPP_WARN(get_node()->get_logger(),
                "feedback_lowpass_cutoff_hz set but the controller update rate "
                "is unknown (%f) — feedback low-pass DISABLED.",
                update_rate);
  }

  // Fast-loop gain scaling (see feedback_gain_scale).
  lfc_.set_feedback_gain_scale(parameters_.feedback_gain_scale);
  if (parameters_.feedback_gain_scale != 1.0) {
    RCLCPP_INFO(get_node()->get_logger(), "feedback_gain_scale = %.3f",
                parameters_.feedback_gain_scale);
  }
  last_control_ref_stamp_ = builtin_interfaces::msg::Time();

  RCLCPP_INFO(get_node()->get_logger(), "Successful activation.");
  return CallbackReturn::SUCCESS;
}

bool LinearFeedbackControllerRos::on_set_chained_mode(bool /* chained_mode */) {
  return true;
}

CallbackReturn LinearFeedbackControllerRos::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  // Custom release interfaces for this controller.
  joint_effort_command_interface_.clear();

  // Default release interface from ros2_control.
  release_interfaces();
  RCLCPP_INFO(get_node()->get_logger(), "Successful deactivation.");
  return CallbackReturn::SUCCESS;
}

CallbackReturn LinearFeedbackControllerRos::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  // if (parameters_.floating_base_state_estimator.spawn_thread) {
  //   floating_base_estimator_->joinThread();
  // }
  RCLCPP_INFO(get_node()->get_logger(), "Successful cleanup.");
  return CallbackReturn::SUCCESS;
}

CallbackReturn LinearFeedbackControllerRos::on_error(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  return CallbackReturn::SUCCESS;
}

#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
return_type LinearFeedbackControllerRos::update_reference_from_subscribers(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/)
#else  // humble version
return_type LinearFeedbackControllerRos::update_reference_from_subscribers()
#endif
{
  return return_type::OK;
}

return_type LinearFeedbackControllerRos::update_and_write_commands(
    const rclcpp::Time& time, const rclcpp::Duration& /*period*/) {
  // Read the hardware data.
  if (!read_state_from_references()) {
    return return_type::ERROR;
  }
  input_sensor_.stamp = time;

  // First time executing here.
  if (first_time_update_and_write_commands_) {
    // Get current joint average position filtered and current averaged torque.
    lfc_.set_initial_state(input_sensor_.joint_state.effort,
                           input_sensor_.joint_state.position);
    first_time_update_and_write_commands_ = false;
  }

  // publish the state.
  linear_feedback_controller_msgs::sensorEigenToMsg(input_sensor_,
                                                    input_sensor_msg_);
  sensor_publisher_->publish(input_sensor_msg_);

  // Get the current time.
  TimePoint time_lfc = TimePoint(Duration(time.seconds()));

  // Copy the last control received:
  synched_input_control_msg_.mutex.lock();
  input_control_msg_ = synched_input_control_msg_.msg;
  synched_input_control_msg_.mutex.unlock();
  if (input_control_msg_.initial_state.joint_state.name.size() != 0) {
    linear_feedback_controller_msgs::controlMsgToEigen(input_control_msg_,
                                                       input_control_);
    // Delay compensation: slide the feedback reference across the MPC cycle
    // (paper's x_tilde). No-op unless reference_interpolation and the control
    // carries next_states.
    interpolate_control_reference(time);
  }
  // Copy the output of the control in order to log it.
  output_joint_effort_ =
      lfc_.compute_control(time_lfc, input_sensor_, input_control_,
                           parameters_.remove_gravity_compensation_effort);
  if (output_joint_effort_.hasNaN()) {
    RCLCPP_ERROR_STREAM(get_node()->get_logger(),
                        "NaN detect in output joint effort command: "
                            << output_joint_effort_.transpose());
    return controller_interface::return_type::ERROR;
  }

  // Write the output of the control (joint effort), in the command interface.
  for (std::size_t i = 0; i < joint_effort_command_interface_.size(); ++i) {
    const double effort = output_joint_effort_[static_cast<Eigen::Index>(i)];
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
    bool ret = joint_effort_command_interface_[i].get().set_value(effort);
    if (!ret) {
      RCLCPP_ERROR_STREAM(
          get_node()->get_logger(),
          "Error in writing command value ["
              << effort << "] at this interface: ["
              << joint_effort_command_interface_[i].get().get_name() << "]");
      return controller_interface::return_type::ERROR;
    }
#else  // humble version
    joint_effort_command_interface_[i].get().set_value(effort);
#endif
  }

  publish_debug(time);
  return return_type::OK;
}

void LinearFeedbackControllerRos::publish_debug(const rclcpp::Time& time) {
  if (!debug_publisher_rt_) return;

  auto& d = debug_msg_.data;
  const Eigen::Index n = output_joint_effort_.size();
  if (static_cast<Eigen::Index>(d.size()) != 2 + 6 * n) return;

  size_t k = 0;
  d[k++] = time.seconds();
  d[k++] = last_interp_alpha_;
  const auto put = [&](const Eigen::VectorXd& v) {
    for (Eigen::Index i = 0; i < n; ++i) d[k++] = (i < v.size()) ? v[i] : 0.0;
  };
  put(lfc_.get_lf_desired_configuration());
  put(lfc_.get_lf_desired_velocity());
  put(input_control_.feedforward);
  put(lfc_.get_lf_feedback_torque_raw());
  put(lfc_.get_lf_feedback_torque());
  put(output_joint_effort_);

  // Realtime-safe: internally try-locks and copies; drops the sample on
  // contention rather than blocking the control loop.
#if REALTIME_TOOLS_VERSION_AT_LEAST(3, 0, 0)
  debug_publisher_rt_->try_publish(debug_msg_);
#else
  debug_publisher_rt_->tryPublish(debug_msg_);
#endif
}

bool LinearFeedbackControllerRos::update_parameters() {
  bool needs_update = parameter_listener_->is_old(parameters_);
  if (needs_update) {
    parameters_ = parameter_listener_->get_params();
  }
  return needs_update;
}

bool LinearFeedbackControllerRos::read_state_from_references() {
  const auto joint_nv = lfc_.get_robot_model()->get_joint_nv();

  if (lfc_.get_robot_model()->get_robot_has_free_flyer()) {
    constexpr Eigen::Index base_pose_size = 7;
    constexpr Eigen::Index base_twist_size = 6;

    // Offsets in reference_interfaces_.
    const Eigen::Index offset_base_pose = 0;
    const Eigen::Index offset_joint_pos = offset_base_pose + base_pose_size;
    const Eigen::Index offset_base_twist = offset_joint_pos + joint_nv;
    const Eigen::Index offset_joint_vel = offset_base_twist + base_twist_size;
    const Eigen::Index offset_joint_eff = offset_joint_vel + joint_nv;
    const Eigen::Index expected_size = offset_joint_eff + joint_nv;

#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
    if (reference_values_.size() != static_cast<size_t>(expected_size)) {
      RCLCPP_ERROR_STREAM(
          get_node()->get_logger(),
          "Inconsistent size for reference_values_ (free-flyer): "
              << "got " << reference_values_.size() << ", expected "
              << expected_size);
      return false;
    }
#else  // humble version
    if (reference_interfaces_.size() != static_cast<size_t>(expected_size)) {
      RCLCPP_ERROR_STREAM(
          get_node()->get_logger(),
          "Inconsistent size for reference_interfaces_ (free-flyer): "
              << "got " << reference_interfaces_.size() << ", expected "
              << expected_size);
      return false;
    }
#endif

#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
    input_sensor_.base_pose = Eigen::VectorXd::Map(
        reference_values_.data() + offset_base_pose, base_pose_size);
    input_sensor_.joint_state.position = Eigen::VectorXd::Map(
        reference_values_.data() + offset_joint_pos, joint_nv);
    input_sensor_.base_twist = Eigen::VectorXd::Map(
        reference_values_.data() + offset_base_twist, base_twist_size);
    new_joint_velocity_ = Eigen::VectorXd::Map(
        reference_values_.data() + offset_joint_vel, joint_nv);
    input_sensor_.joint_state.effort = Eigen::VectorXd::Map(
        reference_values_.data() + offset_joint_eff, joint_nv);
#else  // humble version
    input_sensor_.base_pose = Eigen::VectorXd::Map(
        reference_interfaces_.data() + offset_base_pose, base_pose_size);
    input_sensor_.joint_state.position = Eigen::VectorXd::Map(
        reference_interfaces_.data() + offset_joint_pos, joint_nv);
    input_sensor_.base_twist = Eigen::VectorXd::Map(
        reference_interfaces_.data() + offset_base_twist, base_twist_size);
    new_joint_velocity_ = Eigen::VectorXd::Map(
        reference_interfaces_.data() + offset_joint_vel, joint_nv);
    input_sensor_.joint_state.effort = Eigen::VectorXd::Map(
        reference_interfaces_.data() + offset_joint_eff, joint_nv);
#endif

  } else {
    // No free-flyer: only controlled joints.
    const Eigen::Index offset_joint_pos = 0;
    const Eigen::Index offset_joint_vel = offset_joint_pos + joint_nv;
    const Eigen::Index offset_joint_eff = offset_joint_vel + joint_nv;
    const Eigen::Index expected_size = offset_joint_eff + joint_nv;

#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
    if (reference_values_.size() != static_cast<size_t>(expected_size)) {
      RCLCPP_ERROR_STREAM(
          get_node()->get_logger(),
          "Inconsistent size for reference_values_ (fixed base): "
              << "got " << reference_values_.size() << ", expected "
              << expected_size);
      return false;
    }
#else  // humble version
    if (reference_interfaces_.size() != static_cast<size_t>(expected_size)) {
      RCLCPP_ERROR_STREAM(
          get_node()->get_logger(),
          "Inconsistent size for reference_interfaces_ (fixed base): "
              << "got " << reference_interfaces_.size() << ", expected "
              << expected_size);
      return false;
    }
#endif

    input_sensor_.base_pose.fill(std::numeric_limits<double>::signaling_NaN());
    input_sensor_.base_twist.fill(std::numeric_limits<double>::signaling_NaN());

#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
    input_sensor_.joint_state.position = Eigen::VectorXd::Map(
        reference_values_.data() + offset_joint_pos, joint_nv);
    new_joint_velocity_ = Eigen::VectorXd::Map(
        reference_values_.data() + offset_joint_vel, joint_nv);
    input_sensor_.joint_state.effort = Eigen::VectorXd::Map(
        reference_values_.data() + offset_joint_eff, joint_nv);
#else  // humble version
    input_sensor_.joint_state.position = Eigen::VectorXd::Map(
        reference_interfaces_.data() + offset_joint_pos, joint_nv);
    new_joint_velocity_ = Eigen::VectorXd::Map(
        reference_interfaces_.data() + offset_joint_vel, joint_nv);
    input_sensor_.joint_state.effort = Eigen::VectorXd::Map(
        reference_interfaces_.data() + offset_joint_eff, joint_nv);
#endif
  }

  // Ensure that velocity has the correct size.
  if (input_sensor_.joint_state.velocity.size() != joint_nv) {
    input_sensor_.joint_state.velocity.setZero(joint_nv);
  }

  for (Eigen::Index i = 0; i < joint_nv; ++i) {
    input_sensor_.joint_state.velocity(i) = filters::exponentialSmoothing(
        new_joint_velocity_(i), input_sensor_.joint_state.velocity(i),
        parameters_.joint_velocity_filter_coefficient);
  }

#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
  if (reference_interface_names_.size() != reference_values_.size()) {
    RCLCPP_ERROR_STREAM(get_node()->get_logger(),
                        "Inconsistent size: reference_interface_names_.size("
                            << reference_interface_names_.size()
                            << ") != reference_values_.size("
                            << reference_values_.size() << ").");
    return false;
  }
#else  // humble version
  if (reference_interface_names_.size() != reference_interfaces_.size()) {
    RCLCPP_ERROR_STREAM(get_node()->get_logger(),
                        "Inconsistent size: reference_interface_names_.size("
                            << reference_interface_names_.size()
                            << ") != reference_interfaces_.size("
                            << reference_interfaces_.size() << ").");
    return false;
  }
#endif

  if (input_sensor_.joint_state.position.hasNaN() ||
      input_sensor_.joint_state.velocity.hasNaN() ||
      input_sensor_.joint_state.effort.hasNaN()) {
    RCLCPP_ERROR(get_node()->get_logger(), "The joint state must be NaN free.");
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
    for (size_t i = 0; i < reference_values_.size(); ++i) {
      RCLCPP_ERROR_STREAM(get_node()->get_logger(),
                          "reference[" << reference_interface_names_[i]
                                       << "] = " << reference_values_[i]
                                       << ".");
    }
#else  // humble version
    for (size_t i = 0; i < reference_interfaces_.size(); ++i) {
      RCLCPP_ERROR_STREAM(get_node()->get_logger(),
                          "reference[" << reference_interface_names_[i]
                                       << "] = " << reference_interfaces_[i]
                                       << ".");
    }
#endif
    return false;
  }
  return true;
}

bool LinearFeedbackControllerRos::initialize_introspection() {
  register_var(std::string("output_joint_effort_"), output_joint_effort_);

  if (lfc_.get_robot_model()->get_robot_has_free_flyer()) {
    // register_var(
    //   std::string("base_translation"),
    //   floating_base_estimator_input_.imu_angular_velocity_);
    // register_var(
    //   std::string("base_orientation"),
    //   floating_base_estimator_input_.imu_orientation_);
    // register_var(
    //   std::string("base_linear_velocity"),
    //   floating_base_estimator_input_.imu_angular_velocity_);
    // register_var(
    //   std::string("base_angular_velocity"),
    //   floating_base_estimator_input_.imu_orientation_);
  }
  register_var(std::string("input_sensor_base_pose"), input_sensor_.base_pose);
  register_var(std::string("input_sensor_base_twist"),
               input_sensor_.base_twist);
  register_var(std::string("input_sensor_joint_state_position"),
               input_sensor_.joint_state.position);
  register_var(std::string("input_sensor_joint_state_velocity"),
               input_sensor_.joint_state.velocity);
  register_var(std::string("input_sensor_joint_state_effort"),
               input_sensor_.joint_state.effort);
  return true;
}

void LinearFeedbackControllerRos::register_var(const std::string& id,
                                               const Eigen::Vector3d& vec) {
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_x", &vec.x(),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_y", &vec.y(),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_z", &vec.z(),
                    &bookkeeping_);
}

void LinearFeedbackControllerRos::register_var(const std::string& id,
                                               const Eigen::Quaterniond& quat) {
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_x", &quat.x(),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_y", &quat.y(),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_z", &quat.z(),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_w", &quat.w(),
                    &bookkeeping_);
}

void LinearFeedbackControllerRos::register_var(const std::string& id,
                                               const std::vector<double>& vec) {
  for (std::size_t i = 0; i < vec.size(); ++i) {
    std::ostringstream oss;
    oss << std::setfill('0') << std::setw(2) << id << "_" << i;
    REGISTER_VARIABLE(get_node(), "/introspection_data", oss.str(), &vec[i],
                      &bookkeeping_);
  }
}

void LinearFeedbackControllerRos::register_var(const std::string& id,
                                               const Eigen::VectorXd& vec) {
  for (Eigen::Index i = 0; i < vec.size(); ++i) {
    std::ostringstream oss;
    oss << std::setfill('0') << std::setw(2) << id << "_" << i;
    REGISTER_VARIABLE(get_node(), "/introspection_data", oss.str(), &vec(i),
                      &bookkeeping_);
  }
}

void LinearFeedbackControllerRos::register_var(
    const std::string& id, const Eigen::Matrix<double, 7, 1>& vec) {
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_x", &vec(0),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_y", &vec(1),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_z", &vec(2),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_qx", &vec(3),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_qy", &vec(4),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_qz", &vec(5),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_qw", &vec(6),
                    &bookkeeping_);
}

void LinearFeedbackControllerRos::register_var(
    const std::string& id, const Eigen::Matrix<double, 6, 1>& vec) {
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_x", &vec(0),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_y", &vec(1),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_z", &vec(2),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_wx", &vec(3),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_wy", &vec(4),
                    &bookkeeping_);
  REGISTER_VARIABLE(get_node(), "/introspection_data", id + "_wz", &vec(5),
                    &bookkeeping_);
}

bool LinearFeedbackControllerRos::wait_for_robot_description() {
  robot_description_node_ = std::make_shared<rclcpp::Node>(
      get_node()->get_name() + std::string("_") + robot_description_name_,
      get_node()->get_namespace());
  robot_description_parameter_client_ =
      std::make_shared<rclcpp::SyncParametersClient>(robot_description_node_,
                                                     "robot_state_publisher");
  while (!robot_description_parameter_client_->wait_for_service(1s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Interrupted while waiting for the service. Exiting.");
      return false;
    }
    RCLCPP_INFO(get_node()->get_logger(),
                "service not available, waiting again...");
  }
  return true;
}

bool LinearFeedbackControllerRos::get_robot_description(
    std::string& robot_description) {
  auto parameters = robot_description_parameter_client_->get_parameters(
      {robot_description_name_});
  robot_description = parameters[0].value_to_string();
  if (robot_description.empty()) {
    RCLCPP_ERROR_STREAM(
        get_node()->get_logger(),
        "The " << robot_description_name_ << " parameter is retrieved empty.");
    return false;
  }
  return true;
}

bool LinearFeedbackControllerRos::load_parameters() {
  try {
    parameter_listener_ =
        std::make_shared<linear_feedback_controller::ParamListener>(get_node());
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Exception thrown during the loading of the parameters: %s \n",
                 e.what());
    return false;
  }
  parameters_ = parameter_listener_->get_params();
  return true;
}

bool LinearFeedbackControllerRos::load_linear_feedback_controller(
    const std::string& robot_description) {
  ControllerParameters lfc_params;
  lfc_params.urdf = robot_description;
  lfc_params.moving_joint_names = parameters_.moving_joint_names;
  lfc_params.controlled_joint_names = parameters_.moving_joint_names;
  lfc_params.p_gains.clear();
  lfc_params.d_gains.clear();
  for (const auto& joint_name : parameters_.moving_joint_names) {
    lfc_params.p_gains.emplace_back(
        parameters_.moving_joint_names_map.at(joint_name).p);
    lfc_params.d_gains.emplace_back(
        parameters_.moving_joint_names_map.at(joint_name).d);
  }
  lfc_params.robot_has_free_flyer = parameters_.robot_has_free_flyer;
  lfc_params.pd_to_lf_transition_duration =
      Duration(parameters_.pd_to_lf_transition_duration);
  return lfc_.load(lfc_params);
}

bool LinearFeedbackControllerRos::setup_reference_interface() {
  // Setup the reference interface memory.
  reference_interface_names_.clear();
  if (lfc_.get_robot_model()->get_robot_has_free_flyer()) {
    reference_interface_names_.push_back("base_translation_x");
    reference_interface_names_.push_back("base_translation_y");
    reference_interface_names_.push_back("base_translation_z");
    reference_interface_names_.push_back("base_orientation_qx");
    reference_interface_names_.push_back("base_orientation_qy");
    reference_interface_names_.push_back("base_orientation_qz");
    reference_interface_names_.push_back("base_orientation_qw");
  }
  for (const auto& joint : lfc_.get_robot_model()->get_moving_joint_names()) {
    const auto name = parameters_.chainable_controller.reference_prefix +
                      joint + "/" + HW_IF_POSITION;
    reference_interface_names_.emplace_back(name);
  }
  if (lfc_.get_robot_model()->get_robot_has_free_flyer()) {
    reference_interface_names_.push_back("base_linear_velocity_x");
    reference_interface_names_.push_back("base_linear_velocity_y");
    reference_interface_names_.push_back("base_linear_velocity_z");
    reference_interface_names_.push_back("base_angular_velocity_x");
    reference_interface_names_.push_back("base_angular_velocity_y");
    reference_interface_names_.push_back("base_angular_velocity_z");
  }
  for (const auto& joint : lfc_.get_robot_model()->get_moving_joint_names()) {
    const auto name = parameters_.chainable_controller.reference_prefix +
                      joint + "/" + HW_IF_VELOCITY;
    reference_interface_names_.emplace_back(name);
  }
  for (const auto& joint : lfc_.get_robot_model()->get_moving_joint_names()) {
    const auto name = parameters_.chainable_controller.reference_prefix +
                      joint + "/" + HW_IF_EFFORT;
    reference_interface_names_.emplace_back(name);
  }
#if CONTROLLER_INTERFACE_VERSION_AT_LEAST(4, 0, 0)  // jazzy version
  reference_values_.resize(reference_interface_names_.size(),
                           std::numeric_limits<double>::quiet_NaN());
#else  // humble version
  reference_interfaces_.resize(reference_interface_names_.size(),
                               std::numeric_limits<double>::quiet_NaN());
#endif
  return true;
}

bool LinearFeedbackControllerRos::allocate_memory() {
  const auto nv = lfc_.get_robot_model()->get_nv();
  const auto joint_nv = lfc_.get_robot_model()->get_joint_nv();

  // Command vector (efforts) : one effort per controlled joint
  output_joint_effort_ = Eigen::VectorXd::Zero(joint_nv);
  joint_effort_command_interface_.reserve(static_cast<std::size_t>(joint_nv));
  joint_effort_command_interface_.clear();

  // Name of the controlled joints
  input_sensor_.joint_state.name =
      lfc_.get_robot_model()->get_moving_joint_names();

  // States of the controlled joints (PD space)
  input_sensor_.joint_state.position = Eigen::VectorXd::Zero(joint_nv);
  input_sensor_.joint_state.velocity = Eigen::VectorXd::Zero(joint_nv);
  input_sensor_.joint_state.effort = Eigen::VectorXd::Zero(joint_nv);

  input_sensor_.joint_state.position.fill(
      std::numeric_limits<double>::signaling_NaN());
  input_sensor_.joint_state.effort.fill(
      std::numeric_limits<double>::signaling_NaN());
  input_sensor_.base_pose.fill(std::numeric_limits<double>::signaling_NaN());
  input_sensor_.base_twist.fill(std::numeric_limits<double>::signaling_NaN());

  // Same dimensions on ROS message side
  input_sensor_msg_.joint_state.position.resize(
      static_cast<std::size_t>(joint_nv), 0.0);
  input_sensor_msg_.joint_state.velocity.resize(
      static_cast<std::size_t>(joint_nv), 0.0);
  input_sensor_msg_.joint_state.effort.resize(
      static_cast<std::size_t>(joint_nv), 0.0);

  // Initial state of the controller = current sensor state

  input_control_.initial_state = input_sensor_;

  /**
   * Feedback gain matrix K:
   *  - nb of rows = joint_nv = nb of controlled joints
   *  - nb of columns = 2 * nv  (e.g. [q; v] truncated/filtred on LFC side)
   *
   * When there is no free-flyer, joint_nv == nv.
   * With free-flyer, joint_nv is < nv (we don't control the base).
   */
  input_control_.feedback_gain = Eigen::MatrixXd::Zero(joint_nv, 2 * nv);
  input_control_.feedback_gain.fill(
      std::numeric_limits<double>::signaling_NaN());

  // The feedforward is also an effort per controlled joint
  input_control_.feedforward = Eigen::VectorXd::Zero(joint_nv);
  input_control_.feedforward.fill(std::numeric_limits<double>::signaling_NaN());

  new_joint_velocity_ = Eigen::VectorXd::Zero(joint_nv);
  new_joint_velocity_.fill(std::numeric_limits<double>::signaling_NaN());

  // Allocate subscribers / publishers
  rclcpp::QoS qos = rclcpp::QoS(10);
  qos.best_effort();
  using namespace std::placeholders;

  sensor_publisher_ = get_node()->create_publisher<SensorMsg>("sensor", qos);
  control_subscriber_ = get_node()->create_subscription<ControlMsg>(
      "control", qos,
      std::bind(&LinearFeedbackControllerRos::control_subscription_callback,
                this, _1));

  if (parameters_.debug_publish) {
    debug_publisher_ =
        get_node()->create_publisher<std_msgs::msg::Float64MultiArray>(
            "lfc_debug", rclcpp::QoS(10));
    debug_publisher_rt_ = std::make_shared<
        realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(
        debug_publisher_);
    // Layout: [ time, alpha, q_ref(nv), v_ref(nv), u_ff(nv), u_fb_raw(nv),
    //           u_fb(nv), u_cmd(nv) ]. dim labels the blocks for offline tools.
    const auto b = [&](const std::string& label, size_t size) {
      std_msgs::msg::MultiArrayDimension d;
      d.label = label;
      d.size = static_cast<uint32_t>(size);
      d.stride = 0;
      debug_msg_.layout.dim.push_back(d);
    };
    const size_t n = static_cast<size_t>(joint_nv);
    b("time", 1);
    b("alpha", 1);
    b("q_ref", n);
    b("v_ref", n);
    b("u_ff", n);
    b("u_fb_raw", n);
    b("u_fb", n);
    b("u_cmd", n);
    debug_msg_.data.assign(2 + 6 * n, 0.0);
  }
  return true;
}

bool LinearFeedbackControllerRos::ends_with(const std::string& str,
                                            const std::string& suffix) const {
  return str.size() >= suffix.size() &&
         str.compare(str.size() - suffix.size(), suffix.size(), suffix) == 0;
}

void LinearFeedbackControllerRos::control_subscription_callback(
    const ControlMsg msg) {
  RCLCPP_INFO_ONCE(get_node()->get_logger(), "Received control msgs.");
  synched_input_control_msg_.mutex.lock();
  synched_input_control_msg_.msg = msg;
  synched_input_control_msg_.mutex.unlock();
}

void LinearFeedbackControllerRos::interpolate_control_reference(
    const rclcpp::Time& time) {
  last_interp_alpha_ = 0.0;
  if (!parameters_.reference_interpolation) return;
  if (input_control_.next_states.empty()) return;  // none provided this cycle

  const auto& x1 = input_control_.initial_state;
  const auto& x2 = input_control_.next_states.front();

  // Latch the wall time at which the current MPC knot became active, keyed on
  // its reference stamp (the /sensor stamp the OCP solved from).
  const auto& stamp = input_control_msg_.initial_state.header.stamp;
  if (stamp.sec != last_control_ref_stamp_.sec ||
      stamp.nanosec != last_control_ref_stamp_.nanosec) {
    last_control_ref_stamp_ = stamp;
    last_control_switch_time_ = time;
  }

  // The interpolation period is read from x1/x2's own stamps, not assumed --
  // see Control.msg's next_states contract.
  const double period = (x2.stamp - x1.stamp).seconds();
  if (period <= 0.0) return;  // bad/missing stamps, hold the reference

  double alpha = (time - last_control_switch_time_).seconds() / period;
  alpha = std::clamp(alpha, 0.0, 1.0);
  last_interp_alpha_ = alpha;

  auto& q = input_control_.initial_state.joint_state.position;
  auto& v = input_control_.initial_state.joint_state.velocity;
  const auto& q_next = x2.joint_state.position;
  const auto& v_next = x2.joint_state.velocity;
  if (q_next.size() == q.size() && v_next.size() == v.size()) {
    q = (1.0 - alpha) * q +
        alpha * q_next;  // revolute joints -> linear == pin::interpolate
    v = (1.0 - alpha) * v + alpha * v_next;
  }
}

}  // namespace linear_feedback_controller

PLUGINLIB_EXPORT_CLASS(linear_feedback_controller::LinearFeedbackControllerRos,
                       controller_interface::ChainableControllerInterface);
