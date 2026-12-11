#include "laser_usv_px4_api/api_node.hpp"

#include <array>
#include <cmath>
#include <limits>

namespace laser_usv_px4_api
{
namespace
{
// PX4 uses NaN for unknown vectors and variances.
std::array<float, 3> toPx4Vector(const Eigen::Vector3d &vector)
{
  const Eigen::Vector3f values = vector.cast<float>();
  if (!values.allFinite()) {
    const float unknown = std::numeric_limits<float>::quiet_NaN();
    return {unknown, unknown, unknown};
  }
  return {values.x(), values.y(), values.z()};
}
} // namespace

// ApiNode() <<< 
ApiNode::ApiNode(const rclcpp::NodeOptions &options) : rclcpp_lifecycle::LifecycleNode("api_node", "", options) {
  RCLCPP_INFO(get_logger(), "Creating");

  declare_parameter("external_odometry.twist_in_world_frame", false);

	declare_parameter("rate.pub_offboard_control_mode", rclcpp::ParameterValue(100.0));
	declare_parameter("rate.pub_actuator_motors", rclcpp::ParameterValue(500.0));

	declare_parameter("offboard.position", false);
	declare_parameter("offboard.velocity", false);
	declare_parameter("offboard.acceleration", false);
	declare_parameter("offboard.attitude", false);
	declare_parameter("offboard.thrust_and_torque", false);
	declare_parameter("offboard.body_rate", false);
	declare_parameter("offboard.direct_actuator", false);

  target_system_ = 1;

  const char *usv_name = std::getenv("NAMESPACE");
  
  if (usv_name != nullptr) {
    std::string name_str = std::string(usv_name);
    std::smatch match;
    std::regex re("(\\d+)$");

    if (std::regex_search(name_str, match, re)) {
      target_system_ = std::stoi(match[1]);
      RCLCPP_INFO(get_logger(), "Auto-configured Target System ID: %d", target_system_);
    }
  }

  ned_enu_quaternion_rotation_ = Eigen::Quaterniond(Eigen::AngleAxisd(M_PI_2, Eigen::Vector3d::UnitZ()) *
    																								Eigen::AngleAxisd(0,      Eigen::Vector3d::UnitY()) *
    																								Eigen::AngleAxisd(M_PI,   Eigen::Vector3d::UnitX()));

  frd_flu_rotation_ = Eigen::Quaterniond(Eigen::AngleAxisd(0,     Eigen::Vector3d::UnitZ()) *
      																	 Eigen::AngleAxisd(0,     Eigen::Vector3d::UnitY()) *
      																	 Eigen::AngleAxisd(M_PI,  Eigen::Vector3d::UnitX()));

  frd_flu_affine_ = Eigen::Affine3d(frd_flu_rotation_);

  ned_enu_reflection_xy_ = Eigen::PermutationMatrix<3>(Eigen::Vector3i(1, 0, 2));
  ned_enu_reflection_z_  = Eigen::DiagonalMatrix<double, 3>(1, 1, -1);
}
// >>>

// ~ApiNode() <<< 
ApiNode::~ApiNode() {
}
// >>>

// on_configure() <<< 
CallbackReturn ApiNode::on_configure(const rclcpp_lifecycle::State &) {
  RCLCPP_INFO(get_logger(), "Configuring");

  getParameters();
  configPubSub();
  configTimers();
  configServices();

  return CallbackReturn::SUCCESS;
}
// >>>

// on_activate() <<< 
CallbackReturn ApiNode::on_activate([[maybe_unused]] const rclcpp_lifecycle::State &state) {
  RCLCPP_INFO(get_logger(), "Activating");

  pub_imu_->on_activate();
  pub_odometry_->on_activate();
  pub_visual_odometry_->on_activate();
	pub_vehicle_command_->on_activate();
	pub_offboard_control_mode_->on_activate();
	pub_actuator_motors_->on_activate();

  is_active_ = true;

  return CallbackReturn::SUCCESS;
}
// >>> 

// on_deactivate() <<< 
CallbackReturn ApiNode::on_deactivate([[maybe_unused]] const rclcpp_lifecycle::State &state) {
  RCLCPP_INFO(get_logger(), "Deactivating");

  pub_imu_->on_deactivate();
  pub_odometry_->on_deactivate();
  pub_visual_odometry_->on_deactivate();
	pub_vehicle_command_->on_deactivate();
	pub_offboard_control_mode_->on_deactivate();
	pub_actuator_motors_->on_deactivate();

  is_active_ = false;

  return CallbackReturn::SUCCESS;
}
// >>> 

// on_cleanup() <<<
CallbackReturn ApiNode::on_cleanup([[maybe_unused]] const rclcpp_lifecycle::State &state) {
  RCLCPP_INFO(get_logger(), "Cleaning up");

  pub_imu_.reset();
  pub_odometry_.reset();
  pub_visual_odometry_.reset();
	pub_vehicle_command_.reset();
	pub_offboard_control_mode_.reset();
	pub_actuator_motors_.reset();

  sub_sensor_combined_.reset();
  sub_odometry_.reset();
  sub_external_odometry_.reset();
  sub_vehicle_control_mode_.reset();

	tmr_pub_offboard_control_mode_->reset();

  return CallbackReturn::SUCCESS;
}
// >>>

// on_shutdown() <<<
CallbackReturn ApiNode::on_shutdown([[maybe_unused]] const rclcpp_lifecycle::State &state) {
  RCLCPP_INFO(get_logger(), "Shutting down");

  return CallbackReturn::SUCCESS;
}
// >>>

// getParameters() <<<
void ApiNode::getParameters() {
  get_parameter("external_odometry.twist_in_world_frame", external_odometry_twist_in_world_frame_);

	get_parameter("rate.pub_offboard_control_mode", _rate_pub_offboard_control_mode_);
	get_parameter("rate.pub_actuator_motors", _rate_pub_actuator_motors_);

	get_parameter("offboard.position", _offboard_position_);
	get_parameter("offboard.velocity", _offboard_velocity_);
	get_parameter("offboard.acceleration", _offboard_acceleration_);
	get_parameter("offboard.attitude", _offboard_attitude_);
	get_parameter("offboard.thrust_and_torque", _offboard_thrust_and_torque_);
	get_parameter("offboard.body_rate", _offboard_body_rate_);
	get_parameter("offboard.direct_actuator", _offboard_direct_actuator_);
}
// >>>

// configPubSub() <<<
void ApiNode::configPubSub() {
  RCLCPP_INFO(get_logger(), "initPubSub");


  sub_sensor_combined_ = this->create_subscription<px4_msgs::msg::SensorCombined>("fmu/out/sensor_combined", rclcpp::SensorDataQoS(),
																																									std::bind(&ApiNode::subSensorCombined, this, std::placeholders::_1));
  sub_odometry_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>("fmu/out/vehicle_odometry", rclcpp::SensorDataQoS(),
																																						std::bind(&ApiNode::subOdometry, this, std::placeholders::_1));
  sub_vehicle_control_mode_ = this->create_subscription<px4_msgs::msg::VehicleControlMode>("fmu/out/vehicle_control_mode", rclcpp::SensorDataQoS(),
                                                                                 					 std::bind(&ApiNode::subVehicleControlMode, this, std::placeholders::_1));

  sub_actuators_ = this->create_subscription<std_msgs::msg::Float32MultiArray>("actuators", rclcpp::SensorDataQoS(), 
																																			std::bind(&ApiNode::subActuators, this, std::placeholders::_1));

  pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>("imu", 10);
  pub_odometry_ = this->create_publisher<nav_msgs::msg::Odometry>("odometry", 10);
  sub_external_odometry_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "px4_api/external_odometry", rclcpp::SensorDataQoS(),
    std::bind(&ApiNode::subExternalOdometry, this, std::placeholders::_1));
  pub_visual_odometry_ = this->create_publisher<px4_msgs::msg::VehicleOdometry>("fmu/in/vehicle_visual_odometry", 10);
	pub_vehicle_command_ = this->create_publisher<px4_msgs::msg::VehicleCommand>("fmu/in/vehicle_command", 10);
	pub_offboard_control_mode_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>("fmu/in/offboard_control_mode", 10);
	pub_actuator_motors_ = this->create_publisher<px4_msgs::msg::ActuatorMotors>("fmu/in/actuator_motors", 10);
}
// >>>

// configTimers() <<<
void ApiNode::configTimers() {
  RCLCPP_INFO(get_logger(), "initTimers");

	tmr_pub_offboard_control_mode_ = create_wall_timer(std::chrono::duration<double>(1.0 / _rate_pub_offboard_control_mode_),
                                                         std::bind(&ApiNode::tmrPubOffboardControlMode, this), nullptr);
	tmr_pub_actuator_motors_ = create_wall_timer(std::chrono::duration<double>(1.0 / _rate_pub_actuator_motors_),
                                                         std::bind(&ApiNode::tmrPubActuatorMotors, this), nullptr);
}
// >>>

// configServices() <<<
void ApiNode::configServices() {
  RCLCPP_INFO(get_logger(), "initServices");

	srv_arm_    = create_service<std_srvs::srv::Trigger>("arm", std::bind(&ApiNode::srvArm, this, std::placeholders::_1, std::placeholders::_2));
  srv_disarm_ = create_service<std_srvs::srv::Trigger>("disarm", std::bind(&ApiNode::srvDisarm, this, std::placeholders::_1, std::placeholders::_2));
}
// >>>

// subActuators() <<<
void ApiNode::subActuators(const std_msgs::msg::Float32MultiArray::SharedPtr msg) 
{
 	if (!is_active_) {
    return;
  }

	if (!_offboard_direct_actuator_ || !offboard_is_enabled_) {
    return;
  }

	actuator_motors_msg_.timestamp = get_clock()->now().nanoseconds() / 1000;
	actuator_motors_msg_.timestamp = 0;

	actuator_motors_msg_.reversible_flags = 3; // all motors are reversible
	
	for (size_t i = 0; i < msg->data.size(); i++) {
		actuator_motors_msg_.control[i] = msg->data[i];
	}
}
// >>>

// subVehicleControlMode{} <<<
void ApiNode::subVehicleControlMode(const px4_msgs::msg::VehicleControlMode &msg) 
{
  if (!is_active_) {
    return;
  }

  offboard_is_enabled_ = msg.flag_control_offboard_enabled;
}
// >>>

// subSensorCombined() <<< 
void ApiNode::subSensorCombined(const px4_msgs::msg::SensorCombined::SharedPtr msg)
{
 if (!is_active_) {
    return;
  }

  sensor_msgs::msg::Imu imu_msg{};
  imu_msg.header.stamp = get_clock()->now();
  imu_msg.header.frame_id = "imu_link";

  Eigen::Vector3d frd_to_flu;
  frd_to_flu << msg->gyro_rad[0], msg->gyro_rad[1], msg->gyro_rad[2];
  frd_to_flu = frdToFlu(frd_to_flu);

  imu_msg.angular_velocity.x = frd_to_flu(0);
  imu_msg.angular_velocity.y = frd_to_flu(1);
  imu_msg.angular_velocity.z = frd_to_flu(2);

  frd_to_flu << msg->accelerometer_m_s2[0], msg->accelerometer_m_s2[1], msg->accelerometer_m_s2[2];
  frd_to_flu = frdToFlu(frd_to_flu);

  imu_msg.linear_acceleration.x = frd_to_flu(0);
  imu_msg.linear_acceleration.y = frd_to_flu(1);
  imu_msg.linear_acceleration.z = frd_to_flu(2);

  pub_imu_->publish(imu_msg);
}
/// >>>

// subOdometry() <<<
void ApiNode::subOdometry(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
{
 if (!is_active_) {
    return;
  }

	nav_msgs::msg::Odometry odom{};
  odom.header.stamp = get_clock()->now();
  odom.header.frame_id = "world";
  odom.child_frame_id = "base_link";

  Eigen::Vector3d ned_to_enu_tf(msg->position[0],
																msg->position[1],
																msg->position[2]);
  ned_to_enu_tf = enuToNed(ned_to_enu_tf);

  odom.pose.pose.position.x = ned_to_enu_tf(0);
  odom.pose.pose.position.y = ned_to_enu_tf(1);
  odom.pose.pose.position.z = ned_to_enu_tf(2);

  Eigen::Quaterniond ned_to_enu_orientation_tf(msg->q[0],
																							 msg->q[1],
																							 msg->q[2],
																							 msg->q[3]);
  ned_to_enu_orientation_tf = enuToNedOrientation(ned_to_enu_orientation_tf);
  ned_to_enu_orientation_tf = ned_to_enu_orientation_tf.normalized();
  ned_to_enu_orientation_tf.coeffs() *= -1;

  odom.pose.pose.orientation.x = ned_to_enu_orientation_tf.x();
  odom.pose.pose.orientation.y = ned_to_enu_orientation_tf.y();
  odom.pose.pose.orientation.z = ned_to_enu_orientation_tf.z();
  odom.pose.pose.orientation.w = ned_to_enu_orientation_tf.w();

  odom.pose.covariance = {msg->position_variance[0],    0, 0, 0, 0, 0, 0, msg->position_variance[1],    0, 0, 0, 0, 0, 0,
                          msg->position_variance[2],    0, 0, 0, 0, 0, 0, msg->orientation_variance[0], 0, 0, 0, 0, 0, 0,
                          msg->orientation_variance[1], 0, 0, 0, 0, 0, 0, msg->orientation_variance[2]};

  ned_to_enu_tf(0) = msg->velocity[0];
  ned_to_enu_tf(1) = msg->velocity[1];
  ned_to_enu_tf(2) = msg->velocity[2];
  ned_to_enu_tf    = enuToNed(ned_to_enu_tf);
  ned_to_enu_tf    = ned_to_enu_orientation_tf.conjugate().normalized().toRotationMatrix() * ned_to_enu_tf;

  odom.twist.twist.linear.x = ned_to_enu_tf(0);
  odom.twist.twist.linear.y = ned_to_enu_tf(1);
  odom.twist.twist.linear.z = ned_to_enu_tf(2);

  Eigen::Vector3d frd_to_flu;
  frd_to_flu << msg->angular_velocity[0], 
								msg->angular_velocity[1], 
								msg->angular_velocity[2];
  frd_to_flu = frdToFlu(frd_to_flu);

  odom.twist.twist.angular.x = frd_to_flu(0);
  odom.twist.twist.angular.y = frd_to_flu(1);
  odom.twist.twist.angular.z = frd_to_flu(2);

  odom.twist.covariance = {msg->velocity_variance[0], 0, 0, 0, 0, 0, 0, msg->velocity_variance[1], 0, 0, 0, 0, 0, 0,
                           msg->velocity_variance[2], 0, 0, 0, 0, 0, 0, msg->velocity_variance[0], 0, 0, 0, 0, 0, 0,
                           msg->velocity_variance[1], 0, 0, 0, 0, 0, 0, msg->velocity_variance[2]};

  pub_odometry_->publish(odom);
}

// >>>

// subExternalOdometry() <<<
void ApiNode::subExternalOdometry(const nav_msgs::msg::Odometry &msg)
{
  if (!is_active_) {
    return;
  }

  const auto now_us = get_clock()->now().nanoseconds() / 1000;
  if (now_us <= 0 || msg.header.stamp.sec < 0) {
    return;
  }
  const auto sample_us = rclcpp::Time(msg.header.stamp).nanoseconds() / 1000;

  using VehicleOdometry = px4_msgs::msg::VehicleOdometry;
  VehicleOdometry odom{};
  odom.timestamp = now_us;
  odom.timestamp_sample = sample_us > 0 ? sample_us : now_us;
  odom.pose_frame = VehicleOdometry::POSE_FRAME_NED;

  const auto &position = msg.pose.pose.position;
  odom.position = toPx4Vector(enuToNed({position.x, position.y, position.z}));
  const auto &pose_covariance = msg.pose.covariance;
  odom.position_variance = toPx4Vector({pose_covariance[7], pose_covariance[0], pose_covariance[14]});

  const auto &twist = msg.twist.twist;
  const Eigen::Vector3d linear_velocity(twist.linear.x, twist.linear.y, twist.linear.z);
  const Eigen::Vector3d angular_velocity(twist.angular.x, twist.angular.y, twist.angular.z);
  const auto &twist_covariance = msg.twist.covariance;
  const float unknown = std::numeric_limits<float>::quiet_NaN();
  odom.angular_velocity.fill(unknown);

  if (external_odometry_twist_in_world_frame_) {
    odom.velocity_frame = VehicleOdometry::VELOCITY_FRAME_NED;
    odom.velocity = toPx4Vector(enuToNed(linear_velocity));
    odom.velocity_variance =
      toPx4Vector({twist_covariance[7], twist_covariance[0], twist_covariance[14]});
  } else {
    odom.velocity_frame = VehicleOdometry::VELOCITY_FRAME_BODY_FRD;
    odom.velocity = toPx4Vector(frdToFlu(linear_velocity));
    odom.velocity_variance =
      toPx4Vector({twist_covariance[0], twist_covariance[7], twist_covariance[14]});
    odom.angular_velocity = toPx4Vector(frdToFlu(angular_velocity));
  }

  const auto &orientation = msg.pose.pose.orientation;
  const Eigen::Quaterniond flu_to_enu(orientation.w, orientation.x, orientation.y, orientation.z);
  const double orientation_norm = flu_to_enu.norm();
  odom.q.fill(unknown);
  odom.orientation_variance.fill(unknown);
  if (std::isfinite(orientation_norm) && orientation_norm > 1e-6) {
    const Eigen::Quaterniond body_to_world = flu_to_enu.normalized();
    const Eigen::Quaternionf frd_to_ned = enuToNedOrientation(body_to_world).normalized().cast<float>();
    odom.q = {frd_to_ned.w(), frd_to_ned.x(), frd_to_ned.y(), frd_to_ned.z()};

    // ROS pose covariance uses fixed world axes. PX4 reports attitude variance in body FRD.
    const Eigen::Quaterniond enu_to_body_frd = frd_flu_rotation_ * body_to_world.conjugate();
    const Eigen::Matrix3d rotation = enu_to_body_frd.toRotationMatrix();
    const Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> covariance(
      pose_covariance.data());
    const Eigen::Matrix3d attitude_covariance = rotation * covariance.bottomRightCorner<3, 3>() *
      rotation.transpose();
    odom.orientation_variance = toPx4Vector(attitude_covariance.diagonal());

    if (external_odometry_twist_in_world_frame_) {
      odom.angular_velocity = toPx4Vector(enu_to_body_frd * angular_velocity);
    }
  }

  pub_visual_odometry_->publish(odom);
}// >>>

// tmrPubOffboardControlMode() <<<
void ApiNode::tmrPubOffboardControlMode() {
  if (!is_active_) {
    return;
  }

  px4_msgs::msg::OffboardControlMode msg{};

  msg.position          = _offboard_position_;
  msg.velocity          = _offboard_velocity_;
  msg.acceleration      = _offboard_acceleration_;
  msg.attitude          = _offboard_attitude_;
  msg.thrust_and_torque = _offboard_thrust_and_torque_;
  msg.body_rate       	= _offboard_body_rate_;
  msg.direct_actuator 	= _offboard_direct_actuator_;
 
  msg.timestamp = get_clock()->now().nanoseconds() / 1000;

  pub_offboard_control_mode_->publish(msg);
}
// >>>

// tmrPubActuatorMotors() <<<
void ApiNode::tmrPubActuatorMotors() {
  if (!is_active_) {
    return;
  }

	if (!_offboard_direct_actuator_ || !offboard_is_enabled_) {
    return;
  }

	pub_actuator_motors_->publish(actuator_motors_msg_);
}
// >>>

// pubVehicleCommand() <<<
void ApiNode::pubVehicleCommand(int command, float param1, float param2, float param3, float param4, float param5, float param6, float param7) {
  if (!is_active_) {
    return;
  }

  px4_msgs::msg::VehicleCommand msg{};
  msg.param1           = param1;
  msg.param2           = param2;
  msg.param3           = param3;
  msg.param4           = param4;
  msg.param5           = param5;
  msg.param6           = param6;
  msg.param7           = param7;
  msg.command          = command;
  msg.target_system    = target_system_;
  msg.target_component = 1;
  msg.source_system    = 1;
  msg.source_component = 1;
  msg.from_external    = true;
  msg.timestamp        = get_clock()->now().nanoseconds() / 1000;
  pub_vehicle_command_->publish(msg);
}
// >>>

// srvArm() <<<
void ApiNode::srvArm([[maybe_unused]] const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                     [[maybe_unused]] std::shared_ptr<std_srvs::srv::Trigger::Response>      response) {
  if (!is_active_) {
    return;
  }

  pubVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
  pubVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);

  response->success = true;
  response->message = "arm requested success";
}
// >>>

// srvDisarm() <<<
void ApiNode::srvDisarm([[maybe_unused]] const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                        [[maybe_unused]] std::shared_ptr<std_srvs::srv::Trigger::Response>      response) {
  if (!is_active_) {
    return;
  }

  pubVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0);

  response->success = true;
  response->message = "disarm requested success";
}
// >>>

// enuToNed() <<<
Eigen::Vector3d ApiNode::enuToNed(Eigen::Vector3d p) {
  return ned_enu_reflection_xy_ * (ned_enu_reflection_z_ * p);
}
// >>>

// frdToFlu() <<<
Eigen::Vector3d ApiNode::frdToFlu(Eigen::Vector3d p) {
  return frd_flu_affine_ * p;
}
// >>>

// enuToOrientation() <<<
Eigen::Quaterniond ApiNode::enuToNedOrientation(Eigen::Quaterniond q) {
  return (ned_enu_quaternion_rotation_ * q) * frd_flu_rotation_;
}
// >>>
} // namespace laser_usv_px4_api

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(laser_usv_px4_api::ApiNode)
