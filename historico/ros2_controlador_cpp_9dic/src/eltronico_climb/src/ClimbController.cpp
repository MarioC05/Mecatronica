#include "eltronico_climb/ClimbController.hpp"
#include "eltronico_climb/GearTransmission.hpp"
#include "eltronico_climb/GazeboFeedback.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>

namespace eltronico_climb
{
namespace
{

constexpr std::array<const char *, JOINT_COUNT> JOINT_NAMES = {{
  "hip_left", "knee_left", "hip_right", "knee_right", "front_pitch"
}};

constexpr double CONTACT_AGE_S = 0.5;
constexpr double STATE_AGE_S = 0.5;

bool recent(const rclcpp::Time & now, const rclcpp::Time & time, double maximum_age)
{
  const double age = (now - time).seconds();
  return age >= 0.0 && age < maximum_age;
}

bool recent_stamp(const rclcpp::Time & now, const rclcpp::Time & stamp)
{
  return stamp.nanoseconds() == 0 || recent(now, stamp, STATE_AGE_S);
}

}  // namespace

ClimbController::ClimbController()
: LifecycleNode("eltronico_climb")
{
  rcl_interfaces::msg::ParameterDescriptor startup_only;
  startup_only.read_only = true;
  declare_parameter<double>("frequency", 50.0, startup_only);
  declare_parameter<std::string>("behavior", "idle");
  declare_parameter<int>("step_number", 1, startup_only);
  declare_parameter<double>("stair_origin_x", 0.10, startup_only);
  declare_parameter<double>("joint_speed_deg_s", 13.0, startup_only);
  // Geometria solo para diagnostico; no condiciona las ordenes.
  // Activar solo al experimentar en Gazebo, jamás como sustituto en hardware real.
  declare_parameter<bool>("climb_allow_geometric_clearance", false);
  parameter_validator_ = add_on_set_parameters_callback(
    std::bind(&ClimbController::validate_parameters, this, std::placeholders::_1));
  parameter_observer_ = add_post_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & parameters) {
      parameters_dirty_ = true;
      for (const auto & parameter : parameters) {
        if (parameter.get_name() == "behavior") behavior_dirty_ = true;
      }
    });
}

rcl_interfaces::msg::SetParametersResult ClimbController::validate_parameters(
  const std::vector<rclcpp::Parameter> & parameters) const
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & parameter : parameters) {
    const auto & name = parameter.get_name();
    if (name == "behavior") {
      Behavior parsed;
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING ||
          !parse_behavior(parameter.as_string(), parsed)) {
        result.successful = false;
        result.reason = "behavior: idle, retract_front, extend_front, advance, lift_legs o movimiento_eficiente";
        return result;
      }
      if (core_.faulted() && parsed != Behavior::IDLE) {
        result.successful = false;
        result.reason = "Fallo retenido: solicitar idle y esperar el rearme";
        return result;
      }
    }
  }
  return result;
}

ClimbController::CallbackReturn ClimbController::on_configure(const rclcpp_lifecycle::State &)
{
  get_parameter("frequency", frequency_);
  get_parameter("step_number", step_number_);
  get_parameter("stair_origin_x", stair_origin_x_);
  if (!std::isfinite(stair_origin_x_)) {
    RCLCPP_ERROR(get_logger(), "stair_origin_x no válido");
    return CallbackReturn::FAILURE;
  }
  get_parameter("climb_allow_geometric_clearance", geometric_clearance_);
  core_ = ControlCore{};
  if (!get_parameter("use_sim_time").as_bool()) {
    RCLCPP_ERROR(get_logger(), "Control manual de ensayo reservado a Gazebo");
    return CallbackReturn::FAILURE;
  }
  if (!core_.set_joint_speed(get_parameter("joint_speed_deg_s").as_double())) {
    RCLCPP_ERROR(get_logger(), "joint_speed_deg_s debe ser positivo y <=13");
    return CallbackReturn::FAILURE;
  }
  if (!std::isfinite(frequency_) || frequency_ < 1.0 || frequency_ > 240.0 || step_number_ < 1 || step_number_ > 11) {
    RCLCPP_ERROR(get_logger(), "Frecuencia [1,240] Hz y peldaño [1,11] obligatorios");
    return CallbackReturn::FAILURE;
  }

  core_.set_behavior(Behavior::IDLE);
  feedback_ = Feedback{};
  have_joints_ = false;
  have_odom_ = false;
  have_left_contact_ = false;
  have_right_contact_ = false;
  have_command_ = false;
  have_pose_quaternion_ = false;
  started_clock_ = false;
  warned_missing_ = false;
  warned_fault_ = false;
  previous_tick_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  requested_behavior_ = "idle";
  last_requested_behavior_ = "idle";
  parameters_dirty_ = true;
  last_reported_detail_.clear();

  command_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
    "/forward_position_controller/commands", rclcpp::QoS(10).reliable());
  const auto sensor_qos = rclcpp::SensorDataQoS();
  joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", sensor_qos,
    std::bind(&ClimbController::joint_state_callback, this, std::placeholders::_1));
  odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
    "/eltronico/odom", sensor_qos,
    std::bind(&ClimbController::odom_callback, this, std::placeholders::_1));
  contact_left_subscription_ = create_subscription<ros_gz_interfaces::msg::Contacts>(
    "/eltronico/caster_left/contacts", sensor_qos,
    [this](ros_gz_interfaces::msg::Contacts::ConstSharedPtr msg) {contact_callback(msg, true);});
  contact_right_subscription_ = create_subscription<ros_gz_interfaces::msg::Contacts>(
    "/eltronico/caster_right/contacts", sensor_qos,
    [this](ros_gz_interfaces::msg::Contacts::ConstSharedPtr msg) {contact_callback(msg, false);});

  RCLCPP_INFO(get_logger(), "Configurado: %.1f Hz, peldaño %d, x=%.3f m, z=%.3f m",
              frequency_, step_number_, stair_origin_x_ + gazebo_feedback::STEP_EDGES[step_number_-1], gazebo_feedback::STEP_TOPS[step_number_-1]);
  if (geometric_clearance_) {
    RCLCPP_WARN(get_logger(),
      "Proximidad estimada por geometría: SOLO PARA SIMULACIÓN; no equivale a detección de colisión");
  }
  return CallbackReturn::SUCCESS;
}

ClimbController::CallbackReturn ClimbController::on_activate(const rclcpp_lifecycle::State &)
{
  if (!command_publisher_) return CallbackReturn::FAILURE;
  command_publisher_->on_activate();
  set_parameter(rclcpp::Parameter("behavior", "idle"));
  requested_behavior_ = "idle";
  last_requested_behavior_ = "idle";
  parameters_dirty_ = true;
  core_.set_behavior(Behavior::IDLE);
  previous_tick_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / frequency_));
  timer_ = create_wall_timer(period, std::bind(&ClimbController::control_cycle, this));
  RCLCPP_INFO(get_logger(), "ACTIVE en IDLE. Ordenes: idle, retract_front, extend_front, advance, lift_legs, movimiento_eficiente");
  return CallbackReturn::SUCCESS;
}

void ClimbController::publish_command(const JointArray & targets)
{
  if (!command_publisher_ || !command_publisher_->is_activated()) return;
  const auto actuators = actuator_targets(targets);
  if (!std::all_of(actuators.begin(), actuators.end(), [](double q) {return std::isfinite(q);})) {
    RCLCPP_ERROR(get_logger(), "Consigna no finita rechazada");
    return;
  }
  std_msgs::msg::Float64MultiArray msg;
  msg.data.assign(actuators.begin(), actuators.end());
  command_publisher_->publish(msg);
  last_command_ = targets;
  have_command_ = true;
}

void ClimbController::publish_hold()
{
  const auto now = get_clock()->now();
  if (have_joints_ && recent(now, last_joint_time_, STATE_AGE_S) &&
      recent_stamp(now, joint_stamp_)) {
    publish_command(feedback_.joints_rad);
  } else if (have_command_) {
    publish_command(last_command_);
  }
}

void ClimbController::stop_control()
{
  timer_.reset();
  publish_hold();
  if (command_publisher_ && command_publisher_->is_activated()) {
    command_publisher_->on_deactivate();
  }
  core_.set_behavior(Behavior::IDLE);
}

void ClimbController::release_resources()
{
  joint_subscription_.reset();
  odom_subscription_.reset();
  contact_left_subscription_.reset();
  contact_right_subscription_.reset();
  command_publisher_.reset();
  core_ = ControlCore{};
  feedback_ = Feedback{};
  have_joints_ = have_odom_ = have_command_ = false;
  have_left_contact_ = have_right_contact_ = have_pose_quaternion_ = false;
}

ClimbController::CallbackReturn ClimbController::on_deactivate(const rclcpp_lifecycle::State &)
{
  stop_control();
  set_parameter(rclcpp::Parameter("behavior", "idle"));
  requested_behavior_ = last_requested_behavior_ = "idle";
  RCLCPP_INFO(get_logger(), "INACTIVE: control detenido; publisher desactivado");
  return CallbackReturn::SUCCESS;
}

ClimbController::CallbackReturn ClimbController::on_cleanup(const rclcpp_lifecycle::State &)
{
  stop_control();
  release_resources();
  return CallbackReturn::SUCCESS;
}

ClimbController::CallbackReturn ClimbController::on_shutdown(const rclcpp_lifecycle::State &)
{
  stop_control();
  release_resources();
  return CallbackReturn::SUCCESS;
}

ClimbController::CallbackReturn ClimbController::on_error(const rclcpp_lifecycle::State &)
{
  stop_control();
  release_resources();
  RCLCPP_ERROR(get_logger(), "Error de lifecycle: control detenido");
  return CallbackReturn::SUCCESS;
}

void ClimbController::joint_state_callback(sensor_msgs::msg::JointState::ConstSharedPtr msg)
{
  if (msg->name.size() != msg->position.size() || msg->header.stamp.sec < 0) return;
  JointArray received{};
  std::array<bool, JOINT_COUNT> found{};
  for (std::size_t i = 0; i < msg->name.size(); ++i) {
    for (std::size_t j = 0; j < JOINT_COUNT; ++j) {
      if (msg->name[i] == JOINT_NAMES[j]) {
        received[j] = msg->position[i];
        found[j] = true;
      }
    }
  }
  if (std::all_of(found.begin(), found.end(), [](bool value) {return value;})) {
    if (!std::all_of(received.begin(), received.end(), [](double q) {return std::isfinite(q);})) {
      have_joints_ = false;
      return;
    }
    feedback_.joints_rad = received;
    feedback_.joints_valid = true;
    last_joint_time_ = get_clock()->now();
    joint_stamp_ = rclcpp::Time(msg->header.stamp, RCL_ROS_TIME);
    have_joints_ = true;
  }
}

void ClimbController::odom_callback(nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  const auto & p = msg->pose.pose.position;
  const auto & q = msg->pose.pose.orientation;
  if (msg->header.stamp.sec < 0 || !std::isfinite(p.x) || !std::isfinite(p.z) ||
      !std::isfinite(q.x) || !std::isfinite(q.y) ||
      !std::isfinite(q.z) || !std::isfinite(q.w) ||
      !std::isfinite(msg->twist.twist.angular.z)) {
    have_odom_ = have_pose_quaternion_ = false;
    return;
  }
  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(norm) || norm < 1e-12) {
    have_odom_ = have_pose_quaternion_ = false;
    return;
  }
  quaternion_xyzw_ = {{q.x / norm, q.y / norm, q.z / norm, q.w / norm}};
  const auto rpy = gazebo_feedback::to_rpy(quaternion_xyzw_);
  feedback_.roll_rad = rpy[0];
  feedback_.pitch_rad = rpy[1];
  feedback_.yaw_rad = rpy[2];
  feedback_.yaw_rate_rad_s = msg->twist.twist.angular.z;
  feedback_.x_m = p.x;
  feedback_.z_m = p.z;
  feedback_.imu_valid = true;
  feedback_.pose_valid = true;
  last_odom_time_ = get_clock()->now();
  odom_stamp_ = rclcpp::Time(msg->header.stamp, RCL_ROS_TIME);
  have_odom_ = true;
  have_pose_quaternion_ = true;
}

void ClimbController::contact_callback(
  ros_gz_interfaces::msg::Contacts::ConstSharedPtr msg, bool left)
{
  const bool supported = gazebo_feedback::is_stair_contact(*msg, gazebo_feedback::STEP_TOPS[step_number_-1]);
  if (left) {
    last_left_contact_ = supported;
    last_left_contact_time_ = get_clock()->now();
    have_left_contact_ = true;
  } else {
    last_right_contact_ = supported;
    last_right_contact_time_ = get_clock()->now();
    have_right_contact_ = true;
  }
}

void ClimbController::update_geometry()
{
  if (!have_pose_quaternion_ || !have_joints_) return;
  gazebo_feedback::update_geometry(feedback_, quaternion_xyzw_, step_number_, stair_origin_x_, geometric_clearance_);
}

void ClimbController::control_cycle()
{
  const auto now = get_clock()->now();
  if (now.nanoseconds() <= 0) {
    if (previous_tick_.nanoseconds() > 0) {
      previous_tick_ = now;
      have_joints_ = have_odom_ = have_pose_quaternion_ = false;
      have_left_contact_ = have_right_contact_ = false;
      refresh_feedback(now);
      process_command(core_.interrupt("Reinicio de /clock", feedback_));
    }
    if (!started_clock_) {
      RCLCPP_WARN(get_logger(), "Esperando /clock; no se mandan consignas de marcha");
      started_clock_ = true;
    }
    return;
  }
  if (previous_tick_.nanoseconds() <= 0) {
    previous_tick_ = now;
    return;
  }
  const double dt = (now - previous_tick_).seconds();
  previous_tick_ = now;
  if (dt == 0.0) return;  // Pausa de Gazebo: no avanzar la fase.
  if (dt < 0.0 || dt > 0.2) {
    if (dt < 0.0) {
      have_joints_ = have_odom_ = have_pose_quaternion_ = false;
      have_left_contact_ = have_right_contact_ = false;
    }
    refresh_feedback(now);
    process_command(core_.interrupt("Discontinuidad del reloj de control", feedback_));
    return;
  }

  update_parameters();
  if (!get_parameter("use_sim_time").as_bool()) {
    process_command(core_.interrupt("Modo manual fuera de simulacion", feedback_));
    return;
  }
  refresh_feedback(now);
  update_behavior();
  process_command(core_.step(dt, feedback_));
  if (core_.behavior() != Behavior::IDLE) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "MANUAL %s | x=%.3f z=%.3f | distancia rueda=%.3f m | motor=%.3f m (valido=%d) | contactos validos=%d izq=%d der=%d | mensajes recientes I/D=%d/%d | hueco vertical I/D=%.3f/%.3f m | geometria=%d | roll=%.1f pitch=%.1f yaw=%.1f | q[deg]=%.1f %.1f %.1f %.1f %.1f",
      to_string(core_.behavior()), feedback_.x_m, feedback_.z_m, feedback_.edge_clearance_m,
      feedback_.knee_motor_clearance_m, feedback_.knee_motor_clearance_valid,
      feedback_.supports_valid, feedback_.caster_left_on_step, feedback_.caster_right_on_step,
      have_left_contact_ && recent(now, last_left_contact_time_, CONTACT_AGE_S),
      have_right_contact_ && recent(now, last_right_contact_time_, CONTACT_AGE_S),
      feedback_.caster_left_gap_m, feedback_.caster_right_gap_m, feedback_.both_casters_above_step,
      feedback_.roll_rad / DEG, feedback_.pitch_rad / DEG, feedback_.yaw_rad / DEG,
      feedback_.joints_rad[0] / DEG, feedback_.joints_rad[1] / DEG,
      feedback_.joints_rad[2] / DEG, feedback_.joints_rad[3] / DEG,
      feedback_.joints_rad[4] / DEG);
  }
}

void ClimbController::update_parameters()
{
  if (!parameters_dirty_) return;
  parameters_dirty_ = false;
  bool next_geometry_flag = geometric_clearance_;
  get_parameter("climb_allow_geometric_clearance", next_geometry_flag);
  if (next_geometry_flag != geometric_clearance_) {
    geometric_clearance_ = next_geometry_flag;
    RCLCPP_WARN(get_logger(), "Estimación de proximidad por geometría %s (SOLO simulación)",
                geometric_clearance_ ? "habilitada" : "deshabilitada");
  }
  get_parameter("behavior", requested_behavior_);
}

void ClimbController::refresh_feedback(const rclcpp::Time & now)
{
  const bool joints_recent = have_joints_ && recent(now, last_joint_time_, STATE_AGE_S) &&
    recent_stamp(now, joint_stamp_);
  const bool odom_recent = have_odom_ && recent(now, last_odom_time_, STATE_AGE_S) &&
    recent_stamp(now, odom_stamp_);
  feedback_.joints_valid = joints_recent;
  feedback_.imu_valid = odom_recent;
  feedback_.pose_valid = odom_recent;
  feedback_.supports_valid = have_left_contact_ && have_right_contact_ &&
    recent(now, last_left_contact_time_, CONTACT_AGE_S) &&
    recent(now, last_right_contact_time_, CONTACT_AGE_S);
  feedback_.caster_left_on_step = feedback_.supports_valid && last_left_contact_;
  feedback_.caster_right_on_step = feedback_.supports_valid && last_right_contact_;
  if (joints_recent && odom_recent) {
    update_geometry();
  } else {
    feedback_.both_casters_above_step = false;
    feedback_.edge_clearance_m = 1e6;
    feedback_.caster_left_gap_m = feedback_.caster_right_gap_m = 1e6;
    feedback_.knee_motor_clearance_valid = false;
  }
}

void ClimbController::update_behavior()
{
  const auto & requested = requested_behavior_;
  if (behavior_dirty_ || requested != last_requested_behavior_) {
    behavior_dirty_ = false;
    last_requested_behavior_ = requested;
    Behavior next;
    if (!parse_behavior(requested, next)) {
      RCLCPP_ERROR(get_logger(), "Modo desconocido: %s", requested.c_str());
      process_command(core_.interrupt("Modo desconocido", feedback_));
    } else if (!core_.set_behavior(next)) {
      RCLCPP_ERROR(get_logger(), "Fallo retenido: cambiar behavior a idle para resetear: %s",
                   core_.fault_reason().c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Comportamiento: %s", to_string(core_.behavior()));
      last_reported_detail_.clear();
      warned_missing_ = false;
      warned_fault_ = false;
    }
  }
}

void ClimbController::process_command(const Command & cmd)
{
  if (cmd.valid) publish_command(cmd.target_rad);
  else if (core_.behavior() != Behavior::IDLE || core_.faulted()) publish_hold();
  if (!cmd.valid && core_.behavior() != Behavior::IDLE && !warned_missing_) {
    RCLCPP_WARN(get_logger(), "Sin movimiento: %s", cmd.detail.c_str());
    warned_missing_ = true;
  }
  if (cmd.valid) warned_missing_ = false;
  if (core_.faulted() && !warned_fault_) {
    RCLCPP_ERROR(get_logger(), "PARADA: %s. Para rearmar: behavior idle",
                 core_.fault_reason().c_str());
    warned_fault_ = true;
  }
  if (cmd.valid && cmd.detail != last_reported_detail_) {
    last_reported_detail_ = cmd.detail;
    RCLCPP_INFO(get_logger(), "%s", cmd.detail.c_str());
  }
}

}  // namespace eltronico_climb
