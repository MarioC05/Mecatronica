#ifndef ELTRONICO_CLIMB__ELTRONICO_HPP_
#define ELTRONICO_CLIMB__ELTRONICO_HPP_

#include <array>
#include <string>
#include <vector>

#include "eltronico_climb/ControlCore.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros_gz_interfaces/msg/contacts.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace eltronico_climb
{

class ClimbController : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit ClimbController();
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State &) override;

private:
  void joint_state_callback(sensor_msgs::msg::JointState::ConstSharedPtr message);
  void odom_callback(nav_msgs::msg::Odometry::ConstSharedPtr message);
  void contact_callback(ros_gz_interfaces::msg::Contacts::ConstSharedPtr message, bool left);
  void update_geometry();
  void control_cycle();
  void update_parameters();
  void refresh_feedback(const rclcpp::Time & now);
  void update_behavior();
  void process_command(const Command & cmd);
  void stop_control();
  void release_resources();
  rcl_interfaces::msg::SetParametersResult validate_parameters(
    const std::vector<rclcpp::Parameter> & parameters) const;
  void publish_command(const JointArray & target);
  void publish_hold();

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr command_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Subscription<ros_gz_interfaces::msg::Contacts>::SharedPtr contact_left_subscription_;
  rclcpp::Subscription<ros_gz_interfaces::msg::Contacts>::SharedPtr contact_right_subscription_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_validator_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr parameter_observer_;
  ControlCore core_;
  Feedback feedback_;
  double frequency_ = 50.0;
  int step_number_ = 1;
  double stair_origin_x_ = 0.10;
  bool geometric_clearance_ = false;
  bool parameters_dirty_ = true;
  bool behavior_dirty_ = false;
  bool have_pose_quaternion_ = false;
  bool started_clock_ = false;
  bool warned_missing_ = false;
  bool warned_fault_ = false;
  bool have_joints_ = false;
  bool have_odom_ = false;
  bool have_left_contact_ = false;
  bool have_right_contact_ = false;
  bool last_left_contact_ = false;
  bool last_right_contact_ = false;
  bool have_command_ = false;
  JointArray last_command_{};
  std::array<double, 4> quaternion_xyzw_{{0.0, 0.0, 0.0, 1.0}};
  rclcpp::Time previous_tick_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_joint_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time joint_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_left_contact_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_right_contact_time_{0, 0, RCL_ROS_TIME};
  std::string requested_behavior_ = "idle";
  std::string last_requested_behavior_ = "idle";
  std::string last_reported_detail_;
};

}  // namespace eltronico_climb

#endif  // ELTRONICO_CLIMB__ELTRONICO_HPP_
