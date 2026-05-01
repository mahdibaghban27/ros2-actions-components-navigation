#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/exceptions.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"

#include "rt2_navigation_interfaces/action/navigate_to_pose.hpp"

using namespace std::chrono_literals;

namespace rt2_navigation_assignment
{

class NavigationActionServer : public rclcpp::Node
{
public:
  using NavigateToPose = rt2_navigation_interfaces::action::NavigateToPose;
  using GoalHandleNavigateToPose = rclcpp_action::ServerGoalHandle<NavigateToPose>;

  explicit NavigationActionServer(const rclcpp::NodeOptions & options)
  : Node("navigation_action_server", options)
  {
    // Parameters keep the component reusable and easy to tune from launch/load commands.
    action_name_ = this->declare_parameter<std::string>("action_name", "navigate_to_pose");
    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/odom");
    cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");

    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
    target_frame_ = this->declare_parameter<std::string>("target_frame", "navigation_goal");

    publish_odom_tf_ = this->declare_parameter<bool>("publish_odom_tf", true);
    control_frequency_ = this->declare_parameter<double>("control_frequency", 20.0);

    linear_gain_ = this->declare_parameter<double>("linear_gain", 0.26);
    angular_gain_ = this->declare_parameter<double>("angular_gain", 0.32);
    yaw_gain_ = this->declare_parameter<double>("yaw_gain", 0.22);

    max_linear_speed_ = this->declare_parameter<double>("max_linear_speed", 0.16);
    max_angular_speed_ = this->declare_parameter<double>("max_angular_speed", 0.14);

    xy_tolerance_ = this->declare_parameter<double>("xy_tolerance", 0.20);
    yaw_tolerance_ = this->declare_parameter<double>("yaw_tolerance", 0.30);
    rotate_in_place_threshold_ = this->declare_parameter<double>("rotate_in_place_threshold", 0.50);
    heading_tolerance_ = this->declare_parameter<double>("heading_tolerance", 0.12);

    // Reentrant callback group allows the action execution, odometry callback, and component container to work together.
    action_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

    rclcpp::SubscriptionOptions odom_options;
    odom_options.callback_group = action_callback_group_;

    // The robot pose is read from odometry, as required by the assignment setup.
    odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(),
      std::bind(&NavigationActionServer::odom_callback, this, std::placeholders::_1),
      odom_options);

    // Velocity commands are sent to the robot through /cmd_vel.
    cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);

    // tf2 broadcaster/listener are used to create and read frames during navigation.
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Action server receives x, y, theta goals from the client/UI component.
    action_server_ = rclcpp_action::create_server<NavigateToPose>(
      this,
      action_name_,
      std::bind(&NavigationActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&NavigationActionServer::handle_cancel, this, std::placeholders::_1),
      std::bind(&NavigationActionServer::handle_accepted, this, std::placeholders::_1),
      rcl_action_server_get_default_options(),
      action_callback_group_);

    RCLCPP_INFO(this->get_logger(), "Navigation action server ready on '%s'", action_name_.c_str());
    RCLCPP_INFO(this->get_logger(), "Listening to %s and publishing to %s", odom_topic_.c_str(), cmd_vel_topic_.c_str());
  }

private:
  // The controller is split into clear phases: face the goal, drive to it, then align final theta.
  enum class NavigationPhase
  {
    TURN_TO_GOAL,
    DRIVE_TO_GOAL,
    ALIGN_FINAL_ORIENTATION
  };

  static double normalize_angle(double angle)
  {
    constexpr double pi = 3.14159265358979323846;
    while (angle > pi) {
      angle -= 2.0 * pi;
    }
    while (angle < -pi) {
      angle += 2.0 * pi;
    }
    return angle;
  }

  static double clamp(double value, double min_value, double max_value)
  {
    return std::max(min_value, std::min(value, max_value));
  }

  static double safe_stamp_seconds(const builtin_interfaces::msg::Time & stamp)
  {
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      latest_odom_ = *msg;
      odom_received_ = true;

      if (!msg->header.frame_id.empty()) {
        odom_frame_ = msg->header.frame_id;
      }
      if (!msg->child_frame_id.empty()) {
        base_frame_ = msg->child_frame_id;
      }
    }

    // The odom -> base transform connects the robot pose to the tf2 tree.
    if (publish_odom_tf_) {
      publish_odom_transform(*msg);
    }
  }

  void publish_odom_transform(const nav_msgs::msg::Odometry & odom_msg)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = odom_msg.header.stamp;
    if (safe_stamp_seconds(transform.header.stamp) <= 0.0) {
      transform.header.stamp = this->now();
    }

    transform.header.frame_id = odom_frame_;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = odom_msg.pose.pose.position.x;
    transform.transform.translation.y = odom_msg.pose.pose.position.y;
    transform.transform.translation.z = odom_msg.pose.pose.position.z;
    transform.transform.rotation = odom_msg.pose.pose.orientation;

    tf_broadcaster_->sendTransform(transform);
  }

  void publish_target_transform(const NavigateToPose::Goal & goal)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = this->now();
    transform.header.frame_id = odom_frame_;
    transform.child_frame_id = target_frame_;

    transform.transform.translation.x = goal.x;
    transform.transform.translation.y = goal.y;
    transform.transform.translation.z = 0.0;

    // Convert the requested final theta into a quaternion for the target frame.
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, goal.theta);
    q.normalize();

    transform.transform.rotation.x = q.x();
    transform.transform.rotation.y = q.y();
    transform.transform.rotation.z = q.z();
    transform.transform.rotation.w = q.w();

    tf_broadcaster_->sendTransform(transform);
  }

  nav_msgs::msg::Odometry get_latest_odom()
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    return latest_odom_;
  }

  bool has_odom()
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    return odom_received_;
  }

  void publish_zero_velocity()
  {
    geometry_msgs::msg::Twist stop_msg;
    cmd_vel_publisher_->publish(stop_msg);
  }

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const NavigateToPose::Goal> goal)
  {
    if (!std::isfinite(goal->x) || !std::isfinite(goal->y) || !std::isfinite(goal->theta)) {
      RCLCPP_WARN(this->get_logger(), "Rejected goal with non-finite values");
      return rclcpp_action::GoalResponse::REJECT;
    }

    std::lock_guard<std::mutex> lock(goal_mutex_);
    if (goal_running_) {
      RCLCPP_WARN(this->get_logger(), "Rejected goal: another target is still active");
      return rclcpp_action::GoalResponse::REJECT;
    }
    goal_running_ = true;

    RCLCPP_INFO(
      this->get_logger(), "Received goal request: x=%.3f y=%.3f theta=%.3f",
      goal->x, goal->y, goal->theta);

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandleNavigateToPose> goal_handle)
  {
    (void)goal_handle;
    RCLCPP_WARN(this->get_logger(), "Received cancel request");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleNavigateToPose> goal_handle)
  {
    // Run the action execution in its own thread so the component container remains responsive.
    std::thread execute_thread(
      std::bind(&NavigationActionServer::execute, this, std::placeholders::_1),
      goal_handle);
    execute_thread.detach();
  }

  void finish_goal_state()
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    goal_running_ = false;
  }

  bool wait_for_first_odom(
    const std::shared_ptr<GoalHandleNavigateToPose> goal_handle,
    const std::shared_ptr<NavigateToPose::Result> result)
  {
    rclcpp::Rate wait_rate(10.0);
    const auto start_time = std::chrono::steady_clock::now();

    // A goal cannot be executed safely until the first odometry message arrives.
    while (rclcpp::ok() && !has_odom()) {
      if (goal_handle->is_canceling()) {
        publish_zero_velocity();
        result->success = false;
        result->message = "Goal cancelled before odometry was available";
        goal_handle->canceled(result);
        finish_goal_state();
        return false;
      }

      const auto elapsed = std::chrono::steady_clock::now() - start_time;
      if (elapsed > std::chrono::seconds(8)) {
        publish_zero_velocity();
        result->success = false;
        result->message = "No odometry received on " + odom_topic_;
        goal_handle->abort(result);
        finish_goal_state();
        return false;
      }

      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Waiting for odometry on %s...", odom_topic_.c_str());
      wait_rate.sleep();
    }

    return true;
  }

  void fill_final_pose(const std::shared_ptr<NavigateToPose::Result> result)
  {
    const auto odom = get_latest_odom();
    result->final_x = odom.pose.pose.position.x;
    result->final_y = odom.pose.pose.position.y;
    result->final_theta = tf2::getYaw(odom.pose.pose.orientation);
  }

  void execute(const std::shared_ptr<GoalHandleNavigateToPose> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<NavigateToPose::Feedback>();
    auto result = std::make_shared<NavigateToPose::Result>();

    RCLCPP_INFO(this->get_logger(), "Executing navigation goal...");

    if (!wait_for_first_odom(goal_handle, result)) {
      return;
    }

    NavigationPhase phase = NavigationPhase::TURN_TO_GOAL;
    rclcpp::Rate loop_rate(control_frequency_);

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        publish_zero_velocity();
        fill_final_pose(result);
        result->success = false;
        result->message = "Navigation goal cancelled";
        goal_handle->canceled(result);
        RCLCPP_WARN(this->get_logger(), "Goal cancelled by the client");
        finish_goal_state();
        return;
      }

      // Publish the target as a tf2 frame so it can be transformed into the robot frame.
      publish_target_transform(*goal);

      geometry_msgs::msg::TransformStamped target_in_robot_frame;
      try {
        target_in_robot_frame = tf_buffer_->lookupTransform(
          base_frame_, target_frame_, tf2::TimePointZero, 50ms);
      } catch (const tf2::TransformException & ex) {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Could not transform %s to %s: %s",
          target_frame_.c_str(), base_frame_.c_str(), ex.what());
        loop_rate.sleep();
        continue;
      }

      const auto odom = get_latest_odom();
      const double current_x = odom.pose.pose.position.x;
      const double current_y = odom.pose.pose.position.y;
      const double current_theta = tf2::getYaw(odom.pose.pose.orientation);

      // In the robot frame, dx/dy directly describe where the target is relative to the robot.
      const double dx_robot = target_in_robot_frame.transform.translation.x;
      const double dy_robot = target_in_robot_frame.transform.translation.y;
      const double distance = std::hypot(dx_robot, dy_robot);
      const double heading_error = normalize_angle(std::atan2(dy_robot, dx_robot));
      const double yaw_error = normalize_angle(goal->theta - current_theta);

      feedback->current_x = current_x;
      feedback->current_y = current_y;
      feedback->current_theta = current_theta;
      feedback->distance_to_goal = distance;
      feedback->heading_error = heading_error;
      feedback->yaw_error = yaw_error;
      goal_handle->publish_feedback(feedback);

      geometry_msgs::msg::Twist cmd;

      // Once the robot reaches x,y, it stops translating and only aligns theta.
      if (phase != NavigationPhase::ALIGN_FINAL_ORIENTATION && distance <= xy_tolerance_) {
        phase = NavigationPhase::ALIGN_FINAL_ORIENTATION;
        publish_zero_velocity();
        RCLCPP_INFO(this->get_logger(), "Target x,y reached. Aligning final orientation...");
      }

      if (phase == NavigationPhase::TURN_TO_GOAL) {
        cmd.linear.x = 0.0;

        if (std::fabs(heading_error) > heading_tolerance_) {
          cmd.angular.z = clamp(
            angular_gain_ * heading_error,
            -max_angular_speed_,
            max_angular_speed_);
        } else {
          cmd.angular.z = 0.0;
          phase = NavigationPhase::DRIVE_TO_GOAL;
          RCLCPP_INFO(this->get_logger(), "Robot is facing the target. Driving to x,y...");
        }
      } else if (phase == NavigationPhase::DRIVE_TO_GOAL) {
        if (std::fabs(heading_error) > rotate_in_place_threshold_) {
          cmd.linear.x = 0.0;
          cmd.angular.z = clamp(
            angular_gain_ * heading_error,
            -max_angular_speed_,
            max_angular_speed_);

          phase = NavigationPhase::TURN_TO_GOAL;
          RCLCPP_INFO(this->get_logger(), "Heading error too large. Turning to target again...");
        } else {
          cmd.linear.x = clamp(
            linear_gain_ * distance,
            0.0,
            max_linear_speed_);

          cmd.angular.z = clamp(
            angular_gain_ * heading_error,
            -max_angular_speed_,
            max_angular_speed_);
        }
      } else {
        cmd.linear.x = 0.0;

        if (std::fabs(yaw_error) > yaw_tolerance_) {
          cmd.angular.z = clamp(
            yaw_gain_ * yaw_error,
            -max_angular_speed_,
            max_angular_speed_);
        } else {
          publish_zero_velocity();
          fill_final_pose(result);
          result->success = true;
          result->message = "Target reached";
          goal_handle->succeed(result);
          RCLCPP_INFO(this->get_logger(), "Goal reached");
          finish_goal_state();
          return;
        }
      }

      cmd_vel_publisher_->publish(cmd);
      loop_rate.sleep();
    }

    publish_zero_velocity();
    fill_final_pose(result);
    result->success = false;
    result->message = "ROS was shut down before the goal finished";
    goal_handle->abort(result);
    finish_goal_state();
  }

  std::string action_name_;
  std::string odom_topic_;
  std::string cmd_vel_topic_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string target_frame_;

  bool publish_odom_tf_;
  double control_frequency_;
  double linear_gain_;
  double angular_gain_;
  double yaw_gain_;
  double max_linear_speed_;
  double max_angular_speed_;
  double xy_tolerance_;
  double yaw_tolerance_;
  double rotate_in_place_threshold_;
  double heading_tolerance_;

  bool odom_received_{false};
  bool goal_running_{false};
  nav_msgs::msg::Odometry latest_odom_;

  std::mutex odom_mutex_;
  std::mutex goal_mutex_;

  rclcpp::CallbackGroup::SharedPtr action_callback_group_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
  rclcpp_action::Server<NavigateToPose>::SharedPtr action_server_;

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace rt2_navigation_assignment

RCLCPP_COMPONENTS_REGISTER_NODE(rt2_navigation_assignment::NavigationActionServer)