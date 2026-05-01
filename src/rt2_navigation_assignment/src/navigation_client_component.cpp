#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include <sys/select.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_components/register_node_macro.hpp"

#include "rt2_navigation_interfaces/action/navigate_to_pose.hpp"

using namespace std::chrono_literals;

namespace rt2_navigation_assignment
{

class NavigationClientComponent : public rclcpp::Node
{
public:
  using NavigateToPose = rt2_navigation_interfaces::action::NavigateToPose;
  using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  explicit NavigationClientComponent(const rclcpp::NodeOptions & options)
  : Node("navigation_user_interface", options)
  {
    action_name_ = this->declare_parameter<std::string>("action_name", "navigate_to_pose");

    // Action client used by the keyboard UI to communicate with the navigation action server.
    action_client_ = rclcpp_action::create_client<NavigateToPose>(this, action_name_);

    RCLCPP_INFO(this->get_logger(), "Action client + keyboard UI component ready");
    RCLCPP_INFO(this->get_logger(), "Waiting for the action server named '%s'", action_name_.c_str());

    // The UI runs in a separate thread so keyboard input does not block ROS callbacks.
    start_keyboard_thread();
  }

  ~NavigationClientComponent() override
  {
    keyboard_running_ = false;
    if (keyboard_thread_.joinable()) {
      keyboard_thread_.join();
    }
  }

private:
  static std::string trim(const std::string & text)
  {
    const auto first = text.find_first_not_of(" \t\n\r");
    if (first == std::string::npos) {
      return "";
    }
    const auto last = text.find_last_not_of(" \t\n\r");
    return text.substr(first, last - first + 1);
  }

  static std::string lower_copy(std::string text)
  {
    std::transform(
      text.begin(), text.end(), text.begin(),
      [](unsigned char c) {return static_cast<char>(std::tolower(c));});
    return text;
  }

  static bool stdin_has_data(std::chrono::milliseconds timeout)
  {
    fd_set read_fds;
    FD_ZERO(&read_fds);
    FD_SET(STDIN_FILENO, &read_fds);

    timeval tv;
    tv.tv_sec = static_cast<long>(timeout.count() / 1000);
    tv.tv_usec = static_cast<long>((timeout.count() % 1000) * 1000);

    const int ready = select(STDIN_FILENO + 1, &read_fds, nullptr, nullptr, &tv);
    return ready > 0 && FD_ISSET(STDIN_FILENO, &read_fds);
  }

  void start_keyboard_thread()
  {
    if (!isatty(STDIN_FILENO)) {
      RCLCPP_WARN(
        this->get_logger(),
        "No interactive terminal was detected. Start a component container manually and load "
        "this component there to use the keyboard UI.");
      return;
    }

    keyboard_running_ = true;
    keyboard_thread_ = std::thread(&NavigationClientComponent::keyboard_loop, this);
  }

  void print_keyboard_help()
  {
    std::lock_guard<std::mutex> lock(cout_mutex_);
    std::cout << "\n";
    std::cout << "Research Track II navigation UI\n";
    std::cout << "Type one of the following commands:\n";
    std::cout << "  goal X Y THETA   send a target pose in the odom frame\n";
    std::cout << "  cancel           cancel the current target\n";
    std::cout << "  status           print the current client state\n";
    std::cout << "  help             show this help message\n";
    std::cout << "  quit             stop the keyboard UI thread\n";
    std::cout << "Example:\n";
    std::cout << "  goal 6.0 3.0 1.57\n";
    std::cout << std::flush;
  }

  void keyboard_loop()
  {
    print_keyboard_help();

    while (rclcpp::ok() && keyboard_running_) {
      {
        std::lock_guard<std::mutex> lock(cout_mutex_);
        std::cout << "\nrt2-ui> " << std::flush;
      }

      // std::getline is blocking, so select() lets the UI stop cleanly during shutdown.
      while (rclcpp::ok() && keyboard_running_ && !stdin_has_data(200ms)) {
      }

      if (!rclcpp::ok() || !keyboard_running_) {
        break;
      }

      std::string line;
      if (!std::getline(std::cin, line)) {
        if (std::cin.eof()) {
          RCLCPP_WARN(this->get_logger(), "Input stream closed; stopping the keyboard UI");
          break;
        }
        std::cin.clear();
        continue;
      }

      handle_keyboard_command(trim(line));
    }

    keyboard_running_ = false;
    RCLCPP_INFO(this->get_logger(), "Keyboard UI stopped");
  }

  void handle_keyboard_command(const std::string & line)
  {
    if (line.empty()) {
      return;
    }

    std::istringstream input(line);
    std::string command;
    input >> command;
    command = lower_copy(command);

    // The user provides the target pose requested by the assignment: x, y, theta.
    if (command == "goal" || command == "goto" || command == "target") {
      double x = 0.0;
      double y = 0.0;
      double theta = 0.0;
      if (!(input >> x >> y >> theta)) {
        RCLCPP_WARN(this->get_logger(), "Usage: goal X Y THETA");
        return;
      }

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(theta)) {
        RCLCPP_WARN(this->get_logger(), "The target contains non-finite values");
        return;
      }

      send_goal(x, y, theta);
      return;
    }

    // Cancel support is part of the action-based navigation interface.
    if (command == "cancel" || command == "stop") {
      cancel_current_goal();
      return;
    }

    if (command == "status") {
      RCLCPP_INFO(
        this->get_logger(), "Client status: active=%s cancel_sent=%s",
        goal_active_ ? "true" : "false",
        cancel_sent_ ? "true" : "false");
      return;
    }

    if (command == "help" || command == "?") {
      print_keyboard_help();
      return;
    }

    if (command == "quit" || command == "exit") {
      keyboard_running_ = false;
      RCLCPP_INFO(this->get_logger(), "Leaving the keyboard UI. The component remains loaded.");
      return;
    }

    RCLCPP_WARN(this->get_logger(), "Unknown command '%s'. Type 'help' for usage.", command.c_str());
  }

  bool send_goal(double x, double y, double theta)
  {
    if (!action_client_->wait_for_action_server(3s)) {
      RCLCPP_ERROR(this->get_logger(), "Action server '%s' not available", action_name_.c_str());
      return false;
    }

    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      if (goal_active_) {
        RCLCPP_WARN(this->get_logger(), "A goal is already active. Cancel it before sending a new one.");
        return false;
      }
      cancel_sent_ = false;
      goal_active_ = true;
      goal_handle_.reset();
    }

    NavigateToPose::Goal goal_msg;
    goal_msg.x = x;
    goal_msg.y = y;
    goal_msg.theta = theta;

    using namespace std::placeholders;
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    options.goal_response_callback = std::bind(&NavigationClientComponent::goal_response_callback, this, _1);
    options.feedback_callback = std::bind(&NavigationClientComponent::feedback_callback, this, _1, _2);
    options.result_callback = std::bind(&NavigationClientComponent::result_callback, this, _1);

    // Send the goal asynchronously so the UI remains responsive.
    action_client_->async_send_goal(goal_msg, options);

    RCLCPP_INFO(
      this->get_logger(), "Goal sent: x=%.3f y=%.3f theta=%.3f",
      x, y, theta);
    return true;
  }

  bool cancel_current_goal()
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    if (!goal_active_ || cancel_sent_) {
      RCLCPP_WARN(this->get_logger(), "No active goal to cancel");
      return false;
    }

    cancel_sent_ = true;
    if (goal_handle_) {
      action_client_->async_cancel_goal(goal_handle_);
    } else {
      action_client_->async_cancel_all_goals();
    }

    RCLCPP_WARN(this->get_logger(), "Cancel request sent to the action server");
    return true;
  }

  void goal_response_callback(GoalHandleNavigateToPose::SharedPtr goal_handle)
  {
    if (!goal_handle) {
      RCLCPP_WARN(this->get_logger(), "Goal rejected");
      std::lock_guard<std::mutex> lock(goal_mutex_);
      goal_active_ = false;
      goal_handle_.reset();
      return;
    }

    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      goal_handle_ = goal_handle;
    }

    RCLCPP_INFO(this->get_logger(), "Goal accepted");
  }

  void feedback_callback(
    GoalHandleNavigateToPose::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback)
  {
    // Feedback shows the current robot pose and navigation errors while the goal is running.
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Feedback: pose=(%.2f, %.2f, %.2f), distance=%.2f, heading=%.2f, yaw_error=%.2f",
      feedback->current_x,
      feedback->current_y,
      feedback->current_theta,
      feedback->distance_to_goal,
      feedback->heading_error,
      feedback->yaw_error);
  }

  void result_callback(const GoalHandleNavigateToPose::WrappedResult & result)
  {
    {
      std::lock_guard<std::mutex> lock(goal_mutex_);
      goal_active_ = false;
      cancel_sent_ = false;
      goal_handle_.reset();
    }

    if (!result.result) {
      RCLCPP_WARN(this->get_logger(), "Action finished without a result message");
      return;
    }

    switch (result.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(this->get_logger(), "Result: SUCCEEDED - %s", result.result->message.c_str());
        break;
      case rclcpp_action::ResultCode::ABORTED:
        RCLCPP_WARN(this->get_logger(), "Result: ABORTED - %s", result.result->message.c_str());
        break;
      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_WARN(this->get_logger(), "Result: CANCELED - %s", result.result->message.c_str());
        break;
      default:
        RCLCPP_WARN(this->get_logger(), "Result: unknown status");
        break;
    }

    // Print the final pose returned by the action server for verification.
    RCLCPP_INFO(
      this->get_logger(), "Final pose: x=%.3f y=%.3f theta=%.3f",
      result.result->final_x,
      result.result->final_y,
      result.result->final_theta);
  }

  std::string action_name_;

  std::atomic_bool goal_active_{false};
  std::atomic_bool cancel_sent_{false};
  std::atomic_bool keyboard_running_{false};

  std::mutex goal_mutex_;
  std::mutex cout_mutex_;
  GoalHandleNavigateToPose::SharedPtr goal_handle_;

  rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
  std::thread keyboard_thread_;
};

}  // namespace rt2_navigation_assignment

RCLCPP_COMPONENTS_REGISTER_NODE(rt2_navigation_assignment::NavigationClientComponent)