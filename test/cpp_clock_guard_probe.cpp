// Test-only access to the exact unchanged node callback bodies.
// Include dependencies before the access macro so no library declaration is altered.
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <fstream>
#include <vector>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <iostream>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/string.hpp"
#include "ros2_amr_nmpc_telemetry/tracker.hpp"
#include "ros2_amr_nmpc_telemetry/reference_epoch.hpp"
#include "rcl/time.h"

#define AMR_CONTROLLER_NO_MAIN
#define private public
#include "../src/adaptive_controller_node.cpp"
#undef private

void check(bool value, const char * description)
{
  if (!value) {throw std::runtime_error(description);}
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto controller = std::make_shared<amr_control::AdaptiveControllerCppNode>();
    auto probe = std::make_shared<rclcpp::Node>("clock_guard_test_probe");
    std::vector<geometry_msgs::msg::Twist> commands;
    std::vector<std::string> telemetry;
    auto cmd_sub = probe->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, [&](geometry_msgs::msg::Twist::SharedPtr msg) {commands.push_back(*msg);});
    auto telem_sub = probe->create_subscription<std_msgs::msg::String>(
      "/controller/telemetry_json", 10, [&](std_msgs::msg::String::SharedPtr msg) {telemetry.push_back(msg->data);});
    // Never spin the controller's wall timer. Invoke the same callbacks in a
    // deterministic single-thread fixture; actual ROS outputs remain observable.
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(probe);
    const auto discovery_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < discovery_deadline &&
      (controller->cmd_pub_->get_subscription_count() != 1 ||
      controller->telemetry_pub_->get_subscription_count() != 1))
    {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    check(controller->cmd_pub_->get_subscription_count() == 1 &&
      controller->telemetry_pub_->get_subscription_count() == 1,
      "Expected only the isolated test observer on controller outputs");
    auto clock = controller->get_clock();
    check(clock->get_clock_type() == RCL_ROS_TIME, "ROS clock required");
    const int64_t base = controller->last_time_.nanoseconds();
    check(rcl_enable_ros_time_override(clock->get_clock_handle()) == RCL_RET_OK, "clock override");
    auto set_time = [&](int64_t delta) {
      check(rcl_set_ros_time_override(clock->get_clock_handle(), base + delta) == RCL_RET_OK,
        "set synthetic clock");
      check(clock->now().nanoseconds() == base + delta, "unexpected synthetic time");
    };
    auto state = [&](int64_t stamp) {
      auto msg = std::make_shared<nav_msgs::msg::Odometry>();
      msg->header.stamp = rclcpp::Time(base + stamp, RCL_ROS_TIME);
      msg->pose.pose.orientation.w = 1.0;
      controller->odom_callback(msg);
      check(controller->have_state_ && controller->state_time_.nanoseconds() == base + stamp,
        "synthetic state not accepted");
    };
    auto tick = [&](bool stop, const char * label, double expected_elapsed = -1.0) {
      commands.clear();
      telemetry.clear();
      controller->control_callback();
      auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
      while (std::chrono::steady_clock::now() < deadline && (commands.empty() || telemetry.empty())) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      check(commands.size() == 1 && telemetry.size() == 1, "missing or extra actual ROS outputs");
      const auto & c = commands.front();
      const bool zero = c.linear.x == 0.0 && c.angular.z == 0.0;
      const bool stopped = telemetry.front().find("\"status\":\"stopped\"") != std::string::npos;
      check(zero == stop && stopped == stop, label);
      if (!stop) {
        std::ostringstream expected;
        expected << std::fixed << std::setprecision(6)
                 << "\"timestamp_sec\":" << expected_elapsed;
        check(telemetry.front().find(expected.str()) != std::string::npos, "reference epoch mismatch");
      }
      std::cout << label << ": verified actual command/telemetry " << (stop ? "stop" : "active") << '\n';
    };
    set_time(1000000000LL); tick(true, "startup no state");
    check(!controller->reference_epoch_.origin_ns(), "no-state stop armed epoch");
    set_time(1000000000LL); state(1000000000LL); tick(true, "fresh state but zero dt before epoch");
    check(!controller->reference_epoch_.origin_ns(), "invalid dt armed epoch");
    set_time(1040000000LL); state(1040000000LL); tick(false, "first valid active tick epoch zero", 0.0);
    const auto fixed = controller->reference_epoch_.origin_ns();
    check(fixed && *fixed == base + 1040000000LL, "incorrect epoch");
    set_time(1040000000LL); tick(true, "zero dt with fresh cached state");
    set_time(1179000000LL); tick(true, "139 ms dt with still-fresh cached state");
    set_time(1219000000LL); state(1219000000LL); tick(false, "recovery at valid dt, no rebase", 0.179);
    set_time(1259000000LL); state(1260000000LL);
    tick(true, "accepted odometry 1 ms ahead of clock, positive dt");
    set_time(1299000000LL); state(1299000000LL); tick(false, "recovery after future state", 0.259);
    set_time(1339000000LL); state(1339000000LL); tick(false, "next active phase advances", 0.299);
    set_time(1039000000LL); tick(true, "backward clock before epoch");
    check(controller->reference_epoch_.origin_ns() == fixed, "clock regression rebased epoch");
    set_time(1400000000LL); state(1400000000LL); tick(true, "large forward jump");
    set_time(1440000000LL); state(1440000000LL); tick(false, "recovery after jump, original epoch", 0.400);
    check(controller->reference_epoch_.origin_ns() == fixed, "stop or recovery rebased epoch");
    controller->stop_motion();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
