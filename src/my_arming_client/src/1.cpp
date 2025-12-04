#include <chrono>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/command_tol.hpp"
#include "mavros_msgs/srv/set_mode.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("arming_client");

    // --- Přepnutí do GUIDED ---
    auto mode_client = node->create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
    while (!mode_client->wait_for_service(1s)) {
        if (!rclcpp::ok()) return 1;
        RCLCPP_INFO(node->get_logger(), "Waiting for set_mode service...");
    }

    auto mode_request = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    mode_request->base_mode = 1; // CUSTOM_MODE_ENABLED
    mode_request->custom_mode = "GUIDED";

    auto mode_result = mode_client->async_send_request(mode_request);
    if (rclcpp::spin_until_future_complete(node, mode_result) !=
        rclcpp::FutureReturnCode::SUCCESS || !mode_result.get()->mode_sent) return 1;

    // --- Arming ---
    auto arming_client = node->create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
    while (!arming_client->wait_for_service(1s)) {
        if (!rclcpp::ok()) return 1;
        RCLCPP_INFO(node->get_logger(), "Waiting for arming service...");
    }

    auto arm_request = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
    arm_request->value = true;
    auto arm_result = arming_client->async_send_request(arm_request);
    if (rclcpp::spin_until_future_complete(node, arm_result) !=
        rclcpp::FutureReturnCode::SUCCESS || !arm_result.get()->success) return 1;

    // --- Takeoff ---
    auto takeoff_client = node->create_client<mavros_msgs::srv::CommandTOL>("/mavros/cmd/takeoff");
    while (!takeoff_client->wait_for_service(1s)) {
        if (!rclcpp::ok()) return 1;
        RCLCPP_INFO(node->get_logger(), "Waiting for takeoff service...");
    }

    auto takeoff_request = std::make_shared<mavros_msgs::srv::CommandTOL::Request>();
    takeoff_request->altitude = 5.0;
    auto takeoff_result = takeoff_client->async_send_request(takeoff_request);
    if (rclcpp::spin_until_future_complete(node, takeoff_result) !=
        rclcpp::FutureReturnCode::SUCCESS || !takeoff_result.get()->success) return 1;

    // --- Publikace rychlosti po vzletu ---
    auto vel_pub = node->create_publisher<geometry_msgs::msg::Twist>(
        "/mavros/setpoint_velocity/cmd_vel_unstamped", 10);

    geometry_msgs::msg::Twist vel_msg;
    vel_msg.linear.x = 5.0;

    for (int i = 0; i < 50; ++i) {
        vel_pub->publish(vel_msg);
        rclcpp::sleep_for(100ms);
        rclcpp::spin_some(node);
    }

    rclcpp::shutdown();
    return 0;
}

