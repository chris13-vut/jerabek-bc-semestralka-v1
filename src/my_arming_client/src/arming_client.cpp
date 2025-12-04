#include <chrono>
#include <memory>
#include <cmath>
#include "rclcpp/rclcpp.hpp"

#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/command_tol.hpp"
#include "mavros_msgs/srv/set_mode.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

struct Waypoint { double x, y; };

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("square_flight_node");

    // =============================
    // 1) Mode GUIDED
    // =============================
    auto mode_client = node->create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
    while (!mode_client->wait_for_service(1s)) {
        if (!rclcpp::ok()) return 0;
        RCLCPP_INFO(node->get_logger(), "Waiting for set_mode...");
    }

    auto mode_req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
    mode_req->base_mode = 0;
    mode_req->custom_mode = "GUIDED";

    auto mode_future = mode_client->async_send_request(mode_req);
    if (rclcpp::spin_until_future_complete(node, mode_future) !=
        rclcpp::FutureReturnCode::SUCCESS || !mode_future.get()->mode_sent)
    {
        RCLCPP_ERROR(node->get_logger(), "Cannot set GUIDED!");
        return 1;
    }
    RCLCPP_INFO(node->get_logger(), "Mode GUIDED OK.");

    // =============================
    // 2) Arming
    // =============================
    auto arm_client = node->create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
    while (!arm_client->wait_for_service(1s)) {
        if (!rclcpp::ok()) return 0;
        RCLCPP_INFO(node->get_logger(), "Waiting for arming...");
    }

    auto arm_req = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
    arm_req->value = true;

    auto arm_future = arm_client->async_send_request(arm_req);
    if (rclcpp::spin_until_future_complete(node, arm_future) !=
        rclcpp::FutureReturnCode::SUCCESS || !arm_future.get()->success)
    {
        RCLCPP_ERROR(node->get_logger(), "Arming failed!");
        return 1;
    }
    RCLCPP_INFO(node->get_logger(), "Armed!");

    // =============================
    // 3) Takeoff
    // =============================
    auto takeoff_client = node->create_client<mavros_msgs::srv::CommandTOL>("/mavros/cmd/takeoff");
    while (!takeoff_client->wait_for_service(1s)) {
        if (!rclcpp::ok()) return 0;
        RCLCPP_INFO(node->get_logger(), "Waiting for takeoff...");
    }

    auto takeoff_req = std::make_shared<mavros_msgs::srv::CommandTOL::Request>();
    takeoff_req->altitude = 15.0;

    auto takeoff_future = takeoff_client->async_send_request(takeoff_req);
    if (rclcpp::spin_until_future_complete(node, takeoff_future) !=
        rclcpp::FutureReturnCode::SUCCESS || !takeoff_future.get()->success)
    {
        RCLCPP_ERROR(node->get_logger(), "Takeoff failed!");
        return 1;
    }
    RCLCPP_INFO(node->get_logger(), "Takeoff OK, ascending...");

    // =============================
    // 4) Subscriber – POZICE s opravou QoS!
    // =============================
    double pos_x = 0, pos_y = 0, pos_z = 0;

    rclcpp::QoS pose_qos(10);
    pose_qos.reliability(rclcpp::ReliabilityPolicy::BestEffort); // <-- OPRAVA

    auto pose_sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/mavros/local_position/pose",
        pose_qos,
        [&](geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
            pos_x = msg->pose.position.x;
            pos_y = msg->pose.position.y;
            pos_z = msg->pose.position.z;
        });

    // =============================
    // 5) Velocity publisher
    // =============================
    auto vel_pub = node->create_publisher<geometry_msgs::msg::Twist>(
        "/mavros/setpoint_velocity/cmd_vel_unstamped", 10);

    // =============================
    // 6) Definice waypointů – čtverec 200x200
    // =============================
    std::vector<Waypoint> waypoints = {
        {0,   0},
        {200, -200},
        {200, 200},
        {0,   200},
        {0,   0}
    };

    int wp_index = 0;
    const double wp_tolerance = 5.0;
    const double speed = 5.0;

    // =============================
    // 7) Timer – hlavní letová logika
    // =============================
    auto timer = node->create_wall_timer(
        100ms,
        [&]()
        {
            // --- čekání na dosažení výšky po vzletu ---
            if (pos_z < 4.5) {
                RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                    "Climbing... z=%.2f", pos_z);
                return;
            }

            // --- aktuální waypoint ---
            auto target = waypoints[wp_index];

            double dx = target.x - pos_x;
            double dy = target.y - pos_y;
            double dist = std::hypot(dx, dy);

            if (dist < wp_tolerance) {
                RCLCPP_INFO(node->get_logger(),
                    "Reached waypoint %d (%.1f, %.1f)", wp_index, target.x, target.y);

                wp_index++;
                if (wp_index >= waypoints.size()) {
                    RCLCPP_INFO(node->get_logger(), "MISSION COMPLETED!");
                    rclcpp::shutdown();
                    return;
                }
                return;
            }

            // --- velocity řízení ---
            geometry_msgs::msg::Twist vel;
            vel.linear.x = (dx / dist) * speed;
            vel.linear.y = (dy / dist) * speed;
            vel.linear.z = 0.0;

            vel_pub->publish(vel);

            RCLCPP_INFO_THROTTLE(node->get_logger(), *node->get_clock(), 1000,
                "Flying to WP %d -> (%.1f, %.1f), dist=%.1f",
                wp_index, target.x, target.y, dist);
        });

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

