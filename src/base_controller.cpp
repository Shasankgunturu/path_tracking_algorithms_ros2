#include "simple_controllers/base_controller.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace simple_controllers
{

BaseController::BaseController(const std::string& node_name)
    : Node(node_name), pose_received_(false)
{
    this->declare_parameter("max_linear_velocity", 1.0);
    this->declare_parameter("max_angular_velocity", 1.0);
    this->declare_parameter("steering_to_angular_gain", 0.5);
    this->declare_parameter("wheelbase", 0.5);
    this->declare_parameter("waypoints_file", "/home/shasankgunturu/10x/waypoints.txt");
    this->declare_parameter("control_frequency", 10.0);

    max_linear_velocity_ = this->get_parameter("max_linear_velocity").as_double();
    max_angular_velocity_ = this->get_parameter("max_angular_velocity").as_double();
    steering_to_angular_gain_ = this->get_parameter("steering_to_angular_gain").as_double();
    wheelbase_ = this->get_parameter("wheelbase").as_double();
    waypoints_file_ = this->get_parameter("waypoints_file").as_string();
    double control_frequency = this->get_parameter("control_frequency").as_double();

    try
    {
        waypoints_ = WaypointLoader::load_waypoints(waypoints_file_);
        RCLCPP_INFO(this->get_logger(), "Loaded %zu waypoints", waypoints_.size());
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load waypoints: %s", e.what());
        return;
    }

    odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, std::bind(&BaseController::odom_callback, this, std::placeholders::_1));

    cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);

    auto timer_period = std::chrono::milliseconds(static_cast<int>(1000.0 / control_frequency));
    control_timer_ = this->create_wall_timer(
        timer_period, std::bind(&BaseController::control_timer_callback, this));

    RCLCPP_INFO(this->get_logger(), "%s initialized", node_name.c_str());
}

void BaseController::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    current_pose_.x = msg->pose.pose.position.x;
    current_pose_.y = msg->pose.pose.position.y;

    tf2::Quaternion quat;
    tf2::fromMsg(msg->pose.pose.orientation, quat);
    double roll, pitch, yaw;
    tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
    current_pose_.yaw = yaw;

    double vx = msg->twist.twist.linear.x;
    double vy = msg->twist.twist.linear.y;
    current_pose_.velocity = std::sqrt(vx * vx + vy * vy);

    pose_received_ = true;
}

void BaseController::control_timer_callback()
{
    if (!pose_received_)
    {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "No odometry received yet, waiting for /odom topic...");
        return;
    }

    if (waypoints_.empty())
    {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "No waypoints loaded!");
        return;
    }

    auto control_cmd = compute_control(current_pose_, waypoints_);

    auto twist_msg = ackermann_to_differential(control_cmd);
    cmd_vel_publisher_->publish(twist_msg);
}

geometry_msgs::msg::TwistStamped BaseController::ackermann_to_differential(const ControlCommand& cmd)
{
    geometry_msgs::msg::TwistStamped twist_stamped;
    twist_stamped.header.stamp = this->get_clock()->now();
    twist_stamped.header.frame_id = "base_link";

    if (!cmd.valid)
    {
        twist_stamped.twist.linear.x = 0.0;
        twist_stamped.twist.angular.z = 0.0;
        return twist_stamped;
    }

    twist_stamped.twist.linear.x = std::clamp(cmd.throttle, 0.0, max_linear_velocity_);

    double angular_vel;

    if (std::abs(twist_stamped.twist.linear.x) > 1e-3)
    {
        angular_vel = twist_stamped.twist.linear.x * std::tan(cmd.steering) / wheelbase_;
    }
    else
    {
        angular_vel = cmd.steering * steering_to_angular_gain_;
    }

    twist_stamped.twist.angular.z = std::clamp(angular_vel, -max_angular_velocity_, max_angular_velocity_);

    return twist_stamped;
}

double BaseController::distance(double x1, double y1, double x2, double y2)
{
    return std::sqrt((x2 - x1) * (x2 - x1) + (y2 - y1) * (y2 - y1));
}

double BaseController::normalize_angle(double angle)
{
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

size_t BaseController::find_closest_waypoint(const Pose& pose, const std::vector<Waypoint>& waypoints)
{
    if (waypoints.empty()) return 0;

    size_t closest_idx = 0;
    double min_dist = distance(pose.x, pose.y, waypoints[0].x, waypoints[0].y);

    for (size_t i = 1; i < waypoints.size(); ++i)
    {
        double dist = distance(pose.x, pose.y, waypoints[i].x, waypoints[i].y);
        if (dist < min_dist)
        {
            min_dist = dist;
            closest_idx = i;
        }
    }

    return closest_idx;
}

}  // namespace simple_controllers