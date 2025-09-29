#ifndef SIMPLE_CONTROLLERS_BASE_CONTROLLER_HPP
#define SIMPLE_CONTROLLERS_BASE_CONTROLLER_HPP

#include "simple_controllers/waypoint_loader.hpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <cmath>

namespace simple_controllers
{

struct Pose
{
    double x;
    double y;
    double yaw;
    double velocity;

    Pose() : x(0.0), y(0.0), yaw(0.0), velocity(0.0) {}
};

struct ControlCommand
{
    double throttle;
    double steering;
    bool valid;

    ControlCommand() : throttle(0.0), steering(0.0), valid(false) {}
    ControlCommand(double t, double s) : throttle(t), steering(s), valid(true) {}
};

class BaseController : public rclcpp::Node
{
public:
    explicit BaseController(const std::string& node_name);

protected:
    virtual ControlCommand compute_control(const Pose& current_pose,
                                         const std::vector<Waypoint>& waypoints) = 0;

    geometry_msgs::msg::TwistStamped ackermann_to_differential(const ControlCommand& cmd);

    double distance(double x1, double y1, double x2, double y2);
    double normalize_angle(double angle);
    size_t find_closest_waypoint(const Pose& pose, const std::vector<Waypoint>& waypoints);

    double max_linear_velocity_;
    double max_angular_velocity_;
    double steering_to_angular_gain_;
    double wheelbase_;

private:
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void control_timer_callback();

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_publisher_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    Pose current_pose_;
    std::vector<Waypoint> waypoints_;
    bool pose_received_;
    std::string waypoints_file_;
};

}  // namespace simple_controllers

#endif  // SIMPLE_CONTROLLERS_BASE_CONTROLLER_HPP