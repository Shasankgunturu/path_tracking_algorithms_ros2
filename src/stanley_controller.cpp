#include "simple_controllers/stanley_controller.hpp"
#include <iostream>

namespace simple_controllers
{

StanleyController::StanleyController()
    : BaseController("stanley_controller"), current_waypoint_idx_(0)
{
    this->declare_parameter("stanley_K", 0.0925);
    this->declare_parameter("stanley_max_throttle", 3.0);
    this->declare_parameter("stanley_kd", 2.0);

    K_ = this->get_parameter("stanley_K").as_double();
    max_throttle_ = this->get_parameter("stanley_max_throttle").as_double();
    kd_ = this->get_parameter("stanley_kd").as_double();

    RCLCPP_INFO(this->get_logger(), "Stanley Controller initialized with K=%.4f", K_);
}

ControlCommand StanleyController::compute_control(const Pose& current_pose,
                                                const std::vector<Waypoint>& waypoints)
{
    if (waypoints.empty())
    {
        return ControlCommand();
    }

    size_t closest_idx = find_closest_waypoint(current_pose, waypoints);

    size_t target_idx = std::min(closest_idx + 1, waypoints.size() - 1);
    current_waypoint_idx_ = target_idx;

    const auto& target = waypoints[target_idx];

    double dist_to_target = distance(current_pose.x, current_pose.y, target.x, target.y);
    if (target_idx == waypoints.size() - 1 && dist_to_target < 0.5)
    {
        RCLCPP_INFO(this->get_logger(), "Reached final waypoint!");
        return ControlCommand(0.0, 0.0);
    }

    double required_yaw = compute_required_yaw(current_pose, target);

    double heading_error = compute_heading_error(required_yaw, current_pose.yaw);
    double crosstrack_error = compute_crosstrack_error(current_pose.x, current_pose.y,
                                                      target.x, target.y,
                                                      current_pose.velocity);

    double steering = heading_error + crosstrack_error;

    double throttle = velocity_control(current_pose.velocity);

    return ControlCommand(throttle, steering);
}

double StanleyController::compute_heading_error(double required_yaw, double current_yaw)
{
    return normalize_angle(required_yaw - current_yaw);
}

double StanleyController::compute_crosstrack_error(double current_x, double current_y,
                                                  double target_x, double target_y,
                                                  double current_velocity)
{
    if (std::abs(current_velocity) < 1e-3)
    {
        return 0.0;
    }

    double et = distance(current_x, current_y, target_x, target_y);

    if (current_velocity > 0)
    {
        return std::atan2(K_ * et, current_velocity);
    }
    else
    {
        return std::atan2(-K_ * et, std::abs(current_velocity));
    }
}

double StanleyController::compute_required_yaw(const Pose& current_pose, const Waypoint& target)
{
    double dx = target.x - current_pose.x;
    double dy = target.y - current_pose.y;
    return std::atan2(dy, dx);
}

double StanleyController::velocity_control(double current_velocity)
{
    double velocity_error = max_throttle_ - current_velocity;
    double throttle = velocity_error * kd_;

    return std::clamp(throttle, 0.0, max_throttle_);
}

}  // namespace simple_controllers