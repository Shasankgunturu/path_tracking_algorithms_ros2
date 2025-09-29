#include "simple_controllers/pure_pursuit_controller.hpp"
#include <limits>

namespace simple_controllers
{

PurePursuitController::PurePursuitController()
    : BaseController("pure_pursuit_controller"), current_waypoint_idx_(0)
{
    this->declare_parameter("lookahead_distance", 3.5);
    this->declare_parameter("pure_pursuit_max_throttle", 3.0);
    this->declare_parameter("pure_pursuit_kd", 2.0);
    this->declare_parameter("pure_pursuit_L", 3.0);

    lookahead_distance_ = this->get_parameter("lookahead_distance").as_double();
    max_throttle_ = this->get_parameter("pure_pursuit_max_throttle").as_double();
    kd_ = this->get_parameter("pure_pursuit_kd").as_double();
    L_ = this->get_parameter("pure_pursuit_L").as_double();

    RCLCPP_INFO(this->get_logger(),
                "Pure Pursuit Controller initialized with lookahead=%.2f, L=%.2f",
                lookahead_distance_, L_);
}

ControlCommand PurePursuitController::compute_control(const Pose& current_pose,
                                                    const std::vector<Waypoint>& waypoints)
{
    if (waypoints.empty())
    {
        return ControlCommand();
    }

    Waypoint lookahead_point = find_lookahead_point(current_pose, waypoints);

    double dist_to_final = distance(current_pose.x, current_pose.y,
                                   waypoints.back().x, waypoints.back().y);
    if (dist_to_final < 0.5)
    {
        RCLCPP_INFO(this->get_logger(), "Reached final waypoint!");
        return ControlCommand(0.0, 0.0);
    }

    double alpha = compute_alpha(current_pose, lookahead_point);

    double steering_angle = compute_steering_angle(alpha);

    double throttle = velocity_control(current_pose.velocity);

    return ControlCommand(throttle, steering_angle);
}

Waypoint PurePursuitController::find_lookahead_point(const Pose& current_pose,
                                                    const std::vector<Waypoint>& waypoints)
{
    size_t closest_idx = 0;
    double min_dist = std::numeric_limits<double>::max();

    for (size_t i = 0; i < waypoints.size(); ++i)
    {
        double dist = distance(current_pose.x, current_pose.y, waypoints[i].x, waypoints[i].y);
        if (dist < min_dist)
        {
            min_dist = dist;
            closest_idx = i;
        }
    }

    for (size_t i = closest_idx; i < waypoints.size(); ++i)
    {
        double dist = distance(current_pose.x, current_pose.y, waypoints[i].x, waypoints[i].y);

        if (dist >= lookahead_distance_)
        {
            current_waypoint_idx_ = i;
            return waypoints[i];
        }
    }

    current_waypoint_idx_ = waypoints.size() - 1;
    return waypoints.back();
}

double PurePursuitController::compute_alpha(const Pose& current_pose, const Waypoint& target)
{
    double alpha = -std::atan2(current_pose.y - target.y, current_pose.x - target.x) + current_pose.yaw;

    return normalize_angle(alpha);
}

double PurePursuitController::compute_steering_angle(double alpha)
{
    double steering_angle = std::atan2(2.0 * L_ * std::sin(alpha), lookahead_distance_);

    return steering_angle;
}

double PurePursuitController::velocity_control(double current_velocity)
{
    double velocity_error = max_throttle_ - current_velocity;

    if (current_velocity > max_throttle_)
    {
        return 0.0;
    }
    else
    {
        double throttle = velocity_error * kd_;
        return std::clamp(throttle, 0.0, max_throttle_);
    }
}

}  // namespace simple_controllers