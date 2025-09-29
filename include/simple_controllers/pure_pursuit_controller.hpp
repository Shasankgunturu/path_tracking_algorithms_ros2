#ifndef SIMPLE_CONTROLLERS_PURE_PURSUIT_CONTROLLER_HPP
#define SIMPLE_CONTROLLERS_PURE_PURSUIT_CONTROLLER_HPP

#include "simple_controllers/base_controller.hpp"

namespace simple_controllers
{

class PurePursuitController : public BaseController
{
public:
    PurePursuitController();

protected:
    ControlCommand compute_control(const Pose& current_pose,
                                 const std::vector<Waypoint>& waypoints) override;

private:
    double lookahead_distance_;
    double max_throttle_;
    double kd_;
    double L_;

    Waypoint find_lookahead_point(const Pose& current_pose, const std::vector<Waypoint>& waypoints);
    double compute_alpha(const Pose& current_pose, const Waypoint& target);
    double compute_steering_angle(double alpha);
    double velocity_control(double current_velocity);

    size_t current_waypoint_idx_;
};

}  // namespace simple_controllers

#endif  // SIMPLE_CONTROLLERS_PURE_PURSUIT_CONTROLLER_HPP