#ifndef SIMPLE_CONTROLLERS_STANLEY_CONTROLLER_HPP
#define SIMPLE_CONTROLLERS_STANLEY_CONTROLLER_HPP

#include "simple_controllers/base_controller.hpp"

namespace simple_controllers
{

class StanleyController : public BaseController
{
public:
    StanleyController();

protected:
    ControlCommand compute_control(const Pose& current_pose,
                                 const std::vector<Waypoint>& waypoints) override;

private:
    double K_;
    double max_throttle_;
    double kd_;

    double compute_heading_error(double required_yaw, double current_yaw);
    double compute_crosstrack_error(double current_x, double current_y,
                                  double target_x, double target_y,
                                  double current_velocity);
    double compute_required_yaw(const Pose& current_pose, const Waypoint& target);
    double velocity_control(double current_velocity);

    size_t current_waypoint_idx_;
};

}  // namespace simple_controllers

#endif  // SIMPLE_CONTROLLERS_STANLEY_CONTROLLER_HPP