#include "simple_controllers/pure_pursuit_controller.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto pure_pursuit_controller = std::make_shared<simple_controllers::PurePursuitController>();

    RCLCPP_INFO(pure_pursuit_controller->get_logger(), "Pure Pursuit Controller Node starting...");

    rclcpp::spin(pure_pursuit_controller);

    RCLCPP_INFO(pure_pursuit_controller->get_logger(), "Pure Pursuit Controller Node shutting down");

    rclcpp::shutdown();
    return 0;
}