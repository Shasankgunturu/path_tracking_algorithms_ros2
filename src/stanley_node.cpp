#include "simple_controllers/stanley_controller.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto stanley_controller = std::make_shared<simple_controllers::StanleyController>();

    RCLCPP_INFO(stanley_controller->get_logger(), "Stanley Controller Node starting...");

    rclcpp::spin(stanley_controller);

    RCLCPP_INFO(stanley_controller->get_logger(), "Stanley Controller Node shutting down");

    rclcpp::shutdown();
    return 0;
}