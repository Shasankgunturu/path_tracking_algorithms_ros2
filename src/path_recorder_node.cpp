#include "simple_controllers/path_recorder.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto path_recorder = std::make_shared<simple_controllers::PathRecorder>();

    RCLCPP_INFO(path_recorder->get_logger(), "Path Recorder Node starting...");

    rclcpp::spin(path_recorder);

    RCLCPP_INFO(path_recorder->get_logger(), "Path Recorder Node shutting down");

    rclcpp::shutdown();
    return 0;
}