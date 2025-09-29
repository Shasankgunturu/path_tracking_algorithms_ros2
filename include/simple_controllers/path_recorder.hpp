#ifndef SIMPLE_CONTROLLERS_PATH_RECORDER_HPP
#define SIMPLE_CONTROLLERS_PATH_RECORDER_HPP

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <fstream>
#include <vector>
#include <string>
#include <chrono>

namespace simple_controllers
{

struct RecordedPoint
{
    double timestamp;
    double x, y, yaw;
    double linear_vel, angular_vel;
    double cmd_linear_vel, cmd_angular_vel;

    RecordedPoint() : timestamp(0.0), x(0.0), y(0.0), yaw(0.0),
                     linear_vel(0.0), angular_vel(0.0),
                     cmd_linear_vel(0.0), cmd_angular_vel(0.0) {}
};

class PathRecorder : public rclcpp::Node
{
public:
    PathRecorder();
    ~PathRecorder();

private:
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void cmd_vel_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
    void save_data();
    void save_csv(const std::string& filename);
    void save_analysis(const std::string& filename);

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_subscriber_;
    rclcpp::TimerBase::SharedPtr save_timer_;

    std::vector<RecordedPoint> recorded_path_;
    RecordedPoint current_point_;
    bool odom_received_;
    bool cmd_received_;

    std::string output_directory_;
    double recording_frequency_;
    bool auto_save_;

    std::chrono::steady_clock::time_point start_time_;
    double last_save_time_;
};

}  // namespace simple_controllers

#endif  // SIMPLE_CONTROLLERS_PATH_RECORDER_HPP