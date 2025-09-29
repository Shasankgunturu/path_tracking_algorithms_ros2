#include "simple_controllers/path_recorder.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <cmath>

namespace simple_controllers
{

PathRecorder::PathRecorder()
    : Node("path_recorder"), odom_received_(false), cmd_received_(false), last_save_time_(0.0)
{
    this->declare_parameter("output_directory", "./trajectory_data");
    this->declare_parameter("recording_frequency", 10.0);
    this->declare_parameter("auto_save_interval", 5.0);

    output_directory_ = this->get_parameter("output_directory").as_string();
    recording_frequency_ = this->get_parameter("recording_frequency").as_double();
    double auto_save_interval = this->get_parameter("auto_save_interval").as_double();

    std::filesystem::create_directories(output_directory_);

    odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, std::bind(&PathRecorder::odom_callback, this, std::placeholders::_1));

    cmd_vel_subscriber_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
        "/cmd_vel", 10, std::bind(&PathRecorder::cmd_vel_callback, this, std::placeholders::_1));

    auto timer_period = std::chrono::milliseconds(static_cast<int>(auto_save_interval * 1000));
    save_timer_ = this->create_wall_timer(
        timer_period, std::bind(&PathRecorder::save_data, this));

    start_time_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(this->get_logger(), "Path Recorder initialized");
    RCLCPP_INFO(this->get_logger(), "Recording to: %s", output_directory_.c_str());
}

PathRecorder::~PathRecorder()
{
    save_data();
    RCLCPP_INFO(this->get_logger(), "Path recording completed. Total points: %zu", recorded_path_.size());
}

void PathRecorder::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    current_point_.x = msg->pose.pose.position.x;
    current_point_.y = msg->pose.pose.position.y;

    tf2::Quaternion quat;
    tf2::fromMsg(msg->pose.pose.orientation, quat);
    double roll, pitch, yaw;
    tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
    current_point_.yaw = yaw;

    current_point_.linear_vel = std::sqrt(
        msg->twist.twist.linear.x * msg->twist.twist.linear.x +
        msg->twist.twist.linear.y * msg->twist.twist.linear.y);
    current_point_.angular_vel = msg->twist.twist.angular.z;

    auto now = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time_);
    current_point_.timestamp = duration.count() / 1000.0;

    odom_received_ = true;

    if (odom_received_ && cmd_received_)
    {
        recorded_path_.push_back(current_point_);
    }
}

void PathRecorder::cmd_vel_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
    current_point_.cmd_linear_vel = msg->twist.linear.x;
    current_point_.cmd_angular_vel = msg->twist.angular.z;
    cmd_received_ = true;
}

void PathRecorder::save_data()
{
    if (recorded_path_.empty())
    {
        return;
    }

    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    auto tm = *std::localtime(&time_t);

    std::ostringstream timestamp_ss;
    timestamp_ss << std::put_time(&tm, "%Y%m%d_%H%M%S");
    std::string timestamp = timestamp_ss.str();

    std::string csv_filename = output_directory_ + "/recorded_path_" + timestamp + ".csv";
    save_csv(csv_filename);

    std::string analysis_filename = output_directory_ + "/analysis_" + timestamp + ".txt";
    save_analysis(analysis_filename);

    last_save_time_ = current_point_.timestamp;

    RCLCPP_INFO(this->get_logger(), "Saved %zu data points to %s",
                recorded_path_.size(), csv_filename.c_str());
}

void PathRecorder::save_csv(const std::string& filename)
{
    std::ofstream file(filename);
    if (!file.is_open())
    {
        RCLCPP_ERROR(this->get_logger(), "Could not open file: %s", filename.c_str());
        return;
    }

    // Write header
    file << "timestamp,x,y,yaw,linear_vel,angular_vel,cmd_linear_vel,cmd_angular_vel\n";

    // Write data
    for (const auto& point : recorded_path_)
    {
        file << std::fixed << std::setprecision(6)
             << point.timestamp << ","
             << point.x << ","
             << point.y << ","
             << point.yaw << ","
             << point.linear_vel << ","
             << point.angular_vel << ","
             << point.cmd_linear_vel << ","
             << point.cmd_angular_vel << "\n";
    }

    file.close();
}

void PathRecorder::save_analysis(const std::string& filename)
{
    if (recorded_path_.size() < 2)
    {
        return;
    }

    std::ofstream file(filename);
    if (!file.is_open())
    {
        RCLCPP_ERROR(this->get_logger(), "Could not open analysis file: %s", filename.c_str());
        return;
    }

    // Calculate metrics
    double total_distance = 0.0;
    double max_linear_vel = 0.0;
    double max_angular_vel = 0.0;
    double avg_linear_vel = 0.0;
    double avg_angular_vel = 0.0;
    double total_time = recorded_path_.back().timestamp - recorded_path_.front().timestamp;

    for (size_t i = 1; i < recorded_path_.size(); ++i)
    {
        const auto& prev = recorded_path_[i-1];
        const auto& curr = recorded_path_[i];

        // Distance calculation
        double dx = curr.x - prev.x;
        double dy = curr.y - prev.y;
        total_distance += std::sqrt(dx*dx + dy*dy);

        // Velocity analysis
        max_linear_vel = std::max(max_linear_vel, curr.linear_vel);
        max_angular_vel = std::max(max_angular_vel, std::abs(curr.angular_vel));
        avg_linear_vel += curr.linear_vel;
        avg_angular_vel += std::abs(curr.angular_vel);
    }

    avg_linear_vel /= recorded_path_.size();
    avg_angular_vel /= recorded_path_.size();

    // Write analysis
    file << "=== Path Recording Analysis ===\n";
    file << "Recording Duration: " << total_time << " seconds\n";
    file << "Total Data Points: " << recorded_path_.size() << "\n";
    file << "Total Distance Traveled: " << total_distance << " meters\n";
    file << "Average Speed: " << (total_distance / total_time) << " m/s\n";
    file << "Maximum Linear Velocity: " << max_linear_vel << " m/s\n";
    file << "Average Linear Velocity: " << avg_linear_vel << " m/s\n";
    file << "Maximum Angular Velocity: " << max_angular_vel << " rad/s\n";
    file << "Average Angular Velocity: " << avg_angular_vel << " rad/s\n";
    file << "\nStart Position: (" << recorded_path_.front().x << ", " << recorded_path_.front().y << ")\n";
    file << "End Position: (" << recorded_path_.back().x << ", " << recorded_path_.back().y << ")\n";

    file.close();
}

}  // namespace simple_controllers