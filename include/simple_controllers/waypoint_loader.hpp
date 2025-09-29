#ifndef SIMPLE_CONTROLLERS_WAYPOINT_LOADER_HPP
#define SIMPLE_CONTROLLERS_WAYPOINT_LOADER_HPP

#include <vector>
#include <string>

namespace simple_controllers
{

struct Waypoint
{
    double x;
    double y;

    Waypoint(double x_, double y_) : x(x_), y(y_) {}
};

class WaypointLoader
{
public:
    static std::vector<Waypoint> load_waypoints(const std::string& file_path);

private:
    static std::pair<double, double> parse_waypoint_line(const std::string& line);
};

}  // namespace simple_controllers

#endif  // SIMPLE_CONTROLLERS_WAYPOINT_LOADER_HPP