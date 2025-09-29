#include "simple_controllers/waypoint_loader.hpp"
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <iostream>

namespace simple_controllers
{

std::vector<Waypoint> WaypointLoader::load_waypoints(const std::string& file_path)
{
    std::vector<Waypoint> waypoints;
    std::ifstream file(file_path);

    if (!file.is_open())
    {
        throw std::runtime_error("Could not open waypoints file: " + file_path);
    }

    std::string line;
    while (std::getline(file, line))
    {
        if (line.empty()) continue;

        try
        {
            auto [x, y] = parse_waypoint_line(line);
            waypoints.emplace_back(x, y);
        }
        catch (const std::exception& e)
        {
        }
    }

    return waypoints;
}

std::pair<double, double> WaypointLoader::parse_waypoint_line(const std::string& line)
{
    size_t colon_pos = line.find(':');
    if (colon_pos == std::string::npos)
    {
        throw std::invalid_argument("No colon found in waypoint line");
    }

    std::string coords_part = line.substr(colon_pos + 1);
    size_t comma_pos = coords_part.find(',');
    if (comma_pos == std::string::npos)
    {
        throw std::invalid_argument("No comma found in coordinates");
    }

    std::string x_str = coords_part.substr(0, comma_pos);
    std::string y_str = coords_part.substr(comma_pos + 1);

    x_str.erase(0, x_str.find_first_not_of(" \t"));
    x_str.erase(x_str.find_last_not_of(" \t") + 1);
    y_str.erase(0, y_str.find_first_not_of(" \t"));
    y_str.erase(y_str.find_last_not_of(" \t") + 1);

    return {std::stod(x_str), std::stod(y_str)};
}

}  // namespace simple_controllers