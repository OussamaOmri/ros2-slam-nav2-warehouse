// Station table and mission parsing for mission_executor (header-only so the unit test needs no ROS).
#pragma once

#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace amr_nav
{

struct Station
{
  double x, y, yaw;  // map frame, metres and radians
};

using Stations = std::map<std::string, Station>;

// Reads config/stations.yaml: "name: {x: .., y: .., yaw: ..}" per line.
inline Stations load_stations(const std::string & path)
{
  Stations stations;
  for (const auto & kv : YAML::LoadFile(path)) {
    const auto & v = kv.second;
    stations[kv.first.as<std::string>()] = {v["x"].as<double>(), v["y"].as<double>(), v["yaw"].as<double>()};
  }
  return stations;
}

// "loading dropoff home" -> {"loading", "dropoff", "home"}.
// An unknown name rejects the whole mission, so a typo never sends the robot half-way.
inline std::vector<std::string> parse_mission(const std::string & text, const Stations & stations)
{
  std::vector<std::string> names;
  std::istringstream in(text);
  for (std::string name; in >> name; ) {
    if (stations.count(name) == 0) {
      throw std::invalid_argument("unknown station '" + name + "'");
    }
    names.push_back(name);
  }
  return names;
}

}  // namespace amr_nav
