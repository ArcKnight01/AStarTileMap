#pragma once
#include <optional>
#include <string>
#include "Configuration.hpp"
#include "GridMapMessage.hpp"


// Reading the core's YAML files with yaml-cpp: the configuration (config/path_planner.yaml) and map files (a
// grid_map_msgs/msg/GridMap as `ros2 topic echo` prints it, maps/<name>.gridmap).
//
// This is the app's and the tests' front end only. A ROS 2 node (later) does not read these files: it fills Configuration
// from its declared parameters and GridMapMessage from its grid_map_msgs subscription, so it need not link this library.
// (was: Configuration.cpp's loadConfiguration, and the hand-written YAML parser in the map's loadMessage)
namespace path_planner
{


/**
 * Load the core's configuration from a YAML file.
 *
 * @param filename  The YAML file (sections grid_map and planner; other sections, such as user_interface, are ignored).
 * @return          The configuration; a missing file or key keeps the default, and loaded says whether the file was read.
 * @throws YAML::Exception  If the file exists but is not valid YAML, or a value has the wrong type.
 */
Configuration loadConfiguration( const std::string & filename );


/**
 * Load a grid_map message from a YAML file.
 *
 * @param filename  The file, as `ros2 topic echo` prints a grid_map_msgs/msg/GridMap (block or flow sequences; ".nan"
 *                  for unknown values).
 * @return          The message, or none if the file is missing, is not YAML, or lacks a field Grid::updateFromMessage needs.
 */
std::optional<GridMapMessage> loadGridMapMessage( const std::string & filename );


} // namespace path_planner
