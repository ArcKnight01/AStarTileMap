#pragma once
#include <ostream>
#include <string>
#include "GridMapMessage.hpp"


// Writing a grid_map message as a YAML file in the shape `ros2 topic echo` prints it, so the file is the message itself:
//   ros2 topic pub --once /elevation_map grid_map_msgs/msg/GridMap "$(cat maps/rugged.gridmap)"
// Numbers are written as the shortest text that reads back as the same value, NaN as .nan. The app's and the tests' front
// end only: a ROS 2 node publishes the message instead. (was: the map's saveMessage / writeMessage)
namespace path_planner
{


/**
 * Write a grid_map message as YAML to a stream.
 *
 * @param file     Stream to write to.
 * @param message  The message (Grid::buildMessage).
 */
void writeGridMapMessage( std::ostream & file, const GridMapMessage & message );


/**
 * Save a grid_map message as a YAML file.
 *
 * @param filename  File to write.
 * @param message   The message (Grid::buildMessage).
 * @return          False if the file could not be opened.
 */
bool saveGridMapMessage( const std::string & filename, const GridMapMessage & message );


/**
 * Format a number as YAML float text.
 *
 * @param value  The number (float or double).
 * @return       Shortest round-trip text, always with a "."; NaN as ".nan", infinity as ".inf" / "-.inf".
 */
template <typename Number>
std::string getYamlNumberText( Number value );


} // namespace path_planner
