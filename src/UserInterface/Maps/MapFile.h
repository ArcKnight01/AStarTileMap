#pragma once
#include <string>
#include "Grid.hpp"

// The app's map files: the grid_map message (YamlReader / YamlWriter, then Grid::updateFromMessage / buildMessage) plus the start and goal the user placed.
// The start and goal are not part of the message, so they are saved next to it in maps/<name>.endpoints.yaml as world
// positions in metres in the map frame (like a start pose and a goal in ROS):
//   # start and goal of the path ...
//   start:
//     x: -2.35
//     y: 1.75
//   goal: ...
// (moved from src/Core/Grid/GridMapFile: the start and goal are user input. The endpoints are now read with yaml-cpp.)

/**
 * Get the name of the file that holds a map's start and goal: "maps/x.gridmap" -> "maps/x.endpoints.yaml".
 *
 * @param filename  Name of the map file.
 * @return          Name of its endpoints file.
 */
std::string getEndpointsFilename(const std::string& filename);

// A missing cell (-1) is left out.
/**
 * Save the start and goal cells as world positions (metres) in a small YAML file.
 *
 * @param filename    File to write (maps/<name>.endpoints.yaml).
 * @param map         The map the cells belong to (for their positions).
 * @param startIndex  Start cell (row * columns + column), or -1.
 * @param goalIndex    Goal cell, or -1.
 * @return            False if the file could not be opened.
 */
bool saveEndpoints(const std::string& filename, const path_planner::Grid& map, int startIndex, int goalIndex);

// A missing file, a missing entry, or a position outside the map gives -1 (none).
/**
 * Load the start and goal cells from an endpoints file.
 *
 * @param filename    File to read.
 * @param map         The map the positions are looked up in.
 * @param startIndex  Filled with the start cell, or -1.
 * @param goalIndex    Filled with the goal cell, or -1.
 */
void loadEndpoints(const std::string& filename, const path_planner::Grid& map, int& startIndex, int& goalIndex);

/**
 * Save a map and its start / goal: the grid_map message to filename, the endpoints next to it.
 *
 * @param filename    Map file to write; the endpoints go to getEndpointsFilename(filename).
 * @param map         The map, every layer.
 * @param startIndex  Start cell (row * columns + column), or -1.
 * @param goalIndex    Goal cell, or -1.
 * @return            False if the map file could not be written.
 */
bool saveGridMap(const std::string& filename, const path_planner::Grid& map, int startIndex, int goalIndex);

/**
 * Load a map and its start / goal (each -1 if there is none).
 *
 * @param filename    Map file to read; the endpoints come from getEndpointsFilename(filename).
 * @param map         Filled with the map.
 * @param startIndex  Filled with the start cell, or -1.
 * @param goalIndex    Filled with the goal cell, or -1.
 * @return            False if the map file is missing or not in this format.
 */
bool loadGridMap(const std::string& filename, path_planner::Grid& map, int& startIndex, int& goalIndex);
