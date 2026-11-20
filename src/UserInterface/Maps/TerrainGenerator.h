#pragma once
#include <string>
#include <Eigen/Dense>
#include "Grid.hpp"

// The app's terrain: the incoming Grid's elevation layer, shown by the Terrain and Elevation views, and the blank
// map a new map name in the menu starts from. Nothing is synthesized. (moved from src/Core/Grid: only the app makes
// new maps and draws the terrain; before that, dunes, hills, noise and blocks were added to an "elevation" layer)
//
// Every map has three layers (names from the grid_map section of config/path_planner.yaml):
//   elevation       m, NaN unknown
//   traversability  NaN unknown, 0 lethal, (0, 1] traversable
//   variance        m^2, the elevation's variance, NaN unknown

/**
 * Build a blank map: flat, fully traversable, with no variance.
 *
 * @param rows                 Number of rows.
 * @param columns              Number of columns.
 * @param resolution           Cell side length in metres.
 * @param elevationLayer       Name of the elevation layer (set to 0 m).
 * @param traversabilityLayer  Name of the traversability layer (set to 1).
 * @param varianceLayer        Name of the variance layer (set to 0 m^2).
 * @return                     The map with its three layers.
 */
path_planner::Grid buildFlatGridMap(int rows, int columns, double resolution, const std::string& elevationLayer,
	const std::string& traversabilityLayer, const std::string& varianceLayer);

/**
 * Get the elevation layer of a Grid as a matrix (the terrain).
 *
 * @param map    The Grid (row 0 is the top row, largest y).
 * @param layer  Name of the elevation layer.
 * @return       Matrix of shape (rows, columns), metres; NaN unknown.
 * @throws std::out_of_range  If the map has no such layer.
 */
Eigen::MatrixXd getElevationMatrix(const path_planner::Grid& map, const std::string& layer);
