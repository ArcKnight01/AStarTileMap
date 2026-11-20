#pragma once
#include <string>
#include <Eigen/Dense>
#include "GridMap.h"


// The terrain now comes from the incoming GridMap itself: its elevation layer is the terrain. Nothing is synthesized
// any more, except the blank map a new map name starts from. (was: dunes, hills, noise and blocks added to an
// "elevation" layer, then run through the feature / traversability / cost pipeline)
//
// Every map the app works with has three layers (names from the YAML configuration):
//   elevation       m, NaN unknown
//   traversability  NaN unknown, 0 blocked, (0, 1] traversable
//   variance        m^2, the elevation's variance, NaN unknown
namespace path_planner
{


/**
 * Build a blank map: flat, fully traversable, with no variance.
 *
 * @param columns               Number of columns.
 * @param rows                  Number of rows.
 * @param resolution            Cell side length in metres.
 * @param elevation_layer       Name of the elevation layer (set to 0 m).
 * @param traversability_layer  Name of the traversability layer (set to 1).
 * @param variance_layer        Name of the variance layer (set to 0 m^2).
 * @return                      The map with its three layers.
 */
GridMap build_flat_grid_map( int columns, int rows, double resolution,
                             const std::string & elevation_layer,
                             const std::string & traversability_layer,
                             const std::string & variance_layer );


/**
 * Get the elevation layer of a GridMap as a matrix (the terrain).
 *
 * @param map    The GridMap (row 0 is the top row, largest y).
 * @param layer  Name of the elevation layer.
 * @return       Matrix of shape (rows, columns), metres; NaN unknown.
 * @throws std::out_of_range  If the map has no such layer.
 */
Eigen::MatrixXd get_elevation_matrix( const GridMap & map, const std::string & layer );


} // namespace path_planner
