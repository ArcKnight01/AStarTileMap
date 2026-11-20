#pragma once
#include <string>
#include <Eigen/Dense>
#include "GridMap.h"
#include "Grid.hpp"


// Bare bones: traversability is no longer estimated here. It arrives as a layer of the incoming GridMap (for example
// Elevation Mapping CuPy's "traversability"), and this module only brings it to the core contract and builds the
// planner's Grid from it. (was: slope, roughness and step from the elevation, after Wermelinger et al. / ETH's
// traversability_estimation, in TerrainFeatures.cpp and Traversability.cpp)
//
// Core contract:  NaN unknown,  0 known but not traversable,  0 < T <= 1 traversable.
namespace path_planner
{


/**
 * Bring one traversability score to the core contract.
 *
 * @param value  Score from the GridMap layer.
 * @return       NaN stays NaN (unknown); value <= 0 gives 0 (blocked); value > 1 gives 1; otherwise value.
 */
double normalize_traversability( double value );


/**
 * Get a traversability layer of a GridMap as a matrix, normalized to the core contract.
 *
 * @param map    The GridMap (row 0 is the top row, largest y).
 * @param layer  Name of the traversability layer.
 * @return       Matrix of shape (rows, columns); entry (r, c) is the layer's value at column c, row r.
 * @throws std::out_of_range  If the map has no such layer.
 */
Eigen::MatrixXd get_traversability_matrix( const GridMap & map, const std::string & layer );


/**
 * Build the planner's Grid from a GridMap's traversability layer.
 *
 * @param map    The GridMap.
 * @param layer  Name of the traversability layer.
 * @return       Grid of the normalized traversability, at the map's resolution.
 */
Grid build_grid( const GridMap & map, const std::string & layer );


} // namespace path_planner
