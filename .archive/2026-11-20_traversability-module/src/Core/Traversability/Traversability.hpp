#pragma once
#include "GridMap.hpp"


// Bare bones: traversability is not estimated here. It arrives as a layer of the incoming GridMap (for example
// Elevation Mapping CuPy's "traversability"), and this module only brings that layer to the core contract.
// (was also: getTraversabilityMatrix and buildGrid, which copied the layer into the planner's separate Grid; the planners
//  now read the GridMap itself. Old version: .archive/2026-11-20_grid-merge)
//
// Core contract:  NaN unknown,  0 known but not traversable,  0 < T <= 1 traversable.
namespace path_planner
{


/**
 * Bring one traversability score to the core contract.
 *
 * @param value  Score from the GridMap layer.
 * @return       NaN stays NaN (unknown); value <= 0 gives 0 (lethal); value > 1 gives 1; otherwise value.
 */
double normalizeTraversability( double value );


/**
 * Bring the map's traversability layer to the core contract, in place.
 *
 * @param map  The GridMap; its traversability layer (GridMap::getTraversabilityLayer) must exist.
 */
void normalizeTraversabilityLayer( GridMap & map );


} // namespace path_planner
