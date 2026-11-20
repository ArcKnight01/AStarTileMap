#pragma once
#include <string>
#include <vector>
#include "GridMap.hpp"


// Lethal cells (known, T = 0) may be a raised block or a hole, which the traversability alone can't tell apart. The
// elevation can: each connected area of lethal cells is a pit when its mean elevation is below that of the
// traversable cells bordering it, and a wall otherwise. (was: Board::updatePitCells in the app)
namespace path_planner
{


/**
 * Classify every lethal cell as a pit or a wall.
 *
 * @param map             The GridMap: its traversability layer (which cells are lethal or traversable) and its
 *                        elevation layer (metres; NaN unknown).
 * @param elevation_layer Name of the elevation layer.
 * @return                One flag per cell index (row * columns + column): true for a lethal cell in a pit; false for
 *                        walls and every other cell, and everywhere if the map has no elevation layer.
 */
std::vector<bool> buildPitCells( const GridMap & map, const std::string & elevation_layer );


} // namespace path_planner
