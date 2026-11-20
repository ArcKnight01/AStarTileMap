#pragma once
#include <string>
#include <vector>
#include <Eigen/Dense>
#include "Cell.hpp"
#include "GridMap.h"


// The bridge between the two grid types: GridMap (named layers; cells as (column, row) or a flat index
// row * columns + column; world positions in metres) and the planner's Cell (row, column). Everything that converts
// between them lives here, so the reversed argument orders meet in one place. Also: making sure a map has the layers
// the core reads (the boundary check the design doc gives decodeGridMap).
// (was: Board::getCell / Board::getTileIndex in the app, and the layer check in Board::importBoard)
namespace path_planner
{


/**
 * Get the planner Cell of a GridMap cell index.
 *
 * @param map    The GridMap.
 * @param index  Cell index, row * columns + column (on the map).
 * @return       Cell( row, column ).
 */
Cell getCell( const GridMap & map, int index );


/**
 * Get the GridMap cell index of a planner Cell. The cell must be on the map.
 *
 * @param map   The GridMap.
 * @param cell  Cell( row, column ).
 * @return      row * columns + column.
 */
int getIndex( const GridMap & map, const Cell & cell );


/**
 * Get the world position of a cell's centre.
 *
 * @param map   The GridMap (map centred on (0, 0), x to the right, y upward).
 * @param cell  Cell( row, column ).
 * @return      ( x, y ) in metres.
 */
Eigen::Vector2d getCellPosition( const GridMap & map, const Cell & cell );


/**
 * Add every listed layer the map lacks, filled as unknown (NaN), so nothing is made up.
 *
 * @param map     The GridMap; gets the missing layers.
 * @param layers  The layer names the core reads (elevation, traversability, variance).
 * @return        The names of the layers that were added (empty if none were missing).
 */
std::vector<std::string> addMissingLayers( GridMap & map, const std::vector<std::string> & layers );


} // namespace path_planner
