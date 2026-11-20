#pragma once
#include <vector>
#include "Cell.hpp"
#include "Grid.hpp"


// The implicit eight-connected graph of legal moves on a Grid, shared by both planners. Neighbours are generated on
// demand; search membership (OPEN, CLOSED) belongs to the planner.
//
//   the neighbours of a cell are the eight around it; the planner skips those it may not enter
//   a diagonal move also needs both side cells traversable: no cutting a corner through an unavailable cell
//   D( a, b ) = r * ( sqrt( 2 ) * min( dr, dc ) + | dr - dc | )      octile distance in metres
namespace path_planner
{


class Graph
{
public:
    /**
     * Create the graph of a grid map. Keeps a read-only reference, so the map must outlive the graph.
     *
     * @param map   The grid map (its traversability layer).
     */
    explicit Graph( const Grid & map );


    /**
     * Get the eight cells around the current cell, in a fixed order, without the diagonals that would cut a corner
     * past a cell that is not traversable. Whether a neighbour itself may be entered (inside, known, traversable, not
     * CLOSED) is the planner's check, as in its pseudocode.
     *
     * @param current  Cell moved from.
     * @return         At most eight cells; some may be outside the map, unknown or lethal.
     */
    std::vector<Cell> getNeighbours( const Cell & current ) const;


    /**
     * Get the octile distance between two cells.
     *
     * @param first   First cell.
     * @param second  Second cell.
     * @return        r * ( sqrt( 2 ) * min( dr, dc ) + | dr - dc | ), in metres.
     */
    double getDistance( const Cell & first, const Cell & second ) const;


private:
    const Grid & map;
};


} // namespace path_planner
