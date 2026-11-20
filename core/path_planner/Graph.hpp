#pragma once
#include <vector>
#include "Cell.hpp"
#include "Grid.hpp"


// The implicit eight-connected graph of legal moves on a Grid, shared by both planners. Neighbours are generated on
// demand; search membership (OPEN, CLOSED) belongs to the planner.
//
//   a move may enter only a traversable cell (inside, known, 0 < T <= 1)
//   a diagonal move also needs both side cells traversable: no cutting a corner through an unavailable cell
//   D( a, b ) = r * ( sqrt( 2 ) * min( dr, dc ) + | dr - dc | )      octile distance in metres
namespace path_planner
{


class Graph
{
public:
    /**
     * Create the graph of a grid. Keeps a read-only reference, so the grid must outlive the graph.
     *
     * @param grid  The traversability grid.
     */
    explicit Graph( const Grid & grid );


    /**
     * Get the cells a move from the current cell may enter, in a fixed order of the eight offsets.
     *
     * @param current  Cell moved from; it may itself be unknown (the unknown-start policy).
     * @return         At most eight traversable neighbours that pass the corner rule.
     */
    std::vector<Cell> get_neighbours( const Cell & current ) const;


    /**
     * Get the octile distance between two cells.
     *
     * @param first   First cell.
     * @param second  Second cell.
     * @return        r * ( sqrt( 2 ) * min( dr, dc ) + | dr - dc | ), in metres.
     */
    double get_distance( const Cell & first, const Cell & second ) const;


private:
    const Grid & grid;
};


} // namespace path_planner
