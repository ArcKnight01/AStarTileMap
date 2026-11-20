#pragma once
#include <optional>
#include <vector>
#include "Cell.hpp"
#include "GridMap.hpp"
#include "PathResult.hpp"


// Distance-only A* on the eight-connected Graph.
//
//   g( s ) = 0
//   cost to neighbour v through u:   g( u ) + D( u, v )
//   h( v ) = D( v, t ),   f( v ) = g( v ) + h( v )          OPEN picks the lowest f, ties by the lower h
//
// The workspace buffers are kept between calls and reset at the start of each search, so only their capacity is
// reused; costs and parents are valid for the current search only.
//
// Endpoint check: strict by default (start and target must be traversable). With allow_unknown_start, the Go2
// start-cell policy applies instead: an unknown start cell (the robot's own sensor blind spot) is accepted, and the
// first move must still enter a known traversable cell and pass the corner rule.
namespace path_planner
{


class AStar
{
public:
    /**
     * Create the planner.
     *
     * @param allow_unknown_start  True to accept an unknown start cell (the start-cell policy); false for the strict check.
     */
    explicit AStar( bool allow_unknown_start = false );


    /**
     * Find the shortest path from start to target.
     *
     * @param map     The grid map (its traversability layer).
     * @param start   Start cell, possibly outside the map.
     * @param target  Target cell, possibly outside the map.
     * @return        found with the cells and g( target ), or no_path with no cells and infinite cost.
     */
    PathResult solvePath( const GridMap & map, const Cell & start, const Cell & target );


private:
    bool allow_unknown_start;


    // workspace, indexed by map.getIndexFromCell( cell )
    std::vector<Cell>                open;
    std::vector<bool>                in_open;
    std::vector<bool>                in_closed;
    std::vector<double>              g_cost;
    std::vector<double>              h_cost;
    std::vector<std::optional<Cell>> parent;
};


} // namespace path_planner
