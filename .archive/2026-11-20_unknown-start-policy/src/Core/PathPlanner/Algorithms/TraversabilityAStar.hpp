#pragma once
#include <optional>
#include <vector>
#include "Cell.hpp"
#include "GridMap.hpp"
#include "PathResult.hpp"


// Traversability-weighted A* on the eight-connected Graph.
//
//   g( s ) = 0
//   cost to neighbour v through u:   g( u ) + D( u, v ) * [ 1 + w_T * ( 1 - T( v ) ) ]
//   h( v ) = D( v, t ),   f( v ) = g( v ) + h( v )          OPEN picks the lowest f, ties by the lower h
//
// T( v ) is the destination cell's score and w_T >= 0 the traversability weight. A move costs at least its geometric
// length (T <= 1), so octile distance stays a consistent heuristic. With w_T = 0, or T = 1 everywhere traversable, this
// gives the same costs as distance-only A* (AStar.hpp).
//
// The workspace buffers are kept between calls and reset at the start of each search, so only their capacity is
// reused; costs and parents are valid for the current search only.
//
// Endpoint check: strict by default (start and target must be traversable). With allow_unknown_start, the Go2
// start-cell policy applies instead: an unknown start cell (the robot's own sensor blind spot) is accepted, and the
// first move must still enter a known traversable cell and pass the corner rule.
namespace path_planner
{


class TraversabilityAStar
{
public:
    /**
     * Create the planner.
     *
     * @param w_T                  Traversability weight, finite and >= 0 (0 gives distance-only costs).
     * @param allow_unknown_start  True to accept an unknown start cell (the start-cell policy); false for the strict check.
     */
    explicit TraversabilityAStar( double w_T, bool allow_unknown_start = false );


    /**
     * Find the cheapest path from start to target, weighting each move by the traversability it enters.
     *
     * @param map     The grid map (its traversability layer).
     * @param start   Start cell, possibly outside the map.
     * @param target  Target cell, possibly outside the map.
     * @return        found with the cells and g( target ), or no_path with no cells and infinite cost.
     */
    PathResult solvePath( const GridMap & map, const Cell & start, const Cell & target );


private:
    double w_T;
    bool   allow_unknown_start;


    // workspace, indexed by map.getIndexFromCell( cell )
    std::vector<Cell>                open;
    std::vector<bool>                in_open;
    std::vector<bool>                in_closed;
    std::vector<double>              g_cost;
    std::vector<double>              h_cost;
    std::vector<std::optional<Cell>> parent;
};


} // namespace path_planner
