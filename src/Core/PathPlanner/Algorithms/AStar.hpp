#pragma once
#include <optional>
#include <vector>
#include "Cell.hpp"
#include "Grid.hpp"
#include "PathResult.hpp"


// Distance-only A* on the eight-connected Graph.
//
//   g( s ) = 0
//   cost to neighbour v through u:   g( u ) + D( u, v )
//   h( v ) = D( v, t ),   f( v ) = g( v ) + h( v )          OPEN picks the lowest f
//
// The workspace buffers are kept between calls and reset at the start of each search, so only their capacity is
// reused; costs and parents are valid for the current search only.
//
// Endpoint check: start and target must be traversable (inside, known, not lethal). An unknown start is refused.
// (the Go2 start-cell policy, which accepted an unknown start, is archived: .archive/2026-11-20_unknown-start-policy)
namespace path_planner
{


class AStar
{
public:
    /**
     * Create the planner (its workspace starts empty).
     */
    AStar();


    /**
     * Find the shortest path from start to target.
     *
     * @param map     The grid map (its traversability layer).
     * @param start   Start cell, possibly outside the map.
     * @param target  Target cell, possibly outside the map.
     * @return        found with the cells and g( target ), or no_path with no cells and infinite cost.
     */
    PathResult solvePath( const Grid & map, const Cell & start, const Cell & target );


private:
    /**
     * Assemble the result once the search stops: the path (found) or none (no_path), and OPEN / CLOSED for the app.
     *
     * @param map     The grid map the search ran on.
     * @param target  The target cell if the path has been found; none if OPEN ran out.
     * @return        The planner's result.
     */
    PathResult buildResult( const Grid & map, const std::optional<Cell> & target ) const;





    // workspace, indexed by map.getIndexFromCell( cell )
    std::vector<Cell>                open;
    std::vector<bool>                in_open;
    std::vector<bool>                in_closed;
    std::vector<double>              g_cost;
    std::vector<double>              h_cost;
    std::vector<std::optional<Cell>> parent;
};


} // namespace path_planner
