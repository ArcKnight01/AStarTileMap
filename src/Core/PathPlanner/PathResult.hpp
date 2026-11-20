#pragma once
#include <limits>
#include <vector>
#include "Cell.hpp"
#include "PathStatus.hpp"


// What a planner returns.
//
//   found     cells holds the path from start to target, both included; total_cost is g_cost( target )
//             (a start equal to the target gives one cell and cost 0)
//   no_path   cells is empty and total_cost is infinity
//
// open_cells and closed_cells are for visualization only (the app lights them orange and purple). They are read off the
// planner's OPEN / CLOSED flags once the search stops (in row-major order, not the order of expansion); both are empty
// when an endpoint check refused the search.
namespace path_planner
{


struct PathResult
{
    PathStatus        status       = PathStatus::no_path;
    std::vector<Cell> cells;
    double            total_cost   = std::numeric_limits<double>::infinity();
    std::vector<Cell> open_cells;   // OPEN when the search stopped
    std::vector<Cell> closed_cells; // CLOSED when the search stopped
};


} // namespace path_planner
