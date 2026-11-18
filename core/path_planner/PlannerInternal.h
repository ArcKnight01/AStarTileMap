#pragma once
#include <vector>
#include "GridMap.h"
#include "PathPlanner.h"
#include "PlannerParameters.h"

// Helpers the algorithm files share (AStar.cpp, Dijkstra.cpp, BFS.cpp, DFS.cpp). Not part of the planner's public API:
// include PathPlanner.h to use the planner.
namespace planner_detail {

/**
 * Shared by every algorithm: start and end must be on the map and walkable. The start is never moved.
 *
 * @param map         Map with a "cost" layer.
 * @param parameters  lethalCost.
 * @param start       Start cell (row * columns + column).
 * @param end         End cell (row * columns + column).
 * @return            Found if both are fine (the search can run), else why not.
 */
PlanStatus checkEndpoints(const GridMap& map, const PlannerParameters& parameters, int start, int end);

/**
 * Follows parent from the end back to the start, then reverses.
 *
 * @param parent  Cell each cell was reached from, -1 for the start.
 * @param end     End cell (row * columns + column).
 * @return        Cell indices from start to end.
 */
std::vector<int> retracePath(const std::vector<int>& parent, int end);

/**
 * Best-first search shared by A* (useHeuristic) and Dijkstra's (h = 0). In AStar.cpp.
 *
 * @param map           Map with a "cost" layer.
 * @param parameters    lethalCost, costWeight and allowCornerCutting.
 * @param start         Start cell; must be walkable.
 * @param end           End cell; must be walkable.
 * @param useHeuristic  True for A*, false for Dijkstra's.
 * @return              Status, path, searched cells and path cost.
 */
PathResult searchBestFirst(const GridMap& map, const PlannerParameters& parameters, int start, int end, bool useHeuristic);

} // namespace planner_detail
