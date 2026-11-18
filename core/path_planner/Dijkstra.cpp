#include "PathPlanner.h"
#include "PlannerInternal.h"

// Dijkstra's algorithm: A*'s search (AStar.cpp, searchBestFirst) with h = 0, so it always expands the cheapest cell
// found so far and spreads out evenly instead of heading for the goal.
PathResult pathfindingDijkstra(const GridMap& map, const PlannerParameters& parameters, int start, int end) {
	return planner_detail::searchBestFirst(map, parameters, start, end, false);
}
