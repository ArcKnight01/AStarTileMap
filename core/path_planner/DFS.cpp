#include <cstdint>
#include <utility>
#include "PathPlanner.h"
#include "PlannerInternal.h"

// Depth-first search: a stack (last in, first out) of (cell, the cell it was reached from). Finds a path if one
// exists, usually a long, winding one; ignores the cost layer apart from lethal cells.
PathResult pathfindingDFS(const GridMap& map, const PlannerParameters& parameters, int start, int end) {
	PathResult result;
	result.status = planner_detail::checkEndpoints(map, parameters, start, end);
	if (result.status != PlanStatus::Found) return result;
	result.status = PlanStatus::NoPath;

	std::vector<int> parent(map.getCellCount(), -1);
	std::vector<std::uint8_t> visited(map.getCellCount(), 0);
	std::vector<std::pair<int, int>> stack;
	std::vector<int> neighbours;
	stack.push_back(std::make_pair(start, -1));

	while (!stack.empty()) {
		std::pair<int, int> top = stack.back();
		stack.pop_back();
		int current = top.first;
		if (visited[current]) {
			continue;
		}
		visited[current] = 1;
		parent[current] = top.second;
		result.searchedCells.push_back(current);
		if (current == end) {
			result.status = PlanStatus::Found;
			result.path = planner_detail::retracePath(parent, end);
			result.cost = getPathCost(map, parameters, result.path);
			return result;
		}
		getNeighbours(map, parameters, current, neighbours);
		for (int neighbour : neighbours) {
			if (!visited[neighbour]) {
				stack.push_back(std::make_pair(neighbour, current));
			}
		}
	}
	return result;
}
