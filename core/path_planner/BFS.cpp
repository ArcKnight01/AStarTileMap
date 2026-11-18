#include <cstdint>
#include "PathPlanner.h"
#include "PlannerInternal.h"

// Breadth-first search: a queue (first in, first out). Fewest steps; it ignores the cost layer apart from lethal cells.
PathResult pathfindingBFS(const GridMap& map, const PlannerParameters& parameters, int start, int end) {
	PathResult result;
	result.status = planner_detail::checkEndpoints(map, parameters, start, end);
	if (result.status != PlanStatus::Found) return result;
	result.status = PlanStatus::NoPath;

	std::vector<int> parent(map.getCellCount(), -1);
	std::vector<std::uint8_t> discovered(map.getCellCount(), 0);
	std::vector<int> queue;
	std::vector<int> neighbours;
	std::size_t front = 0;
	queue.push_back(start);
	discovered[start] = 1;

	while (front < queue.size()) {
		int current = queue[front];
		front++;
		result.searchedCells.push_back(current);
		if (current == end) {
			result.status = PlanStatus::Found;
			result.path = planner_detail::retracePath(parent, end);
			result.cost = getPathCost(map, parameters, result.path);
			return result;
		}
		getNeighbours(map, parameters, current, neighbours);
		for (int neighbour : neighbours) {
			if (!discovered[neighbour]) {
				discovered[neighbour] = 1;
				parent[neighbour] = current;
				queue.push_back(neighbour);
			}
		}
	}
	return result;
}
