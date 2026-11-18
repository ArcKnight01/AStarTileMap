#include "PathPlanner.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include "CostValues.h"
#include "PlannerInternal.h"

// What every algorithm shares: walkability, neighbours, distances, step and path cost, the start / end check, the
// path retrace, and findPath(), which picks the algorithm. The algorithms themselves are in AStar.cpp, Dijkstra.cpp,
// BFS.cpp and DFS.cpp.

std::string getPlanStatusText(PlanStatus status) {
	switch (status) {
	case PlanStatus::Found:            return "path found";
	case PlanStatus::StartOutsideMap:  return "start is outside the map";
	case PlanStatus::EndOutsideMap:    return "end is outside the map";
	case PlanStatus::StartNotWalkable: return "start is not walkable";
	case PlanStatus::EndNotWalkable:   return "end is not walkable";
	case PlanStatus::NoPath:           return "no path";
	}
	return "no path";
}

bool isWalkable(const GridMap& map, const PlannerParameters& parameters, int cell) {
	return !isLethalCost(map.getLayer("cost")[cell], parameters.lethalCost);
}

void getNeighbours(const GridMap& map, const PlannerParameters& parameters, int cell, std::vector<int>& neighbours) {


	// pseudo-code:
	// for each of the 8 offsets (dx, dy):  m = n + (dx, dy)
	//     skip m if it is off the map or not walkable
	//     skip a diagonal m if corner cutting is off and either side cell (n + (dx, 0), n + (0, dy)) is not walkable


	neighbours.clear();
	const std::vector<float>& cost = map.getLayer("cost");
	int column = map.getColumn(cell), row = map.getRow(cell);
	auto walkable = [&](int c, int r) {
		return map.isInside(c, r) && !isLethalCost(cost[map.getIndex(c, r)], parameters.lethalCost);
	};
	for (int dy = -1; dy <= 1; dy++) {
		for (int dx = -1; dx <= 1; dx++) {
			if (dx == 0 && dy == 0) continue;
			if (!walkable(column + dx, row + dy)) continue;
			if (dx != 0 && dy != 0 && !parameters.allowCornerCutting
				&& (!walkable(column + dx, row) || !walkable(column, row + dy))) continue;
			neighbours.push_back(map.getIndex(column + dx, row + dy));
		}
	}
}

double getOctileDistance(const GridMap& map, int cellA, int cellB) {
	int dx = std::abs(map.getColumn(cellA) - map.getColumn(cellB));
	int dy = std::abs(map.getRow(cellA) - map.getRow(cellB));
	return map.getResolution() * (std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy));
}

double getDistance(const GridMap& map, int cellA, int cellB) {
	double dx = map.getColumn(cellA) - map.getColumn(cellB);
	double dy = map.getRow(cellA) - map.getRow(cellB);
	return map.getResolution() * std::sqrt(dx * dx + dy * dy);
}

double getMinimumWalkableCost(const GridMap& map, const PlannerParameters& parameters) {
	const std::vector<float>& cost = map.getLayer("cost");
	double lowest = std::numeric_limits<double>::infinity();
	for (float value : cost) {
		if (!isLethalCost(value, parameters.lethalCost)) lowest = std::min(lowest, (double)value);
	}
	return std::isinf(lowest) ? 0.0 : lowest;
}

double getHeuristic(const GridMap& map, const PlannerParameters& parameters, double minimumCost, int cell, int goal) {
	//max(0, ...): a negative cost could make the factor negative; 0 keeps h a lower bound
	return std::max(0.0, 1.0 + parameters.costWeight * minimumCost) * getOctileDistance(map, cell, goal);
}

double getStepCost(const GridMap& map, const PlannerParameters& parameters, int fromCell, int toCell) {
	const std::vector<float>& cost = map.getLayer("cost");
	return getDistance(map, fromCell, toCell) * (1.0 + parameters.costWeight * 0.5 * (cost[fromCell] + cost[toCell]));
}

double getPathCost(const GridMap& map, const PlannerParameters& parameters, const std::vector<int>& path) {
	double total = 0;
	for (std::size_t i = 1; i < path.size(); i++) {
		total += getStepCost(map, parameters, path[i - 1], path[i]);
	}
	return total;
}

namespace planner_detail {

// (both documented in PlannerInternal.h)
PlanStatus checkEndpoints(const GridMap& map, const PlannerParameters& parameters, int start, int end) {
	if (!map.hasLayer("cost")) return PlanStatus::NoPath;
	if (start < 0 || start >= map.getCellCount()) return PlanStatus::StartOutsideMap;
	if (end < 0 || end >= map.getCellCount()) return PlanStatus::EndOutsideMap;
	if (!isWalkable(map, parameters, start)) return PlanStatus::StartNotWalkable;
	if (!isWalkable(map, parameters, end)) return PlanStatus::EndNotWalkable;
	return PlanStatus::Found;
}

std::vector<int> retracePath(const std::vector<int>& parent, int end) {
	std::vector<int> path;
	for (int cell = end; cell != -1; cell = parent[cell]) {
		path.push_back(cell);
	}
	std::reverse(path.begin(), path.end());
	return path;
}

} // namespace planner_detail

PathResult findPath(const GridMap& map, const PlannerParameters& parameters, PathAlgorithm algorithm, int start, int end) {
	switch (algorithm) {
	case PathAlgorithm::AStar:    return pathfindingAstar(map, parameters, start, end);
	case PathAlgorithm::Dijkstra: return pathfindingDijkstra(map, parameters, start, end);
	case PathAlgorithm::BFS:      return pathfindingBFS(map, parameters, start, end);
	case PathAlgorithm::DFS:      return pathfindingDFS(map, parameters, start, end);
	}
	return pathfindingAstar(map, parameters, start, end);
}
