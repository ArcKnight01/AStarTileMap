#include "PathPlanner.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <queue>
#include "CostValues.h"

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

/**
 * Shared by every algorithm: start and end must be on the map and walkable. The start is never moved.
 *
 * @param map         Map with a "cost" layer.
 * @param parameters  lethalCost.
 * @param start       Start cell (row * columns + column).
 * @param end         End cell (row * columns + column).
 * @return            Found if both are fine (the search can run), else why not.
 */
static PlanStatus checkEndpoints(const GridMap& map, const PlannerParameters& parameters, int start, int end) {
	if (!map.hasLayer("cost")) return PlanStatus::NoPath;
	if (start < 0 || start >= map.getCellCount()) return PlanStatus::StartOutsideMap;
	if (end < 0 || end >= map.getCellCount()) return PlanStatus::EndOutsideMap;
	if (!isWalkable(map, parameters, start)) return PlanStatus::StartNotWalkable;
	if (!isWalkable(map, parameters, end)) return PlanStatus::EndNotWalkable;
	return PlanStatus::Found;
}

/**
 * Follows parent from the end back to the start, then reverses.
 *
 * @param parent  Cell each cell was reached from, -1 for the start.
 * @param end     End cell (row * columns + column).
 * @return        Cell indices from start to end.
 */
static std::vector<int> retracePath(const std::vector<int>& parent, int end) {
	std::vector<int> path;
	for (int cell = end; cell != -1; cell = parent[cell]) {
		path.push_back(cell);
	}
	std::reverse(path.begin(), path.end());
	return path;
}

PathResult findPath(const GridMap& map, const PlannerParameters& parameters, PathAlgorithm algorithm, int start, int end) {
	switch (algorithm) {
	case PathAlgorithm::AStar:    return pathfindingAstar(map, parameters, start, end);
	case PathAlgorithm::Dijkstra: return pathfindingDijkstra(map, parameters, start, end);
	case PathAlgorithm::BFS:      return pathfindingBFS(map, parameters, start, end);
	case PathAlgorithm::DFS:      return pathfindingDFS(map, parameters, start, end);
	}
	return pathfindingAstar(map, parameters, start, end);
}

/**
 * Best-first search shared by A* (useHeuristic) and Dijkstra's (h = 0).
 *
 * @param map           Map with a "cost" layer.
 * @param parameters    lethalCost, costWeight and allowCornerCutting.
 * @param start         Start cell; must be walkable.
 * @param end           End cell; must be walkable.
 * @param useHeuristic  True for A*, false for Dijkstra's.
 * @return              Status, path, searched cells and path cost.
 */
static PathResult searchBestFirst(const GridMap& map, const PlannerParameters& parameters, int start, int end, bool useHeuristic) {


	// pseudo-code:
	// g(s) = 0;  OPEN = { (f = h(s), h(s), s) }   (a binary min-heap on f, ties: lower h)
	// while OPEN is not empty:
	//     n = pop OPEN;  if n is CLOSED: skip it (a stale entry: n was pushed again with a lower g and already expanded)
	//     CLOSED(n) = true
	//     if n == goal: retrace the parents from the goal; done
	//     for each neighbour m not CLOSED:
	//         g~ = g(n) + stepCost(n, m)
	//         if g~ < g(m):  g(m) = g~,  parent(m) = n,  push (g~ + h(m), h(m), m) onto OPEN
	// OPEN empty: no path
	// (h is consistent, so the first time a cell is popped its g is final: CLOSED cells are never reopened, and
	//  pushing again instead of decreasing a key costs only a few stale entries.)


	struct OpenEntry {
		double f, h;
		int cell;
	};
	struct LaterFirst { //std::priority_queue keeps the "largest" on top, so this puts the lowest f (then h) there
		bool operator()(const OpenEntry& a, const OpenEntry& b) const {
			return a.f > b.f || (a.f == b.f && a.h > b.h);
		}
	};

	PathResult result;
	result.status = checkEndpoints(map, parameters, start, end);
	if (result.status != PlanStatus::Found) return result;
	result.status = PlanStatus::NoPath;


	int cellCount = map.getCellCount();
	double minimumCost = useHeuristic ? getMinimumWalkableCost(map, parameters) : 0.0;
	auto heuristic = [&](int cell) { return useHeuristic ? getHeuristic(map, parameters, minimumCost, cell, end) : 0.0; };
	std::vector<double> gCost(cellCount, std::numeric_limits<double>::infinity());
	std::vector<int> parent(cellCount, -1);
	std::vector<std::uint8_t> closed(cellCount, 0);
	std::priority_queue<OpenEntry, std::vector<OpenEntry>, LaterFirst> open;
	std::vector<int> neighbours;

	gCost[start] = 0;
	double hStart = heuristic(start);
	open.push({ hStart, hStart, start });


	while (!open.empty()) {
		int current = open.top().cell;
		open.pop();
		if (closed[current]) continue; //stale entry
		closed[current] = 1;
		result.searchedCells.push_back(current); //shown in purple

		if (current == end) {
			result.status = PlanStatus::Found;
			result.path = retracePath(parent, end);
			result.cost = getPathCost(map, parameters, result.path);
			return result;
		}

		getNeighbours(map, parameters, current, neighbours);
		for (int neighbour : neighbours) {
			if (closed[neighbour]) continue;
			double tentative = gCost[current] + getStepCost(map, parameters, current, neighbour);
			if (tentative < gCost[neighbour]) {
				gCost[neighbour] = tentative;
				parent[neighbour] = current;
				double h = heuristic(neighbour);
				open.push({ tentative + h, h, neighbour });
			}
		}
	}


	return result; //OPEN ran out without reaching the end: no path exists
}

PathResult pathfindingAstar(const GridMap& map, const PlannerParameters& parameters, int start, int end) {
	return searchBestFirst(map, parameters, start, end, true);
}

PathResult pathfindingDijkstra(const GridMap& map, const PlannerParameters& parameters, int start, int end) {
	return searchBestFirst(map, parameters, start, end, false);
}

// Breadth-first search: a queue (first in, first out). Fewest steps; it ignores the cost layer apart from lethal cells.
PathResult pathfindingBFS(const GridMap& map, const PlannerParameters& parameters, int start, int end) {
	PathResult result;
	result.status = checkEndpoints(map, parameters, start, end);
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
			result.path = retracePath(parent, end);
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

// Depth-first search: a stack (last in, first out) of (cell, the cell it was reached from). Finds a path if one
// exists, usually a long, winding one; ignores the cost layer apart from lethal cells.
PathResult pathfindingDFS(const GridMap& map, const PlannerParameters& parameters, int start, int end) {
	PathResult result;
	result.status = checkEndpoints(map, parameters, start, end);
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
			result.path = retracePath(parent, end);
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
