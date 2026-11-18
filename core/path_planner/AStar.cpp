#include <cstdint>
#include <limits>
#include <queue>
#include "PathPlanner.h"
#include "PlannerInternal.h"

// A*: best-first search on f = g + h. searchBestFirst() is also Dijkstra's (Dijkstra.cpp calls it with h = 0).

namespace planner_detail {

// (documented in PlannerInternal.h)
PathResult searchBestFirst(const GridMap& map, const PlannerParameters& parameters, int start, int end, bool useHeuristic) {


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

} // namespace planner_detail

PathResult pathfindingAstar(const GridMap& map, const PlannerParameters& parameters, int start, int end) {
	return planner_detail::searchBestFirst(map, parameters, start, end, true);
}
