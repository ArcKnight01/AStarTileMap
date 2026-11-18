#pragma once
#include <string>
#include <vector>
#include "GridMap.h"
#include "PlannerParameters.h"

// Path planning on the "cost" layer of a GridMap. The planner module reads only that layer, so the cost map can come
// from this repo's costmap module or from anywhere else (a ROS topic, a file).
//
//   walkable(n)  cost(n) < lethalCost (unknown / NaN is never walkable)
//   neighbours   the 8 cells around n that are on the map and walkable; with allowCornerCutting false, a diagonal
//                step also needs both cells beside it walkable, so the path never squeezes past a lethal corner
//   step cost    d(n, m) * ( 1 + costWeight * ( cost(n) + cost(m) ) / 2 )        d in metres: res or res * sqrt(2)
//                the exact line integral of 1 + costWeight * cost along the step (half of it in each cell)
//   heuristic    ( 1 + costWeight * cMin ) * octile(n, goal)                       cMin = cheapest walkable cost
//                octile(n, g) = res * ( max(|dx|, |dy|) + (sqrt(2) - 1) * min(|dx|, |dy|) ): the shortest 8-connected
//                distance on open ground, so h never overestimates and is consistent: A* returns the cheapest path and
//                never has to reopen a closed cell. Costs must be >= 0 (the cost map writes 0 .. 0.5).

// The algorithms the menu's dropdown (and the PLAYING side panel's dropdown) can choose from.
// To add one: add it here and to getPathAlgorithmNames() (same order), write its pathfinding...() function in a
// file of its own (like AStar.cpp, Dijkstra.cpp, BFS.cpp, DFS.cpp; shared helpers are in PlannerInternal.h), add the
// file to core/CMakeLists.txt, and call it from findPath() in PathPlanner.cpp.
enum class PathAlgorithm {
	AStar,
	Dijkstra,
	BFS,
	DFS
};
/**
 * Get the display names of the algorithms.
 *
 * @return  The names, in the order of PathAlgorithm.
 */
inline std::vector<std::string> getPathAlgorithmNames() {
	return { "A*", "Dijkstra's", "BFS", "DFS" };
}
/**
 * Get the display name of an algorithm.
 *
 * @param algorithm  The algorithm.
 * @return           Its name, e.g. "A*".
 */
inline std::string getPathAlgorithmName(PathAlgorithm algorithm) {
	return getPathAlgorithmNames()[(int)algorithm];
}

// Why a plan has (or has no) path.
enum class PlanStatus {
	Found,             //path holds the cells from start to end
	StartOutsideMap,   //start is not a cell of the map
	EndOutsideMap,     //end is not a cell of the map
	StartNotWalkable,  //start is lethal or unknown: the planner never moves it (the caller must fix the start)
	EndNotWalkable,    //end is lethal or unknown
	NoPath             //OPEN ran out: the end can't be reached from the start
};
/**
 * Get a short description of a plan status, for logs and the app's panel.
 *
 * @param status  The status.
 * @return        For example "start is not walkable".
 */
std::string getPlanStatusText(PlanStatus status);

struct PathResult {
	PlanStatus status = PlanStatus::NoPath;
	std::vector<int> path;          //cell indices from start to end (both included); empty unless status is Found
	std::vector<int> searchedCells; //every cell the algorithm evaluated, in order (drawn purple)
	double cost = 0;                //total step cost of the path (metres-weighted), comparable between algorithms
};

/**
 * Check whether a cell can be entered.
 *
 * @param map         Map with a "cost" layer.
 * @param parameters  lethalCost.
 * @param cell        Cell index (row * columns + column); must be on the map.
 * @return            True if its cost is below lethalCost (and not unknown).
 */
bool isWalkable(const GridMap& map, const PlannerParameters& parameters, int cell);
/**
 * Get the cells a search may step to from a cell.
 *
 * @param map         Map with a "cost" layer.
 * @param parameters  lethalCost and allowCornerCutting.
 * @param cell        Cell stepped from (row * columns + column).
 * @param neighbours  Cleared, then filled with the walkable neighbours (at most 8).
 */
void getNeighbours(const GridMap& map, const PlannerParameters& parameters, int cell, std::vector<int>& neighbours);
/**
 * Octile distance between two cells in metres: the shortest 8-connected distance on open ground.
 *
 * @param map    The map (columns, rows and resolution).
 * @param cellA  First cell (row * columns + column).
 * @param cellB  Second cell.
 * @return       res * ( max(|dx|, |dy|) + (sqrt(2) - 1) * min(|dx|, |dy|) ).
 */
double getOctileDistance(const GridMap& map, int cellA, int cellB);
/**
 * Straight-line distance between two cell centres in metres.
 *
 * @param map    The map (columns, rows and resolution).
 * @param cellA  First cell (row * columns + column).
 * @param cellB  Second cell.
 * @return       res * sqrt(dx^2 + dy^2).
 */
double getDistance(const GridMap& map, int cellA, int cellB);
/**
 * Lowest cost among the walkable cells, for the heuristic.
 *
 * @param map         Map with a "cost" layer.
 * @param parameters  lethalCost.
 * @return            The cheapest walkable cost; 0 if no cell is walkable.
 */
double getMinimumWalkableCost(const GridMap& map, const PlannerParameters& parameters);
/**
 * A*'s heuristic: a lower bound on the cost from a cell to the goal.
 *
 * @param map         The map.
 * @param parameters  costWeight.
 * @param minimumCost getMinimumWalkableCost() of the map.
 * @param cell        Cell (row * columns + column).
 * @param goal        Goal cell.
 * @return            ( 1 + costWeight * minimumCost ) * octile(cell, goal).
 */
double getHeuristic(const GridMap& map, const PlannerParameters& parameters, double minimumCost, int cell, int goal);
/**
 * Cost of stepping from one cell to a neighbour.
 *
 * @param map         Map with a "cost" layer.
 * @param parameters  costWeight.
 * @param fromCell    Cell stepped from (row * columns + column).
 * @param toCell      Neighbouring cell stepped to.
 * @return            d(from, to) * ( 1 + costWeight * ( cost(from) + cost(to) ) / 2 ), d in metres.
 */
double getStepCost(const GridMap& map, const PlannerParameters& parameters, int fromCell, int toCell);
/**
 * Total step cost along a path.
 *
 * @param map         Map with a "cost" layer.
 * @param parameters  costWeight.
 * @param path        Cell indices from start to end.
 * @return            Sum of the step costs; 0 for a path of fewer than two cells.
 */
double getPathCost(const GridMap& map, const PlannerParameters& parameters, const std::vector<int>& path);

/**
 * Runs the chosen algorithm.
 *
 * @param map         Map with a "cost" layer.
 * @param parameters  lethalCost, costWeight and allowCornerCutting.
 * @param algorithm   The algorithm to run.
 * @param start       Start cell (row * columns + column); must be walkable.
 * @param end         End cell (row * columns + column); must be walkable.
 * @return            Status, path, searched cells and path cost.
 */
PathResult findPath(const GridMap& map, const PlannerParameters& parameters, PathAlgorithm algorithm, int start, int end);
/**
 * A*: cheapest path; OPEN is a binary heap on f (ties: lower h), CLOSED a flag per cell.
 *
 * @param map         Map with a "cost" layer.
 * @param parameters  lethalCost, costWeight and allowCornerCutting.
 * @param start       Start cell (row * columns + column); must be walkable.
 * @param end         End cell (row * columns + column); must be walkable.
 * @return            Status, path, searched cells and path cost.
 */
PathResult pathfindingAstar(const GridMap& map, const PlannerParameters& parameters, int start, int end);
/**
 * Dijkstra's: A* with h = 0; cheapest path, spreads out evenly.
 *
 * @param map         Map with a "cost" layer.
 * @param parameters  lethalCost, costWeight and allowCornerCutting.
 * @param start       Start cell (row * columns + column); must be walkable.
 * @param end         End cell (row * columns + column); must be walkable.
 * @return            Status, path, searched cells and path cost.
 */
PathResult pathfindingDijkstra(const GridMap& map, const PlannerParameters& parameters, int start, int end);
/**
 * Breadth-first search: fewest steps, ignores cost.
 *
 * @param map         Map with a "cost" layer.
 * @param parameters  lethalCost and allowCornerCutting.
 * @param start       Start cell (row * columns + column); must be walkable.
 * @param end         End cell (row * columns + column); must be walkable.
 * @return            Status, path, searched cells and path cost.
 */
PathResult pathfindingBFS(const GridMap& map, const PlannerParameters& parameters, int start, int end);
/**
 * Depth-first search: some path, usually long, ignores cost.
 *
 * @param map         Map with a "cost" layer.
 * @param parameters  lethalCost and allowCornerCutting.
 * @param start       Start cell (row * columns + column); must be walkable.
 * @param end         End cell (row * columns + column); must be walkable.
 * @return            Status, path, searched cells and path cost.
 */
PathResult pathfindingDFS(const GridMap& map, const PlannerParameters& parameters, int start, int end);
