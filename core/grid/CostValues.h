#pragma once
#include <cmath>

// The one rule shared by every module that reads a "cost" layer (cost map, planner, waypoints, export).

/**
 * Check whether a cost is lethal (at or above lethalCost; NaN, unknown, counts as lethal).
 *
 * @param cost        Value of a cell in the "cost" layer.
 * @param lethalCost  Lowest lethal cost.
 * @return            True if the cell must not be entered.
 */
inline bool isLethalCost(float cost, float lethalCost) {
	return !(cost < lethalCost); //NaN compares false, so it counts as lethal
}
