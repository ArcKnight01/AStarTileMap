#pragma once
// Parameters of the planner module: the "cost" layer -> a path of cells.
//
// Step cost between neighbours n and m (metres, the line integral of 1 + costWeight * cost along the step):
//     d(n, m) * ( 1 + costWeight * ( cost(n) + cost(m) ) / 2 )
// so it is the path's length on cost-0 ground and grows with the cost it crosses.

struct PlannerParameters {
	float lethalCost = 60.f;          //any cost >= lethalCost (or unknown) is never entered; keep equal to the cost map's
	double costWeight = 1.0;          //how strongly the planner avoids costly ground
	bool allowCornerCutting = false;  //false: a diagonal step needs both side cells walkable
};
