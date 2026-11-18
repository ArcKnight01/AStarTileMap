#pragma once
// Parameters of the cost map module: traversability -> cost (Rajput, thesis Algorithm 1, ground locomotion only).
// The values are starting points to tune for the Go2 on sand.

enum class UnknownPolicy {
	Lethal,    //unknown cells (holes in the elevation map) are never entered
	FixedCost, //unknown cells cost unknownCost
	Free       //unknown cells cost 0
};

struct CostMapParameters {
	double traversabilityThreshold = 0.5; //below this a cell is lethal (on the M4 it meant "fly"; the Go2 can't)
	float lethalCost = 60.f;              //Rajput's Le; any cost >= lethalCost is never entered
	double inflationRadius = 0.2;         //m: Go2 half width (~0.16 m) plus a margin
	UnknownPolicy unknownPolicy = UnknownPolicy::Lethal;
	float unknownCost = 0.5f;             //used by UnknownPolicy::FixedCost
};
