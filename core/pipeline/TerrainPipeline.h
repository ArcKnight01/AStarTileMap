#pragma once
#include "CostMapParameters.h"
#include "GridMap.h"
#include "TraversabilityParameters.h"

// Joins the traversability module and the cost map module: elevation -> features -> traversability -> cost -> inflation.
// The only place that knows about both. To use traversability from another method (a learned CNN, Elevation Mapping
// CuPy), skip this and call buildCostMap + inflateCostMap on a map that already has a "traversability" layer.

/**
 * The whole pipeline from "elevation": features -> traversability -> cost -> inflation.
 *
 * @param map                       Map with an "elevation" layer (metres); gets every derived layer.
 * @param traversabilityParameters  Feature windows, critical values and weights.
 * @param costMapParameters         Threshold, lethal cost, inflation and unknown policy.
 */
void runCostMapPipeline(GridMap& map, const TraversabilityParameters& traversabilityParameters,
	const CostMapParameters& costMapParameters);
