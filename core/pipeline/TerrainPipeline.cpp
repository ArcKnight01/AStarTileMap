#include "TerrainPipeline.h"
#include "CostMap.h"
#include "TerrainFeatures.h"
#include "Traversability.h"

void runCostMapPipeline(GridMap& map, const TraversabilityParameters& traversabilityParameters,
	const CostMapParameters& costMapParameters) {
	computeTerrainFeatures(map, traversabilityParameters);
	computeTraversability(map, traversabilityParameters);
	buildCostMap(map, costMapParameters);
	inflateCostMap(map, costMapParameters);
}
