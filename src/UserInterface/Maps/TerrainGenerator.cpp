#include "TerrainGenerator.h"

path_planner::Grid buildFlatGridMap(int rows, int columns, double resolution, const std::string& elevationLayer,
	const std::string& traversabilityLayer, const std::string& varianceLayer) {


	// pseudo-code:
	// map = columns x rows at resolution
	// elevation = 0,  traversability = 1,  variance = 0      everywhere


	path_planner::Grid map(rows, columns, resolution);
	map.addLayer(elevationLayer, 0.f);
	map.addLayer(traversabilityLayer, 1.f);
	map.addLayer(varianceLayer, 0.f);


	return map;
}

Eigen::MatrixXd getElevationMatrix(const path_planner::Grid& map, const std::string& layer) {


	// pseudo-code:
	// Z( r, c ) = layer( c, r )      for every row r and column c


	const std::vector<float>& values = map.getLayer(layer);
	Eigen::MatrixXd matrix(map.getRowCount(), map.getColumnCount());
	for (int row = 0; row < map.getRowCount(); row++) {
		for (int column = 0; column < map.getColumnCount(); column++) {
			matrix(row, column) = values[map.getIndexFromCell(map.getCell(row, column))];
		}
	}


	return matrix;
}
