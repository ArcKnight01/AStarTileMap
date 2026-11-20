#include "Tile.h"
#include <algorithm>
#include <cmath>

// Editing the traversability layer with a tapered Gaussian brush (the "Set traversability" left-click mode), then
// rebuilding the planner's Grid. See TerrainBrush.h for the choices offered in the side panel.

void Board::buildBrushKernels() {


	// pseudo-code:
	// for each brush width w:  brushKernels[ w ] = buildGaussianKernel( w )


	for (int width : getBrushWidths()) {
		brushKernels[width] = buildGaussianKernel(width);
	}
}

void Board::setTraversability(int tile, float value, int brushWidth) {


	// pseudo-code:
	// (c0, r0) = cell of tile;  k = ( brushWidth - 1 ) / 2;  K = brushKernels[ brushWidth ]   (tapered, TerrainBrush.h)
	// for every cell (c, r) with |c - c0| <= k and |r - r0| <= k inside the map, and w = K[ r - r0 + k ][ c - c0 + k ] > 0:
	//     value unknown:   T(c, r) = NaN                          where w >= brushUnknownWeight
	//     T(c, r) unknown: T(c, r) = value
	//     otherwise:       T(c, r) = T(c, r) + w * ( value - T(c, r) )
	//     remember (c, r) as edited
	//
	// (was setTerrainHeight: elevation(c, r) = z + elevation * w, or z * ( 1 - w ) to flatten)


	std::vector<float>& traversability = map.getLayer(configuration.grid_map.traversability_layer);
	const std::vector<float>& kernel   = brushKernels[brushWidth];
	int centerColumn = map.getColumn(tile);
	int centerRow    = map.getRow(tile);
	int halfWidth    = (brushWidth - 1) / 2;
	bool paintUnknown = GridMap::isUnknown(value);


	for (int row = centerRow - halfWidth; row <= centerRow + halfWidth; row++) {
		for (int column = centerColumn - halfWidth; column <= centerColumn + halfWidth; column++) {
			if (!map.isInside(column, row)) continue;
			float weight = kernel[(row - centerRow + halfWidth) * brushWidth + (column - centerColumn + halfWidth)];
			if (weight <= 0.f) continue; //the box's corners: the taper is already 0 there
			int index = map.getIndex(column, row);
			if (paintUnknown) {
				if (weight < brushUnknownWeight) continue;
				traversability[index] = GridMap::getUnknownValue();
			}
			else if (GridMap::isUnknown(traversability[index])) {
				traversability[index] = value; //an unknown cell has nothing to blend with
			}
			else {
				traversability[index] += weight * (value - traversability[index]);
			}
			terrainEditedTiles.push_back(index);
		}
	}
	hasUnsavedChanges = true;
}

//(was: Board::updateCostMap(), which re-ran the feature / traversability / cost-map pipeline on a copy of the map and
// copied the cells an edit could reach back; the brush now edits the traversability layer itself, so Board::updateGrid()
// only rebuilds the planner's Grid from it)

void Board::drawTerrainBrush(sf::RenderWindow& window, int tile, int brushWidth) {


	// pseudo-code:
	// k = ( brushWidth - 1 ) / 2
	// outline from the top-left corner of cell (c0 - k, r0 - k) to the bottom-right corner of cell (c0 + k, r0 + k),
	// clipped to the board


	if (tile < 0) return;
	int halfWidth    = (brushWidth - 1) / 2;
	int firstColumn  = std::max(0, map.getColumn(tile) - halfWidth);
	int firstRow     = std::max(0, map.getRow(tile) - halfWidth);
	int lastColumn   = std::min(map.getColumns() - 1, map.getColumn(tile) + halfWidth);
	int lastRow      = std::min(map.getRows() - 1, map.getRow(tile) + halfWidth);


	sf::RectangleShape outline(sf::Vector2f((lastColumn - firstColumn + 1) * tileW, (lastRow - firstRow + 1) * tileH));
	outline.setPosition(origin.x + firstColumn * tileW, origin.y + firstRow * tileH);
	outline.setFillColor(sf::Color(255, 255, 255, 40));
	outline.setOutlineColor(sf::Color::Cyan);
	outline.setOutlineThickness(-2.f);
	window.draw(outline);
}
