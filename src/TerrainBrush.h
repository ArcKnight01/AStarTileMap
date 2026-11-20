#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

// Choices for editing the map with the left mouse button (the PLAYING side panel's "Left click", "Traversability" and
// "Brush" dropdowns). Board::setTraversability() (TerrainBrush.cpp) does the editing.
//
//   Left click: Place start / end     -> click a cell, pick Start / End from the list (TilePlacement.cpp)
//   Left click: Set traversability    -> click or drag: the traversability layer inside the brush box is blended toward
//                                        the chosen value with a tapered Gaussian (below; nothing outside the box
//                                        changes), or made unknown with the "Unknown" preset; then the planner's Grid is
//                                        rebuilt and the path is planned again
//
// The brush edits only the traversability layer, the layer the planners read. The elevation and variance layers come
// from the loaded GridMap and are only shown. (was: "Set terrain", which painted the elevation layer and re-ran the
// slope / roughness / step / traversability / cost pipeline on it; that pipeline is gone on this branch)
// Up / Down change the brush value in steps of the configuration's brush.traversability_step (Shift: the big step).

// What a left click on the map does.
enum class ClickMode {
	PlaceStartEnd, //select a cell and place the start / end on it
	SetTerrain     //paint the traversability layer with the brush (was: the elevation layer)
};
/**
 * Get the name of every click mode, in ClickMode order (as shown in the dropdown).
 *
 * @return  One name per ClickMode value.
 */
inline std::vector<std::string> getClickModeNames() {
	return { "Place start / end", "Set traversability" }; //(was "Set terrain")
}

// One entry of the "Traversability" dropdown (was the "Height" dropdown, struct TerrainHeight).
struct TraversabilityPreset {
	std::string name; //as shown in the dropdown
	float value;      //the traversability painted at the brush centre: 0 (blocked) .. 1 (ideal), NaN (unknown)
};
/**
 * Get the preset values of the "Traversability" dropdown, unknown first, then lowest to highest.
 *
 * @return  The presets.
 */
inline std::vector<TraversabilityPreset> getTraversabilityPresets() {
	return {
		{ "Unknown (NaN)",  std::numeric_limits<float>::quiet_NaN() }, //not observed: never entered (except as the start)
		{ "Blocked  0.00", 0.00f },  //known, not traversable (was the "Wall +0.50 m" height)
		{ "Poor     0.25", 0.25f },
		{ "Fair     0.50", 0.50f },
		{ "Good     0.75", 0.75f },
		{ "Ideal    1.00", 1.00f }
	};
	//(was: getTerrainHeights(), Hollow -0.05 m, Dip -0.02 m, Flatten 0.00 m, Bump +0.02 m, Mound +0.05 m, Wall +0.50 m)
}
/**
 * Get the name of every preset, in getTraversabilityPresets() order.
 *
 * @return  The dropdown's option names.
 */
inline std::vector<std::string> getTraversabilityPresetNames() {
	std::vector<std::string> names;
	for (const TraversabilityPreset& preset : getTraversabilityPresets()) {
		names.push_back(preset.name);
	}
	return names;
}

// The "Brush" dropdown: the brush is a square of this many cells per side, centred on the cell under the mouse.
/**
 * Get the brush widths offered in the "Brush" dropdown.
 *
 * @return  Sides of the square brush, in cells (odd).
 */
inline std::vector<int> getBrushWidths() {
	return { 1, 3, 5, 9 };
}
/**
 * Get the name of every brush width, in getBrushWidths() order.
 *
 * @return  The dropdown's option names.
 */
inline std::vector<std::string> getBrushNames() {
	return { "1 cell", "3 x 3 cells", "5 x 5 cells", "9 x 9 cells" };
}

// The brush is a Gaussian centred on the middle of the brush box, tapered so it reaches exactly 0 at the box's border:
//   g( d ) = exp( -d^2 / ( 2 sigma^2 ) ),    sigma = brushSigmaPerWidth * width,    R = width / 2   (centre to edge, cells)
//   w( d ) = max( 0, ( g( d ) - g( R ) ) / ( 1 - g( R ) ) )      1 at the centre, 0 at distance R and beyond
// so the corners of the box and everything outside it get 0. A 1-cell brush is a single weight of 1 (only that cell).
// One application with value v (Board::setTraversability):
//   v known:    T  <-  T + w * ( v - T )      (the centre reaches v, the edge blends in; an unknown T becomes v)
//   v unknown:  T  <-  NaN  where w >= 0.5    (the inner part of the box becomes unknown)
// (was, on the elevation: z <- z + h * w, or z <- z * ( 1 - w ) to flatten)
// It is applied once per click, and once more each time a drag moves the brush centre into another cell.
// The kernels are computed once per brush width (Board::brushKernels) and only looked up while painting.
// (was: z <- z + strength * w * ( target - z ) with an untapered Gaussian and a strength of 10 % .. 100 % on Left / Right)
const float brushSigmaPerWidth = 0.25f;
// with the Unknown preset, cells whose brush weight is at least this become unknown
const float brushUnknownWeight = 0.5f;

/**
 * Compute the Gaussian weight at a distance from the brush centre.
 *
 * @param squaredDistance  Squared distance from the centre, in cells^2.
 * @param sigma            Standard deviation of the Gaussian, in cells.
 * @return                 Weight in ( 0, 1 ], 1 at the centre.
 */
inline float computeGaussianWeight(float squaredDistance, float sigma) {


	// pseudo-code:
	// w = exp( -d^2 / ( 2 sigma^2 ) )


	return std::exp(-squaredDistance / (2.f * sigma * sigma));
}

/**
 * Build the square, tapered Gaussian kernel of a brush (0 at the box's border, see above).
 *
 * @param width  Side of the square brush, in cells (odd).
 * @return       width * width weights, row by row (index = row * width + column), centre weight 1, all in [0, 1].
 */
inline std::vector<float> buildGaussianKernel(int width) {


	// pseudo-code:
	// k = ( width - 1 ) / 2,  sigma = brushSigmaPerWidth * width,  R = width / 2,  edge = g( R^2 )
	// K[ r ][ c ] = max( 0, ( g( ( c - k )^2 + ( r - k )^2 ) - edge ) / ( 1 - edge ) )


	int halfWidth = (width - 1) / 2;
	float sigma   = brushSigmaPerWidth * width;
	float radius  = width / 2.f;
	float edge    = computeGaussianWeight(radius * radius, sigma);
	std::vector<float> kernel(width * width);


	for (int row = 0; row < width; row++) {
		for (int column = 0; column < width; column++) {
			float squaredDistance = (float)((column - halfWidth) * (column - halfWidth) + (row - halfWidth) * (row - halfWidth));
			float weight = (computeGaussianWeight(squaredDistance, sigma) - edge) / (1.f - edge);
			kernel[row * width + column] = std::max(0.f, weight);
		}
	}


	return kernel;
}
