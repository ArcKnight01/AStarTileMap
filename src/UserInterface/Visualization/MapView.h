#pragma once
#include <string>
#include <vector>

// What the map shows. V cycles through these on the PLAYING screen.
// Every view colours each cell by its number only, as a retint of the floor sprite's brown (Terrain: browns; the data
// views: the chosen colour map); lethal cells in the lethal colour; the legend beside the panel shows the scale. Unknown is black.
// (was also: Cost, Slope, Roughness and Step, the layers of the feature / cost-map pipeline this branch removed)
enum class MapView {
	Terrain,        //elevation on the floor sprite: dark brown (low) -> brown (0 m) -> grey (high)
	Elevation,      //height, symmetric around 0 m: -max|z| .. +max|z|
	Traversability, //1 (ideal) .. 0+ (worst traversable); lethal cells (T = 0) a darker red; what the planner reads
	Variance        //the elevation's variance: 0 .. the largest on the map (m^2)
};
/**
 * Get the name of every map view, in MapView order (as shown in the panel).
 *
 * @return  One name per MapView value.
 */
std::vector<std::string> getMapViewNames();
