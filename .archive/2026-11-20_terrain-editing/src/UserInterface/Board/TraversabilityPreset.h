#pragma once
#include <limits>
#include <string>
#include <vector>

// One entry of the "Traversability" dropdown (was the "Height" dropdown, struct TerrainHeight).
struct TraversabilityPreset {
	std::string name; //as shown in the dropdown
	float value;      //the traversability painted at the brush centre: 0 (lethal) .. 1 (ideal), NaN (unknown)
};
/**
 * Get the preset values of the "Traversability" dropdown, unknown first, then lowest to highest.
 *
 * @return  The presets.
 */
inline std::vector<TraversabilityPreset> getTraversabilityPresets() {
	return {
		{ "Unknown (NaN)",  std::numeric_limits<float>::quiet_NaN() }, //not observed: never entered (except as the start)
		{ "Lethal   0.00", 0.00f },  //known, not traversable (was the "Wall +0.50 m" height)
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
