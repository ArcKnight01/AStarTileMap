#pragma once
#include <string>
#include <vector>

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
