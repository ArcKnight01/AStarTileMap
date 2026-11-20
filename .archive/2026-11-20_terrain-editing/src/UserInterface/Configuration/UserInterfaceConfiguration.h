#pragma once
#include <string>
#include "BrushConfiguration.h"

// The app's own settings: the user_interface section of config/path_planner.yaml. The core's sections (grid_map,
// planner) are loaded by path_planner::loadConfiguration. A key left out keeps the default below.
// (moved from src/Core/Configuration: the menu's defaults and the brush are user input, not planner parameters)
struct UserInterfaceConfiguration {
	std::string algorithm = "traversability_a_star"; //the menu's first choice: a_star | traversability_a_star
	int new_map_size = 36;                           //cells per side of a map the menu creates (a loaded map keeps its size)
	double new_map_resolution = 0.1;                 //m per cell of a map the menu creates
	BrushConfiguration brush;
	bool loaded = false;                             //true if the file was read
};

/**
 * Load the app's settings from the user_interface section of a YAML file.
 *
 * @param filename  The YAML file (config/path_planner.yaml).
 * @return          The settings; a missing file or key keeps the default, and loaded says whether the file was read.
 */
UserInterfaceConfiguration loadUserInterfaceConfiguration(const std::string& filename);
