#pragma once

// The traversability brush's keyboard steps (the user_interface.brush section of config/path_planner.yaml).
// (moved from src/Core/Configuration: it describes user input)
struct BrushConfiguration {
	double traversability_step = 0.05;     //Up / Down change the brush value by this much
	double traversability_big_step = 0.25; //with Shift held
};
