#pragma once
#include "GridMapConfiguration.hpp"
#include "PlannerConfiguration.hpp"


// The core's parameters, one struct per section (GridMapConfiguration.hpp, PlannerConfiguration.hpp). Plain data: where the
// values come from is not the core's business.
//   the app and the tests   the grid_map and planner sections of config/path_planner.yaml (YamlReader::loadConfiguration)
//   a ROS 2 node (later)    its declared parameters (declare_parameter / get_parameter), same names, set field by field
// The defaults below are used for anything not given. The app's own user_interface section is loaded by the app
// (src/UserInterface/Configuration).
namespace path_planner
{


struct Configuration
{
    GridMapConfiguration grid_map;
    PlannerConfiguration planner;
    bool                 loaded = false; // true if the values were read (from a file or parameters)
};


} // namespace path_planner
