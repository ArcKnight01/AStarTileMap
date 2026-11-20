#pragma once
#include <string>


namespace path_planner
{


// The incoming Grid: which layers hold what. (the size of a new map is the app's: UserInterfaceConfiguration)
struct GridMapConfiguration
{
    std::string elevation_layer      = "elevation";
    std::string traversability_layer = "traversability";
    std::string variance_layer       = "variance";
};


} // namespace path_planner
