#pragma once


namespace path_planner
{


// The planners. (the menu's first algorithm is the app's: UserInterfaceConfiguration)
struct PlannerConfiguration
{
    double traversability_weight = 2.0;  // w_T >= 0 of TraversabilityAStar
    bool   allow_unknown_start   = true; // the Go2 start-cell policy: accept an unknown start cell
};


} // namespace path_planner
