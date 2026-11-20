#pragma once


namespace path_planner
{


// The planners. (the menu's first algorithm is the app's: UserInterfaceConfiguration)
struct PlannerConfiguration
{
    double traversability_weight = 2.0; // w_T >= 0 of TraversabilityAStar
    // (allow_unknown_start, the Go2 start-cell policy, is archived: an unknown start is always refused)
};


} // namespace path_planner
